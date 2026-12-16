"""
Policy deployment on Spot with optional automatic grasp-pose ranking.

Supply --pose-id for the existing manual selection, or omit it to rank the
object's YAML grasps with the distilled return network before robot preparation.

Both tags may be supplied by any calibrated fleet cameras, including different
cameras at startup. The main camera defines the frame; it need not see either tag.
"""
import argparse
import json
from pathlib import Path

import torch
import numpy as np
import time
import zipfile

from object_goal import goal_in_camera_frame, load_goal_pose

# Default object goal [x metres, y metres, yaw radians] in the initial
# object-tag frame captured after grasping. Edit this list before running.
# --goal-pose or --goal-pose-file can explicitly override it.
GOAL_POSE_INITIAL_OBJECT = [0.13, 0.1, 1.29]

# The file containing all possible grasp poses
PRE_GRASPING_PATH = Path(__file__).resolve().with_name("pre_grasping.yaml")

# The folder containing the pretrained weights of the high-level policy & low-level locomotion controller
WEIGHTS_ROOT = Path(__file__).resolve().parent / "weights"

# Raw 63-D PolicyCfg observation: obj_to_goal_pos_local [x, y], in metres.
GOAL_POSITION_OBS_SLICE = slice(60, 62)
# obj_to_goal_rot_local, in radians.
GOAL_YAW_OBS_INDEX = 62



def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hostname", default="192.168.80.3")
    
    
    ## Group I: Policy rollout
    
    # RL policies (both high-level planner & low-level locomotion controller)
    parser.add_argument("--high-level-policy", type=Path,
                        help="Optional exported TorchScript override; otherwise use "
                             "weights/<object's policy_folder or object ID>/exported/policy.pt.")
    goals = parser.add_mutually_exclusive_group()
    goals.add_argument("--goal-pose-file", type=Path,
                       help="Override GOAL_POSE_INITIAL_OBJECT with an absolute object-goal JSON "
                            "saved by record_object_pose.py. Converted into the initial object "
                            "frame after grasping.")
    goals.add_argument("--goal-pose", nargs="+", metavar="VALUE",
                       help="Override GOAL_POSE_INITIAL_OBJECT with [x metres, y metres, yaw radians] in the initial object frame "
                            "after grasping. Supply three numbers or a quoted list, e.g. "
                            "--goal-pose '[-0.66, 0.71, -1.19]'. No goal file is read.")
    
    # Number of steps for the rollout
    parser.add_argument("--steps", type=int, default=100,
                        help="Total high-level updates, including standing hold after reaching the fixed goal.")
    
    # The final threshold to hold the robot
    parser.add_argument("--goal-stop-distance", type=float, default=0.07,
                        help="Latch a ReLIC standing hold below this object-to-goal XY distance "
                             "AND the yaw threshold, in metres; 0 disables goal stopping. Default: %(default)s.")
    parser.add_argument("--goal-stop-angular-distance", type=float, default=7.,
                        help="Absolute object-to-goal yaw error threshold in degrees; both XY and yaw "
                             "must be below their thresholds. 0 disables goal stopping. Default: %(default)s.")
    parser.add_argument("--goal-stop-steps", type=int, default=30,
                        help="Consecutive high-level steps within both goal tolerances before "
                             "latching standing hold. Default: %(default)s; 1 restores immediate hold.")
    # Whether to enable joint-level control
    parser.add_argument("--enable-joint-commands", action="store_true")
    
    # Parameter for the pre-grasping stage
    parser.add_argument("--pregrasp-position-tolerance", type=float, default=0.04,
                        help="Accept a timed-out pre-grasp approach within this XY distance (metres). "
                             "Heading is not checked by this fallback; 0 requires normal SDK arrival.")
    
    # Select the grasp pose & the weights to apply
    parser.add_argument("--object-id", "--object-name", dest="object_id", required=True,
                        help="Object key in pre_grasping.yaml; also selects its weights folder.")
    parser.add_argument("--pose-id",
                        help="Pose key under the selected object's poses in pre_grasping.yaml. "
                             "If omitted, select the highest-ranked grasp for this goal.")
    parser.add_argument("--ranking-checkpoint", type=Path,
                        help="Optional distilled return-network checkpoint, used only when --pose-id "
                             "is omitted. Default: weights/<policy_folder or object ID>/model_7999.pt, "
                             "as in grasp_poses_ranking.py.")
    
    ## Camera setups
    parser.add_argument("--camera-ros", action="store_true", default=True,
                        help="Compatibility flag: camera input is always required.")
    parser.add_argument("--camera-tags-topic", default="/camera_fleet/status",
                        help="Atomic ROS std_msgs/String topic carrying both selected main-frame poses.")
    parser.add_argument("--camera-main", default="flir-5mp",
                        choices=("flir-5mp", "flir-12mp", "kinect-1", "kinect-2", "d415-1083", "d415-8342", "l515"),
                        help="Fixed output reference; need not see either tag. Must match the bridge's --main-camera.")
    parser.add_argument("--camera-frame-id", default=None,
                        help="Optional expected optical frame; derived from --camera-main by default.")
    parser.add_argument("--camera-profile", choices=("original-200-120", "print-175-110"), default="print-175-110",
                        help="Physical tag-size profile; must match camera nodes and ROS bridge.")
    parser.add_argument("--camera-max-skew", type=float, default=.1,
                        help="Maximum object/robot measurement timestamp separation in seconds.")
    parser.add_argument("--camera-object-tag-id", type=int, default=7, choices=(7,))
    parser.add_argument("--camera-robot-tag-id", type=int, default=1, choices=(1,))
    parser.add_argument("--camera-tag-family", default="tag36h11", choices=("tag36h11",))
    parser.add_argument("--camera-pose-max-age", type=float, default=.25,
                        help="Maximum original measurement and heartbeat age, at most 0.25 s.")
    parser.add_argument("--camera-wait-timeout", type=float, default=5.0,
                        help="Startup wait for fresh object and robot poses before connecting to Spot.")

    ## Group III: Logging messages
    parser.add_argument("--visualize-poses", action="store_true",
                        help="Show live object/robot body poses and the fixed object goal in 2D, "
                             "in a 4 m x 4 m arena centered on the main camera. "
                             "Automatically save an MP4 under runs/pose-visualizations/.")
    parser.add_argument("-v", "--verbose", action="store_true")
    parser.add_argument("--ros-args", nargs=argparse.REMAINDER, help="Subscriber ROS arguments/remappings; place last.")
    return parser


def parse_goal_pose(values, *, source="--goal-pose"):
    """Accept a quoted numeric list or three command-line numbers."""
    try:
        pose = json.loads(values[0]) if len(values) == 1 else [float(v) for v in values]
        if (not isinstance(pose, list) or len(pose) != 3
                or any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in pose)):
            raise ValueError
        pose = np.asarray(pose, dtype=float)
        if not np.isfinite(pose).all():
            raise ValueError
    except (ValueError, TypeError, OverflowError) as exc:
        raise ValueError(f"{source} requires three finite numbers [x metres, y metres, yaw radians] "
                         "in the initial object frame; e.g. --goal-pose '[-0.66, 0.71, -1.19]'.") from exc
    return pose.tolist()


def _load_pregrasp_objects(path=None):
    """Read the shared object catalog for pose and policy selection."""
    try:
        import yaml
    except ImportError as exc:
        raise RuntimeError("Reading pre_grasping.yaml requires PyYAML; install it in the "
                           "deployment environment with: python -m pip install PyYAML") from exc

    path = PRE_GRASPING_PATH if path is None else Path(path)
    try:
        data = yaml.safe_load(path.read_text())
    except (OSError, yaml.YAMLError) as exc:
        raise ValueError(f"Cannot read pre-grasp configuration {path}: {exc}") from exc
    objects = data.get("objects") if isinstance(data, dict) else None
    if not isinstance(objects, dict):
        raise ValueError(f"{path}: 'objects' must be a mapping.")
    return objects


def resolve_high_level_policy(object_id, override=None):
    """Resolve one object's exported actor; never substitute a different object's model."""
    if override is not None:
        policy_path = Path(override).expanduser().resolve()
    else:
        # Read the available objects
        objects = _load_pregrasp_objects()
        if object_id not in objects:
            raise ValueError(f"Unknown object ID {object_id!r}; available: "
                             + ", ".join(map(str, objects)))
        obj = objects[object_id]
        if not isinstance(obj, dict):
            raise ValueError(f"Object {object_id!r} must be a mapping.")
        folder = obj.get("policy_folder", object_id)
        if (not isinstance(folder, str) or not folder.strip() or folder in (".", "..")
                or Path(folder).is_absolute() or len(Path(folder).parts) != 1
                or "/" in folder or "\\" in folder or "\0" in folder):
            raise ValueError(f"Object {object_id!r}: policy_folder must name one folder under weights.")
        # Load the pretrained high-level policy
        policy_path = (WEIGHTS_ROOT / folder / "exported" / "policy.pt").resolve()
    if not policy_path.is_file():
        raise FileNotFoundError(
            f"High-level policy not found for object {object_id!r}: {policy_path}. "
            "Export the normalized high-level TorchScript actor to this path, "
            "or supply --high-level-policy PATH. Training model_*.pt checkpoints are not exports.")
    try:
        with zipfile.ZipFile(policy_path) as archive:
            is_torchscript = any(Path(name).name == "constants.pkl" for name in archive.namelist())
    except zipfile.BadZipFile:
        is_torchscript = False
    if not is_torchscript:
        raise ValueError(
            f"Policy file exists but is not an exported TorchScript policy: {policy_path}. "
            "A training model_*.pt checkpoint cannot be read by torch.jit.load. "
            "Export its actor with the matching observation normalizer and pass "
            "--high-level-policy <weights-folder>/exported/policy.pt instead.")
    return policy_path


def load_pregrasp_pose(object_id, pose_id, path=None):
    """Load object-from-robot-base pose and seven arm/finger values before hardware access."""
    objects = _load_pregrasp_objects(path)
    if object_id not in objects:
        raise ValueError(f"Unknown object ID {object_id!r} in {path or PRE_GRASPING_PATH}; available: "
                         + ", ".join(map(str, objects)))
    obj = objects[object_id]
    poses = obj.get("poses") if isinstance(obj, dict) else None
    if not isinstance(poses, dict):
        raise ValueError(f"Object {object_id!r}: 'poses' must be a mapping.")
    if pose_id not in poses:
        raise ValueError(f"Unknown pose ID {pose_id!r} for object {object_id!r}; available: "
                         + ", ".join(map(str, poses)))
    pose = poses[pose_id]
    if not isinstance(pose, dict):
        raise ValueError(f"Pre-grasp pose {object_id}/{pose_id} must be a mapping.")

    def vector(name, size):
        value = pose.get(name)
        if (not isinstance(value, list) or len(value) != size
                or any(isinstance(v, bool) or not isinstance(v, (int, float)) for v in value)):
            raise ValueError(f"Pre-grasp {object_id}/{pose_id}: {name} must contain {size} finite numbers.")
        try:
            # Load the results as a np array
            result = np.asarray(value, dtype=float)
        except (TypeError, ValueError, OverflowError) as exc:
            raise ValueError(f"Pre-grasp {object_id}/{pose_id}: {name} must contain {size} finite numbers.") from exc
        if not np.isfinite(result).all():
            raise ValueError(f"Pre-grasp {object_id}/{pose_id}: {name} must contain {size} finite numbers.")
        return result

    position = vector("robot_position", 3)
    quaternion = vector("robot_orientation", 4)
    joints = vector("joint_configuration", 7)
    norm = np.linalg.norm(quaternion)
    if not np.isfinite(norm) or norm == 0:
        raise ValueError(f"Pre-grasp {object_id}/{pose_id}: robot_orientation must have a finite nonzero norm.")
    # Training YAML uses wxyz. Normalize rounded values such as 0.707.
    w, x, y, z = quaternion / norm
    transform = np.eye(4)
    
    # Wrap the quaternion & positions in the yaml file into one rotation matrix 
    transform[:3, :3] = [
        [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)],
        [2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)],
        [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)],
    ]
    transform[:3, 3] = position
    return transform, joints.tolist()


def load_grasp_ranker(object_id, checkpoint=None):
    """Use the same catalog, checkpoint convention and loader as the ranking tool."""
    from grasp_poses_ranking import load_grasp_poses, load_return_agent

    poses, folder = load_grasp_poses(PRE_GRASPING_PATH, object_id)
    if checkpoint is None:
        if (not isinstance(folder, str) or not folder.strip() or folder in (".", "..")
                or "/" in folder or "\\" in folder or "\0" in folder):
            raise ValueError("policy_folder must name one directory under weights.")
        checkpoint = WEIGHTS_ROOT / folder / "model_7999.pt"
    checkpoint = Path(checkpoint).expanduser().resolve()
    return_agent = load_return_agent(checkpoint)
    print(f"Ranking checkpoint: {checkpoint}")
    return poses, return_agent


def select_ranked_pose_id(goal_pose, poses, return_agent):
    """Rank one relative goal using the evaluator-compatible implementation."""
    from grasp_poses_ranking import _select_ranked_pose_idx

    best, scores = _select_ranked_pose_idx([goal_pose], return_agent, poses)
    selected = poses[int(best[0].item())].pose_id
    print(f"Ranking goal in object frame [x m, y m, yaw rad]: {list(goal_pose)}")
    print("Estimated grasp returns: " + ", ".join(
        f"{pose.pose_id}={score:.6f}" for pose, score in zip(poses, scores[0].tolist(), strict=True)))
    print(f"Automatically selected pose_id: {selected}")
    return selected


def read_preparation_poses(camera_reader, *, timeout_sec=None):
    """Read a fresh main-frame pair selected from any calibrated fleet cameras."""
    from camera_tag_pose import CameraPoseUnavailable

    if timeout_sec is not None and (not np.isfinite(timeout_sec) or timeout_sec <= 0):
        raise ValueError("Camera wait timeout must be finite and positive.")
    deadline = time.monotonic() + (timeout_sec or 0.)
    while True:
        try:
            # Completeness applies to the aggregate pair, not to one camera's
            # image. The bridge has already applied the saved fleet extrinsics.
            return camera_reader.read(require_complete=True, require_fresh=True)
        except CameraPoseUnavailable:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise
            time.sleep(min(.05, remaining))


def standing_hold_action(env):
    """Keep the last arm offset while setting all three base velocities to zero."""
    action = env.last_action.detach().clone()
    action[:, :3] = 0.
    return action


def goal_errors(obs):
    distance = torch.linalg.vector_norm(obs[0, GOAL_POSITION_OBS_SLICE]).item()
    if not np.isfinite(distance):
        raise ValueError("Object-to-goal distance must be finite.")
    yaw = obs[0, GOAL_YAW_OBS_INDEX].item()
    if not np.isfinite(yaw):
        raise ValueError("Object-to-goal yaw error must be finite.")
    return distance, abs(np.arctan2(np.sin(yaw), np.cos(yaw)))


def _goal_reached(distance, yaw_error, distance_tolerance, angular_tolerance):
    return (distance_tolerance > 0 and angular_tolerance > 0
            and distance < distance_tolerance and yaw_error < angular_tolerance)


def _print_final_result(distance, yaw_error, success, reason, *, label="Final"):
    position = "unavailable" if distance is None else f"{distance:.6f} m"
    angular = "unavailable" if yaw_error is None else f"{np.rad2deg(yaw_error):.3f} deg"
    print(f"\n{label} positional error: {position}\n"
          f"{label} angular error: {angular}\n"
          f"{label} result: {'SUCCESS' if success else 'FAILURE'} ({reason})", flush=True)


def _update_pose_visualizer(visualizer, env):
    if visualizer is not None:
        try:
            visualizer.update(sample=env.camera_tag_poses,
                              camera_T_world=env.camera_T_world,
                              camera_T_goal=env.camera_T_goal,
                              body_T_robot_tag=env.body_T_robot_tag)
        except Exception as exc:
            print(f"Pose display disabled: {exc}")
            return None
    return visualizer


def run_policy(env, policy, steps, goal_stop_distance, goal_stop_angular_distance=10.,
               *, goal_stop_steps=10, pose_visualizer=None):
    """Always report final errors, plus the best observed pair on interruption."""
    hold_action = None
    consecutive_goal_steps = 0
    distance = yaw_error = None
    angular_tolerance = np.deg2rad(goal_stop_angular_distance)
    completed = False
    best_result = None
    # Disabled stopping tolerances use 1 m / 1 rad for ranking only.
    position_scale = goal_stop_distance if goal_stop_distance > 0 else 1.
    angular_scale = angular_tolerance if angular_tolerance > 0 else 1.

    def record_best(distance, yaw_error):
        nonlocal best_result
        position_ratio = distance / position_scale
        angular_ratio = yaw_error / angular_scale
        # Minimize the worst normalized error, then their sum to break ties.
        # Store a complete observed pair; never mix errors from different steps.
        key = (max(position_ratio, angular_ratio), position_ratio + angular_ratio)
        if best_result is None or key < best_result[0]:
            best_result = (key, distance, yaw_error)

    def latest_errors(distance, yaw_error):
        try:
            sample = env.camera_pose_reader.read(require_complete=False)
            if sample.object.detected and not sample.object.buffered:
                object_T_goal = np.linalg.solve(sample.object.T_camera_tag, env.camera_T_goal)
                final_distance = float(np.linalg.norm(object_T_goal[:2, 3]))
                final_yaw = abs(float(np.arctan2(object_T_goal[1, 0], object_T_goal[0, 0])))
                if np.isfinite([final_distance, final_yaw]).all():
                    return final_distance, final_yaw
        except Exception:
            pass
        return distance, yaw_error

    try:
        with torch.inference_mode():
            obs = env.get_observations()
            distance, yaw_error = goal_errors(obs)
            record_best(distance, yaw_error)
            pose_visualizer = _update_pose_visualizer(pose_visualizer, env)
            for step in range(steps):
                if step % 100 == 0:
                    print("====Steps at " + str(step))
                if hold_action is None:
                    if _goal_reached(distance, yaw_error, goal_stop_distance, angular_tolerance):
                        consecutive_goal_steps += 1
                    else:
                        consecutive_goal_steps = 0
                if hold_action is None and consecutive_goal_steps >= goal_stop_steps:
                    # Arm actions are offsets from the startup grasp reference, not
                    # incremental movements. Keep the last executed offset: zeroing
                    # the whole action would instead send the arm back to that reference.
                    hold_action = standing_hold_action(env)
                    print(f"Goal reached for {consecutive_goal_steps} consecutive steps: "
                          f"XY error={distance:.3f} m < {goal_stop_distance:.3f} m; "
                          f"yaw error={np.rad2deg(yaw_error):.2f} deg < {goal_stop_angular_distance:g} deg. "
                          "Holding ReLIC stand with zero base commands and the last arm target "
                          "for the remaining steps.")
                action = policy(obs) if hold_action is None else hold_action
                # Keep the existing decimation, camera freshness checks and cleanup.
                obs = env.step(action)
                distance, yaw_error = goal_errors(obs)
                record_best(distance, yaw_error)
                pose_visualizer = _update_pose_visualizer(pose_visualizer, env)
        distance, yaw_error = latest_errors(distance, yaw_error)
        completed = True
    finally:
        if not completed:
            best_distance = best_yaw = None
            if best_result is not None:
                _, best_distance, best_yaw = best_result
            best_success = (best_distance is not None and best_yaw is not None
                            and _goal_reached(best_distance, best_yaw, goal_stop_distance, angular_tolerance))
            _print_final_result(best_distance, best_yaw, best_success,
                                "interrupted; " + ("goal reached" if best_success else "goal not reached"),
                                label="Best")
        try:
            if not completed:
                # Refresh the final pose separately; never overwrite cached best errors.
                distance, yaw_error = latest_errors(distance, yaw_error)
        finally:
            success = (distance is not None and yaw_error is not None
                       and _goal_reached(distance, yaw_error, goal_stop_distance, angular_tolerance))
            reason = "goal reached" if success else "goal not reached"
            if not completed:
                reason = "interrupted; " + reason
            _print_final_result(distance, yaw_error, success, reason)
            pose_visualizer = _update_pose_visualizer(pose_visualizer, env)
    return "goal_reached" if success else "step_limit"


def main(args):
    # Sanity checks
    if args.steps <= 0:
        raise ValueError("--steps must be positive.")
    if not np.isfinite(args.goal_stop_distance) or args.goal_stop_distance < 0:
        raise ValueError("--goal-stop-distance must be finite and non-negative.")
    if not np.isfinite(args.goal_stop_angular_distance) or args.goal_stop_angular_distance < 0:
        raise ValueError("--goal-stop-angular-distance must be finite and non-negative.")
    if args.goal_stop_steps <= 0:
        raise ValueError("--goal-stop-steps must be positive.")
    if not np.isfinite(args.pregrasp_position_tolerance) or args.pregrasp_position_tolerance < 0:
        raise ValueError("--pregrasp-position-tolerance must be finite and non-negative.")
    if not np.isfinite(args.camera_max_skew) or args.camera_max_skew <= 0:
        raise ValueError("--camera-max-skew must be finite and positive.")
    goal = load_goal_pose(args.goal_pose_file) if args.goal_pose_file is not None else None
    goal_pose_initial_object = None
    if goal is None:
        goal_pose_initial_object = (parse_goal_pose(args.goal_pose) if args.goal_pose is not None else
                                   parse_goal_pose(GOAL_POSE_INITIAL_OBJECT, source="GOAL_POSE_INITIAL_OBJECT"))
    
    # Stage 0: Prepare the programs & Read the grasp poses
    if args.pose_id is None:
        poses, return_agent = load_grasp_ranker(args.object_id, args.ranking_checkpoint)
        pregrasp_location = pregrasp_joint_configuration = None
    else:
        pregrasp_location, pregrasp_joint_configuration = load_pregrasp_pose(args.object_id, args.pose_id)
    policy_path = resolve_high_level_policy(args.object_id, args.high_level_policy)
    if args.pose_id is not None:
        print(f"Pre-grasp: object={args.object_id}, pose={args.pose_id}")
    print(f"High-level policy: {policy_path}")
    if goal is not None:
        print(f"Absolute object goal: {args.goal_pose_file.expanduser().resolve()} "
              f"(frame: {goal['world_frame']})")
    else:
        print(f"Direct object goal in initial object frame [x m, y m, yaw rad]: {goal_pose_initial_object}")
    camera_reader = robot = lease = low_level = pose_visualizer = None
    started = False
    try:
        # Load the camera readings
        from camera_fleet_pose import CameraFleetPoseSubscriber
        camera_reader = CameraFleetPoseSubscriber(
            object_tag_id=args.camera_object_tag_id, robot_tag_id=args.camera_robot_tag_id,
            max_age_s=args.camera_pose_max_age, max_skew_s=args.camera_max_skew,
            main_camera=args.camera_main, camera_frame=args.camera_frame_id,
            profile=args.camera_profile, topic=args.camera_tags_topic,
            ros_args=['--ros-args', *args.ros_args] if args.ros_args is not None else [],
        )
        camera_T_goal = (goal_in_camera_frame(goal, camera_reader, object_id=args.object_id)
                         if goal is not None else None)
        if args.visualize_poses:
            from pose_visualizer import PoseVisualizer
            cameras = camera_reader.bundle["cameras"]
            reference_T_main = np.asarray(cameras[args.camera_main]["T_reference_camera"])
            reference_T_12mp = np.asarray(cameras["flir-12mp"]["T_reference_camera"])
            reference_T_5mp = np.asarray(cameras["flir-5mp"]["T_reference_camera"])
            # Keep the 5 MP -> 12 MP viewing direction even if a different
            # output reference is selected in the ROS bridge.
            direction = np.linalg.solve(reference_T_main[:3, :3],
                                        reference_T_12mp[:3, 3] - reference_T_5mp[:3, 3])
            # Check display and encoder availability before preparing Spot.
            pose_visualizer = PoseVisualizer(
                np.linalg.solve(reference_T_main, reference_T_12mp),
                camera_to_12mp_direction=direction,
                stale_after_s=args.camera_pose_max_age,
            )
        initial_poses = read_preparation_poses(camera_reader, timeout_sec=args.camera_wait_timeout)
        print(f"Camera poses ready in {initial_poses.camera_frame}: "
              f"object tag {initial_poses.object.tag_id} from {initial_poses.object.camera_id}; "
              f"robot tag {initial_poses.robot.tag_id} from {initial_poses.robot.camera_id}.")
        if args.pose_id is None:
            ranking_goal = goal_pose_initial_object
            if camera_T_goal is not None:
                # Selection must precede the approach/grasp. The absolute goal
                # is still rebased on a fresh initial object frame after grasping.
                object_T_goal = np.linalg.solve(initial_poses.object.T_camera_tag, camera_T_goal)
                ranking_goal = [float(object_T_goal[0, 3]), float(object_T_goal[1, 3]),
                                float(np.arctan2(object_T_goal[1, 0], object_T_goal[0, 0]))]
                print("Absolute-goal ranking uses the observed object frame before robot preparation.")
            args.pose_id = select_ranked_pose_id(ranking_goal, poses, return_agent)
            pregrasp_location, pregrasp_joint_configuration = load_pregrasp_pose(args.object_id, args.pose_id)
            print(f"Pre-grasp: object={args.object_id}, pose={args.pose_id}")
        # Load before touching hardware; the export includes actor normalization.
        policy = torch.jit.load(policy_path, map_location="cpu").eval()
        from robot import SPOT, SpotReLICEnvPLAY, HighLevelSpotEnv

        read_preparation_poses(camera_reader)  # Loading weights may have taken time.
        
        # Stage 1: Prepare the robot & Grasp the object
        robot = SPOT(args)
        # Acquire the leasement
        if args.enable_joint_commands:
            lease = robot.lease_alive()
        
        # Power on & Stand the robot
        robot.power_on_stand()
        robot.open_gripper()
        
        # Force the robot to move the gripper to watch the
        # tag on its back
        joint_positions = np.array(
            [170, -125, 112, 0, 70, 0]
        ) * np.pi/180
        # Keep the existing SDK/MPC approach and grasp sequence.
        robot.robot.logger.info("Moving to the location to detect the apriltag.")
        calibration_tags = read_preparation_poses(camera_reader)
        # Obtain the transformation between the robot's body 
        # frame and the tag frame on its back
        pose = robot.get_body_T_AprilTag(
            tag_id=args.camera_robot_tag_id,
            tag_size_m=calibration_tags.robot.tag_size_m,
            tag_family=args.camera_tag_family,
            joint_positions=joint_positions,
        )
        if not robot._arm_stow(timeout_sec=10.0): # Move the arm back
            raise RuntimeError("Arm stow did not complete; skipping self-right and requesting power-off.")
        
        # Obtain the pose of the robot & the object
        camera_tag_poses = read_preparation_poses(camera_reader)
        object_tag_pose = camera_tag_poses.object
        robot_tag_pose = camera_tag_poses.robot
        # The YAML pre-grasp robot base pose is in the object/tag frame.
        # The pre-grasping location in the camera frame
        robot_target_pose_camera = object_tag_pose.T_camera_tag@pregrasp_location
        
        # The pre-grasping location in the robot's tag frame
        target_pose_robot_tag = np.linalg.inv(robot_tag_pose.T_camera_tag)@robot_target_pose_camera
        
        # The pre-grasping location in the robot's body frame
        tag_robot_body = robot.body_T_AprilTag.to_matrix()
        target_pose_robot_body = tag_robot_body@target_pose_robot_tag
        # Move the robot to the pre-grasping location
        # Convert the body-relative SE2 target to odom inside the helper.
        x_se2 = target_pose_robot_body[0, 3]
        y_se2 = target_pose_robot_body[1, 3]
        yaw_se2 = np.atan2(target_pose_robot_body[1, 0], target_pose_robot_body[0, 0])
        robot.send_pose_command_se2_body(
            x=x_se2, 
            y=y_se2, 
            theta=yaw_se2, 
            exec_time=5,
            position_tolerance=args.pregrasp_position_tolerance,
        )
        
        time.sleep(1)
        # Move the robot's arm to the pre-defined joint configuration to grasp the object
        robot.arm_joint_control(pregrasp_joint_configuration)
        time.sleep(1)
        robot.close_gripper()  # Includes the existing 0.5-second closing wait.
        started = True

        # Stage 2: Run the policy
        # Loads the same pretrained_relic/policy.pt as zero_agent_ReLIC_spot.py.
        low_level = SpotReLICEnvPLAY(
            robot, enable_latency_reporting=False,
            enable_observation_logging=False, enable_policy_trace_logging=False,
        )
        env = HighLevelSpotEnv(robot, low_level,
                               goal_pose_initial_object if goal_pose_initial_object is not None else (0., 0., 0.),
                               camera_pose_reader=camera_reader)
        # Both input methods capture the initial object frame once, after
        # grasping, and keep the resulting absolute target fixed during control.
        if camera_T_goal is None:
            env.define_world_pose()
        else:
            goal_pose_initial_object = env.set_camera_goal(camera_T_goal)
        print(f"Object goal in initial object frame [x m, y m, yaw rad]: "
              f"{goal_pose_initial_object}")
        return run_policy(env, policy, args.steps, args.goal_stop_distance, args.goal_stop_angular_distance,
                          goal_stop_steps=args.goal_stop_steps, pose_visualizer=pose_visualizer)
    finally:
        try:
            if started:
                if args.enable_joint_commands:
                    if low_level is not None:
                        low_level.close()
                    else:
                        robot.shutdown_smooth()
                else:
                    # Observation-only mode must not send recovery/power commands.
                    robot.joint_level_control_stop()
            elif robot is not None:
                robot.shutdown_smooth()
        finally:
            try:
                if lease is not None:
                    robot.lease_return()
            finally:
                try:
                    if camera_reader is not None:
                        camera_reader.close()
                finally:
                    if pose_visualizer is not None:
                        pose_visualizer.close()


if __name__ == "__main__":
    args = build_parser().parse_args()
    try:
        main(args)
    except BaseException as error:
        print(f"Final exit reason: {type(error).__name__}: {error}", flush=True)
        raise
    else:
        print(f"Final exit reason: step limit reached ({args.steps} steps)", flush=True)
