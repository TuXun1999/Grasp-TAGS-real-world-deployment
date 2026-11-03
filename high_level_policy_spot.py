"""Minimal hierarchical object-moving policy runner for physical Spot.

Use the high-level ``exported/policy.pt`` produced by scripts/rsl_rl/play.py
(TorchScript actor WITH its observation normalizer), not model_*.pt.

SPOT.get_high_level_obs() supplies measured joints, roll/pitch, body angular
velocity and end-effector pose. HighLevelSpotEnv combines these with both
FLIR AprilTag poses and the calibrated body-to-tag transform to construct the
63-D ObservationsCfg.PolicyCfg vector, including object-local goal errors.

The current object-tag pose at each submitted goal defines that move's world;
both tags are assumed flat. GOAL_POSE_WORLD is expressed in that tag frame,
not in Spot's arbitrary vision frame or the moving object's frame.
The object tag is treated as the object frame; no tag-to-object offset,
floor-height calibration or IMU alignment is inferred. Keep the camera fixed.
Rollout permits explicitly buffered poses during brief tag loss (default 0.5 s
from original measurement time). Expired/unavailable input enters cleanup.
Preparation, camera calibration and world initialization require fresh detections.
With --camera-dual, the publisher tracks object only in main and robot only in
secondary. Stored extrinsics transform the robot tag into the main frame.
A saved camera-pair calibration is required before preparation; separate tag
views cannot bootstrap it. Preparation and world initialization combine the
fresh main-object and secondary-robot readings.
World and goal remain fixed during tracking and brief tag loss.
After grasping, request a fresh full-field L515 snapshot and repeatedly drag a
translucent tag along its x axis. Supplied extrinsics convert the chosen target
from L515 coordinates into the main FLIR frame (--goal-camera main retains the
legacy FLIR snapshot service).
Before each move, observe the current object tag, define a new world there,
and transform the camera target into GOAL_POSE_WORLD. Prepare/grasp only once;
keep ReLIC standing with the last arm target while awaiting the next selection.
--goal-source fixed retains the variable below and the original live-world setup.
Once the object's planar goal distance is below --goal-stop-distance AND its
absolute wrapped yaw error is below --goal-stop-angular-distance (degrees),
latch a ReLIC standing hold, keeping the last arm target. Snapshot sessions
return to selection; fixed mode holds for its remaining steps.
The default thresholds are 0.05 m and 10 degrees.

Preparation powers on/stands Spot, calibrates the body tag, approaches the
pre-grasp pose, and commands the arm/gripper. --enable-joint-commands enables
the subsequent ReLIC joint commands. Preparation requires live camera input
with both tags detected; --camera-ros is retained as a compatibility flag.
"""

import argparse
from pathlib import Path

import torch
import numpy as np
import time
from camera_config import CAMERA_ADDRESSES, MAIN_CAMERA_ID, camera_id_for_address
from goal_snapshot import DEFAULT_NEGATIVE_X_DISTANCE_M, DEFAULT_POSITIVE_X_DISTANCE_M
from third_camera import DEFAULT_CALIBRATION as DEFAULT_THIRD_CAMERA_CALIBRATION, DEFAULT_SERVICE_URL

# Fixed-mode object goal [x metres, y metres, yaw radians] in the initial flat
# object-tag frame. Snapshot sessions rebase this on the current tag for each move.
GOAL_POSE_WORLD = (-0.5, 0.0, 0.523)
# Raw 63-D PolicyCfg observation: obj_to_goal_pos_local [x, y], in metres.
GOAL_POSITION_OBS_SLICE = slice(60, 62)
# obj_to_goal_rot_local, in radians.
GOAL_YAW_OBS_INDEX = 62



def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--hostname", default="192.168.80.3")
    
    # RL policies (both high-level planner & low-level locomotion controller)
    parser.add_argument("--high-level-policy", required=True, help="Exported high-level TorchScript policy.pt.")
    parser.add_argument("--steps", type=int, default=100,
                        help="Maximum high-level updates per selected goal; fixed mode runs this many total updates.")
    parser.add_argument("--goal-stop-distance", type=float, default=0.05,
                        help="Latch a ReLIC standing hold below this object-to-goal XY distance "
                             "AND the yaw threshold, in metres; 0 disables goal stopping. Default: %(default)s.")
    parser.add_argument("--goal-stop-angular-distance", type=float, default=10.,
                        help="Absolute object-to-goal yaw error threshold in degrees; both XY and yaw "
                             "must be below their thresholds. 0 disables goal stopping. Default: 10.")
    parser.add_argument("--enable-joint-commands", action="store_true")
    parser.add_argument("--pregrasp-position-tolerance", type=float, default=0.08,
                        help="Accept a timed-out pre-grasp approach within this XY distance (metres). "
                             "Heading is not checked by this fallback; 0 requires normal SDK arrival.")
    parser.add_argument("--goal-source", choices=("snapshot", "fixed"), default="snapshot",
                        help="Repeatedly pick goals in a camera snapshot (default), or use GOAL_POSE_WORLD directly.")
    parser.add_argument("--goal-camera", choices=("third", "main"), default="third",
                        help="Use the L515 goal snapshot (default), or retain the legacy main-FLIR snapshot service.")
    parser.add_argument("--third-camera-url", default=DEFAULT_SERVICE_URL,
                        help="Snapshot service started by third_camera.py; default %(default)s.")
    parser.add_argument("--third-camera-calibration", type=Path, default=DEFAULT_THIRD_CAMERA_CALIBRATION,
                        help="Fleet calibration providing T_reference_camera for L515 and the selected FLIR main camera.")
    parser.add_argument("--goal-axis-direction", choices=("negative", "both"), default="both",
                        help="Allow both sides of the snapshot tag x axis (default), or restrict to its negative side.")
    parser.add_argument("--goal-snapshot", type=Path,
                        help="Reopen a saved snapshot.json/directory instead of capturing a new image; still opens the goal picker.")
    parser.add_argument("--goal-snapshot-dir", type=Path, default=Path(__file__).with_name("runs") / "goal_snapshots",
                        help="Keep each snapshot, calibration and selected goal in a new subdirectory here.")
    parser.add_argument("--goal-snapshot-timeout", type=float, default=15.,
                        help="Selected camera snapshot service/capture timeout in seconds.")
    parser.add_argument("--goal-max-distance", "--goal-positive-max-distance", dest="goal_max_distance",
                        type=float, default=DEFAULT_POSITIVE_X_DISTANCE_M,
                        help="Positive-x limit from the snapshot tag, in metres; default %(default)s, also limited by the image.")
    parser.add_argument("--goal-negative-max-distance", type=float, default=DEFAULT_NEGATIVE_X_DISTANCE_M,
                        help="Negative-x distance limit from the snapshot tag, in metres (positive magnitude); default %(default)s.")
    
    # Camera setups
    parser.add_argument("--camera-ros", action="store_true", default=True,
                        help="Compatibility flag: camera input is always required.")
    parser.add_argument("--camera-tags-topic", help="Override the required /flir/FAMILY/tags topic.")
    parser.add_argument("--camera-frame-id", default="flir_camera_optical_frame", help="Expected ROS optical frame name.")
    parser.add_argument("--camera-dual", action="store_true", help="Combine main-object and secondary-robot readings using saved extrinsics.")
    parser.add_argument("--camera-main-ip", default=CAMERA_ADDRESSES[MAIN_CAMERA_ID],
                        choices=list(CAMERA_ADDRESSES.values()),
                        help=f"Main reference camera IP; default {CAMERA_ADDRESSES[MAIN_CAMERA_ID]}.")
    parser.add_argument("--camera-extrinsics", type=Path, default=Path(__file__).with_name("camera_extrinsics.json"),
                        help="Saved main_T_secondary; required for dedicated dual-camera tracking.")
    parser.add_argument("--camera-max-skew", type=float, default=.5,
                        help="Maximum timestamp separation for shared-tag calibration or cross-camera tag pairs (seconds).")
    parser.add_argument("--camera-object-tag-id", type=int, required=True, help="Expected object tag ID.")
    parser.add_argument("--camera-robot-tag-id", type=int, required=True, help="Expected robot tag ID.")
    parser.add_argument("--camera-tag-family", default="tag36h11")
    parser.add_argument("--camera-pose-max-age", type=float, default=0.5,
                        help="Maximum camera pose age in seconds (host frame-receive timestamp); default 0.5 s.")
    parser.add_argument("--camera-pose-hold-max-age", type=float, default=.5,
                        help="Maximum original measurement age for marked buffered poses; default 0.5 s, "
                             "also capped by --camera-pose-max-age. 0 rejects all held poses.")
    parser.add_argument("--camera-wait-timeout", type=float, default=5.0,
                        help="Startup wait for both tags before connecting to Spot; dual mode combines "
                             "fresh main-object and secondary-robot readings with saved extrinsics.")
    
    # Logging messages
    parser.add_argument("--visualize-base-command", action="store_true",
                        help="Show live clipped vx (m/s) and vtheta (rad/s) sent to ReLIC, "
                             "with 10 seconds of history in a separate desktop window.")
    parser.add_argument("-v", "--verbose", action="store_true")
    parser.add_argument("--ros-args", nargs=argparse.REMAINDER, help="Subscriber ROS arguments/remappings; place last.")
    return parser


def read_preparation_poses(camera_reader, camera_fusion=None, *, timeout_sec=None):
    """Require fresh poses, using saved extrinsics for per-tag fallback if available.

    Never estimate new extrinsics here: that belongs to define_world_pose().
    timeout_sec optionally waits for a usable pair before connecting to Spot.
    """
    from camera_tag_pose import CameraPoseUnavailable

    if timeout_sec is not None and (not np.isfinite(timeout_sec) or timeout_sec <= 0):
        raise ValueError("Camera wait timeout must be finite and positive.")
    deadline = time.monotonic() + (timeout_sec or 0.)
    while True:
        try:
            if camera_fusion is None:
                return camera_reader.read(require_fresh=True)
            sample = camera_fusion.fuse(camera_reader.read_all(require_complete=False))
            if not sample.fresh_complete:
                raise CameraPoseUnavailable("Preparation requires fresh object and robot poses, not buffered poses.")
            return sample
        except CameraPoseUnavailable:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise
            time.sleep(min(.05, remaining))


def preflight_goal_camera(args, camera_reader):
    """Validate the third-camera service/calibration before robot preparation."""
    if args.goal_source == "snapshot" and args.goal_camera == "third":
        from third_camera import ThirdCameraCalibration, ThirdCameraSnapshotClient
        calibration = ThirdCameraCalibration(args.third_camera_calibration)
        calibration.main_from_third(camera_reader.main_camera_id)
        if args.camera_tag_family != "tag36h11":
            raise ValueError("The supplied third-camera source uses tag36h11.")
        if args.goal_snapshot is None:
            ThirdCameraSnapshotClient(args.third_camera_url).check(calibration, args.goal_snapshot_timeout)
        print(f"Third-camera goal calibration: {calibration.path}; "
              f"metric_accuracy_verified={calibration.data.get('metric_accuracy_verified', False)}")


def load_goal_snapshot(args, camera_reader, camera_fusion=None):
    """Request/save the post-grasp snapshot once; reuse it for the whole session."""
    from goal_snapshot import GoalSnapshot

    main_frame = camera_reader.camera_sources.get(camera_reader.main_camera_id, camera_reader.camera_frame)
    if args.goal_camera == "third":
        from third_camera import (CAMERA_ID, CAMERA_FRAME, ThirdCameraCalibration, ThirdCameraSnapshotClient)
        sample = read_preparation_poses(camera_reader, camera_fusion, timeout_sec=args.camera_wait_timeout)
        snapshot = (GoalSnapshot.load(args.goal_snapshot) if args.goal_snapshot is not None else
                    ThirdCameraSnapshotClient(args.third_camera_url).snapshot(
                        args.camera_object_tag_id, sample.object.tag_size_m, args.goal_snapshot_timeout))
        snapshot.check_identity(camera_id=CAMERA_ID, camera_frame=CAMERA_FRAME,
                                tag_id=args.camera_object_tag_id, family=args.camera_tag_family)
        if not np.isclose(snapshot.tag_size_m, sample.object.tag_size_m, rtol=0., atol=1e-8):
            raise ValueError("L515 snapshot tag size differs from the live FLIR object tag size.")
        snapshot = ThirdCameraCalibration(args.third_camera_calibration).attach_main_frame(
            snapshot, camera_reader.main_camera_id, main_frame)
    else:
        snapshot = (GoalSnapshot.load(args.goal_snapshot) if args.goal_snapshot is not None else
                    GoalSnapshot.from_wire(camera_reader.request_goal_snapshot(args.goal_snapshot_timeout)))
        snapshot.check_identity(camera_id=camera_reader.main_camera_id, camera_frame=main_frame,
                                tag_id=args.camera_object_tag_id, family=args.camera_tag_family)
        if snapshot.metadata.get("goal_frame_conversion"):
            raise ValueError("Use --goal-camera third for snapshots with a third-camera frame conversion.")
    snapshot = GoalSnapshot.load(snapshot.save(args.goal_snapshot_dir))
    # Preserve both calibrations: the picker uses the snapshot-camera intrinsics;
    # goal submission uses its saved conversion into the FLIR main frame.
    if args.camera_dual and args.camera_extrinsics.is_file():
        snapshot.path.with_name("camera_extrinsics.json").write_bytes(args.camera_extrinsics.read_bytes())
    if args.goal_camera == "third":
        snapshot.path.with_name("third_camera_calibration.json").write_bytes(args.third_camera_calibration.read_bytes())
    print(f"Goal snapshot saved to {snapshot.path}")
    return snapshot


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


def run_policy(env, policy, steps, goal_stop_distance, goal_stop_angular_distance=10., *,
               stop_on_goal=False, stop_requested=None):
    """After reaching both XY/yaw thresholds, keep ReLIC active with a standing hold."""
    hold_action = None
    angular_tolerance = np.deg2rad(goal_stop_angular_distance)
    with torch.inference_mode():
        obs = env.get_observations()
        for step in range(steps):
            if stop_requested is not None and stop_requested():
                return "stopped"
            distance, yaw_error = goal_errors(obs)
            if (hold_action is None and goal_stop_distance > 0 and goal_stop_angular_distance > 0
                    and distance < goal_stop_distance and yaw_error < angular_tolerance):
                # Arm actions are offsets from the startup grasp reference, not
                # incremental movements. Keep the last executed offset: zeroing
                # the whole action would instead send the arm back to that reference.
                hold_action = standing_hold_action(env)
                print(f"Goal reached: XY error={distance:.3f} m < {goal_stop_distance:.3f} m; "
                      f"yaw error={np.rad2deg(yaw_error):.2f} deg < {goal_stop_angular_distance:g} deg. "
                      "Holding ReLIC stand with zero base commands and the last arm target "
                      + ("before the next goal." if stop_on_goal else "for the remaining steps."))
            action = policy(obs) if hold_action is None else hold_action
            # Keep the existing decimation, camera freshness checks and cleanup.
            obs = env.step(action)
            if stop_on_goal and hold_action is not None:
                return "goal_reached"
        if stop_on_goal and hold_action is None:
            # Include the observation produced by the final permitted action.
            distance, yaw_error = goal_errors(obs)
            if (goal_stop_distance > 0 and goal_stop_angular_distance > 0
                    and distance < goal_stop_distance and yaw_error < angular_tolerance):
                env.step(standing_hold_action(env))
                return "goal_reached"
    return "goal_reached" if hold_action is not None else "step_limit"


def run_goal_session(env, policy, picker, first_selection, args):
    """Execute successive camera-frame targets; keep ReLIC standing between them."""
    global GOAL_POSE_WORLD
    selection = first_selection
    goal_index = 0
    with torch.inference_mode():
        while picker.is_open:
            if selection is None:
                selection = picker.poll_goal()
                if selection is None:
                    env.step(standing_hold_action(env))
                    continue
            goal_index += 1
            selection.save_cycle(goal_index)
            picker.set_status(f"Moving chair to goal {goal_index}…", busy=True)
            GOAL_POSE_WORLD = tuple(env.set_camera_goal(selection.main_camera_T_goal))
            selection.save_cycle(goal_index, camera_T_world=env.camera_T_world,
                                 goal_pose_world=GOAL_POSE_WORLD)
            print(f"Goal {goal_index}: current tag defines the world; GOAL_POSE_WORLD = {GOAL_POSE_WORLD}")
            result = run_policy(env, policy, args.steps, args.goal_stop_distance,
                                args.goal_stop_angular_distance, stop_on_goal=True,
                                stop_requested=lambda: not picker.is_open)
            # A step limit also ends in an explicit hold before accepting another
            # target. Reaching it must never be reported as reaching the goal.
            if result != "stopped":
                env.step(standing_hold_action(env))
            selection.save_cycle(goal_index, camera_T_world=env.camera_T_world,
                                 goal_pose_world=GOAL_POSE_WORLD, result=result)
            if result == "stopped":
                break
            message = (f"Goal {goal_index} reached. Select another target in the same snapshot."
                       if result == "goal_reached" else
                       f"Goal {goal_index}: step limit reached; standing hold. Select another target or retry.")
            picker.set_status(message, busy=False)
            selection = None


def main(args):
    global GOAL_POSE_WORLD
    if args.steps <= 0:
        raise ValueError("--steps must be positive.")
    if not np.isfinite(args.goal_stop_distance) or args.goal_stop_distance < 0:
        raise ValueError("--goal-stop-distance must be finite and non-negative.")
    if not np.isfinite(args.goal_stop_angular_distance) or args.goal_stop_angular_distance < 0:
        raise ValueError("--goal-stop-angular-distance must be finite and non-negative.")
    if not np.isfinite(args.pregrasp_position_tolerance) or args.pregrasp_position_tolerance < 0:
        raise ValueError("--pregrasp-position-tolerance must be finite and non-negative.")
    if not np.isfinite(args.camera_max_skew) or args.camera_max_skew <= 0:
        raise ValueError("--camera-max-skew must be finite and positive.")
    if not np.isfinite(args.goal_max_distance) or args.goal_max_distance <= 0:
        raise ValueError("--goal-max-distance must be finite and positive.")
    if not np.isfinite(args.goal_negative_max_distance) or args.goal_negative_max_distance <= 0:
        raise ValueError("--goal-negative-max-distance must be finite and positive.")
    if not np.isfinite(args.goal_snapshot_timeout) or args.goal_snapshot_timeout <= 0:
        raise ValueError("--goal-snapshot-timeout must be finite and positive.")
    if args.goal_source == "fixed" and args.goal_snapshot is not None:
        raise ValueError("--goal-snapshot requires --goal-source snapshot.")
    camera_reader = robot = lease = low_level = base_command_visualizer = picker = None
    started = False
    try:
        if args.visualize_base_command:
            from base_command_visualizer import BaseCommandVisualizer
            # Check GUI availability before connecting to or preparing Spot.
            base_command_visualizer = BaseCommandVisualizer()
        # Step 0: Load the camera readings
        if args.camera_object_tag_id is None or args.camera_robot_tag_id is None:
            raise ValueError("Camera input requires --camera-object-tag-id and --camera-robot-tag-id.")
        from camera_tag_pose import CameraTagPoseSubscriber
        camera_reader = CameraTagPoseSubscriber(
            object_tag_id=args.camera_object_tag_id,
            robot_tag_id=args.camera_robot_tag_id,
            max_age_s=args.camera_pose_max_age,
            max_hold_age_s=args.camera_pose_hold_max_age,
            tag_family=args.camera_tag_family,
            camera_frame=args.camera_frame_id,
            topic=args.camera_tags_topic,
            camera_sources=({serial:f"{args.camera_frame_id.removesuffix('_optical_frame')}_{serial}_optical_frame"
                             for serial in ("19476401","21440326")} if args.camera_dual else None),
            main_camera_ip=args.camera_main_ip,
            ros_args=['--ros-args', *args.ros_args] if args.ros_args is not None else [],
        )
        main_id = camera_id_for_address(args.camera_main_ip)
        secondary_ip = next(ip for serial, ip in CAMERA_ADDRESSES.items() if serial != main_id)
        preparation_fusion = None
        if args.camera_dual:
            from camera_pose_fusion import MainCameraPoseFusion
            saved_fusion = MainCameraPoseFusion(
                args.camera_main_ip, secondary_ip, camera_reader.camera_sources,
                extrinsics_path=args.camera_extrinsics, max_skew_s=args.camera_max_skew)
            if saved_fusion.main_T_secondary is None:
                raise ValueError('Dedicated dual-camera tracking requires an existing --camera-extrinsics file '
                                 '(default camera_extrinsics.json). Separate object/robot views cannot '
                                 'estimate shared-tag extrinsics.')
            preparation_fusion = saved_fusion
        selection = None
        
        read_preparation_poses(camera_reader, preparation_fusion, timeout_sec=args.camera_wait_timeout)
        preflight_goal_camera(args, camera_reader)
        # Load before touching hardware; the export includes actor normalization.
        policy = torch.jit.load(args.high_level_policy, map_location="cpu").eval()
        from robot import SPOT, SpotReLICEnvPLAY, HighLevelSpotEnv, OBS_TERMS

        read_preparation_poses(camera_reader, preparation_fusion)  # Loading weights may have taken time.
        
        # Stage 1: Prepare the robot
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
        # Keep the existing SDK/MPC approach and grasp sequence in both modes.
        robot.robot.logger.info("Moving to the location to detect the apriltag.")
        calibration_tags = read_preparation_poses(camera_reader, preparation_fusion)
        pose = robot.get_body_T_AprilTag(
            tag_id=args.camera_robot_tag_id,
            tag_size_m=calibration_tags.robot.tag_size_m,
            tag_family=args.camera_tag_family,
            joint_positions=joint_positions,
        )
        if not robot._arm_stow(timeout_sec=10.0): # Move the arm back
            raise RuntimeError("Arm stow did not complete; skipping self-right and requesting power-off.")
        
        # Obtain the pose of the robot & the object
        camera_tag_poses = read_preparation_poses(camera_reader, preparation_fusion)
        object_tag_pose = camera_tag_poses.object
        robot_tag_pose = camera_tag_poses.robot
        # The pre-grasping location (in object frame)
        
        # Pregrasp location for RB chair
        pregrasp_location = np.array([
            [-1, 0, 0, 1.0],
            [0, -1, 0, 0],
            [0, 0, 1, 0],
            [0, 0, 0, 1]
        ])
        
        # Pregrasp location for articulated chair
        # pregrasp_location = np.array([
        #     [1.0, 0, 0, -1.0],
        #     [0, 1, 0, 0],
        #     [0, 0, 1, 0],
        #     [0, 0, 0, 1]
        # ])
        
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
        robot.arm_joint_control([0.0, -1.64, 1.87, 0.0, 1.04, 0.0, -0.9])
        time.sleep(1)
        robot.close_gripper()  # Includes the existing 0.5-second closing wait.
        started = True
        
        if args.goal_source == "snapshot":
            from goal_picker import SnapshotGoalPicker
            # The L515 service waits for a new matched image after this request.
            # Its goal-frame conversion maps selected poses into the FLIR main frame.
            snapshot = load_goal_snapshot(args, camera_reader, preparation_fusion)
            read_preparation_poses(camera_reader, preparation_fusion, timeout_sec=args.camera_wait_timeout)
            picker = SnapshotGoalPicker(snapshot, max_distance_m=args.goal_max_distance,
                                        negative_max_distance_m=args.goal_negative_max_distance,
                                        allow_positive=args.goal_axis_direction == "both")
            selection = picker.wait_for_goal()
            if selection is None:
                return
            selection.save_cycle(1)  # Record camera target before policy execution.
            picker.set_status("Starting the chair-movement controller…", busy=True)
        
        if picker is not None and not picker.is_open:
            return
        
        
        # Stage 2: Run the policy
        # Loads the same pretrained_relic/policy.pt as zero_agent_ReLIC_spot.py.
        low_level = SpotReLICEnvPLAY(
            robot, enable_latency_reporting=False,
            enable_observation_logging=False, enable_policy_trace_logging=False,
        )
        env = HighLevelSpotEnv(robot, low_level, GOAL_POSE_WORLD, camera_pose_reader=camera_reader,
                               main_camera_ip=args.camera_main_ip, secondary_camera_ip=secondary_ip,
                               camera_extrinsics_path=args.camera_extrinsics, camera_max_skew_s=args.camera_max_skew,
                               base_command_visualizer=base_command_visualizer)
        if picker is None:
            env.define_world_pose()
            run_policy(env, policy, args.steps, args.goal_stop_distance, args.goal_stop_angular_distance)
        else:
            run_goal_session(env, policy, picker, selection, args)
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
                    try:
                        if base_command_visualizer is not None:
                            base_command_visualizer.close()
                    finally:
                        if picker is not None:
                            picker.close()


if __name__ == "__main__":
    main(build_parser().parse_args())
