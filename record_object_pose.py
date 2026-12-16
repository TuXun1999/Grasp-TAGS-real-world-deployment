"""Record the current object-tag pose in the fixed main-camera world reference.

Run the camera launcher and ROS bridge first. This tool requires only a fresh
object detection, and never connects to or commands the robot.
"""

import argparse
from pathlib import Path
import time

import numpy as np

from object_goal import DEFAULT_GOAL_POSE_PATH, save_goal_pose


def build_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=DEFAULT_GOAL_POSE_PATH,
                        help="JSON goal file; default: %(default)s.")
    parser.add_argument("--overwrite", action="store_true", help="Replace an existing output file.")
    parser.add_argument("--object-id", help="Optional object key to bind this goal to one planner object.")
    parser.add_argument("--camera-main", default="flir-5mp",
                        choices=("flir-5mp", "flir-12mp", "kinect-1", "kinect-2", "d415-1083", "d415-8342", "l515"))
    parser.add_argument("--camera-frame-id", default=None)
    parser.add_argument("--camera-profile", choices=("original-200-120", "print-175-110"), default="print-175-110")
    parser.add_argument("--camera-tags-topic", default="/camera_fleet/status")
    parser.add_argument("--camera-pose-max-age", type=float, default=.25)
    parser.add_argument("--camera-max-skew", type=float, default=.1)
    parser.add_argument("--camera-wait-timeout", type=float, default=5., help="Seconds to wait for a fresh object pose.")
    parser.add_argument("--ros-args", nargs=argparse.REMAINDER, help="ROS arguments/remappings; place last.")
    return parser


def wait_for_object_pose(reader, timeout_sec):
    """The reader checks heartbeat and per-tag expiry, even for partial reads."""
    from camera_tag_pose import CameraPoseUnavailable

    if not np.isfinite(timeout_sec) or timeout_sec <= 0:
        raise ValueError("--camera-wait-timeout must be finite and positive.")
    deadline = time.monotonic() + timeout_sec
    while True:
        try:
            sample = reader.read_object_sample()
            if sample.object.detected and not sample.object.buffered and sample.object.T_camera_tag is not None:
                return sample
            raise CameraPoseUnavailable(f"Object tag unavailable: {sample.object.reason}")
        except CameraPoseUnavailable as exc:
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise CameraPoseUnavailable(f"Timed out waiting for a fresh object pose: {exc}") from exc
            time.sleep(min(.05, remaining))


def main(args):
    if not np.isfinite(args.camera_wait_timeout) or args.camera_wait_timeout <= 0:
        raise ValueError("--camera-wait-timeout must be finite and positive.")
    output = args.output.expanduser().resolve()
    if output.exists() and not args.overwrite:
        raise FileExistsError(f"Goal file already exists: {output}. Choose another --output or use --overwrite.")
    from camera_fleet_pose import CameraFleetPoseSubscriber

    reader = CameraFleetPoseSubscriber(
        main_camera=args.camera_main, camera_frame=args.camera_frame_id, profile=args.camera_profile,
        topic=args.camera_tags_topic, max_age_s=args.camera_pose_max_age, max_skew_s=args.camera_max_skew,
        ros_args=['--ros-args', *args.ros_args] if args.ros_args is not None else [],
    )
    try:
        sample = wait_for_object_pose(reader, args.camera_wait_timeout)
        goal = save_goal_pose(output, reader, sample, object_id=args.object_id, overwrite=args.overwrite)
        print(f"Saved object goal: {output}\nWorld frame: {goal['world_frame']} (fixed main-camera optical frame)")
        print("T_world_object (translation in metres):")
        print(np.array2string(np.asarray(goal["T_world_object"]), precision=8, suppress_small=True))
    finally:
        reader.close()


if __name__ == "__main__":
    main(build_parser().parse_args())
