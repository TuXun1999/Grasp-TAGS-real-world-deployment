#!/usr/bin/env python3
"""Record raw FLIR ROS messages, including failed detections, without using Spot."""
import argparse
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import sys
import time


def stamp_ns(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def describe_message(message, now_ns, max_age=.5, hold_max_age=.5):
    """Show raw detection flags and timing; never discard an input message."""
    result = []
    for camera in message.cameras if hasattr(message, 'cameras') else [message]:
        frame_stamp = stamp_ns(camera.header.stamp)
        frame_age = (now_ns - frame_stamp) / 1e9 if frame_stamp else None
        tags = {}
        for category in ('object', 'robot'):
            records = [tag for tag in camera.tags if tag.category == category]
            if len(records) != 1:
                tags[category] = {'state': 'NO RECORD' if not records else 'DUPLICATE RECORDS'}
                continue
            tag = records[0]
            measurement = stamp_ns(tag.measurement_stamp)
            age = (now_ns - measurement) / 1e9 if measurement else None
            state = 'DETECTED' if tag.detected else 'BUFFERED' if tag.buffered else 'MISSING'
            if not (tag.detected or tag.buffered) and tag.reason == 'NOT TRACKED BY THIS CAMERA':
                state = 'NOT TRACKED'
            if tag.detected and tag.buffered:
                state = 'INVALID FLAGS'
            elif tag.detected or tag.buffered:
                limit = min(max_age, hold_max_age) if tag.buffered else max_age
                if frame_age is None or not 0 <= frame_age <= max_age:
                    state += ' / STALE OR INVALID CAMERA STAMP'
                if age is None or not 0 <= age <= limit or (tag.buffered and hold_max_age == 0):
                    state += ' / EXPIRED OR INVALID MEASUREMENT'
            tags[category] = dict(tag_id=tag.tag_id, detected=tag.detected,
                                  buffered=tag.buffered, measurement_age_s=age,
                                  state=state, reason=tag.reason)
        result.append(dict(camera_id=camera.camera_id, frame_id=camera.header.frame_id,
                           camera_frame_number=camera.camera_frame_number,
                           camera_age_s=frame_age, tags=tags))
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic', default='/flir/tag36h11/tags')
    parser.add_argument('--single-camera', action='store_true',
                        help='Read TagPoseArray instead of the default MultiCameraTagPoseArray.')
    parser.add_argument('--out', type=Path, default=Path('logs') /
                        datetime.now(timezone.utc).strftime('camera_topics_%Y%m%dT%H%M%S.%fZ.jsonl'))
    parser.add_argument('--seconds', type=float, default=0., help='0 records until Ctrl-C.')
    parser.add_argument('--max-age', type=float, default=.5, help='Diagnostic camera/pose age limit in seconds; default 0.5.')
    parser.add_argument('--hold-max-age', type=float, default=.5, help='Diagnostic buffered-pose age limit in seconds; default 0.5.')
    parser.add_argument('--ros-args', nargs=argparse.REMAINDER)
    args = parser.parse_args(argv)
    for name in ('seconds', 'max_age', 'hold_max_age'):
        value = getattr(args, name)
        if not math.isfinite(value) or value < 0 or (name == 'max_age' and value == 0):
            parser.error(f'{name} must be finite and {"positive" if name == "max_age" else "nonnegative"}')

    # Match the deployment environment without importing the camera or Spot code.
    if '/usr/lib/python3/dist-packages' not in sys.path:
        sys.path.append('/usr/lib/python3/dist-packages')
    try:
        import rclpy
        from rclpy.executors import ExternalShutdownException
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        from rosidl_runtime_py.convert import message_to_ordereddict
        from flir_tag_msgs.msg import MultiCameraTagPoseArray, TagPoseArray
    except ImportError as exc:
        parser.exit(1, 'Source ROS Jazzy and flir-marker/ros_interfaces/install/share/'
                    f'flir_tag_msgs/local_setup.bash in the deployment environment.\n{exc}\n')

    message_type = TagPoseArray if args.single_camera else MultiCameraTagPoseArray
    type_name = 'flir_tag_msgs/msg/' + message_type.__name__
    args.out.parent.mkdir(parents=True, exist_ok=True)
    # Exclusive creation protects previous trial recordings. Flush each JSON line.
    with args.out.open('x', buffering=1) as output:
        rclpy.init(args=['--ros-args', *args.ros_args] if args.ros_args is not None else [])
        node = None
        count, latest, received_monotonic = 0, None, None
        started = time.monotonic()

        def receive(message):
            nonlocal count, latest, received_monotonic
            now = time.time_ns()
            received_monotonic = time.monotonic()
            row = dict(sequence=count + 1, received_time_ns=now,
                       received_time_utc=datetime.fromtimestamp(now / 1e9, timezone.utc).isoformat(),
                       topic=args.topic, message_type=type_name,
                       summary=describe_message(message, now, args.max_age, args.hold_max_age),
                       message=message_to_ordereddict(message))
            output.write(json.dumps(row) + '\n')
            count += 1
            latest = message

        def report():
            if latest is None:
                print(f'Waiting for {args.topic} ({type_name}); no messages received.', flush=True)
                return
            print(f'{count} messages saved | last reception {time.monotonic() - received_monotonic:.3f}s ago')
            for camera in describe_message(latest, time.time_ns(), args.max_age, args.hold_max_age):
                print(f"  camera {camera['camera_id']} | frame age={camera['camera_age_s']}s")
                for category, tag in camera['tags'].items():
                    print(f"    {category}[{tag.get('tag_id', '?')}]: {tag['state']} | "
                          f"measurement age={tag.get('measurement_age_s')}s | {tag.get('reason', '')}")
            sys.stdout.flush()

        try:
            node = rclpy.create_node('flir_camera_topic_logger')
            qos = QoSProfile(depth=100, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)
            node.create_subscription(message_type, args.topic, receive, qos)
            node.create_timer(1., report)
            print(f'Recording {args.topic} ({type_name}) to {args.out.resolve()}', flush=True)
            while rclpy.ok() and (args.seconds == 0 or time.monotonic() - started < args.seconds):
                rclpy.spin_once(node, timeout_sec=.1)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        finally:
            if node is not None:
                node.destroy_node()
            rclpy.try_shutdown()
            print(f'Saved {count} messages to {args.out.resolve()}', flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
