#!/usr/bin/env python3
"""Publish seven-camera HTTP observations as ROS 2 poses. No SDK or robot controls."""
import argparse
import json
from pathlib import Path
import signal
import threading
import time
from urllib.request import urlopen

from ros2_core import PoseSelector, demo_packet, quaternion

ROOT = Path(__file__).resolve().parent


class HttpReader:
    """One HTTP request in flight and one latest snapshot; ROS callbacks never wait for IO."""
    def __init__(self, url, hz):
        self.url = url.rstrip('/')+'/observations'; self.hz = hz
        self.stop = threading.Event(); self.lock = threading.Lock(); self.latest = None
        self.thread = threading.Thread(target=self.run, daemon=True)

    def run(self):
        while not self.stop.is_set():
            start = time.monotonic(); packet = None; error = None
            try:
                with urlopen(self.url, timeout=1) as response:
                    raw = response.read(2*1024**2+1)
                    if len(raw) > 2*1024**2:
                        raise ValueError('Observation response exceeds 2 MiB')
                    packet = json.loads(raw)
                    if not isinstance(packet, dict):
                        raise ValueError('Expected observation object')
            except Exception as exc:
                error = str(exc)
            end = time.monotonic()
            with self.lock:
                self.latest = (packet, error, start, end)
            self.stop.wait(max(0., 1/self.hz-(end-start)))

    def snapshot(self):
        with self.lock:
            return self.latest

    def close(self):
        self.stop.set()
        if self.thread.is_alive():
            self.thread.join(2)


class RosPublisher:
    def __init__(self, node, selector, namespace):
        from geometry_msgs.msg import PoseStamped
        from std_msgs.msg import String
        from rclpy.duration import Duration
        from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
        self.node = node; self.selector = selector; self.namespace = namespace.rstrip('/')
        self.PoseStamped = PoseStamped; self.String = String
        # A reliable publisher also connects to best-effort subscribers. One
        # volatile sample + lifespan avoids latched stale poses for late readers.
        self.qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                              durability=DurabilityPolicy.VOLATILE, lifespan=Duration(seconds=.25))
        self.status_pub = node.create_publisher(String, self.namespace+'/status', self.qos)
        self.pose_pubs = {}; self.quaternions = {}
        for role in ('object', 'robot'):
            self.publisher(self.namespace+'/'+role+'/pose')

    def publisher(self, topic):
        if topic not in self.pose_pubs:
            self.pose_pubs[topic] = self.node.create_publisher(self.PoseStamped, topic, self.qos)
        return self.pose_pubs[topic]

    def pose(self, topic, value, frame):
        msg = self.PoseStamped(); msg.header.frame_id = frame
        msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(value['stamp_ns'], 10**9)
        t = value['T_main_tag']; p = msg.pose.position; p.x, p.y, p.z = (t[i][3] for i in range(3))
        q = quaternion(t); previous = self.quaternions.get(topic)
        if previous and sum(a*b for a, b in zip(previous, q)) < 0:
            q = [-x for x in q]
        self.quaternions[topic] = q
        msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z, msg.pose.orientation.w = q
        self.publisher(topic).publish(msg)

    def publish(self, status, raw, updates):
        status = dict(status, published_ros_ns=self.node.get_clock().now().nanoseconds)
        for value in raw:
            self.pose(self.namespace+'/cameras/'+value['camera'].replace('-', '_')+'/tag_'+str(value['tag_id'])+'/pose', value, status['frame_id'])
        for value in updates:
            self.pose(self.namespace+'/'+value['role']+'/pose', value, status['frame_id'])
        self.status_pub.publish(self.String(data=json.dumps(status, allow_nan=False)))


def parse_args(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--url', default='http://127.0.0.1:8788')
    p.add_argument('--main-camera', default='flir-5mp')
    p.add_argument('--object-camera', default=''); p.add_argument('--robot-camera', default='')
    p.add_argument('--profile', choices=['original-200-120', 'print-175-110'], default='original-200-120')
    p.add_argument('--namespace', default=None)
    p.add_argument('--poll-hz', type=float, default=30.)
    p.add_argument('--max-age-ms', type=float, default=250.)
    p.add_argument('--max-skew-ms', type=float, default=100.,
                   help='Maximum object/robot timestamp difference when selecting a pair; '
                        'match the planner camera-max-skew (in seconds). Default: 100 ms.')
    p.add_argument('--seconds', type=float, default=3600.)
    p.add_argument('--demo', action='store_true', help='Synthetic poses, no HTTP or hardware; separate namespace')
    p.add_argument('--check', action='store_true', help='Check local ROS imports/calibration; no camera/network access')
    a, ros_args = p.parse_known_args(argv)
    if not all(__import__('math').isfinite(x) for x in (a.poll_hz, a.seconds, a.max_age_ms, a.max_skew_ms)):
        p.error('Rates/durations must be finite')
    if (not 1 <= a.poll_hz <= 60 or not 0 < a.seconds <= 3600
            or not 1 <= a.max_age_ms <= 250 or not 1 <= a.max_skew_ms <= 250):
        p.error('poll-hz 1..60, seconds >0..3600, max-age-ms 1..250, max-skew-ms 1..250')
    a.namespace = a.namespace or ('/camera_fleet_demo' if a.demo else '/camera_fleet')
    import re
    if not re.fullmatch(r'/[A-Za-z_][A-Za-z0-9_]*(/[A-Za-z_][A-Za-z0-9_]*)*', a.namespace):
        p.error('Namespace must be a valid absolute ROS topic prefix')
    if ros_args and ros_args[0] != '--ros-args':
        p.error('Unrecognized arguments: '+' '.join(ros_args))
    return a, ros_args


def main(argv=None):
    a, ros_args = parse_args(argv)
    config = json.loads((ROOT/'config.json').read_text())
    bundle = json.loads((ROOT/config['calibration']).read_text()); sizes = config['profiles'][a.profile]
    selector = PoseSelector(bundle, sizes, a.profile, a.main_camera, a.max_age_ms/1000,
                            dict(object=a.object_camera, robot=a.robot_camera),
                            max_pair_skew=a.max_skew_ms/1000)
    try:
        import rclpy
        from rclpy.node import Node
        from rclpy.executors import ExternalShutdownException
        from rclpy.signals import SignalHandlerOptions
        from geometry_msgs.msg import PoseStamped
        from std_msgs.msg import String
    except ImportError as exc:
        raise SystemExit('Source your ROS 2 environment and use its Python (bash run-ros2). '+str(exc))
    if a.check:
        print(json.dumps(dict(state='offline_check_passed', ros_distro=__import__('os').environ.get('ROS_DISTRO'),
                              calibration_id=bundle['id'], main_camera=a.main_camera, camera_opened=False)))
        return
    # Own termination so the rcl context stays valid until callbacks/HTTP are
    # quiescent. rclpy's async SIGTERM shutdown can invalidate an active wait set.
    stopping = threading.Event()
    rclpy.init(args=ros_args, signal_handler_options=SignalHandlerOptions.NO)
    old_signals = {sig: signal.getsignal(sig) for sig in (signal.SIGINT, signal.SIGTERM)}
    for sig in old_signals:
        signal.signal(sig, lambda *_: stopping.set())
    node = Node('seven_camera_pose_bridge')
    reader = None if a.demo else HttpReader(a.url, a.poll_hz)
    publisher = None
    try:
        if node.get_parameter('use_sim_time').value:
            raise ValueError('Physical camera receipt estimates require use_sim_time=false')
        publisher = RosPublisher(node, selector, a.namespace)
        start = time.monotonic(); initial_ros = node.get_clock().now().nanoseconds; sequence = 0
        if reader:
            reader.thread.start()

        def tick():
            nonlocal sequence
            now = time.monotonic(); ros_ns = node.get_clock().now().nanoseconds
            if abs((ros_ns-initial_ros)/1e9-(now-start)) > .1:
                raise RuntimeError('Local ROS clock jumped >100 ms; restart bridge to establish a new epoch')
            if a.demo:
                sequence += 1; packet = demo_packet(bundle, sizes, a.profile, a.main_camera, sequence); age = 0.; error = None
            else:
                item = reader.snapshot()
                packet, error, sent, received = item if item else (None, 'waiting_for_dashboard', now, now)
                age = max(0., now-sent)  # Includes this HTTP round trip and latest-slot residence.
            try:
                if error or packet is None:
                    packet = dict(state='unavailable', errors=[str(error)])
                status, raw, updates = selector.process(packet, ros_ns, now, age)
            except (ValueError, TypeError, KeyError, OverflowError) as exc:
                status, raw, updates = selector.process(dict(state='unavailable', errors=[str(exc)]), ros_ns, now)
            publisher.publish(dict(status, demo=a.demo), raw, updates)

        timer = node.create_timer(1/a.poll_hz, tick)
        print(json.dumps(dict(state='publishing', namespace=a.namespace, main_camera=a.main_camera,
                              demo=a.demo, topics=[a.namespace+'/'+v for v in ('object/pose', 'robot/pose', 'status')])), flush=True)
        while rclpy.ok() and not stopping.is_set() and time.monotonic()-start < a.seconds:
            rclpy.spin_once(node, timeout_sec=.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if reader:
            reader.close()
        if rclpy.ok() and publisher is not None:
            status, raw, updates = selector.process(dict(state='stopped'), node.get_clock().now().nanoseconds, time.monotonic())
            publisher.publish(dict(status, demo=a.demo), raw, updates)
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        for sig, handler in old_signals.items():
            signal.signal(sig, handler)


if __name__ == '__main__':
    main()
