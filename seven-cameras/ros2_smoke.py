#!/usr/bin/env python3
"""Bounded real ROS 2/HTTP integration check using synthetic data only.

Run in an existing ROS environment. Opens no cameras; uses a random test-only
topic namespace and a loopback HTTP server. Total runtime is bounded to 20 s.
"""
import copy
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time
import uuid
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

os.environ.setdefault('ROS_LOCALHOST_ONLY', '1')
os.environ.setdefault('ROS_DOMAIN_ID', '221')
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String

from ros2_core import demo_packet

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent))
from camera_fleet_pose import CameraFleetPoseSubscriber
from camera_tag_pose import CameraPoseUnavailable


def main():
    cfg = json.loads((ROOT/'config.json').read_text()); bundle = json.loads((ROOT/cfg['calibration']).read_text())
    state = dict(phase='fresh', sequence=0, last=None)
    lock = threading.Lock()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_): pass
        def do_GET(self):
            with lock:
                if state['phase'] == 'fresh':
                    state['sequence'] += 1
                    state['last'] = demo_packet(bundle, cfg['profiles']['original-200-120'], 'original-200-120', 'flir-5mp', state['sequence'])
                packet = copy.deepcopy(state['last'])
                if state['phase'] == 'stopped': packet['state'] = 'stopped'
                data = json.dumps(packet).encode()
            self.send_response(200); self.send_header('Content-Length', str(len(data))); self.end_headers(); self.wfile.write(data)

    server = ThreadingHTTPServer(('127.0.0.1', 0), Handler); server.daemon_threads = True
    thread = threading.Thread(target=server.serve_forever, daemon=True); thread.start()
    namespace = '/xun_bridge_test_'+uuid.uuid4().hex[:10]
    rclpy.init(); node = Node('xun_bridge_test_listener'); poses = {'object': [], 'robot': []}; statuses = []
    subscriptions = []
    for role in poses:
        subscriptions.append(node.create_subscription(PoseStamped, namespace+'/'+role+'/pose',
                             lambda msg, role=role: poses[role].append(msg), 10))
    subscriptions.append(node.create_subscription(String, namespace+'/status', lambda msg: statuses.append(json.loads(msg.data)), 10))
    planner = CameraFleetPoseSubscriber(topic=namespace+'/status')
    proc = None
    def until(predicate, seconds):
        deadline = time.monotonic()+seconds
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.02)
            if proc is not None and proc.poll() is not None:
                raise RuntimeError('Bridge exited early: '+str(proc.returncode))
            if predicate(): return
        raise AssertionError('ROS smoke condition timed out')
    try:
        proc = subprocess.Popen([sys.executable, str(ROOT/'ros2_bridge.py'), '--url', f'http://127.0.0.1:{server.server_port}',
                                 '--namespace', namespace, '--seconds', '20'], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        until(lambda: all(len(v) >= 3 for v in poses.values()) and statuses and statuses[-1]['targets']['object']['valid'], 10)
        pair = planner.wait_for_pose(2., require_fresh=True)
        assert abs(pair.object.T_camera_tag[0, 3]-.2) < 1e-8
        assert pair.robot.tag_id == 1 and pair.camera_id == '19476401'
        for role, x in [('object', .2), ('robot', -.2)]:
            msg = poses[role][-1]
            assert msg.header.frame_id == 'flir_camera_optical_frame'
            assert abs(msg.pose.position.x-x) < 1e-8 and abs(msg.pose.position.z-2) < 1e-8
            assert abs(msg.pose.orientation.w-1) < 1e-8
        with lock: state['phase'] = 'repeat'
        until(lambda: statuses and not statuses[-1]['targets']['object']['valid'], 2)
        try:
            planner.read()
        except CameraPoseUnavailable:
            pass
        else:
            # Let the independent subscriber process the invalid heartbeat.
            time.sleep(.1)
            try: planner.read()
            except CameraPoseUnavailable: pass
            else: raise AssertionError('Planner reused an expired selected pose')
        counts = {k: len(v) for k, v in poses.items()}
        end = time.monotonic()+.4
        while time.monotonic() < end: rclpy.spin_once(node, timeout_sec=.02)
        assert counts == {k: len(v) for k, v in poses.items()}, 'Repeated/stale input republished as fresh'
        with lock: state['phase'] = 'fresh'
        until(lambda: all(len(poses[k]) > counts[k] for k in poses), 2)
        assert planner.wait_for_pose(2., require_fresh=True).complete
        with lock: state['phase'] = 'stopped'
        until(lambda: statuses[-1]['targets']['object']['reason'] == 'source_stopped', 2)
        result = dict(state='passed', actual_ros_dds=True, synthetic_http=True, camera_opened=False,
                              object_messages=len(poses['object']), robot_messages=len(poses['robot']),
                              checks=['main-frame transform', 'both roles and sizes', 'real PoseStamped/status transport',
                                      'unchanged-frame expiry/deduplication', 'fresh-frame recovery', 'stopped-source invalidity',
                                      'planner atomic-topic receipt/expiry/recovery', 'clean bridge shutdown'])
    finally:
        if proc:
            proc.terminate()
            try: output, _ = proc.communicate(timeout=4)
            except subprocess.TimeoutExpired: proc.kill(); output, _ = proc.communicate()
        planner.close()
        node.destroy_node(); rclpy.shutdown(); server.shutdown(); server.server_close(); thread.join(2)
        if proc and proc.returncode != 0:
            raise AssertionError('Bridge did not shut down cleanly: '+str(proc.returncode)+'\n'+output[-4000:])
    print(json.dumps(result))


if __name__ == '__main__':
    main()
