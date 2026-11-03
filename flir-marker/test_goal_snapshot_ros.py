"""Real ROS service delivery of snapshot PNG/calibration, without camera or Spot I/O."""

from pathlib import Path
import sys
import threading
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
if "/usr/lib/python3/dist-packages" not in sys.path:
    sys.path.append("/usr/lib/python3/dist-packages")
from camera_tag_pose import CameraPoseUnavailable, CameraTagPoseSubscriber
from goal_snapshot import GoalSnapshot, encode_snapshot
from goal_snapshot_capture import register_snapshot_service

try:
    import rclpy
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions
    from std_srvs.srv import Trigger
    from flir_tag_msgs.msg import TagPoseArray
    ROS_AVAILABLE = True
except ImportError:
    ROS_AVAILABLE = False


@unittest.skipUnless(ROS_AVAILABLE, "Source ROS Jazzy and flir_tag_msgs first")
class SnapshotServiceTests(unittest.TestCase):
    def test_png_and_calibration_cross_real_service_and_capture_errors_reach_client(self):
        import os
        topic = f"/flir/goal_snapshot_test_{os.getpid()}/tags"
        k = [[500., 0., 320.], [0., 500., 240.], [0., 0., 1.]]
        calibration = dict(K=k, distortion=[0.] * 5, model="opencv_pinhole_radtan", image_size=[640, 480],
                           accepted=True, quality_checks={"synthetic": True}, serial="19476401")
        transform = np.eye(4)
        transform[:3, :3] = np.diag([1., -1., -1.])
        transform[2, 3] = 2.
        pose = dict(valid=True, family="tag36h11", tag_id=7, tag_size_m=.2,
                    corners_px=[[295., 215.], [345., 215.], [345., 265.], [295., 265.]],
                    T_camera_tag=transform.tolist())
        # A high-entropy PNG exercises multi-fragment delivery, not just tiny metadata.
        image = np.random.default_rng(42).integers(0, 256, (480, 640, 3), dtype=np.uint8)
        wire = encode_snapshot(image, calibration, pose, camera_id="19476401", camera_frame="camera_optical",
                               stamp_ns=123456789, frame_number=42)
        context = rclpy.Context()
        rclpy.init(args=[], context=context, signal_handler_options=SignalHandlerOptions.NO)
        node = Node("goal_snapshot_test", context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        capture = Mock(return_value=wire)
        register_snapshot_service(NS(node=node, tags_topic=topic), capture)
        stop = threading.Event()

        def spin():
            while not stop.is_set():
                executor.spin_once(timeout_sec=.02)

        thread = threading.Thread(target=spin, daemon=True)
        thread.start()
        try:
            with CameraTagPoseSubscriber(7, 9, topic=topic, camera_frame="camera_optical") as reader:
                loaded = GoalSnapshot.from_wire(reader.request_goal_snapshot(timeout_sec=10.))
                np.testing.assert_array_equal(loaded.image, image)
                np.testing.assert_array_equal(loaded.k, k)
                self.assertEqual(loaded.metadata["camera_frame_number"], 42)
                capture.side_effect = RuntimeError("object tag not visible")
                with self.assertRaisesRegex(CameraPoseUnavailable, "object tag not visible"):
                    reader.request_goal_snapshot(timeout_sec=5.)
                self.assertTrue(thread.is_alive())
        finally:
            stop.set()
            thread.join(timeout=2.)
            executor.shutdown(timeout_sec=.5)
            node.destroy_node()
            context.try_shutdown()


if __name__ == "__main__":
    unittest.main()
