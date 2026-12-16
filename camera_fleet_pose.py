"""One-topic ROS 2 reader for seven-cameras/ros2_bridge.py.

The bridge's status message includes both selected transforms, their original
measurement stamps, sizes and source identities. Reading that atomic message
avoids combining PoseStamped messages with a different selection/status update.
No camera SDK, custom ROS interface, HTTP client or robot connection is needed.
"""

from dataclasses import replace
from datetime import datetime, timezone
import hashlib
import json
import math
from pathlib import Path
import sys
import threading
import time

import numpy as np

from camera_tag_pose import (
    CameraPoseUnavailable, CameraTagPose, CameraTagPoseArray, CameraTagPoseSubscriber,
)

ROOT = Path(__file__).resolve().parent / "seven-cameras"
TAG_CONVENTION = "x_right_y_up_z_out"


class CameraFleetPoseSubscriber(CameraTagPoseSubscriber):
    """Reuse the existing reader lifecycle and return its CameraTagPoseArray API.

    camera_sources is empty deliberately: transforms are ALREADY in the main
    frame, so HighLevelSpotEnv must not apply the legacy two-camera fusion again.
    poses_in_main_frame makes that contract explicit, independently of camera
    source metadata. No main-camera sighting or shared-tag bootstrap is needed.
    Per-tag camera_id records the measuring camera; the array camera_id always
    identifies the fixed main frame, even when the selected cameras change.
    """

    poses_in_main_frame = True

    def __init__(self, object_tag_id=7, robot_tag_id=1, *, topic="/camera_fleet/status",
                 main_camera="flir-5mp", camera_frame=None, profile="original-200-120",
                 max_age_s=.25, max_skew_s=.1, ros_args=None):
        if (type(object_tag_id) is not int or type(robot_tag_id) is not int
                or (object_tag_id, robot_tag_id) != (7, 1)):
            raise ValueError("The seven-camera profiles track object tag 7 and robot tag 1.")
        if not math.isfinite(max_age_s) or not 0 < max_age_s <= .25:
            raise ValueError("max_age_s must be positive and at most 0.25 seconds.")
        if not math.isfinite(max_skew_s) or not 0 < max_skew_s <= max_age_s:
            raise ValueError("max_skew_s must be positive and no greater than max_age_s.")
        config = json.loads((ROOT / "config.json").read_text())
        self.bundle = json.loads((ROOT / config["calibration"]).read_text())
        if main_camera not in self.bundle["cameras"] or profile not in config["profiles"]:
            raise ValueError("Unknown main camera or tag-size profile.")
        self.main_camera = main_camera
        self.main_camera_id = config["cameras"][main_camera]["serial"]
        expected_frame = ("flir_camera_optical_frame" if main_camera == "flir-5mp"
                          else main_camera.replace("-", "_") + "_optical_frame")
        if camera_frame is not None and camera_frame != expected_frame:
            raise ValueError(f"Main camera {main_camera} requires frame {expected_frame!r}.")
        self.camera_frame = expected_frame
        self.profile, self.sizes = profile, config["profiles"][profile]
        self.calibration_hash = hashlib.sha256(json.dumps(self.bundle, sort_keys=True).encode()).hexdigest()
        self.serials = {name: item["serial"] for name, item in config["cameras"].items()}
        self.tag_family = "tag36h11"
        self.object_tag_id, self.robot_tag_id = object_tag_id, robot_tag_id
        self.max_age_s, self.max_skew_s = float(max_age_s), float(max_skew_s)
        self.topic, self.camera_sources = topic, {}
        self._condition = threading.Condition()
        self._stop = threading.Event()
        self._thread = self.node = self.executor = self.context = None
        self._closed = False
        self._thread_error = None
        self._error = f"Waiting for seven-camera poses on {topic}."
        self._sample = None
        self._samples_by_camera = {}
        self._sample_received = 0.
        self._latest_stamp = -1
        self._clock_anchor = None
        # Keep the deployment environment's NumPy; only add Ubuntu ROS helpers.
        system_packages = "/usr/lib/python3/dist-packages"
        if Path(system_packages).is_dir() and system_packages not in sys.path:
            sys.path.append(system_packages)
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
            from rclpy.signals import SignalHandlerOptions
            from std_msgs.msg import String
        except ImportError as exc:
            raise RuntimeError("Source /opt/ros/jazzy/setup.bash and use a compatible Python; "
                               f"no flir_tag_msgs build is needed. {exc}") from exc
        try:
            self.context = rclpy.Context()
            rclpy.init(args=ros_args or [], context=self.context,
                       signal_handler_options=SignalHandlerOptions.NO)
            self.node = Node("spot_camera_fleet_subscriber", context=self.context)
            if self.node.get_parameter("use_sim_time").value:
                raise ValueError("Physical camera poses require use_sim_time=false.")
            self._clock_anchor = (self.node.get_clock().now().nanoseconds, time.monotonic())
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)
            self.node.create_subscription(String, topic, self._on_status, qos)
            self.executor = SingleThreadedExecutor(context=self.context)
            self.executor.add_node(self.node)
            self._thread = threading.Thread(target=self._spin, name="camera-fleet-ros", daemon=True)
            self._thread.start()
        except BaseException:
            self.close()
            raise

    def _now(self):
        now = self.node.get_clock().now().nanoseconds
        anchor_ns, anchor_mono = self._clock_anchor
        if abs((now-anchor_ns)/1e9 - (time.monotonic()-anchor_mono)) > .1:
            # Latch clock failures: a later clock correction must not revive data.
            self._thread_error = "Local ROS clock jumped; restart the camera subscriber."
            raise ValueError(self._thread_error)
        return now

    @staticmethod
    def _integer(value, label):
        if type(value) is not int or value <= 0:
            raise ValueError(f"Invalid {label}.")
        return value

    def _invalidate(self, reason, stamp=None):
        self._sample = None
        self._error = reason

    def _target(self, target, role, identity, published):
        if type(target.get("tag_id")) is not int or target["tag_id"] != identity:
            raise ValueError(f"Wrong {role} tag ID.")
        valid = target.get("valid") is True
        transform, stamp, source, frame_number = None, 0, "", -1
        if valid:
            if target.get("role") != role or target.get("reason") != "measured":
                raise ValueError(f"Invalid {role} measurement identity.")
            source = target["camera"]
            if source not in self.serials:
                raise ValueError(f"Unknown {role} source camera.")
            size = target["size_m"]
            if isinstance(size, bool) or not math.isclose(float(size), self.sizes[str(identity)], abs_tol=1e-9, rel_tol=0):
                raise ValueError(f"Wrong {role} physical tag size.")
            stamp = self._integer(target["stamp_ns"], "measurement timestamp")
            if stamp > published:
                raise ValueError("Measurement is newer than publication.")
            age = float(target["age_s"])
            rms = float(target["rms_px"])
            if not math.isfinite(age) or not 0 <= age <= self.max_age_s:
                raise ValueError("Reported measurement age exceeds freshness limit.")
            if not math.isfinite(rms) or not 0 <= rms <= 2:
                raise ValueError("Invalid reprojection error.")
            frame = target["frame"]
            if not isinstance(frame["epoch"], str) or not frame["epoch"] or type(frame["frame_id"]) is not int:
                raise ValueError("Missing acquisition epoch/frame identity.")
            frame_number = frame["frame_id"]
            transform = np.asarray(target["T_main_tag"], dtype=float)
            if (transform.shape != (4, 4) or not np.isfinite(transform).all()
                    or not np.allclose(transform[3], [0, 0, 0, 1], atol=1e-6, rtol=0)
                    or not np.allclose(transform[:3, :3].T @ transform[:3, :3], np.eye(3), atol=1e-4, rtol=0)
                    or not math.isclose(np.linalg.det(transform[:3, :3]), 1., abs_tol=1e-4)):
                raise ValueError("Expected a finite proper rigid main-frame transform.")
            transform = transform.copy()
            transform.setflags(write=False)
        return CameraTagPose(identity, role, self.sizes[str(identity)], valid,
                             target.get("reason", "unavailable"), transform,
                             self.serials.get(source, ""), stamp, False, frame_number)

    def _on_status(self, msg):
        with self._condition:
            if self._closed:
                return
            try:
                packet = json.loads(msg.data)
                now = self._now()
                if (packet.get("schema") != 1 or packet.get("demo") is not False
                        or packet.get("frame_id") != self.camera_frame
                        or packet.get("main_camera") != self.main_camera
                        or packet.get("reference") != self.bundle["reference"]
                        or packet.get("calibration_id") != self.bundle["id"]
                        or packet.get("calibration_sha256") != self.calibration_hash
                        or packet.get("profile") != self.profile or packet.get("tag_sizes_m") != self.sizes
                        or packet.get("tag_frame_convention") != TAG_CONVENTION):
                    raise ValueError("Fleet frame/calibration/profile mismatch or synthetic demo data.")
                published = self._integer(packet["published_ros_ns"], "publication timestamp")
                if not 0 <= (now-published)/1e9 <= self.max_age_s:
                    raise ValueError("Fleet heartbeat is stale or in the future.")
                if published <= self._latest_stamp:
                    return  # A duplicate/reordered heartbeat never refreshes local expiry.
                obj = self._target(packet["targets"]["object"], "object", self.object_tag_id, published)
                robot = self._target(packet["targets"]["robot"], "robot", self.robot_tag_id, published)
                self._sample = CameraTagPoseArray(
                    obj, robot, self.tag_family,
                    datetime.fromtimestamp(published/1e9, tz=timezone.utc).isoformat(),
                    0., None, self.camera_frame, published, self.main_camera_id)
                self._latest_stamp, self._sample_received = published, time.monotonic()
                self._error = ""
            except (ValueError, TypeError, KeyError, OverflowError, AttributeError) as exc:
                self._invalidate(f"Invalid seven-camera poses: {exc}")
            finally:
                self._condition.notify_all()

    def read_object_sample(self):
        """Read a fresh object for pose recording, independently of the robot."""
        with self._condition:
            sample = self._read_locked(require_complete=False, check_pair_skew=False)
            if not sample.object.detected or sample.object.buffered:
                raise CameraPoseUnavailable("A fresh object detection is required: " + sample.object.reason)
            return sample

    def _read_locked(self, require_complete, require_fresh=False, *, check_pair_skew=True):
        if self._closed or self._thread_error or not self.context.ok():
            raise CameraPoseUnavailable(self._thread_error or "ROS camera subscriber stopped.")
        if self._sample is None:
            raise CameraPoseUnavailable(self._error)
        try:
            now = self._now()
        except ValueError as exc:
            raise CameraPoseUnavailable(str(exc)) from exc
        age = (now-self._sample.stamp_ns)/1e9
        if not 0 <= age <= self.max_age_s or time.monotonic()-self._sample_received > self.max_age_s:
            raise CameraPoseUnavailable("Seven-camera heartbeat expired.")

        def source_name(tag):
            return next((name for name, serial in self.serials.items() if serial == tag.camera_id),
                        tag.camera_id or "unknown")

        def checked(tag):
            tag_age = (now-tag.stamp_ns)/1e9
            usable = tag.detected and 0 <= tag_age <= self.max_age_s
            reason = tag.reason
            if tag.detected and not usable:
                problem = "measurement expired" if tag_age > self.max_age_s else "measurement timestamp is in the future"
                reason = (f"{problem} (camera={source_name(tag)}, age={tag_age*1000:.1f} ms, "
                          f"limit={self.max_age_s*1000:.1f} ms, status age={age*1000:.1f} ms)")
            return replace(tag, detected=usable,
                           reason=reason,
                           T_camera_tag=tag.T_camera_tag.copy() if usable else None)

        sample = replace(self._sample, object=checked(self._sample.object), robot=checked(self._sample.robot), age_s=age)
        if (check_pair_skew and sample.complete
                and abs(sample.object.stamp_ns-sample.robot.stamp_ns)/1e9 > self.max_skew_s):
            skew_ms = abs(sample.object.stamp_ns-sample.robot.stamp_ns)/1e6
            object_age_ms = (now-sample.object.stamp_ns)/1e6
            robot_age_ms = (now-sample.robot.stamp_ns)/1e6
            raise CameraPoseUnavailable(
                "Object/robot measurement timestamp skew exceeds the configured limit. "
                f"(skew={skew_ms:.1f} ms, limit={self.max_skew_s*1000:.1f} ms; "
                f"object={source_name(sample.object)}, age={object_age_ms:.1f} ms; "
                f"robot={source_name(sample.robot)}, age={robot_age_ms:.1f} ms)")
        if (require_complete or require_fresh) and not sample.fresh_complete:
            reasons = "; ".join(f"{t.category}: {t.reason}" for t in (sample.object, sample.robot) if not t.usable)
            raise CameraPoseUnavailable("Both tags require fresh measured poses; " + reasons)
        return sample
