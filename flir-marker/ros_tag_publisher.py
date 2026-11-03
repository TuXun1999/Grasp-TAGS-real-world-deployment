"""ROS 2 output for native camera-frame AprilTags; no camera or robot commands."""

from pathlib import Path
import sys
import time

import numpy as np
from pose_buffer import TagPoseBuffer


class TagPosePublisher:
    """Publish camera-from-tag poses and timestamped tracking status.

    ROS imports are lazy so camera discovery and --help work without ROS.
    Each instance owns its ROS context; it does not shut down other nodes.
    """

    def __init__(self, tag_id, family, frame_id, camera_serial, topic=None,
                 status_topic=None, ros_args=None, *, robot_tag_id=None, tags_topic=None,
                 node_name="flir_tag_pose", multi_camera=False, pose_hold_seconds=.5):
        self.pose_buffer = TagPoseBuffer(pose_hold_seconds)
        # Ubuntu's ROS packages depend on distribution modules such as PyYAML.
        # Append only: keep the deployment environment's NumPy/OpenCV first.
        system_packages = "/usr/lib/python3/dist-packages"
        if Path(system_packages).is_dir() and system_packages not in sys.path:
            sys.path.append(system_packages)
        try:
            import rclpy
            from rclpy.clock import Clock, ClockType
            from rclpy.duration import Duration
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
            from rclpy.signals import SignalHandlerOptions
            from geometry_msgs.msg import PoseStamped
            from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
        except ImportError as exc:
            raise RuntimeError(
                "Cannot load ROS 2 Python packages. Activate the Python 3.12 "
                "deployment environment, then source /opt/ros/jazzy/setup.bash. "
                f"Original error: {exc}"
            ) from exc

        if not frame_id or frame_id.startswith("/") or any(c.isspace() for c in frame_id):
            raise ValueError("--frame-id must be nonempty, without whitespace or a leading slash")
        if robot_tag_id is not None and (robot_tag_id < 0 or robot_tag_id == tag_id):
            raise ValueError("Object and robot tag IDs must be distinct and nonnegative.")
        self.tag_id, self.family = tag_id, family
        self.robot_tag_id = robot_tag_id
        self.frame_id, self.camera_serial = frame_id, camera_serial
        base_topic = f"/flir/{family}/tag_{tag_id}"
        self.topic = topic or base_topic + "/pose"
        self.status_topic = status_topic or base_topic + "/status"
        self.tags_topic = tags_topic or f"/flir/{family}/tags"
        self._TagPose = self._TagPoseArray = None
        self._MultiCameraTagPoseArray = None
        self.multi_camera = multi_camera
        if robot_tag_id is not None:
            try:
                from flir_tag_msgs.msg import TagPose, TagPoseArray
            except ImportError as exc:
                raise RuntimeError(
                    "Cannot import flir_tag_msgs. Build the ROS interfaces in "
                    "flir-marker/ros_interfaces and source their install/setup.bash."
                ) from exc
            self._TagPose, self._TagPoseArray = TagPose, TagPoseArray
            if not hasattr(TagPose(), 'measurement_stamp'):
                raise RuntimeError('Rebuild/source flir_tag_msgs: TagPose now needs buffered and measurement_stamp.')
            if not hasattr(TagPoseArray(), "camera_id"):
                raise RuntimeError("Rebuild and source flir_tag_msgs: TagPoseArray now needs camera_id.")
            if multi_camera:
                try:
                    from flir_tag_msgs.msg import MultiCameraTagPoseArray
                except ImportError as exc:
                    raise RuntimeError("Rebuild/source flir_tag_msgs: dual mode needs MultiCameraTagPoseArray.") from exc
                self._MultiCameraTagPoseArray = MultiCameraTagPoseArray
        self._Duration = Duration
        self._PoseStamped = PoseStamped
        self._DiagnosticArray = DiagnosticArray
        self._DiagnosticStatus, self._KeyValue = DiagnosticStatus, KeyValue
        self.context = rclpy.Context()
        self.node = self.executor = None
        try:
            # run.py owns signal handling so camera restoration runs first.
            rclpy.init(args=ros_args or [], context=self.context,
                       signal_handler_options=SignalHandlerOptions.NO)
            self.node = Node(node_name, context=self.context)
            self.executor = SingleThreadedExecutor(context=self.context)
            self.executor.add_node(self.node)
            # Host receive time, never a simulation clock or sensor timestamp.
            self.clock = Clock(clock_type=ClockType.SYSTEM_TIME)
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)
            self.pose_publisher = self.node.create_publisher(PoseStamped, self.topic, qos)
            self.status_publisher = self.node.create_publisher(DiagnosticArray, self.status_topic, qos)
            array_type = self._MultiCameraTagPoseArray if multi_camera else self._TagPoseArray
            self.array_publisher = (self.node.create_publisher(array_type, self.tags_topic, qos)
                                    if robot_tag_id is not None else None)
        except Exception:
            self.close()
            raise

    def now(self):
        return self.clock.now().to_msg()

    @staticmethod
    def stamp_from_ns(stamp_ns):
        from builtin_interfaces.msg import Time
        return Time(sec=stamp_ns // 1_000_000_000, nanosec=stamp_ns % 1_000_000_000)

    def spin_once(self, timeout_sec=0.0):
        self.executor.spin_once(timeout_sec=timeout_sec)

    def make_pose(self, pose, stamp, expected_tag_id=None, *, frame_id=None):
        """Convert OpenCV axis-angle radians to ROS quaternion (x, y, z, w)."""
        if pose.get("valid") is not True:
            raise ValueError("Cannot publish an invalid tag pose")
        if pose.get("tag_id") != (self.tag_id if expected_tag_id is None else expected_tag_id) or pose.get("family") != self.family:
            raise ValueError("Pose identity does not match the selected tag")
        position = np.asarray(pose["tvec_m"], dtype=float).reshape(3)
        rotation = np.asarray(pose["rvec"], dtype=float).reshape(3)
        angle = float(np.linalg.norm(rotation))
        if not np.isfinite(position).all() or not np.isfinite(rotation).all() or not np.isfinite(angle):
            raise ValueError("Tag pose must be finite")
        scale = 0.5 if angle < 1e-12 else np.sin(angle / 2) / angle
        xyz = rotation * scale
        msg = self._PoseStamped()
        msg.header.stamp, msg.header.frame_id = stamp, frame_id or self.frame_id
        msg.pose.position.x, msg.pose.position.y, msg.pose.position.z = map(float, position)
        msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z = map(float, xyz)
        msg.pose.orientation.w = float(np.cos(angle / 2))
        return msg

    def make_array(self, poses, stamp, *, camera_id=None, frame_id=None):
        """Create one atomic two-entry sample; missing entries keep their identity."""
        if self._TagPoseArray is None or set(poses) != {"object", "robot"}:
            raise ValueError("Expected exactly object and robot tag records.")
        msg = self._TagPoseArray()
        msg.header.stamp, msg.header.frame_id = stamp, frame_id or self.frame_id
        msg.camera_id = camera_id if camera_id is not None else self.camera_serial
        poses = self.pose_buffer.apply(poses, camera_id=msg.camera_id, camera_frame=msg.header.frame_id,
            stamp_ns=stamp.sec*1_000_000_000+stamp.nanosec, now_ns=time.time_ns())
        msg.tag_family = self.family
        frame_numbers = {pose.get("frame_id") for pose in poses.values()}
        if len(frame_numbers) != 1:
            raise ValueError("Both tag records must describe the same current camera update.")
        frame_number = frame_numbers.pop()
        msg.camera_frame_number = -1 if frame_number is None else int(frame_number)
        records = []
        for category, expected_id in (("object", self.tag_id), ("robot", self.robot_tag_id)):
            pose = poses[category]
            if pose.get("tag_id") != expected_id or pose.get("family") != self.family:
                raise ValueError(f"Wrong {category} tag identity or family.")
            tag_size = float(pose["tag_size_m"])
            if not np.isfinite(tag_size) or tag_size <= 0:
                raise ValueError("Each tag needs a positive, finite physical size.")
            record = self._TagPose()
            record.tag_id, record.category = expected_id, category
            record.detected = pose.get("valid") is True
            record.buffered = pose.get('buffered', False)
            record.measurement_stamp = self.stamp_from_ns(pose['measurement_stamp_ns'])
            record.measurement_frame_number = pose['measurement_frame_number']
            record.tag_size_m = tag_size
            record.reason = str(pose.get("reason", "TRACKING" if record.detected else "TAG NOT FOUND"))
            if record.detected or record.buffered:
                record.pose = self.make_pose(dict(pose, valid=True), record.measurement_stamp,
                                             expected_id, frame_id=frame_id).pose
            # Neither detected nor buffered: pose defaults have no meaning.
            records.append(record)
        msg.tags = records
        return msg

    def publish(self, pose, stamp=None, *, camera_id=None, frame_id=None):
        """Publish the two-tag array and legacy object tag pose/status."""
        if self.multi_camera:
            raise ValueError("Use publish_cameras() for a multi-camera publisher.")
        stamp = stamp if stamp is not None else self.now()
        object_record = None
        if self.array_publisher is not None:
            array_msg = self.make_array(pose, stamp, camera_id=camera_id, frame_id=frame_id)
            pose = pose["object"]
            self.array_publisher.publish(array_msg)
            object_record = array_msg.tags[0]
        buffered = object_record is not None and object_record.buffered
        valid = pose.get("valid") is True or buffered
        if object_record is not None and valid:
            pose_msg = self._PoseStamped()
            pose_msg.header.stamp = object_record.measurement_stamp
            pose_msg.header.frame_id = frame_id or self.frame_id
            pose_msg.pose = object_record.pose
        else:
            pose_msg = self.make_pose(pose, stamp, frame_id=frame_id) if valid else None
        state = self._DiagnosticStatus()
        reason = object_record.reason if object_record is not None else pose.get("reason", "TRACKING" if valid else "TAG NOT FOUND")
        state.level = (state.WARN if buffered else state.OK if valid else state.STALE if reason == "STOPPED"
                       else state.ERROR if reason == "ERROR" else state.WARN)
        state.name = f"{self.family}/tag_{self.tag_id}"
        state.hardware_id = camera_id if camera_id is not None else self.camera_serial
        state.message = reason
        values = {"valid": str(valid).lower(), "buffered":str(buffered).lower(),
                  "tag_id": str(self.tag_id), "family": self.family}
        for key in ("tag_size_m", "frame_id", "rms_px", "error"):
            if key in pose:
                values[key] = str(pose[key])
        state.values = [self._KeyValue(key=key, value=value) for key, value in values.items()]
        status = self._DiagnosticArray()
        status.header.stamp, status.header.frame_id = stamp, frame_id or self.frame_id
        status.status = [state]
        if pose_msg is not None:
            self.pose_publisher.publish(pose_msg)
        self.status_publisher.publish(status)

    def publish_cameras(self, readings):
        """Publish native-frame arrays together, preserving each capture stamp.

        readings contains (serial, optical_frame, stamp_ns, poses) per camera.
        No pose selection, extrapolation or inter-camera transformation occurs here.
        """
        if not self.multi_camera:
            raise ValueError("Publisher was not constructed with multi_camera=True.")
        msg = self._MultiCameraTagPoseArray()
        msg.header.stamp = self.now()
        msg.cameras = [self.make_array(poses, self.stamp_from_ns(stamp_ns), camera_id=serial, frame_id=frame)
                       for serial, frame, stamp_ns, poses in readings]
        if len(msg.cameras) != 2 or len({camera.camera_id for camera in msg.cameras}) != 2:
            raise ValueError("Expected two distinct camera readings.")
        self.array_publisher.publish(msg)

    def close(self):
        try:
            if self.executor is not None:
                self.executor.shutdown(timeout_sec=0.5)
                self.executor = None
            if self.node is not None:
                self.node.destroy_node()
                self.node = None
        finally:
            self.context.try_shutdown()

    def flush(self):
        """Bounded delivery wait for already-matched reliable subscribers."""
        for publisher in (self.pose_publisher, self.status_publisher, self.array_publisher):
            if publisher is None:
                continue
            publisher.wait_for_all_acked(self._Duration(seconds=0.5))
