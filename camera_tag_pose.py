"""ROS 2 FLIR tag poses, without Aravis/OpenCV or the Spot SDK.

Consumes flir_tag_msgs/TagPoseArray with object and robot entries from one camera.
Timestamps are host frame-receive time; synchronize clocks across hosts.
Brief loss may carry explicitly buffered poses with original measurement times.
Every read rechecks per-tag expiry; republishing never refreshes a held pose.
Dual mode consumes MultiCameraTagPoseArray and caches both independent readings,
including partial detections, with their ORIGINAL capture timestamps.
"""

from dataclasses import dataclass, replace
from datetime import datetime, timezone
import math
from pathlib import Path
import sys
import threading
import time

import numpy as np
from camera_config import CAMERA_ADDRESSES, MAIN_CAMERA_ID, camera_id_for_address


class CameraPoseUnavailable(RuntimeError):
    """No usable measurement; callers must not keep using an old pose."""


@dataclass(frozen=True)
class CameraTagPose:
    """Camera-from-tag, optical axes X right/Y down/Z forward, metres.

    Tag axes are the FLIR detector's, not automatically SDK fiducial axes,
    the object origin, or a gravity-aligned world frame.
    """
    tag_id: int
    category: str
    tag_size_m: float
    detected: bool
    reason: str
    T_camera_tag: np.ndarray | None  # None unless detected or still-valid buffered data.
    camera_id: str = ""  # Measurement source, also retained after frame conversion.
    stamp_ns: int = 0
    buffered: bool = False
    measurement_frame_number: int = -1

    @property
    def usable(self):
        return (self.detected or self.buffered) and self.T_camera_tag is not None


@dataclass(frozen=True)
class CameraTagPoseArray:
    """One camera update, or a fused pair, with per-tag original measurement times."""
    object: CameraTagPose
    robot: CameraTagPose
    family: str
    time_utc: str
    age_s: float  # Camera/status-frame age; each tag's original stamp is authoritative.
    frame_id: int | None  # Hardware frame number, NOT the ROS frame name.
    camera_frame: str
    stamp_ns: int
    camera_id: str = ""  # Stable camera serial; never an inter-camera transform.

    @property
    def complete(self):
        return self.object.usable and self.robot.usable

    @property
    def fresh_complete(self):
        return (self.object.detected and not self.object.buffered
                and self.robot.detected and not self.robot.buffered)


class CameraTagPoseSubscriber:
    """Two tags, with a nonblocking read() interface and a small ROS spin thread.

    For the read() interface, 
    require_complete=True requires both tag poses in the returned sample;
    fleet readers may select those poses from different calibrated cameras.
    require_fresh=True rejects holds for temporarily lost frames.
    
    For display/diagnostics, use
    read(require_complete=False); missing tags have T_camera_tag=None.
    The owner must call close(). Buffered data has an independently bounded age.
    """

    def __init__(self, object_tag_id, robot_tag_id, max_age_s=0.5, tag_family="tag36h11", *,
                 topic=None,
                 camera_frame="flir_camera_optical_frame", ros_args=None, camera_sources=None,
                 main_camera_ip=CAMERA_ADDRESSES[MAIN_CAMERA_ID], max_hold_age_s=.5):
        
        # Sanity checks on the input
        for tag_id in (object_tag_id, robot_tag_id):
            if isinstance(tag_id, bool) or not isinstance(tag_id, int) or not 0 <= tag_id < 2**32:
                raise ValueError("Tag IDs must be nonnegative uint32 integers.")
        if object_tag_id == robot_tag_id:
            raise ValueError("Object and robot tag IDs must be distinct.")
        if not math.isfinite(max_age_s) or max_age_s <= 0:
            raise ValueError("max_age_s must be finite and positive.")
        if not math.isfinite(max_hold_age_s) or max_hold_age_s < 0:
            raise ValueError("max_hold_age_s must be finite and nonnegative.")
        if not tag_family or not camera_frame or camera_frame.startswith("/") or any(c.isspace() for c in camera_frame):
            raise ValueError("A tag family and a valid optical frame name are required.")
        
        # Store the attributes
        self.object_tag_id, self.robot_tag_id = object_tag_id, robot_tag_id
        self.tag_family = tag_family
        self.max_age_s, self.camera_frame = float(max_age_s), camera_frame
        self.max_hold_age_s = float(max_hold_age_s)
        self.topic = topic or f"/flir/{tag_family}/tags"
        # Explicit ID -> optical-frame allowlist for dual-camera operation.
        self.camera_sources = dict(camera_sources or {})
        self.main_camera_id = camera_id_for_address(main_camera_ip)
        self.main_camera_ip = main_camera_ip
        if any(not key or not key.replace('_','').isalnum() or not value
               or value.startswith('/') or any(c.isspace() for c in value)
               for key,value in self.camera_sources.items()):
            raise ValueError("Camera sources need nonempty serial IDs and valid optical frame names.")
        if self.camera_sources and (len(self.camera_sources) != 2 or self.main_camera_id not in self.camera_sources):
            raise ValueError("Dual mode needs two camera sources including the configured main camera.")
        
        # Set up the thread to subscribe the data
        self._condition = threading.Condition()
        self._stop = threading.Event()
        self._thread = self.node = self.executor = self.context = None
        self._closed = False
        self._thread_error = None
        self._error = "Waiting for a ROS TagPoseArray."
        self._sample = None
        self._sample_received = 0.0
        self._latest_stamp = -1
        self._selected_stamps = {}
        self._raw_stamps = {}
        self._samples_by_camera = {}

        # Same Ubuntu/Conda setup as the publisher; preserve Conda's NumPy.
        system_packages = "/usr/lib/python3/dist-packages"
        if Path(system_packages).is_dir() and system_packages not in sys.path:
            sys.path.append(system_packages)
        try:
            import rclpy
            from rclpy.executors import SingleThreadedExecutor
            from rclpy.node import Node
            from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy
            from rclpy.signals import SignalHandlerOptions
            from flir_tag_msgs.msg import TagPose, TagPoseArray
            if self.camera_sources:
                from flir_tag_msgs.msg import MultiCameraTagPoseArray
        except ImportError as exc:
            raise RuntimeError(
                "Cannot import ROS 2. Activate the Python 3.12 deployment environment "
                "and source /opt/ros/jazzy/setup.bash and "
                "flir-marker/ros_interfaces/install/share/flir_tag_msgs/local_setup.bash. "
                f"Build flir_tag_msgs first if needed. Original error: {exc}"
            ) from exc
        if not hasattr(TagPoseArray(), "camera_id"):
            raise RuntimeError("Rebuild and source flir_tag_msgs: TagPoseArray now needs camera_id.")
        if not hasattr(TagPose(), 'measurement_stamp'):
            raise RuntimeError('Rebuild/source flir_tag_msgs: TagPose now needs buffered and measurement_stamp.')
        try:
            self.context = rclpy.Context()
            rclpy.init(args=ros_args or [], context=self.context,
                       signal_handler_options=SignalHandlerOptions.NO)
            # Initialize the ros2 node
            self.node = Node("spot_camera_tag_subscriber", context=self.context)
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.VOLATILE)
            
            # Start up the thread
            if self.camera_sources:
                self.node.create_subscription(MultiCameraTagPoseArray, self.topic, self._on_cameras, qos)
            else:
                self.node.create_subscription(TagPoseArray, self.topic, self._on_tags, qos)
            self.executor = SingleThreadedExecutor(context=self.context)
            self.executor.add_node(self.node)
            self._thread = threading.Thread(target=self._spin, name="camera-tag-ros", daemon=True)
            self._thread.start()
        except BaseException:
            self.close()
            raise

    def _spin(self):
        """The function to keep the thread & the node to subscribe to the topic alive"""
        try:
            while not self._stop.is_set() and self.context.ok():
                self.executor.spin_once(timeout_sec=0.05)
            if not self._stop.is_set():
                raise RuntimeError("ROS context stopped")
        except Exception as exc:
            if not self._stop.is_set():
                with self._condition:
                    self._thread_error = str(exc)
                    self._invalidate(f"ROS subscriber failed: {exc}")
                    self._condition.notify_all()

    def request_goal_snapshot(self, timeout_sec=15.):
        """Request a new full-frame main-camera image and same-frame calibration/tag pose.

        The existing executor thread handles the response. Never spin this node
        a second time on the calling thread, and never open a second camera stream.
        """
        from std_srvs.srv import Trigger

        if not math.isfinite(timeout_sec) or timeout_sec <= 0:
            raise ValueError("Goal snapshot timeout must be finite and positive.")
        name = self.topic.rstrip("/") + "/goal_snapshot"
        client = self.node.create_client(Trigger, name)
        future = None
        deadline = time.monotonic() + timeout_sec
        try:
            if not client.wait_for_service(timeout_sec=max(0., deadline - time.monotonic())):
                raise CameraPoseUnavailable(f"No goal snapshot service at {name}; restart the updated camera publisher.")
            future = client.call_async(Trigger.Request())
            while not future.done():
                if time.monotonic() >= deadline or self._stop.is_set() or self._thread_error:
                    raise CameraPoseUnavailable("Goal snapshot request timed out or the camera subscriber stopped.")
                time.sleep(.01)
            response = future.result()
            if response is None or not response.success:
                raise CameraPoseUnavailable(f"Main-camera snapshot failed: {getattr(response, 'message', 'no response')}")
            return response.message
        finally:
            if future is not None and not future.done():
                future.cancel()
            self.node.destroy_client(client)

    @staticmethod
    def _stamp_ns(header):
        return CameraTagPoseSubscriber._time_ns(header.stamp)

    @staticmethod
    def _time_ns(stamp):
        sec, nano = stamp.sec, stamp.nanosec
        if sec < 0 or not 0 <= nano < 1_000_000_000:
            raise ValueError("Invalid ROS timestamp")
        return sec * 1_000_000_000 + nano

    def _invalidate(self, reason, stamp=None):
        """Condition must be locked. Reject replays without trusting future stamps."""
        now = time.time_ns()
        self._latest_stamp = max(self._latest_stamp, now if stamp is None else min(stamp, now))
        self._sample = None
        self._error = reason

    @staticmethod
    def _tag(record, category, expected_id, camera_id="", stamp_ns=0):
        """Handle the raw tag poses already (if one camera is used)"""
        # Sanity checks
        if record.category != category or record.tag_id != expected_id:
            raise ValueError(f"Wrong {category} tag ID/category")
        size = float(record.tag_size_m)
        if not math.isfinite(size) or size <= 0:
            raise ValueError(f"Invalid {category} physical tag size")
        measurement_stamp = CameraTagPoseSubscriber._time_ns(record.measurement_stamp)
        if record.detected and record.buffered:
            raise ValueError('A pose cannot be both newly detected and buffered.')
        if record.measurement_frame_number < -1:
            raise ValueError('Invalid tag measurement frame number.')
        if record.detected or record.buffered:
            if not 0 < measurement_stamp <= stamp_ns:
                raise ValueError('Tag measurement stamp must be positive and no later than its camera frame.')
            if record.detected and measurement_stamp != stamp_ns:
                raise ValueError('Fresh tag measurement stamp must match its camera frame.')
        transform = None
        
        # Extract out the information
        if record.detected or record.buffered:
            p, q = record.pose.position, record.pose.orientation
            position = np.array([p.x, p.y, p.z], dtype=float)
            quaternion = np.array([q.x, q.y, q.z, q.w], dtype=float)
            norm = float(np.linalg.norm(quaternion))
            if (not np.isfinite(position).all() or not np.isfinite(quaternion).all()
                    or not math.isclose(norm, 1., abs_tol=1e-3)):
                raise ValueError(f"{category} pose needs finite position and a unit quaternion")
            x, y, z, w = quaternion / norm
            transform = np.eye(4)
            transform[:3, :3] = [
                [1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)],
            ]
            transform[:3, 3] = position
            transform.setflags(write=False)
        return CameraTagPose(tag_id=expected_id, category=category, tag_size_m=size,
                             detected=record.detected, reason=record.reason,
                             T_camera_tag=transform, camera_id=camera_id, stamp_ns=measurement_stamp,
                             buffered=record.buffered, measurement_frame_number=record.measurement_frame_number)

    def _on_cameras(self, msg):
        """
        Receive & process the messages published with multiple cameras
        Update both caches atomically; 
        never freshen an unchanged camera frame.
        """
        with self._condition:
            if self._closed:
                return
            ids = [camera.camera_id for camera in msg.cameras]
            if len(ids) != 2 or set(ids) != set(self.camera_sources):
                self._samples_by_camera.clear()
                self._invalidate("Expected one reading from each configured camera.")
                self._condition.notify_all()
                return
            for camera in msg.cameras:
                self._receive_tags(camera, selected=camera.camera_id == self.main_camera_id,
                                   expected_camera_id=camera.camera_id)

    def _on_tags(self, msg):
        self._receive_tags(msg, selected=True)

    def _receive_tags(self, msg, *, selected, expected_camera_id=None):
        with self._condition:
            if self._closed:
                return
            stamp = None
            camera_id = getattr(msg, "camera_id", "")
            stamps = self._selected_stamps if selected else self._raw_stamps
            try:
                # Prepare the message
                stamp = self._stamp_ns(msg.header)
                key = camera_id or msg.header.frame_id
                if stamp <= stamps.get(key, -1):
                    return
                age = (time.time_ns() - stamp) / 1e9
                if stamp == 0 or age < 0 or age > self.max_age_s:
                    raise ValueError(f"Camera timestamp is stale or in the future (age={age:.3f}s)")
                if expected_camera_id is not None and camera_id != expected_camera_id:
                    raise ValueError("Raw camera topic and camera_id disagree")
                expected_frame = self.camera_frame
                if self.camera_sources:
                    if camera_id not in self.camera_sources:
                        raise ValueError(f"Unregistered camera_id {camera_id!r}")
                    expected_frame = self.camera_sources[camera_id]
                if msg.header.frame_id != expected_frame:
                    raise ValueError(f"Expected camera frame {expected_frame!r}, got {msg.header.frame_id!r}")
                if msg.tag_family != self.tag_family:
                    raise ValueError("Wrong tag family")
                if len(msg.tags) != 2:
                    raise ValueError("Expected two tag records")
                by_category = {record.category: record for record in msg.tags}
                if set(by_category) != {"object", "robot"}:
                    raise ValueError("Expected distinct object and robot categories")
                if msg.camera_frame_number < -1:
                    raise ValueError("Invalid camera hardware frame number")
                
                # Extract & Wrap up the readings from the message
                sample = CameraTagPoseArray(
                    object=self._tag(by_category["object"], "object", self.object_tag_id, camera_id, stamp),
                    robot=self._tag(by_category["robot"], "robot", self.robot_tag_id, camera_id, stamp),
                    family=self.tag_family,
                    time_utc=datetime.fromtimestamp(stamp / 1e9, tz=timezone.utc).isoformat(),
                    age_s=0., 
                    frame_id=None if msg.camera_frame_number == -1 else msg.camera_frame_number,
                    camera_frame=msg.header.frame_id,
                    stamp_ns=stamp,
                    camera_id=camera_id,
                )
                received = time.monotonic()
                stamps[key] = stamp
                cached = self._samples_by_camera.get(key)
                if cached is None or stamp > cached[0].stamp_ns:
                    self._samples_by_camera[key] = (sample, received)
                if selected:
                    # Different cameras can legitimately have different capture
                    # timestamps. Replay protection is per source, not global.
                    self._sample, self._sample_received = sample, received
                    self._latest_stamp = stamp
                    self._error = ""
            except (ValueError, TypeError, OverflowError) as exc:
                key = camera_id or msg.header.frame_id
                stamps[key] = max(stamps.get(key,-1),min(stamp or time.time_ns(),time.time_ns()))
                self._samples_by_camera.pop(key,None)
                if selected:
                    self._invalidate(f"Invalid ROS tag array: {exc}", stamp)
            finally:
                self._condition.notify_all()

    def _read_locked(self, require_complete, require_fresh=False):
        
        # Sanity checks on the timestamps
        if self._closed or self._thread_error or not self.context.ok():
            raise CameraPoseUnavailable(self._thread_error or "ROS camera subscriber is closed/stopped.")
        if self._sample is None:
            raise CameraPoseUnavailable(self._error)
        age = (time.time_ns() - self._sample.stamp_ns) / 1e9
        local_age = time.monotonic() - self._sample_received
        if age < 0 or age > self.max_age_s or local_age > self.max_age_s:
            raise CameraPoseUnavailable(f"Camera pose is stale or in the future (age={age:.3f}s).")
        sample = self._copy_sample(self._sample, age)
        if require_complete and not sample.complete:
            missing = [f"{tag.category} tag {tag.tag_id}: {tag.reason or 'not detected'}"
                       for tag in (sample.object, sample.robot) if not tag.usable]
            raise CameraPoseUnavailable("Incomplete camera frame: " + "; ".join(missing))
        if require_fresh and not sample.fresh_complete:
            raise CameraPoseUnavailable('Fresh detections of both tags are required here; buffered poses are not allowed.')
        return sample

    def _copy_sample(self, sample, age):
        now_ns = time.time_ns()
        def copy_tag(tag):
            limit = min(self.max_age_s, self.max_hold_age_s) if tag.buffered else self.max_age_s
            pose_age = (now_ns - tag.stamp_ns) / 1e9
            if tag.usable and (pose_age < 0 or pose_age > limit or (tag.buffered and self.max_hold_age_s == 0)):
                return replace(tag, detected=False, buffered=False, T_camera_tag=None,
                               reason='BUFFER EXPIRED' if tag.buffered else 'MEASUREMENT EXPIRED')
            transform = tag.T_camera_tag
            if transform is not None:
                transform = transform.copy()
                transform.setflags(write=False)
            return replace(tag, T_camera_tag=transform)

        # Read the data from the self._sample, which is updated with the subscription to the ros2 topic
        return replace(sample, age_s=age, object=copy_tag(sample.object), robot=copy_tag(sample.robot))

    def read_all(self, *, require_complete=True):
        """Fresh native camera samples; use require_complete=False for tag fallback.

        Native transforms require calibrated fusion before mixing camera entries.
        read() returns only the MAIN camera in dual mode (for preparation).
        """
        with self._condition:
            if self._closed or self._thread_error or not self.context.ok():
                raise CameraPoseUnavailable(self._thread_error or "ROS camera subscriber stopped.")
            result = {}
            for camera_id,(sample,received) in self._samples_by_camera.items():
                age = (time.time_ns()-sample.stamp_ns)/1e9
                if 0<=age<=self.max_age_s and time.monotonic()-received<=self.max_age_s:
                    copied = self._copy_sample(sample,age)
                    if copied.complete or not require_complete:
                        result[camera_id] = copied
            return result

    def read(self, *, require_complete=True, require_fresh=False):
        """Return freshness-checked poses, including permitted explicitly marked holds."""
        with self._condition:
            return self._read_locked(require_complete, require_fresh)

    def wait_for_pose(self, timeout_sec=5.0, *, require_complete=True, require_fresh=False):
        """Bounded startup wait; normal control-loop reads never block."""
        if not math.isfinite(timeout_sec) or timeout_sec <= 0:
            raise ValueError("timeout_sec must be finite and positive.")
        deadline = time.monotonic() + timeout_sec
        with self._condition:
            while True:
                try:
                    return self._read_locked(require_complete, require_fresh)
                except CameraPoseUnavailable as exc:
                    remaining = deadline - time.monotonic()
                    if remaining <= 0 or self._closed or self._thread_error:
                        raise CameraPoseUnavailable(f"No usable ROS camera pose: {exc}") from exc
                    self._condition.wait(timeout=min(remaining, 0.05))

    def close(self):
        with self._condition:
            self._closed = True
            self._sample = None
            self._samples_by_camera.clear()
            self._condition.notify_all()
        self._stop.set()
        if self._thread is not None and self._thread.ident is not None:
            self._thread.join(timeout=2.)
            if self._thread.is_alive():
                raise RuntimeError("Camera ROS executor did not stop; refusing to destroy an active node.")
        try:
            if self.executor is not None:
                self.executor.shutdown(timeout_sec=0.5)
                self.executor = None
            if self.node is not None:
                self.node.destroy_node()
                self.node = None
        finally:
            if self.context is not None:
                self.context.try_shutdown()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
