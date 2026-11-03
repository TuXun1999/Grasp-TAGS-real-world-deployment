"""Capture requested full-frame snapshots in the existing Aravis camera thread."""

from concurrent.futures import Future, TimeoutError
from queue import Empty, SimpleQueue
import time

import cv2
import numpy as np

from goal_snapshot import encode_snapshot


def capture_goal_snapshot(cam, detector, args, calibration, camera_frame, *, stopped=lambda: False,
                          timeout_sec=5.):
    """Temporarily leave hardware ROI mode and restore it on every exit."""
    roi = tuple(cam.roi)
    full = (0, 0, *calibration["image_size"])
    k = np.asarray(calibration["K"], np.float64)
    d = np.asarray(calibration["distortion"], np.float64)
    model = "fisheye" if calibration["model"] == "opencv_fisheye" else "pinhole"
    deadline = time.monotonic() + timeout_sec
    last_key = (getattr(cam, 'last_frame_id', None), getattr(cam, 'last_timestamp_ns', None))
    try:
        cam.set_roi(full)
        while not stopped() and time.monotonic() < deadline:
            raw = cam.read()
            stamp_ns = time.time_ns()
            if raw is None:
                continue
            key = (cam.last_frame_id, cam.last_timestamp_ns)
            if key == last_key:
                continue
            last_key = key
            if tuple(cam.roi) != full or raw.shape != (full[3], full[2]):
                raise RuntimeError("Goal snapshot did not receive a calibrated full-sensor frame.")
            gray = cv2.cvtColor(raw, cv2.COLOR_BayerRGGB2GRAY)
            detections = detector.detect(gray, k, d, model, args.max_rms_px, args.min_gap_px,
                                         tag_sizes={args.object_tag_id: args.object_tag_size_m},
                                         roi_offset=(0, 0), tag_ids=(args.object_tag_id,))
            matches = [pose for pose in detections if pose["tag_id"] == args.object_tag_id]
            if len(matches) != 1 or not matches[0].get("valid"):
                continue
            pose = dict(matches[0], frame_id=cam.last_frame_id)
            image = cv2.cvtColor(raw, cv2.COLOR_BayerRGGB2BGR)
            return encode_snapshot(image, calibration, pose, camera_id=args.serial,
                                   camera_frame=camera_frame, stamp_ns=stamp_ns,
                                   frame_number=cam.last_frame_id)
        raise RuntimeError("No fresh, unambiguous object tag in a full-frame snapshot within the capture timeout.")
    finally:
        cam.set_roi(roi)


class SnapshotBroker:
    """Service thread requests; camera owner fulfills without cross-thread Aravis calls."""
    def __init__(self):
        self.requests = SimpleQueue()

    def request(self, timeout_sec=8.):
        future = Future()
        self.requests.put(future)
        try:
            return future.result(timeout=timeout_sec)
        except TimeoutError as error:
            future.cancel()
            raise RuntimeError("Main camera did not complete the requested goal snapshot.") from error

    def fulfill(self, capture):
        try:
            future = self.requests.get_nowait()
        except Empty:
            return
        if not future.set_running_or_notify_cancel():
            return
        try:
            future.set_result(capture())
        except Exception as error:
            future.set_exception(error)


def register_snapshot_service(publisher, capture):
    """Use a standard ROS service; the PNG travels with metadata across hosts."""
    from std_srvs.srv import Trigger

    def callback(_request, response):
        try:
            response.message = capture()
            response.success = True
        except Exception as error:
            response.success = False
            response.message = str(error)
        return response

    name = publisher.tags_topic.rstrip("/") + "/goal_snapshot"
    service = publisher.node.create_service(Trigger, name, callback)
    publisher.node.get_logger().info(f"Main-camera goal snapshot service: {name}")
    return service
