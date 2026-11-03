"""Offline helpers for Spot hand-image AprilTag calibration (no robot commands)."""

import math

import apriltag
import cv2
import numpy as np
from bosdyn.api import image_pb2


def validate_tag_request(tag_id, tag_size_m, timeout_sec, max_age_sec, tag_family):
    if isinstance(tag_id, bool) or not isinstance(tag_id, (int, np.integer)) or tag_id < 0:
        raise ValueError("tag_id must be a nonnegative integer.")
    if not all(math.isfinite(v) and v > 0 for v in (tag_size_m, timeout_sec, max_age_sec)):
        raise ValueError("Tag size, timeout and maximum age must be finite and positive.")
    # Families shared by the installed apriltag package and the FLIR detector.
    if tag_family not in ("tag36h11", "tag36h10", "tag25h9", "tag16h5"):
        raise ValueError("Unsupported AprilTag family.")


def make_hand_tag_detector(tag_family):
    return apriltag.Detector(apriltag.DetectorOptions(families=tag_family))


def decode_hand_image(response, image_save_debug = True):
    """Decode an unrotated, full-resolution SDK image and its calibrated optics."""
    if response.status != image_pb2.ImageResponse.STATUS_OK:
        raise RuntimeError("Hand camera returned an unsuccessful image response.")
    image, source = response.shot.image, response.source
    
    
    if source.name != "hand_color_image" or not response.shot.frame_name_image_sensor:
        raise RuntimeError("Expected hand_color_image with an optical frame name.")
    if image.rows <= 0 or image.cols <= 0 or (image.rows, image.cols) != (source.rows, source.cols):
        raise ValueError("Hand image must use the source's full calibrated resolution.")
    data = np.frombuffer(image.data, dtype=np.uint8)
    if image.format == image_pb2.Image.FORMAT_JPEG:
        gray = cv2.imdecode(data, cv2.IMREAD_GRAYSCALE) if data.size else None
        if image_save_debug: # Optionally save the captured image
            success = cv2.imwrite("debug_gripper_image.jpg", gray)
            if not success:
                raise RuntimeError("Failed to save the captured image for debugging purpose")
            
    elif image.format == image_pb2.Image.FORMAT_RAW:
        channels = {image_pb2.Image.PIXEL_FORMAT_GREYSCALE_U8: 1,
                    image_pb2.Image.PIXEL_FORMAT_RGB_U8: 3,
                    image_pb2.Image.PIXEL_FORMAT_RGBA_U8: 4}.get(image.pixel_format)
        if channels is None or data.size != image.rows * image.cols * channels:
            raise ValueError("Invalid/unsupported raw hand image.")
        pixels = data.reshape(image.rows, image.cols, channels)
        gray = (pixels[:, :, 0] if channels == 1 else cv2.cvtColor(
            pixels, cv2.COLOR_RGB2GRAY if channels == 3 else cv2.COLOR_RGBA2GRAY))
    else:
        raise ValueError("Only JPEG or raw 8-bit hand images are supported.")
    if gray is None or gray.shape != (image.rows, image.cols):
        raise ValueError("Hand image could not be decoded at its declared size.")

    model = source.WhichOneof("camera_models")
    if model == "pinhole":
        intrinsics = source.pinhole.intrinsics
        distortion = np.zeros(5)
    elif model == "pinhole_brown_conrady":
        brown = source.pinhole_brown_conrady.intrinsics
        intrinsics = brown.pinhole_intrinsics
        distortion = np.array([brown.k1, brown.k2, brown.p1, brown.p2, brown.k3])
    else:
        raise ValueError(f"Unsupported hand camera model: {model!r}.")
    k = np.array([[intrinsics.focal_length.x, intrinsics.skew.x, intrinsics.principal_point.x],
                  [intrinsics.skew.y, intrinsics.focal_length.y, intrinsics.principal_point.y],
                  [0., 0., 1.]])
    if (not np.isfinite(k).all() or not np.isfinite(distortion).all()
            or k[0, 0] <= 0 or k[1, 1] <= 0):
        raise ValueError("Invalid hand camera intrinsics.")
    if k[0, 1] != 0 or k[1, 0] != 0:
        raise ValueError("Nonzero camera skew is not supported by this pose solver.")
    return np.ascontiguousarray(gray), k, distortion


def camera_tag_pose(gray, k, distortion, detector, tag_id, tag_size_m, tag_family):
    """Return (camera_T_tag matrix or None, rejection reason).

    apriltag 0.0.16 detects/decodes the tag; OpenCV IPPE estimates its pose.

    Axes match flir-marker/marker_pose.py: X right, Y up, Z out of printed face.
    Size is the black square's outer side in metres (excluding the white margin).
    """
    detections = [d for d in detector.detect(gray)
                  if d.tag_id == tag_id and d.tag_family.decode("ascii") == tag_family]
    if len(detections) != 1:
        return None, "target tag missing or duplicated"
    detection = detections[0]
    if detection.hamming != 0:
        return None, "tag required bit-error correction"
    # swatbotics/apriltag returns canonical BR, BL, TL, TR, NOT OpenCV's order.
    # Reorder decoded corners, not their screen coordinates (tags may be rotated).
    xy = np.ascontiguousarray(detection.corners[[2, 3, 0, 1]], dtype=np.float64)
    if (not np.isfinite(xy).all() or not cv2.isContourConvex(xy.astype(np.float32))
            or np.min(np.linalg.norm(xy - np.roll(xy, 1, axis=0), axis=1)) < 15.):
        return None, "tag too small or corners degenerate"
    half = tag_size_m / 2.
    obj = np.array([[-half, half, 0], [half, half, 0],
                    [half, -half, 0], [-half, -half, 0]])
    candidates = []
    try:
        solutions = cv2.solvePnPGeneric(obj, xy, k, distortion, flags=cv2.SOLVEPNP_IPPE_SQUARE)
        for rv, tv in zip(solutions[1], solutions[2]):
            if not np.isfinite(rv).all() or not np.isfinite(tv).all():
                continue
            rotation = cv2.Rodrigues(rv)[0]
            if np.min((obj @ rotation.T + tv.ravel())[:, 2]) <= 0.001:
                continue
            projected = cv2.projectPoints(obj, rv, tv, k, distortion)[0].reshape(4, 2)
            rms = float(np.sqrt(np.mean(np.sum((projected - xy) ** 2, axis=1))))
            if math.isfinite(rms):
                candidates.append((rms, rotation, tv))
    except cv2.error:
        return None, "pose solver failed"
    candidates.sort(key=lambda item: item[0])
    if not candidates or candidates[0][0] > 2.:
        return None, "no forward pose with reprojection error <= 2 pixels"
    if len(candidates) > 1 and candidates[1][0] - candidates[0][0] < 0.1:
        return None, "ambiguous planar pose; use a slightly oblique viewing pose"
    _, rotation, translation = candidates[0]
    pose = np.eye(4)
    pose[:3, :3], pose[:3, 3] = rotation, translation.ravel()
    return pose, "detected"
