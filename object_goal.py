"""Absolute object-tag goal files, independent of the rollout's initial object frame.

The recorder uses the fixed main camera optical frame as its world reference.
A goal in another explicitly calibrated world can supply T_world_camera.
"""

from datetime import datetime, timezone
import json
import math
from pathlib import Path

import numpy as np


DEFAULT_GOAL_POSE_PATH = Path(__file__).resolve().with_name("object_goal.json")


def checked_transform(value, name):
    """Read a finite, proper SE(3) transform without correcting invalid data."""
    try:
        transform = np.asarray(value, dtype=np.float64)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"{name} must be a finite rigid 4x4 transform.") from exc
    if (transform.shape != (4, 4) or not np.isfinite(transform).all()
            or not np.allclose(transform[3], [0, 0, 0, 1], atol=1e-8, rtol=0)
            or not np.allclose(transform[:3, :3].T @ transform[:3, :3], np.eye(3), atol=1e-5, rtol=0)
            or not np.isclose(np.linalg.det(transform[:3, :3]), 1., atol=1e-5, rtol=0)):
        raise ValueError(f"{name} must be a finite rigid 4x4 transform.")
    return transform.copy()


def _validate_goal(goal):
    if not isinstance(goal, dict) or type(goal.get("schema_version")) is not int or goal["schema_version"] != 1:
        raise ValueError("Unsupported object goal format; expected schema_version: 1.")
    for field in ("world_frame", "camera_frame", "main_camera", "calibration_id",
                  "calibration_sha256", "profile", "tag_family"):
        if not isinstance(goal.get(field), str) or not goal[field].strip():
            raise ValueError(f"Object goal requires a nonempty {field}.")
    if goal.get("units") != "metres":
        raise ValueError("Object goal units must be 'metres'.")
    if type(goal.get("object_tag_id")) is not int or goal["object_tag_id"] < 0:
        raise ValueError("Object goal requires a non-negative integer object_tag_id.")
    size = goal.get("object_tag_size_m")
    if isinstance(size, bool) or not isinstance(size, (int, float)) or not math.isfinite(size) or size <= 0:
        raise ValueError("Object goal requires a positive finite object_tag_size_m.")
    if "object_id" in goal and (not isinstance(goal["object_id"], str) or not goal["object_id"].strip()):
        raise ValueError("Object goal object_id must be a nonempty string when supplied.")
    world_T_camera = checked_transform(goal.get("T_world_camera"), "T_world_camera")
    checked_transform(goal.get("T_world_object"), "T_world_object")
    if goal["world_frame"] == goal["camera_frame"] and not np.allclose(world_T_camera, np.eye(4), atol=1e-8, rtol=0):
        raise ValueError("T_world_camera must be identity when world_frame equals camera_frame.")
    return goal


def load_goal_pose(path=DEFAULT_GOAL_POSE_PATH):
    """Load and validate a full absolute pose before any robot connection."""
    path = Path(path).expanduser().resolve()
    try:
        goal = json.loads(path.read_text())
    except FileNotFoundError as exc:
        raise FileNotFoundError(f"Object goal file not found: {path}. "
                                "Record one first with: python record_object_pose.py --output <file>") from exc
    except (OSError, json.JSONDecodeError) as exc:
        raise ValueError(f"Cannot read object goal file {path}: {exc}") from exc
    try:
        return _validate_goal(goal)
    except ValueError as exc:
        raise ValueError(f"Invalid object goal file {path}: {exc}") from exc


def goal_in_camera_frame(goal, reader, *, object_id=None):
    """Check the goal's reference/profile, then express its target in the main frame."""
    _validate_goal(goal)
    expected = {
        "main_camera": reader.main_camera,
        "camera_frame": reader.camera_frame,
        "calibration_id": reader.bundle["id"],
        "calibration_sha256": reader.calibration_hash,
        "profile": reader.profile,
        "tag_family": reader.tag_family,
        "object_tag_id": reader.object_tag_id,
    }
    for field, value in expected.items():
        if goal[field] != value:
            raise ValueError(f"Object goal {field}={goal[field]!r} does not match current {value!r}; "
                             "record the goal with the same camera/calibration/profile as the planner.")
    if not math.isclose(goal["object_tag_size_m"], reader.sizes[str(reader.object_tag_id)], abs_tol=1e-9, rel_tol=0):
        raise ValueError("Object goal tag size differs from the selected camera profile.")
    if object_id is not None and goal.get("object_id", object_id) != object_id:
        raise ValueError(f"Object goal belongs to {goal['object_id']!r}, not {object_id!r}.")
    return np.linalg.solve(checked_transform(goal["T_world_camera"], "T_world_camera"),
                           checked_transform(goal["T_world_object"], "T_world_object"))


def save_goal_pose(path, reader, sample, *, object_id=None, overwrite=False):
    """Save a fresh object detection; the robot tag and measuring camera are not fixed."""
    tag = sample.object
    if not tag.detected or tag.buffered or tag.T_camera_tag is None:
        raise ValueError("Recording an object goal requires a fresh, unbuffered object detection.")
    if sample.camera_frame != reader.camera_frame or sample.family != reader.tag_family or tag.tag_id != reader.object_tag_id:
        raise ValueError("Object detection does not match the configured main frame/tag identity.")
    goal = dict(
        schema_version=1, units="metres", world_frame=reader.camera_frame,
        camera_frame=reader.camera_frame, main_camera=reader.main_camera,
        calibration_id=reader.bundle["id"], calibration_sha256=reader.calibration_hash,
        profile=reader.profile, tag_family=reader.tag_family,
        object_tag_id=tag.tag_id, object_tag_size_m=tag.tag_size_m,
        T_world_camera=np.eye(4).tolist(),
        T_world_object=checked_transform(tag.T_camera_tag, "T_world_object").tolist(),
        recorded_at_utc=datetime.now(timezone.utc).isoformat(),
        measurement_stamp_ns=int(tag.stamp_ns), source_camera=str(tag.camera_id),
    )
    if object_id is not None:
        goal["object_id"] = object_id
    # Use the same identity checks as the planner before writing the file.
    goal_in_camera_frame(goal, reader, object_id=object_id)
    path = Path(path).expanduser().resolve()
    path.parent.mkdir(parents=True, exist_ok=True)
    try:
        with path.open("w" if overwrite else "x") as stream:
            json.dump(goal, stream, indent=2, allow_nan=False)
            stream.write("\n")
    except FileExistsError as exc:
        raise FileExistsError(f"Goal file already exists: {path}. "
                              "Choose another --output or use --overwrite.") from exc
    return goal
