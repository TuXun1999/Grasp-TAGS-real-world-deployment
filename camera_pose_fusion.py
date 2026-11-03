"""Shared-tag camera calibration and main-first per-tag selection (no averaging)."""
from dataclasses import replace
from datetime import datetime, timezone
import json
import math
from pathlib import Path
import warnings

import numpy as np

from camera_config import camera_id_for_address
from camera_tag_pose import CameraPoseUnavailable, CameraTagPoseArray


def rigid_transform(value):
    """Check whether value is a valid SE3 transform"""
    matrix = np.asarray(value, dtype=float)
    if (matrix.shape != (4, 4) or not np.isfinite(matrix).all()
            or not np.allclose(matrix[3], [0, 0, 0, 1], atol=1e-6)
            or not np.allclose(matrix[:3, :3].T @ matrix[:3, :3], np.eye(3), atol=1e-5)
            or not math.isclose(np.linalg.det(matrix[:3, :3]), 1., abs_tol=1e-5)):
        raise ValueError("Camera extrinsics must be a finite rigid 4x4 transform.")
    return matrix.copy()


def tag_identity(sample):
    return (sample.family, sample.object.tag_id, sample.object.tag_size_m,
            sample.robot.tag_id, sample.robot.tag_size_m)


class MainCameraPoseFusion:
    def __init__(self, 
                 main_camera_ip, 
                 secondary_camera_ip, 
                 camera_frames, *,
                 extrinsics_path=None, 
                 main_T_secondary=None,
                 max_skew_s=.05):
        self.main_id = camera_id_for_address(main_camera_ip)
        self.secondary_id = camera_id_for_address(secondary_camera_ip)
        if self.main_id == self.secondary_id or set(camera_frames) != {self.main_id, self.secondary_id}:
            raise ValueError("Fusion needs two distinct configured cameras.")
        if not math.isfinite(max_skew_s) or max_skew_s <= 0:
            raise ValueError("Camera max_skew_s must be finite and positive.")
        self.frames = dict(camera_frames)
        self.max_skew_s = max_skew_s
        self.extrinsics_path = Path(extrinsics_path) if extrinsics_path is not None else None
        self.main_T_secondary = None
        self.identity = None
        self.metadata = dict(main_camera_id=self.main_id, secondary_camera_id=self.secondary_id,
                             main_camera_ip=main_camera_ip, secondary_camera_ip=secondary_camera_ip,
                             main_camera_frame=self.frames[self.main_id],
                             secondary_camera_frame=self.frames[self.secondary_id])
        if main_T_secondary is not None:
            self.main_T_secondary = rigid_transform(main_T_secondary)
        elif self.extrinsics_path is not None and self.extrinsics_path.exists():
            data = json.loads(self.extrinsics_path.read_text())
            for field in ("main_camera_id", "secondary_camera_id", "main_camera_frame", "secondary_camera_frame"):
                if data.get(field) != self.metadata[field]:
                    raise ValueError(f"Extrinsics {field} does not match the configured cameras.")
            self.main_T_secondary = rigid_transform(data["main_T_secondary"])
            self.identity = tuple(data["tag_configuration"]) if "tag_configuration" in data else None
            if data.get("accepted") is False:
                warnings.warn(
                    f"Using PROVISIONAL camera extrinsics from {self.extrinsics_path}: "
                    "independent validation has not passed. For explicitly authorized "
                    "provisional experiments only; keep camera mounts and optics unchanged.",
                    RuntimeWarning, stacklevel=2)

    def _validate(self, samples):
        identities = set()
        for camera_id, sample in samples.items():
            if camera_id not in self.frames or sample.camera_id != camera_id or sample.camera_frame != self.frames[camera_id]:
                raise CameraPoseUnavailable("Camera identity/optical frame changed.")
            identities.add(tag_identity(sample))
        if len(identities) > 1 or (self.identity is not None and any(value != self.identity for value in identities)):
            raise CameraPoseUnavailable("Camera tag configuration changed or differs between cameras.")

    def calibrate(self, samples):
        """Called once during world initialization, never during pose fallback."""
        self._validate(samples)
        if self.main_T_secondary is not None:
            return
        main, other = samples.get(self.main_id), samples.get(self.secondary_id)
        if main is None or not main.fresh_complete:
            raise CameraPoseUnavailable("Rough extrinsic calibration requires BOTH tags freshly detected in the main camera (not buffered).")
        if other is None:
            raise CameraPoseUnavailable("Rough extrinsic calibration requires a fresh secondary-camera reading.")
        if abs(main.stamp_ns - other.stamp_ns) / 1e9 > self.max_skew_s:
            raise CameraPoseUnavailable("Shared-tag calibration frames exceed --camera-max-skew.")
        candidates = []
        shared_tags = []
        for category in ("object", "robot"):
            a, b = getattr(main, category), getattr(other, category)
            if a.detected and b.detected:
                # main_T_secondary = main_T_tag @ inverse(secondary_T_tag)
                candidates.append(rigid_transform(a.T_camera_tag) @ np.linalg.inv(rigid_transform(b.T_camera_tag)))
                shared_tags.append(a.tag_id)
        if not candidates:
            raise CameraPoseUnavailable("No shared tag is visible in both cameras; cannot calibrate extrinsics.")
        if len(candidates) == 2:
            delta = np.linalg.inv(candidates[0]) @ candidates[1]
            angle = math.acos(np.clip((np.trace(delta[:3, :3]) - 1) / 2, -1, 1))
            if np.linalg.norm(delta[:3, 3]) > .1 or angle > .15:
                raise CameraPoseUnavailable("Shared tags disagree on camera extrinsics (>0.1 m or 0.15 rad).")
        matrix = rigid_transform(candidates[0])
        identity = tag_identity(main)
        if self.extrinsics_path is not None:
            # Never silently overwrite a previous physical calibration.
            with self.extrinsics_path.open("x") as output:
                json.dump({**self.metadata, "main_T_secondary": matrix.tolist(),
                           "tag_configuration": identity, "method": "rough_shared_tag",
                           "shared_tag_ids": shared_tags,
                           "calibrated_utc": datetime.now(timezone.utc).isoformat()}, output, indent=2)
                output.write("\n")
        self.main_T_secondary = matrix
        self.identity = identity

    def fuse(self, samples):
        """Return both tags in the MAIN optical frame, preferring main per tag."""
        self._validate(samples)
        if self.main_T_secondary is None:
            raise CameraPoseUnavailable("Camera extrinsics are not initialized; call define_world_pose().")
        selected = {}
        sources = []
        for category in ("object", "robot"):
            # A fresh secondary measurement beats a held main measurement.
            options = [(camera_id, samples[camera_id]) for buffered in (False, True)
                       for camera_id in (self.main_id, self.secondary_id)
                       if camera_id in samples and getattr(samples[camera_id], category).usable
                       and getattr(samples[camera_id], category).buffered == buffered]
            if not options:
                raise CameraPoseUnavailable(f"{category} tag is missing/stale in BOTH cameras.")
            camera_id, sample = options[0]
            tag = getattr(sample, category)
            matrix = rigid_transform(tag.T_camera_tag)
            if camera_id == self.secondary_id:
                matrix = self.main_T_secondary @ matrix
            selected[category] = replace(tag, T_camera_tag=matrix, camera_id=camera_id,
                                         stamp_ns=tag.stamp_ns or sample.stamp_ns)
            sources.append(sample)
        if (sources[0].camera_id != sources[1].camera_id
                and not any(tag.buffered for tag in selected.values())
                and abs(selected['object'].stamp_ns - selected['robot'].stamp_ns) / 1e9 > self.max_skew_s):
            raise CameraPoseUnavailable("Object/robot readings from different cameras exceed --camera-max-skew.")
        # Holding explicitly allows a bounded temporal mismatch. The reader
        # enforces each held measurement's original age on EVERY read.
        stamp = min(tag.stamp_ns for tag in selected.values())
        return CameraTagPoseArray(**selected, family=sources[0].family,
            time_utc=datetime.fromtimestamp(stamp / 1e9, tz=timezone.utc).isoformat(),
            age_s=max(sample.age_s + (sample.stamp_ns-selected[category].stamp_ns)/1e9
                      for category,sample in zip(('object','robot'),sources)), frame_id=None,
            camera_frame=self.frames[self.main_id], stamp_ns=stamp, camera_id=self.main_id)
