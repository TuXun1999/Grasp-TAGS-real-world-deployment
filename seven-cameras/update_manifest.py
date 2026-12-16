#!/usr/bin/env python3
"""Regenerate the reviewed deployment allowlist; exclude runs, SDKs and secrets."""
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent
# Declare each public file. Do not glob JSON/env files: future private settings
# must never become part of a camera-node upload automatically.
PUBLIC_FILES = (
    '.gitignore',
    'PROVENANCE.json',
    'README.md',
    'REVIEW.md',
    'ROS2.md',
    'VALIDATION.json',
    'adapters.py',
    'calibration/README.md',
    'calibration/SHA256SUMS',
    'calibration/T_12mp_5mp.txt',
    'calibration/T_5mp_12mp.txt',
    'calibration/baseline-regression.json',
    'calibration/fleet-seven.json',
    'calibration/pair-12mp-to-5mp.json',
    'calibration/pair-validation-source.json',
    'calibration/verification.json',
    'config.json',
    'dashboard.py',
    'detector.py',
    'device_access.py',
    'geometry.py',
    'kinect/__init__.py',
    'kinect/bridge.cpp',
    'kinect/device.py',
    'kinect/vendor-headers/LICENSE',
    'kinect/vendor-headers/k4a/k4a.h',
    'kinect/vendor-headers/k4a/k4atypes.h',
    'kinect/vendor-headers/k4arecord/playback.h',
    'kinect/vendor-headers/k4arecord/record.h',
    'kinect/vendor-headers/k4arecord/types.h',
    'kinect/vendor-headers/scripts/99-k4a.rules',
    'kinect_pair.py',
    'launch.py',
    'node.py',
    'power/.gitignore',
    'power/README.md',
    'power/camera_off',
    'power/camera_on',
    'power/camera_power.py',
    'power/camera_status',
    'power/flir-switch.env.example',
    'power/install.py',
    'power/make_release.py',
    'preview.py',
    'previews/contact-sheet.jpg',
    'previews/d415-1083.jpg',
    'previews/d415-8342.jpg',
    'previews/flir-12mp.jpg',
    'previews/flir-5mp.jpg',
    'previews/index.html',
    'previews/kinect-1.jpg',
    'previews/kinect-2.jpg',
    'previews/l515.jpg',
    'previews/observations.json',
    'rendering.py',
    'requirements-cs1.txt',
    'requirements.txt',
    'ros2_bridge.py',
    'ros2_core.py',
    'ros2_smoke.py',
    'rs_controls.py',
    'run-node',
    'run-ros2',
    'selftest.py',
    'setup-node',
    'setup_python.py',
    'test_ros2_bridge.py',
    'ui.html',
    'update_manifest.py',
)


def main():
    files = {}
    for name in PUBLIC_FILES:
        path = ROOT / name
        if path.is_symlink() or not path.is_file() or not path.resolve().is_relative_to(ROOT):
            raise RuntimeError(f"Missing or unsafe public source file: {name}")
        files[name] = hashlib.sha256(path.read_bytes()).hexdigest()
    (ROOT / "manifest.json").write_text(json.dumps(dict(schema=1, files=files), indent=2) + "\n")
    print(f"Manifest updated: {len(files)} public files; runs/runtime/venvs/private settings excluded.")


if __name__ == "__main__":
    main()
