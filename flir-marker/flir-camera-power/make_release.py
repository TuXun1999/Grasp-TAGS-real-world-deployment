#!/usr/bin/env python3
"""Build a credential-free ZIP from an explicit public-file allowlist."""
import argparse
from pathlib import Path
import zipfile

HERE = Path(__file__).resolve().parent
PUBLIC_FILES = (
    "README.md", ".gitignore", "camera_power.py", "camera_on", "camera_off", "camera_status",
    "install.py", "make_release.py", "flir-switch.env.example", "test_camera_power.py",
)


def build_release(output):
    output = Path(output)
    for name in PUBLIC_FILES:
        if not (HERE / name).is_file() or (HERE / name).is_symlink():
            raise RuntimeError("Missing or symlinked public package file: " + name)
    with zipfile.ZipFile(output, "x", compression=zipfile.ZIP_DEFLATED) as archive:
        for name in PUBLIC_FILES:
            archive.write(HERE / name, "flir-camera-power/" + name)
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, default=HERE.parent / "flir-camera-power.zip")
    args = parser.parse_args()
    try:
        output = build_release(args.output.expanduser())
    except (RuntimeError, OSError) as exc:
        parser.exit(1, f"Release creation failed: {exc}\n")
    print("Created " + str(output))
    print("Only allowlisted public files were included; real credentials and personal setup scripts were excluded.")


if __name__ == "__main__":
    main()
