# L515 camera server on CS1

**Start with [START-HERE.md](START-HERE.md). Run `bash start-l515.sh` on your computer for a one-hour live session. It starts the remote server and opens the local forwarding connection.**

Device: Intel RealSense L515, SDK serial `f1371463`, USB serial `00000000F1371463`, firmware 1.5.8.1. Server: `cs1@10.0.0.211` (1 Gb/s Ethernet).

## Existing installation: run on CS1

The installed project is `/home/cs1/repos/flir-apriltag/standalone/realsense-fleet`. Use its existing `.venv` with Python 3.10, RealSense SDK 2.54.2.5684, OpenCV 4.14.0.94, and NumPy 2.2.6. The archive's source is a snapshot from RPM; this handoff does not deploy files or restart cameras.

**Before acquisition:** confirm the scene is ready and check that no fleet/standalone process already owns serial f1371463. The camera lock is `/tmp/realsense-f1371463.lock`; do not force ownership or stop someone else's capture. If the camera is already in the unified fleet, use its existing API instead of launching another SDK reader. No permission, network, firmware, driver, or exposure changes are required by this handoff.

Open a terminal on your computer and run the following foreground command. It starts a one-hour RGB/depth capture and keeps its cached preview available for another 60 seconds. A fresh output directory is generated on CS1. The separate remote port 18774 avoids the historical viewer port 8774; choose another free pair if these are occupied.

```bash
ssh -t -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:8774:127.0.0.1:18774 cs1@10.0.0.211 \
  'cd /home/cs1/repos/flir-apriltag/standalone/realsense-fleet && exec ./run --serial f1371463 --bind 127.0.0.1 --port 18774 --seconds 3600 --serve-seconds 3660 --color-format yuyv --color-width 1920 --color-height 1080 --depth-width 1024 --depth-height 768 --fps 30 --out "../../data/l515-xun-$(date -u +%Y%m%dT%H%M%SZ)"'
```

Open **http://127.0.0.1:8774/** and leave the terminal open. Ctrl-C stops the foreground server. Closing the browser alone does not stop acquisition. Maximum acquisition is one hour, with no automatic retry. For a short test, use `--seconds 30 --serve-seconds 300`. Requested 30 FPS is not a guaranteed fresh-frame rate.

The nonroot viewer temporarily grants and restores serial-specific USB/video/HID ACLs only when needed, using CS1's existing noninteractive sudo authorization for `setfacl`. It does not install permanent udev rules. If that authorization is unavailable, it fails rather than requesting credentials through chat.

## APIs and data

All routes below use the same local forwarded base URL:

| Route | Result |
|---|---|
| `/` | RGB and depth browser UI |
| `/status` | Capture state, frame age, stream counters, rates, temperatures and errors |
| `/calibration` | Factory color/depth intrinsics, depth scale, internal depth-to-color transform |
| `/color.jpg` | Reduced JPEG preview of native color |
| `/depth.jpg` | Colored depth preview, not metric depth data |

```bash
curl -fsS http://127.0.0.1:8774/status
curl -fsS http://127.0.0.1:8774/calibration
python3 client.py --url http://127.0.0.1:8774
```

The native SDK captures YUYV 1920x1080 color and Z16 1024x768 depth at 30 requested FPS. A separate worker creates JPEG previews (default 10 Hz); browser refresh, preview rate, and sensor fresh-frame rate are different. Inspect stream IDs/timestamps and state before consuming cached images. RGB and depth use their separate native FOVs; the displayed depth is not registered to RGB.

Each output directory contains capture configuration, source snapshot, per-frame `frames.jsonl`, `calibration.json`, status/completion/error records, and final native snapshots on successful capture. `depth-raw.png` is a uint16 metric-depth source after multiplication by `depth_scale_m`; `color-native.bin` plus `snapshot-layout.json` preserves native color layout. These are end-of-run snapshots, not a continuous raw recording or HTTP raw-depth stream.

The viewer itself does not perform AprilTag detection or fleet pose fusion. For tag/pose access, use the previously shared three-camera client on CS1: `/home/cs1/repos/flir-apriltag/standalone/three-camera-access`. Its source receiver must be running; it does not acquire cameras. This archive includes the L515 fleet extrinsics and matching color intrinsics as reference, but the standalone viewer does not apply them.

## Calibration and low-level SDK

- `calibration/factory-rgb-depth.json`: original factory internal calibration (28 October capture).
- `calibration/fleet-l515-extrinsics.json`: latest L515 color transform `T_reference_camera`, mapping camera points into the 12 MP FLIR optical frame with column vectors and meters. This is not a world/Spot transform. Its embedded color intrinsics match the fleet calibration; do not mix them with factory intrinsics for calibrated fleet poses.
- `reference/sdk-inventory.json`: recorded device stream profiles, option ranges/read-only flags, sensor details, and factory parameters. It is a dated inventory, not a promise every mode works concurrently.
- `probe.py`: inventory utility; it opens devices but does not start streams. Use only with camera ownership/permissions established.

Python SDK entry points used here include `rs.pipeline`, `rs.config.enable_device/enable_stream`, `wait_for_frames`, `get_color_frame/get_depth_frame`, frame IDs/timestamps/domains/strides, `get_intrinsics`, `get_extrinsics_to`, `get_depth_scale`, and sensor option enumeration/readback. See `viewer.py` and `probe.py` for working examples.

## Runtime guards and observed limits

Camera temperature cutoff **80 C**, per-stream **5-second freshness** checks, buffer geometry and monotonically advancing timestamps/counters are enforced. This standalone viewer has no software host-CPU temperature cutoff. A prior long run developed frozen depth while RGB continued; `freshness.py` now checks each stream independently. An earlier bounded test measured about 24.87 fresh Hz color and 30.01 Hz depth; later bounded depth tests worked, but long-duration depth reliability remains unresolved. No fresh camera test was performed for this handoff.

Native RGB+depth delivered about 1.20 Gb/s of SDK image bytes in the earlier pilot, exceeding CS1's 1 Gb/s Ethernet. This server sends compressed previews; its native frames remain on CS1. Cross-camera capture timing and absolute metric accuracy are not independently validated.

## Installing the snapshot elsewhere

Use an isolated project environment; do not overwrite CS1's working environment just to use this archive. On a compatible Linux x86_64 host with UV and Python 3.10 available:

```bash
uv sync --frozen --python 3.10
```

The pinned SDK retains L515 support; newer SDK versions should not be substituted without checking L515 compatibility. OS USB permissions/ACL utilities must already be provisioned by the machine administrator. No SDK binaries, camera images, SSH keys, passwords, or environment secrets are included.

`MANIFEST.json` records exact file hashes and source provenance. `reference/realsense-fleet-history.md` is the historical project guide; this README supplies the focused current handoff and takes precedence over older dated environment/runtime statements.
