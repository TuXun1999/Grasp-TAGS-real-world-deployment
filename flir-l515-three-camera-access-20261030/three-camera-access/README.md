# Two FLIRs + L515: images, AprilTags and shared-frame poses

## Open all three now (using your existing CS1 SSH key)

Run on your computer:

```bash
ssh -t -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:8788:127.0.0.1:8788 cs1@10.0.0.211 \
  'cd /home/cs1/repos/flir-apriltag/standalone/three-camera-access && exec python3 viewer.py --port 8788 --seconds 3600'
```

Open **http://127.0.0.1:8788/**. Keep that terminal open; Ctrl-C ends only your
viewer. These files are already deployed at that CS1 path. Alternatively run
`./run-via-cs1` from the extracted bundle. If port8788 is in use, change both
forwarding port numbers and `--port` to the same free port.

The UI shows exactly the 5MP FLIR,12MP FLIR and L515: RGB previews, native-image
tag outlines, IDs, detection Hz, freshness and independent3D poses. It includes
room-fit/pan/zoom, source colors, physical tag sizes, trails and follow mode.
The saved room cloud is historical context; surfaces are not live depth.

This is a standard-library read-only client of the current capture service at
http://10.0.0.20:8790. It does not open camera SDKs or take control from the running
fleet. CS1 is an allowed API peer; an arbitrary laptop may not be. The SSH command
runs the client on CS1 and forwards only its loopback UI. No RPM SSH login or new
packages are needed. No passwords, private SSH keys or switch credentials are
included. Access uses your existing CS1 key.

The upstream capture is bounded and may stop; the viewer reports disconnected
instead of inventing new frames or restarting cameras. The UI itself exits after
one hour. Ask Adam to start a new capture if the upstream owner has stopped.

## Python image and tracking access

On CS1, in this directory:

```bash
python3 client.py
python3 client.py --camera l515 --save-jpeg l515-preview.jpg
python3 client.py --camera flir-12mp --save-jpeg flir12-preview.jpg
```

A new output JPEG filename is required (no overwrite). In your own Python code:

```python
from client import CameraClient

client = CameraClient()              # execute on CS1 or another allowed peer
status = client.status()
for camera, observation in client.observations().items():
    print(camera, observation['state'])
    for tag in observation['poses']:
        print(tag['tag_id'], tag['size_m'], tag['pose'], tag['rms_px'])
        # pose is T_reference_tag, with reference = 12MP FLIR optical frame
        # translation is meters; rotation is the upper-left3x3 matrix

jpeg = client.preview('flir-5mp')    # compressed preview, not full native Bayer
calibration = client.calibration()  # model,K,distortion,T_reference_camera
```

`observations()` returns polled per-camera snapshots with measured/stale status,
frame ID/epoch and pose ambiguity. Check status and observation age before use.
It is not a lossless frame subscription. Native full-resolution capture and tag
processing continue in the existing capture service; preview images are reduced
and usually2Hz. Actual detection Hz is displayed separately. The UI checks preview
sequence before/after fetching pixels, so overlays use the matching preview's
corners. A changing preview is skipped rather than mislabelled.

`client.subscribe()` exposes the receiver's central track SSE, which may be empty:
strict cross-camera fusion is still gated by unvalidated exposure timing and
calibration covariance. Use `observations()` for the visible independent poses.
Do not use these provisional poses for unsupervised robot control.

## Cameras and geometry

| Camera | Address / host | Serial | Native RGB profile |
|---|---|---|---|
| FLIR5MP |10.0.0.51|19476401|2448x2048 BayerRG8,4Hz current profile|
| FLIR12MP |10.0.0.52|21440326|4096x3000 BayerRG8,4Hz current profile|
| L515 |USB on CS1,10.0.0.211|f1371463 (USB00000000F1371463)|1920x1080 YUYV,30Hz requested,RGB only|

Current observed detection rates are about4Hz each FLIR and25Hz L515; these are
not guarantees or hardware maxima. L515 depth is intentionally disabled because
of interference and its previous depth freshness failure. All current camera
internal-temperature cutoffs are80C; hostCPU temperature is not a software stop.

Tags are tag36h11: **ID7=175mm**, **ID1=110mm**, fixedID2=146mm, measured across
the black square, excluding the white border. Do not reuse old200/120mm prints
with the same IDs under these sizes. Sizes are in `targets.json`.

`calibration/` contains the selected intrinsics and camera-to-reference transforms
for these three cameras from solve-full-20261030T000428Z, as used by the live
receiver. Convention: `p_reference = T_reference_camera @ p_camera` and
`T_reference_tag = T_reference_camera @ T_camera_tag`.
The reference is the 12MP optical frame (Xright,Ydown,Zforward), not Spot body,
gravity/world or fixedtag2. The connected view/reprojection checks passed, but
absolute metric accuracy, timing and full uncertainty remain provisional. Preserve
model distinctions: the5MP is fisheye;12MP/L515 use their bundled camera models.

## Acquisition source and a later three-camera-only session

`capture-source/` is an explicit source snapshot of the current acquisition,
transport, detection, projection and ownership code. In particular:

- `flir_apriltag/fleet/source.py`: `real_sense()` is the L515SDK acquisition path;
  `flirs()` wraps the checked native FLIR pair. L515 RGB is extracted from YUYV.
- `standalone/realsense-fleet/device_access.py`: existing temporary USBACL and
  serial-lock handling, with restoration.
- `flir_apriltag/stereo_ptp.py` + `native/`: FLIR scheduled/PTP pair, payload/CRC/
  sequence validation and camera/network-setting restoration.
- `flir_apriltag/fleet/detection.py`, `geometry.py`, `individual.py`: AprilTag
  corners and poses with the correct distortion model and tag size.

These source files are for inspection/integration. The snapshot is **not** a new
complete SDK installation: use the installed repository and locked environments
on RPM/CS1, including native SDKs/vendor libraries and helper scripts. Proprietary
SDK binaries, raw recordings and credentials are excluded.

After the current fleet owner has stopped cleanly, with Adam's confirmed readiness,
the existing RPM installation can capture only these three cameras:

```bash
cd /home/adam/repos/flir-apriltag
./scripts/fleet-track run \
  --config config/fleet-tracking-print-tags.json \
  --cameras flir-5mp,flir-12mp,l515 --seconds 3600 \
  --out "data/fleet-tracking/three-$(date -u +%Y%m%dT%H%M%SZ)"
```

This command uses the existing CS1 SSH alias/environment to own only the L515
and RPM to own the FLIR pair. Do not run it beside another camera owner. It is
provided for Adam/the owning installation; the read-only viewer above needs no
RPM SSH access. No automatic restart, ownership takeover, optics or robot motion.

## Validation and provenance

Client/UI: Python compilation and JavaScript parsing; actual read-only upstream
access, native preview-coordinate overlays, calibration filtering and browser
rendering checked against the current receiver. No new SDK capture or camera
restart was performed to validate this package. Original capture guards remain
in the existing pipeline. See `PROVENANCE.json` and `MANIFEST.sha256` for the
exact source and calibration files; the repository is dirty/uncommitted.
