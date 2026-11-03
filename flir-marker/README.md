# FLIR AprilTag poses over ROS 2

Prepared for Xun by Adam, 18 October 2026. This folder works independently of
the FLIR/Spot repository: it contains capture code, marker detection/pose code,
a small CLI, pinned Python requirements, and the current camera's intrinsics.
The deployment version publishes tag poses through ROS 2 instead of JSON
files. It does not need Spot/Bosdyn or Git. The two-tag topic uses the included
`flir_tag_msgs` ROS interface package.
Camera discovery (`--list`) and the detector itself still work without ROS.

For independent capture with main-object / secondary-robot assignments,
see [Dual-camera operation](DUAL_CAMERA.md). Arrays now include `camera_id`;
rebuild/source the ROS interface and restart old publisher/subscriber processes.

## Camera power management

The canonical desktop power utility is [flir-camera-power](flir-camera-power/README.md).
It has one per-user installer, saved wired-interface settings, and a public ZIP
builder that excludes credentials. No ROS, Conda, SSH account, or camera capture
is needed for power management. The upstream power-code reference is retained
at [flir-camera-power/upstream/20261026](flir-camera-power/upstream/20261026/README.md);
it is not the package to run or share for new installations.

## Calibration source bundles

The active 30 October calibration comes from the confirmed 200/120 mm bundle
at [`../confirmed-tags-200-120mm-and-extrinsics/confirmed-tags-and-extrinsics`](../confirmed-tags-200-120mm-and-extrinsics/confirmed-tags-and-extrinsics/README.md).
Both active FLIR intrinsic files and `../camera_extrinsics.json` use its
`solve-full-20261030T000428Z` camera geometry. The 5MP remains fisheye; the 12MP
remains pinhole/radtan. Camera-to-camera transforms are not scaled by tag size.
Restart the publisher and robot runner after this update.

The prior calibration sources remain archived here:

- [calibrations/source-20261026](calibrations/source-20261026/README.md): original
  per-serial intrinsic JSONs. Active capture files remain `calibration.json`
  and `calibrations/21440326.json` for compatible existing commands.
- [extrinsics/source-20261026](extrinsics/source-20261026/README.md): original
  relative-camera matrices and provisional validation/provenance records.
  The active deployment-format file remains `../camera_extrinsics.json`.

These archived JSONs retain their original bytes and statuses. Each source
bundle includes a manifest. Active calibration provenance now points to the
confirmed bundle; its connected reprojection checks are accepted, while absolute
metric accuracy and timing remain provisional. See the root README for the
pre-update backup and full source details.

## Hardware and calibration scope

The live capture adapter supports the two camera identities in Adam's ROI
delivery, using native **BayerRG8** over GigE:

| `--serial` | Camera | Full sensor image | Default calibration |
| --- | --- | --- | --- |
| `19476401` (default) | Blackfly S BFS-PGE-50S5C | 2448 × 2048 | `calibration.json` (fisheye) |
| `21440326` | Blackfly S BFS-PGE-122S6C | 4096 × 3000 | `calibrations/21440326.json` (pinhole) |

It rejects an unexpected serial/model or mismatched live calibration. For
another FLIR, adapt the features and calibrate that camera/lens first.
This is an Ubuntu/Linux Aravis example, not a Windows/PySpin package.

The example object marker is **AprilTag tag36h11, ID 7, black square 0.200 m**;
the example robot marker is **ID 9, black square 0.120 m**. These are examples,
not measurements of your two printed tags.
Measure the outside edge of the black square; exclude the white margin.
Set `--object-tag-id`, `--robot-tag-id`, and the corresponding tag sizes to
match your actual markers. Wrong physical size scales translation incorrectly.

**Each included calibration applies only to its own serial with the unchanged
calibrated lens/focus/zoom (16 October for 5MP, 20 October for 12MP). It does not
apply to replacement optics, another camera, binning, or resized input.**
Native hardware crops are supported by translating detected corners back to
full-sensor pixels before using the original intrinsics. A saved cropped image
without its sensor offset is not valid input to offline `--image` mode.
The code cannot detect a physical lens/focus change. Recalibrate if any of those
changed; do not simply edit the serial or mark a new calibration accepted.
Moving the whole camera preserves intrinsics, but changes its world transform.

The calibration passed pixel-fit checks (training RMS 0.1883 px); independent
metric position/orientation accuracy has not been established. The exported
JSON preserves the original quality-check flags and source SHA256, omitting
training-image paths and unrelated session data.

## 1. Install dependencies on Ubuntu 24.04 / Python 3.12

Use the existing Python 3.12 deployment environment with ROS 2 Jazzy. Install
the system packages below only if missing; ROS's APT repository must already be
configured. No installation is performed automatically by this program.

```bash
sudo apt-get update
sudo apt-get install python3-gi gir1.2-aravis-0.8 libgl1
sudo apt-get install ros-jazzy-rclpy ros-jazzy-geometry-msgs ros-jazzy-diagnostic-msgs
sudo apt-get install ros-jazzy-ament-cmake ros-jazzy-rosidl-default-generators

conda activate real-world-deployment
source /opt/ros/jazzy/setup.bash
cd /home/txramsey/RL/Grasp-TAGS-real-world-deployment/flir-marker
# Only if the camera Python dependencies are not already installed:
python -m pip install -r requirements.txt
```

Build the included two-tag ROS interface with the system Python used by Jazzy:

```bash
source /opt/ros/jazzy/setup.bash
cd /home/txramsey/RL/Grasp-TAGS-real-world-deployment/flir-marker/ros_interfaces
cmake -S flir_tag_msgs -B build -DCMAKE_INSTALL_PREFIX="$PWD/install" -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build build --parallel 4
cmake --install build
source install/share/flir_tag_msgs/local_setup.bash
ros2 interface show flir_tag_msgs/msg/TagPoseArray
```

Source both Jazzy and `install/share/flir_tag_msgs/local_setup.bash` in each
publisher/subscriber terminal. The generated Python code works with the
deployment environment's Python 3.12. Build artifacts live under
`ros_interfaces/build` and `ros_interfaces/install`.

The helpers append `/usr/lib/python3/dist-packages` for Ubuntu's GI/ROS Python
dependencies without replacing the environment's NumPy/OpenCV. Python must
match the system ROS/GI ABI (3.12 for this Jazzy installation). Source only the
intended ROS distribution in each terminal, not both Jazzy and Rolling.
ROS packages and native Aravis are installed through APT, not pip.

On RPM, the existing project environment can run this extracted folder without
new installs. Because RPM uses an extracted Aravis runtime, optionally set:

```bash
export FLIR_ARAVIS_RUNTIME=/home/adam/repos/flir-apriltag/data/commissioning/2026-10-14/runtime/root/usr/lib/x86_64-linux-gnu
/home/adam/repos/flir-apriltag/.venv/bin/python run.py --help
```

That environment override is optional and is not needed with system Aravis.
The code itself contains no dependency on that RPM path or repository.

## 2. Discover the camera

Connect the camera through the lab's PoE/GigE network. The host interface must
be able to reach the camera's subnet. Close other applications that own it.
The code does not change host networking, camera IP, focus, or zoom.

```bash
python run.py --list
```

Copy `device_id` (or the current `address`) for serial 19476401. Do not rely on
an old IP address. Discovery does not acquire images. If discovery is empty,
check PoE, cable, interface/subnet and firewall with the lab's network setup.
Do not force camera ownership or kill another user's process.

## 3. Capture and estimate the marker pose

Before running, confirm the camera/marker are physically ready, the calibrated
optics are unchanged, and the tag size is correct. Replace the camera argument
below with the result from discovery. Choose a new output directory each run.

```bash
python run.py --live --camera 'DEVICE_ID_FROM_LIST' \
  --calibration calibration.json --tag-family tag36h11 \
  --object-tag-id 7 --robot-tag-id 9 \
  --object-tag-size-m 0.2 --robot-tag-size-m 0.12 \
  --resolution 512 --hz 0 --exposure-us 4000 --seconds 300 \
  --preview --preview-hz 10 --out runs/two-tags-001
```

The two IDs must differ. Both markers currently use the same `--tag-family`.
`--tag-size-m` defaults to 0.2 m for both tags when a per-tag size is omitted;
pass each measured size if they differ.

Omit `--preview` for the fastest pose-only path or on a headless machine. Use
4000 us exposure only if the lighting permits reliable detection; the default
remains 20000 us. Manual gain defaults to **12.0412 dB** for the 5 MP camera
(19476401; two stops, 4x amplification) and **24.0824 dB** for the 12 MP camera
(21440326; four stops, 16x amplification), relative to the previous 0 dB baseline.
These defaults follow the camera serial in both single- and dual-camera modes.
`--gain-db` overrides the absolute gain of both cameras; use `--gain-db 0` for
the previous baseline. Restart the publisher to apply a changed setting.
The requested Hz is a camera cap, not a guarantee of detector or ROS delivery
throughput. Old `--fps` arguments remain accepted.

Stop with Ctrl-C, Q/Esc, or closing the preview window. Live runs are bounded
(default 300 s, maximum 3600 s), stop after five seconds without a complete
frame, and stop at a sensor temperature of 70 C. SIGINT/SIGTERM and ordinary
errors enter the settings-restoration path. Unplugging the camera or killing
the process with SIGKILL can prevent restoration; inspect the saved status.
The program never commands Spot, acquires a robot lease, or operates an E-stop.

Camera acquisition temporarily changes exposure/auto modes, pixel format,
hardware acquisition ROI and frame-rate settings. It snapshots original settings and
attempts to restore and verify them on exit. It shares RPM's serial-specific
lock `/tmp/flir-roi-sweep-19476401.lock` and refuses another camera owner.

## 3a. High-frequency two-tag ROI capture

This ports `flir-roi-tracker-frequency(1)/flir-roi-tracker`, especially its
README, `scripts/roi_camera.py` and `flir_apriltag/roi_tracking.py`, into the
existing ROS publisher. The supplied standalone directory remains unchanged.
There is no dependency on its extraction path, web server, or pose JSON output.

Each camera starts with full-sensor search. In dual-camera mode, **main tracks only the object tag and
secondary tracks only the robot tag**. A hardware ROI follows that assigned
tag, with a 24-pixel margin where sensor bounds allow. Other visible tags are
ignored for pose estimation and crop placement. Three consecutive frames
without the assigned tag trigger full-frame reacquisition; a visible unassigned
tag does not prevent this. There is no periodic search for the unassigned tag.
The unassigned ROS entry remains invalid with `NOT TRACKED BY THIS CAMERA`.
Single-camera mode still encloses both visible tags and periodically searches
for a missing tag when only one is tracked.

- `--resolution 512` (alias `--crop-size`): minimum native width/height, not
  image resizing. Choices are 256, 512, 768, 1024, 1536, or 0. Unlike the
  single-tag demo's square crop, this ROI can grow independently in width and
  height to enclose the assigned tag. In single-camera mode it can instead
  enclose both tags; dual-camera mode never expands to include the other tag.
- `--resolution 0`: full-sensor mode for comparison or fallback.
- `--roi-search-interval 2`: single-camera mode only, seconds between full-frame
  searches for the missing tag. Dual-camera mode searches only after losing its
  assigned tag, regardless of this option.
- `--hz 0` (alias `--fps`): disable the camera rate limiter. Positive values
  request a rate cap. An old `--fps 12` still limits capture to 12 Hz.
- `--exposure-us`: unchanged optics/calibration, but shorter exposure may
  permit higher rates. It needs sufficient light and does not ensure 50 Hz.
- `--preview-hz 10`: optional drawing work is limited separately. No color
  conversion or JPEG/browser work occurs on the normal pose-only path.
- `--opencv-threads 2`: explicit OpenCV worker count, as in Adam's tracker.
- `--report-interval 1`: rate/timing log interval; 0 disables these messages.

ROI moves stop acquisition, replace the stream/buffers, verify readback, and
restart. Normal crop moves are limited to 4 Hz; returning from full-frame
search can crop immediately. This is the **crop update rate**, not a 4 Hz pose-publication cap.
Offsets preserve Bayer phase and camera increments; stale-region headers and
truncated payloads are rejected. Duplicated-Y ROI metadata is handled only for
the observed pairs `19476401 / 1702.2.1.0` and `21440326 / 2103.0.333.0`.
Only the exact header pattern `(X, X, width, height)` is eligible: header
X/dimensions must match, a fresh **full hardware ROI readback** must equal the
expected ROI, and the payload must contain exactly `width*height` BayerRG8
bytes. Unknown firmware and other header mismatches still fail closed. The
first accepted correction is recorded in `settings/first-header-y-correction.json`.
This handles the observed metadata pattern without claiming whether it arises
in device firmware or the capture library. Settings restoration remains active.

The pose solver and its ambiguity/reprojection gates remain unchanged. ROI
corners are translated by `(OffsetX, OffsetY)` **before** fisheye/pinhole
undistortion and PnP. Published `T_camera_tag` therefore stays in the same
calibrated camera optical frame. The standalone demo's filtered/predicted
display poses are deliberately not published as new ROS measurements.

Every reporting interval, the log separates:

- `camera`: device-timestamp/frame-ID acquisition estimate, including skipped
  buffers; resets after a crop/stream change and needs two samples.
- `processed/published`: new frames actually detected and submitted to ROS.
- `valid object`, `robot`, `BOTH`: fresh accepted pose rates. `BOTH` is the
  rate usable by the current high-level consumer.
- `detection`: latest detector + pose-solver duration, not a mean latency.

Check DDS reception in another sourced terminal:

```bash
ros2 topic hz /flir/tag36h11/tags
```

This command also counts incomplete arrays; use the publisher's `BOTH` metric
to distinguish usable two-tag updates. `status.json` saves the final rolling
rate snapshot and latest read/conversion/detection/publish timings, crop-change
count and rejected/discarded buffer counts. There are no per-frame pose files.
Host receive timestamps are still assigned **before detection**, not at
publication. No timer republishes cached poses to manufacture a 50 Hz stream;
the existing subscriber's freshness limits remain in force.

For the supplied 12MP camera, explicitly select its identity and calibration:

```bash
python run.py --live --camera '12MP_DEVICE_ID_FROM_LIST' --serial 21440326 \
  --object-tag-id 7 --robot-tag-id 9 \
  --object-tag-size-m 0.2 --robot-tag-size-m 0.12 \
  --resolution 768 --hz 0 --exposure-us 4000 --seconds 30
```

`--interface LOCAL_WIRED_IPV4` optionally selects the host's wired address,
not its interface name. No networking or camera IP changes are performed.
As noted in Adam's README, the 12MP ROI path still needs a supervised physical
check. Neither that delivery nor this ROS port establishes an achieved 50 Hz
rate. Benchmark first with Spot control stopped, using a short bounded camera
run, then inspect valid-pair rate, lighting, loss/reacquisition and restoration.

## 4. Subscribe to the ROS topic

In single-camera mode, every frame produces one `flir_tag_msgs/msg/TagPoseArray` on
`/flir/tag36h11/tags` (override with `--tags-topic`). Its contract is:

With `--dual-camera`, this topic instead carries `MultiCameraTagPoseArray`
containing the native main-object and secondary-robot readings. Each array
retains both identities, marking the unassigned tag `NOT TRACKED BY THIS CAMERA`.
The robot runner requires saved camera extrinsics to combine the readings. See
[the dual-camera contract](DUAL_CAMERA.md#ros-contract); restart subscribers
with `--camera-dual` when changing publisher mode.

```text
header                  camera optical frame and one host receive timestamp
tag_family              common AprilTag family for both configured IDs
camera_frame_number     hardware frame number; -1 for offline/no frame
camera_id               source camera serial, independent of its current IP
tags[0]                 {tag_id: object ID, category: "object", detected, buffered,
                         measurement_stamp, measurement_frame_number,
                         pose: geometry_msgs/Pose, tag_size_m, reason}
tags[1]                 {tag_id: robot ID, category: "robot", detected, buffered,
                         measurement_stamp, measurement_frame_number,
                         pose: geometry_msgs/Pose, tag_size_m, reason}
```

`tags` is a fixed-length array of two records. If one or both tags are absent,
ambiguous, or rejected by pose checks, those records still publish with
`detected=false` and a reason such as `TAG NOT FOUND`. A brief detection loss
can carry a bounded last-known pose marked `buffered=true`; its original
measurement timestamp/frame are preserved. By default this hold lasts at most
0.5 seconds (`--pose-hold-seconds`; 0 disables). This applies independently to
either missing tag and reuses the last pose without predicting motion.
If neither `detected` nor
`buffered` is true, the default `pose` has no meaning. On startup, shutdown, and
capture failure, both records are invalid. A final shutdown message cannot be
guaranteed if the process or network fails, so consumers still need a timeout.

Inspect the array in a second terminal:

```bash
source /opt/ros/jazzy/setup.bash
source /home/txramsey/RL/Grasp-TAGS-real-world-deployment/flir-marker/ros_interfaces/install/share/flir_tag_msgs/local_setup.bash
ros2 topic echo /flir/tag36h11/tags
```

Each valid `pose` is `T_camera_tag`: metres and ROS quaternion order (x, y, z,
w), with tag axes defined below. `header.frame_id` defaults to
`flir_camera_optical_frame` in single-camera mode; dual mode uses serial-specific
frames (override the base with `--frame-id`). The timestamp is host
time immediately after receiving/loading the frame, before detection. It is not
a synchronized exposure timestamp. Cross-host consumers need synchronized
clocks. The publisher does not broadcast TF.

For compatibility with older consumers,
`/flir/FAMILY/tag_OBJECT_ID/pose` (`geometry_msgs/PoseStamped`) and
`/flir/FAMILY/tag_OBJECT_ID/status` (`diagnostic_msgs/DiagnosticArray`) still
publish **the object tag only**. `--topic` and `--status-topic` override those
legacy names. The current `camera_tag_pose.CameraTagPoseSubscriber` reads the
array topic and exposes both tags through `HighLevelSpotEnv.camera_tag_poses`.
Its default `read()` requires two usable poses (fresh or permitted buffered
poses); `read(require_fresh=True)` requires actual detections of both tags.
`read(require_complete=False)` exposes partial frames with unavailable transforms
set to `None`. Buffered data expires independently by its original measurement
time, with a default reader limit of 0.5 s (`--camera-pose-hold-max-age`), also
capped by `--camera-pose-max-age` (default 0.5 s). Restart the camera publisher
and high-level runner to apply changed defaults. Preparation and calibration require
fresh detections. The high-level
runner always requires camera input, `--camera-object-tag-id`, and
`--camera-robot-tag-id`, and accepts `--camera-tags-topic`. `--camera-ros` is an
optional compatibility flag. ROS remappings may be supplied after
`--ros-args` at the end of the command. All topics use reliable, volatile,
keep-last-1 QoS. Publisher and subscriber must have compatible ROS discovery
settings.

`poses.jsonl`, `latest-pose.json`, and per-frame JSON stdout are not produced.
The output folder retains camera settings and run metadata. The deployment
`HighLevelSpotEnv` (outside this camera package) combines these poses with the
calibrated body-to-tag transform, uses the first object-tag pose directly as
the fixed world, and computes body/object/goal observations. It assumes flat
tags and fixed external cameras, and treats the object tag as the object frame.
In dual-camera mode the publisher sends both native-frame readings together.
Deployment uses saved extrinsics to transform the secondary robot tag into the
main camera frame, preserving the original world and physical goal.
See [the dual-camera guide](DUAL_CAMERA.md).

To investigate missing or stale tags, run the standalone recorder from the
deployment repository root in another terminal while the camera publisher runs:

```bash
conda activate real-world-deployment
source /opt/ros/jazzy/setup.bash
source flir-marker/ros_interfaces/install/share/flir_tag_msgs/local_setup.bash
python3 log_camera_topics.py --out logs/camera_trial.jsonl
```

Stop with Ctrl-C, or add `--seconds 60` for a bounded recording. The default
records the dual-camera topic `/flir/tag36h11/tags`. For a single-camera publisher
or a native diagnostic topic, add `--single-camera` and optionally
`--topic /flir/tag36h11/tags/camera_21440326`.
Every received message is saved as one flushed JSON line, with the full ROS
message under `message`, receipt time, and a per-camera/tag `summary`. Nothing
is filtered by the deployment subscriber. The terminal reports detection,
buffering, missing records, reasons, camera/measurement ages, and time since
the last received message once per second. Age labels use `--max-age 0.5` and
`--hold-max-age 0.5`; match these to the policy runner if overridden. These
labels check timing, not all deployment validation rules. Existing recordings
are never overwritten. The recorder does not connect to Spot or acquire images.

The output folder retains only restoration/run metadata and an optional
annotated offline image:

- `status.json`: final frame counts, rates/timings, error and restoration errors.
- `settings/`: original, temporary capture and restored settings for live runs.
- `calibration.json` and `run.json`: the calibration/settings used by this run.

`T_camera_tag` is a 4×4 homogeneous transform using column vectors:

```python
p_camera = T_camera_tag @ [x_tag, y_tag, z_tag, 1]
```

All translations are **metres**. Camera axes: X right, Y down, Z forward.
Tag origin: center of its decoded black square; X right, Y up, +Z out of the
printed face in the tag's canonical orientation. `rvec` is an axis-angle
rotation vector in **radians**, not Euler angles. `T_tag_camera` is the inverse.
The package estimates camera-relative pose; it contains no world/Spot transform.

Detection uses OpenCV's AprilTag corner refinement, then IPPE_SQUARE with the
saved fisheye or pinhole model. It rejects small/degenerate targets, negative
depth, reprojection RMS above 2 px and competing-pose gaps below 0.1 px. A
repeated requested ID is rejected as ambiguous identity. It does not substitute
a stale pose when detection fails. An `AMBIGUOUS / TILT TAG` result means the
square's perspective is insufficient to distinguish planar pose candidates.
Do not disable that gate to present an arbitrary pose as a valid measurement.

## Offline image mode and Python use

The `--image` CLI also publishes to ROS, but never accesses the camera. Use a
full-resolution image corresponding to the calibration. Start the subscriber
first: this one-shot mode waits up to two seconds for an array subscriber, then
publishes once and exits. It does not repeatedly publish old images as fresh.
No sample lab photographs are included.

```bash
python run.py --image /path/to/full-resolution.png \
  --object-tag-id 7 --robot-tag-id 9 \
  --object-tag-size-m 0.2 --robot-tag-size-m 0.12 \
  --out runs/offline-001
```

This writes `annotated.png` and run metadata, but no pose JSON files. For an
offline Python-only detector without ROS, use `marker_pose` directly:

```python
import cv2
from marker_pose import load_calibration, TagDetector
cal, K, D, model = load_calibration('calibration.json')
detector = TagDetector('tag36h11', 0.2)
gray = cv2.imread('/path/to/full-resolution.png', cv2.IMREAD_GRAYSCALE)
assert gray is not None and [gray.shape[1], gray.shape[0]] == cal['image_size']
poses = detector.detect(gray, K, D, model)
selected = [p for p in poses if p['tag_id'] == 7]
if len(selected) == 1 and selected[0]['valid']:
    T_camera_tag = selected[0]['T_camera_tag']
```

## Troubleshooting and verification limits

- ROS import error: activate the Python 3.12 deployment environment and then
  `source /opt/ros/jazzy/setup.bash`; install the listed ROS APT packages if absent.
- Array topic silent: source the built `flir_tag_msgs` interface in both
  terminals and check that the publisher and subscriber use the same ROS domain.
- `detected=false` in an array record: no new pose was measured for that category
  in that frame. If `buffered=true`, a bounded last-known pose is available;
  otherwise the pose is unavailable. Inspect `reason` and `measurement_stamp`.
- Unexpected model/serial: select the matching `--serial`. The 5MP and 12MP
  cameras use different intrinsics; never reuse one camera's calibration for
  the other or bypass the identity checks.
- `Namespace Aravis not available`: install `gir1.2-aravis-0.8`. If it is already
  installed, `camera.py` now adds Ubuntu's system typelib directory when Conda's
  GI cannot find Aravis. An already-discoverable runtime is left unchanged.
  Alternatively, set `FLIR_ARAVIS_RUNTIME` to an existing extracted runtime's
  library folder. Check without camera access using
  `python -c 'from camera import import_aravis; print(import_aravis().Camera)'`.
- GI import/ABI error: recreate the venv with the distribution Python 3.12.
- Camera-owned/lock error: coordinate with its current operator; do not force it.
- Incomplete payloads: the adapter rejects them even if transport says SUCCESS.
  Check network/cable/traffic; do not treat missing pixels as a valid frame.
- No marker: ensure family/ID, lighting, focus, full black border and sufficient
  pixel size; this is an AprilTag example, not ChArUco board tracking.
- Restoration error: read `status.json` and settings JSON before another run.

Hardware-free ROI tests cover both independent tag sizes, actual synthetic
AprilTag detection/pose equivalence in full versus cropped images, corner
offsets, two-tag crop control/loss, hardware-header/payload guards, stream
replacement/restoration, rates and mocked live publishing. A separate DDS
test verifies compatibility with the existing subscriber and incomplete-frame
invalidation. After sourcing ROS and the generated `flir_tag_msgs` package:

```bash
ROS_DOMAIN_ID=171 python -m unittest -v test_roi_pipeline test_dual_camera test_roi_ros
```

The capture and pose components originated in Adam's RPM pipeline, including
AprilTag-specific corner refinement. `PROVENANCE.json` and `MANIFEST.sha256`
describe the original export, not subsequent deployment edits. ROI provenance
is recorded in `ROI_PORT.md`. This ROS ROI port has offline/ROS tests, but has
not been validated here with live camera acquisition or Spot control.

## Goal-selection snapshots

The robot runner now defaults to the third-camera L515 snapshot service; see
the [L515 live-view and goal-selection guide](../THIRD_CAMERA.md). FLIR cameras
continue publishing the live object/robot observations without a snapshot ROI
change in that mode. The ROS service below remains available with the runner's
`--goal-camera main` option.

The live publisher exposes `<tags-topic>/goal_snapshot` using
`std_srvs/srv/Trigger` (default `/flir/tag36h11/tags/goal_snapshot`).
With `--goal-camera main`, `high_level_policy_spot.py` requests it after preparation and gripper closure,
before ReLIC starts. In dual mode,
only the main camera handles this service, through its existing capture worker.
Single-camera mode uses the camera already owned by the live publisher.

Startup performs normal ROI tracking without saving a snapshot. Each service
request asks the camera owner to temporarily switch to calibrated full-sensor
ROI and capture a fresh, valid, unambiguous object-tag detection with a 5 s
deadline. It restores the previous ROI on success or failure, then continues
object tracking. Repeated requests capture new images; no startup image is cached.

The service transfers the PNG plus the same frame's calibration, canonical tag
corners, camera-to-tag transform, serial, optical frame and receive timestamp
over ROS. The robot runner saves the full-frame bundle locally and reuses that image for
its goal session. No second Aravis connection or shared filesystem is needed.
The runner waits for fresh tracking poses after the request; normal publication
supplies a fresh world origin for every selected move.

Restart the camera publisher after updating this code. No `flir_tag_msgs`
rebuild is needed for the new standard service. See the root README for the
repeated x-axis goal picker, per-move records and `--goal-source fixed` mode.

Hardware-free service transport check, after sourcing ROS and the tag messages:

```bash
python -m unittest discover -s flir-marker -p 'test_goal_snapshot_ros.py' -v
```

