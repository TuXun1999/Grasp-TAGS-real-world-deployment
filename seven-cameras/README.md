# Seven-camera system

This is the maintained camera capture, preview, calibration and ROS deployment.
Future camera fixes belong here. The root
[`high_level_policy_spot.py`](../high_level_policy_spot.py) consumes its poses
through [`camera_fleet_pose.py`](../camera_fleet_pose.py).

The **5 MP FLIR, serial 19476401**, is the main reference:
**`flir_camera_optical_frame`**. All seven cameras can track both `tag36h11`
tags: object **7 / 200 mm**, robot **1 / 120 mm**. Sizes are the black square,
excluding its white border. L515 is a regular fleet tracking camera.

| Camera node | Address | Cameras | Installed folder |
|---|---|---|---|
| CS0 | `adam@10.0.0.210` | Two Kinects | `~/repos/seven-cameras` |
| CS1 | `cs1@10.0.0.211` | Two FLIRs, two D415s, L515 | `~/repos/seven-cameras` |
| Desktop | Local | Dashboard, ROS bridge, planner | This checkout |

Both camera-node environments are already installed. Normal operation begins
below; first-time installation is described later. Commands in this guide run
from the **repository root** on your desktop unless explicitly stated otherwise.

## Power and preview all seven cameras

Use the desktop's wired connection to the camera network and existing SSH access
to both nodes. The current FLIR power helper lives in [`power/`](power/README.md).

```bash
sudo -v
camera_on
camera_status
```

`camera_on` enables the designated FLIR PoE group on the switch. The two
Kinects need their power supplies and USB connections to CS0; D415s/L515 need
powered USB connections to CS1. The launcher starts acquisition. Each camera
must have one capture owner, unchanged mounting/optics and the intended prints.

In Terminal 1:

```bash
python3 seven-cameras/launch.py --check
python3 seven-cameras/launch.py --ready --profile original-200-120 --seconds 3600
```

Keep it open and visit **http://127.0.0.1:8788/** for seven annotated views,
tag corners, detection rates, frame ages and a rotatable pose/calibration view.
The dashboard displays the calibration revision and the 5 MP reference frame.
`python3 seven-cameras/preview.py` also opens the live dashboard in a browser.
The `--ready` flag acknowledges camera readiness and exclusive ownership.

## Publish and inspect ROS 2 poses

In Terminal 2:

```bash
ROS_DISTRO=jazzy bash seven-cameras/run-ros2 --check
ROS_DISTRO=jazzy bash seven-cameras/run-ros2 --main-camera flir-5mp --profile original-200-120
```

Leave `--object-camera` and `--robot-camera` unset so all seven views participate
in selection. The wrapper uses your existing ROS installation; no custom
message package or colcon build is required. `ROS_SETUP` and `ROS_PYTHON`
can select a custom ROS environment.

In Terminal 3:

```bash
ROS_DISTRO=jazzy bash seven-cameras/run-ros2 --cli topic list
ROS_DISTRO=jazzy bash seven-cameras/run-ros2 --cli topic echo /camera_fleet/object/pose --once
ROS_DISTRO=jazzy bash seven-cameras/run-ros2 --cli topic echo /camera_fleet/robot/pose --once
ROS_DISTRO=jazzy bash seven-cameras/run-ros2 --cli topic echo /camera_fleet/status --once
ROS_DISTRO=jazzy bash seven-cameras/run-ros2 --cli topic hz /camera_fleet/object/pose
```

| Topic | Type | Content |
|---|---|---|
| `/camera_fleet/object/pose` | `geometry_msgs/msg/PoseStamped` | Selected fresh object-tag pose |
| `/camera_fleet/robot/pose` | `geometry_msgs/msg/PoseStamped` | Selected fresh robot-tag pose |
| `/camera_fleet/status` | `std_msgs/msg/String` | Atomic JSON with both poses, validity, sources, original times and calibration identity |

Pose headers must show `flir_camera_optical_frame`. Status must report
`reference=flir-5mp` and `calibration_id=fleet-seven-5mp-main-20261107-r2`.
A pose topic publishes only accepted fresh detections; status explains missing
or rejected tags. Use `topic echo` without `--once` to follow updates.

Ctrl-C in Terminal 2 stops ROS publication. Ctrl-C in Terminal 1 stops both
owned camera nodes and the dashboard. Capture also stops on heartbeat loss;
each run is bounded to one hour. FLIR power remains on until `camera_off`.
Session logs and completion/restoration reports remain in local and remote
`runs/SESSION/`. A failed source prints its host, exit status, concise diagnostic
and full log path. Check that log before restarting.

## Planner and pose conventions

The planner subscribes directly to `/camera_fleet/status`. The atomic message
contains `targets.object.T_main_tag`, `targets.robot.T_main_tag`, original
measurement stamps, tag sizes, source identities and the calibration hash.
It checks both poses on every read, with a maximum age of 250 ms and default
maximum object/robot skew of 100 ms. Source switching preserves the world/goal.
From startup, each tag may be seen by any calibrated camera, including two
different cameras. No initial sightings in the 5 MP main camera, shared-tag
bootstrap, or simultaneous visibility in one image are required. The saved
extrinsics express both poses in the main frame; freshness/skew limits still
apply to the resulting pair. Leave bridge camera pins unset for fleet selection.
The bridge also chooses an alternative compatible pair when its individual
view choices exceed 100 ms skew. Set `--max-skew-ms` to match the planner's
`--camera-max-skew` (seconds) if using a tighter limit. If no pair fits, the
planner still stops; skew exceptions identify both source cameras and ages.

Camera axes are X right, Y down, Z forward. Tag axes are X right, Y up, Z out
of the printed face. Translation is metres; matrices multiply column vectors:

```text
T_main_tag = inverse(T_reference_main) @ T_reference_camera @ T_camera_tag
```

The active bundle's reference is 5 MP, so `T_reference_main` is identity for
`--main-camera flir-5mp`. The robot topic describes the **robot tag**; the
planner's measured `body_T_AprilTag` supplies the tag-to-body offset.
Each tag uses one selected fresh camera view with reprojection scoring and
30 ms hysteresis, bypassed near expiry in favor of a younger measured view.
The laptop dashboard polls each node at 30 Hz. Unsynchronized poses are not averaged.

`robot: measurement expired` means the selected robot-tag measurement crossed
the 250 ms limit, even if the status heartbeat is current. The exception now
reports the source camera and exact age. The FLIR cameras run at 2 Hz, so at
least one faster camera must see the robot tag continuously during motion.
Restart the local launcher, ROS bridge and planner between trials after these
latency changes; camera-node code and calibration are unchanged.

For the existing robot sequence and exact planner command, see the
[root guide](../README.md#run-the-robot-planner). The planner requires live tags
before connecting to Spot. Its preparation sequence stands, calibrates,
approaches and grasps; **omitting `--enable-joint-commands` still allows this
preparation to move the robot**. Record an absolute goal with
`record_object_pose.py` and pass its JSON to the planner with `--goal-pose-file`.
Without a goal argument, the planner uses `GOAL_POSE_INITIAL_OBJECT` at the top
of `high_level_policy_spot.py`, in the initial object frame after grasping.
The fixed world reference is the main camera optical frame; the planner converts
the goal into the initial object frame after grasping. Alternatively, use
`--goal-pose '[-0.66, 0.71, -1.19]'` for a direct relative `[x m, y m, yaw rad]`
goal in the initial object frame. Choose only one input. It runs one fixed goal.
Add `--visualize-poses` to display the object/body/goal and automatically record
an MP4 under the root `runs/pose-visualizations/` directory.

For smaller prints, use `--profile print-175-110` on launcher/bridge and
`--camera-profile print-175-110` on the planner (object 175 mm, robot 110 mm).
Keep `--main-camera flir-5mp` and the planner's default `--camera-main flir-5mp`.
See [ROS2.md](ROS2.md) for topic selection, timing and consumer details.

## First-time camera-node installation

Skip this section for the current room installations. Run these commands on
your desktop, one at a time, stopping at the first error:

```bash
python3 seven-cameras/launch.py --deploy
ssh -t adam@10.0.0.210 'cd ~/repos/seven-cameras && bash setup-node cs0'
ssh -t cs1@10.0.0.211 'cd ~/repos/seven-cameras && bash setup-node cs1'
python3 seven-cameras/launch.py --check
```

Deployment copies the manifest's source/configuration/calibration to both
servers; it refuses to overwrite an existing directory. Override destinations
with `--cs0 USER@ADDRESS --cs1 USER@ADDRESS --remote-root repos/NEW_NAME` on
launch/deploy/check and use matching SSH setup paths. Deployment excludes
runs, environments, SDK binaries and credentials. It starts no capture.

Setup installs pinned dependencies into each project's `.venv` and extracts
SDKs into its `runtime/` folder. **uv is optional**; the fallback uses Python
`venv` and pip, with a pinned verified bootstrap when `ensurepip` is absent.
The desktop's `real-world-deployment` Conda environment remains separate.
`run-node` calls the node's `.venv/bin/python` directly; manual activation is
unnecessary. CS0 needs a C++ compiler, existing Kinect access and supported
Python 3.10–3.13. CS1 uses system Python for its GI extension ABI.

This room's CS0 uses Miniforge Python 3.12.8; its `.venv` depends on that base
interpreter. CS1 uses system Python 3.10.12. Keep these base interpreters and
project runtime caches. Set `CAMERA_SETUP_PYTHON` on the node for an explicit
interpreter override. Setup does not alter system Python, network settings,
USB access rules or shared Conda environments.

CS0 currently has no working internet DNS. Its pinned wheels already reside
in `runtime/wheels/`, with verified Kinect SDK archives in `runtime/downloads/`.
Fresh offline installations need these same caches prepopulated. A custom
`CAMERA_WHEELHOUSE` can select another wheel directory. Python-specific wheels
must match the chosen interpreter. SDK downloads are pinned in `setup-node`;
Kinect header notices remain in `kinect/vendor-headers/LICENSE` and downloaded
SDK binary licenses continue to apply.

After source changes, regenerate the deployment allowlist with
`python3 seven-cameras/update_manifest.py`. Update the deployed node code while
capture is stopped; local edits alone do not update a remote camera owner.

## Active calibration and coordinated updates

[`calibration/fleet-seven.json`](calibration/fleet-seven.json) is the complete
full-precision `fleet-seven-5mp-main-20261107-r2` bundle. The repaired 12 MP
pose is included; every unmoved camera, including L515, keeps its prior pose
relative to 5 MP. All intrinsics/distortion are unchanged. Pair matrices,
verification and integrity checks are retained in [`calibration/`](calibration/README.md).

Both node copies already match the desktop. For a later calibration replacement,
stop the ROS bridge and launcher with Ctrl-C and keep capture stopped while
installing the **same file on all three computers**. For the default installations:

```bash
scp seven-cameras/calibration/fleet-seven.json adam@10.0.0.210:repos/seven-cameras/calibration/fleet-seven.json
scp seven-cameras/calibration/fleet-seven.json cs1@10.0.0.211:repos/seven-cameras/calibration/fleet-seven.json
sha256sum seven-cameras/calibration/fleet-seven.json
ssh adam@10.0.0.210 'sha256sum repos/seven-cameras/calibration/fleet-seven.json'
ssh cs1@10.0.0.211 'sha256sum repos/seven-cameras/calibration/fleet-seven.json'
```

The current r2 SHA256 on all three is:

```text
eeb78e77e21d5efdf8f8006e303c80e80c0f6e6a76226d19d5bccd91bf38e100
```

Verify the retained calibration artifacts with:

```bash
(cd seven-cameras/calibration && sha256sum -c SHA256SUMS)
```

An absent destination means the package is not installed there; calibration
copying alone cannot install it. The runtime rejects mismatched calibration
hashes. Restart manually after checking all copies. Moving a camera or changing
its optics invalidates its calibration.

## Offline previews, diagnostics and current limits

The included [gallery](previews/index.html) contains **synthetic** seven-view
images at the calibrated resolutions; no real room images are bundled.
These commands use no cameras or Spot:

```bash
python seven-cameras/preview.py --demo
python seven-cameras/preview.py --demo --export-only --save-dir /tmp/new-fleet-gallery
python -B seven-cameras/selftest.py
python -B seven-cameras/test_ros2_bridge.py
source /opt/ros/jazzy/setup.bash
/usr/bin/python3 seven-cameras/ros2_smoke.py
```

The ROS smoke test uses synthetic HTTP data, real DDS and the actual planner
subscriber in an isolated namespace. The planner rejects synthetic demo poses.
The original `selftest.py` and `test_ros2_bridge.py` diagnostics use generated
images and poses. Use Python's `ast.parse` for syntax-only inspection. Deployment
integrity is recorded in the file list and SHA256 digests in `manifest.json`;
regenerate it after source changes with `python3 seven-cameras/update_manifest.py`
from the repository root.
See [REVIEW.md](REVIEW.md), [VALIDATION.json](VALIDATION.json) and
[PROVENANCE.json](PROVENANCE.json) for review findings and retained provenance.

A bounded **35-second live test passed all seven streams, all seven previews
and both real ROS pose topics**, with clean restoration on both nodes
(`runs/xun-20261108T000603Z-f6a76449`, UTC session name). Live startup fixes
serialize Aravis initialization, preserve disabled FLIR rate-control semantics
and report unavailable RGB-only D415 temperature telemetry as `null`, never
zero. Measurable temperatures at or above 80 C still stop capture; temperature
checks remain mandatory for FLIR, Kinect and L515.

The repaired FLIR pair passed 36 training / 24 held-out views, with cross-view
agreement p95 **18.937 mm / 0.518 degrees**, which is not absolute accuracy.
The full fleet retains `accepted=false`, with `pair_accepted=true`; inherited
camera relationships and timing remain provisional. Spatial reference is 5 MP;
the historical `timing_reference=flir-12mp` is a separate unvalidated correction.
Full-resolution FLIR capture defaults to **2 Hz**, so faster camera views are
needed between FLIR frames to meet the 250 ms freshness bound. Sustained
operation, Spot trials and absolute motion accuracy remain unverified.
