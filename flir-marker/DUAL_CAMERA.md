# Two cameras tracking one assigned tag each

Both cameras acquire/detect independently, using their own intrinsics and ROI.
The **main camera tracks only the object tag**, and the **secondary camera
tracks only the robot tag**. Pose estimation and crop placement ignore all
unassigned IDs, even if both tags are visible. The publisher sends both native
readings; saved extrinsics express both tags in the main optical frame.

| Role | Serial | Current IP | Intrinsics |
| --- | --- | --- | --- |
| Main/reference, object only | `19476401` | `10.0.0.51` | `calibration.json` (5MP/fisheye) |
| Secondary, robot only | `21440326` | `10.0.0.52` | `calibrations/21440326.json` (12MP/pinhole) |

Addresses/identities are defined in `../camera_config.py`. Single-camera mode
defaults to main; dual mode defaults to both addresses above. `--main-camera`
and `--main-serial` override main, while `--camera` and `--serial` override
secondary in dual mode. Serial numbers must match physical devices/intrinsics.
The 26 October network uses subnet mask `255.255.0.0`; your desktop needs its
own unused wired address on `10.0.0.0/16`. The power helper controls switch
`10.0.0.2` / PoE ports 1–4, but its temporary route is management-only. Remove
old IP overrides from personal launch commands. Address changes alone do not
change intrinsics/extrinsics; physical camera movement requires recalibration.

The 30 October confirmed-tag update uses the same connected calibration for both
FLIR intrinsic files, root `camera_extrinsics.json` and the L515 goal picker.
The source is `solve-full-20261030T000428Z` in the confirmed 200/120 mm bundle.
The pair transform is `inverse(reference_T_5mp) @ reference_T_12mp` because the
source reference is the 12MP optical frame. Connected reprojection checks have
source `accepted=true`; absolute metric accuracy and timing remain provisional.
Tag configuration is tag36h11 ID 7 = 0.200 m / ID 1 = 0.120 m.
The previous files are backed up; see the root README for provenance and paths.
Restart publisher, third-camera viewer and runner; no ROS rebuild is needed.

## Camera command

Stop old publishers/subscribers and re-source the interface: **dual mode now
uses a new ROS message type on the same topic**. This installation has already
been rebuilt; other machines need the build commands below once.

```bash
conda activate real-world-deployment
source /opt/ros/jazzy/setup.bash
cd /home/txramsey/RL/Grasp-TAGS-real-world-deployment/flir-marker
source ros_interfaces/install/share/flir_tag_msgs/local_setup.bash

python3 run.py --live --dual-camera \
  --object-tag-id 7 --robot-tag-id 1 \
  --object-tag-size-m 0.2 --robot-tag-size-m 0.12 \
  --resolution 512 --hz 0 --exposure-us 4000 \
  --preview --preview-hz 10 --seconds 300
```

Use your actual black-square side lengths. Omit `--preview` for pose-only work.
Ctrl-C, Q/Esc, or closing either preview stops both workers and attempts to
restore each camera's settings. Capture/valid-pose frequency is not guaranteed;
inspect the assigned-tag pose rate for each camera.

Console modes show `TRACKING OBJECT TAG` for main and `TRACKING ROBOT TAG` for
secondary. Each ROI moves with that tag; normal moves are limited to 4 Hz.
Three frames without the assigned tag trigger full-frame search, even if the
other tag is visible. On recovery the ROI immediately encloses the assigned
tag again. There is no periodic search for the other tag in dual mode;
`--roi-search-interval` applies only to single-camera mode. `--resolution 0`
still disables ROI entirely. No ROS interface rebuild is needed.

Each camera's console line distinguishes `sensor` acquisition Hz, `processed`
image Hz, and the assigned-tag pose Hz. The line also shows that tag's
detection/rejection reason, sample age, ROI, and
tracking state. `n/a` means rates are unavailable/stale, not a measured zero.
The combined ROS topic's frequency is separate from these per-camera rates.

The observed duplicated-Y ROI header is guarded for main `19476401` on firmware
`1702.2.1.0` and its updated `2103.0.340.0`, and for secondary `21440326` on
firmware `2103.0.333.0`. The 26 October main-camera failure was frames received
but rejected after the firmware change, not a lack of arriving frames.
A correction requires matching header X/dimensions, fresh full
ROI register readback, and exact Bayer payload size. Unknown firmware, other
header mismatches, and incomplete payloads are still rejected. Accepted
corrections are counted in each camera's `status.json`; the first is recorded
in `settings/first-header-y-correction.json`. A five-second capture timeout
now includes the actual ROI and last rejection, rather than implying no
network buffers arrived. Header-mismatch diagnostics also include the camera
serial, firmware, whether the workaround is enabled, and any hardware ROI
readback. No pose/freshness checks are relaxed.

## ROS contract

Dual topic `/flir/tag36h11/tags` has type
`flir_tag_msgs/msg/MultiCameraTagPoseArray`:

```text
header                 # publication time only, NOT measurement freshness
cameras[0]             # main camera TagPoseArray
  header               # ORIGINAL capture/host-receive time + native optical frame
  camera_id            # 19476401
  tags[0]              # object: identity, detected, native camera pose
  tags[1]              # robot: identity, detected, native camera pose
cameras[1]             # secondary camera TagPoseArray, same structure
```

Both entries always retain identities. The unassigned entry has both flags
false and reason `NOT TRACKED BY THIS CAMERA`; it is never buffered.
A fresh assigned tag has `detected=true`.
A held last-known pose has `detected=false, buffered=true`, with its original
`measurement_stamp` and `measurement_frame_number`. When both flags are false,
the default pose is unusable. Native frames are
`flir_camera_19476401_optical_frame` and
`flir_camera_21440326_optical_frame`. Each assigned `T_camera_tag` transform
keeps its native optical frame and original measurement stamp until fusion.

Every new capture updates the combined message, reusing the other camera's
latest reading **without changing its timestamp**. No capture synchronization
is implied. Native `TagPoseArray` diagnostic topics remain available at
`/flir/tag36h11/tags/camera_SERIAL`. Single-camera mode retains the original
`TagPoseArray` type on the main topic. Do not run both message types there at once.

The deployment reader's `read_all(require_complete=False)` returns fresh,
possibly partial readings keyed by serial. `read()` in dual mode returns only
the main camera. The runner fuses `read_all()` for preparation and rollout,
using main-object and secondary-robot poses. Missing saved extrinsics raises
before loading the policy or connecting to Spot.

## Brief tag-loss buffer

`--pose-hold-seconds 0.5` (default) holds each assigned tag's last valid pose, independently
per camera, during a brief `TAG NOT FOUND`. `0` disables holding. Existing camera
commands already use this default. Cache age starts at the **original capture
timestamp**, not the time detection finishes or the held message is published.
Repeated misses never refresh it. Buffering stops immediately on camera errors,
stopped/no-new frames, duplicate IDs or rejected PnP results. ROI follows only
current corners, never cached corners. Rate counters count real detections only.

The robot reader independently enforces `--camera-pose-hold-max-age 0.5`
(default), additionally bounded by `--camera-pose-max-age`. A held pose expires
on reads even if no new message arrives. Changing the publisher's hold interval
does not automatically change the robot's acceptance limit. Setting the reader
limit to `0` rejects held poses. Preparation, world initialization and rough
extrinsic calibration require **fresh** detections, not held estimates.

This is a zero-order hold: it assumes the tag stayed at its last observed pose,
not motion prediction or filtering. It can introduce position/orientation error
while the object or robot moves; validate with a short interval before live
policy trials. Only the assigned camera supplies each tag in this setup.
After expiry, missing data still raises and follows the existing cleanup path.

`TagPose` gained new fields; the local interface has been rebuilt. Stop and
restart all publishers/subscribers and source the installed interface again.
Other machines need to rebuild as shown below.

## Extrinsics and fixed world

At `HighLevelSpotEnv._set_world_pose()`:

1. Load `main_T_secondary` from the existing `camera_extrinsics.json` and validate
   camera/frame identities. The runner uses the same file during preparation.
2. Use the fresh object tag from main directly: `main_T_object_tag`.
3. Transform the fresh secondary robot tag:
   `main_T_robot_tag = main_T_secondary @ secondary_T_robot_tag`.
4. Define world/goal from the fresh current object pose in the main camera frame.

In snapshot sessions, the robot requests a full-frame main-camera image after
closing its gripper. The main worker captures a fresh image/tag transform and
restores its tracking ROI; there is no startup snapshot. The picker reuses that image;
each submitted camera-frame target calls `set_camera_goal()` to define a new
world from the chair's current tag and compute `GOAL_POSE_WORLD`. Preparation
and grasping run once, and ReLIC stands between submissions. World/goal stay
fixed during each move and every temporary camera fallback. Fixed-goal mode
retains one world initialization and one rollout.

The dedicated publisher cannot perform shared-tag calibration: neither camera
estimates its unassigned tag. If the file is absent, calibrate the camera pair
separately and supply it before running this setup. The generic fusion library
still supports rough shared-tag bootstrap for other publishers that provide
shared observations; the dedicated runner does not attempt it.

During rollout, a marked hold from the assigned camera may bridge a brief loss.
If that measurement is unavailable or expired, raise `CameraPoseUnavailable`.

Fresh mixed-camera readings must also satisfy `--camera-max-skew`. A marked
hold explicitly permits temporal mismatch up to its independently enforced
original-measurement age limit; it does not claim simultaneous observations.
The original per-tag serials/timestamps remain available in
`env.camera_tag_poses.object` and `.robot`, while both transforms are expressed
in the main camera frame. The world and physical goal **never reset** during
tracking or temporary loss. ReLIC state, action history, gains, and frequencies are unchanged.

Keep both cameras fixed. After moving either camera, use a **new extrinsic
file path** or replace the old calibration deliberately; it is never silently
overwritten. Intrinsics alone do not describe camera-to-camera geometry.

## Robot command

```bash
conda activate real-world-deployment
source /opt/ros/jazzy/setup.bash
cd /home/txramsey/RL/Grasp-TAGS-real-world-deployment
source flir-marker/ros_interfaces/install/share/flir_tag_msgs/local_setup.bash

python3 high_level_policy_spot.py --steps 1000 --enable-joint-commands \
  --camera-dual --camera-main-ip 10.0.0.51 \
  --camera-object-tag-id 7 --camera-robot-tag-id 1 \
  --high-level-policy weights/chair-lab/exported/policy.pt
```

`--camera-extrinsics PATH` loads an existing calibration or saves a new estimate
if that path is absent. The default is `camera_extrinsics.json` beside the
runner. Use `--camera-max-skew SECONDS` only after checking real capture timing;
raising it permits more motion error. `--camera-pose-max-age` still checks each
camera's original measurement age, not the outer publication time.

## Build and hardware-free tests

```bash
cmake -S ros_interfaces/flir_tag_msgs -B ros_interfaces/build \
  -DCMAKE_INSTALL_PREFIX="$PWD/ros_interfaces/install" -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build ros_interfaces/build --parallel 4
cmake --install ros_interfaces/build
source ros_interfaces/install/share/flir_tag_msgs/local_setup.bash
ROS_DOMAIN_ID=171 python -m unittest -v test_pose_buffer test_roi_pipeline test_dual_camera test_roi_ros
```

These tests use mocks/synthetic ROS data, not live cameras or robot commands.
