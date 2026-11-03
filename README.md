
## Camera power management

For desktop camera on/off/status commands, use the self-contained
[FLIR camera-power package](flir-marker/flir-camera-power/README.md).
Its installer needs no ROS/Conda/SSH setup and never changes camera power.
For sharing with other authorized lab users, generate its credential-free ZIP;
distribute switch credentials separately. Do not share personal setup scripts.
The 26 October network uses switch `10.0.0.2` and camera PoE ports **1–4 together**.
The existing desktop helpers remain installed; no SSH or new pip dependencies
are needed. Cameras are now at `10.0.0.51` and `10.0.0.52` on `10.0.0.0/16`.
Use an unused host address on the wired interface for normal capture; the
helper's temporary management address does not configure camera-stream routing.

## Active camera calibration (30 October confirmed 200/120 mm tags)

The active source is
[`confirmed-tags-200-120mm-and-extrinsics/confirmed-tags-and-extrinsics`](confirmed-tags-200-120mm-and-extrinsics/confirmed-tags-and-extrinsics/README.md),
with calibration `solve-full-20261030T000428Z`. Tag36h11 **ID 7 = 0.200 m**
(chair), **ID 1 = 0.120 m** (robot), and fixed ID 2 = 0.146 m; measure the black
square without its white border.

- `flir-marker/calibration.json`: 5MP / `19476401` fisheye intrinsics from this solve.
- `flir-marker/calibrations/21440326.json`: 12MP / `21440326` pinhole/radtan intrinsics from the same solve.
- `camera_extrinsics.json`: the matching FLIR pair transform,
  `inverse(reference_T_5mp) @ reference_T_12mp`, mapping 12MP into 5MP optical coordinates.
- `third_camera.py` and the robot runner default to the bundle's
  `extrinsics-and-intrinsics.json`; the viewer loads its confirmed `targets.json`.

Both FLIR intrinsic files retain the exact supplied numerical values and native
source record in the capture loader's JSON format. Source paths, IDs and hashes
are retained. The source reports `accepted=true` for connected reprojection/view
checks, while **`metric_accuracy_verified=false`** and provisional timing remain
explicit. These are camera optical transforms; the world origin still comes
from the observed chair tag at each selected move.

The L515/FLIR matrices in this confirmed bundle are numerically identical to
those in the earlier three-camera access bundle. The FLIR tracking files were
older: both intrinsics and their pair transform have now been updated to match.
No tag-size scaling is applied to camera-to-camera translations.

Pre-update active files are preserved in
[`calibration-backup-20261030-confirmed-tags-4lf3qblw`](calibration-backup-20261030-confirmed-tags-4lf3qblw/README.md).
The earlier [26 October backup](calibration-backup-20261026-NQbYCQ/README.md)
and all supplied source bundles remain available. Restart the **FLIR publisher,
third-camera viewer and robot runner** to load the replacements; no ROS rebuild
or new launch flags are needed. Confirm your FLIR command uses IDs 7/1 and
sizes `--object-tag-size-m 0.2 --robot-tag-size-m 0.12`.

The previous 26 October packages remain archived under `flir-marker`:

- [Intrinsic source bundle](flir-marker/calibrations/source-20261026/README.md).
- [Extrinsic source bundle and validation records](flir-marker/extrinsics/source-20261026/README.md).
- [Upstream power-code reference](flir-marker/flir-camera-power/upstream/20261026/README.md).

Each archived bundle has a `MANIFEST.sha256` for its relocated layout. Calibration JSONs
and archived power scripts retain their original bytes; only documentation and
manifest paths were adapted. The confirmed source bundle is now a runtime
dependency and should remain in place. The maintained
power utility remains `flir-marker/flir-camera-power`; do not run the archived
upstream entry points. Active filenames stay unchanged for existing commands.

Packages to install

numpy & opencv: 



SPOT robot: 
pip install bosdyn-client
pip install bosdyn-mission
pip install bosdyn-api
pip install bosdyn-core
pip install bosdyn-choreography-client

Torch: 
pip install -U torch==2.7.0 torchvision==0.22.0 --index-url https://download.pytorch.org/whl/cu128

Scipy:
pip install scipy

AprilTag
pip install apriltag

Camera:
export GI_TYPELIB_PATH="/usr/lib/x86_64-linux-gnu/girepository-1.0${GI_TYPELIB_PATH:+:$GI_TYPELIB_PATH}"
```bash
sudo apt-get update
sudo apt-get install gir1.2-aravis-0.8 libgl1

conda activate real-world-deployment
cd flir-marker
python -c 'from camera import import_aravis; print(import_aravis().Camera)'
python run.py --list
```

The import check does not access the camera; `--list` only discovers devices.
`camera.py` automatically adds Ubuntu's Aravis typelib directory if Conda's GI
cannot find it. No per-terminal `GI_TYPELIB_PATH` export is needed for this
launcher. If discovery is empty, check power and network connectivity
separately; a successful import does not establish camera connectivity.

ROS2: 
https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html

Build the two-tag ROS message once, then publish camera tag poses:

```bash
conda activate real-world-deployment
source /opt/ros/jazzy/setup.bash
cd /home/txramsey/RL/Grasp-TAGS-real-world-deployment/flir-marker/ros_interfaces
cmake -S flir_tag_msgs -B build -DCMAKE_INSTALL_PREFIX="$PWD/install" -DPython3_EXECUTABLE=/usr/bin/python3
cmake --build build --parallel 4
cmake --install build
source install/share/flir_tag_msgs/local_setup.bash
cd /home/txramsey/RL/Grasp-TAGS-real-world-deployment/flir-marker
python run.py --live --camera 'DEVICE_ID_FROM_LIST' \
  --tag-family tag36h11 --object-tag-id 7 --robot-tag-id 9 \
  --object-tag-size-m 0.2 --robot-tag-size-m 0.12 --preview
```

Replace the example IDs and sizes with your actual printed tags. The robot and
object tags may have different black-square side lengths.

The publisher now incorporates Adam's hardware-ROI frequency pipeline. Add
`--resolution 512 --hz 0 --exposure-us 4000` to the working camera command
if lighting permits the shorter exposure. Each camera's ROI encloses both
detected tags or tracks the single detected object/robot tag, with periodic
full-frame searches for missing tags; no ROS message/subscriber changes are required. Use
`--resolution 0` for a full-frame comparison. See the [ROI guide](flir-marker/README.md#3a-high-frequency-two-tag-roi-capture)
for rate measurements, calibration/firmware guards, 12MP selection, and limits.
The requested rate is not a verified 50 Hz valid-pose rate.

For both cameras, see the [dual-camera guide](flir-marker/DUAL_CAMERA.md).
The publisher flag is `--dual-camera`; the robot runner flag is `--camera-dual`.
Defaults are main `19476401 / 10.0.0.51` and secondary `21440326 / 10.0.0.52`.
Remove/update explicit old IP overrides in personal launch scripts. Camera
serials, native resolutions and per-camera intrinsics files are unchanged.
An IP change alone does not invalidate extrinsics, but moving/re-aiming either
camera does: recalibrate before robot trials if the physical geometry changed.
Dual mode publishes `MultiCameraTagPoseArray` with BOTH native readings, including
partial detections. Rebuild/source `flir_tag_msgs` and restart old nodes.
Dual-camera tracking assigns **main to the object only** and **secondary to the
robot only**. Each hardware ROI follows its assigned tag, even when both tags
are visible, and searches full-frame only after losing the assigned tag.
The other tag's ROS record says `NOT TRACKED BY THIS CAMERA`.
An existing `camera_extrinsics.json` is required before preparation: separate
tag views cannot bootstrap shared-tag calibration. The object pose is already
in the main frame; the robot pose becomes
`main_T_robot_tag = main_T_secondary @ secondary_T_robot_tag`.
Preparation/world initialization require fresh assigned-tag poses. World/goal
stay fixed during rollout.

In another terminal:

```bash
source /opt/ros/jazzy/setup.bash
source /home/txramsey/RL/Grasp-TAGS-real-world-deployment/flir-marker/ros_interfaces/install/share/flir_tag_msgs/local_setup.bash
ros2 topic echo /flir/tag36h11/tags
```

In single-camera mode, each `flir_tag_msgs/msg/TagPoseArray` has two entries in fixed order: `object`
then `robot`. Each entry contains its configured ID, category, physical size,
`detected` flag, reason and camera-frame `geometry_msgs/Pose`. A missing tag
still appears with `detected=false`. If `buffered=true`, its pose is a bounded
last-known measurement (default 0.5 s), with original `measurement_stamp` and
`measurement_frame_number`. Otherwise ignore its default `pose` value. The array
header carries the shared camera optical frame and host receive timestamp.
The topic is configurable with `--tags-topic`. The existing object-only pose
and status topics remain available for older consumers. The current high-level
runner reads both tags from the array topic. Consumers must enforce
timestamp freshness. Camera-settings/run metadata JSON remains for restoration
checks; `poses.jsonl` and `latest-pose.json` are no longer written.

Receive camera poses in the deployment program:

```bash
conda activate real-world-deployment
source /opt/ros/jazzy/setup.bash
cd /home/txramsey/RL/Grasp-TAGS-real-world-deployment
source flir-marker/ros_interfaces/install/share/flir_tag_msgs/local_setup.bash

# Camera-only subscriber smoke test: no Spot connection or commands.
python - <<'PY'
from camera_tag_pose import CameraTagPoseSubscriber

with CameraTagPoseSubscriber(object_tag_id=7, robot_tag_id=9) as camera:
    poses = camera.wait_for_pose(timeout_sec=5.0)
    print(poses.camera_frame, poses.age_s)
    print("object:", poses.object.T_camera_tag)
    print("robot:", poses.robot.T_camera_tag)
    # Inspect the latest incomplete frame if needed:
    # partial = camera.read(require_complete=False)
    # Unavailable tags have usable=False and T_camera_tag=None.
    # A briefly missing tag may instead have buffered=True with its old pose.
PY
```

Start the camera publisher first. In single-camera mode, `CameraTagPoseSubscriber` subscribes to
`flir_tag_msgs/TagPoseArray` on `/flir/tag36h11/tags`. Its nonblocking `read()`
returns `CameraTagPoseArray`, with `.object` and `.robot` from that camera.
Fresh detections share the image timestamp; buffered poses retain their own
original measurement timestamps.
It checks both IDs/categories, family, optical frame, quaternions, physical
sizes and timestamp freshness. A newer frame replaces the old sample. Brief
`TAG NOT FOUND` intervals can use explicitly buffered per-tag poses, never
re-stamped as fresh. By default, `read()` and `wait_for_pose()` require two usable poses;
`require_complete=False` exposes partial frames with missing transforms set to
`None`. Data expires after 0.5 s even if the publisher disappears. Host clocks
must be synchronized across machines.

The publisher's `--pose-hold-seconds 0.5` and runner's independent
`--camera-pose-hold-max-age 0.5` bound holding by original measurement age.
This applies to either temporarily missing tag, measured from its last real
detection, and reuses the last pose without predicting motion. The reader also
caps holds by `--camera-pose-max-age` (default 0.5 s).
Set either limit to 0 to disable using holds. Preparation/calibration/world
initialization use `require_fresh=True`; policy rollout can use marked holds.
Expired data still raises, even if the last bundle's outer timestamp is fresh.

In dual mode (`--camera-dual` on the runner), the same topic instead carries
`MultiCameraTagPoseArray`. Use `read_all(require_complete=False)` to access
both cameras' native readings; `read()` exposes the main camera only.
The runner and `HighLevelSpotEnv` combine the assigned tags using saved
extrinsics, as described in the
[dual-camera guide](flir-marker/DUAL_CAMERA.md).

The high-level runner always requires the camera publisher and both tag IDs.
`--camera-ros` remains accepted for compatibility and may be omitted:

```bash
python high_level_policy_spot.py \
  --high-level-policy weights/chair-lab/exported/policy.pt \
  --camera-ros --camera-object-tag-id 7 --camera-robot-tag-id 9 \
  --camera-tags-topic /flir/tag36h11/tags --steps 100
```

The default `--goal-source snapshot --goal-camera third` workflow keeps one
L515 snapshot open for a session of chair moves. Start the third-camera viewer
and the existing FLIR ROS publisher before the robot runner. See
[third-camera commands and calibration details](THIRD_CAMERA.md).
Start acquisition with `bash start_third_camera.sh`, then run
`python third_camera.py` in another terminal. The standalone source works
independently of the RPM fleet API. After preparation and gripper closure, the
runner requests a **new** L515 full-field preview with a valid locally detected
object tag and that image's pose; no startup goal snapshot is saved.
The main and secondary FLIR cameras continue supplying the live robot/object
observations. The requested image is saved under `runs/goal_snapshots/<new-session>/`:

- `snapshot.png`: unannotated, full-field L515 preview (standalone: 960×540;
  optional fleet source: 1280×720).
- `snapshot.json`: image checksum, camera/frame/tag identity, capture time,
  image intrinsics/distortion, detected L515-to-object transform and
  L515-to-main-camera conversion with calibration provenance.
- `calibration.json`: L515 image intrinsics, including the native source record.
- `third_camera_calibration.json`: supplied connected three-camera calibration.
- `camera_extrinsics.json`: a copy of the camera-pair calibration in dual mode.
- `goal_0001.json`, `goal_0002.json`, …: each submitted camera target, the fresh
  live world origin, full `world_T_goal`, computed `GOAL_POSE_WORLD` and result.

Drag the blue tag cutout along the yellow axis, or use the distance slider.
The cutout is 50% transparent; the green outline marks the original tag.
The picker displays the full image, rectifies it using the pinhole or fisheye
calibration, and
converts the drag to metres in the snapshot's object-tag plane. Dragging is
confined to that **snapshot tag's x axis**, preserving its y and orientation.
Both +x and -x are allowed by default; use `--goal-axis-direction negative`
to retain the previous negative-side limit. The axis need not point
left on screen. From the initial snapshot tag, each direction has its own
distance cap, further limited by where the whole tag remains visible. Override
them independently, for example with
`--goal-negative-max-distance 0.3 --goal-positive-max-distance 2.0`.
`--goal-max-distance` remains an alias for the positive limit. To change the
defaults in code, edit `DEFAULT_NEGATIVE_X_DISTANCE_M` and
`DEFAULT_POSITIVE_X_DISTANCE_M` near the top of `goal_snapshot.py`.
The standalone editor accepts `--negative-max-distance` and
`--positive-max-distance` for the same settings. The constraint is
isolated in `goal_snapshot.TagXAxisMotion` for later extensions.

Preparation and grasping run once before the snapshot request. Click
**Move chair** to record `camera_T_target` and start the movement controller.
The supplied extrinsics map the L515 target into the selected main FLIR frame.
Immediately before **each** move, the runner requires fresh live FLIR tags and
uses the currently observed chair tag as `camera_T_world`. It then computes:

```text
main_T_l515 = inverse(reference_T_main) @ reference_T_l515
camera_T_target = main_T_l515 @ l515_T_target
world_T_goal = inverse(camera_T_world) @ camera_T_target
GOAL_POSE_WORLD = (world_T_goal.x, world_T_goal.y, world_T_goal.yaw)
```

The full selected camera target stays fixed throughout that move. Snapshot x
is only an editor constraint: after rebasing, `GOAL_POSE_WORLD` can have nonzero
y/yaw or positive x because the chair has translated/rotated since the snapshot.
The controller retains the full camera target so planar projection cannot
shift the selected pose. World/goal never reset on camera jitter or fallback.
Keep camera mounting and optics fixed for the whole session.

The picker stays open in a separate process, with submission disabled during
motion. On reaching both goal thresholds, ReLIC holds zero base velocity with
the last arm target and the picker accepts another selection in the **same
original snapshot**. Each new submission records a new live world and computes
a new `GOAL_POSE_WORLD`; the grasp reference and low-level action history persist.
`--steps` is a per-goal update limit in this mode. Hitting it also enters a
standing hold, reports **step limit reached**, and permits a retry or another
target. Camera freshness checks continue while waiting for input.
Click **Finish session**, close the picker, or press Ctrl-C to run the existing
cleanup, including if the picker is closed before the first submission.

Add `--goal-snapshot PATH/TO/snapshot.json` to the normal robot command to load
a saved bundle for the session. Camera/frame/tag identity must
match the current experiment. Each run saves a new copy. To edit a saved
snapshot without connecting to cameras or Spot:

```bash
python goal_snapshot.py runs/goal_snapshots/SESSION/snapshot.json
```

Use `--goal-source fixed` to retain the manually assigned `GOAL_POSE_WORLD`
and original single-rollout behavior, with no snapshot request or picker.
Use `--goal-camera main` for the previous post-gripper FLIR full-sensor snapshot
through `<tags-topic>/goal_snapshot`; it temporarily expands and restores the
main camera's tracking ROI. Saved main-camera snapshots require this option.
The post-grasp snapshot request has a 15 s timeout (`--goal-snapshot-timeout`).
It requires a real detection, not buffered tag data;
every movement's world origin comes from fresh live observations.

The high-level runner's SDK preparation sequence is: stand, body-tag calibration,
approach, arm positioning, and gripper closure. `--enable-joint-commands` enables
the subsequent ReLIC joint streaming. The runner waits up to 5 s for a frame
containing both valid tags before connecting,
exposes `env.camera_tag_poses.object.T_camera_tag` and
`env.camera_tag_poses.robot.T_camera_tag`, and closes the subscriber on every
exit. `env.camera_tag_pose` remains an alias for the object entry. Both tags
are checked before each low-level policy target; unavailable or expired input
clears the environment caches and enters the existing cleanup path.

The high-level runner stops issuing policy actions once **both** the object's
planar goal distance (`obj_to_goal_pos_local`, raw `obs[0, 60:62]`) is below
`--goal-stop-distance` (default `0.05` metres) and its absolute wrapped yaw error
(`obj_to_goal_rot_local`, raw `obs[0, 62]` in radians) is below
`--goal-stop-angular-distance` (default `10` degrees). Set either threshold to
`0` to disable goal stopping. Both comparisons are strict. It latches a
zero-base-velocity/yaw ReLIC standing hold and preserves the last arm target
for the remaining `--steps` in fixed mode. Snapshot sessions keep that standing
hold while the picker waits for another submission; only an explicit new target
starts another policy rollout. Camera jitter does not resume a completed move,
even if the reported position or yaw error increases after latching.
Camera freshness checks and normal end-of-run cleanup remain active. This is
still learned ReLIC balance control, not a switch to Spot's SDK stand mode or
a guarantee of physical stability.

Add `--visualize-base-command` to your normal `high_level_policy_spot.py` command
to open a live desktop display of the base command handed to ReLIC. It shows
signed `vx` in m/s and `vtheta` in rad/s, movement/turn directions, and separate
10-second histories. Values come from `HighLevelSpotEnv.step()` **after** action
clipping: `vx` and `vtheta` are limited to ±0.6, while `vy` is fixed at zero.
Positive `vx` means forward in the body frame; positive `vtheta` means a left
(counterclockwise) turn viewed from above. These are commanded velocities, not
measured motion; arm commands are omitted from the display. The latched goal
hold appears as zero base commands.

The viewer uses standard-library Tk in a separate process with a bounded,
nonblocking sample queue. It renders at 10 Hz independently of the 50 Hz
high-level / 100 Hz ReLIC updates. Closing its window leaves the experiment
running; normal runner cleanup closes the viewer. A desktop display is required
when the flag is enabled, and GUI startup is checked before robot preparation.
No Matplotlib installation is needed. Preview with synthetic commands and no
robot/camera connection:

```bash
python base_command_visualizer.py --demo
```

Hardware-free visualization/handoff and goal-hold checks:

```bash
python -m unittest -v test_goal_session test_goal_snapshot test_base_command_visualizer test_high_level_policy_spot
```

Live failures still use the existing robot cleanup behavior; the ROS subscriber
itself never commands the robot. The ROS thread does not alter joint streaming.
Body-tag calibration uses the configured robot ID/family and the physical tag
size from the camera message. The base approach must report stopped and settled
at its goal within `exec_time`; blocked, cancelled, or expired trajectories raise
before arm positioning or gripper closure.

Options: `--camera-tags-topic`, `--camera-object-tag-id`, `--camera-robot-tag-id`, `--camera-frame-id`,
`--camera-tag-family`, `--camera-pose-max-age`, and `--camera-wait-timeout`.
The array topic defaults to `/flir/FAMILY/tags`. Both IDs are required on every
run. The old `--camera-pose-topic`,
`--camera-status-topic`, and `--camera-tag-id` arguments are replaced by the
new array topic and two ID arguments. ROS remappings may be supplied after
`--ros-args` at the end of the command.

`HighLevelSpotEnv` constructs the trained 63-D policy observation in
`robot.OBS_TERMS` order. Measured joints are default-relative positions (18)
and velocities (18), excluding the gripper, with simulation ordering/scales.
The end-effector pose uses the wrist origin corresponding to the training
URDF's fixed `arm_link_jaw`, not the SDK's offset `hand` tool origin.

In fixed-goal mode, after grasping `define_world_pose()` stores the first
object-tag pose directly as `camera_T_world`, assuming both tags are flat.
Snapshot sessions call `set_camera_goal(camera_T_target)` before each move.
This uses the fresh current object tag as that move's world, transforms the
absolute camera target into that world, and preserves arm/controller history.
`GOAL_POSE_WORLD` is
`[x, y, yaw]` in this initial tag frame; `camera_T_goal` is simply
`camera_T_world @ world_T_goal`. No robot-state read or IMU alignment is needed
to define the world. In dual mode these poses are expressed in the main camera
frame using loaded or roughly estimated extrinsics. The goal stays fixed during
object movement and all per-tag camera fallback; action history and ReLIC state
are not reset. Missing/stale tags in both cameras raise an exception.
Each observation computes object pose in the full body frame and goal
position/yaw in the full object frame, selecting the same XY/yaw components
as simulation. Body roll/pitch comes from `SPOT.get_high_level_obs()` without
camera-based replacement. The previous action contributes its first nine
values, clipped to ±100.

Assumptions: **the external camera stays fixed**, both tags are flat, and the
object AprilTag frame is the object frame (the current agreed approximation,
without a tag-to-object offset or ground-height calibration). Reinitialize the world if the camera
moves. These transforms and an exported-policy forward pass have offline tests;
physical calibration, grasping, timing and policy behavior still need experimental
validation. See `flir-marker/README.md` for the publisher contract.

Hardware-free integration tests (after sourcing ROS):

```bash
python -m unittest -v test_camera_tag_pose test_high_level_camera_ros test_base_pose_command test_high_level_frames
```

Calibrate the body-mounted tag using Spot's hand camera:

```python
# On an already leased, powered, standing SPOT instance, BEFORE ReLIC streaming.
# Supply YOUR measured tag size and a collision-checked viewing pose, not a guessed pose.
body_T_tag = spot.get_body_T_apriltag(
    tag_id=BACK_TAG_ID,
    tag_size_m=BACK_TAG_BLACK_SQUARE_SIZE_M,
    joint_positions=SAFE_VIEW_JOINTS,  # radians: sh0, sh1, el0, el1, wr0, wr1
    tag_family="tag36h11",
)
```

This call **moves the arm** using `gripper_camera_look_down_on_back`, waits for
arrival, detects the requested tag in `hand_color_image`, then queries the
current robot-state client. It leaves the arm at the viewing pose. The old
spelling `get_body_T_AprilTag` is an alias, also requiring `joint_positions`.
No calibration is invoked automatically by the policy runner.

`get_apriltag_pose_hand(tag_id, tag_size_m)` alone does not move the robot. It
now returns **hand_T_tag**, not camera_T_tag. `return_observation=True` returns
the pose and SDK `ImageResponse` (no longer a WorldObject). Local `apriltag`
detection plus OpenCV's IPPE pose solver replaces World Object Service here.
The optical-camera-to-hand transform comes from the image acquisition snapshot;
the final `body_T_tag = body_T_hand * hand_T_tag` uses the current robot state.

Tag axes match `flir-marker/marker_pose.py`: X right, Y up, Z out of the printed
face. Configure the same family, ID and measured black-square side in metres
in both detectors. Image decoding/pose helpers are in `hand_apriltag.py`.
Stale images/states (default 0.5 s), duplicate tags, and ambiguous poses are
rejected. A slightly oblique viewing angle helps resolve planar ambiguity.
Calibration also rejects hand motion exceeding 1 cm or 2 degrees between the
image and state snapshots; keep the robot stationary. Failure clears any old
body-to-tag calibration. Recalibrate after remounting the tag.

Hardware-free hand-camera tests:

```bash
python -m unittest -v test_hand_apriltag
```
