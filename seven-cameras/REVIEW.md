# Seven-camera implementation review

The maintained camera source is `seven-cameras/`. Root `camera_fleet_pose.py`
connects the planner to its atomic ROS status topic. The old camera distributions,
standalone L515 demo, calibration backups, archive ZIP and duplicate source
snapshots have been removed. Required shared planner modules remain at root.
Power commands use `power/`; per-user private credentials remain outside this tree.
Kinect vendor headers retain their original license.

## Current calibration

`calibration/fleet-seven.json` is the unchanged official
`fleet-seven-5mp-main-20261107-r2` payload, SHA256
`eeb78e77e21d5efdf8f8006e303c80e80c0f6e6a76226d19d5bccd91bf38e100`.
The fixed 5 MP is the spatial reference and has an exactly identity transform.
Only the moved 12 MP has a repaired pose relative to 5 MP. All six unmoved
cameras retain their relative poses, and all intrinsics/distortion are unchanged.
Current pair matrices, pair validation source and Adam's verification record
are in `calibration/`. Compact baseline test evidence checks the unchanged
geometry/intrinsics/timing without retaining a second runnable calibration.
The original delivery hashes remain in `PROVENANCE.json`.

The FLIR pair passed 36 training / 24 held-out views, cross-view p95
18.9367366 mm / 0.5179347 degrees. Whole-fleet `accepted=false` and
`pair_accepted=true` are intentional. Inherited fleet geometry, timing and
absolute accuracy remain provisional. Historical clock reference `flir-12mp`
is distinct from the 5 MP spatial reference. Prior inherited cross-view p95
translation checks above the 20 mm limit were:

| Pair | Translation p95 |
|---|---:|
| flir-5mp / d415-1083 | 20.91 mm |
| flir-5mp / l515 | 20.69 mm |
| d415-1083 / d415-8342 | 20.59 mm |
| d415-1083 / l515 | 24.16 mm |

These are historical consistency statistics, not absolute error guarantees.
Every timing entry remains unvalidated; receipt skew does not prove simultaneous
exposures. Install the identical active calibration on all three machines while
capture is stopped. `manifest.json` is an explicit public-source allowlist that
excludes runtime environments, SDK binaries, runs and private settings.

## Transport and planner behavior

ROS poses are expressed in `flir_camera_optical_frame`, optical X right / Y down /
Z forward, metres. Tag axes are X right / Y up / Z out of the printed face.
The default tag36h11 profile uses object 7 at 0.2 m and robot 1 at 0.12 m.
The planner reads both poses from one `/camera_fleet/status` message, checking
calibration hash, tag convention, source identity, measurement age, pair skew
and local heartbeat expiry. Republishing never refreshes a measurement.
Invalid/stopped input clears the pair. Camera selection does not reset the
fixed world/goal or apply two-camera extrinsics again.

The planner loads one absolute object goal using `--goal-pose-file`, with frame,
calibration and tag metadata checked before robot preparation. The small
`record_object_pose.py` utility records a fresh object detection in the fixed
main-camera frame. After grasping, the planner rebases the saved target on the
initial object frame, keeping the absolute target fixed. It runs for the
configured step budget, holding after both goal thresholds pass.
By default, `GOAL_POSE_INITIAL_OBJECT` at the top of the planner supplies the
relative goal in the initial object frame. `--goal-pose` can override that list;
neither method loads a goal file. The CLI input options are mutually
exclusive. The optional `--visualize-poses` viewer records the projected
object/body/goal diagram to MP4 in a separate process.

FLIR capture defaults to full-resolution 2 Hz on the shared 1 GbE link. Its
500 ms frame interval exceeds the default 250 ms pose age limit; other cameras
must cover each tag between FLIR updates. Native detection and reduced preview
rendering are separate. No sustained 20/50 Hz valid-pose rate is claimed.
Ownership locks, bounded sessions, heartbeat shutdown, coordinated Kinect
teardown and settings/ACL restoration remain active.

## Verified startup repairs

The failed session `xun-20261107T235025Z-01496dbf` exposed concurrent Aravis
GenICam initialization. A process-wide lock now serializes FLIR open; frame reads
remain concurrent. Subsequent checks also repaired FLIR settings restoration:
constraints are restored before an enabled frame rate, while disabled derived
rates are not written. Saved settings are verified after restoration.

RGB-only D415 capture advertises an unreadable ASIC temperature option. Such
capability errors are recorded explicitly for both D415s, without fabricated
readings or enabling depth. All readable temperatures retain the 80 C cutoff;
required telemetry on other devices remains enforced. Stream/device failures
still raise. Node diagnostics identify the source; launcher failures preserve
full logs, and stopped dashboards immediately invalidate cached poses.

The 35-second run `xun-20261108T000603Z-f6a76449` streamed all seven cameras and
all seven JPEG previews. Real ROS received 76 object and 75 robot pose messages
on an isolated verification namespace, referenced to `flir-5mp`. Both sources
exited zero; final FLIR/RealSense/ACL restoration and Kinect completion checks
passed. The 12 MP streamed but decoded no tags in that scene. Reports remain
under `runs/`. No robot connection or motion was performed.

Prior offline verification covered native-image projection/detection, main-frame pose
selection, expiry/recovery, atomic planner receipt, fixed-goal execution/cleanup,
standalone saved-goal geometry/GUI, camera-adapter restoration, setup compatibility, launcher errors and
power-command isolation. The added regression source files were removed at the
user's request; `VALIDATION.json` retains their historical results and live-check
evidence. Original upstream diagnostic tools remain available.
Long-duration capture, sustained latency/coverage and robot-policy execution
still need application testing. Future camera fixes belong in this directory.
