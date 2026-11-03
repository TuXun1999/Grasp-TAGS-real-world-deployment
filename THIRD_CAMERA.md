# L515 live view and chair-goal selection

The preferred source is now the standalone CS1 server supplied in
`l515-camera-server-start-here-20261030T052220Z/l515-camera-server/`.
It starts camera acquisition itself, independently of RPM's fleet API.
`third_camera.py` detects tag36h11 locally and uses the confirmed connected
calibration from `confirmed-tags-200-120mm-and-extrinsics/confirmed-tags-and-extrinsics/`.
Displayed XYZ (metres) and roll/pitch/yaw (degrees) are in the L515 optical
frame: x right, y down, z forward.

## Start the camera and tag viewer

From the deployment repository, start this in one terminal once the L515 is
ready and not owned by another capture:

```bash
bash start_third_camera.sh
```

This uploads `l515_goal_server.py` into a new private temporary directory on
CS1, starts it with the existing installed RealSense environment, and forwards
CS1 `127.0.0.1:18774` to local `127.0.0.1:8774`. It does not overwrite the
installed server or use the two FLIR cameras. Keep this terminal open; Ctrl-C
stops capture. Camera logs and completion records are in the printed remote
`/tmp/grasp-tags-l515.XXXXXXXX/capture` directory; copy them elsewhere before a
CS1 reboot if they are needed afterward. The server retains Adam's serial lock,
temporary USB ACL restoration, 80 C cutoff, per-stream freshness checks and
one-hour capture bound, followed by up to one minute serving cached images.
It acquires the supplied RGB/depth profile; goal selection uses RGB only.

In a second terminal **on the same computer**:

```bash
conda activate real-world-deployment
cd /home/txramsey/RL/Grasp-TAGS-real-world-deployment
python third_camera.py
```

The default is now `--source standalone --upstream http://127.0.0.1:8774`.
The window shows tag outlines, axes and camera-frame poses. It also provides the
unchanged goal snapshot service at `http://127.0.0.1:8792`. Keep it running for
robot setup and the post-gripper snapshot request. Q/Escape or closing the
window stops this local viewer/service; stop the acquisition terminal separately.
Use `--no-window` to run just the local goal service. A read-only smoke check is:

```bash
python third_camera.py --check
```

The standalone RGB preview covers the full field of view at **960×540**, with
10 Hz requested JPEG updates, from native 1920×1080 RGB. These rates are not a
guaranteed measured throughput. Intrinsics and corners are scaled consistently;
factory intrinsics returned by `/calibration` are used only to check the stream
geometry. Poses use the confirmed connected intrinsics, not factory values.

Adam's original `bash start-l515.sh` also starts a standalone image viewer,
accessible in a browser at `http://127.0.0.1:8774/`. Its original JPEG API lacks
frame identities and it does not detect AprilTags. For robot goal selection,
use **our `start_third_camera.sh`**: the maintained server copy adds atomic
JPEG/frame-ID/age headers. The tag adapter detects in those exact pixels and
rejects stopped, cached, stale or mismatched frames. After gripper closure it
waits for a native color frame newer than the request, including when a preview
was already being encoded. The original source archive and manifest are unchanged.

## Connection troubleshooting

The server-starting command above replaces the previous forwarding-only
`ssh -N ... 10.0.0.20:8790` command. A tunnel alone cannot start acquisition.
Check the first error in the acquisition terminal if startup fails. A serial
lock failure means another process owns the camera; stop only your own old
session or coordinate with its owner, and retain the lock.

- Local listener: `ss -ltn 'sport = :8774'` should show `LISTEN` while the SSH
  acquisition terminal remains open.
- `channel ... connect failed: Connection refused` means the server is not
  listening on CS1 at port 18774. Read its Python/SDK startup error.
- `This server lacks RGB frame metadata` means the image-only original server
  is running; close your own old session and use `start_third_camera.sh`.
- A stopped/saved image can remain visible in a browser after capture ends.
  It is rejected for new robot snapshots; restart a ready, unowned camera session.

For a different reachable CS1 address or free port:

```bash
L515_HOST=cs1@10.131.107.11 L515_LOCAL_PORT=18775 bash start_third_camera.sh
python third_camera.py --upstream http://127.0.0.1:18775
```

The alternate address comes from the dated handoff; use it only if reachable.
`L515_REMOTE_PORT` also overrides the CS1 listening port. The launcher validates
ports and creates a new private directory for every session.

## Optional original fleet API

If the RPM fleet is intentionally running, the previous adapter is retained:

```bash
ssh -N -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:8791:10.0.0.20:8790 cs1@10.0.0.211
python third_camera.py --source fleet --upstream http://127.0.0.1:8791
```

This requires the separate fleet capture/API on RPM. The fleet supplies matched
native tag corners and full-field 1280×720 JPEG previews, typically around 2 Hz.
A fleet using the FLIRs conflicts with the existing FLIR ROS publisher; use
L515-only ownership for this robot workflow. The standalone source above needs
neither the fleet API nor a fleet owner for the two FLIRs.

## Robot workflow

Start the existing FLIR ROS tracking publisher and use your usual
`high_level_policy_spot.py` command. Snapshot mode now defaults to
`--goal-camera third`. No new robot flags are required for the default local
service and bundled calibration. Configurable options are:

```text
--goal-camera third
--third-camera-url http://127.0.0.1:8792
--third-camera-calibration confirmed-tags-200-120mm-and-extrinsics/confirmed-tags-and-extrinsics/extrinsics-and-intrinsics.json
```

The runner checks viewer availability/calibration before Spot preparation.
Immediately after `robot.close_gripper()` returns, it requests a frame newer
than the request, with a fresh, unambiguous object-tag detection. No snapshot is
saved when the viewer or FLIR publisher starts. The runner saves the image,
calibration and conversion under `runs/goal_snapshots/`, then opens the existing
goal picker. Drag the translucent tag along its snapshot x axis and click
**Move chair**. Both directions remain enabled; the limits remain −0.3 m and
+0.7 m, additionally constrained by image visibility. Change these in
`goal_snapshot.py`: `DEFAULT_NEGATIVE_X_DISTANCE_M` and
`DEFAULT_POSITIVE_X_DISTANCE_M`, or use `--goal-negative-max-distance` and
`--goal-positive-max-distance` on the runner.

Preparation/grasping still happen once. Each accepted goal records a fresh
live FLIR object pose as the new world origin, executes the existing controller,
then returns to standing hold and selection in the same original snapshot.
Joint commands, locomotion limits and goal-session behavior are unchanged.
The FLIR trackers now use this same solve's intrinsics and pair transform.
`--goal-camera main` restores the previous
post-gripper full-sensor FLIR snapshot path; `--goal-source fixed` bypasses the
picker. Saved L515 snapshots can be reused with `--goal-snapshot PATH`; saved
FLIR snapshots also need `--goal-camera main`.

## Coordinate conversion and calibration

The supplied `extrinsics-and-intrinsics.json` uses **FLIR 12MP** as its reference,
where `reference_T_camera` maps camera coordinates into that reference. The
runner selects the correct main role by serial: `19476401` → `flir-5mp`,
`21440326` → `flir-12mp`. It computes:

```text
main_T_l515 = inverse(reference_T_main) @ reference_T_l515
main_T_target = main_T_l515 @ l515_T_target
world_T_target = inverse(main_T_current_object) @ main_T_target
GOAL_POSE_WORLD = (world_T_target.x, world_T_target.y, world_T_target.yaw)
```

The full main-camera target stays fixed for that movement. A new submission
repeats the world conversion using the newly observed FLIR object pose. The
snapshot stores the L515 image calibration and main-frame conversion; each
`goal_XXXX.json` stores both source/main targets, the live world transform and
the resulting `GOAL_POSE_WORLD`. The supplied calibration JSON, calibration ID
and hash are retained. Active API calibration changes, stale previews,
cropped profiles, duplicate tags and mismatched image/tag frames are rejected.

Pose scale depends on the **actual printed black-square side length**. The
confirmed viewer defaults are **ID 7 = 0.200 m, ID 1 = 0.120 m**, ID 2 = 0.146 m.
They come from `targets.json` beside the confirmed calibration. Use `--targets`
to select another registry, or `--tag-id ID --tag-size-m METRES` to override one
live-view tag. For robot snapshots, the runner automatically
passes the live FLIR object's configured tag size and the service re-estimates
the L515 pose from that frame's native corners using that size. Ensure the FLIR
publisher's configured sizes match the actual prints. The existing FLIR defaults
already use 0.200/0.120 m; use `--object-tag-id 7 --robot-tag-id 1` and
`--object-tag-size-m 0.2 --robot-tag-size-m 0.12` on that publisher.

The confirmed bundle's camera matrices match the earlier three-camera access
bundle, so the tag correction does not rescale extrinsic translations. Both
active FLIR intrinsics and `camera_extrinsics.json` have been updated from the
older 26 October set to this connected solve. The previous active files are
saved under `calibration-backup-20261030-confirmed-tags-4lf3qblw/`.
Restart the FLIR publisher, third-camera viewer and robot runner together.

The upstream fleet's own size registry is a separate configuration. This adapter
re-solves poses from matched native corners using the confirmed local sizes,
even if `/targets` still describes the other prints. Changing a local JSON does
not update the shared capture owner's estimates. For an owner-side 200/120 mm
profile, run the supplied generator **on the owning installation**, with the
bundle in place there:

```bash
python3 confirmed-tags-200-120mm-and-extrinsics/confirmed-tags-and-extrinsics/prepare-profile.py \
  --out profile-original-tags.json
```

It creates a separate configuration with the confirmed sizes and an absolute
calibration path; it neither edits the shared registry nor starts cameras. The
owner can use that profile with `--config` and `--cameras l515` for this ROS
workflow after previous ownership ends. No remote configuration was changed by
the deployment update.

The supplied connected calibration passed its reprojection/view checks but
explicitly records `metric_accuracy_verified: false`; timing and uncertainty
are also provisional. That status is retained and printed, rather than upgraded
to a metric-accuracy claim. Mounts and optics must still match the calibration.
The fleet integration previously had a live read-only snapshot/rendering check.
The standalone adapter and added frame protocol are checked with generated tags,
HTTP metadata and synthetic snapshot/goal tests. CS1 installation paths were
checked without opening the camera. No physical Spot movement was executed.
