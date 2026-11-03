# ROI pipeline provenance and deployment adaptation

Source: Adam's `flir-roi-tracker-frequency(1)/flir-roi-tracker` delivery,
prepared 2026-10-21. Its provenance records source Git commit
`7c015febc2773b74d5bfbaa659a380c6090d9d51` with dirty working-tree changes;
the supplied source files, not that commit alone, define the delivery.
The original delivery remains unchanged next to this camera folder.

Ported parts:

- `scripts/roi_camera.py` -> `roi_camera.py`: stop/replace/verify/restart ROI
  changes, newest-buffer selection, strict payload/header validation and the
  narrowly scoped duplicated-Y header correction. The deployment additionally
  handles the observed `21440326 / 2103.0.333.0` pattern, gated by exact identity,
  fresh full-region readback and exact payload size. It does not ignore arbitrary
  header mismatches or assume that the metadata defect originates in firmware.
- `scripts/focus_viewer.py` -> existing `camera.py`: camera identity/size
  selection and optional explicit wired IPv4 interface. Existing Conda GI
  discovery and restoration verification are preserved.
- `flir_apriltag/roi_tracking.py` -> `roi_tracking.py`: native-pixel corner
  offsets, bounded crop control and separate camera/measurement rate estimates.
  The controller encloses the two configured detections when both exist, or
  tracks whichever one is detected, with rectangular size growth. One-tag
  tracking periodically searches full-frame for the missing tag; loss of
  both tags also triggers reacquisition.
- `calibrations/21440326.json` copied unchanged (SHA256
  `87e58e2cfaee3f85d05bd646c1244db561afc546c33dd3c9023228ae776259c5`).
  This is the actual delivered file hash; the source provenance's calibration
  hash refers to the earlier calibration artifact, not this exported JSON.
  Existing `calibration.json` remains the 5MP calibration; it was not replaced.
- Existing `marker_pose.py` already contains the same AprilTag-specific
  refinement and IPPE/LM pose solver. Only ROI pixel-offset handling was added.

Not transplanted: web server/browser controls, per-frame JSON/image logs,
filtered/predicted display poses, single-target identity, or source-code
snapshot copying on each run. ROS messages contain only current measurements,
with the existing `flir_tag_msgs/TagPoseArray` schema and pre-detection host
receive stamp. No subscriber or robot-control changes are needed.

As stated in the supplied README, requested camera Hz does not prove actual
capture or valid-pose Hz. The 12MP ROI adaptation still needs a short supervised
physical check. This port was tested offline and with synthetic ROS delivery,
not with new hardware acquisition or a live Spot deployment.
