# FLIR / Spot extrinsics (October 24 capture)

These are the current provisional transforms, not a newly validated calibration.
All original JSONs retain accepted=false and the failed/incomplete validation evidence.

## Files and use

- frozen-candidate-r2.json: both camera-to-Spot vision transforms at
  camera_estimates[SERIAL]["T_vision_flir"]["matrix"], with SERIAL
  "19476401" for 5 MP (10.0.0.51) or "21440326" for 12 MP (10.0.0.52).
- extrinsics-5mp-12mp.json: T_5mp_12mp maps 12 MP optical coordinates into
  5 MP optical coordinates; T_12mp_5mp is its inverse. Baseline about 1.780 m.
- extrinsics-5mp-user-provisional.json: 5 MP export authorized for provisional
  use by Adam, including vision/odom and separately unvalidated world alignment.
  transforms.T_vision_overhead.matrix maps 5 MP optical points into Spot vision.
- validation-reports.json: preserved validation results for both cameras.

Convention: T_A_B maps B into A, homogeneous column vectors, translation in
metres. Camera optical axes: X right, Y down, Z forward.

Example with Python/NumPy:

```python
import json
import numpy as np
with open('frozen-candidate-r2.json') as f:
    cal = json.load(f)
T = np.array(cal['camera_estimates']['21440326']['T_vision_flir']['matrix'])
p_vision = T @ np.array([x_camera, y_camera, z_camera, 1.0])
```

These vision/odom transforms belong to the recorded Spot frame epoch; do not
reuse them after a vision/odom reset without re-establishing alignment. They are
not fixed camera-to-moving-body mounts. To express a point in the current body
frame, use the matching-time inverse(T_vision_body) @ T_vision_flir, only after
confirming the vision frame still matches the calibration epoch.

Both mounts and optics must remain unchanged. Camera-pair geometry is independent
of the tag-2 world alignment. Tag 2 is 146 mm, but world alignment is unvalidated;
do not treat it as an established persistent world frame. Back-tag rigidity is
unconfirmed. Full camera-to-Spot validation remains incomplete/failed, and the
factory left Spot camera mount was assumed. Use the intrinsics sent separately.
Absolute paths inside JSONs are provenance; matching reference files are included
here. MANIFEST.sha256 records exact packaged bytes. No new acquisition or fitting
was performed for this delivery.

## Locations in this deployment

This directory retains the supplied extrinsic JSON files byte-for-byte.
Documentation was adapted when consolidating the imports under `flir-marker`.
The active deployment-format extrinsics are `../../../camera_extrinsics.json`,
not the raw source files here. That active file records these local source paths
and hashes, and uses `T_5mp_12mp` directly as `main_T_secondary`.

Only this relative camera-pair matrix is active, for explicitly authorized
provisional experiments. The original `accepted=false` status remains intact.
Camera-to-Spot vision/odom and world-alignment matrices here are reference data,
not deployment transforms. `MANIFEST.sha256` verifies this directory's layout.
