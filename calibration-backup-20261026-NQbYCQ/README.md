# Before the 26 October calibration import

These files preserve the active configuration before the supplied calibration
packages were imported. Originals in the supplied packages were not changed.

- `intrinsics-19476401.json`: previous `flir-marker/calibration.json`.
- `intrinsics-21440326.json`: previous `flir-marker/calibrations/21440326.json`.
- `camera_extrinsics.json`: previous root `camera_extrinsics.json` (rough shared-tag estimate).

The new 5MP intrinsics retain the same numerical calibration and add the full
source provenance. The 12MP intrinsics use the accepted 24 October fit.
The new camera-pair matrix is `T_5mp_12mp` (12MP optical into 5MP optical),
activated at the user's explicit request for provisional experiments.
Its original `accepted=false` status and validation limitations are retained;
it must not be described as an independently validated calibration.

Do not restore old extrinsics if the physical camera geometry no longer matches
them. Stop publishers and the robot runner before replacing calibration files.
