# Current FLIR intrinsics

- 19476401.json: 5 MP, 10.0.0.51, 2448x2048, OpenCV fisheye; October 16 calibration retained.
- 21440326.json: 12 MP, 10.0.0.52, 4096x3000, OpenCV pinhole/radtan; updated October 24 calibration.

Back up the old files, then replace the matching JSON files in the standalone ROI tracker's calibrations/ folder, or pass --calibration PATH to select one explicitly. Select the matching camera serial/IP. Use each file's model, K, distortion and image_size; the fisheye coefficients are not pinhole coefficients.

Valid with unchanged lens/focus/zoom. For cropped images, account for ROI offsets; for resized images, scale intrinsics consistently. Sensor decimation/binning modes need separate validation. Source-session IPs inside the JSON are historical capture metadata; use the current IPs listed above.

These files passed image reprojection checks; independent metric accuracy is not established. This package contains intrinsics only, not camera-to-Spot/world extrinsics. Originals and their validation/provenance metadata are preserved byte-for-byte.

## Locations in this deployment

This directory is the retained intrinsic source bundle. Camera JSON files are
unchanged byte-for-byte; documentation and manifest paths were adapted when
consolidating the imports under `flir-marker`.

- `19476401.json` supplies active `../../calibration.json` (5MP/fisheye).
- `21440326.json` supplies active `../21440326.json` (12MP/pinhole).
- Active copies are retained for backwards-compatible capture commands.

`MANIFEST.sha256` verifies this directory's current layout. No top-level
import directory is needed to load, test or share these camera calibrations.
