# Before the confirmed 200/120 mm calibration import

These files retain the exact active FLIR calibrations and pair transform from
before this import. Paths below this directory mirror their deployment paths.
Copy all three files back together to restore that calibration set; restart
the FLIR publisher and robot runner afterward. MANIFEST.json records their hashes.

The old third-camera source bundle remains untouched at
`flir-l515-three-camera-access-20261030/three-camera-access/`.
The updated and previous third-camera numerical matrices are identical.
