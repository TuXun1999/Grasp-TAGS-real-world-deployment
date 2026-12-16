# Current seven-camera calibration

Revision: `fleet-seven-5mp-main-20261107-r2`. Spatial reference: **flir-5mp**,
optical axes X right / Y down / Z forward, translations in metres.
`p_5mp = T_reference_camera @ p_camera` for homogeneous column vectors.
Keep `--main-camera flir-5mp`.

`fleet-seven.json` is the byte-exact official payload, SHA256
`eeb78e77e21d5efdf8f8006e303c80e80c0f6e6a76226d19d5bccd91bf38e100`.
The repaired 12 MP pose uses full precision; `T_5mp_12mp.txt` is
`main_T_secondary`. All unmoved cameras retain their poses relative to 5 MP;
all seven intrinsic/distortion blocks, including 12 MP, are unchanged.

The FLIR pair passed 36 training / 24 held-out views, cross-view p95
18.9367366 mm / 0.5179347 degrees. This measures agreement, not absolute accuracy.
The whole fleet remains `accepted=false`, `pair_accepted=true`; inherited fleet
geometry, timing and absolute accuracy remain provisional. Historical clock
reference `flir-12mp` is separate from the fixed 5 MP spatial frame.

The current pair JSON/text matrices, pair validation source and Adam's
`verification.json` are retained here. `baseline-regression.json` contains only
six pre-repair poses expressed in the 5 MP frame and canonical hashes of unchanged
intrinsics/timing. It was derived from the previously delivered bundle before
removing that obsolete bundle; it is test evidence, not a runtime calibration.
The original update archive SHA is recorded in `../PROVENANCE.json`.

Verify the retained files from this directory:

```bash
sha256sum -c SHA256SUMS
```

Capture must be stopped before changing calibration. Install the identical
`fleet-seven.json` on the laptop and both nodes under `~/repos/seven-cameras/`.
The clients reject mismatched calibration hashes. Use the deployment commands
in `../README.md`; calibration changes never start capture automatically.
