# Confirmed original tags:200mm /120mm

Adam confirmed the smaller original tag is **12cm=120mm**, not125mm.
Use tag36h11 ID7=0.200m, ID1=0.120m; fixedID2 remains0.146m. Dimensions
refer to the black square, excluding its white border. This bundle supersedes
the previous125mm default; it contains only the confirmed200/120mm configuration.

```bash
python3 prepare-profile.py --out profile-original-tags.json
```

This prepares a separate profile without editing the shared live registry or
starting cameras. On the existing owning installation, after the original prints
are installed and prior capture ownership has ended cleanly, use that absolute
profile path with `./scripts/fleet-track run --config /PATH/profile-original-tags.json
--cameras flir-5mp,flir-12mp,l515 --seconds 3600 --out data/fleet-tracking/UNIQUE`.
Keep the included calibration beside the generator; it is pinned by absolute path.
Capture uses the existing RPM/CS1 SDK environments. Physical readiness and single
camera ownership remain required. A read-only viewer consumes server estimates;
changing its local JSON does not change the capture owner's size assumptions.
Adam's separate175/110mm profile was not changed.

Current matching intrinsics/extrinsics for bothFLIRs andCS1L515 are included in
extrinsics-and-intrinsics.json: solve-full-20261030T000428Z, 12MPFLIR optical
reference, translations in meters, column vectors:

    p_reference = T_reference_camera @ p_camera
    T_reference_tag = T_reference_camera @ T_camera_tag

The reference is not Spot body or world/tag2. Tag-size correction does not alter
camera-to-camera extrinsics. Timing/covariance and absolute accuracy remain
provisional. SDKs, recordings, passwords and private keys are not included.
