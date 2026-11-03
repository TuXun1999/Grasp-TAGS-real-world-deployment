# Upstream camera-power reference — 26 October 2026

This directory preserves the five public Python/shell files supplied with the
updated direct-desktop power package. Those files are unchanged byte-for-byte.
This README was adapted during repository consolidation; `MANIFEST.sha256`
verifies the archived scripts and this document in their new layout.

Use the maintained [desktop power utility](../../README.md) two directories up,
not the archived entry points here. The maintained implementation incorporates
switch `10.0.0.2`, camera addresses `10.0.0.51` / `10.0.0.52`, PoE ports 1–4,
and empty-enabled-port handling, plus installation and credential safeguards.

The archived general `camera_power.py` still includes obsolete RPM/SSH/schedule
branches whose dependencies are not part of this deployment. Do not use it as
the desktop launcher. Installed `camera_on`, `camera_off`, and `camera_status`
resolve to the maintained package, never to this snapshot.

No credentials are stored here. This snapshot is not needed for runtime or
installation and is deliberately excluded from the maintained public ZIP.
The three former top-level import directories can be removed after consolidation;
no code or data in this directory requires them.
