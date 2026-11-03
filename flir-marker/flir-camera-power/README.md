# FLIR camera power — portable desktop package

Manually power the lab's two FLIR cameras on/off from an authorized Ubuntu/Linux
desktop connected by **wired Ethernet to the camera switch's Layer-2 network**.
This combines the original switch-control implementation and the direct-desktop
entry point into one program. There is **no SSH, remote-host/account dependency,
ROS, Conda environment, pip package, background service, or automatic power-on**.

This is portable across desktops, **not across arbitrary PoE switches**. The
switch identity and fixed port-group restriction below are intentional safety checks.
Wi-Fi access to the campus network alone is insufficient.

Updated for Adam's 26 October direct-desktop package: switch
`10.0.0.2`, PoE ports **1–4 together**, and camera addresses `10.0.0.51` and
`10.0.0.52`. These replace the old switch address `192.168.2.1` and ports 4/8.
The camera serial numbers/models are unchanged. A source-reference snapshot is
retained at `upstream/20261026` in this checkout; this folder remains the installed
desktop implementation. The snapshot is excluded from the portable ZIP and is
not needed for installation or normal operation.

## 1. Requirements

- An authorized local desktop account with ordinary sudo access.
- The Ethernet connection to the camera switch; an active interface is necessary
  but does not by itself prove the switch is reachable on that network.
- The switch username/password, obtained privately from the authorized lab team.
- Python 3.9+ at `/usr/bin/python3`, Bash, iproute2 (`ip`), sudo, and GNU coreutils
  (`readlink`). On Ubuntu, an administrator can install missing packages with:

```bash
sudo apt-get update
sudo apt-get install python3 bash iproute2 sudo coreutils unzip
```

The package does not grant sudo access, alter sudoers, or install system packages.
Desktop commands do not have to run in the robot's Python/ROS environment.

## 2. Extract into a permanent directory

Obtain the public `flir-camera-power.zip` and a **separate private**
`flir-switch.env` file. The public ZIP contains no real credentials.

```bash
mkdir -p ~/repos
unzip ~/Downloads/flir-camera-power.zip -d ~/repos
cd ~/repos/flir-camera-power
ip -br link
```

Choose the wired NIC connected to the switch (for example `eno1` or `enp3s0`),
not loopback, Docker, or Wi-Fi. Do not copy someone else's interface name blindly.
Keep this directory in place after installing; installed launchers link to it.

## 3. Install as your normal user

Replace `YOUR_WIRED_NIC` with the interface you identified:

```bash
python3 install.py --interface YOUR_WIRED_NIC \
  --credentials ~/Downloads/flir-switch.env
export PATH="$HOME/.local/bin:$PATH"
```

The installer:

- Creates `camera_on`, `camera_off`, and `camera_status` in `~/.local/bin`.
- Saves your interface and temporary management IP in
  `~/.config/flir-camera-power/settings.json`; no per-shell interface export is needed.
- Installs credentials at `~/.config/flir-camera-power/environment`, with directory
  mode 700 and credential file mode 600. Values are never printed.
- Does **not** contact the switch, invoke sudo, change networking, or operate power.

If credentials are already installed, omit `--credentials`. Different existing
credentials are not overwritten. `flir-switch.env.example` shows the file format
but contains placeholders, which the installer refuses as actual credentials.
Never put passwords on command lines, in shell startup files, or in shared ZIPs.

For an upgrade from either old package, use `--replace-existing`. Conflicting
launchers and previous settings are backed up under
`~/.config/flir-camera-power/backups/` before replacement. Unrelated files are
not removed. Re-run the installer if you move the package directory.

For new terminals, add `export PATH="$HOME/.local/bin:$PATH"` to your shell's
startup file only if it does not already include that directory. The installer
does not edit shell startup files.

## 4. First connection: status only

Run in your own terminal, entering your **desktop sudo password there**, not in
chat or a script:

```bash
sudo -v && camera_status
camera_on --dry-run
```

These operations authenticate and inspect the switch but do not change PoE.
They do temporarily add a management address/route, then clean them up.
Do not run `sudo camera_on`: the outer program must load your user credentials,
then it elevates only its local networking helper. Repeat `sudo -v` if its cached
authorization expires. No passwordless sudo configuration is required.

## 5. Normal operation

| Command | Effect |
|---|---|
| `camera_status` | Read camera PoE ports 1–4; never turn power on/off |
| `camera_on --dry-run` | Inspect the proposed on operation, without changing PoE |
| `camera_on` | Enable all designated camera PoE ports 1–4 |
| `camera_off` | Disable all designated camera PoE ports 1–4 |

Commands can be run from any working directory. `camera_off --status` remains
accepted for compatibility. Stop or coordinate camera acquisition before
switching power; do not interrupt someone else's experiment.

Power-on does not mean camera boot/capture readiness. Use the separate camera
discovery/acquisition program afterward. This package never controls Spot,
changes optics/calibration, or starts a viewer.

## Configuration precedence

For interface/IP: command-line options override exported environment variables,
which override saved `settings.json`. The default temporary IP is `10.0.0.249`.
For an existing desktop, rerun `install.py --interface YOUR_WIRED_NIC` to back up
the previous settings and save the new default, retaining your private credentials.
Old `FLIR_SWITCH_LOCAL_IP=192.168.2.x` exports must also be removed or updated.

```bash
camera_status --interface YOUR_WIRED_NIC
camera_status --local-ip 10.0.0.248
```

`FLIR_SWITCH_INTERFACE` and `FLIR_SWITCH_LOCAL_IP` remain supported. An old
export in `.bashrc` can override your saved interface; unset it if obsolete.
Credentials come from `FLIR_SWITCH_USER`/`FLIR_SWITCH_PASSWORD` if exported,
otherwise from the private `environment` file. That file is parsed as data,
not sourced as shell code. Elevated credentials travel through stdin, not argv.

## Hardware scope and safeguards

| Item | Expected configuration |
|---|---|
| Switch | Real HD PSW8-25MG, firmware V200.1.10 |
| Management | `10.0.0.2`, MAC `1c:2a:a3:2f:42:bf` |
| Controlled group | PoE ports 1–4 together; ports 5–8 are not selected |
| Main camera | 5 MP FLIR, serial 19476401, address `10.0.0.51` |
| Secondary camera | 12 MP FLIR, serial 21440326, address `10.0.0.52` |
| Camera subnet mask | `255.255.0.0` (`10.0.0.0/16`) |

The supplied package does not specify which of ports 1–4 carries each camera.
Re-identify the mapping if cables moved; serials/IPs in this table are human
labels, not a live verification that the intended camera is attached to a port.
The program verifies switch MAC/model/firmware and will not select other ports.
Power-on verifies that the whole selected group is administratively enabled;
empty enabled ports may draw no power. Power-off verifies both administrative
Off and stopped power delivery on every selected port. Boot/capture readiness
must still be checked separately.
It never saves startup configuration or updates firmware. Reboot persistence
must not be assumed; the previously configured startup setting was all PoE off.

For management it probes the temporary IP for conflicts, adds only a temporary
`/32` address and direct host route on your chosen NIC, and removes only its own
additions. It refuses conflicting existing configuration rather than replacing
it. A local lock prevents simultaneous commands on one desktop; it is **not** a
distributed lock. Coordinate operations across desktops.

The temporary management address/route is removed after each power command.
Camera discovery/capture needs a **separate normal wired address and route** in
`10.0.0.0/16`, using an unused address allocated for your desktop. Do not use
the switch/camera IPs or copy another desktop's IP. The power helper does not
configure or replace that normal capture-network connection. Existing launch
commands with explicit old camera IPs must use the new addresses or omit the
overrides and use `camera_config.py` defaults.

The legacy switch uses unencrypted HTTP; use only the trusted local lab LAN.
Interrupted/failed power requests may already have taken effect: run
`camera_status` before retrying. SIGKILL, host crashes, or power loss cannot run
cleanup; inspect the specific address/route if cleanup reports a failure.
Do not flush an interface or delete unrelated routes.

## Troubleshooting

- **Command not found:** add `~/.local/bin` to PATH or use its full command path.
- **sudo: a password is required:** run `sudo -v` in the same terminal, then retry status.
- **Wrong/unknown interface:** inspect `ip -br link`, Ethernet cable, and any old
  `FLIR_SWITCH_INTERFACE` export. Reinstall or use `--interface`.
- **MAC check fails:** wrong Ethernet segment or switch identity. Do not disable
  identity checks or send power commands to a guessed device.
- **Management IP conflict:** coordinate a different unused address with the lab
  and supply `--local-ip`, or reinstall with that setting.
- **Credential mode error:** ensure your private `environment` is owned by your
  account and has mode 600; never disclose its contents in logs.
- **Login/model/firmware failure:** verify authorized credentials and hardware
  with the lab. Do not weaken checks to force a power change.

## Tests and sharing

```bash
python3 -m unittest -v test_camera_power
python3 make_release.py --output ../flir-camera-power.zip
```

Tests mock sudo, networking, and the switch, using temporary installation paths.
They never power cameras or change real network configuration. ZIP creation uses
an explicit public-file allowlist and refuses to overwrite an existing archive.
It excludes `flir-switch.env`, installed credentials, personal `setup.bash`,
camera data, and the legacy package. Share the generated ZIP, **not** a manual
ZIP of a directory that may contain private credentials.

There is one canonical implementation: `camera_power.py`. The source-reference
snapshot under `upstream/20261026` is not used by installed commands and retains
obsolete upstream branches for provenance only. The former top-level imports
are no longer needed. No old SSH setup is needed.

The original direct helper was status-tested by the lab on 21 October 2026.
The 26 October hardware refresh ports the new network/port selection and
empty-port power-on behavior while preserving this package's installer,
credential protections and identity/network checks. It is offline-tested;
no new power-transition validation is claimed. First deployment on each desktop
must start with status and dry run.
