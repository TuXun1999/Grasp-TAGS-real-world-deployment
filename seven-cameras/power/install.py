#!/usr/bin/env python3
"""Install per-user launchers and settings. Never runs sudo or contacts hardware."""
import argparse
import json
import os
from pathlib import Path
import shutil
import tempfile

import camera_power as power

HERE = Path(__file__).resolve().parent
COMMANDS = ("camera_on", "camera_off", "camera_status")


def atomic_write(path, text, mode=0o600):
    fd, temporary = tempfile.mkstemp(prefix=".install-", dir=path.parent)
    try:
        with os.fdopen(fd, "w") as stream:
            stream.write(text)
        os.chmod(temporary, mode)
        os.replace(temporary, path)
    finally:
        if os.path.exists(temporary):
            os.unlink(temporary)


def check_dependencies():
    missing = [name for name in ("bash", "ip", "sudo", "readlink") if not shutil.which(name)]
    if not Path("/usr/bin/python3").is_file():
        missing.append("/usr/bin/python3")
    if missing:
        raise RuntimeError("Missing dependencies: " + ", ".join(missing) + ". See README.md.")


def install(args):
    if os.geteuid() == 0:
        raise RuntimeError("Run install.py as your normal desktop user, not with sudo.")
    check_dependencies()
    interface, local_ip = power.validate_network(args.interface, args.local_ip)
    home = Path.home()
    config = power.config_directory()
    credentials_path = config / "environment"
    settings_path = config / "settings.json"
    bin_path = home / ".local/bin"
    if credentials_path.is_symlink() or settings_path.is_symlink() or config.is_symlink():
        raise RuntimeError("Config/credential paths must not be symlinks; existing files were left unchanged.")
    source = args.credentials.expanduser() if args.credentials else credentials_path
    if not source.is_file():
        raise RuntimeError("Supply --credentials /path/to/private/flir-switch.env, obtained from the authorized lab team.")
    credential_text = source.read_text()
    values = power.environment_values(credential_text)
    if set(values) != {"FLIR_SWITCH_USER", "FLIR_SWITCH_PASSWORD"} or any(
            value.startswith("YOUR_SWITCH_") for value in values.values()):
        raise RuntimeError("Provide real switch username/password values, not the example placeholders.")
    if credentials_path.exists():
        if credentials_path.stat().st_uid != os.getuid():
            raise RuntimeError("Existing credential file is not owned by the current user.")
        if power.environment_values(credentials_path.read_text()) != values:
            raise RuntimeError("Different credentials are already installed; refusing to overwrite them. Rotate them explicitly.")
    conflicts = []
    if not (HERE / "camera_power.py").is_file():
        raise RuntimeError("Package is incomplete: camera_power.py")
    for command in COMMANDS:
        target = HERE / command
        if not target.is_file() or target.is_symlink():
            raise RuntimeError("Package is incomplete: " + command)
        link = bin_path / command
        if link.is_dir():
            raise RuntimeError("A directory occupies the command path: " + str(link))
        if (link.exists() or link.is_symlink()) and not (link.is_symlink() and link.resolve() == target):
            conflicts.append(link)
    if conflicts and not args.replace_existing:
        raise RuntimeError("Existing commands would be replaced. Rerun with --replace-existing to back them up first: "
                           + ", ".join(str(path) for path in conflicts))

    config.mkdir(parents=True, exist_ok=True, mode=0o700)
    config.chmod(0o700)
    bin_path.mkdir(parents=True, exist_ok=True)
    backup = None
    if conflicts or settings_path.exists():
        backup_root = config / "backups"
        backup_root.mkdir(exist_ok=True, mode=0o700)
        backup = Path(tempfile.mkdtemp(prefix="install-", dir=backup_root))
        for path in conflicts + ([settings_path] if settings_path.exists() else []):
            shutil.copy2(path, backup / path.name, follow_symlinks=False)
    if not credentials_path.exists():
        atomic_write(credentials_path, credential_text)
    credentials_path.chmod(0o600)
    atomic_write(settings_path, json.dumps({"interface": interface, "local_ip": local_ip}, indent=2) + "\n")
    for command in COMMANDS:
        target, link = HERE / command, bin_path / command
        target.chmod(0o755)
        if link.is_symlink() and link.resolve() == target:
            continue
        if link.exists() or link.is_symlink():
            link.unlink()
        link.symlink_to(target)
    print("Installed camera_on, camera_off, camera_status in " + str(bin_path))
    print(f"Saved wired interface {interface}; temporary management IP {local_ip}.")
    print("Private credentials are installed with mode 600; values are never printed.")
    if backup:
        print("Previous settings/launchers backed up in " + str(backup))
    print("Keep this package directory in place: the launchers link to it.")
    print('If needed, add the launchers to this shell: export PATH="$HOME/.local/bin:$PATH"')
    print("Next, in your own terminal: sudo -v && camera_status")
    print("No sudo, network configuration, SSH, or camera power operation was performed by this installer.")


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--interface", required=True, help="Wired NIC connected to the switch; inspect ip -br link.")
    parser.add_argument("--credentials", type=Path, help="Private env file; omit if credentials are already installed.")
    parser.add_argument("--local-ip", default=power.DEFAULT_LOCAL_IP, help="Unused temporary management address.")
    parser.add_argument("--replace-existing", action="store_true", help="Back up conflicting old launchers before replacing them.")
    args = parser.parse_args(argv)
    try:
        install(args)
    except (RuntimeError, ValueError, OSError) as exc:
        parser.exit(1, f"Installation failed: {exc}\n")


if __name__ == "__main__":
    main()
