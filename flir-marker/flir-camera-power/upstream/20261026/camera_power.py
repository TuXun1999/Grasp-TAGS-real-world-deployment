#!/usr/bin/env python3
"""Control camera PoE ports 1–4 together locally on RPM (or remotely through ssh rpm)."""
import argparse
import contextlib
import fcntl
import getpass
import hashlib
from html.parser import HTMLParser
import json
import os
from pathlib import Path
import shlex
import signal
import socket
import stat
import struct
import subprocess
import sys
import time
import urllib.parse
import urllib.request

RPM = "cs-u-rpm-dt-03"
REMOTE_SCRIPT = "/home/adam/repos/flir-apriltag/scripts/camera_power.py"
SWITCH = "10.0.0.2"
SWITCH_MAC = "1c:2a:a3:2f:42:bf"
LOCAL_IP = "10.0.0.20"
INTERFACE = "enp3s0"
CAMERAS = {port: "Camera PoE" for port in range(1, 5)}


def read_environment(path=None, owner_uid=None):
    """Load only our two variables, without executing shell code or overriding exports."""
    path = path or Path.home() / ".config/flir-camera-power/environment"
    owner_uid = os.getuid() if owner_uid is None else owner_uid
    try:
        fd = os.open(path, os.O_RDONLY | os.O_NOFOLLOW)
    except FileNotFoundError:
        return {}
    with os.fdopen(fd) as stream:
        info = os.fstat(stream.fileno())
        if not stat.S_ISREG(info.st_mode) or info.st_uid != owner_uid or info.st_mode & 0o077:
            raise RuntimeError("Camera credential file must be owned by the current user and have mode 600.")
        values = {}
        for line in stream:
            if not line.strip() or line.lstrip().startswith("#"):
                continue
            key, sep, value = line.strip().partition("=")
            if not sep or key not in ("FLIR_SWITCH_USER", "FLIR_SWITCH_PASSWORD"):
                raise RuntimeError("Invalid camera environment file entry (content withheld).")
            try:
                parts = shlex.split(value, comments=False)
            except ValueError:
                raise RuntimeError("Invalid quoting in camera environment file (content withheld).") from None
            if len(parts) != 1:
                raise RuntimeError("Invalid camera environment value (content withheld).")
            values[key] = parts[0]
    return values


def load_environment():
    """Load private defaults without overriding exported credentials."""
    for key, value in read_environment().items():
        os.environ.setdefault(key, value)


class Rows(HTMLParser):
    def __init__(self, html):
        super().__init__()
        self.rows, self.row, self.cell = [], None, None
        self.feed(html)

    def handle_starttag(self, tag, attrs):
        if tag == "tr":
            self.row = []
        elif tag in ("td", "th") and self.row is not None:
            self.cell = []

    def handle_data(self, data):
        if self.cell is not None:
            self.cell.append(data)

    def handle_endtag(self, tag):
        if tag in ("td", "th") and self.cell is not None:
            self.row.append(" ".join("".join(self.cell).split()))
            self.cell = None
        elif tag == "tr" and self.row is not None:
            self.rows.append(self.row)
            self.row, self.cell = None, None


def run(*args):
    return subprocess.run(args, check=True, text=True, capture_output=True).stdout


def arp(address, source="0.0.0.0"):
    """Three bounded probes; return responding MACs without logging packets."""
    mac = bytes.fromhex(Path(f"/sys/class/net/{INTERFACE}/address").read_text().strip().replace(":", ""))
    target = socket.inet_aton(address)
    packet = (b"\xff" * 6 + mac + b"\x08\x06" + struct.pack("!HHBBH", 1, 0x0800, 6, 4, 1)
              + mac + socket.inet_aton(source) + b"\0" * 6 + target)
    found = set()
    with socket.socket(socket.AF_PACKET, socket.SOCK_RAW, socket.htons(0x0806)) as sock:
        sock.bind((INTERFACE, 0))
        sock.settimeout(0.15)
        for _ in range(3):
            sock.send(packet)
            until = time.monotonic() + 0.5
            while time.monotonic() < until:
                try:
                    response = sock.recv(2048)
                except socket.timeout:
                    continue
                if len(response) < 42 or response[22:28] == mac:
                    continue
                if response[28:32] == target or (response[28:32] == b"\0" * 4 and response[38:42] == target):
                    found.add(":".join(f"{b:02x}" for b in response[22:28]))
    return found


@contextlib.contextmanager
def management_network():
    """Own only a temporary /32 address and host route; never replace existing state."""
    added_address = added_route = False
    try:
        addresses = json.loads(run("ip", "-j", "-4", "addr", "show"))
        existing = [(i["ifname"], a) for i in addresses for a in i.get("addr_info", [])
                    if a.get("local") == LOCAL_IP]
        if existing:
            if len(existing) != 1 or existing[0][0] != INTERFACE:
                raise RuntimeError("Management address exists with unexpected interface/prefix; refusing to alter it.")
        else:
            if arp(LOCAL_IP):
                raise RuntimeError("Temporary management address is in use; refusing to proceed.")
            run("ip", "addr", "add", LOCAL_IP + "/32", "dev", INTERFACE)
            added_address = True
        routes = json.loads(run("ip", "-j", "-4", "route", "show", "exact", SWITCH + "/32"))
        if routes:
            if len(routes) != 1 or routes[0].get("dev") != INTERFACE or routes[0].get("prefsrc") != LOCAL_IP or routes[0].get("gateway"):
                raise RuntimeError("Existing switch host route differs from expected route; refusing to replace it.")
        else:
            current = json.loads(run("ip", "-j", "route", "get", SWITCH))[0]
            if current.get("dev") != INTERFACE or current.get("prefsrc") != LOCAL_IP or current.get("gateway"):
                run("ip", "route", "add", SWITCH + "/32", "dev", INTERFACE, "src", LOCAL_IP)
                added_route = True
        route = json.loads(run("ip", "-j", "route", "get", SWITCH))[0]
        if route.get("dev") != INTERFACE or route.get("prefsrc") != LOCAL_IP or route.get("gateway"):
            raise RuntimeError("Management traffic does not use the expected direct Ethernet path.")
        if arp(SWITCH, LOCAL_IP) != {SWITCH_MAC}:
            raise RuntimeError("Switch MAC identity check failed; no power change made.")
        yield
    finally:
        errors = []
        for owned, command in (
            (added_route, ("ip", "route", "del", SWITCH + "/32", "dev", INTERFACE, "src", LOCAL_IP)),
            (added_address, ("ip", "addr", "del", LOCAL_IP + "/32", "dev", INTERFACE)),
        ):
            if owned:
                try:
                    run(*command)
                except subprocess.CalledProcessError:
                    errors.append(" ".join(command))
        if errors:
            raise RuntimeError("Temporary network cleanup failed; run: " + "; ".join(errors))


class Switch:
    def __init__(self, credentials):
        username, password = credentials["username"], credentials["password"]
        token = hashlib.md5((username + password).encode()).hexdigest()
        self.http = urllib.request.build_opener(urllib.request.ProxyHandler({}))
        self.http.addheaders = [("Cookie", "admin=" + token), ("User-Agent", "Mozilla/5.0"),
                                ("Referer", f"http://{SWITCH}/")]
        self.request("login.cgi", {"username": username, "password": password, "Response": token, "language": "EN"})
        info = self.request("info.cgi")
        if "PSW8-25MG" not in info or SWITCH_MAC not in info.lower() or "V200.1.10" not in info:
            raise RuntimeError("Login or switch model/MAC/firmware check failed; no power change made.")

    def request(self, page, data=None):
        body = urllib.parse.urlencode(data).encode() if data is not None else None
        with self.http.open(f"http://{SWITCH}/{page}", body, timeout=6) as response:
            return response.read(1024 * 1024).decode("utf-8", errors="replace")

    def status(self):
        html = self.request("pse_port.cgi")
        result = {}
        for row in Rows(html).rows:
            if len(row) == 7 and row[0].startswith("Port "):
                port = int(row[0][5:])
                result[port] = {"enabled": row[1], "power": row[2], "watts": row[4]}
        if set(result) != set(range(1, 9)) or any(r["enabled"] not in ("On", "Off") or r["power"] not in ("On", "Off") for r in result.values()):
            raise RuntimeError("Unexpected PoE status format; refusing to guess.")
        if 'name="cmd" value="poe"' not in html or 'name="state"' not in html:
            raise RuntimeError("PoE form changed; refusing to submit.")
        return result


def local(action, dry_run, credentials, require_rpm=True, timer=None, timeout=None):
    if (require_rpm and socket.gethostname().split(".")[0] != RPM) or os.geteuid() != 0:
        raise RuntimeError("Local helper requires RPM and sudo; use the ordinary command from X1.")
    with open("/run/lock/flir-camera-power.lock", "a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError("Another camera power command is active.") from None
        if require_rpm:
            import camera_schedule
            camera_schedule.command(action, dry_run, credentials, timer, timeout)
        else:
            with management_network():
                switch = Switch(credentials)
                apply_power(switch, action, dry_run)


def apply_power(switch, action, dry_run=False):
    before = current = switch.status()
    wanted = "On" if action == "on" else "Off"
    change = action != "status" and any(before[p]["enabled"] != wanted for p in CAMERAS)
    if change and not dry_run:
        # Exact form fields observed in firmware V200.1.10; zero-based port names.
        try:
            switch.request("pse_port.cgi", {"cmd": "poe", "state": "1" if action == "on" else "0", **{f"port{port - 1}": "on" for port in CAMERAS}})
        except Exception:
            raise RuntimeError("PoE request outcome uncertain. Do not retry blindly; run camera status.") from None
    if action != "status" and not dry_run:
        deadline = time.monotonic() + 35
        while True:
            current = switch.status()
            if any(current[p]["enabled"] != before[p]["enabled"] for p in before if p not in CAMERAS):
                raise RuntimeError("An unrelated port state changed; inspect switch. No automatic rollback attempted.")
            # An enabled empty port draws no power; off must also stop delivery.
            if all(current[p]["enabled"] == wanted and
                   (action == "on" or current[p]["power"] == "Off") for p in CAMERAS):
                break
            if time.monotonic() >= deadline:
                raise RuntimeError("Desired state/power not confirmed within 35s. Inspect connections; no automatic retry.")
            time.sleep(1)
    if dry_run:
        print(f"DRY RUN: requested action={action}, ports={','.join(map(str, CAMERAS))}; no power change sent.")
    for port, camera in CAMERAS.items():
        state = current[port]
        print(f"Port {port}: {camera}; PoE enabled={state['enabled']}, power={state['power']}, watts={state['watts']}")
    if action != "status" and not dry_run and not change:
        print("Already in requested administrative state; no power request sent.")
    print("Configuration was not saved to startup; reboot persistence is not assumed.")


def main():
    import camera_schedule
    parser = argparse.ArgumentParser(prog="camera", description=__doc__)
    parser.add_argument("action", choices=("on", "off", "status", "cancel"))
    parser.add_argument("--timer", type=camera_schedule.duration, metavar="DURATION",
                        help="power off after this duration regardless of activity (e.g. 30m, 2h, 90s)")
    parser.add_argument("--timeout", type=camera_schedule.duration, metavar="DURATION",
                        help="power off after this much camera inactivity (e.g. 10m); traffic from any host counts")
    parser.add_argument("--dry-run", action="store_true", help="authenticate and inspect, without changing PoE")
    parser.add_argument("--status", action="store_true", help="show status instead of changing PoE")
    parser.add_argument("--local", action="store_true", help=argparse.SUPPRESS)
    parser.add_argument("--credentials-stdin", action="store_true", help=argparse.SUPPRESS)
    args = parser.parse_args()
    action = "status" if args.status else args.action
    if (args.timer is not None or args.timeout is not None) and action != "on":
        parser.error("--timer and --timeout require camera on (without --status)")
    if args.credentials_stdin:
        credentials = json.loads(sys.stdin.read(16384))
    elif action == "cancel":
        credentials = {}
    else:
        load_environment()
        credentials = {"username": os.environ.get("FLIR_SWITCH_USER", "admin"),
                       "password": os.environ.get("FLIR_SWITCH_PASSWORD") or getpass.getpass("Switch password: ")}
    if args.local:
        local(action, args.dry_run, credentials, timer=args.timer, timeout=args.timeout)
        return 0
    command = ["sudo", "-n", "python3", REMOTE_SCRIPT, action, "--local", "--credentials-stdin"]
    if args.dry_run:
        command.append("--dry-run")
    for flag, value in (("--timer", args.timer), ("--timeout", args.timeout)):
        if value is not None:
            command.extend((flag, str(value)))
    if socket.gethostname().split(".")[0] != RPM:
        command = ["ssh", "-T", "-o", "BatchMode=yes", "-o", "ConnectTimeout=8", "rpm"] + command
    child_env = os.environ.copy()
    child_env.pop("FLIR_SWITCH_PASSWORD", None)
    child_env.pop("FLIR_SWITCH_USER", None)
    return subprocess.run(command, input=json.dumps(credentials), text=True, env=child_env).returncode


if __name__ == "__main__":
    def interrupted(signum, frame):
        raise KeyboardInterrupt
    signal.signal(signal.SIGTERM, interrupted)
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        print("Interrupted; a submitted power change may already have taken effect. Check status.", file=sys.stderr)
        sys.exit(130)
    except Exception as exc:
        # Deliberately avoid dumping HTTP bodies, cookies, credentials or subprocess input.
        print(f"Camera power command failed ({type(exc).__name__}): {exc}", file=sys.stderr)
        sys.exit(1)
