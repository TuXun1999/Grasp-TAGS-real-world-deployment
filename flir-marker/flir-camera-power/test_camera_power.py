"""Hardware-free CLI, installer, release and network-cleanup regression tests."""
import contextlib
import io
import json
import os
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, mock_open, patch
import zipfile

import camera_power as power
import install
import make_release

FAKE_ENV = "FLIR_SWITCH_USER='test-user'\nFLIR_SWITCH_PASSWORD='test-password'\n"


class Sandbox(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory(prefix="flir-power-test-")
        self.addCleanup(temporary.cleanup)
        self.home = Path(temporary.name)
        for patcher in (
            patch.object(Path, "home", return_value=self.home),
            patch.dict(os.environ, {"FLIR_SWITCH_USER": "", "FLIR_SWITCH_PASSWORD": "",
                                    "FLIR_SWITCH_INTERFACE": "", "FLIR_SWITCH_LOCAL_IP": ""}),
        ):
            patcher.start()
            self.addCleanup(patcher.stop)
        for name in ("FLIR_SWITCH_USER", "FLIR_SWITCH_PASSWORD", "FLIR_SWITCH_INTERFACE", "FLIR_SWITCH_LOCAL_IP"):
            os.environ.pop(name, None)
        self.config = self.home / ".config/flir-camera-power"

    def credentials(self):
        self.config.mkdir(parents=True, exist_ok=True)
        path = self.config / "environment"
        path.write_text(FAKE_ENV)
        path.chmod(0o600)
        return path


class CredentialAndConfigurationTests(Sandbox):
    def test_credentials_are_data_not_executed_shell(self):
        values = power.environment_values("FLIR_SWITCH_PASSWORD='$(not-a-command)'\n")
        self.assertEqual(values["FLIR_SWITCH_PASSWORD"], "$(not-a-command)")

    def test_unknown_duplicate_or_badly_quoted_keys_are_rejected(self):
        for text in ("OTHER=value", "FLIR_SWITCH_USER=a\nFLIR_SWITCH_USER=b", "FLIR_SWITCH_PASSWORD='bad"):
            with self.subTest(text=text), self.assertRaises(RuntimeError):
                power.environment_values(text)

    def test_private_file_loads_and_exported_values_win(self):
        self.credentials()
        os.environ["FLIR_SWITCH_USER"] = "already-exported"
        power.load_environment()
        self.assertEqual(os.environ["FLIR_SWITCH_USER"], "already-exported")
        self.assertEqual(os.environ["FLIR_SWITCH_PASSWORD"], "test-password")

    def test_insecure_credential_file_is_rejected(self):
        self.credentials().chmod(0o644)
        with self.assertRaisesRegex(RuntimeError, "mode 600"):
            power.load_environment()

    def test_symlinked_credential_file_is_rejected(self):
        path = self.credentials()
        target = self.home / "private-original"
        path.rename(target)
        path.symlink_to(target)
        with self.assertRaises(OSError):
            power.load_environment()

    def test_settings_reject_unknown_fields(self):
        self.config.mkdir(parents=True)
        (self.config / "settings.json").write_text('{"interface": "wired0", "unexpected": true}')
        with self.assertRaises(RuntimeError):
            power.load_settings()

    def test_management_address_cannot_be_switch_camera_network_broadcast_or_old_subnet(self):
        for address in ("10.0.0.2", "10.0.0.51", "10.0.0.52", "10.0.0.0", "10.0.255.255", "192.168.2.249"):
            with self.subTest(address=address), patch.object(Path, "is_dir", return_value=True), \
                    patch.object(Path, "exists", return_value=False), self.assertRaises(ValueError):
                power.validate_network("wired0", address)

    def test_loopback_is_not_a_wired_interface(self):
        with self.assertRaises(ValueError):
            power.validate_network("lo", "10.0.0.249")

    def test_updated_hardware_scope_and_unused_addresses(self):
        self.assertEqual(power.SWITCH, "10.0.0.2")
        self.assertEqual(power.DEFAULT_LOCAL_IP, "10.0.0.249")
        self.assertEqual(set(power.CAMERAS), {1, 2, 3, 4})
        with patch.object(Path, "is_dir", return_value=True), patch.object(Path, "exists", return_value=False):
            for address in ("10.0.0.249", "10.0.1.249"):
                self.assertEqual(power.validate_network("wired0", address), ("wired0", address))


class CommandTests(Sandbox):
    def setUp(self):
        super().setUp()
        self.credentials()
        for patcher in (
            patch.object(power.os, "geteuid", return_value=1000),
            patch.object(power, "validate_network", side_effect=lambda interface, address: (interface, address)),
            patch.object(power.subprocess, "run", return_value=SimpleNamespace(returncode=0)),
        ):
            result = patcher.start()
            self.addCleanup(patcher.stop)
            if patcher.attribute == "run":
                self.launch = result

    def test_all_actions_use_only_local_sudo_and_stdin_credentials(self):
        for action in ("status", "on", "off"):
            with self.subTest(action=action):
                self.assertEqual(power.main([action, "--interface", "wired0"]), 0)
                command = self.launch.call_args.args[0]
                self.assertEqual(command[:3], ["sudo", "-n", "/usr/bin/python3"])
                self.assertEqual(command[4], action)
                self.assertNotIn("ssh", command)
                self.assertNotIn("test-password", command)
                self.assertIn("--credentials-stdin", command)
                self.assertEqual(json.loads(self.launch.call_args.kwargs["input"])["password"], "test-password")
                self.assertNotIn("FLIR_SWITCH_PASSWORD", self.launch.call_args.kwargs["env"])

    def test_cli_overrides_environment_and_saved_settings(self):
        (self.config / "settings.json").write_text('{"interface": "saved0", "local_ip": "10.0.0.247"}')
        os.environ["FLIR_SWITCH_INTERFACE"] = "exported0"
        os.environ["FLIR_SWITCH_LOCAL_IP"] = "10.0.0.248"
        power.main(["status", "--interface", "cli0", "--local-ip", "10.0.0.246"])
        self.assertEqual((power.INTERFACE, power.LOCAL_IP), ("cli0", "10.0.0.246"))
        power.main(["status"])
        self.assertEqual((power.INTERFACE, power.LOCAL_IP), ("exported0", "10.0.0.248"))
        os.environ["FLIR_SWITCH_INTERFACE"] = os.environ["FLIR_SWITCH_LOCAL_IP"] = ""
        power.main(["status"])
        self.assertEqual((power.INTERFACE, power.LOCAL_IP), ("saved0", "10.0.0.247"))

    def test_default_management_ip_uses_new_subnet_without_saved_settings(self):
        power.main(["status", "--interface", "wired0"])
        self.assertEqual(power.LOCAL_IP, "10.0.0.249")

    def test_dry_run_and_legacy_status_are_preserved(self):
        power.main(["on", "--interface", "wired0", "--dry-run"])
        self.assertIn("--dry-run", self.launch.call_args.args[0])
        power.main(["off", "--interface", "wired0", "--status"])
        self.assertEqual(self.launch.call_args.args[0][4], "status")

    def test_elevated_entry_point_does_not_read_root_credentials_or_launch_sudo(self):
        credentials = {"username": "test-user", "password": "test-password"}
        with patch.object(power.os, "geteuid", return_value=0), \
                patch.object(power.sys, "stdin", io.StringIO(json.dumps(credentials))), \
                patch.object(power, "local") as local, patch.object(power, "load_environment") as load:
            power.main(["status", "--interface", "wired0", "--credentials-stdin"])
        local.assert_called_once_with("status", False, credentials)
        load.assert_not_called()
        self.launch.assert_not_called()

    def test_outer_command_rejects_running_whole_program_as_root(self):
        with patch.object(power.os, "geteuid", return_value=0), self.assertRaisesRegex(RuntimeError, "normal user"):
            power.main(["status", "--interface", "wired0"])
        self.launch.assert_not_called()

    def test_nonroot_cannot_invoke_internal_entrypoint(self):
        with self.assertRaisesRegex(RuntimeError, "requires sudo"):
            power.main(["status", "--interface", "wired0", "--credentials-stdin"])
        self.launch.assert_not_called()

    def test_malformed_elevated_credentials_do_not_reach_switch_helper(self):
        with patch.object(power.os, "geteuid", return_value=0), \
                patch.object(power.sys, "stdin", io.StringIO('{"username": "test-user"}')), \
                patch.object(power, "local") as local:
            with self.assertRaisesRegex(RuntimeError, "Invalid credential input"):
                power.main(["status", "--interface", "wired0", "--credentials-stdin"])
        local.assert_not_called()
        self.launch.assert_not_called()


class NetworkAndPowerSafetyTests(unittest.TestCase):
    def setUp(self):
        self.interface, self.address = "wired0", "10.0.0.249"
        for patcher in (patch.object(power, "INTERFACE", self.interface), patch.object(power, "LOCAL_IP", self.address)):
            patcher.start()
            self.addCleanup(patcher.stop)

    def network_command(self, *args):
        if args[:5] == ("ip", "-j", "-4", "addr", "show"):
            return "[]"
        if args[:5] == ("ip", "-j", "-4", "route", "show"):
            return "[]"
        if args[:4] == ("ip", "-j", "route", "get"):
            return json.dumps([{"dev": self.interface, "prefsrc": self.address}])
        return ""

    def test_owned_network_additions_are_cleaned_on_exception(self):
        with patch.object(power, "run", side_effect=self.network_command) as run, \
                patch.object(power, "arp", side_effect=[set(), {power.SWITCH_MAC}]):
            with self.assertRaisesRegex(RuntimeError, "test failure"):
                with power.management_network():
                    raise RuntimeError("test failure")
        self.assertEqual(run.call_args_list[-2].args, ("ip", "route", "del", power.SWITCH + "/32", "dev", self.interface, "src", self.address))
        self.assertEqual(run.call_args_list[-1].args, ("ip", "addr", "del", self.address + "/32", "dev", self.interface))

    def test_wrong_switch_mac_aborts_and_cleans_temporary_network(self):
        with patch.object(power, "run", side_effect=self.network_command) as run, \
                patch.object(power, "arp", side_effect=[set(), {"00:11:22:33:44:55"}]):
            with self.assertRaisesRegex(RuntimeError, "MAC identity"):
                with power.management_network():
                    self.fail("A wrong switch must not be used")
        self.assertEqual(run.call_args_list[-1].args[:3], ("ip", "addr", "del"))

    def test_management_address_conflict_does_not_add_or_delete_network_state(self):
        with patch.object(power, "run", side_effect=self.network_command) as run, \
                patch.object(power, "arp", return_value={"00:11:22:33:44:55"}):
            with self.assertRaisesRegex(RuntimeError, "address is in use"):
                with power.management_network():
                    self.fail("Conflicting address must not be assigned")
        self.assertEqual(run.call_count, 1)

    def test_reused_network_state_is_not_removed(self):
        def existing(*args):
            if args[:5] == ("ip", "-j", "-4", "addr", "show"):
                return json.dumps([{"ifname": self.interface, "addr_info": [{"local": self.address, "prefixlen": 32}]}])
            return json.dumps([{"dev": self.interface, "prefsrc": self.address}])
        with patch.object(power, "run", side_effect=existing) as run, \
                patch.object(power, "arp", return_value={power.SWITCH_MAC}):
            with power.management_network():
                pass
        self.assertFalse(any("add" in call.args or "del" in call.args for call in run.call_args_list))

    def test_existing_conflicting_route_is_not_replaced(self):
        def conflict(*args):
            if args[:5] == ("ip", "-j", "-4", "route", "show"):
                return '[{"dev":"other0","prefsrc":"10.0.0.250"}]'
            return self.network_command(*args)
        with patch.object(power, "run", side_effect=conflict) as run, \
                patch.object(power, "arp", return_value=set()):
            with self.assertRaisesRegex(RuntimeError, "host route differs"):
                with power.management_network():
                    self.fail("Conflicting routes must not be replaced")
        self.assertFalse(any(call.args[:3] in (("ip", "route", "add"), ("ip", "route", "del")) for call in run.call_args_list))
        self.assertEqual(run.call_args_list[-1].args[:3], ("ip", "addr", "del"))

    def exercise_local(self, action, dry_run):
        before = {port: {"enabled": "On", "power": "On", "watts": "1"} for port in range(1, 9)}
        after = {port: dict(state) for port, state in before.items()}
        for port in power.CAMERAS:
            after[port] = {"enabled": "Off", "power": "Off", "watts": "0"}
        switch = Mock()
        switch.status.side_effect = [before, after]
        with patch.object(power.os, "geteuid", return_value=0), patch("builtins.open", mock_open()), \
                patch.object(power.fcntl, "flock"), patch.object(power, "management_network", return_value=contextlib.nullcontext()), \
                patch.object(power, "Switch", return_value=switch), contextlib.redirect_stdout(io.StringIO()):
            power.local(action, dry_run, {"username": "test-user", "password": "test-password"})
        return switch

    def test_status_never_submits_a_power_request(self):
        self.exercise_local("status", False).request.assert_not_called()

    def test_dry_run_never_submits_a_power_request(self):
        self.exercise_local("off", True).request.assert_not_called()

    def test_power_change_selects_only_new_designated_ports_1_through_4(self):
        switch = self.exercise_local("off", False)
        switch.request.assert_called_once_with("pse_port.cgi", {"cmd": "poe", "state": "0",
                                                               "port0": "on", "port1": "on", "port2": "on", "port3": "on"})
        self.assertEqual(set(power.CAMERAS), {1, 2, 3, 4})

    def exercise_states(self, action, states):
        switch = Mock();switch.status.side_effect = states
        with patch.object(power.os, "geteuid", return_value=0), patch("builtins.open", mock_open()), \
                patch.object(power.fcntl, "flock"), patch.object(power, "management_network", return_value=contextlib.nullcontext()), \
                patch.object(power, "Switch", return_value=switch), patch.object(power.time, "sleep") as sleep, \
                contextlib.redirect_stdout(io.StringIO()):
            power.local(action, False, {"username": "test-user", "password": "test-password"})
        return switch, sleep

    def test_power_on_accepts_empty_enabled_ports_without_requiring_delivered_power(self):
        before = {p: {"enabled": "Off", "power": "Off", "watts": "0"} for p in range(1, 9)}
        after = {p: dict(state) for p, state in before.items()}
        for p in power.CAMERAS:after[p]["enabled"] = "On"
        after[1].update(power="On", watts="2")  # Remaining enabled ports can be empty.
        switch, sleep = self.exercise_states("on", [before, after])
        switch.request.assert_called_once_with("pse_port.cgi", {"cmd": "poe", "state": "1",
                                                               "port0": "on", "port1": "on", "port2": "on", "port3": "on"})
        sleep.assert_not_called()

    def test_repeated_on_with_empty_enabled_ports_does_not_send_another_request(self):
        current = {p: {"enabled": "On", "power": "Off", "watts": "0"} for p in range(1, 9)}
        switch, _ = self.exercise_states("on", [current, current])
        switch.request.assert_not_called()

    def test_power_off_still_waits_for_delivered_power_to_stop(self):
        before = {p: {"enabled": "On", "power": "On", "watts": "2"} for p in range(1, 9)}
        pending = {p: dict(state) for p, state in before.items()}
        after = {p: dict(state) for p, state in before.items()}
        for p in power.CAMERAS:
            pending[p]["enabled"] = "Off"
            after[p].update(enabled="Off", power="Off", watts="0")
        switch, sleep = self.exercise_states("off", [before, pending, after])
        self.assertEqual(switch.status.call_count, 3);sleep.assert_called_once_with(1)

    def test_unrelated_port_changes_still_raise_without_automatic_retry(self):
        before = {p: {"enabled": "On", "power": "On", "watts": "2"} for p in range(1, 9)}
        after = {p: {"enabled": "Off", "power": "Off", "watts": "0"} for p in range(1, 9)}
        with self.assertRaisesRegex(RuntimeError, "unrelated port"):
            self.exercise_states("off", [before, after])


class InstallerTests(Sandbox):
    def setUp(self):
        super().setUp()
        self.package = self.home / "package"
        self.package.mkdir()
        for name in (*install.COMMANDS, "camera_power.py"):
            (self.package / name).write_text("# Offline installation fixture; never execute.\n")
        self.source = self.home / "private.env"
        self.source.write_text(FAKE_ENV)
        self.args = SimpleNamespace(interface="wired0", local_ip="10.0.0.249",
                                    credentials=self.source, replace_existing=False)
        for patcher in (
            patch.object(install, "HERE", self.package),
            patch.object(install, "check_dependencies"),
            patch.object(power, "validate_network", side_effect=lambda interface, address: (interface, address)),
            patch.object(os, "geteuid", return_value=1000),
            patch.object(power.subprocess, "run", side_effect=AssertionError("Installer must not launch processes")),
        ):
            patcher.start()
            self.addCleanup(patcher.stop)

    def run_install(self):
        with contextlib.redirect_stdout(io.StringIO()):
            install.install(self.args)

    def test_new_user_install_creates_private_credentials_config_and_launchers(self):
        self.run_install()
        for name in install.COMMANDS:
            self.assertEqual((self.home / ".local/bin" / name).resolve(), self.package / name)
        self.assertEqual((self.config / "environment").stat().st_mode & 0o777, 0o600)
        self.assertEqual(self.config.stat().st_mode & 0o777, 0o700)
        self.assertEqual(json.loads((self.config / "settings.json").read_text())["interface"], "wired0")

    def test_existing_command_is_not_overwritten_without_explicit_option(self):
        command = self.home / ".local/bin/camera_on"
        command.parent.mkdir(parents=True)
        command.write_text("existing unrelated command")
        with self.assertRaisesRegex(RuntimeError, "replace-existing"):
            self.run_install()
        self.assertEqual(command.read_text(), "existing unrelated command")
        self.assertFalse(self.config.exists())

    def test_explicit_replacement_backs_up_old_command(self):
        command = self.home / ".local/bin/camera_on"
        command.parent.mkdir(parents=True)
        command.write_text("old launcher")
        self.args.replace_existing = True
        self.run_install()
        backups = list((self.config / "backups").glob("*/camera_on"))
        self.assertEqual(len(backups), 1)
        self.assertEqual(backups[0].read_text(), "old launcher")
        self.assertTrue(command.is_symlink())

    def test_reinstall_reuses_credentials_and_launchers(self):
        self.run_install()
        self.args.credentials = None
        self.run_install()
        self.assertEqual((self.config / "environment").read_text(), FAKE_ENV)
        self.assertEqual(len(list((self.config / "backups").glob("*/settings.json"))), 1)

    def test_different_credentials_are_not_overwritten(self):
        self.run_install()
        self.source.write_text(FAKE_ENV.replace("test-password", "different-password"))
        with self.assertRaisesRegex(RuntimeError, "Different credentials"):
            self.run_install()
        self.assertEqual((self.config / "environment").read_text(), FAKE_ENV)

    def test_placeholder_credentials_are_not_accepted(self):
        self.source.write_text("FLIR_SWITCH_USER=YOUR_SWITCH_USERNAME\nFLIR_SWITCH_PASSWORD=YOUR_SWITCH_PASSWORD\n")
        with self.assertRaisesRegex(RuntimeError, "placeholders"):
            self.run_install()

    def test_installation_as_root_is_rejected(self):
        with patch.object(os, "geteuid", return_value=0), self.assertRaisesRegex(RuntimeError, "normal desktop user"):
            self.run_install()
        self.assertFalse(self.config.exists())


class ReleaseTests(Sandbox):
    def test_archive_contains_only_allowlisted_public_files(self):
        output = self.home / "public.zip"
        make_release.build_release(output)
        with zipfile.ZipFile(output) as archive:
            expected = {"flir-camera-power/" + name for name in make_release.PUBLIC_FILES}
            self.assertEqual(set(archive.namelist()), expected)
            self.assertNotIn("flir-camera-power/flir-switch.env", archive.namelist())
            self.assertFalse(any(name.endswith("setup.bash") for name in archive.namelist()))

    def test_existing_archive_is_not_overwritten(self):
        output = self.home / "public.zip"
        output.write_bytes(b"existing user data")
        with self.assertRaises(FileExistsError):
            make_release.build_release(output)
        self.assertEqual(output.read_bytes(), b"existing user data")


if __name__ == "__main__":
    unittest.main()
