"""Third-camera frame matching, preview calibration and robot-goal conversion."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import redirect_stdout
from copy import deepcopy
import io
import json
from pathlib import Path
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch
from urllib.error import HTTPError, URLError

import cv2
import numpy as np

import goal_snapshot as goals
import high_level_policy_spot as runner
import third_camera as third
import test_goal_snapshot as fixtures


class ConnectionErrorTests(unittest.TestCase):
    def test_missing_tunnel_identifies_its_address_and_upstream_dependency(self):
        with patch.object(third, "urlopen", side_effect=URLError(ConnectionRefusedError(111, "Connection refused"))):
            with self.assertRaises(RuntimeError) as caught:
                third.get_json("http://127.0.0.1:8791/calibration")
        message = str(caught.exception)
        self.assertIn("127.0.0.1:8791/calibration", message)
        self.assertIn("SSH forwarding terminal", message)
        self.assertIn("10.0.0.20:8790", message)
        self.assertIn("does not start", message)

    def test_broken_forward_is_also_reported_as_a_camera_connection_failure(self):
        from http.client import RemoteDisconnected
        with patch.object(third, "urlopen", side_effect=RemoteDisconnected("Remote end closed connection")):
            with self.assertRaisesRegex(RuntimeError, "forwarded destination"):
                third.get_json("http://127.0.0.1:8791/status")

    def test_missing_local_snapshot_service_points_to_viewer_instead_of_ssh(self):
        with patch.object(third, "urlopen", side_effect=URLError(ConnectionRefusedError())):
            with self.assertRaisesRegex(RuntimeError, "Start third_camera.py"):
                third.ThirdCameraSnapshotClient().check(third.ThirdCameraCalibration())

    def test_http_service_error_preserves_server_explanation(self):
        error = HTTPError("http://127.0.0.1:8792/snapshot", 503, "Unavailable", {},
                          io.BytesIO(b'{"error": "L515 snapshot timed out: missing tag"}'))
        with patch.object(third, "urlopen", side_effect=error):
            with self.assertRaisesRegex(RuntimeError, "HTTP 503: L515 snapshot timed out: missing tag"):
                third.get_bytes("http://127.0.0.1:8792/snapshot")

    def test_cli_exits_with_an_explanation_before_opening_a_viewer_or_server(self):
        stderr = io.StringIO()
        from contextlib import redirect_stderr
        with patch.object(third, "urlopen", side_effect=URLError(ConnectionRefusedError(111, "Connection refused"))), \
                patch.object(third, "make_server") as server, patch.object(third.cv2, "namedWindow") as window, \
                redirect_stderr(stderr):
            with self.assertRaises(SystemExit) as caught:
                third.main(["--upstream", "http://127.0.0.1:8791", "--check"])
        self.assertEqual(caught.exception.code, 1)
        self.assertIn("SSH forwarding terminal", stderr.getvalue())
        self.assertNotIn("Traceback", stderr.getvalue())
        server.assert_not_called()
        window.assert_not_called()


def sample_frame(calibration, frame_id=10):
    rv = np.array([2.9, .15, .2])
    tv = np.array([.1, .02, 2.5])
    corners = cv2.projectPoints(goals.tag_corners(.2), rv, tv, calibration.k, calibration.d)[0].reshape(4, 2)
    frame = third.PreviewFrame(("l515", "epoch", frame_id), frame_id,
                               np.full((540, 960, 3), 200, np.uint8),
                               [dict(tag_id=7, family="tag36h11", duplicate_id=False,
                                     size_m=.175, corners_px=corners.tolist())], time.monotonic(), 25.)
    expected = np.eye(4)
    expected[:3, :3], expected[:3, 3] = cv2.Rodrigues(rv)[0], tv
    return frame, expected


def camera_status(calibration, frame_id=10, **overrides):
    camera = dict(state="receiving", age_s=.01, frame_id=frame_id + 2, epoch="epoch",
                  preview_frame_key=["l515", "epoch", frame_id], preview_sequence=frame_id,
                  preview_roi=[0, 0, *calibration.size], calibration_id=calibration.camera["intrinsics_id"],
                  detection_hz=25., capture_fresh_hz=30., preview_tags=[])
    camera.update(overrides)
    return dict(state="running", phase="tracking", cameras={"l515": camera})


class ConfirmedTagTests(unittest.TestCase):
    def test_viewer_and_robot_default_to_the_confirmed_bundle_and_physical_sizes(self):
        self.assertEqual(third.DEFAULT_CALIBRATION.parent.name, "confirmed-tags-and-extrinsics")
        self.assertEqual(third.DEFAULT_CALIBRATION.name, "extrinsics-and-intrinsics.json")
        self.assertEqual(third.load_target_sizes(), {"1": .12, "2": .146, "7": .2})
        args = runner.build_parser().parse_args(["--high-level-policy", "unused.pt",
                                                "--camera-object-tag-id", "7", "--camera-robot-tag-id", "1"])
        self.assertEqual(args.third_camera_calibration, third.DEFAULT_CALIBRATION)

    def test_fleet_live_view_recovers_both_confirmed_tag_sizes_from_native_corners(self):
        calibration = third.ThirdCameraCalibration()
        frame, object_pose = sample_frame(calibration)
        robot_rv, robot_tv = np.array([2.8, -.1, .15]), np.array([.3, .1, 2.7])
        corners = cv2.projectPoints(goals.tag_corners(.12), robot_rv, robot_tv,
                                    calibration.k, calibration.d)[0].reshape(4, 2)
        # The upstream registry can still name the other prints. Our viewer must
        # solve from the native corners using the locally confirmed sizes.
        frame.tags.append(dict(tag_id=1, family="tag36h11", duplicate_id=False,
                               size_m=.110, corners_px=corners.tolist()))
        output = io.StringIO()
        with patch.object(third, "get_json", return_value=calibration.data), \
                patch.object(third.FleetL515, "fetch", return_value=frame), redirect_stdout(output):
            third.main(["--source", "fleet", "--check", "--upstream", "http://unused"])
        poses = {pose["tag_id"]: pose for pose in json.loads(output.getvalue())["camera_poses"]}
        self.assertEqual(poses[7]["tag_size_m"], .2)
        self.assertEqual(poses[1]["tag_size_m"], .12)
        np.testing.assert_allclose(poses[7]["tvec_m"], object_pose[:3, 3], atol=1e-7)
        np.testing.assert_allclose(poses[1]["tvec_m"], robot_tv, atol=1e-7)

    def test_target_registry_override_rejects_invalid_physical_scales(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/"targets.json"
            for size in (0., -.2, float("nan"), float("inf")):
                path.write_text(json.dumps({"tags": {"7": {"size_m": size}}}))
                with self.assertRaisesRegex(ValueError, "physical size"):
                    third.load_target_sizes(path)


class CalibrationTests(unittest.TestCase):
    def setUp(self):
        self.calibration = third.ThirdCameraCalibration()

    def test_provided_reference_is_12mp_and_both_main_choices_have_correct_transform_direction(self):
        calibration = self.calibration
        self.assertEqual(calibration.data["reference"], "flir-12mp")
        third_in_reference = np.asarray(calibration.camera["T_reference_camera"])
        point = np.array([.1, .2, 2., 1.])
        for serial, role in third.MAIN_ROLES.items():
            main_in_reference = np.asarray(calibration.data["cameras"][role]["T_reference_camera"])
            converted = calibration.main_from_third(serial)
            np.testing.assert_allclose(main_in_reference @ converted @ point, third_in_reference @ point, atol=1e-12)
            np.testing.assert_allclose(converted[:3, :3].T @ converted[:3, :3], np.eye(3), atol=1e-12)
        np.testing.assert_array_equal(calibration.main_from_third("21440326"), third_in_reference)

    def test_active_calibration_changes_are_rejected(self):
        self.calibration.validate_live(self.calibration.data)
        for change in (lambda d: d.update(id="different"),
                       lambda d: d["cameras"]["l515"]["intrinsics"]["K"][0].__setitem__(0, 1.),
                       lambda d: d["cameras"]["flir-5mp"]["T_reference_camera"][0].__setitem__(3, 0.)):
            data = deepcopy(self.calibration.data)
            change(data)
            with self.assertRaises(ValueError): self.calibration.validate_live(data)

    def snapshot(self):
        frame, _ = sample_frame(self.calibration)
        fleet = third.FleetL515("http://unused", self.calibration)
        return goals.GoalSnapshot.from_wire(fleet.snapshot_payload(frame, 7, .2))

    def test_scaled_preview_preserves_metric_pose_without_upsampling_pixels(self):
        snapshot = self.snapshot()
        frame, expected = sample_frame(self.calibration)
        self.assertEqual(snapshot.image.shape, (540, 960, 3))
        np.testing.assert_allclose(snapshot.k, np.diag([.5, .5, 1.]) @ self.calibration.k)
        np.testing.assert_allclose(snapshot.camera_T_object, expected, atol=1e-7)
        np.testing.assert_allclose(snapshot.corners, np.asarray(frame.tags[0]["corners_px"]) * .5)
        geometry = goals.GoalGeometry(snapshot, allow_positive=True)
        pixel = geometry.project([[0., 0., 0.]], -.1)[0]
        self.assertAlmostEqual(geometry.mouse_x(pixel), -.1, places=9)

    def test_actual_tag_size_overrides_the_upstream_registry_scale(self):
        frame, _ = sample_frame(self.calibration)
        fleet = third.FleetL515("http://unused", self.calibration)
        large, small = fleet.pose(frame, 7, .2), fleet.pose(frame, 7, .175)
        np.testing.assert_allclose(np.asarray(large["tvec_m"]), np.asarray(small["tvec_m"]) * (.2 / .175), atol=1e-7)

    def test_saved_goal_converts_third_to_main_and_then_current_world(self):
        snapshot = self.calibration.attach_main_frame(self.snapshot(), "19476401", "camera_optical")
        selected = goals.SelectedGoal((-.3, 0., 0.), snapshot)
        expected = self.calibration.main_from_third("19476401") @ selected.camera_T_goal
        np.testing.assert_allclose(selected.main_camera_T_goal, expected)
        current = expected.copy()
        current[:3, 3] += [.1, -.04, 0.]
        env, _ = fixtures.WorldAndRunnerTests().environment(current)
        goal = env.set_camera_goal(selected.main_camera_T_goal)
        relative = np.linalg.inv(current) @ expected
        np.testing.assert_allclose(goal[:2], relative[:2, 3], atol=1e-7)
        np.testing.assert_allclose(env.camera_T_goal, expected)
        with tempfile.TemporaryDirectory() as tmp:
            snapshot.save(tmp)
            path = selected.save_cycle(1, camera_T_world=current, goal_pose_world=goal)
            data = json.loads(path.read_text())
            np.testing.assert_allclose(data["camera_T_target"], expected)
            np.testing.assert_allclose(data["snapshot_camera_T_target"], selected.camera_T_goal)
            np.testing.assert_allclose(data["world_T_goal"], relative)
            reloaded = goals.GoalSnapshot.load(snapshot.path)
            np.testing.assert_allclose(reloaded.main_T_camera, snapshot.main_T_camera)

    def test_snapshot_bridge_rejects_wrong_image_calibration_or_camera_identity(self):
        snapshot = self.snapshot()
        snapshot.metadata["calibration"]["K"][0][0] += 10.
        with self.assertRaisesRegex(ValueError, "image calibration"):
            self.calibration.attach_main_frame(snapshot, "19476401", "camera_optical")
        snapshot = self.snapshot()
        snapshot.metadata["camera_id"] = "other"
        with self.assertRaisesRegex(ValueError, "identity"):
            self.calibration.attach_main_frame(snapshot, "19476401", "camera_optical")


class FramePairingTests(unittest.TestCase):
    def setUp(self):
        self.calibration = third.ThirdCameraCalibration()
        self.fleet = third.FleetL515("http://unused", self.calibration)
        self.frame, _ = sample_frame(self.calibration)
        self.jpeg = cv2.imencode(".jpg", self.frame.image)[1].tobytes()

    def test_preview_pixels_use_the_matching_frames_native_corners(self):
        status = camera_status(self.calibration, preview_tags=self.frame.tags)
        with patch.object(third, "get_json", side_effect=[status, status]), \
                patch.object(third, "get_bytes", return_value=self.jpeg):
            frame = self.fleet.fetch()
        self.assertEqual(frame.key, self.frame.key)
        self.assertEqual(frame.tags, self.frame.tags)
        self.assertEqual(frame.image.shape, (540, 960, 3))

    def test_changing_preview_is_never_overlaid_or_captured_as_the_wrong_frame(self):
        before, after = camera_status(self.calibration, 10), camera_status(self.calibration, 11)
        with patch.object(third, "get_json", side_effect=[before, after] * 3), \
                patch.object(third, "get_bytes", return_value=self.jpeg):
            with self.assertRaisesRegex(RuntimeError, "changed during transfer"):
                self.fleet.fetch()

    def test_stale_recorded_wrong_profile_and_wrong_roi_are_rejected(self):
        for changes in (dict(age_s=4.), dict(state="recorded"), dict(recorded_review=True),
                        dict(frame_id=100), dict(calibration_id="other"), dict(preview_roi=[1, 0, 1919, 1080])):
            status = camera_status(self.calibration)
            status["cameras"]["l515"].update(changes)
            with patch.object(third, "get_json", return_value=status):
                with self.assertRaises(RuntimeError): self.fleet.status()

    def test_duplicate_tags_and_invalid_tag_size_do_not_make_goal_snapshots(self):
        self.frame.tags *= 2
        with self.assertRaisesRegex(RuntimeError, "duplicate"):
            self.fleet.snapshot_payload(self.frame, 7, .2)
        self.frame.tags = self.frame.tags[:1]
        with self.assertRaises(ValueError): self.fleet.snapshot_payload(self.frame, 7, float("nan"))


class RequestTimingTests(unittest.TestCase):
    def test_request_waits_for_a_newer_frame_not_cached_or_baseline_pixels(self):
        calibration = third.ThirdCameraCalibration()
        fleet = Mock(calibration=calibration, timeout=1., url="http://unused", max_age_s=1.5)
        baseline_seen = threading.Event()
        def status():
            baseline_seen.set()
            return {"preview_frame_key": ["l515", "epoch", 20]}
        fleet.status.side_effect = status
        fleet.snapshot_payload.return_value = "new snapshot"
        source = third.LiveSource(fleet)
        source.latest, _ = sample_frame(calibration, 19)
        source.error = None
        with patch.object(third, "get_json", return_value=calibration.data), ThreadPoolExecutor(max_workers=1) as executor:
            pending = executor.submit(source.snapshot, 7, .2, 2.)
            self.assertTrue(baseline_seen.wait(1.))
            self.assertFalse(pending.done())
            with source.condition:
                source.latest, _ = sample_frame(calibration, 20)
                source.condition.notify_all()
            time.sleep(.02)
            self.assertFalse(pending.done())
            with source.condition:
                source.latest, _ = sample_frame(calibration, 21)
                source.condition.notify_all()
            self.assertEqual(pending.result(timeout=1.), "new snapshot")
        self.assertEqual(fleet.snapshot_payload.call_args.args[0].key[2], 21)

    def test_a_cached_newer_id_with_pre_request_receipt_is_not_retimestamped(self):
        calibration = third.ThirdCameraCalibration()
        fleet = Mock(calibration=calibration, timeout=1., url="http://unused", max_age_s=1.5)
        fleet.status.return_value = {"preview_frame_key": ["l515", "epoch", 20]}
        source = third.LiveSource(fleet)
        source.latest, _ = sample_frame(calibration, 21)
        source.latest.received -= .2
        source.error = None
        with patch.object(third, "get_json", return_value=calibration.data):
            with self.assertRaisesRegex(RuntimeError, "timed out"): source.snapshot(7, .2, .02)
        fleet.snapshot_payload.assert_not_called()


class RunnerThirdCameraTests(unittest.TestCase):
    def test_third_camera_is_default(self):
        args = runner.build_parser().parse_args(["--high-level-policy", "unused.pt", "--camera-object-tag-id", "7",
                                                "--camera-robot-tag-id", "9"])
        self.assertEqual(args.goal_camera, "third")

    def test_loader_calls_third_camera_with_live_tag_size_and_never_requests_flir_snapshot(self):
        calibration = third.ThirdCameraCalibration()
        frame, _ = sample_frame(calibration)
        snapshot = goals.GoalSnapshot.from_wire(third.FleetL515("http://unused", calibration).snapshot_payload(frame, 7, .2))
        helper = fixtures.WorldAndRunnerTests()
        _, reader = helper.environment(np.eye(4))
        reader.main_camera_id, reader.camera_frame = "19476401", "camera_optical"
        with tempfile.TemporaryDirectory() as tmp:
            args = helper.args("--goal-camera", "third", "--goal-snapshot-dir", tmp)
            with patch.object(third, "ThirdCameraSnapshotClient") as client, redirect_stdout(io.StringIO()):
                client.return_value.snapshot.return_value = snapshot
                loaded = runner.load_goal_snapshot(args, reader)
            client.return_value.snapshot.assert_called_once_with(7, .2, 15.)
            reader.request_goal_snapshot.assert_not_called()
            self.assertEqual(loaded.metadata["camera_id"], third.CAMERA_ID)
            np.testing.assert_allclose(loaded.main_T_camera, calibration.main_from_third("19476401"))
            self.assertTrue(loaded.path.with_name("third_camera_calibration.json").is_file())

    def test_session_submits_main_frame_target_and_rebases_each_new_goal(self):
        calibration = third.ThirdCameraCalibration()
        frame, _ = sample_frame(calibration)
        snapshot = goals.GoalSnapshot.from_wire(third.FleetL515("http://unused", calibration).snapshot_payload(frame, 7, .2))
        snapshot = calibration.attach_main_frame(snapshot, "19476401", "camera_optical")
        selections = [goals.SelectedGoal((x, 0., 0.), snapshot) for x in (-.1, .1)]
        initial = snapshot.main_T_camera @ snapshot.camera_T_object
        helper = fixtures.WorldAndRunnerTests()
        env, reader = helper.environment(initial)
        picker = Mock(is_open=True)
        picker.poll_goal.return_value = selections[1]
        actual_set = env.set_camera_goal
        env.set_camera_goal = Mock(side_effect=actual_set)
        completed = []

        def execute(*_args, **_kwargs):
            from dataclasses import replace
            current = reader.read.return_value
            reader.read.return_value = replace(
                current, object=replace(current.object, T_camera_tag=selections[len(completed)].main_camera_T_goal))
            return "goal_reached"

        def status(_text, *, busy):
            if not busy:
                completed.append(True)
                if len(completed) == 2:
                    picker.is_open = False

        picker.set_status.side_effect = status
        with tempfile.TemporaryDirectory() as tmp:
            snapshot.save(tmp)
            with patch.object(runner, "run_policy", side_effect=execute), patch.object(runner, "GOAL_POSE_WORLD"), \
                    redirect_stdout(io.StringIO()):
                runner.run_goal_session(env, Mock(), picker, selections[0], helper.args())
            self.assertEqual(env.set_camera_goal.call_count, 2)
            for call, selection in zip(env.set_camera_goal.call_args_list, selections):
                np.testing.assert_allclose(call.args[0], selection.main_camera_T_goal)
            second = json.loads(snapshot.path.with_name("goal_0002.json").read_text())
            np.testing.assert_allclose(second["camera_T_world"], selections[0].main_camera_T_goal)
            np.testing.assert_allclose(second["GOAL_POSE_WORLD"], [.2, 0., 0.], atol=1e-7)

    def test_default_workflow_requests_third_camera_only_after_gripper_closure(self):
        calibration = third.ThirdCameraCalibration()
        frame, _ = sample_frame(calibration)
        snapshot = goals.GoalSnapshot.from_wire(third.FleetL515("http://unused", calibration).snapshot_payload(frame, 7, .2))
        helper = fixtures.WorldAndRunnerTests()
        env, reader = helper.environment(np.eye(4))
        reader.main_camera_id, reader.camera_frame = "19476401", "camera_optical"
        robot = Mock()
        robot.body_T_AprilTag.to_matrix.return_value = np.eye(4)
        robot._arm_stow.return_value = True
        events = []
        robot.close_gripper.side_effect = lambda: events.append("gripper_closed")

        def capture(*_args):
            self.assertIn("gripper_closed", events)
            events.append("snapshot")
            return snapshot

        picker = Mock(is_open=True)
        def make_picker(saved, **_kwargs):
            self.assertEqual(events[-1], "snapshot")
            events.append("picker")
            picker.wait_for_goal.return_value = goals.SelectedGoal((-.1, 0., 0.), saved)
            return picker

        with tempfile.TemporaryDirectory() as tmp:
            with patch("camera_tag_pose.CameraTagPoseSubscriber", return_value=reader), \
                    patch.object(third, "ThirdCameraSnapshotClient") as client, \
                    patch("goal_picker.SnapshotGoalPicker", side_effect=make_picker), \
                    patch.object(runner.torch.jit, "load"), patch("robot.SPOT", return_value=robot), \
                    patch("robot.SpotReLICEnvPLAY"), patch("robot.HighLevelSpotEnv", return_value=env), \
                    patch.object(runner, "run_goal_session") as session, patch.object(runner.time, "sleep"), \
                    redirect_stdout(io.StringIO()):
                client.return_value.snapshot.side_effect = capture
                runner.main(helper.args("--goal-camera", "third", "--enable-joint-commands", "--goal-snapshot-dir", tmp))
                client.return_value.check.assert_called_once()
                client.return_value.snapshot.assert_called_once_with(7, .2, 15.)
                reader.request_goal_snapshot.assert_not_called()
                session.assert_called_once()
            self.assertEqual(events, ["gripper_closed", "snapshot", "picker"])

    def test_viewer_unavailable_fails_before_robot_setup(self):
        helper = fixtures.WorldAndRunnerTests()
        _, reader = helper.environment(np.eye(4))
        reader.main_camera_id = "19476401"
        with patch("camera_tag_pose.CameraTagPoseSubscriber", return_value=reader), \
                patch.object(third, "ThirdCameraSnapshotClient") as client, patch("robot.SPOT") as robot:
            client.return_value.check.side_effect = RuntimeError("viewer unavailable")
            with self.assertRaisesRegex(RuntimeError, "viewer unavailable"):
                runner.main(helper.args("--goal-camera", "third"))
            robot.assert_not_called()
            reader.close.assert_called_once()


if __name__ == "__main__":
    unittest.main()
