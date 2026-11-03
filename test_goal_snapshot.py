"""Synthetic metric projection, snapshot capture, goal anchoring and setup tests."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import redirect_stdout
from copy import deepcopy
from dataclasses import replace
import io
import json
from pathlib import Path
import sys
import tempfile
import threading
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np
import torch

import goal_snapshot as goals
import high_level_policy_spot as runner
from camera_tag_pose import CameraPoseUnavailable, CameraTagPose, CameraTagPoseArray, CameraTagPoseSubscriber
from robot import HighLevelSpotEnv, OBS_TERMS

sys.path.insert(0, str(Path(__file__).resolve().parent / "flir-marker"))
from goal_snapshot_capture import SnapshotBroker, capture_goal_snapshot, register_snapshot_service


def fixture(model="opencv_pinhole_radtan"):
    k = np.array([[500., 0., 320.], [0., 500., 240.], [0., 0., 1.]])
    d = np.array([-.04, .01, .001, -.001, 0.]) if model != "opencv_fisheye" else np.array([-.02, .004, 0., 0.])
    rv = np.array([2.9, .15, .2])
    tv = np.array([.05, .02, 1.5])
    transform = np.eye(4)
    transform[:3, :3] = cv2.Rodrigues(rv)[0]
    transform[:3, 3] = tv
    points = goals.tag_corners(.2)
    corners = (cv2.fisheye.projectPoints(points[:, None, :], rv, tv, k, d)[0]
               if model == "opencv_fisheye" else cv2.projectPoints(points, rv, tv, k, d)[0]).reshape(4, 2)
    image = np.full((480, 640, 3), 200, np.uint8)
    marker = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), 7, 200)
    warp = cv2.getPerspectiveTransform(np.float32([[0, 0], [199, 0], [199, 199], [0, 199]]), corners.astype(np.float32))
    marker = cv2.warpPerspective(marker, warp, (640, 480), borderValue=200)
    image[:] = marker[:, :, None]
    calibration = dict(K=k.tolist(), distortion=d.tolist(), model=model, image_size=[640, 480],
                       accepted=True, quality_checks={"test": True}, serial="19476401")
    pose = dict(valid=True, family="tag36h11", tag_id=7, tag_size_m=.2, corners_px=corners.tolist(),
                T_camera_tag=transform.tolist(), rvec=rv.tolist(), tvec_m=tv.tolist())
    wire = goals.encode_snapshot(image, calibration, pose, camera_id="19476401", camera_frame="camera_optical",
                                 stamp_ns=123456789, frame_number=42)
    return goals.GoalSnapshot.from_wire(wire), wire


class SnapshotGeometryTests(unittest.TestCase):
    def test_distorted_projection_round_trip_in_both_models_and_after_display_resizing(self):
        for model in ("opencv_fisheye", "opencv_pinhole_radtan"):
            snapshot, _ = fixture(model)
            geometry = goals.GoalGeometry(snapshot, max_distance_m=.5, max_size=(420, 320))
            for x in (0., -.05, -.2, -.4):
                with self.subTest(model=model, x=x):
                    pixel = geometry.project([[0., 0., 0.]], x)[0]
                    self.assertAlmostEqual(geometry.mouse_x(pixel), x, places=10)
                    np.testing.assert_allclose(geometry.source_corners, geometry.goal_corners(0.), atol=1e-4)

    def test_motion_constraint_never_emits_positive_x_y_or_yaw(self):
        motion = goals.NegativeXMotion(.8)
        for raw, expected in ((1., 0.), (-.3, -.3), (-4., -.8)):
            self.assertEqual(motion.constrain(raw), (expected, 0., 0.))
        for invalid in (float("nan"), float("inf"), -float("inf")):
            with self.assertRaises(ValueError): motion.constrain(invalid)
        for invalid in (0., -1., float("nan"), float("inf")):
            with self.assertRaises(ValueError): goals.NegativeXMotion(invalid)

    def test_goal_limited_to_visible_tag_not_just_visible_center(self):
        snapshot, _ = fixture()
        geometry = goals.GoalGeometry(snapshot, max_distance_m=10., negative_max_distance_m=10.)
        maximum = geometry.motion.max_distance_m
        self.assertGreater(maximum, .3)
        self.assertLess(maximum, 10.)
        self.assertTrue(geometry.visible(-maximum))
        self.assertFalse(geometry.visible(-maximum - .001))

    def test_cutout_is_half_transparent_and_background_is_preserved(self):
        snapshot, _ = fixture()
        geometry = goals.GoalGeometry(snapshot)
        rendered = geometry.render(-.2)
        center = np.rint(geometry.project([[0., 0., 0.]], -.2)[0]).astype(int)
        # Sample the interior rather than outlines or the axis arrow.
        destination = geometry.goal_corners(-.2).astype(np.float32)
        warp = cv2.getPerspectiveTransform(geometry.source_corners, destination)
        cutout = cv2.warpPerspective(geometry.image, warp, geometry.image.shape[1::-1])
        y, x = center[1] + 9, center[0] + 9
        np.testing.assert_allclose(rendered[y, x], np.rint(.5 * geometry.image[y, x] + .5 * cutout[y, x]), atol=1)
        np.testing.assert_array_equal(rendered[0, 0], geometry.image[0, 0])

    def test_independent_negative_cap_and_unchanged_positive_bound(self):
        snapshot, _ = fixture()
        current = goals.GoalGeometry(snapshot, negative_max_distance_m=.3, max_distance_m=2., allow_positive=True)
        previous = goals.GoalGeometry(snapshot, negative_max_distance_m=2., max_distance_m=2., allow_positive=True)
        self.assertAlmostEqual(current.motion.max_distance_m, .3)
        self.assertEqual(current.motion.constrain(-1.), (-.3, 0., 0.))
        self.assertEqual(current.motion.positive_distance_m, previous.motion.positive_distance_m)
        self.assertEqual(current.motion.constrain(.4), (.4, 0., 0.))
        custom = goals.GoalGeometry(snapshot, negative_max_distance_m=.15, max_distance_m=.5,
                                    allow_positive=True)
        self.assertEqual(custom.motion.constrain(-1.), (-.15, 0., 0.))
        self.assertEqual(custom.motion.constrain(1.), (.5, 0., 0.))

    def test_bundle_round_trip_keeps_pixels_matrices_and_goal_in_new_directory(self):
        snapshot, _ = fixture("opencv_fisheye")
        with tempfile.TemporaryDirectory() as tmp:
            first = snapshot.save(tmp)
            selected = goals.SelectedGoal((-.5, 0., 0.), snapshot)
            goal_path = selected.save()
            loaded = goals.GoalSnapshot.load(first.parent)
            np.testing.assert_array_equal(loaded.image, snapshot.image)
            np.testing.assert_array_equal(loaded.k, snapshot.k)
            np.testing.assert_array_equal(loaded.d, snapshot.d)
            np.testing.assert_array_equal(loaded.camera_T_object, snapshot.camera_T_object)
            saved = json.loads(goal_path.read_text())
            self.assertEqual(saved["GOAL_POSE_WORLD"], [-.5, 0., 0.])
            expected = snapshot.camera_T_object.copy()
            expected[:3, 3] -= .5 * expected[:3, 0]
            np.testing.assert_allclose(saved["camera_T_goal"], expected)
            self.assertNotEqual(snapshot.save(tmp), first)
            self.assertTrue(first.is_file())

    def test_wrong_image_or_calibration_and_identity_are_rejected(self):
        snapshot, wire = fixture()
        bundle = json.loads(wire)
        bundle["metadata"]["image_sha256"] = "wrong"
        with self.assertRaisesRegex(ValueError, "checksum"):
            goals.GoalSnapshot.from_wire(json.dumps(bundle))
        for change in (lambda m: m["calibration"].update(image_size=[100, 100]),
                       lambda m: m["calibration"].update(serial="other"),
                       lambda m: m["object"].update(buffered=True),
                       lambda m: m.update(camera_T_object=np.zeros((4, 4)).tolist())):
            meta = deepcopy(snapshot.metadata)
            change(meta)
            with self.assertRaises(ValueError): goals.GoalSnapshot(meta, snapshot.image)
        with self.assertRaisesRegex(ValueError, "identity"):
            snapshot.check_identity(camera_id="21440326", camera_frame="camera_optical", tag_id=7, family="tag36h11")

    def test_picker_drag_and_accept_saves_a_negative_x_goal_without_opening_a_display(self):
        from PIL import ImageTk

        snapshot, _ = fixture()
        geometry = goals.GoalGeometry(snapshot)
        tk = Mock()
        root = tk.Tk.return_value
        root.winfo_screenwidth.return_value = 1280
        root.winfo_screenheight.return_value = 1000
        canvas = tk.Canvas.return_value
        start = geometry.project([[0., 0., 0.]])[0]
        finish = geometry.project([[0., 0., 0.]], -.4)[0]

        def interact():
            bindings = {call.args[0]: call.args[1] for call in canvas.bind.call_args_list}
            bindings["<ButtonPress-1>"](NS(x=start[0], y=start[1]))
            bindings["<B1-Motion>"](NS(x=finish[0], y=finish[1]))
            bindings["<ButtonRelease-1>"](NS())
            accept = tk.Button.call_args_list[0].kwargs["command"]
            accept()

        root.mainloop.side_effect = interact
        with tempfile.TemporaryDirectory() as tmp:
            snapshot.save(tmp)
            with patch.dict(sys.modules, {"tkinter": tk}), patch.object(ImageTk, "PhotoImage"):
                selected = goals.select_goal(snapshot)
            self.assertAlmostEqual(selected.pose_world[0], geometry.motion.constrain(-.4)[0], places=8)
            self.assertEqual(selected.pose_world[1:], (0., 0.))
            self.assertTrue(snapshot.path.with_name("goal.json").is_file())


class CaptureTests(unittest.TestCase):
    def camera(self):
        snapshot, _ = fixture()
        cam = Mock(roi=(260, 160, 180, 170), last_frame_id=41, last_timestamp_ns=76)
        cam.set_roi.side_effect = lambda roi: setattr(cam, "roi", roi)
        def read():
            cam.last_frame_id += 1
            cam.last_timestamp_ns += 1
            return np.full((cam.roi[3], cam.roi[2]), cam.last_frame_id % 256, np.uint8)
        cam.read.side_effect = read
        detector = Mock()
        detector.detect.return_value = [snapshot.metadata["object"]]
        args = NS(serial="19476401", object_tag_id=7, object_tag_size_m=.2, max_rms_px=2., min_gap_px=.1)
        return snapshot, cam, detector, args

    def test_capture_uses_full_sensor_frame_and_restores_tracking_roi(self):
        snapshot, cam, detector, args = self.camera()
        payload = capture_goal_snapshot(cam, detector, args, snapshot.metadata["calibration"], "camera_optical")
        saved = goals.GoalSnapshot.from_wire(payload)
        self.assertEqual(saved.metadata["camera_frame_number"], 42)
        self.assertEqual(saved.image.shape, (480, 640, 3))
        np.testing.assert_array_equal(saved.k, snapshot.k)
        np.testing.assert_array_equal(saved.corners, snapshot.corners)
        self.assertEqual([call.args[0] for call in cam.set_roi.call_args_list],
                         [(0, 0, 640, 480), (260, 160, 180, 170)])
        self.assertEqual(detector.detect.call_args.kwargs["roi_offset"], (0, 0))
        self.assertEqual(detector.detect.call_args.kwargs["tag_ids"], (7,))

    def test_each_request_captures_a_new_full_frame_and_returns_to_tracking_roi(self):
        snapshot, cam, detector, args = self.camera()
        captures = [goals.GoalSnapshot.from_wire(capture_goal_snapshot(
            cam, detector, args, snapshot.metadata["calibration"], "camera_optical")) for _ in range(2)]
        self.assertEqual([capture.metadata["camera_frame_number"] for capture in captures], [42, 43])
        self.assertNotEqual(captures[0].metadata["image_sha256"], captures[1].metadata["image_sha256"])
        self.assertEqual([call.args[0] for call in cam.set_roi.call_args_list],
                         [(0, 0, 640, 480), (260, 160, 180, 170)] * 2)
        self.assertEqual(cam.roi, (260, 160, 180, 170))

    def test_previously_read_frame_is_not_reused_for_the_request(self):
        snapshot, cam, detector, args = self.camera()
        fresh_read = cam.read.side_effect
        count = 0
        def read():
            nonlocal count
            count += 1
            return np.zeros((480, 640), np.uint8) if count == 1 else fresh_read()
        cam.read.side_effect = read
        captured = goals.GoalSnapshot.from_wire(capture_goal_snapshot(
            cam, detector, args, snapshot.metadata["calibration"], "camera_optical"))
        self.assertEqual(captured.metadata["camera_frame_number"], 42)
        self.assertEqual(cam.read.call_count, 2)
        detector.detect.assert_called_once()

    def test_initial_read_timeout_without_sensor_timestamp_still_captures_and_restores_roi(self):
        snapshot, cam, detector, args = self.camera()
        del cam.last_timestamp_ns
        count = 0
        def read():
            nonlocal count
            count += 1
            if count == 1:
                return None
            cam.last_frame_id, cam.last_timestamp_ns = 42, 77
            return np.zeros((cam.roi[3], cam.roi[2]), np.uint8)
        cam.read.side_effect = read
        captured = goals.GoalSnapshot.from_wire(capture_goal_snapshot(
            cam, detector, args, snapshot.metadata["calibration"], "camera_optical"))
        self.assertEqual(captured.metadata["camera_frame_number"], 42)
        self.assertEqual(cam.read.call_count, 2)
        self.assertEqual(cam.roi, (260, 160, 180, 170))
        cam.set_roi.assert_called_with((260, 160, 180, 170))

    def test_capture_error_and_missing_or_duplicate_tags_restore_tracking_roi(self):
        snapshot, cam, detector, args = self.camera()
        detector.detect.side_effect = RuntimeError("detection failed")
        with self.assertRaisesRegex(RuntimeError, "detection failed"):
            capture_goal_snapshot(cam, detector, args, snapshot.metadata["calibration"], "camera_optical")
        self.assertEqual(cam.roi, (260, 160, 180, 170))
        for detections in ([], [snapshot.metadata["object"]] * 2, [dict(snapshot.metadata["object"], valid=False)]):
            detector.detect.side_effect = None
            detector.detect.return_value = detections
            with self.assertRaisesRegex(RuntimeError, "No fresh"):
                capture_goal_snapshot(cam, detector, args, snapshot.metadata["calibration"],
                                      "camera_optical", timeout_sec=.01)
            self.assertEqual(cam.roi, (260, 160, 180, 170))
        self.assertEqual([call.args[0] for call in cam.set_roi.call_args_list],
                         [(0, 0, 640, 480), (260, 160, 180, 170)] * 4)

    def test_worker_owns_capture_and_failure_is_returned_to_requester(self):
        broker = SnapshotBroker()
        capture_thread = threading.get_ident()
        with ThreadPoolExecutor(max_workers=1) as executor:
            future = executor.submit(broker.request)
            deadline = time.monotonic() + 1.
            while broker.requests.empty() and time.monotonic() < deadline:
                time.sleep(.001)
            broker.fulfill(lambda: threading.get_ident())
            self.assertEqual(future.result(timeout=1.), capture_thread)
            future = executor.submit(broker.request)
            while broker.requests.empty() and time.monotonic() < deadline:
                time.sleep(.001)
            capture = Mock(side_effect=RuntimeError("capture failed"))
            broker.fulfill(capture)
            with self.assertRaisesRegex(RuntimeError, "capture failed"): future.result(timeout=1.)

    def test_timed_out_request_does_not_trigger_a_later_capture(self):
        broker = SnapshotBroker()
        with self.assertRaisesRegex(RuntimeError, "did not complete"): broker.request(timeout_sec=.001)
        capture = Mock()
        broker.fulfill(capture)
        capture.assert_not_called()


class WorldAndRunnerTests(unittest.TestCase):
    def args(self, *extra):
        return runner.build_parser().parse_args(["--high-level-policy", "unused.pt", "--camera-object-tag-id", "7",
                                                 "--camera-robot-tag-id", "9", "--goal-camera", "main", *extra])

    def reader(self, payload):
        return Mock(main_camera_id="19476401", camera_frame="camera_optical", camera_sources={},
                    request_goal_snapshot=Mock(return_value=payload))

    def test_default_and_fixed_mode_are_explicit_and_invalid_distances_fail_before_hardware(self):
        self.assertEqual(self.args().goal_source, "snapshot")
        self.assertEqual(self.args("--goal-source", "fixed").goal_source, "fixed")
        for value in ("nan", "inf", "0", "-1"):
            with self.assertRaisesRegex(ValueError, "--goal-max-distance"):
                runner.main(self.args("--goal-max-distance", value))

    def test_snapshot_loader_requests_and_saves_new_frame(self):
        _, payload = fixture()
        reader = self.reader(payload)
        with tempfile.TemporaryDirectory() as tmp:
            args = self.args("--goal-snapshot-dir", tmp)
            with redirect_stdout(io.StringIO()):
                snapshot = runner.load_goal_snapshot(args, reader)
            reader.request_goal_snapshot.assert_called_once_with(15.)
            self.assertTrue(snapshot.path.is_file())

    def test_reopened_snapshot_is_copied_and_does_not_request_another_frame(self):
        snapshot, _ = fixture()
        with tempfile.TemporaryDirectory() as tmp:
            path = snapshot.save(Path(tmp) / "original")
            reader = self.reader(None)
            args = self.args("--goal-snapshot", str(path), "--goal-snapshot-dir", str(Path(tmp) / "new"))
            with redirect_stdout(io.StringIO()):
                loaded = runner.load_goal_snapshot(args, reader)
            reader.request_goal_snapshot.assert_not_called()
            self.assertNotEqual(loaded.path, path)

    def test_cancelled_picker_after_grasp_cleans_up_without_starting_relic(self):
        snapshot, _ = fixture()
        _, reader = self.environment(snapshot.camera_T_object)
        robot = Mock()
        robot.body_T_AprilTag.to_matrix.return_value = np.eye(4)
        with patch("camera_tag_pose.CameraTagPoseSubscriber", return_value=reader), \
                patch.object(runner, "load_goal_snapshot", return_value=snapshot), \
                patch("goal_picker.SnapshotGoalPicker") as picker, patch("robot.SPOT", return_value=robot), \
                patch.object(runner.torch.jit, "load"), patch("robot.SpotReLICEnvPLAY") as low_level, \
                patch.object(runner.time, "sleep"):
            picker.return_value.wait_for_goal.return_value = None
            runner.main(self.args("--enable-joint-commands"))
            robot.close_gripper.assert_called_once()
            robot.shutdown_smooth.assert_called_once()
            robot.lease_return.assert_called_once()
            low_level.assert_not_called()
            reader.close.assert_called_once()
            picker.return_value.close.assert_called_once()

    def environment(self, object_pose):
        robot = Mock(body_apriltag_id=9)
        robot.body_T_AprilTag.to_matrix.return_value = np.eye(4)
        terms = {name: torch.zeros(size) for name, size in OBS_TERMS[:4]}
        terms["ee_pose_in_robot_frame"] = torch.tensor([0., 0., 0., 1., 0., 0., 0.])
        robot.get_high_level_obs.return_value = terms
        reader = Mock(camera_sources={})
        reader.read.return_value = CameraTagPoseArray(
            CameraTagPose(7, "object", .2, True, "TRACKING", object_pose),
            CameraTagPose(9, "robot", .12, True, "TRACKING", np.eye(4)),
            "tag36h11", "test", 0., 1, "camera_optical", 1, "19476401")
        return HighLevelSpotEnv(robot, Mock(), (-.5, 0., 0.), camera_pose_reader=reader), reader

    def test_goal_stays_at_selected_camera_location_when_object_moves_during_preparation(self):
        snapshot, _ = fixture()
        changed = snapshot.camera_T_object.copy()
        changed[:3, 3] += [.12, -.08, .03]
        env, _ = self.environment(changed)
        selection = goals.SelectedGoal((-.5, 0., 0.), snapshot)
        pose = env.set_camera_goal(selection.camera_T_goal)
        np.testing.assert_allclose(env.camera_T_goal, selection.camera_T_goal, atol=1e-7)
        np.testing.assert_array_equal(env.camera_T_world, changed)
        relative = np.linalg.inv(changed) @ selection.camera_T_goal
        np.testing.assert_allclose(pose[:2], relative[:2, 3])
        self.assertEqual(env.get_observations().shape, (1, 63))
        env.low_level_env.step.assert_not_called()

    def test_fixed_mode_retains_live_initial_tag_and_snapshot_cannot_bypass_freshness(self):
        snapshot, _ = fixture()
        env, reader = self.environment(snapshot.camera_T_object)
        env.define_world_pose()
        np.testing.assert_array_equal(env.camera_T_world, snapshot.camera_T_object)
        sample = reader.read.return_value
        reader.read.return_value = replace(sample, object=replace(sample.object, detected=False, buffered=True))
        with self.assertRaises(CameraPoseUnavailable): env.define_world_pose(camera_T_world=snapshot.camera_T_object)


if __name__ == "__main__":
    unittest.main()
