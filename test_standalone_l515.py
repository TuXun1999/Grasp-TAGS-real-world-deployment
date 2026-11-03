"""Standalone JPEG identity, local tag detection and post-grasp freshness; no SDK I/O."""

import ast
from concurrent.futures import ThreadPoolExecutor
from http.server import BaseHTTPRequestHandler
import io
from contextlib import redirect_stdout
import json
from pathlib import Path
import threading
import time
import unittest
from unittest.mock import Mock, patch

import cv2
import numpy as np

import third_camera as third
from goal_snapshot import GoalSnapshot, SelectedGoal, tag_corners
from test_third_camera import sample_frame


def live_status(frame_id=20, preview_id=18):
    return dict(goal_snapshot_protocol=1, serial=third.CAMERA_ID, capture_id="capture", state="capturing", error=None,
                color_preview=dict(age_s=.1, full_field=True, source_width=1920, source_height=1080,
                                   frame_number=preview_id),
                latest=dict(color=dict(width=1920, height=1080, frame_number=frame_id)))


def image_headers(frame_id=18):
    return {"X-L515-Serial": third.CAMERA_ID, "X-L515-Capture-Id": "capture", "X-L515-Color-Frame": str(frame_id),
            "X-L515-Frame-Age-S": "0.1", "X-L515-Source-Width": "1920", "X-L515-Source-Height": "1080",
            "X-L515-Image-Width": "960", "X-L515-Image-Height": "540", "X-L515-State": "capturing",
            "X-L515-Protocol": "1"}


class StandaloneTests(unittest.TestCase):
    def setUp(self):
        self.calibration = third.ThirdCameraCalibration()
        self.camera = third.StandaloneL515("http://unused", self.calibration)
        self.frame, self.expected = sample_frame(self.calibration)
        self.jpeg = cv2.imencode(".jpg", self.frame.image)[1].tobytes()
        self.camera.detector = Mock()
        self.camera.detector.detectMarkers.return_value = ([np.asarray(self.frame.tags[0]["corners_px"]).reshape(1, 4, 2)*.5],
                                                           np.array([[7]]), [])

    def fetch(self, headers=None, status=None):
        with patch.object(third, "get_json", return_value=status or live_status()), \
                patch.object(third, "get_bytes", return_value=(self.jpeg, headers or image_headers())):
            return self.camera.fetch()

    def test_default_cli_uses_the_standalone_source_on_local_8774(self):
        output = io.StringIO()
        with patch.object(third, "StandaloneL515", return_value=self.camera) as factory, \
                patch.object(self.camera, "validate_active"), patch.object(self.camera, "fetch", return_value=self.frame), \
                redirect_stdout(output):
            third.main(["--check"])
        self.assertEqual(factory.call_args.args[0], "http://127.0.0.1:8774")
        result = json.loads(output.getvalue())
        self.assertEqual(result["camera_poses"][0]["tag_size_m"], .2)

    def test_jpeg_corners_convert_to_native_pixels_and_the_connected_pose(self):
        frame = self.fetch()
        pose = self.camera.pose(frame, 7, .2)
        np.testing.assert_allclose(pose["T_camera_tag"], self.expected, atol=1e-7)
        snapshot = GoalSnapshot.from_wire(self.camera.snapshot_payload(frame, 7, .2))
        self.assertEqual(snapshot.image.shape, (540, 960, 3))
        self.assertEqual(snapshot.metadata["source_frame_key"], ["l515", "capture", 18])
        self.assertEqual(snapshot.metadata["calibration"]["image_source"], self.camera.image_source)
        self.assertNotIn("active_calibration_matches", snapshot.metadata["calibration"]["quality_checks"])
        snapshot = self.calibration.attach_main_frame(snapshot, "19476401", "main_optical")
        selected = SelectedGoal((-.1, 0., 0.), snapshot)
        np.testing.assert_allclose(selected.main_camera_T_goal,
                                   self.calibration.main_from_third("19476401") @ selected.camera_T_goal)

    def test_old_duplicate_or_cached_frames_are_not_restamped_or_redetected(self):
        first = self.fetch()
        again = self.fetch()
        self.assertIs(again, first)
        self.camera.detector.detectMarkers.assert_called_once()
        self.assertEqual(first.received, again.received)

    def test_stale_color_is_rejected_even_when_native_capture_continues(self):
        headers = image_headers()
        headers["X-L515-Frame-Age-S"] = "4.0"
        with self.assertRaisesRegex(RuntimeError, "stale"):
            self.fetch(headers)

    def test_wrong_camera_epoch_stopped_images_and_missing_metadata_are_rejected(self):
        for change in ({"X-L515-Serial": "other"}, {"X-L515-Capture-Id": "old"},
                       {"X-L515-State": "stopped"}, {"X-L515-Protocol": "0"}):
            headers = image_headers()
            headers.update(change)
            with self.assertRaises(RuntimeError):
                self.fetch(headers)
        headers = image_headers()
        del headers["X-L515-Color-Frame"]
        with self.assertRaisesRegex(RuntimeError, "metadata"):
            self.fetch(headers)

    def test_stopped_saved_and_unpatched_servers_are_rejected(self):
        for state in ("stopped", "stopped — saved capture", "failed"):
            status = live_status()
            status["state"] = state
            with patch.object(third, "get_json", return_value=status):
                with self.assertRaises(RuntimeError):
                    self.camera.status()
        with patch.object(third, "get_json", return_value={"state": "capturing"}):
            with self.assertRaisesRegex(RuntimeError, "start_third_camera.sh"):
                self.camera.status()

    def test_factory_calibration_checks_geometry_without_replacing_connected_intrinsics(self):
        k = self.camera.calibration.k.copy()
        with patch.object(third, "get_json", side_effect=[live_status(), {"color": {"width": 1920, "height": 1080, "fx": 1.}}]):
            self.camera.validate_active()
        np.testing.assert_array_equal(self.camera.calibration.k, k)
        with patch.object(third, "get_json", side_effect=[live_status(), {"color": {"width": 640, "height": 480}}]):
            with self.assertRaisesRegex(RuntimeError, "resolution"):
                self.camera.validate_active()

    def test_image_geometry_must_match_atomic_headers_and_native_profile(self):
        for changes in ({"X-L515-Image-Width": "1280"}, {"X-L515-Source-Width": "1280"}):
            headers = image_headers()
            headers.update(changes)
            with self.assertRaisesRegex(RuntimeError, "geometry"):
                self.fetch(headers)

    def test_capture_restart_during_http_transfer_is_rejected(self):
        after = live_status()
        after["capture_id"] = "new"
        with patch.object(third, "get_json", side_effect=[live_status(), after]), \
                patch.object(third, "get_bytes", return_value=(self.jpeg, image_headers())):
            with self.assertRaisesRegex(RuntimeError, "epoch"):
                self.camera.fetch()

    def test_real_jpeg_detector_recovers_the_confirmed_tag_scale(self):
        # An actual encoded AprilTag exercises the newly added local detector.
        corners = np.asarray(self.frame.tags[0]["corners_px"]) * .5
        tag = cv2.aruco.generateImageMarker(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11), 7, 160)
        warp = cv2.getPerspectiveTransform(np.float32([[0, 0], [159, 0], [159, 159], [0, 159]]), corners.astype(np.float32))
        image = cv2.warpPerspective(tag, warp, (960, 540), borderValue=255)
        self.jpeg = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 85])[1].tobytes()
        self.camera.detector = third._marker.make_detector("tag36h11")
        detected = self.fetch()
        pose = self.camera.pose(detected, 7, .2)
        np.testing.assert_allclose(pose["tvec_m"], self.expected[:3, 3], atol=.04)

    def test_snapshot_baseline_uses_current_native_color_not_the_older_preview(self):
        status = live_status()
        with patch.object(third, "get_json", return_value=status):
            baseline = self.camera.status()
        self.assertEqual(baseline["preview_frame_key"][2], 18)
        self.assertEqual(baseline["snapshot_baseline_key"][2], 20)
        observed = threading.Event()
        fleet = Mock(max_age_s=1.5)
        fleet.status.side_effect = lambda: (observed.set() or baseline)
        fleet.snapshot_payload.return_value = "fresh snapshot"
        source = third.LiveSource(fleet)
        source.error = None
        with ThreadPoolExecutor(max_workers=1) as executor:
            pending = executor.submit(source.snapshot, 7, .2, 2.)
            self.assertTrue(observed.wait(1.))
            with source.condition:
                source.latest, _ = sample_frame(self.calibration, 19)
                source.latest.key = ("l515", "capture", 19)
                source.condition.notify_all()
            time.sleep(.02)
            self.assertFalse(pending.done())
            with source.condition:
                source.latest, _ = sample_frame(self.calibration, 21)
                source.latest.key = ("l515", "capture", 21)
                source.condition.notify_all()
            self.assertEqual(pending.result(timeout=1.), "fresh snapshot")


class ServerMetadataTests(unittest.TestCase):
    def server_namespace(self):
        # Load just the pure HTTP/status definitions; no SDK import or main code.
        tree = ast.parse(Path(__file__).with_name("l515_goal_server.py").read_text())
        definitions = [node for node in tree.body if isinstance(node, (ast.ClassDef, ast.FunctionDef))
                       and node.name in ("Handler", "status")]
        namespace = dict(BaseHTTPRequestHandler=BaseHTTPRequestHandler, threading=threading, json=json, time=time,
                         allowed={"127.0.0.1"},
                         guard=threading.Lock(), latest_ready=time.monotonic_ns(),
                         state=dict(serial=third.CAMERA_ID, capture_id="capture", state="capturing", latest={"color": {"frame_number": 999}}),
                         color_preview=dict(frame_number=18, ready_ns=time.monotonic_ns()-100_000_000,
                                            source_width=1920, source_height=1080, image_width=960, image_height=540),
                         images={"/color.jpg": b"jpeg 18"}, calibration={})
        exec(compile(ast.Module(body=definitions, type_ignores=[]), "server_http", "exec"), namespace)
        return namespace

    def test_http_headers_describe_the_jpeg_frame_rather_than_latest_native_frame(self):
        namespace = self.server_namespace()
        handler = namespace["Handler"].__new__(namespace["Handler"])
        handler.client_address = ("127.0.0.1", 1000)
        handler.path = "/color.jpg"
        handler.send_response, handler.send_header, handler.end_headers = Mock(), Mock(), Mock()
        handler.wfile = io.BytesIO()
        handler.do_GET()
        headers = {call.args[0]: call.args[1] for call in handler.send_header.call_args_list}
        self.assertEqual(headers["X-L515-Color-Frame"], "18")
        self.assertEqual(headers["X-L515-State"], "capturing")
        self.assertGreater(float(headers["X-L515-Frame-Age-S"]), .09)
        self.assertEqual(handler.wfile.getvalue(), b"jpeg 18")

    def test_cached_preview_age_keeps_increasing_and_stopped_state_is_explicit(self):
        namespace = self.server_namespace()
        namespace["color_preview"]["ready_ns"] -= 5_000_000_000
        namespace["state"]["state"] = "stopped"
        status = namespace["status"]()
        self.assertEqual(status["state"], "stopped")
        self.assertGreater(status["color_preview"]["age_s"], 5.)


if __name__ == "__main__":
    unittest.main()
