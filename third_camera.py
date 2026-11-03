"""L515 tag view and goal-snapshot service using a read-only camera HTTP API.

Start CS1 acquisition and its tunnel with: bash start_third_camera.sh
Then run locally: python third_camera.py
The original fleet API remains available with --source fleet --upstream URL.
"""

import argparse
from dataclasses import dataclass
import hashlib
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import importlib.util
import json
import math
from pathlib import Path
import signal
import threading
import time
from urllib.parse import parse_qs, urlencode, urlsplit
from urllib.error import HTTPError, URLError
from urllib.request import urlopen

import cv2
import numpy as np

from goal_snapshot import GoalSnapshot, checked_transform, encode_snapshot

ROOT = Path(__file__).resolve().parent
BUNDLES = sorted(ROOT.glob("confirmed-tags-200-*/confirmed-tags-and-extrinsics/extrinsics-and-intrinsics.json"))
DEFAULT_CALIBRATION = BUNDLES[-1] if BUNDLES else ROOT / "confirmed-tags-200-120mm-and-extrinsics/confirmed-tags-and-extrinsics/extrinsics-and-intrinsics.json"
DEFAULT_TARGETS = DEFAULT_CALIBRATION.with_name("targets.json")
DEFAULT_SERVICE_URL = "http://127.0.0.1:8792"
CAMERA_ID = "f1371463"
CAMERA_FRAME = "l515_color_optical_frame"
MAIN_ROLES = {"19476401": "flir-5mp", "21440326": "flir-12mp"}

_spec = importlib.util.spec_from_file_location("_third_camera_marker_pose", ROOT / "flir-marker/marker_pose.py")
_marker = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_marker)


def get_bytes(url, timeout=5., *, with_headers=False):
    try:
        with urlopen(url, timeout=timeout) as response:
            body = response.read()
            return (body, response.headers) if with_headers else body
    except HTTPError as error:
        try:
            detail = json.loads(error.read()).get("error")
        except (ValueError, OSError):
            detail = None
        raise RuntimeError(f"Camera HTTP {error.code}: {detail or error.reason} ({urlsplit(url).path})") from error
    except (URLError, ConnectionError, TimeoutError) as error:
        endpoint = urlsplit(url)
        host = endpoint.hostname or "unknown"
        address = f"[{host}]" if ":" in host else host
        if endpoint.port is not None:
            address += f":{endpoint.port}"
        message = (f"Cannot reach camera endpoint {endpoint.scheme}://{address}{endpoint.path}: "
                   f"{getattr(error, 'reason', error)}.\n")
        if host in ("127.0.0.1", "localhost", "::1"):
            if endpoint.path in ("/health", "/snapshot"):
                message += "Start third_camera.py and keep its snapshot service running at this address."
            else:
                message += ("Keep the SSH forwarding terminal open on this same computer. "
                            "If SSH reports 'connect failed: Connection refused', the camera API at "
                            "the forwarded destination is unavailable. Start the standalone L515 "
                            "with 'bash start_third_camera.sh'; the legacy fleet uses 10.0.0.20:8790. "
                            "A forwarding-only SSH tunnel does not start the camera capture service.")
        else:
            message += ("The upstream camera API must already be running and listening at this address. "
                        "Check the capture service with its owner; the viewer does not start acquisition.")
        raise RuntimeError(message) from error


def get_json(url, timeout=5.):
    return json.loads(get_bytes(url, timeout))


def load_target_sizes(path=DEFAULT_TARGETS):
    """Use confirmed physical sizes when solving poses from native corners."""
    targets = json.loads(Path(path).read_text())["tags"]
    sizes = {}
    for key, row in targets.items():
        if not row.get("metric_enabled", True):
            continue
        size = float(row["size_m"])
        if not key.isdecimal() or not np.isfinite(size) or size <= 0:
            raise ValueError(f"Invalid tag ID/physical size in {path}: {key!r}.")
        sizes[key] = size
    if not sizes:
        raise ValueError(f"No metric tag sizes in {path}.")
    return sizes


class ThirdCameraCalibration:
    """Transforms from one connected calibration, with explicit optical frames."""
    def __init__(self, path=DEFAULT_CALIBRATION):
        self.path = Path(path)
        raw = self.path.read_bytes()
        self.sha256 = hashlib.sha256(raw).hexdigest()
        self.data = json.loads(raw)
        if self.data.get("reference") != "flir-12mp" or not self.data.get("id"):
            raise ValueError("Expected the supplied fleet calibration with reference=flir-12mp.")
        for role in (*MAIN_ROLES.values(), "l515"):
            checked_transform(self.data["cameras"][role]["T_reference_camera"])
        self.camera = self.data["cameras"]["l515"]
        self.intrinsics = self.camera["intrinsics"]
        if self.intrinsics.get("model") != "pinhole" or self.intrinsics.get("training_passed") is not True:
            raise ValueError("Expected the supplied trained L515 pinhole calibration.")
        self.k = np.asarray(self.intrinsics["K"], np.float64)
        self.d = np.asarray(self.intrinsics["distortion"], np.float64)
        self.size = tuple(self.intrinsics["image_size"])
        if (self.k.shape != (3, 3) or not np.isfinite(self.k).all() or not np.isfinite(self.d).all()
                or self.k[0, 0] <= 0 or self.k[1, 1] <= 0 or not np.allclose(self.k[2], [0, 0, 1])
                or len(self.size) != 2 or any(type(v) is not int or v <= 0 for v in self.size)):
            raise ValueError("Invalid L515 camera intrinsics.")

    def main_from_third(self, main_id):
        if main_id not in MAIN_ROLES:
            raise ValueError(f"No third-camera calibration for main camera {main_id!r}.")
        reference_T_main = checked_transform(self.data["cameras"][MAIN_ROLES[main_id]]["T_reference_camera"])
        reference_T_third = checked_transform(self.camera["T_reference_camera"])
        return np.linalg.inv(reference_T_main) @ reference_T_third

    def validate_live(self, active):
        if active.get("id") != self.data["id"] or active.get("reference") != self.data["reference"]:
            raise ValueError("Live fleet calibration differs from --third-camera-calibration.")
        for role in (*MAIN_ROLES.values(), "l515"):
            expected, actual = self.data["cameras"][role], active.get("cameras", {}).get(role, {})
            if actual.get("intrinsics_id") != expected["intrinsics_id"]:
                raise ValueError(f"Live {role} intrinsics ID differs from the supplied calibration.")
            for field in ("K", "distortion", "image_size"):
                if not np.array_equal(actual.get("intrinsics", {}).get(field), expected["intrinsics"][field]):
                    raise ValueError(f"Live {role} {field} differs from the supplied calibration.")
            if not np.allclose(actual.get("T_reference_camera", np.zeros((4, 4))), expected["T_reference_camera"], atol=1e-8):
                raise ValueError(f"Live {role} extrinsics differ from the supplied calibration.")

    def image_calibration(self, width, height):
        # The API supplies a resized full-FOV RGB preview. Scale K and corners,
        # not the image or camera-frame pose, and retain the native provenance.
        scale = np.diag([width / self.size[0], height / self.size[1], 1.])
        return dict(model="opencv_pinhole_radtan", K=(scale @ self.k).tolist(), distortion=self.d.tolist(),
                    image_size=[width, height], serial=CAMERA_ID, accepted=True,
                    quality_checks={"source_intrinsics_training_passed": True, "active_calibration_matches": True},
                    source_intrinsics_id=self.camera["intrinsics_id"], source_calibration_id=self.data["id"],
                    native_intrinsics=self.intrinsics, image_source="fleet_full_fov_preview_jpeg",
                    metric_accuracy_verified=self.data.get("metric_accuracy_verified", False))

    def attach_main_frame(self, snapshot, main_id, main_frame):
        snapshot.check_identity(camera_id=CAMERA_ID, camera_frame=CAMERA_FRAME,
                                tag_id=snapshot.metadata["object"]["tag_id"], family="tag36h11")
        source = snapshot.metadata["calibration"]
        if (source.get("source_intrinsics_id") != self.camera["intrinsics_id"]
                or source.get("source_calibration_id") != self.data["id"]):
            raise ValueError("L515 snapshot calibration does not match the frame-conversion calibration.")
        expected = self.image_calibration(*snapshot.image.shape[1::-1])
        if (not np.allclose(source["K"], expected["K"], atol=1e-8)
                or not np.array_equal(source["distortion"], expected["distortion"])):
            raise ValueError("L515 snapshot image calibration is inconsistent with the supplied native intrinsics.")
        snapshot.metadata["goal_frame_conversion"] = dict(
            source_camera_id=CAMERA_ID, source_camera_frame=CAMERA_FRAME,
            main_camera_id=main_id, main_camera_frame=main_frame,
            main_T_camera=self.main_from_third(main_id).tolist(), reference=self.data["reference"],
            calibration_id=self.data["id"], calibration_file=str(self.path), calibration_sha256=self.sha256,
            calibration_status=self.data.get("status"), metric_accuracy_verified=self.data.get("metric_accuracy_verified", False),
            direction="main_T_camera = inverse(reference_T_main) @ reference_T_l515")
        return GoalSnapshot(snapshot.metadata, snapshot.image, snapshot.path)


@dataclass
class PreviewFrame:
    key: tuple
    sequence: int
    image: np.ndarray
    tags: list
    received: float
    detection_hz: float


class FleetL515:
    """Pair a preview with that exact frame's native corners, as in the bundle viewer."""
    image_source = "fleet_full_fov_preview_jpeg"

    def __init__(self, upstream, calibration, *, timeout=3., max_age_s=1.5, fps=30.):
        self.url = upstream.rstrip("/")
        if urlsplit(self.url).scheme not in ("http", "https"):
            raise ValueError("Expected an HTTP(S) fleet URL.")
        self.calibration, self.timeout, self.max_age_s, self.fps = calibration, timeout, max_age_s, fps

    def validate_active(self):
        self.calibration.validate_live(get_json(self.url + "/calibration", self.timeout))

    def image_calibration(self, width, height):
        return self.calibration.image_calibration(width, height)

    def status(self):
        status = get_json(self.url + "/status", self.timeout)
        camera = status.get("cameras", {}).get("l515", {})
        if (status.get("state") != "running" or status.get("phase") != "tracking"
                or camera.get("state") != "receiving" or camera.get("recorded_review")
                or camera.get("quarantined_reason")):
            raise RuntimeError("The upstream L515 is not actively tracking live frames.")
        age = float(camera.get("age_s", float("inf")))
        if not np.isfinite(age) or not 0 <= age <= self.max_age_s:
            raise RuntimeError("The upstream L515 observation is stale.")
        if camera.get("calibration_id") != self.calibration.camera["intrinsics_id"]:
            raise RuntimeError("L515 active intrinsic calibration ID changed.")
        key = camera.get("preview_frame_key", [])
        if (len(key) != 3 or key[0] != "l515" or key[1] != camera.get("epoch")
                or type(key[2]) is not int or type(camera.get("preview_sequence")) is not int):
            raise RuntimeError("No matching L515 preview frame identity.")
        capture_hz = float(camera.get("capture_fresh_hz") or self.fps)
        rate = min(self.fps, capture_hz) if np.isfinite(capture_hz) and capture_hz > 0 else self.fps
        lag = (int(camera.get("frame_id", -1)) - key[2]) / rate
        if lag < 0 or age + lag > self.max_age_s:
            raise RuntimeError("The L515 preview has stopped advancing or is too old.")
        if camera.get("preview_roi") != [0, 0, *self.calibration.size]:
            raise RuntimeError("Expected a full-field L515 preview, not a camera ROI.")
        return camera

    def fetch(self):
        for _ in range(3):
            before = self.status()
            jpeg = get_bytes(self.url + "/preview/l515", self.timeout)
            after = self.status()
            if (before["preview_sequence"] != after["preview_sequence"]
                    or before["preview_frame_key"] != after["preview_frame_key"]):
                continue
            image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
            if image is None:
                raise RuntimeError("Cannot decode the L515 preview JPEG.")
            width, height = image.shape[1::-1]
            if abs(width / height - self.calibration.size[0] / self.calibration.size[1]) > .01:
                raise RuntimeError("L515 preview aspect ratio differs from its calibrated profile.")
            return PreviewFrame(tuple(after["preview_frame_key"]), after["preview_sequence"], image,
                                after.get("preview_tags", []), time.monotonic(), float(after.get("detection_hz", 0.)))
        raise RuntimeError("L515 preview changed during transfer; waiting for a matched frame.")

    def pose(self, frame, tag_id, tag_size_m):
        rows = [tag for tag in frame.tags if tag.get("tag_id") == tag_id and tag.get("family") == "tag36h11"]
        if len(rows) != 1 or rows[0].get("duplicate_id"):
            raise RuntimeError(f"L515 tag {tag_id}: missing or duplicate in the matched preview.")
        if not np.isfinite(tag_size_m) or tag_size_m <= 0:
            raise ValueError("Tag size must be finite and positive.")
        pose = _marker.estimate_tag_pose(rows[0]["corners_px"], tag_size_m,
                                         self.calibration.k, self.calibration.d, "pinhole")
        if not pose["valid"]:
            raise RuntimeError(f"L515 tag {tag_id}: {pose['reason']}")
        pose.update(tag_id=tag_id, family="tag36h11", frame_id=frame.key[2])
        return pose

    def snapshot_payload(self, frame, tag_id, size):
        pose = self.pose(frame, tag_id, size)
        height, width = frame.image.shape[:2]
        pose["corners_px"] = (np.asarray(pose["corners_px"]) * [width / self.calibration.size[0],
                                                                height / self.calibration.size[1]]).tolist()
        payload = json.loads(encode_snapshot(frame.image, self.image_calibration(width, height), pose,
                                             camera_id=CAMERA_ID, camera_frame=CAMERA_FRAME,
                                             stamp_ns=time.time_ns(), frame_number=frame.key[2]))
        payload["metadata"].update(source_frame_key=list(frame.key), preview_sequence=frame.sequence,
                                    timestamp_kind="local receipt of an identified camera frame; capture clocks provisional")
        return json.dumps(payload, allow_nan=False)


class StandaloneL515(FleetL515):
    """Detect tags in the standalone server's atomically identified RGB JPEGs."""
    image_source = "standalone_l515_full_fov_jpeg_local_tags"

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.detector = _marker.make_detector("tag36h11")
        self.last_detected = None
        self.last_received = None
        self.last_key = None

    def status(self):
        status = get_json(self.url + "/status", self.timeout)
        if status.get("goal_snapshot_protocol") != 1:
            raise RuntimeError("This server lacks RGB frame metadata. Start it with 'bash start_third_camera.sh'; "
                               "the original start-l515.sh provides an image-only viewer.")
        if status.get("serial") != CAMERA_ID or not status.get("capture_id"):
            raise RuntimeError("Standalone L515 camera identity is inconsistent.")
        if status.get("state") != "capturing" or status.get("error"):
            raise RuntimeError(f"Standalone L515 is not capturing: {status.get('state')}: {status.get('error')}")
        preview = status.get("color_preview") or {}
        native = (status.get("latest") or {}).get("color", {})
        age = float(preview.get("age_s", float("inf")))
        if not np.isfinite(age) or not 0 <= age <= self.max_age_s:
            raise RuntimeError("Standalone L515 RGB preview is stale or not ready.")
        if (not preview.get("full_field") or [preview.get("source_width"), preview.get("source_height")] != list(self.calibration.size)
                or [native.get("width"), native.get("height")] != list(self.calibration.size)):
            raise RuntimeError("Standalone L515 RGB profile differs from the calibrated full-field image.")
        frame_id, preview_id = native.get("frame_number"), preview.get("frame_number")
        if type(frame_id) is not int or type(preview_id) is not int or not 0 <= preview_id <= frame_id:
            raise RuntimeError("Standalone L515 frame counters are inconsistent.")
        key = ["l515", status["capture_id"], preview_id]
        return dict(status, preview_frame_key=key,
                    snapshot_baseline_key=["l515", status["capture_id"], frame_id])

    def validate_active(self):
        self.status()
        factory = get_json(self.url + "/calibration", self.timeout)
        color = factory.get("color", {})
        if [color.get("width"), color.get("height")] != list(self.calibration.size):
            raise RuntimeError("Standalone color profile does not match the calibrated L515 resolution.")
        # This API reports factory calibration. Poses deliberately use the
        # supplied connected calibration for the same unrectified RGB profile.

    def image_calibration(self, width, height):
        calibration = self.calibration.image_calibration(width, height)
        calibration.update(image_source=self.image_source, pose_source="local tag36h11 detection in this JPEG")
        calibration["quality_checks"].pop("active_calibration_matches")
        calibration["quality_checks"].update(source_profile_matches=True, connected_intrinsics_selected=True)
        return calibration

    def fetch(self):
        before = self.status()
        begin = time.monotonic()
        jpeg, headers = get_bytes(self.url + "/color.jpg", self.timeout, with_headers=True)
        headers = {name.lower(): value for name, value in headers.items()}
        try:
            key = ("l515", headers["x-l515-capture-id"], int(headers["x-l515-color-frame"]))
            native_size = [int(headers["x-l515-source-width"]), int(headers["x-l515-source-height"])]
            image_size = [int(headers["x-l515-image-width"]), int(headers["x-l515-image-height"])]
            age = float(headers["x-l515-frame-age-s"]) + time.monotonic() - begin
        except (KeyError, ValueError) as error:
            raise RuntimeError("Standalone RGB image lacks valid atomic frame metadata; restart with start_third_camera.sh.") from error
        if (headers.get("x-l515-protocol") != "1" or headers.get("x-l515-serial") != CAMERA_ID
                or headers.get("x-l515-state") != "capturing" or key[1] != before["capture_id"]):
            raise RuntimeError("Standalone RGB image camera, capture epoch or live state changed.")
        if not np.isfinite(age) or not 0 <= age <= self.max_age_s:
            raise RuntimeError("Standalone RGB JPEG is stale, even if other streams are advancing.")
        after = self.status()
        if after["capture_id"] != key[1] or key[2] < 0 or key[2] > after["snapshot_baseline_key"][2]:
            raise RuntimeError("Standalone RGB frame belongs to a different capture epoch or counter.")
        image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if image is None or list(image.shape[1::-1]) != image_size or native_size != list(self.calibration.size):
            raise RuntimeError("Standalone JPEG geometry differs from its frame metadata.")
        if abs(image_size[0] / image_size[1] - native_size[0] / native_size[1]) > .001:
            raise RuntimeError("Expected a resized full-field standalone RGB JPEG.")
        received = time.monotonic()
        if float(headers["x-l515-frame-age-s"]) + received - begin > self.max_age_s:
            raise RuntimeError("Standalone RGB frame expired during transfer.")
        if key == self.last_key:
            return self.last_detected
        corners, ids, _ = self.detector.detectMarkers(cv2.cvtColor(image, cv2.COLOR_BGR2GRAY))
        scale = np.asarray(native_size) / image_size
        tags = [] if ids is None else [dict(tag_id=int(tag_id), family="tag36h11",
            corners_px=(np.asarray(points).reshape(4, 2) * scale).tolist()) for points, tag_id in zip(corners, ids.ravel())]
        if float(headers["x-l515-frame-age-s"]) + time.monotonic() - begin > self.max_age_s:
            raise RuntimeError("Standalone RGB frame expired during tag detection.")
        hz = 0. if self.last_received is None else 1. / max(1e-6, received - self.last_received)
        frame = PreviewFrame(key, key[2], image, tags, received, hz)
        self.last_key, self.last_received, self.last_detected = key, received, frame
        return frame


class LiveSource:
    def __init__(self, fleet):
        self.fleet = fleet
        self.condition = threading.Condition()
        self.stop = threading.Event()
        self.latest = None
        self.error = "Waiting for the first L515 image."
        self.thread = threading.Thread(target=self._run, name="l515-preview", daemon=True)

    def _run(self):
        while not self.stop.is_set():
            try:
                frame = self.fleet.fetch()
                with self.condition:
                    if self.latest is None or frame.key != self.latest.key:
                        self.latest = frame
                    self.error = None
                    self.condition.notify_all()
            except Exception as error:
                with self.condition:
                    self.error = str(error)
                    self.condition.notify_all()
            self.stop.wait(.1)

    def snapshot(self, tag_id, size, timeout):
        # Ask for the upstream's CURRENT identity at request time, then wait for
        # a different frame. Cached pixels can never satisfy a post-grasp request.
        requested = time.monotonic()
        self.fleet.validate_active()
        camera = self.fleet.status()
        baseline = tuple(camera.get("snapshot_baseline_key", camera["preview_frame_key"]))
        deadline = time.monotonic() + timeout
        attempted = None
        with self.condition:
            while not self.stop.is_set():
                frame = self.latest
                if (frame is not None and frame.key[1] != baseline[1] and frame.received >= requested
                        and self.error is None):
                    raise RuntimeError("L515 stream restarted during snapshot; request another frame.")
                if (frame is not None and frame.key[1] == baseline[1] and frame.key[2] > baseline[2]
                        and frame.key != attempted and frame.received >= requested
                        and time.monotonic() - frame.received <= self.fleet.max_age_s and self.error is None):
                    attempted = frame.key
                    try:
                        return self.fleet.snapshot_payload(frame, tag_id, size)
                    except (ValueError, RuntimeError) as error:
                        reason = str(error)
                else:
                    reason = self.error or "Waiting for a new L515 preview with the object tag."
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise RuntimeError(f"L515 snapshot timed out: {reason}")
                self.condition.wait(timeout=min(.1, remaining))
        raise RuntimeError("L515 viewer stopped.")

    def health(self):
        with self.condition:
            ready = (self.latest is not None and self.error is None
                     and time.monotonic() - self.latest.received <= self.fleet.max_age_s)
            return dict(ready=ready, error=self.error, camera_id=CAMERA_ID, camera_frame=CAMERA_FRAME,
                        family="tag36h11", calibration=self.fleet.calibration.data,
                        image_source=self.fleet.image_source)


class ThirdCameraSnapshotClient:
    def __init__(self, url=DEFAULT_SERVICE_URL):
        self.url = url.rstrip("/")
        if urlsplit(self.url).scheme not in ("http", "https"):
            raise ValueError("Expected an HTTP(S) third-camera service URL.")

    def check(self, calibration, timeout=5.):
        health = get_json(self.url + "/health", timeout)
        if (not health.get("ready") or health.get("camera_id") != CAMERA_ID
                or health.get("camera_frame") != CAMERA_FRAME or health.get("family") != "tag36h11"):
            raise RuntimeError(f"Third-camera viewer is not ready: {health.get('error', 'identity mismatch')}")
        calibration.validate_live(health["calibration"])
        return health

    def snapshot(self, tag_id, tag_size_m, timeout=15.):
        query = urlencode(dict(tag_id=tag_id, tag_size_m=tag_size_m, timeout=max(.1, timeout - 1.)))
        return GoalSnapshot.from_wire(get_bytes(self.url + "/snapshot?" + query, timeout))


def make_server(source, bind, port):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_args):
            pass

        def do_GET(self):
            request = urlsplit(self.path)
            try:
                if request.path == "/health":
                    health = source.health()
                    code, body = (200 if health["ready"] else 503), json.dumps(health).encode()
                elif request.path == "/snapshot":
                    params = parse_qs(request.query, strict_parsing=True)
                    tag_id, size = int(params["tag_id"][0]), float(params["tag_size_m"][0])
                    timeout = float(params.get("timeout", ["14"])[0])
                    if tag_id < 0 or not np.isfinite(size) or size <= 0 or not np.isfinite(timeout) or not 0 < timeout <= 60:
                        raise ValueError("Invalid snapshot tag ID, size or timeout.")
                    code, body = 200, source.snapshot(tag_id, size, timeout).encode()
                else:
                    self.send_error(404)
                    return
            except Exception as error:
                code, body = 503, json.dumps({"error": str(error)}).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

    server = ThreadingHTTPServer((bind, port), Handler)
    server.daemon_threads = True
    return server


def draw_view(source, sizes):
    with source.condition:
        frame, error = source.latest, source.error
    if frame is None:
        image = np.zeros((400, 1000, 3), np.uint8)
    else:
        image = frame.image.copy()
        sx, sy = image.shape[1] / source.fleet.calibration.size[0], image.shape[0] / source.fleet.calibration.size[1]
        for row, tag in enumerate(frame.tags):
            tag_id = tag.get("tag_id")
            if str(tag_id) not in sizes:
                continue
            try:
                pose = source.fleet.pose(frame, tag_id, sizes[str(tag_id)])
                transform = np.asarray(pose["T_camera_tag"])
                corners = np.rint(np.asarray(pose["corners_px"]) * [sx, sy]).astype(np.int32)
                cv2.polylines(image, [corners], True, (70, 230, 70), 2)
                axes = np.array([[0., 0, 0], [.06, 0, 0], [0, .06, 0], [0, 0, .06]])
                uv = _marker.project(axes, np.asarray(pose["rvec"]), np.asarray(pose["tvec_m"]),
                                     source.fleet.calibration.k, source.fleet.calibration.d, "pinhole") * [sx, sy]
                uv = np.rint(uv).astype(int)
                for index, color in enumerate(((0, 0, 255), (0, 255, 0), (255, 0, 0)), 1):
                    cv2.line(image, tuple(uv[0]), tuple(uv[index]), color, 2)
                x, y, z = transform[:3, 3]
                roll = math.degrees(math.atan2(transform[2, 1], transform[2, 2]))
                pitch = math.degrees(math.asin(float(np.clip(-transform[2, 0], -1., 1.))))
                yaw = math.degrees(math.atan2(transform[1, 0], transform[0, 0]))
                label = f'Tag {tag_id}: L515 xyz=({x:+.3f}, {y:+.3f}, {z:+.3f}) m'
                cv2.putText(image, label, (12, 58 + row * 46), cv2.FONT_HERSHEY_SIMPLEX, .5, (50, 240, 240), 1)
                cv2.putText(image, f'RPY=({roll:+.1f}, {pitch:+.1f}, {yaw:+.1f}) deg',
                            (12, 79 + row * 46), cv2.FONT_HERSHEY_SIMPLEX, .5, (50, 240, 240), 1)
            except (ValueError, RuntimeError) as problem:
                cv2.putText(image, str(problem), (12, 58 + row * 46), cv2.FONT_HERSHEY_SIMPLEX, .5, (0, 150, 255), 1)
        age = time.monotonic() - frame.received
        if age > source.fleet.max_age_s:
            error = error or "STALE IMAGE"
        cv2.putText(image, f'L515 preview frame {frame.key[2]} | detection {frame.detection_hz:.1f} Hz | Q: quit',
                    (12, 27), cv2.FONT_HERSHEY_SIMPLEX, .55, (255, 255, 255), 1)
    if error:
        cv2.rectangle(image, (0, image.shape[0]-58), (image.shape[1], image.shape[0]), (0, 0, 90), -1)
        cv2.putText(image, f'UNAVAILABLE: {error[:100]}', (12, image.shape[0]-22), cv2.FONT_HERSHEY_SIMPLEX, .5, (255, 255, 255), 1)
    return image


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", choices=("standalone", "fleet"), default="standalone",
                        help="Standalone CS1 L515 server (default), or the original RPM fleet API.")
    parser.add_argument("--upstream", help="Default: http://127.0.0.1:8774 for standalone, http://10.0.0.20:8790 for fleet.")
    parser.add_argument("--calibration", type=Path, default=DEFAULT_CALIBRATION)
    parser.add_argument("--targets", type=Path, default=DEFAULT_TARGETS,
                        help="Physical tag-size registry; default is the confirmed 200/120 mm bundle.")
    parser.add_argument("--bind", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8792)
    parser.add_argument("--seconds", type=float, default=3600.)
    parser.add_argument("--tag-id", type=int, default=7)
    parser.add_argument("--tag-size-m", type=float, help="Actual black-square side for --tag-id; default from supplied targets.json.")
    parser.add_argument("--no-window", action="store_true", help="Run only the snapshot service.")
    parser.add_argument("--check", action="store_true", help="Print one matched image/pose result, without opening a window or server.")
    args = parser.parse_args(argv)
    if not np.isfinite(args.seconds) or args.seconds <= 0 or not 0 <= args.port <= 65535:
        parser.error("seconds must be finite/positive and port must be 0–65535")
    calibration = ThirdCameraCalibration(args.calibration)
    sizes = load_target_sizes(args.targets)
    if args.tag_size_m is not None:
        if not np.isfinite(args.tag_size_m) or args.tag_size_m <= 0:
            parser.error("tag-size-m must be finite and positive")
        sizes[str(args.tag_id)] = args.tag_size_m
    upstream = args.upstream or ("http://127.0.0.1:8774" if args.source == "standalone" else "http://10.0.0.20:8790")
    fleet = (StandaloneL515 if args.source == "standalone" else FleetL515)(upstream, calibration)
    try:
        fleet.validate_active()
    except RuntimeError as error:
        parser.exit(1, f"{parser.prog}: {error}\n")
    if args.check:
        frame = fleet.fetch()
        poses = []
        for tag in frame.tags:
            if str(tag["tag_id"]) in sizes:
                try:
                    poses.append(fleet.pose(frame, tag["tag_id"], sizes[str(tag["tag_id"])]))
                except RuntimeError as error:
                    poses.append({"tag_id": tag["tag_id"], "error": str(error)})
        print(json.dumps(dict(frame_key=frame.key, image_size=list(frame.image.shape[1::-1]),
                              detection_hz=frame.detection_hz, camera_poses=poses), indent=2))
        return
    source = LiveSource(fleet)
    server = make_server(source, args.bind, args.port)
    source.thread.start()
    http_thread = threading.Thread(target=server.serve_forever, name="l515-snapshot-http", daemon=True)
    http_thread.start()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: source.stop.set())
    print(f'L515 snapshot service http://{args.bind}:{server.server_port}; source={args.source}, upstream={upstream}.', flush=True)
    print(f'Calibration: {calibration.path}; metric_accuracy_verified={calibration.data.get("metric_accuracy_verified", False)}', flush=True)
    print(f'Tag sizes from {args.targets}: {sizes} m', flush=True)
    start = time.monotonic()
    try:
        if not args.no_window:
            cv2.namedWindow("Third camera | L515", cv2.WINDOW_NORMAL)
        while not source.stop.is_set() and time.monotonic() - start < args.seconds:
            if args.no_window:
                source.stop.wait(.1)
            else:
                cv2.imshow("Third camera | L515", draw_view(source, sizes))
                if cv2.waitKey(50) & 255 in (27, ord('q')) or cv2.getWindowProperty("Third camera | L515", cv2.WND_PROP_VISIBLE) < 1:
                    break
    finally:
        source.stop.set()
        with source.condition:
            source.condition.notify_all()
        server.shutdown()
        server.server_close()
        http_thread.join(timeout=2.)
        source.thread.join(timeout=4.)
        if not args.no_window:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
