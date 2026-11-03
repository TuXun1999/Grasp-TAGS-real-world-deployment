"""Calibrated camera snapshots and a tag-frame goal picker.

Snapshot coordinates and intrinsics use the stored image's pixels, including
scaled intrinsics for a resized full-field preview. The editor rectifies the image
before dragging, intersects the mouse ray with the snapshot tag plane, and
constrains the target to that tag's x axis. Selected targets convert into the
main camera frame; the controller rebases them on a fresh world for each move.
No robot or ROS imports are needed to reopen a saved snapshot.
"""

import base64
from dataclasses import dataclass
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import tempfile

import cv2
import numpy as np

# Selection distances from the original snapshot tag, in metres. Change these
# two defaults independently, or override them using the command-line options.
DEFAULT_NEGATIVE_X_DISTANCE_M = 0.3
DEFAULT_POSITIVE_X_DISTANCE_M = 0.7


def checked_transform(value):
    value = np.asarray(value, dtype=np.float64)
    if (value.shape != (4, 4) or not np.isfinite(value).all()
            or not np.allclose(value[3], [0, 0, 0, 1])
            or not np.allclose(value[:3, :3].T @ value[:3, :3], np.eye(3), atol=1e-5)
            or not np.isclose(np.linalg.det(value[:3, :3]), 1., atol=1e-5)):
        raise ValueError("Snapshot camera_T_object must be a finite rigid transform.")
    return value


def tag_corners(size):
    h = size / 2
    return np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)


def encode_snapshot(image, calibration, pose, *, camera_id, camera_frame, stamp_ns, frame_number):
    """Serialize an image and its SAME-FRAME, unbuffered object detection."""
    if pose.get("valid") is not True or pose.get("buffered", False):
        raise ValueError("Snapshot requires a real, valid object-tag detection.")
    ok, png = cv2.imencode(".png", image)
    if not ok:
        raise RuntimeError("Could not encode the goal snapshot.")
    metadata = {
        "schema_version": 1, "image_file": "snapshot.png",
        "image_sha256": hashlib.sha256(png.tobytes()).hexdigest(),
        "camera_id": camera_id, "camera_frame": camera_frame,
        "stamp_ns": int(stamp_ns), "camera_frame_number": frame_number,
        "timestamp_kind": "host frame receive time",
        "calibration": calibration, "object": pose,
        "camera_T_object": pose["T_camera_tag"],
        "snapshot_frame_definition": "initial object tag frame; X right, Y up, Z out of tag",
    }
    # Validate the exact payload that will be consumed by the editor.
    GoalSnapshot(metadata, image)
    return json.dumps({"metadata": metadata, "image_png_base64": base64.b64encode(png).decode("ascii")},
                      allow_nan=False)


@dataclass
class GoalSnapshot:
    metadata: dict
    image: np.ndarray
    path: Path | None = None

    def __post_init__(self):
        meta = self.metadata
        if meta.get("schema_version") != 1:
            raise ValueError("Unsupported goal snapshot format.")
        cal = meta["calibration"]
        self.k = np.asarray(cal["K"], np.float64)
        self.d = np.asarray(cal["distortion"], np.float64)
        self.model = cal["model"]
        if (self.k.shape != (3, 3) or not np.isfinite(self.k).all()
                or self.k[0, 0] <= 0 or self.k[1, 1] <= 0 or not np.allclose(self.k[2], [0, 0, 1])
                or self.d.ndim != 1 or not np.isfinite(self.d).all()
                or self.model not in ("opencv_fisheye", "opencv_pinhole_radtan")
                or (self.model == "opencv_fisheye" and self.d.size != 4)
                or (self.model == "opencv_pinhole_radtan" and self.d.size not in (4, 5, 8, 12, 14))):
            raise ValueError("Invalid snapshot camera intrinsics/distortion model.")
        if cal.get("accepted") is not True or not cal.get("quality_checks") or not all(cal["quality_checks"].values()):
            raise ValueError("Snapshot needs the accepted camera calibration used for detection.")
        if (self.image is None or self.image.ndim != 3 or self.image.shape[2] != 3
                or list(self.image.shape[1::-1]) != cal["image_size"]):
            raise ValueError("Snapshot image must match its calibrated image dimensions.")
        if not meta.get("camera_frame") or meta.get("camera_id") != cal.get("serial"):
            raise ValueError("Snapshot camera identity does not match calibration.")
        self.camera_T_object = checked_transform(meta["camera_T_object"])
        self.main_T_camera = np.eye(4)
        conversion = meta.get("goal_frame_conversion")
        if conversion is not None:
            if (conversion.get("source_camera_id") != meta["camera_id"]
                    or conversion.get("source_camera_frame") != meta["camera_frame"]
                    or not conversion.get("main_camera_id") or not conversion.get("main_camera_frame")):
                raise ValueError("Snapshot goal-frame conversion has inconsistent camera identities.")
            self.main_T_camera = checked_transform(conversion["main_T_camera"])
        pose = meta["object"]
        self.corners = np.asarray(pose["corners_px"], np.float64)
        self.tag_size_m = float(pose["tag_size_m"])
        if (not pose.get("valid") or pose.get("buffered", False)
                or not np.isfinite(self.tag_size_m) or self.tag_size_m <= 0
                or self.corners.shape != (4, 2) or not np.isfinite(self.corners).all()
                or not cv2.isContourConvex(self.corners.astype(np.float32))
                or np.any(self.corners < 0)
                or np.any(self.corners >= np.asarray(cal["image_size"]))
                or not np.allclose(self.camera_T_object, pose["T_camera_tag"])):
            raise ValueError("Snapshot requires a visible, valid object tag from the same frame.")

    def check_identity(self, *, camera_id, camera_frame, tag_id, family):
        if (self.metadata["camera_id"] != camera_id or self.metadata["camera_frame"] != camera_frame
                or self.metadata["object"]["tag_id"] != tag_id or self.metadata["object"]["family"] != family):
            raise ValueError("Goal snapshot camera/frame/object-tag identity differs from this experiment.")

    @classmethod
    def from_wire(cls, payload):
        bundle = json.loads(payload)
        png = base64.b64decode(bundle["image_png_base64"], validate=True)
        if hashlib.sha256(png).hexdigest() != bundle["metadata"]["image_sha256"]:
            raise ValueError("Snapshot image checksum mismatch.")
        return cls(bundle["metadata"], cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR))

    def save(self, directory):
        directory = Path(directory)
        directory.mkdir(parents=True, exist_ok=True)
        # Every acquisition gets its own directory; preserve prior experiments.
        directory = Path(tempfile.mkdtemp(prefix=datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ-"),
                                          dir=directory))
        ok, png = cv2.imencode(".png", self.image)
        if not ok:
            raise RuntimeError("Could not save snapshot PNG.")
        self.metadata["image_sha256"] = hashlib.sha256(png).hexdigest()
        (directory / "snapshot.png").write_bytes(png.tobytes())
        (directory / "snapshot.json").write_text(json.dumps(self.metadata, indent=2, allow_nan=False) + "\n")
        (directory / "calibration.json").write_text(json.dumps(self.metadata["calibration"], indent=2) + "\n")
        self.path = directory / "snapshot.json"
        return self.path

    @classmethod
    def load(cls, path):
        path = Path(path)
        if path.is_dir():
            path = path / "snapshot.json"
        meta = json.loads(path.read_text())
        # The bundle has one fixed image filename, never an arbitrary path.
        if meta.get("image_file") != "snapshot.png":
            raise ValueError("Goal snapshot must refer to snapshot.png in its own directory.")
        png = path.with_name("snapshot.png").read_bytes()
        if hashlib.sha256(png).hexdigest() != meta["image_sha256"]:
            raise ValueError("Snapshot image checksum mismatch.")
        return cls(meta, cv2.imdecode(np.frombuffer(png, np.uint8), cv2.IMREAD_COLOR), path)


@dataclass(frozen=True)
class TagXAxisMotion:
    """Tag-axis translation bounds; all selections retain y=0 and yaw=0."""
    max_distance_m: float = DEFAULT_NEGATIVE_X_DISTANCE_M
    positive_distance_m: float = 0.

    def __post_init__(self):
        if (not np.isfinite(self.max_distance_m) or self.max_distance_m < 0
                or not np.isfinite(self.positive_distance_m) or self.positive_distance_m < 0
                or self.max_distance_m + self.positive_distance_m <= 0):
            raise ValueError("Goal axis bounds must be finite with a positive selectable range.")

    def constrain(self, x):
        if not np.isfinite(x):
            raise ValueError("Goal x must be finite.")
        return float(np.clip(x, -self.max_distance_m, self.positive_distance_m)), 0., 0.


NegativeXMotion = TagXAxisMotion  # Compatibility for the original negative-only picker.


class GoalGeometry:
    """Metric drag geometry and a perspective-correct, half-transparent tag."""

    def __init__(self, snapshot, max_distance_m=DEFAULT_POSITIVE_X_DISTANCE_M, max_size=(1100, 720), *,
                 allow_positive=False, negative_max_distance_m=DEFAULT_NEGATIVE_X_DISTANCE_M):
        if (not np.isfinite(max_distance_m) or max_distance_m <= 0
                or not np.isfinite(negative_max_distance_m) or negative_max_distance_m <= 0):
            raise ValueError("Goal positive and negative distance limits must be finite and positive.")
        self.snapshot = snapshot
        width, height = snapshot.metadata["calibration"]["image_size"]
        scale = min(1., max_size[0] / width, max_size[1] / height)
        output_size = (max(1, round(width * scale)), max(1, round(height * scale)))
        self.k = np.diag([output_size[0] / width, output_size[1] / height, 1.]) @ snapshot.k
        if snapshot.model == "opencv_fisheye":
            maps = cv2.fisheye.initUndistortRectifyMap(snapshot.k, snapshot.d, np.eye(3), self.k,
                                                     output_size, cv2.CV_32FC1)
            corners = cv2.fisheye.undistortPoints(snapshot.corners[:, None, :], snapshot.k, snapshot.d, P=self.k)
        else:
            maps = cv2.initUndistortRectifyMap(snapshot.k, snapshot.d, None, self.k, output_size, cv2.CV_32FC1)
            corners = cv2.undistortPoints(snapshot.corners[:, None, :], snapshot.k, snapshot.d, P=self.k)
        self.image = cv2.remap(snapshot.image, *maps, cv2.INTER_LINEAR)
        self.source_corners = corners.reshape(4, 2).astype(np.float32)
        self.source_mask = np.zeros(self.image.shape[:2], np.uint8)
        cv2.fillConvexPoly(self.source_mask, np.rint(self.source_corners).astype(np.int32), 255)
        self.motion = TagXAxisMotion(negative_max_distance_m, max_distance_m if allow_positive else 0.)
        if not self.visible(0.):
            raise ValueError("The object tag is outside the rectified image.")
        negative = self._visible_distance(negative_max_distance_m, -1)
        positive = self._visible_distance(max_distance_m, 1) if allow_positive else 0.
        if negative + positive < .001:
            raise ValueError("No visible movement is available along the tag's x axis.")
        self.motion = TagXAxisMotion(negative, positive)

    def _visible_distance(self, maximum, sign):
        """Contiguous visible interval on either side of the initial tag."""
        previous = 0.
        for distance in np.linspace(0., maximum, 201)[1:]:
            if not self.visible(sign * distance):
                low, high = previous, distance
                for _ in range(30):
                    middle = (low + high) / 2
                    if self.visible(sign * middle):
                        low = middle
                    else:
                        high = middle
                maximum = low
                break
            previous = distance
        return maximum

    def project(self, points, x=0.):
        transform = self.snapshot.camera_T_object
        points = np.asarray(points, np.float64) + [x, 0., 0.]
        camera = points @ transform[:3, :3].T + transform[:3, 3]
        if np.any(camera[:, 2] <= .001):
            raise ValueError("Goal projects behind the camera.")
        pixels = camera @ self.k.T
        return pixels[:, :2] / pixels[:, 2:]

    def goal_corners(self, x):
        return self.project(tag_corners(self.snapshot.tag_size_m), x)

    def visible(self, x):
        try:
            corners = self.goal_corners(x)
        except ValueError:
            return False
        return (np.isfinite(corners).all() and np.all(corners >= 1)
                and np.all(corners < np.array(self.image.shape[1::-1]) - 1))

    def mouse_x(self, pixel):
        """Backproject a RECTIFIED mouse pixel to the initial tag plane (metres)."""
        ray = np.linalg.solve(self.k, [*pixel, 1.])
        transform = self.snapshot.camera_T_object
        normal, origin = transform[:3, 2], transform[:3, 3]
        denominator = normal @ ray
        if abs(denominator) < 1e-9:
            raise ValueError("Mouse ray is parallel to the tag plane.")
        depth = (normal @ origin) / denominator
        if depth <= 0:
            raise ValueError("Mouse ray does not meet the visible tag plane.")
        return float((transform[:3, :3].T @ (ray * depth - origin))[0])

    def render(self, x, opacity=.5):
        x, _, _ = self.motion.constrain(x)
        destination = self.goal_corners(x).astype(np.float32)
        homography = cv2.getPerspectiveTransform(self.source_corners, destination)
        size = self.image.shape[1::-1]
        cutout = cv2.warpPerspective(self.image, homography, size)
        mask = cv2.warpPerspective(self.source_mask, homography, size)
        alpha = (mask.astype(np.float32) / 255 * opacity)[:, :, None]
        image = np.rint(self.image * (1 - alpha) + cutout * alpha).astype(np.uint8)
        cv2.polylines(image, [np.rint(self.source_corners).astype(np.int32)], True, (70, 220, 70), 2)
        axis = self.project([[self.motion.positive_distance_m, 0., 0.], [-self.motion.max_distance_m, 0., 0.]])
        cv2.arrowedLine(image, tuple(np.rint(axis[0]).astype(int)), tuple(np.rint(axis[1]).astype(int)),
                        (0, 200, 255), 2, tipLength=.04)
        cv2.polylines(image, [np.rint(destination).astype(np.int32)], True, (255, 190, 40), 2)
        return image


@dataclass(frozen=True)
class SelectedGoal:
    pose_world: tuple
    snapshot: GoalSnapshot

    @property
    def pose_snapshot(self):
        """Editor offsets are in the original snapshot, before live-world rebasing."""
        return self.pose_world

    @property
    def camera_T_goal(self):
        transform = np.eye(4)
        transform[:2, 3] = self.pose_world[:2]
        yaw = self.pose_world[2]
        transform[:2, :2] = [[np.cos(yaw), -np.sin(yaw)], [np.sin(yaw), np.cos(yaw)]]
        return self.snapshot.camera_T_object @ transform

    @property
    def main_camera_T_goal(self):
        """Convert the selected snapshot-camera target into the FLIR main frame."""
        return self.snapshot.main_T_camera @ self.camera_T_goal

    def save(self):
        if self.snapshot.path is None:
            raise ValueError("Save the snapshot before saving a goal.")
        data = {"GOAL_POSE_WORLD": list(self.pose_world), "motion_constraint": "snapshot_tag_x",
                "camera_T_world": (self.snapshot.main_T_camera @ self.snapshot.camera_T_object).tolist(),
                "camera_T_goal": self.main_camera_T_goal.tolist(),
                "snapshot_camera_T_goal": self.camera_T_goal.tolist(), "snapshot_file": "snapshot.json"}
        path = self.snapshot.path.with_name("goal.json")
        path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
        return path

    def save_cycle(self, index, *, camera_T_world=None, goal_pose_world=None, result=None):
        """Archive an accepted camera target, then enrich it with the live origin."""
        if self.snapshot.path is None:
            raise ValueError("Save the snapshot before recording a goal cycle.")
        world = None if camera_T_world is None else checked_transform(camera_T_world)
        data = {"goal_index": index, "snapshot_pose": list(self.pose_snapshot),
                "motion_constraint": "snapshot_tag_x",
                "camera_T_snapshot": self.snapshot.camera_T_object.tolist(),
                "snapshot_camera_id": self.snapshot.metadata["camera_id"],
                "snapshot_camera_frame": self.snapshot.metadata["camera_frame"],
                "snapshot_camera_T_target": self.camera_T_goal.tolist(),
                "main_T_snapshot_camera": self.snapshot.main_T_camera.tolist(),
                "camera_T_target": self.main_camera_T_goal.tolist(),
                "camera_T_world": None if world is None else world.tolist(),
                "world_T_goal": None if world is None else (np.linalg.inv(world) @ self.main_camera_T_goal).tolist(),
                "GOAL_POSE_WORLD": None if goal_pose_world is None else list(goal_pose_world),
                "result": result, "snapshot_file": "snapshot.json"}
        path = self.snapshot.path.with_name(f"goal_{index:04d}.json")
        path.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n")
        return path


def select_goal(snapshot, *, max_distance_m=DEFAULT_POSITIVE_X_DISTANCE_M,
                negative_max_distance_m=DEFAULT_NEGATIVE_X_DISTANCE_M, allow_positive=True,
                on_submit=None, poll_status=None, on_ready=None):
    """Edit one goal, or keep the same snapshot open for a controller session.

    Session callbacks exchange only selections/status. The Tk process never
    accesses the robot and remains open while the parent executes a move.
    """
    import tkinter as tk
    from PIL import Image, ImageTk

    root = tk.Tk()
    root.title("Spot | Select object goals along the snapshot tag x axis")
    result = None
    try:
        geometry = GoalGeometry(snapshot, max_distance_m,
                                max_size=(min(1200, root.winfo_screenwidth() - 80),
                                          min(800, root.winfo_screenheight() - 270)),
                                allow_positive=allow_positive, negative_max_distance_m=negative_max_distance_m)
        x = 0.
        grab_offset = None
        busy = False
        tk.Label(root, text="Drag the blue tag along the yellow tag x axis, or use the slider.",
                 font=("TkDefaultFont", 13)).pack(padx=12, pady=(12, 4))
        tk.Label(root, text="Green: initial tag   |   Blue: 50% transparent goal   |   y = 0 m, yaw = 0 rad").pack()
        canvas = tk.Canvas(root, width=geometry.image.shape[1], height=geometry.image.shape[0], highlightthickness=0)
        canvas.pack(padx=12, pady=8)
        image_id = canvas.create_image(0, 0, anchor="nw")
        status = tk.StringVar()
        tk.Label(root, textvariable=status, font=("TkDefaultFont", 13)).pack()
        activity = tk.StringVar(value="Choose a camera-frame target, then click Move chair.")
        tk.Label(root, textvariable=activity, wraplength=900).pack()

        def redraw():
            frame = geometry.render(x)
            photo = ImageTk.PhotoImage(Image.fromarray(cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)))
            canvas.itemconfigure(image_id, image=photo)
            canvas.image = photo
            status.set(f"Snapshot tag offset = ({x:.3f}, 0.000, 0.000)  [metres, metres, radians]")
            valid = on_submit is not None or abs(x) > 1e-6
            confirm.configure(state=tk.NORMAL if valid and not busy else tk.DISABLED)
            slider.configure(state=tk.DISABLED if busy else tk.NORMAL)

        def change_distance(value):
            nonlocal x
            if not busy:
                x = geometry.motion.constrain(float(value))[0]
                redraw()

        slider = tk.Scale(root, from_=-geometry.motion.max_distance_m, to=geometry.motion.positive_distance_m,
                          resolution=.001, orient=tk.HORIZONTAL, label="Snapshot tag x offset (m)",
                          length=600, command=change_distance)
        slider.set(0.)
        slider.pack(fill=tk.X, padx=20)

        def press(event):
            nonlocal grab_offset
            if not busy and cv2.pointPolygonTest(geometry.goal_corners(x).astype(np.float32), (event.x, event.y), False) >= 0:
                try:
                    grab_offset = x - geometry.mouse_x((event.x, event.y))
                except ValueError:
                    grab_offset = None

        def drag(event):
            nonlocal x
            if not busy and grab_offset is not None:
                try:
                    x = geometry.motion.constrain(geometry.mouse_x((event.x, event.y)) + grab_offset)[0]
                    slider.set(x)
                    redraw()
                except ValueError:
                    pass

        def release(_event):
            nonlocal grab_offset
            grab_offset = None

        def accept():
            nonlocal result, busy
            if not busy and (on_submit is not None or abs(x) > 1e-6):
                result = SelectedGoal(geometry.motion.constrain(x), snapshot)
                if on_submit is None:
                    result.save()
                    root.destroy()
                else:
                    on_submit(result)
                    busy = True
                    activity.set("Target recorded in camera coordinates. Waiting for the controller…")
                    redraw()

        def refresh_status():
            nonlocal busy
            if poll_status is not None:
                for _ in range(32):
                    message = poll_status()
                    if message is None:
                        break
                    if message.get("close"):
                        root.destroy()
                        return
                    busy = message["busy"]
                    activity.set(message["text"])
                    redraw()
                root.after(100, refresh_status)

        canvas.bind("<ButtonPress-1>", press)
        canvas.bind("<B1-Motion>", drag)
        canvas.bind("<ButtonRelease-1>", release)
        buttons = tk.Frame(root)
        buttons.pack(pady=(4, 12))
        confirm = tk.Button(buttons, text="Move chair" if on_submit is not None else "Use this goal", command=accept)
        confirm.pack(side=tk.LEFT, padx=8)
        tk.Button(buttons, text="Finish session" if on_submit is not None else "Cancel", command=root.destroy).pack(side=tk.LEFT, padx=8)
        root.bind("<Escape>", lambda _event: root.destroy())
        redraw()
        if on_ready is not None:
            on_ready()
        if poll_status is not None:
            root.after(100, refresh_status)
        root.mainloop()
    finally:
        try:
            root.destroy()
        except tk.TclError:
            pass
    if result is None and on_submit is None:
        raise RuntimeError("Goal selection cancelled before robot preparation.")
    return result


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("snapshot", type=Path, help="Saved snapshot directory or snapshot.json; no robot connection.")
    parser.add_argument("--max-distance", "--positive-max-distance", dest="max_distance", type=float,
                        default=DEFAULT_POSITIVE_X_DISTANCE_M, help="Positive-x limit in metres; default %(default)s.")
    parser.add_argument("--negative-max-distance", type=float, default=DEFAULT_NEGATIVE_X_DISTANCE_M,
                        help="Negative-x distance limit in metres (positive magnitude); default %(default)s.")
    parser.add_argument("--negative-only", action="store_true", help="Restrict to the original negative-side limit.")
    args = parser.parse_args()
    selected = select_goal(GoalSnapshot.load(args.snapshot), max_distance_m=args.max_distance,
                           negative_max_distance_m=args.negative_max_distance,
                           allow_positive=not args.negative_only)
    print("Snapshot tag offset =", selected.pose_snapshot)
    print("camera_T_target =\n", selected.camera_T_goal)
