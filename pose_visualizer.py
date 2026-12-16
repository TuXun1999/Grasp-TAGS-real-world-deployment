"""Nonblocking 2D object/body/goal view with automatic diagram recording.

The plane is the initial object-tag XY plane. Display axes are rotated so the
calibrated 5 MP -> 12 MP baseline points toward the bottom edge. Tk and MP4
encoding run in a child process, independently of robot control.
"""

from datetime import datetime, timezone
import json
import math
import multiprocessing as mp
from pathlib import Path
from queue import Empty, Full
import socket
import time

import numpy as np


class _SocketSamples:
    """Bounded, nonblocking pose messages without multiprocessing semaphores."""

    def __init__(self, channel):
        self.channel = channel
        channel.setblocking(False)

    def put_nowait(self, sample):
        payload = json.dumps(sample, allow_nan=False, separators=(",", ":")).encode("utf-8")
        try:
            self.channel.send(payload)
        except BlockingIOError as exc:
            raise Full from exc

    def get_nowait(self):
        try:
            payload = self.channel.recv(65536)
        except BlockingIOError as exc:
            raise Empty from exc
        return json.loads(payload)

    def close(self):
        self.channel.close()


class _WindowStop:
    """A stop message or parent disconnect ends the viewer without an Event."""

    def __init__(self, control):
        self.control = control
        self.stopped = False

    def is_set(self):
        if not self.stopped:
            try:
                self.stopped = self.control.poll() and self.control.recv() == "stop"
            except (EOFError, OSError):
                self.stopped = True
        return self.stopped


def projection_basis(camera_T_world, camera_to_12mp_direction):
    """Return a proper 2D rotation taking the projected baseline downward."""
    world_direction = np.asarray(camera_T_world)[:3, :3].T @ np.asarray(camera_to_12mp_direction)
    length = np.linalg.norm(world_direction[:2])
    if not np.isfinite(length) or length < 1e-8:
        raise ValueError("The 5 MP to 12 MP baseline cannot be projected onto the object plane.")
    up = -world_direction[:2] / length
    return np.array([[up[1], -up[0]], up])


def project_pose(world_T_camera, camera_T_pose, basis):
    """Project position and local +X heading, retaining world-frame readouts."""
    world_T_pose = np.asarray(world_T_camera) @ np.asarray(camera_T_pose)
    position = world_T_pose[:2, 3]
    forward = world_T_pose[:2, 0]
    length = np.linalg.norm(forward)
    return {
        "world": position.tolist(),
        "xy": (basis @ position).tolist(),
        "heading": (basis @ (forward / length)).tolist() if length > 1e-8 else None,
        "yaw": float(np.arctan2(forward[1], forward[0])) if length > 1e-8 else None,
    }


class PoseVisualizer:
    """Own a desktop viewer; update() never waits for rendering or encoding."""

    def __init__(self, camera_T_12mp, *, stale_after_s=.25, camera_to_12mp_direction=None,
                 video_path=None):
        self.camera_T_12mp = np.asarray(camera_T_12mp, dtype=float).copy()
        self.direction = np.asarray(camera_to_12mp_direction if camera_to_12mp_direction is not None
                                    else self.camera_T_12mp[:3, 3], dtype=float).copy()
        self._basis = None
        self._closed = False
        self.video_path = (Path(video_path).expanduser().resolve() if video_path is not None else
                           Path(__file__).resolve().parent / "runs" / "pose-visualizations" /
                           f"poses-{datetime.now(timezone.utc):%Y%m%dT%H%M%S.%fZ}.mp4")
        context = mp.get_context("spawn")
        self._samples = self._control = self._process = None
        child_samples = child_control = None
        try:
            sender, child_samples = socket.socketpair(type=socket.SOCK_DGRAM)
            self._samples = _SocketSamples(sender)
            # The kernel bounds the backlog; full buffers drop display updates.
            sender.setsockopt(socket.SOL_SOCKET, socket.SO_SNDBUF, 4096)
            self._control, child_control = context.Pipe(duplex=True)
            self._process = context.Process(
                target=_run_window,
                args=(child_samples, child_control, stale_after_s, str(self.video_path)),
                daemon=True,
            )
            self._process.start()
            child_samples.close()
            child_control.close()
            if not self._control.poll(10.):
                raise RuntimeError("Pose display did not start within 10 seconds.")
            error = self._control.recv()
            if error is not None:
                raise RuntimeError(f"Cannot open pose display: {error}. "
                                   "Use a desktop display or omit --visualize-poses.")
            print(f"Pose visualization recording: {self.video_path}", flush=True)
        except BaseException:
            # Ctrl-C can arrive before main() has received this instance.
            self.close()
            raise
        finally:
            if child_samples is not None:
                child_samples.close()
            if child_control is not None:
                child_control.close()

    def update(self, *, sample, camera_T_world, camera_T_goal, body_T_robot_tag):
        if self._closed or not self._process.is_alive():
            return  # Closing a window never waits in the control loop.
        if self._basis is None:
            self._basis = projection_basis(camera_T_world, self.direction)
        world_T_camera = np.linalg.inv(camera_T_world)
        project = lambda transform: project_pose(world_T_camera, transform, self._basis)
        poses = {}
        now_ns = time.time_ns()
        for name, tag in (("Object", sample.object), ("Robot body", sample.robot)):
            if tag.T_camera_tag is None or not (tag.detected or tag.buffered):
                continue
            transform = tag.T_camera_tag
            if name == "Robot body":
                transform = transform @ np.linalg.inv(body_T_robot_tag)
            pose = project(transform)
            pose.update(age_s=max(0., (now_ns - tag.stamp_ns) / 1e9),
                        buffered=tag.buffered)
            poses[name] = pose
        snapshot = dict(at=time.monotonic(), poses=poses, goal=project(camera_T_goal),
                        arena_center=project(np.eye(4))["xy"], basis=self._basis.tolist())
        try:
            self._samples.put_nowait(snapshot)
        except Full:
            pass  # Bounded backlog; never wait for the renderer.

    def close(self):
        if self._closed:
            return
        self._closed = True
        try:
            if self._control is not None:
                try:
                    self._control.send("stop")
                except (EOFError, OSError):
                    pass  # The user may already have closed the window.
            if self._process is not None and self._process.pid is not None:
                self._process.join(timeout=5.)  # Allow the MP4 writer to finalize its index.
                if self._process.is_alive():
                    print("Pose display did not close within 5 seconds; its video may be incomplete.", flush=True)
                    self._process.terminate()
                    self._process.join(timeout=1.)
        finally:
            try:
                if self._samples is not None:
                    self._samples.close()
            finally:
                if self._control is not None:
                    self._control.close()
                if self._process is not None and not self._process.is_alive():
                    self._process.close()


def _run_window(samples_socket, control, stale_after_s, video_path):
    import signal
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    samples = _SocketSamples(samples_socket)
    stop = _WindowStop(control)
    root = window = recorder = None
    try:
        import tkinter as tk
        root = tk.Tk()
        from pose_video import PoseVideoRecorder
        recorder = PoseVideoRecorder(video_path)
        window = _PoseWindow(root, samples, stop, stale_after_s, recorder=recorder)
        root.protocol("WM_DELETE_WINDOW", root.quit)
        control.send(None)
        root.mainloop()
    except Exception as error:
        print(f"Pose display: {error}", flush=True)
        try:
            control.send(str(error))
        except (OSError, ValueError):
            pass
    finally:
        try:
            if window is not None:
                window.finish_recording()
        finally:
            try:
                if recorder is not None:
                    recorder.close()
            finally:
                try:
                    if root is not None:
                        try:
                            root.destroy()
                        except Exception:
                            pass
                finally:
                    samples.close()
                    control.close()


class _PoseWindow:
    BACKGROUND = "#101821"
    MUTED = "#9aaebe"
    COLORS = {"Object": "#61cfff", "Robot body": "#f7b462", "Object goal": "#8add9d"}
    ARENA_SIZE_M = (4., 4.)
    GRID_STEP_M = .25

    def __init__(self, root, samples, stop, stale_after_s, *, recorder=None):
        import tkinter as tk
        self.root, self.samples, self.stop = root, samples, stop
        self.stale_after_s = stale_after_s
        self.snapshot = None
        self.recorder = recorder
        root.title("Spot | Object, robot and goal poses")
        root.geometry("1000x760")
        root.minsize(800, 650)
        self.canvas = tk.Canvas(root, bg=self.BACKGROUND, highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True)
        root.after(0, self._refresh)

    def _refresh(self):
        self._take_latest_sample()
        if self.stop.is_set():
            self.root.quit()
            return
        now = time.monotonic()
        self._draw(now)
        self._record_frame(now)
        self.root.after(100, self._refresh)

    def _take_latest_sample(self):
        for _ in range(32):
            try:
                self.snapshot = self.samples.get_nowait()
            except Empty:
                break

    def _record_frame(self, now, *, final=False):
        if self.recorder is None or self.snapshot is None:
            return  # Skip the preparation/waiting screen.
        desktop_canvas = self.canvas
        try:
            # Use the same drawing code at fixed video dimensions. Other windows
            # and desktop contents never enter the recording.
            self.canvas = self.recorder.canvas
            self._draw(now)
            self.recorder.write(now, final=final)
        except Exception as error:
            print(f"Pose video recording stopped: {error}", flush=True)
            try:
                self.recorder.close()
            finally:
                self.recorder = None
        finally:
            self.canvas = desktop_canvas

    def finish_recording(self):
        self._take_latest_sample()
        self._record_frame(time.monotonic(), final=True)
        if self.recorder is not None:
            self.recorder.close()
            if self.recorder.frame_count:
                print(f"Pose visualization video saved: {self.recorder.path}", flush=True)
            else:
                print("No poses recorded; no visualization video saved.", flush=True)

    def _text(self, x, y, value, *, color=None, size=11, anchor="nw"):
        self.canvas.create_text(x, y, text=value, fill=color or self.MUTED,
                                font=("TkDefaultFont", size), anchor=anchor)

    def _draw(self, now):
        c = self.canvas
        c.delete("all")
        width, height = max(800, c.winfo_width()), max(650, c.winfo_height())
        self._text(24, 16, "Object, robot and fixed goal", color="#eef4fa", size=20)
        self._text(24, 52, "World = initial object-tag frame after grasping | XY projection | metres; yaw in degrees")
        if self.recorder is not None:
            self._text(24, 154, "Recording MP4 | 10 fps",
                       color="#e57c7c", size=10)
        if self.snapshot is None:
            self._text(24, 86, "Waiting for world and goal initialization after robot preparation…", color="#e7b66d")
            return
        snapshot = self.snapshot
        elapsed = max(0., now - snapshot["at"])
        poses = {**snapshot["poses"], "Object goal": snapshot["goal"]}
        center = np.asarray(snapshot["arena_center"])
        arena_size = np.asarray(self.ARENA_SIZE_M)
        low, high = center - arena_size / 2, center + arena_size / 2

        def inside(point):
            return bool(np.all(np.asarray(point) >= low) and np.all(np.asarray(point) <= high))

        for index, name in enumerate(("Object", "Robot body", "Object goal")):
            pose = poses.get(name)
            color = self.COLORS[name]
            if pose is None:
                message = f"{name}: unavailable"
            else:
                yaw = "undefined" if pose["yaw"] is None else f"{math.degrees(pose['yaw']):+.1f}°"
                message = f"{name}: x {pose['world'][0]:+.3f}, y {pose['world'][1]:+.3f} m, yaw {yaw}"
                if not inside(pose["xy"]):
                    message += " | outside arena"
                if name != "Object goal":
                    age = pose["age_s"] + elapsed
                    stale = age > self.stale_after_s or pose["buffered"]
                    message += f" | {age:.2f} s" + (" | STALE / last observed" if stale else "")
                    if stale:
                        color = self.MUTED
            self._text(24, 82 + 24 * index, message, color=color)

        available_width, available_height = width - 95., height - 240.
        scale = min(available_width / arena_size[0], available_height / arena_size[1])
        plot_width, plot_height = arena_size * scale
        left = 55. + (available_width - plot_width) / 2
        top = 180. + (available_height - plot_height) / 2

        def pixel(point):
            return (left + plot_width / 2 + (point[0] - center[0]) * scale,
                    top + plot_height / 2 - (point[1] - center[1]) * scale)

        def arrow(start, end, **style):
            # The start is inside the arena; shorten arrows at its boundary.
            start, end = np.asarray(start), np.asarray(end)
            delta = end - start
            fraction = 1.
            for axis in (0, 1):
                if delta[axis] > 0:
                    fraction = min(fraction, (high[axis] - start[axis]) / delta[axis])
                elif delta[axis] < 0:
                    fraction = min(fraction, (low[axis] - start[axis]) / delta[axis])
            c.create_line(*pixel(start), *pixel(start + fraction * delta), arrow="last", **style)

        spacing = self.GRID_STEP_M
        for axis in (0, 1):
            for tick in np.arange(low[axis] + spacing, high[axis], spacing):
                a, b = low.copy(), high.copy()
                a[axis] = b[axis] = tick
                c.create_line(*pixel(a), *pixel(b), fill="#253440")
        c.create_rectangle(left, top, left + plot_width, top + plot_height, outline="#425564")
        self._text(left + 8, top + 7,
                   f"Arena {arena_size[0]:g} × {arena_size[1]:g} m | centered on main camera | grid {spacing:g} m", size=10)

        for name, pose in poses.items():
            if not inside(pose["xy"]):
                continue
            color = self.COLORS[name]
            stale = name != "Object goal" and (pose["age_s"] + elapsed > self.stale_after_s or pose["buffered"])
            if stale:
                color = self.MUTED
            x, y = pixel(pose["xy"])
            goal = name == "Object goal"
            c.create_oval(x - 7, y - 7, x + 7, y + 7, outline=color,
                          fill="" if goal or stale else color, width=2, dash=(3, 3) if goal else ())
            if pose["heading"] is not None:
                end = np.asarray(pose["xy"]) + np.asarray(pose["heading"]) * .22
                arrow(pose["xy"], end, fill=color, width=2, dash=(4, 3) if goal else ())
            label_x = min(max(x + 11, left + 8), left + plot_width - 120)
            label_y = min(max(y - 16, top + 28), top + plot_height - 20)
            self._text(label_x, label_y, name + (" (stale)" if stale else ""), color=color, size=10)
