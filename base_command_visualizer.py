"""Live ReLIC base-command display, with no Spot, ROS or plotting dependencies.

The control loop calls update(vx=..., vtheta=...) with post-clamp commands.
A bounded, nonblocking queue feeds a separate Tk process; closing the window
only stops visualization. This displays commands, not measured base velocity.

Preview without connecting to a robot: python base_command_visualizer.py --demo
"""

from collections import deque
import math
import multiprocessing as mp
from queue import Empty, Full
import time


class BaseCommandVisualizer:
    """Own a desktop viewer; update() never waits for the GUI to consume data."""

    def __init__(self):
        context = mp.get_context("spawn")
        self._samples = context.Queue(maxsize=256)
        self._stop = context.Event()
        ready, child_ready = context.Pipe(duplex=False)
        self._process = context.Process(
            target=_run_window, args=(self._samples, self._stop, child_ready), daemon=True,
        )
        self._closed = False
        try:
            self._process.start()
            child_ready.close()
            if not ready.poll(10.):
                raise RuntimeError("Base command display did not start within 10 seconds.")
            error = ready.recv()
            if error is not None:
                raise RuntimeError(f"Cannot open base command display: {error}. "
                                   "Use a desktop display or omit --visualize-base-command.")
        except Exception:
            self.close()
            raise
        finally:
            ready.close()
            child_ready.close()

    def update(self, *, vx, vtheta):
        if self._closed:
            return
        if not self._process.is_alive():
            # The user can close the window without interrupting the rollout.
            self.close()
            return
        try:
            self._samples.put_nowait((time.monotonic(), float(vx), float(vtheta)))
        except Full:
            pass  # Drop display samples if the GUI falls behind; never wait.

    def close(self):
        if self._closed:
            return
        self._closed = True
        self._stop.set()
        if self._process.pid is not None:
            self._process.join(timeout=1.)
            if self._process.is_alive():
                self._process.terminate()
                self._process.join(timeout=1.)
        self._samples.cancel_join_thread()
        self._samples.close()


def _run_window(samples, stop, ready):
    # Import Tk only in the child so it never owns the robot control thread.
    import signal
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    root = None
    try:
        import tkinter as tk
        root = tk.Tk()
        _CommandWindow(root, samples, stop)
        ready.send(None)
        ready.close()
        root.mainloop()
    except Exception as error:
        try:
            ready.send(str(error))
        except (OSError, ValueError):
            pass
    finally:
        ready.close()
        if root is not None:
            try:
                root.destroy()
            except tk.TclError:
                pass


def _step_points(samples, index, now, left, top, width, height, history_seconds):
    """Map timestamped commands to a zero-order-hold trace (no interpolation)."""
    points = []
    previous_y = None
    for sample in samples:
        x = left + width * max(0., min(1., (sample[0] - now + history_seconds) / history_seconds))
        y = top + height * (0.5 - sample[index] / 1.4)  # Axis limits +/-0.7.
        if previous_y is not None:
            points.extend((x, previous_y))
        points.extend((x, y))
        previous_y = y
    # End at the last sample: no invented commands during a publisher pause.
    return points


class _CommandWindow:
    HISTORY_SECONDS = 10.
    STALE_SECONDS = 0.5
    BACKGROUND = "#101821"
    MUTED = "#9aaebe"

    def __init__(self, root, samples, stop):
        import tkinter as tk
        self.root, self.samples, self.stop = root, samples, stop
        self.history = deque(maxlen=4096)
        root.title("Spot | High-level base command to ReLIC")
        root.geometry("960x640")
        root.minsize(700, 520)
        self.canvas = tk.Canvas(root, bg=self.BACKGROUND, highlightthickness=0)
        self.canvas.pack(fill=tk.BOTH, expand=True)
        root.after(0, self._refresh)

    def _refresh(self):
        if self.stop.is_set():
            self.root.destroy()
            return
        for _ in range(256):
            try:
                self.history.append(self.samples.get_nowait())
            except Empty:
                break
        now = time.monotonic()
        # Retain one sample before the left edge to show held commands there.
        while len(self.history) > 1 and self.history[1][0] < now - self.HISTORY_SECONDS:
            self.history.popleft()
        self._draw(now)
        self.root.after(100, self._refresh)  # 10 Hz rendering, independent of control.

    def _text(self, x, y, value, *, color=None, size=12, anchor="nw"):
        self.canvas.create_text(x, y, text=value, fill=color or self.MUTED,
                                font=("TkDefaultFont", size), anchor=anchor)

    def _draw(self, now):
        c = self.canvas
        c.delete("all")
        width, height = max(700, c.winfo_width()), max(520, c.winfo_height())
        self._text(26, 18, "High-level base command → ReLIC", color="#eef4fa", size=20)
        self._text(26, 55, "Body frame  |  vy = 0 m/s  |  vx limit ±0.6 m/s  |  vtheta limit ±0.6 rad/s")
        if not self.history:
            status = "Waiting for the first clipped command (after robot preparation)…"
        else:
            age = max(0., now - self.history[-1][0])
            status = (f"Receiving commands  |  last sample {age:.2f} s ago" if age <= self.STALE_SECONDS
                      else f"No new command for {age:.1f} s  |  readouts show the last received command")
        self._text(26, 82, status, color="#a7d5be" if self.history and age <= self.STALE_SECONDS else "#e7b66d")
        panel_height = (height - 168) / 2
        for index, name, unit, color, positive, negative in (
                (1, "vx", "m/s", "#61bfff", "FORWARD", "BACKWARD"),
                (2, "vtheta", "rad/s", "#f7bc65", "LEFT / CCW", "RIGHT / CW")):
            panel_top = 118 + (index - 1) * panel_height
            value = self.history[-1][index] if self.history else None
            readout = "—" if value is None else f"{value:+.3f} {unit}"
            direction = "" if value is None else (positive if value > 1e-6 else negative if value < -1e-6 else "ZERO")
            self._text(26, panel_top, f"{name}   {readout}", color=color, size=22)
            self._text(width - 26, panel_top + 9, direction, color=color, anchor="ne")
            left, top, plot_width, plot_height = 76, panel_top + 53, width - 106, panel_height - 88
            for tick in (-0.6, 0., 0.6):
                y = top + plot_height * (0.5 - tick / 1.4)
                c.create_line(left, y, left + plot_width, y, fill="#304250", dash=(4, 4))
                self._text(left - 10, y, f"{tick:+.1f}", size=10, anchor="e")
            for seconds in (-10, -5, 0):
                x = left + plot_width * (1 + seconds / self.HISTORY_SECONDS)
                c.create_line(x, top, x, top + plot_height, fill="#24333f")
                self._text(x, top + plot_height + 6, f"{seconds} s", size=10, anchor="n")
            visible = [sample for sample in self.history if sample[0] >= now - self.HISTORY_SECONDS]
            if visible and self.history[0][0] < now - self.HISTORY_SECONDS:
                visible.insert(0, self.history[0])
            points = _step_points(visible, index, now, left, top, plot_width, plot_height, self.HISTORY_SECONDS)
            if len(points) >= 4:
                c.create_line(*points, fill=color, width=2)
            if points:
                x, y = points[-2:]
                c.create_oval(x - 3, y - 3, x + 3, y + 3, fill=color, outline="")
        self._text(26, height - 22, "Commanded velocity, not measured motion. Closing this window leaves the experiment running.", size=10)


def _demo():
    """Synthetic forward/backward and turning commands; never imports robot.py."""
    viewer = BaseCommandVisualizer()
    start = time.monotonic()
    try:
        while viewer._process.is_alive():
            elapsed = time.monotonic() - start
            viewer.update(vx=0.6 * math.sin(elapsed), vtheta=0.6 * math.sin(0.7 * elapsed))
            time.sleep(.02)
    except KeyboardInterrupt:
        pass
    finally:
        viewer.close()


if __name__ == "__main__":
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--demo", action="store_true", required=True, help="Preview synthetic commands without hardware.")
    parser.parse_args()
    _demo()
