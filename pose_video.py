"""Render the pose diagram off screen and record it without desktop capture.

Loaded only by the viewer process. Pillow implements the diagram's small
Canvas API; OpenCV encodes fixed-size MP4 frames without an ffmpeg executable.
"""

import math
from pathlib import Path

import cv2
import numpy as np
from PIL import Image, ImageDraw, ImageFont


class _VideoCanvas:
    """Pillow equivalents of the drawing operations used by the pose window."""

    def __init__(self, width, height):
        self.width, self.height = width, height
        self._fonts = {}
        self.delete("all")

    def winfo_width(self):
        return self.width

    def winfo_height(self):
        return self.height

    def delete(self, _):
        self.image = Image.new("RGB", (self.width, self.height), "#101821")
        self.draw = ImageDraw.Draw(self.image)

    def create_text(self, x, y, *, text, fill, font, anchor="nw"):
        size = max(1, round(font[1] * 4 / 3))  # Tk point sizes at 96 DPI.
        if size not in self._fonts:
            try:
                self._fonts[size] = ImageFont.truetype("DejaVuSans.ttf", size)
            except OSError:
                self._fonts[size] = ImageFont.load_default()
        pillow_anchor = "mm" if anchor == "center" else "lt"
        self.draw.text((x, y), str(text), font=self._fonts[size], fill=fill,
                       anchor=pillow_anchor)

    def _line(self, points, *, fill, width=1, dash=()):
        width = max(1, round(width))
        if not dash:
            self.draw.line(points, fill=fill, width=width)
            return
        pattern = tuple(float(length) for length in dash)
        if len(pattern) % 2:
            pattern *= 2
        index, remaining = 0, pattern[0]
        for start, end in zip(points, points[1:]):
            dx, dy = end[0] - start[0], end[1] - start[1]
            length = math.hypot(dx, dy)
            if length < 1e-9:
                continue
            offset = 0.
            while offset < length:
                step = min(remaining, length - offset)
                if index % 2 == 0:
                    a = (start[0] + dx * offset / length,
                         start[1] + dy * offset / length)
                    b = (start[0] + dx * (offset + step) / length,
                         start[1] + dy * (offset + step) / length)
                    self.draw.line((a, b), fill=fill, width=width)
                offset += step
                remaining -= step
                if remaining < 1e-9:
                    index = (index + 1) % len(pattern)
                    remaining = pattern[index]

    def create_line(self, *coordinates, fill, width=1, arrow=None, dash=()):
        points = list(zip(coordinates[::2], coordinates[1::2]))
        self._line(points, fill=fill, width=width, dash=dash)
        if arrow == "last" and len(points) >= 2:
            start, end = points[-2:]
            dx, dy = end[0] - start[0], end[1] - start[1]
            length = math.hypot(dx, dy)
            if length > 1e-9:
                ux, uy = dx / length, dy / length
                size = 7 + width
                base = (end[0] - size * ux, end[1] - size * uy)
                self.draw.polygon((end, (base[0] - 3 * uy, base[1] + 3 * ux),
                                   (base[0] + 3 * uy, base[1] - 3 * ux)), fill=fill)

    def create_rectangle(self, x0, y0, x1, y1, *, fill=None, outline=None, width=1,
                         dash=()):
        if fill:
            self.draw.rectangle((x0, y0, x1, y1), fill=fill)
        if outline:
            self._line([(x0, y0), (x1, y0), (x1, y1), (x0, y1), (x0, y0)],
                       fill=outline, width=width, dash=dash)

    def create_oval(self, x0, y0, x1, y1, *, fill=None, outline=None, width=1,
                    dash=()):
        box = (x0, y0, x1, y1)
        if fill:
            self.draw.ellipse(box, fill=fill)
        if outline:
            if dash:
                cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
                rx, ry = (x1 - x0) / 2, (y1 - y0) / 2
                points = [(cx + rx * math.cos(angle), cy + ry * math.sin(angle))
                          for angle in np.linspace(0, 2 * math.pi, 65)]
                self._line(points, fill=outline, width=width, dash=dash)
            else:
                self.draw.ellipse(box, outline=outline, width=max(1, round(width)))


class PoseVideoRecorder:
    """Encode the canvas at fixed FPS, preserving elapsed time during pauses."""

    def __init__(self, path, width=1000, height=760, fps=10):
        self.path = Path(path)
        self.fps = float(fps)
        if not math.isfinite(self.fps) or self.fps <= 0:
            raise ValueError("Video FPS must be finite and positive.")
        self.frame_count = 0
        self._start = None
        self._previous = None
        self._closed = False
        self.canvas = _VideoCanvas(width, height)
        self.path.parent.mkdir(parents=True, exist_ok=True)
        # Reserve the name so another recorder cannot overwrite this run.
        with self.path.open("xb"):
            pass
        self._writer = None
        try:
            self._writer = cv2.VideoWriter(str(self.path), cv2.VideoWriter_fourcc(*"mp4v"),
                                           self.fps, (width, height))
            if not self._writer.isOpened():
                raise RuntimeError(f"Cannot record pose video at {self.path}; "
                                   "OpenCV needs an available MP4 (mp4v) encoder.")
        except Exception:
            if self._writer is not None:
                self._writer.release()
            self.path.unlink(missing_ok=True)
            raise

    def write(self, now, *, final=False):
        if self._closed:
            return
        if self._start is None:
            self._start = now
        target = max(0, math.floor((now - self._start) * self.fps + 1e-8))
        if target < self.frame_count:
            if not final:
                return
            target = self.frame_count  # Retain a last pose in an already encoded slot.
        frame = cv2.cvtColor(np.asarray(self.canvas.image), cv2.COLOR_RGB2BGR)
        while self.frame_count < target:
            self._writer.write(self._previous)
            self.frame_count += 1
        self._writer.write(frame)
        self.frame_count += 1
        self._previous = frame

    def close(self):
        if self._closed:
            return
        self._closed = True
        self._writer.release()
        if self.frame_count == 0:
            self.path.unlink(missing_ok=True)
