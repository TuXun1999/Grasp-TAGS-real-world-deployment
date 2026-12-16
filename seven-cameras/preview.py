#!/usr/bin/env python3
"""Open the live fleet dashboard, or serve a synthetic seven-view offline preview."""
import argparse
import copy
import html
import json
from pathlib import Path
import signal
import threading
import time
import webbrowser

ROOT = Path(__file__).resolve().parent


class Demo:
    """SDK-free synthetic images; never suitable as planner observations."""

    def __init__(self, profile):
        import cv2
        import numpy as np
        from detector import Detector
        from rendering import render
        cfg = json.loads((ROOT / "config.json").read_text())
        self.bundle = json.loads((ROOT / cfg["calibration"]).read_text())
        self.profile, self.sizes = profile, cfg["profiles"][profile]
        self.stop = threading.Event()
        self.sources = {"demo": "synthetic generated tags; no camera access"}
        self.images, self.observations, self.cameras = {}, {}, {}
        detector = Detector(self.bundle, self.sizes)
        cv2.setNumThreads(2)
        dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11)
        for name, calibration in self.bundle["cameras"].items():
            w, h = calibration["intrinsics"]["image_size"]
            gray = np.full((h, w), 235, np.uint8)
            for index, identity in enumerate((7, 1)):
                tag = cv2.aruco.generateImageMarker(dictionary, identity, 220)
                x, y = w//2 - 260 + index*300, h//2 - 110
                gray[y:y+220, x:x+220] = tag
            result = detector.process(name, gray)
            color = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
            cv2.putText(color, "SYNTHETIC DEMO - NO PHYSICAL CAMERA", (30, 80),
                        cv2.FONT_HERSHEY_SIMPLEX, 1.3, (20, 20, 210), 3)
            self.images[name] = render(color, result["tags"])
            self.observations[name] = dict(result, camera=name, fresh=False, age_s=0.,
                                           reference=self.bundle["reference"], calibration_id=self.bundle["id"],
                                           demo=True, frame={"epoch": "offline-preview", "frame_id": 1})
            self.cameras[name] = dict(state="synthetic_demo", ids=[7, 1], capture_hz=0,
                                      detection_hz=0, detect_ms=result["detect_ms"], frame_age_s=0.,
                                      display_rotation_deg=cfg["cameras"][name].get("display_rotation_deg", 0),
                                      preview_sequence="demo:1")

    def snapshot(self):
        return dict(schema=1, state="synthetic_demo", demo=True, profile=self.profile,
                    reference=self.bundle["reference"], calibration_id=self.bundle["id"], tag_sizes_m=self.sizes,
                    cameras=self.cameras, observations=copy.deepcopy(self.observations), errors=[])

    def preview(self, name):
        return self.images[name]

    def start(self):
        pass

    def close(self):
        self.stop.set()


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--demo", action="store_true", help="Generate synthetic native-resolution tags; no devices or SSH.")
    p.add_argument("--url", default="http://127.0.0.1:8788")
    p.add_argument("--port", type=int, default=8788)
    p.add_argument("--seconds", type=int, default=3600)
    p.add_argument("--profile", choices=("original-200-120", "print-175-110"), default="original-200-120")
    p.add_argument("--save-dir", type=Path, help="In demo mode, also export seven JPEGs and observations.json here.")
    p.add_argument("--export-only", action="store_true", help="Export the static demo gallery and exit without opening a socket.")
    p.add_argument("--no-browser", action="store_true")
    a = p.parse_args(argv)
    if a.export_only and (not a.demo or not a.save_dir):
        p.error("--export-only requires --demo --save-dir DIR")
    if not 1 <= a.seconds <= 3600 or not 1024 <= a.port <= 65535:
        p.error("seconds must be 1..3600; port must be 1024..65535")
    if not a.demo:
        if a.save_dir:
            p.error("--save-dir requires --demo")
        print("Live preview (start launch.py --ready first): " + a.url)
        if not a.no_browser:
            webbrowser.open(a.url)
        return
    app = Demo(a.profile)
    if a.save_dir:
        a.save_dir.mkdir(parents=True, exist_ok=False)
        for name, blob in app.images.items():
            (a.save_dir / (name + ".jpg")).write_bytes(blob)
        (a.save_dir / "observations.json").write_text(json.dumps(app.snapshot(), indent=2) + "\n")
        cards = "".join(f'<article><h2>{html.escape(name)}</h2><img src="{name}.jpg" alt="Synthetic tag preview for {name}"></article>'
                        for name in app.images)
        (a.save_dir / "index.html").write_text(
            '<!doctype html><html lang="en"><meta charset="utf-8"><title>Seven-camera offline previews</title>'
            '<style>body{font:16px system-ui;background:#101b2b;color:#fff;padding:24px}'
            'main{display:grid;grid-template-columns:repeat(auto-fit,minmax(380px,1fr));gap:20px}'
            'article{background:#203047;padding:16px;border-radius:12px}img{width:100%}</style>'
            '<h1>Seven-camera synthetic previews</h1><p>Generated tags at each camera’s calibrated native resolution. '
            'These are software previews, not room images or physical pose validation.</p><main>' + cards + '</main></html>')
    if a.export_only:
        print(f"Synthetic gallery: {a.save_dir / 'index.html'}; no cameras or sockets opened.")
        return
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: app.stop.set())
    if not a.no_browser:
        threading.Timer(.5, lambda: webbrowser.open(f"http://127.0.0.1:{a.port}")).start()
    from dashboard import serve
    serve(app, a.port, a.seconds)


if __name__ == "__main__":
    main()
