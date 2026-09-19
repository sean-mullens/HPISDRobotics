"""A synthetic DEXI-5 camera, for when the drone isn't on the bench.

Renders the actual printed targets from the Game Manual (the same templates the
detector matches against) drifting across a frame, so the whole chain - frame ->
detector -> scanner -> LED signal -> dashboard overlay - can be exercised with
no rosbridge, no Pi and no drone.

    DEXI_FAKE_CAM=1 python3 backend/main.py

It is a test fixture, not a simulator: the targets are pasted flat, so a clean
run here proves the plumbing, NOT that detection survives real lighting, motion
blur or off-axis viewing angles. Only the field tells you that.
"""
import math
import pathlib

import cv2
import numpy as np

TEMPLATES = pathlib.Path(__file__).resolve().parent / "templates"
W, H = 640, 480
# (template, base position, scale) - one of each kind so every detector runs
PROPS = [("toxic_fluid.png", (120, 90), 0.75),
         ("water.png", (400, 80), 0.7),
         ("bridge_2.png", (360, 280), 0.6)]
TAG_ID = 2
TAG_PX = 96


def _load():
    out = []
    for name, pos, scale in PROPS:
        img = cv2.imread(str(TEMPLATES / name))
        if img is None:
            continue
        out.append((cv2.resize(img, None, fx=scale, fy=scale), pos))
    tag = cv2.aruco.generateImageMarker(
        cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_APRILTAG_36h11),
        TAG_ID, TAG_PX)
    return out, cv2.cvtColor(tag, cv2.COLOR_GRAY2BGR)


class FakeCamera:
    def __init__(self):
        self.props, self.tag = _load()
        self.t = 0.0

    def frame(self):
        """One JPEG, as base64-able bytes. Targets drift so the feed is visibly live."""
        img = np.full((H, W, 3), 225, np.uint8)
        dx = int(18 * math.sin(self.t))
        dy = int(10 * math.cos(self.t * 0.7))
        self.t += 0.25
        for prop, (x, y) in self.props:
            h, w = prop.shape[:2]
            px, py = max(0, min(W - w, x + dx)), max(0, min(H - h, y + dy))
            img[py:py + h, px:px + w] = prop
        th = self.tag.shape[0]
        tx, ty = max(0, min(W - th, 60 + dx)), max(0, min(H - th, 320 - dy))
        img[ty:ty + th, tx:tx + th] = self.tag
        ok, buf = cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 80])
        return buf.tobytes() if ok else None
