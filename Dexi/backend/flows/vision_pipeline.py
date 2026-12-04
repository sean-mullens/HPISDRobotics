"""Turns camera frames into the detections the scanner tabs already consume.

The camera frames already arrive over rosbridge, so decode them here and hand
the 2026 AprilTag and printed-image results to the scanner entry points.

Only the selected scan mode's detector runs; "off" skips decoding entirely and
the camera feed passes straight through.

Detection runs on a worker thread against the newest frame only - a slow frame
never queues up behind the camera, it just gets skipped.

Settings live in config.py.
"""
import base64
import threading
import time

from config import ENABLE_VISION, NAV_TAGS, USE_FAKE_CAMERA, VISION_FPS, VISION_WIDTH
from flows.game_config import BRIDGE_IMAGE_COLOR, MISSION_IMAGE_COLOR, ROUTE_COLOR_BY_ID
from logsetup import get_logger

log = get_logger("vision")

MISSION_COLOR = dict(MISSION_IMAGE_COLOR)
MISSION_COLOR.update({f"bridge_{n}": c for n, c in BRIDGE_IMAGE_COLOR.items()})
SCAN_MODES = {"off", "apriltag", "mission"}
TARGET_RADIUS = 0.25          # fraction of the shorter frame edge around the reticle


class VisionPipeline:
    name = "Vision"
    ENABLED = True

    def __init__(self, ctx, scanner, mission_scanner):
        self.ctx = ctx
        self.scanner = scanner
        self.mission_scanner = mission_scanner
        self.fps = VISION_FPS
        self.width = VISION_WIDTH
        self.image_threshold = 0.55
        self.scan_mode = "apriltag"
        self._frame = None                  # newest frame only
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._thread = None
        self._det = None
        self._fake = None
        self._latencies = []
        self._metric_started = time.monotonic()
        self.ready = False              # -> the dashboard's 'vision' chip

    # -- called by TelemetryUI for every camera frame --------------------
    def submit(self, b64_jpeg, captured=None, received=None, source=None):
        """Queue the newest frame for laptop-side detection. False = not taken,
        so the caller shows the frame itself."""
        if not self.ready or self.scan_mode == "off" or (self.scan_mode == "apriltag" and NAV_TAGS == "native"):
            return False                    # native: the Pi's C node finds the tags, don't burn the CPU decoding twice
        with self._lock:
            self._frame = (b64_jpeg, captured, received, source)
        self._wake.set()
        return True

    def set_threshold(self, percent):
        self.image_threshold = max(0.05, min(0.95, int(percent) / 100.0))   # low end is for debugging - expect false matches
        self.ctx.bus.emit("image_threshold", round(self.image_threshold * 100))

    def set_scan_mode(self, mode):
        mode = str(mode).lower()
        if mode not in SCAN_MODES:
            return
        self.scan_mode = mode
        self.scanner.set_apriltag_enabled(mode == "apriltag")
        self.mission_scanner.set_enabled(mode == "mission")
        self.ctx.bus.emit("scan_mode", mode)
        self.ctx.bus.emit("vision_overlay", {"w": 1, "h": 1, "dets": []})  # drop stale boxes

    def start(self):
        if not ENABLE_VISION:
            log.info("vision disabled in config.py; camera feed still shows")
            return
        try:
            from vision.detector import Detector
            self._det = Detector()
        except Exception as exc:
            log.warning(f"vision disabled - {type(exc).__name__}: {exc} "
                        "(pip install -r backend/requirements.txt)")
            # log.txt alone hid this for ages - put it on the camera header too
            self.ctx.bus.emit("vision_metrics", f"vision off: {exc} - run Dexi/install.sh on this laptop")
            return
        self.ready = True
        self._latencies = []
        self._metric_started = time.monotonic()
        self.set_scan_mode(self.scan_mode)
        self.set_threshold(round(self.image_threshold * 100))
        log.info(f"vision on: {self.fps} fps, {self.width}px analysis")
        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()
        if USE_FAKE_CAMERA:
            from vision.fakecam import FakeCamera
            self._fake = FakeCamera()
            log.info("fake camera on - generating synthetic frames (no drone needed)")
            threading.Thread(target=self._fake_loop, daemon=True).start()

    def _fake_loop(self):
        """Stand in for the camera topic: same base64 JPEG the ROS frame carries,
        pushed through the same two consumers (dashboard <img> + detector)."""
        while not self._stop.is_set():
            jpeg = self._fake.frame()
            if jpeg:
                b64 = base64.b64encode(jpeg).decode()
                if not self.submit(b64):
                    self.ctx.bus.emit("camera_frame", f"data:image/jpeg;base64,{b64}")
            self._stop.wait(1.0 / max(0.5, self.fps))

    def _worker(self):
        from vision.detector import cv2, decode_jpeg
        period = 1.0 / max(0.5, self.fps)
        while not self._stop.is_set():
            self._wake.wait(1.0)
            self._wake.clear()
            with self._lock:
                frame, self._frame = self._frame, None
            if not frame:
                continue
            b64, captured, received, source = frame
            t0 = time.monotonic()
            try:
                gray = decode_jpeg(base64.b64decode(b64))
                if gray is None:
                    continue
                self._dispatch(gray, cv2, b64, captured, received, source)
            except Exception as exc:        # one bad frame must not kill the loop
                log.warning(f"frame dropped: {type(exc).__name__}: {exc}")
            self._record_timing(time.monotonic() - t0)
            # hold the configured rate; the newest frame wins when we come back
            slack = period - (time.monotonic() - t0)
            if slack > 0:
                self._stop.wait(slack)

    def _dispatch(self, gray, cv2, b64, captured=None, received=None, source=None):
        h, w = gray.shape[:2]
        overlay = []
        scale = min(1.0, self.width / w)
        view = gray if scale == 1.0 else cv2.resize(gray, None, fx=scale, fy=scale)

        # only the selected mode pays for detection
        mode = self.scan_mode
        tags = self._det.april_tags(view) if mode == "apriltag" else []
        images = (self._det.mission_images(view, min_score=self.image_threshold)
                  if mode == "mission" else [])
        if scale != 1.0:
            for detection in tags + images:
                detection["bbox"] = [round(v / scale) for v in detection["bbox"]]
            for detection in tags:
                detection["side"] /= scale
                detection["center"] = [v / scale for v in detection["center"]]
                detection["corners"] = [[v / scale for v in p] for p in detection["corners"]]

        self.scanner.on_apriltag({"detections": tags, "w": w, "h": h, "_sample_time": captured,
                                  "_received_time": received, "_source_time": source,
                                  "_processed_time": time.monotonic(), "_navigation_source": "python"})
        for d in tags:
            overlay.append(self._box(d["bbox"], f"tag {d['id']}", d.get("confidence", 1.0),
                                     ROUTE_COLOR_BY_ID.get(d["id"], "")))

        target = self._target_detection(images, w, h)
        self.mission_scanner.on_detections({"detections": [target] if target else []})
        for d in images:
            overlay.append(self._box(d["bbox"], d["label"], d["confidence"],
                                     MISSION_COLOR.get(d["label"], ""), d is target))

        if self.scan_mode != mode:          # switched mid-frame: these boxes are stale
            return
        self.ctx.bus.emit("vision_overlay", {"w": w, "h": h, "dets": overlay})
        self.ctx.bus.emit("camera_frame", f"data:image/jpeg;base64,{b64}")

    @staticmethod
    def _target_detection(detections, width, height):
        cx, cy = width / 2.0, height / 2.0
        radius = min(width, height) * TARGET_RADIUS
        candidates = []
        for detection in detections:
            x, y, w, h = detection["bbox"]
            distance = ((x + w / 2.0 - cx) ** 2 + (y + h / 2.0 - cy) ** 2) ** 0.5
            if distance <= radius:
                candidates.append((distance, -detection.get("confidence", 0.0), detection))
        return min(candidates, key=lambda item: item[:2])[2] if candidates else None

    def _record_timing(self, elapsed):
        self._latencies.append(elapsed * 1000)
        window = time.monotonic() - self._metric_started
        if window < 2.0:
            return
        ordered = sorted(self._latencies)
        p95 = ordered[min(len(ordered) - 1, round(len(ordered) * 0.95))]
        measured_fps = len(ordered) / window
        log.info(f"vision performance: {measured_fps:.1f} fps, {p95:.0f} ms p95")
        self.ctx.bus.emit("vision_metrics", f"{measured_fps:.1f} fps / {p95:.0f} ms")
        self._latencies = []
        self._metric_started = time.monotonic()

    @staticmethod
    def _box(bbox, label, conf, color, selected=False):
        x, y, bw, bh = bbox
        return {"x": int(x), "y": int(y), "w": int(bw), "h": int(bh),
                "label": str(label), "conf": float(conf), "color": color,
                "selected": bool(selected)}

    def stop(self):
        self.ready = False
        self._stop.set()
        self._wake.set()
