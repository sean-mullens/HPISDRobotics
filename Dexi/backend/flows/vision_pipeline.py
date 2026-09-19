"""Turns camera frames into the detections the scanner tabs already consume.

The backup assumed the Pi published /apriltag_detections, /yolo_detections and
(for 2026) /mission_image_detections. Nothing on the DEXI image publishes the
last one, and the first two need nodes that may not be running. This closes the
gap on the laptop: the camera frames already arrive over rosbridge, so decode
them here, detect, and hand the results to the same scanner entry points the
ROS subscriptions would have called. If the Pi ever does publish those topics,
both paths feed the same scanners and the "avoid repeat messages" dedupe in
each scanner absorbs the overlap.

Detection runs on a worker thread against the newest frame only - a slow frame
never queues up behind the camera, it just gets skipped.

    DEXI_VISION=0        turn the whole pipeline off
    DEXI_VISION_FPS=4    detection rate (default 4; the camera can run faster)
    DEXI_YOLO=1          also run YOLO (needs `pip install ultralytics`)
    DEXI_FAKE_CAM=1      generate synthetic frames instead of waiting for the
                         drone - see vision/fakecam.py
"""
import base64
import os
import threading
import time

from flows.game_config import BRIDGE_IMAGE_COLOR, MISSION_IMAGE_COLOR, ROUTE_COLOR_BY_ID
from logsetup import get_logger

log = get_logger("vision")

YOLO_COLOR = {"truck": "blue", "car": "red", "motorcycle": "green",
              "cat": "blue", "bird": "green", "dog": "red"}
MISSION_COLOR = dict(MISSION_IMAGE_COLOR)
MISSION_COLOR.update({f"bridge_{n}": c for n, c in BRIDGE_IMAGE_COLOR.items()})


class VisionPipeline:
    name = "Vision"
    ENABLED = True

    def __init__(self, ctx, scanner, mission_scanner):
        self.ctx = ctx
        self.scanner = scanner
        self.mission_scanner = mission_scanner
        self.fps = float(os.environ.get("DEXI_VISION_FPS", "4"))
        self.want_yolo = os.environ.get("DEXI_YOLO") == "1"
        self._frame = None                  # newest frame only
        self._lock = threading.Lock()
        self._wake = threading.Event()
        self._stop = threading.Event()
        self._thread = None
        self._det = None
        self._fake = None

    # -- called by TelemetryUI for every camera frame --------------------
    def submit(self, b64_jpeg):
        """Returns True if this pipeline will publish the frame to the dashboard
        itself. Detection lags the camera by a frame or two, so if the <img>
        kept updating at camera rate the boxes would be drawn against a frame
        they were not computed from - they visibly trail whatever is moving.
        While vision is up, the analysed frame and its boxes ship together."""
        with self._lock:
            self._frame = b64_jpeg
        self._wake.set()
        return self._det is not None

    def start(self):
        if os.environ.get("DEXI_VISION") == "0":
            log.info("DEXI_VISION=0 - detection off, camera feed still shows")
            return
        try:
            from vision.detector import Detector
            self._det = Detector()
        except Exception as exc:
            log.warning(f"vision disabled - {type(exc).__name__}: {exc} "
                        "(pip install -r backend/requirements.txt)")
            return
        log.info(f"vision on: {self.fps} fps, yolo={'on' if self.want_yolo else 'off'}")
        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()
        if os.environ.get("DEXI_FAKE_CAM") == "1":
            from vision.fakecam import FakeCamera
            self._fake = FakeCamera()
            log.info("DEXI_FAKE_CAM=1 - generating synthetic frames (no drone needed)")
            threading.Thread(target=self._fake_loop, daemon=True).start()

    def _fake_loop(self):
        """Stand in for the camera topic: same base64 JPEG the ROS frame carries,
        pushed through the same two consumers (dashboard <img> + detector)."""
        while not self._stop.is_set():
            jpeg = self._fake.frame()
            if jpeg:
                self.submit(base64.b64encode(jpeg).decode())
            self._stop.wait(1.0 / max(0.5, self.fps))

    def _worker(self):
        from vision.detector import decode_jpeg
        period = 1.0 / max(0.5, self.fps)
        while not self._stop.is_set():
            self._wake.wait(1.0)
            self._wake.clear()
            with self._lock:
                b64, self._frame = self._frame, None
            if not b64:
                continue
            t0 = time.time()
            try:
                bgr = decode_jpeg(base64.b64decode(b64))
                if bgr is None:
                    continue
                self._dispatch(bgr, b64)
            except Exception as exc:        # one bad frame must not kill the loop
                log.warning(f"frame dropped: {type(exc).__name__}: {exc}")
            # hold the configured rate; the newest frame wins when we come back
            slack = period - (time.time() - t0)
            if slack > 0:
                self._stop.wait(slack)

    def _dispatch(self, bgr, b64):
        h, w = bgr.shape[:2]
        overlay = []

        tags = self._det.april_tags(bgr)
        self.scanner.on_apriltag({"detections": tags})
        for d in tags:
            overlay.append(self._box(d["bbox"], f"tag {d['id']}", 1.0,
                                     ROUTE_COLOR_BY_ID.get(d["id"], "")))

        images = self._det.mission_images(bgr, exclude=[d["bbox"] for d in tags])
        self.mission_scanner.on_detections({"detections": images})
        for d in images:
            overlay.append(self._box(d["bbox"], d["label"], d["confidence"],
                                     MISSION_COLOR.get(d["label"], "")))

        if self.want_yolo:
            found = self._det.yolo(bgr)
            self.scanner.on_yolo({"detections": found})
            for d in found:
                overlay.append(self._box(d["bbox"], d["class_name"], d["confidence"],
                                         YOLO_COLOR.get(d["class_name"], "")))

        # overlay first, then the frame it belongs to: the <img> load event
        # redraws, so by then the matching boxes are already in hand.
        self.ctx.bus.emit("vision_overlay", {"w": w, "h": h, "dets": overlay})
        self.ctx.bus.emit("camera_frame", f"data:image/jpeg;base64,{b64}")

    @staticmethod
    def _box(bbox, label, conf, color):
        x, y, bw, bh = bbox
        return {"x": int(x), "y": int(y), "w": int(bw), "h": int(bh),
                "label": str(label), "conf": float(conf), "color": color}

    def stop(self):
        self._stop.set()
        self._wake.set()
