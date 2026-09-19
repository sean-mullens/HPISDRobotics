"""Detectors for everything DEXI-5 has to recognise in the 2026 game.

Runs on the LAPTOP, on the camera frames that already arrive over rosbridge -
the Pi needs no extra nodes, packages or CPU. Three detectors:

  april_tags()     tag36h11 via cv2.aruco. Confirmed against the Game Manual's
                   own Figure 13: OpenCV decodes IDs 0-3 straight out of it.
  mission_images() the Barrel/Barn icons (template match + hue gate) and the
                   Bridge images (geometric - count the white bars).
  yolo()           optional, ultralytics. The manual's animal/vehicle classes
                   are all COCO classes, so stock yolov8n covers them.

Each returns the same dict shape the ROS topics would have delivered, so the
flow modules downstream do not care where the detections came from, plus a
`bbox` the dashboard draws.

CALIBRATION: ICON_SCALES bounds how big the printed icon can appear, which
depends on your flight height. ICON_MIN_SCORE / BRIDGE_MIN_FILL are the
accept thresholds - lower them if the field lighting is dimmer than the
manual's clean renders.
"""
import pathlib

import cv2
import numpy as np

from logsetup import get_logger

log = get_logger("vision")

TEMPLATES = pathlib.Path(__file__).resolve().parent / "templates"

# --- calibration knobs --------------------------------------------------------
ICON_SCALES = [0.35, 0.5, 0.7, 0.9, 1.1]  # template scale sweep
ICON_MIN_PX = 40             # ignore matches smaller than this - at icon
                             # scales below ~40px anything vaguely textured scores
ICON_NCC_FLOOR = 0.25        # below this the patch isn't worth a colour check
ICON_MIN_SCORE = 0.50        # floor on the COMBINED score (see _icon_matches)
HUE_WEIGHT = 0.45            # how much the colour check moves the final score
BRIDGE_MIN_AREA = 900        # px, smallest dark disc worth inspecting
# contour area / bounding-box area. A circle is pi/4 = 0.785; a SQUARE is 1.0,
# which is how an April Tag sneaks in - it is a black square full of white bars.
# Bounding above is what keeps tags out of the bridge reader.
BRIDGE_FILL = (0.62, 0.92)
BRIDGE_MIN_BAR = 0.04        # a 'bar' narrower than 4% of the disc is an edge sliver
APRILTAG_FAMILY = cv2.aruco.DICT_APRILTAG_36h11

ICON_LABELS = ["wheat", "water", "gasoline", "toxic_fluid"]
# The manual's YOLO targets (all COCO classes, so stock weights cover them).
YOLO_KEEP = {"truck", "car", "motorcycle", "cat", "bird", "dog"}


def _overlaps(a, b, frac=0.4):
    """True if `a` and `b` share more than `frac` of a's area."""
    ax, ay, aw, ah = a; bx, by, bw, bh = b
    ix = max(0, min(ax + aw, bx + bw) - max(ax, bx))
    iy = max(0, min(ay + ah, by + bh) - max(ay, by))
    return aw * ah > 0 and (ix * iy) / float(aw * ah) > frac


def _suppress(dets, frac=0.5):
    """One printed image is one answer. Two templates matching the same patch
    means the weaker one is wrong, so keep the best per overlapping region."""
    kept = []
    for d in sorted(dets, key=lambda d: -d["confidence"]):
        if not any(_overlaps(d["bbox"], k["bbox"], frac) for k in kept):
            kept.append(d)
    return kept


def _hue_hist(bgr, mask=None):
    hsv = cv2.cvtColor(bgr, cv2.COLOR_BGR2HSV)
    # weight by saturation so the white card around each icon doesn't dominate
    sat = hsv[:, :, 1]
    m = (sat > 60).astype(np.uint8) * 255
    if mask is not None:
        m = cv2.bitwise_and(m, mask)
    h = cv2.calcHist([hsv], [0], m, [24], [0, 180])
    total = h.sum()
    return (h / total).flatten() if total else np.zeros(24, np.float32)


class _Icon:
    def __init__(self, path):
        self.label = path.stem
        bgr = cv2.imread(str(path))
        if bgr is None:
            raise FileNotFoundError(path)
        self.gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        self.hue = _hue_hist(bgr)


class Detector:
    def __init__(self):
        self._icons = []
        for label in ICON_LABELS:
            p = TEMPLATES / f"{label}.png"
            if p.exists():
                self._icons.append(_Icon(p))
            else:
                log.warning(f"missing template {p}")
        log.info(f"templates: {[i.label for i in self._icons]}  "
                 f"apriltag family: tag36h11")
        self._aruco = cv2.aruco.ArucoDetector(
            cv2.aruco.getPredefinedDictionary(APRILTAG_FAMILY),
            cv2.aruco.DetectorParameters())
        self._yolo = None
        self._yolo_tried = False

    # -- April Tags ------------------------------------------------------
    def april_tags(self, bgr):
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        corners, ids, _ = self._aruco.detectMarkers(gray)
        out = []
        if ids is None:
            return out
        for c, i in zip(corners, ids.flatten()):
            pts = c.reshape(4, 2)
            x, y, w, h = cv2.boundingRect(pts.astype(np.int32))
            out.append({"id": int(i), "confidence": 1.0, "bbox": [x, y, w, h]})
        return out

    # -- Bridge images: count the white bars on the black disc -----------
    def _bridge_images(self, bgr, gray):
        out = []
        # the discs are near-black on a light bridge deck
        _, dark = cv2.threshold(gray, 90, 255, cv2.THRESH_BINARY_INV)
        dark = cv2.morphologyEx(dark, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
        contours, _ = cv2.findContours(dark, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        for c in contours:
            area = cv2.contourArea(c)
            if area < BRIDGE_MIN_AREA:
                continue
            x, y, w, h = cv2.boundingRect(c)
            if w == 0 or h == 0 or not 0.6 < w / h < 1.7:      # roughly round
                continue
            fill = area / float(w * h)
            if not BRIDGE_FILL[0] <= fill <= BRIDGE_FILL[1]:
                continue
            # only look INSIDE the disc: the bounding box corners are background,
            # and bright background reads as a bar at the rim.
            mask = np.zeros(gray.shape, np.uint8)
            cv2.drawContours(mask, [c], -1, 255, -1)
            mask = cv2.erode(mask, np.ones((3, 3), np.uint8))[y:y + h, x:x + w]
            roi = gray[y:y + h, x:x + w]
            _, bars = cv2.threshold(roi, 150, 255, cv2.THRESH_BINARY)
            bars = cv2.bitwise_and(bars, mask)
            band = bars[int(h * 0.35):int(h * 0.65), :]
            if band.size == 0:
                continue
            col = band.mean(axis=0) > 127
            widths, cur, prev = [], 0, False
            for v in col:
                if v:
                    cur += 1
                elif prev:
                    widths.append(cur); cur = 0
                prev = v
            if prev:
                widths.append(cur)
            widths = [n for n in widths if n >= max(2, BRIDGE_MIN_BAR * w)]
            runs = len(widths)
            if runs not in (1, 2, 3):
                continue
            # a clean read has evenly-sized bars; ragged ones score lower
            evenness = min(widths) / max(widths) if max(widths) else 0.0
            conf = round(float(min(1.0, fill) * (0.6 + 0.4 * evenness)), 3)
            out.append({"label": f"bridge_{runs}", "confidence": conf,
                        "bbox": [x, y, w, h]})
        return out

    # -- Barrel / Barn icons: multi-scale NCC + a hue sanity check -------
    def _icon_matches(self, bgr, gray, exclude=()):
        out = []
        H, W = gray.shape[:2]
        for icon in self._icons:
            best = (0.0, None)
            for s in ICON_SCALES:
                t = cv2.resize(icon.gray, None, fx=s, fy=s,
                               interpolation=cv2.INTER_AREA)
                th, tw = t.shape[:2]
                if th < ICON_MIN_PX or tw < ICON_MIN_PX or th > H or tw > W:
                    continue
                res = cv2.matchTemplate(gray, t, cv2.TM_CCOEFF_NORMED)
                _, mx, _, loc = cv2.minMaxLoc(res)
                if mx > best[0]:
                    best = (float(mx), (loc[0], loc[1], tw, th))
            score, box = best
            if box is None or score < ICON_NCC_FLOOR:
                continue
            if any(_overlaps(box, e) for e in exclude):   # that's an April Tag
                continue
            # Greyscale NCC alone cannot do this job: the water icon is mostly
            # white (12% ink) so its TRUE match only reaches ~0.41, while
            # gasoline's FALSE match on the same patch reaches ~0.44. Hue is
            # what separates them, so the floor goes on the COMBINED score -
            # filtering on raw NCC first would have thrown water away.
            x, y, w, h = box
            patch_hue = _hue_hist(bgr[y:y + h, x:x + w])
            hue_sim = max(0.0, float(cv2.compareHist(
                icon.hue.astype(np.float32), patch_hue.astype(np.float32),
                cv2.HISTCMP_CORREL)))
            conf = round(score * (1 - HUE_WEIGHT) + hue_sim * HUE_WEIGHT, 3)
            if conf < ICON_MIN_SCORE:
                continue
            out.append({"label": icon.label, "confidence": conf, "bbox": list(box)})
        return out

    def mission_images(self, bgr, exclude=()):
        """`exclude` takes April Tag bboxes: a tag is a dense black-and-white
        patch that template matching is happy to call an icon."""
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        found = (self._bridge_images(bgr, gray)
                 + self._icon_matches(bgr, gray, exclude))
        return _suppress(found)

    # -- YOLO (optional) --------------------------------------------------
    def yolo(self, bgr):
        if self._yolo is None:
            if self._yolo_tried:
                return []
            self._yolo_tried = True
            try:
                from ultralytics import YOLO
                self._yolo = YOLO("yolov8n.pt")
                log.info("YOLO: ultralytics yolov8n loaded")
            except Exception as exc:
                log.info(f"YOLO unavailable ({type(exc).__name__}: {exc}); "
                         "pip install ultralytics to enable it")
                return []
        try:
            res = self._yolo.predict(bgr, verbose=False)[0]
        except Exception as exc:
            log.warning(f"YOLO predict failed: {exc}")
            return []
        out = []
        for b in res.boxes:
            name = res.names[int(b.cls)]
            if name not in YOLO_KEEP:
                continue
            x1, y1, x2, y2 = (int(v) for v in b.xyxy[0])
            out.append({"class_name": name, "confidence": round(float(b.conf), 3),
                        "bbox": [x1, y1, x2 - x1, y2 - y1]})
        return out


def decode_jpeg(data):
    """base64-less raw JPEG bytes -> BGR ndarray, or None."""
    arr = np.frombuffer(data, np.uint8)
    return cv2.imdecode(arr, cv2.IMREAD_COLOR)
