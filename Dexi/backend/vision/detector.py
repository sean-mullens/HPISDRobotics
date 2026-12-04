"""Detectors for everything DEXI-5 has to recognise in the 2026 game.

Runs on the LAPTOP, on the camera frames that already arrive over rosbridge -
the Pi needs no extra nodes, packages or CPU. Three detectors:

  april_tags()     tag36h11 via cv2.aruco. Confirmed against the Game Manual's
                   own Figure 13: OpenCV decodes IDs 0-3 straight out of it.
  mission_images() the Barrel/Barn icons (ORB) and the Bridge
                   images (geometric - count the white bars).

Everything runs on GREYSCALE. Camera white balance drifts, so colour was the
least reliable cue we had - the icons are told apart by shape alone.

Each returns the same dict shape the ROS topics would have delivered, plus a
`bbox` the dashboard draws.

CALIBRATION: MISSION_MIN_SCORE and the geometry floors are deliberately kept
here. Real cameras drift, so tune them against field recordings, not the clean
manual crops.
"""
import pathlib

import cv2
import numpy as np

from logsetup import get_logger

log = get_logger("vision")

TEMPLATES = pathlib.Path(__file__).resolve().parent / "templates"

# --- calibration knobs --------------------------------------------------------
MISSION_MIN_SCORE = 0.55     # lower finds weaker targets but risks a wrong LED
MISSION_MIN_PX = 36          # smaller graphics do not leave enough reliable detail
ORB_FEATURES = 800           # enough for 720p without wasting time on grass texture
ORB_RATIO = 0.75             # Lowe ratio; lower is stricter
ORB_MIN_MATCHES = 8
ORB_MIN_INLIERS = 6
ORB_MIN_INLIER_RATIO = 0.45
RANSAC_ITERS = 200
# motion blur kills ORB corners, so each icon template also gets pre-streaked
# copies (px on the ~115px template, x 4 directions) - a blurred frame then has a
# blurred template to match. Longer streaks catch faster motion but cost startup
# and a little per-frame matching; () turns it off.
ICON_BLUR_PX = (8, 16, 24)
ICON_BLUR_ANGLES = (0, 45, 90, 135)
BRIDGE_MIN_AREA = 500        # px, smallest dark disc worth inspecting
# contour area / bounding-box area. A circle is pi/4 = 0.785; a SQUARE is 1.0,
# which is how an April Tag sneaks in - it is a black square full of white bars.
# Bounding above is what keeps tags out of the bridge reader.
BRIDGE_FILL = (0.62, 0.92)
BRIDGE_BAR_AREA = (0.004, 0.16)  # fraction of disc occupied by one white bar
# motion blur smears the white bars grey, so the bar cut-off sits halfway between
# the disc's dark floor and its brightest bar instead of a fixed 150. Below this
# much contrast the disc really is empty -> blackout.
BRIDGE_BAR_CONTRAST = 40
BRIDGE_BAR_MAX_WIDTH = 0.18   # a bar is ~0.05 of the disc; two blurred together ~0.30
BRIDGE_RIM = 0.24             # fraction of disc width ignored at the edge (0.12 per side)
APRILTAG_FAMILY = cv2.aruco.DICT_APRILTAG_36h11
# a blurred tag edge is a wide grey ramp; bigger threshold windows still find it
APRILTAG_WIN_MAX = 53        # OpenCV default 23
APRILTAG_WIN_STEP = 8        # OpenCV default 10
# tag confidence: OpenCV only says found / not found, so every tag read 100%. We re-read the tag's
# cells ourselves - how cleanly each one is black or white (AprilTag's "decision margin" idea),
# docked for every bit OpenCV had to error-correct. Nov 6 on recorded flights: still hovers 0.9+,
# blurred passes 0.1-0.5. Synthetic: clean 0.96, 1.5 px blur 0.49
APRILTAG_CELLS = 8           # 36h11 = 6x6 data cells inside a 1-cell black ring
APRILTAG_CELL_PX = 8         # each cell resampled to this; only the middle half is read (edges are blur)
APRILTAG_BAD_BITS_ZERO = 6   # this many wrong bits = 0% (OpenCV corrects up to 5 for 36h11)
# glare: over the dark floor mats the camera brightens until the white paper saturates and bleeds over the
# tag's black (Nov 12 18:33: "black" read 170, floor 124, paper 253 - 3 of 42 frames decoded). Paper is the
# only thing that bright, so everything more than this far under the brightest pixel is called black.
# Same 42 frames: 8 -> 24, 15 -> 13, 25 -> 6. 0 false tags on the 150 tagless frames. 0 turns it off
APRILTAG_GLARE_DROP = 8

ICON_LABELS = ["wheat", "water", "gasoline", "toxic_fluid"]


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


def _gray(img):
    """Detectors take grey; a colour frame (tests, fake camera) is converted once."""
    return img if img.ndim == 2 else cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)


def _streak(gray, length, angle):
    """Linear motion blur: `length` px along `angle` degrees."""
    k = np.zeros((length, length), np.float32)
    k[length // 2, :] = 1
    centre = (length / 2 - 0.5, length / 2 - 0.5)
    k = cv2.warpAffine(k, cv2.getRotationMatrix2D(centre, angle, 1), (length, length))
    return cv2.filter2D(gray, -1, k / k.sum(), borderType=cv2.BORDER_REPLICATE)


class _Icon:
    def __init__(self, gray, orb, label):
        self.label = label
        self.gray = gray
        self.keypoints, self.descriptors = orb.detectAndCompute(gray, None)


class Detector:
    def __init__(self):
        self._orb = cv2.ORB_create(
            nfeatures=ORB_FEATURES, edgeThreshold=10, patchSize=21, fastThreshold=7)
        self._matcher = cv2.BFMatcher(cv2.NORM_HAMMING)
        self._icons = []
        # barrel and barn prints differ, so one label can have several:
        # water.png + water_barn.png both answer "water"
        for label in ICON_LABELS:
            paths = sorted(TEMPLATES.glob(f"{label}*.png"))
            if not paths:
                log.warning(f"missing template {TEMPLATES / label}.png")
            for p in paths:
                gray = cv2.imread(str(p), cv2.IMREAD_GRAYSCALE)
                if gray is None:
                    raise FileNotFoundError(p)
                views = [gray] + [_streak(gray, n, a)
                                  for n in ICON_BLUR_PX for a in ICON_BLUR_ANGLES]
                self._icons += [_Icon(v, self._orb, label) for v in views]
        log.info(f"templates: {[p.stem for p in sorted(TEMPLATES.glob('*.png'))]}  "
                 f"apriltag family: tag36h11")
        params = cv2.aruco.DetectorParameters()
        params.adaptiveThreshWinSizeMax = APRILTAG_WIN_MAX
        params.adaptiveThreshWinSizeStep = APRILTAG_WIN_STEP
        self._tag_dict = cv2.aruco.getPredefinedDictionary(APRILTAG_FAMILY)
        self._aruco = cv2.aruco.ArucoDetector(self._tag_dict, params)

    # -- April Tags ------------------------------------------------------
    def april_tags(self, img):
        gray = _gray(img)
        corners, ids, _ = self._aruco.detectMarkers(gray)
        scale = 1.0
        if ids is None:
            # half size halves the motion streak too; a quarter of the pixels, so cheap
            scale = 0.5
            corners, ids, _ = self._aruco.detectMarkers(
                cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA))
        if ids is None and APRILTAG_GLARE_DROP:
            scale = 1.0
            corners, ids, _ = self._aruco.detectMarkers(
                np.where(gray >= int(gray.max()) - APRILTAG_GLARE_DROP, 255, gray // 2).astype(np.uint8))
        out = []
        if ids is None:
            return out
        for c, i in zip(corners, ids.flatten()):
            pts = c.reshape(4, 2) / scale
            x, y, w, h = cv2.boundingRect(pts.astype(np.int32))
            # side + centre from the corners: the bbox grows up to 1.41x when the tag turns,
            # and the route uses side as a ruler (known printed size -> metres per pixel)
            side = float(np.mean(np.linalg.norm(pts - np.roll(pts, 1, axis=0), axis=1)))
            confidence, margin, bad_bits = self._tag_confidence(gray, pts, int(i))
            out.append({"id": int(i), "confidence": confidence, "margin": margin, "bad_bits": bad_bits,
                        "bbox": [x, y, w, h], "side": side, "center": pts.mean(axis=0).tolist(), "corners": pts.tolist()})
        return out

    def _tag_confidence(self, gray, pts, tag_id):
        """(confidence 0-1, mean cell margin 0-1, wrong bits) for a tag OpenCV already decoded."""
        n, k = APRILTAG_CELLS, APRILTAG_CELL_PX
        square = np.float32([[0, 0], [n * k, 0], [n * k, n * k], [0, n * k]])
        warp = cv2.warpPerspective(gray, cv2.getPerspectiveTransform(np.float32(pts), square), (n * k, n * k))
        cells = warp.astype(float).reshape(n, k, n, k)[:, k // 4:-k // 4, :, k // 4:-k // 4].mean(axis=(1, 3))
        ring, data = np.concatenate([cells[0], cells[-1], cells[1:-1, 0], cells[1:-1, -1]]), cells[1:-1, 1:-1]
        black, white = float(np.median(ring)), float(np.percentile(data, 90))
        if white - black < 1:
            return 0.0, 0.0, APRILTAG_BAD_BITS_ZERO
        middle = (black + white) / 2
        margin = float(np.clip(np.abs(data - middle) / ((white - black) / 2), 0, 1).mean())
        bits = (data > middle).astype(np.uint8)
        bad = int(self._tag_dict.getDistanceToId(bits, tag_id, True)) + int((ring > middle).sum())
        return round(max(0.0, margin * (1 - bad / APRILTAG_BAD_BITS_ZERO)), 3), round(margin, 3), bad

    # -- Bridge images: count the white bars on the black disc -----------
    def _bridge_images(self, gray):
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
            # only look INSIDE the disc: the bounding box corners are background.
            mask = np.zeros(gray.shape, np.uint8)
            cv2.drawContours(mask, [c], -1, 255, -1)
            # blur drags the light background into the rim as bright crescents that
            # count as bars; the real bars sit in the middle, so skip a wide rim
            rim = max(3, int(min(w, h) * BRIDGE_RIM) | 1)
            mask = cv2.erode(mask, cv2.getStructuringElement(
                cv2.MORPH_ELLIPSE, (rim, rim)))[y:y + h, x:x + w]
            roi = gray[y:y + h, x:x + w]
            inside = roi[mask > 0]
            if inside.size == 0:
                continue
            dark, bright = np.percentile(inside, (10, 99.5))
            empty = bright - dark < BRIDGE_BAR_CONTRAST
            _, bars = cv2.threshold(roi, (dark + bright) / 2, 255, cv2.THRESH_BINARY)
            bars = cv2.bitwise_and(bars, mask)
            bars = cv2.morphologyEx(bars, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
            bar_contours, _ = cv2.findContours(bars, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            bar_areas = []
            for bar in bar_contours:
                bar_area = cv2.contourArea(bar)
                rect = cv2.minAreaRect(bar)
                short, long = sorted(rect[1])
                area_frac = bar_area / area
                if short <= 0 or long < 0.2 * max(w, h) or short > BRIDGE_BAR_MAX_WIDTH * min(w, h):
                    continue
                if short / long > 0.45 or not BRIDGE_BAR_AREA[0] <= area_frac <= BRIDGE_BAR_AREA[1]:
                    continue
                bar_areas.append(bar_area)
            runs = 0 if empty else len(bar_areas)
            # bright ink we couldn't count is "unsure", never "blackout" - a wrong
            # answer lights the wrong LED, no answer just waits for a sharper frame
            if runs not in (0, 1, 2, 3) or (runs == 0 and not empty):
                continue
            evenness = min(bar_areas) / max(bar_areas) if bar_areas else 1.0
            conf = round(float(min(1.0, fill / 0.785) * (0.7 + 0.3 * evenness)), 3)
            label = "blackout" if runs == 0 else f"bridge_{runs}"
            out.append({"label": label, "confidence": conf,
                        "bbox": [x, y, w, h]})
        return out

    # -- Barrel / Barn icons: ORB homography on grey --------------------
    def _icon_matches(self, gray, min_score=MISSION_MIN_SCORE):
        out = []
        H, W = gray.shape[:2]
        scene_keypoints, scene_descriptors = self._orb.detectAndCompute(gray, None)
        if scene_descriptors is None:
            return out
        # cheap pass: which sharp/streaked copy of each label matches best. Only
        # that one pays for RANSAC - running it on every copy was 8x the cost.
        best = {}
        for icon in self._icons:
            if icon.descriptors is None:
                continue
            pairs = self._matcher.knnMatch(icon.descriptors, scene_descriptors, k=2)
            matches = [pair[0] for pair in pairs
                       if len(pair) == 2 and pair[0].distance < ORB_RATIO * pair[1].distance]
            if len(matches) >= ORB_MIN_MATCHES and len(matches) > len(best.get(icon.label, ((),))[0]):
                best[icon.label] = (matches, icon)

        for matches, icon in best.values():

            source = np.float32([icon.keypoints[m.queryIdx].pt for m in matches])
            target = np.float32([scene_keypoints[m.trainIdx].pt for m in matches])
            # we reject < ORB_MIN_INLIER_RATIO anyway; at 0.45, 200 tries find a real
            # match 99.5% of the time. The 2000 default burned 16 ms on bare floor.
            homography, inlier_mask = cv2.findHomography(
                source, target, cv2.RANSAC, 4.0, maxIters=RANSAC_ITERS, confidence=0.995)
            if homography is None or inlier_mask is None:
                continue
            inliers = int(inlier_mask.sum())
            inlier_ratio = inliers / len(matches)
            if inliers < ORB_MIN_INLIERS or inlier_ratio < ORB_MIN_INLIER_RATIO:
                continue

            th, tw = icon.gray.shape[:2]
            corners = np.float32([[[0, 0], [tw, 0], [tw, th], [0, th]]])
            quad = cv2.perspectiveTransform(corners, homography)[0]
            if not np.isfinite(quad).all() or not cv2.isContourConvex(quad.astype(np.float32)):
                continue
            area = abs(cv2.contourArea(quad))
            x, y, w, h = cv2.boundingRect(quad.astype(np.int32))
            short, long = sorted(cv2.minAreaRect(quad.astype(np.float32))[1])
            if min(w, h) < MISSION_MIN_PX or area < MISSION_MIN_PX ** 2:
                continue
            if short <= 0 or long / short > 2.2 or area > H * W * 0.25:
                continue
            margin_x, margin_y = W * 0.1, H * 0.1
            if (quad[:, 0].min() < -margin_x or quad[:, 0].max() > W + margin_x
                    or quad[:, 1].min() < -margin_y or quad[:, 1].max() > H + margin_y):
                continue

            support = min(1.0, inliers / 24.0)
            conf = round(0.65 * inlier_ratio + 0.35 * support, 3)
            if conf < min_score:
                continue
            out.append({"label": icon.label, "confidence": conf,
                        "bbox": [x, y, w, h]})
        return out

    def mission_images(self, img, min_score=MISSION_MIN_SCORE):
        """Only runs in mission mode, so no tag boxes to mask - a bare tag is
        kept out by BRIDGE_FILL and has no icon texture (test_dexi checks)."""
        gray = _gray(img)
        found = self._bridge_images(gray) + self._icon_matches(gray, min_score)
        return [d for d in _suppress(found) if d["confidence"] >= min_score]

def decode_jpeg(data):
    """base64-less raw JPEG bytes -> greyscale ndarray, or None. Decoding
    straight to grey also skips the colour conversion work."""
    arr = np.frombuffer(data, np.uint8)
    return cv2.imdecode(arr, cv2.IMREAD_GRAYSCALE)
