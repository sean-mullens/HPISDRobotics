"""Flight recorder: one folder per flight, so a bad hover gets replayed instead of guessed at.

flight_logs/YYYYMMDD-HHMMSS/
  video.mp4   down camera with the controller's view burned in: tag boxes,
              CMD (yellow: where the setpoint pulls) and PX4 VEL (cyan) arrows,
              state, height + where it came from, tag error, setpoint, aiding
  ticks.csv   every PX4 pose update (~20 Hz): px4_raw_offboard's flight_tick
  tags.csv    one row per tag sighting - flight_check.py reads this
  wifi.csv    once a second: Wi-Fi signal, noise, link rate + ping delay/loss to the drone (wifi_log.py)
  events.txt  the whole backend log for the flight: buttons, commands, acks,
              state changes, failsafe flags, aborts
  *.ulg       PX4's own log of the flight, pulled off its SD card over MAVLink FTP
              once the recording closes (get_ulogs.pull) - needs DEXI Wi-Fi

Starts with the setpoint stream (Prepare / Arm / Hover test / Fly) or with arming
(the RC too: a pilot takeoff before a mid-air Fly route), keeps rolling while armed,
TAIL_S after the stream stops on the ground and DISARM_TAIL_S after disarm. The Record button (rec_toggle) opens one by hand that stays open
until pressed again, and also stops an automatic one early. It only listens to the bus, and all file work runs on its own
thread so the vision worker never waits on the video encoder.
"""
import base64
import csv
import logging
import queue
import re
import threading
import time
from collections import deque
from pathlib import Path

from config import ONBOARD
from logsetup import get_logger

try:
    import cv2
    import numpy as np
except ImportError:             # no vision deps -> text logs only
    cv2 = None

log = get_logger("rec")

# ------==== [RECORDER SETTINGS] ====------
FLIGHT_LOG_DIR = Path(__file__).resolve().parent / "flight_logs"
VIDEO_FPS = 10.0              # camera runs ~10 fps; a stalled feed repeats its last frame so video time = wall time
TAIL_S = 20.0                 # keep recording this long after the stream stops (the descent)
DISARM_TAIL_S = 2.0           # ...but stop this soon after PX4 says disarmed
VIDEO_WIDTH = 640 if ONBOARD else 0   # Nov 23: software mp4 encode on the CM4 shares the CPU with the flight loop. 0 = camera size
PREROLL_S = 60.0              # log lines from before the stream started that go in events.txt too (button, arm tries)
LIVE_LOG_SKIP = ("vision performance",)   # already on the camera header; would bury the live log
# -----------------------------------------
TOPICS = {"ro_control", "ro_armed", "camera_frame", "vision_overlay", "flight_arrows", "flight_tick", "tag_fix", "wifi"}
YELLOW, CYAN, GREEN, WHITE = (63, 210, 255), (255, 216, 63), (80, 220, 80), (255, 255, 255)   # BGR
ROOT_LOG = logging.getLogger("dexi")


class LogTap(logging.Handler):
    """Every backend log line: INFO+ to the debug page's live log (topic log_line),
    everything to the open flight's events.txt, and a pre-roll kept while idle so
    the button press and arm attempts that started a flight land in its file too."""

    def __init__(self, bus):
        super().__init__(logging.DEBUG)
        self.bus = bus
        self.file = None
        self.recent = deque(maxlen=400)         # (wall time, line) while no flight is open
        self.setFormatter(logging.Formatter("%(asctime)s.%(msecs)03d [%(name)s] %(message)s", "%H:%M:%S"))

    def emit(self, record):                     # logging holds self.lock around this
        line = self.format(record)
        if self.file:
            self.file.write(line + "\n")
        else:
            self.recent.append((record.created, line))
        # dexi.bus logs subscriber errors from inside Bus.emit - forwarding those could loop
        if (record.levelno >= logging.INFO and record.name != "dexi.bus"
                and not any(skip in line for skip in LIVE_LOG_SKIP)):
            self.bus.emit("log_line", line.replace("[dexi.", "["))

    def attach(self, path):
        with self.lock:
            self.file = open(path, "w", buffering=1)
            cutoff = time.time() - PREROLL_S
            self.file.write("".join(f"{line}\n" for created, line in self.recent if created >= cutoff))
            self.file.write("---- recording starts ----\n")
            self.recent.clear()

    def detach(self):
        with self.lock:
            if self.file:
                self.file.close()
            self.file = None


class Recorder:
    name = "Recorder"
    ENABLED = True

    def __init__(self, bus, root=None):
        self.bus = bus
        self.root = Path(root or FLIGHT_LOG_DIR)
        self.dir = None                 # open session folder, None = idle
        self._manual = False            # opened by the Record button: ignores the stream-stop tail
        self._streaming = self._armed = False   # setpoint stream running / PX4 armed (by us or the RC)
        self._q = queue.Queue(maxsize=500)
        self._thread = None
        self._log = LogTap(bus)
        bus.on("*", self._on_bus)
        bus.emit("rec_status", "idle")

    def start(self):
        ROOT_LOG.addHandler(self._log)
        self._thread = threading.Thread(target=self._worker, daemon=True)
        self._thread.start()

    def stop(self):
        """Shutdown: close the files now, or the mp4 is unplayable (no index)."""
        if self._thread and self._thread.is_alive():
            self._q.put(("_stop", None, 0.0))
            self._thread.join(5)
        ROOT_LOG.removeHandler(self._log)

    def toggle(self):
        """Record button. Queued so all file work stays on the worker thread."""
        self._q.put(("_toggle", None, time.monotonic()))

    def _on_bus(self, topic, value):
        if topic in TOPICS:
            try:
                self._q.put_nowait((topic, value, time.monotonic()))
            except queue.Full:
                pass                    # never block a flow; a dropped frame shows up as a repeat

    def _worker(self):
        while True:
            try:
                topic, value, t = self._q.get(timeout=0.5)
            except queue.Empty:
                topic, value, t = None, None, time.monotonic()
            if topic == "_stop":
                return self._close()
            try:
                self._handle(topic, value, t)
            except Exception as exc:    # a recorder bug must not stop the recording
                log.warning(f"recorder: {type(exc).__name__}: {exc}")

    def _handle(self, topic, value, t):
        now = time.monotonic()
        if topic == "_toggle":
            if self.dir is not None:
                return self._close()
            self._open()
            self._manual = True
        # flying = our stream OR armed: Dec 3 pilot takes off on RC, Fly route mid-air - the takeoff and handover go on tape too
        started = False
        if topic == "ro_control":
            started, self._streaming = value == "streaming" and not self._streaming, value == "streaming"
            if not self._streaming and self.dir is not None and self._stop_at is None and not self._manual and not self._armed:
                self._stop_at = now + TAIL_S
        elif topic == "ro_armed":            # emitted on every mode message: act on the change only (Record can stop one mid-air)
            was, self._armed = self._armed, value is True
            started = self._armed and not was
            if was and not self._armed and self.dir is not None and not self._manual and not self._streaming:
                self._stop_at = min(self._stop_at or now + DISARM_TAIL_S, now + DISARM_TAIL_S)
        if started:
            self._stop_at = None
            if self.dir is None:
                self._open()
        if self.dir is None:
            return
        if self._stop_at is not None and now >= self._stop_at:
            return self._close()
        if topic == "flight_tick":
            self._tick = value
            self._row("ticks", value)
        elif topic == "tag_fix":
            self._row("tags", value)
        elif topic == "wifi":           # 1 Hz, also while PX4 telemetry is stalled - that's when it matters
            self._row("wifi", value)
        elif topic == "vision_overlay":
            self._overlay = value
        elif topic == "flight_arrows":
            self._arrows = value
        elif topic == "camera_frame":
            self._frame(value, t)
        if now - self._status_at >= 1.0:
            self._status_at = now
            self.bus.emit("rec_status", f"REC {now - self._t0:.0f} s · {self.dir.name}")

    # -- session -----------------------------------------------------------
    def _open(self):
        self.dir = self.root / time.strftime("%Y%m%d-%H%M%S")
        self.dir.mkdir(parents=True, exist_ok=True)
        self._t0 = self._status_at = time.monotonic()
        self._stop_at = None
        self._manual = False
        self._files = {}                # csv name -> (file, DictWriter)
        self._video = None
        self._frames = 0
        self._last_img = None
        self._tick, self._overlay, self._arrows = {}, None, None
        self._log.attach(self.dir / "events.txt")
        log.info(f"recording flight -> {self.dir}")
        self.bus.emit("rec_status", f"REC 0 s · {self.dir.name}")

    def _close(self):
        if self.dir is None:
            return
        log.info(f"flight recorded: {self.dir} ({self._frames} video frames, {time.monotonic() - self._t0:.0f} s)")
        if self._video is not None:
            self._video.release()
        for f, _ in self._files.values():
            f.close()
        self._log.detach()
        self.bus.emit("rec_status", f"saved {self.dir.name}")
        threading.Thread(target=pull_ulogs, args=(self.dir,), daemon=True).start()
        self.dir = None

    def _row(self, name, row):
        if name not in self._files:
            f = open(self.dir / f"{name}.csv", "w", newline="", buffering=1)   # line-buffered: a crash keeps the rows
            writer = csv.DictWriter(f, fieldnames=list(row), extrasaction="ignore")
            writer.writeheader()
            self._files[name] = (f, writer)
        self._files[name][1].writerow(row)

    # -- video -------------------------------------------------------------
    def _frame(self, data_url, t):
        if cv2 is None:
            return
        jpeg = base64.b64decode(data_url.split(",", 1)[-1])
        img = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        if img is None:
            return
        if VIDEO_WIDTH and img.shape[1] > VIDEO_WIDTH:
            img = cv2.resize(img, (VIDEO_WIDTH, img.shape[0] * VIDEO_WIDTH // img.shape[1]), interpolation=cv2.INTER_AREA)
        if self._video is None:
            self._size = img.shape[1::-1]
        if img.shape[1::-1] != self._size:
            img = cv2.resize(img, self._size)
        img = self._hud(img, t)
        if self._video is None:
            for codec in ("avc1", "mp4v"):      # avc1 plays in QuickTime + browsers; mp4v as a fallback
                self._video = cv2.VideoWriter(str(self.dir / "video.mp4"), cv2.VideoWriter_fourcc(*codec),
                                              VIDEO_FPS, img.shape[1::-1])
                if self._video.isOpened():
                    break
            self._v0 = t
        due = int((t - self._v0) * VIDEO_FPS)
        if self._frames > due:
            return                              # feed faster than VIDEO_FPS - drop, keep video time = wall time
        while self._last_img is not None and self._frames < due:
            self._video.write(self._last_img)   # feed stalled: hold the last picture for the gap
            self._frames += 1
        self._video.write(img)
        self._frames += 1
        self._last_img = img

    def _hud(self, img, t):
        """Same picture as the debug page overlay, plus the numbers behind it in a
        strip below the frame - text over the picture would hide a drifting tag."""
        h, w = img.shape[:2]
        s = max(1.0, w / 800)
        cx, cy = w // 2, h // 2
        font = cv2.FONT_HERSHEY_SIMPLEX
        cv2.drawMarker(img, (cx, cy), WHITE, cv2.MARKER_CROSS, int(24 * s), 1)
        ov = self._overlay or {}
        k = w / ov["w"] if ov.get("w", 1) > 1 else 1.0
        for d in ov.get("dets", []):
            x, y, bw, bh = (int(d[key] * k) for key in ("x", "y", "w", "h"))
            cv2.rectangle(img, (x, y), (x + bw, y + bh), GREEN, max(1, int(2 * s)))
            cv2.line(img, (cx, cy), (x + bw // 2, y + bh // 2), GREEN, 1)
            cv2.putText(img, d.get("label", ""), (x, max(12, y - 5)), font, 0.5 * s, GREEN, 1, cv2.LINE_AA)
        reach = 0.4 * min(w, h)
        for key, color, label in (("cmd", YELLOW, "CMD"), ("vel", CYAN, "PX4 VEL")):
            a = (self._arrows or {}).get(key)
            if a:
                end = (int(cx + a[0] * reach), int(cy + a[1] * reach))
                cv2.arrowedLine(img, (cx, cy), end, color, max(1, int(3 * s)), cv2.LINE_AA, tipLength=0.12)
                cv2.putText(img, label, (end[0] + 6, end[1]), font, 0.5 * s, color, 1, cv2.LINE_AA)

        tk = self._tick or {}

        def n(key, fmt="+.2f", scale=1.0):
            v = tk.get(key)
            return format(v * scale, fmt) if isinstance(v, (int, float)) else "-"

        wall = time.time() - (time.monotonic() - t)
        lines = [
            f"{time.strftime('%H:%M:%S', time.localtime(wall))}.{int(wall % 1 * 1000):03d}  +{t - self._t0:.1f}s  "
            f"{tk.get('mode', '-')}  {'ARMED' if tk.get('armed') else 'disarmed'}  {'stream' if tk.get('stream') else ''}",
            f"state: {tk.get('state', '')}",
            f"settle: {tk.get('settle', '')}",
            f"alt {n('alt', '.2f')} m ({tk.get('alt_src', '-')})  z {n('z')}  sp_z {n('sp_z')}  pos age {n('pos_age', '.2f')}s",
            f"tag {tk.get('tag', '-')}: err {n('tag_err', '.0f', 100)} cm  fwd {n('tag_fwd')} right {n('tag_right')}"
            f"  age {n('tag_age', '.2f')}s",
            f"push N {n('push_n')} E {n('push_e')}   vel N {n('vx')} E {n('vy')} D {n('vz')}",
            f"att r {n('roll', '+.1f')} p {n('pitch', '+.1f')} y {n('yaw', '+.0f')}  rate {n('rate_max', '.0f')}"
            f"  resets {tk.get('resets', '-')}  valid {tk.get('pos_valid', '-')}",
            f"aid: {tk.get('aiding') or '-'}",
        ]
        size, gap = 0.45 * s, int(17 * s)
        img = cv2.copyMakeBorder(img, 0, gap * len(lines) + 8, 0, 0, cv2.BORDER_CONSTANT, value=(20, 20, 20))
        for i, line in enumerate(lines):
            cv2.putText(img, line[:110], (6, h + gap * (i + 1)), font, size, WHITE, 1, cv2.LINE_AA)
        return img


ULOG_LINE = re.compile(r"\[logger\] (/fs/microsd/\S+\.ulg)")
ULOG_WAIT_S = 2.0               # PX4 closes the file on disarm; the recording already ran DISARM_TAIL_S past that
ULOG_TRIES = 4                  # Nov 12 every pull failed once and gave up: still ARMED (18:34), Errno 49/51 Wi-Fi blips (19:01, 19:14)
ULOG_RETRY_S = 10.0             # between tries


def pull_ulogs(folder):
    """PX4's .ulg for this flight -> the flight folder. Names come from the '[logger] ...ulg' line PX4 sends on arming."""
    try:
        events = (folder / "events.txt").read_text(errors="replace")
    except OSError:
        return
    paths = sorted(set(ULOG_LINE.findall(events)))
    # Nov 11: no "[logger]" line all day (PX4 only sends its text to a connected ground station - no QGC, no line), so not
    # one flight got its ulog. No name -> take whatever PX4 started logging while this recording ran (names = UTC time of day)
    window = None if paths or "armed: True" not in events else (time.mktime(time.strptime(folder.name, "%Y%m%d-%H%M%S")), time.time())
    if not paths and not window:
        return
    time.sleep(ULOG_WAIT_S)
    for attempt in range(1, ULOG_TRIES + 1):
        try:
            import get_ulogs              # Dexi/ - main.py puts it on sys.path
            got = get_ulogs.pull(paths, folder, say=log.info, window=window)
            if len(got) < len(paths):
                log.warning(f"PX4 logs: got {len(got)}/{len(paths)} for {folder.name} - by hand: cd Dexi && python3 get_ulogs.py <name>")
            return
        except Exception as exc:          # no Wi-Fi to the drone, still armed, pymavlink missing... the flight's other files are fine
            last = attempt == ULOG_TRIES
            log.warning(f"PX4 log pull for {folder.name} try {attempt}/{ULOG_TRIES} failed: {type(exc).__name__}: {exc}"
                        + (" - next flight's pull picks it up (or by hand: cd Dexi && python3 get_ulogs.py --list)" if last else f" - again in {ULOG_RETRY_S:.0f} s"))
            if last or isinstance(exc, ImportError):
                return
            time.sleep(ULOG_RETRY_S)
