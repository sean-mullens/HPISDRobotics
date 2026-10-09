"""Does the camera agree with PX4? Reads a flight_logs/*.csv from the dashboard.

A floor tag never moves, so for every sighting

    PX4 position (at capture time) + yaw-rotated camera offset = the same point.

This fits that equation to the log: a 2x2 camera matrix A (should be identity -
anything else means rotation / mirror / scale settings are wrong) and the
residual camera delay tau (should be ~0: tag fixes already use the capture-time pose). Works on a props-off carry test
(Prepare, then walk the drone around tag 0) or a real hover. A carry test is
only good for direction: a disarmed PX4 under-reads and smooths velocity.

Run: .venv/bin/python backend/flight_check.py [flight folder | tags.csv]   (newest flight by default)
     .venv/bin/python backend/flight_check.py --selftest
"""
import csv
import math
import os
import sys
from pathlib import Path

# run with any python (IDE button, another project's venv): numpy lives in Dexi/.venv, so hop there
VENV_PYTHON = Path(__file__).resolve().parent.parent / ".venv" / "bin" / "python"
if (__name__ == "__main__" and VENV_PYTHON.exists()
        and Path(sys.prefix).resolve() != VENV_PYTHON.parent.parent.resolve()):
    os.execv(VENV_PYTHON, [str(VENV_PYTHON), __file__, *sys.argv[1:]])

import numpy as np

LOGS = Path(__file__).resolve().parent / "flight_logs"     # backend/flight_logs, where the recorder writes
LAGS = np.arange(-1.5, 1.501, 0.05)
MIN_ROWS = 40
MIN_SPREAD_M = 0.10      # the camera offset has to move this much (std) or A can't be told apart
POSE_FRESH_S = 0.25      # a sighting only counts if PX4's pose was this fresh - a frozen pose fakes "PX4 didn't move"


def load(path):
    with open(path) as f:
        rows = list(csv.DictReader(f))
    return {k: np.array([float(r[k]) for r in rows]) for k in ("t", "tag", "fwd", "right", "x", "y", "yaw")}, rows


def live_pose(path, rows):
    """Mask of sightings that had a live PX4 pose. New logs carry pos_age; older
    recorder folders are checked against ticks.csv (one row per pose update)."""
    if rows and "pos_age" in rows[0]:
        return np.array([float(r["pos_age"]) <= POSE_FRESH_S for r in rows])
    ticks = Path(path).with_name("ticks.csv")
    if not ticks.exists():
        return np.ones(len(rows), bool)
    with open(ticks) as f:
        tick_t = np.array(sorted(float(r["t"]) for r in csv.DictReader(f)))
    t = np.array([float(r["t"]) for r in rows])
    i = np.clip(np.searchsorted(tick_t, t), 1, max(1, len(tick_t) - 1))
    gap = np.minimum(np.abs(tick_t[i] - t), np.abs(tick_t[i - 1] - t)) if len(tick_t) > 1 else np.full(len(t), np.inf)
    return gap <= POSE_FRESH_S


def fit(d, lag):
    """Least squares for pos(t - lag) + R(yaw) A b = c. Returns (A, c, rms)."""
    t = d["t"] - lag
    x, y = np.interp(t, d["t"], d["x"]), np.interp(t, d["t"], d["y"])
    yaw = np.interp(t, d["t"], np.unwrap(d["yaw"]))
    cos, sin = np.cos(yaw), np.sin(yaw)
    rot = [[cos, -sin], [sin, cos]]            # body (fwd, right) -> NED (north, east)
    b = [d["fwd"], d["right"]]
    n = len(t)
    M = np.zeros((2 * n, 6))
    for row in range(2):                       # north equations, then east
        for j in range(2):
            for k in range(2):
                M[row * n:(row + 1) * n, 2 * j + k] = rot[row][j] * b[k]
        M[row * n:(row + 1) * n, 4 + row] = -1.0
    rhs = -np.concatenate([x, y])
    sol, *_ = np.linalg.lstsq(M, rhs, rcond=None)
    rms = math.sqrt(np.mean((M @ sol - rhs) ** 2) * 2)
    return sol[:4].reshape(2, 2), sol[4:], rms


def as_flown(d):
    """How much the tag estimate wanders with the settings that were live (A = I, no lag)."""
    yaw = d["yaw"]
    n = d["x"] + d["fwd"] * np.cos(yaw) - d["right"] * np.sin(yaw)
    e = d["y"] + d["fwd"] * np.sin(yaw) + d["right"] * np.cos(yaw)
    return math.sqrt(np.var(n) + np.var(e))


def decompose(A):
    mirror = np.linalg.det(A) < 0
    P = A @ np.diag([1, -1]) if mirror else A        # undo a right-axis flip first
    angle = math.degrees(math.atan2(P[1, 0] - P[0, 1], P[0, 0] + P[1, 1]))
    return math.sqrt(abs(np.linalg.det(A))), angle, mirror


def check(d, flown=True):
    """Returns (passed, lines). flown=False (never armed - a carry test): PX4
    holds its position estimate on the ground (2026-10-05: it reported 16% of the
    carry), so only the camera's direction is judged, not scale or timing."""
    lines = []
    if len(d["t"]) < MIN_ROWS:
        return False, [f"FAIL only {len(d['t'])} tag sightings - need {MIN_ROWS}+"]
    spread = math.sqrt(np.var(d["fwd"]) + np.var(d["right"]))
    if spread < MIN_SPREAD_M:
        return False, [f"FAIL tag barely moved in the image ({spread * 100:.0f} cm) - move/carry it around more"]
    moved = math.sqrt(np.var(d["x"]) + np.var(d["y"]))
    if moved < MIN_SPREAD_M:
        # the fit would still print a rotation/mirror, but it'd be fitting noise (2026-10-05: "+68 deg, mirrored, x0.21")
        return False, [f"FAIL PX4 position only moved {moved * 100:.0f} cm while the camera saw {spread * 100:.0f} cm - "
                       "PX4 isn't tracking the carry (disarmed optical flow under-reads), so this log can't judge "
                       "camera direction. Use the placement check in README instead; don't change CAM_* from this"]
    fits = [(fit(d, lag), lag) for lag in LAGS]
    (A, _, rms), lag = min(fits, key=lambda item: item[0][2])
    scale, angle, mirror = decompose(A)
    wander = as_flown(d)
    lines.append(f"sightings {len(d['t'])}, camera offset spread {spread * 100:.0f} cm")
    lines.append(f"as flown: tag estimate wanders {wander * 100:.0f} cm (lower is better)")
    lines.append(f"best fit: wanders {rms * 100:.0f} cm with camera delay {lag:+.2f} s, "
                 f"rotation {angle:+.0f} deg, scale {scale:.2f}, mirrored {mirror}")
    ok = True
    if mirror:
        ok = False
        lines.append("FAIL left/right is mirrored - toggle CAM_MIRROR")
    if abs(angle) > 45:                    # CAM_ROT_DEG only comes in 90s - a smaller residual isn't fixable there
        ok = False
        lines.append(f"FAIL camera rotated {angle:+.0f} deg from CAM_ROT_DEG - add {round(angle / 90) * 90} to it")
    elif abs(angle) > 20:
        lines.append(f"note: {angle:+.0f} deg residual rotation - CAM_ROT_DEG is the nearest 90, leave it")
    if not flown:
        lines.append("carry test (never armed): scale and delay not judged - PX4 holds its estimate on the ground")
        if ok:
            lines.append("PASS camera direction (rotation + mirror) agrees with PX4 - scale/timing need a hover log")
        return ok, lines
    if not 0.75 <= scale <= 1.33:
        ok = False
        lines.append(f"FAIL distances off by x{scale:.2f} - check CAM_HFOV_DEG and the height source")
    if lag < -0.25:
        ok = False
        lines.append(f"FAIL PX4 pose is {-lag:.2f} s OLDER than the camera - telemetry is lagging; fix the link before flying")
    elif lag > 0.25:
        ok = False
        lines.append(f"FAIL camera frames are {lag:.2f} s old vs their capture stamps - camera header stamps or ROS clock alignment are wrong")
    if rms > 0.10:
        ok = False
        lines.append(f"FAIL even the best fit wanders {rms * 100:.0f} cm - estimate is too noisy to hold a tag")
    if ok:
        lines.append("PASS camera direction, scale and timing agree with PX4")
    return ok, lines


def hover_report(rows):
    held = [math.hypot(float(r["fwd"]), float(r["right"])) for r in rows if "hover" in r["state"]]
    settled = [r for r in rows if r["state"] == "hover settled"]
    if not held:
        return []
    held = np.array(held)
    return [f"hover: tag error p50 {np.median(held) * 100:.0f} cm, p95 {np.percentile(held, 95) * 100:.0f} cm, "
            f"settled {len(settled) / len(rows) * 100:.0f}% of sightings"]


def push_report(ticks):
    """The flight test that caught CAM_ROT_DEG = 180 (2026-10-05): every time the hover
    pushed toward the tag, did the tag get closer 0.6 s later? Needs no PX4 scale or
    timing, just ticks.csv rows from Offboard with a fresh tag. Returns (ok, lines)."""
    f = lambda r, k: float(r[k]) if r.get(k) not in ("", None) else math.nan
    rows = [r for r in ticks if r.get("armed") == "1" and r.get("mode") == "offboard"
            and r.get("tag_age") not in ("", None) and f(r, "tag_age") < 0.3]
    t = np.array([f(r, "t") for r in rows])
    grew = []
    for i, r in enumerate(rows):
        yaw = math.radians(f(r, "yaw"))
        pn, pe = f(r, "push_n"), f(r, "push_e")
        pf, pr = pn * math.cos(yaw) + pe * math.sin(yaw), -pn * math.sin(yaw) + pe * math.cos(yaw)
        j = np.searchsorted(t, t[i] + 0.6)
        if math.hypot(pf, pr) < 0.05 or j >= len(rows) or t[j] - t[i] > 0.9:
            continue
        before, after = (np.array([f(x, "tag_fwd"), f(x, "tag_right")]) for x in (r, rows[j]))
        grew.append((after - before) @ np.array([pf, pr]) > 0)
    if len(grew) < 20:
        return True, [f"pushes: only {len(grew)} in Offboard with a tag in view - not judged"]
    frac = float(np.mean(grew))
    if frac > 0.6:
        return False, [f"FAIL pushes toward the tag moved it AWAY {frac * 100:.0f}% of the time ({len(grew)} pushes) - "
                       "camera direction is wrong: add 180 to CAM_ROT_DEG (or check CAM_MIRROR)"]
    return True, [f"pushes: tag got closer after {(1 - frac) * 100:.0f}% of {len(grew)} pushes"]


def selftest():
    """Synthetic carry: camera mounted 180 deg off from the setting and 0.4 s
    late. The fit has to find both, and pass once they're corrected."""
    rng = np.random.default_rng(1)
    t = np.arange(0, 40, 0.1)
    true = np.stack([0.6 * np.sin(t / 3), 0.5 * np.cos(t / 4.3)], 1)
    yaw = 0.4 * np.sin(t / 7)
    tag = np.array([0.3, -0.2])

    def log(rot_err, lag, mirror=False, px4_lag=0.0):
        b = []
        for i in range(len(t)):
            k = max(0, i - int(round(lag / 0.1)))          # the frame shows the drone where it was lag ago
            off = tag - true[k]
            c, s = math.cos(yaw[k]), math.sin(yaw[k])
            body = np.array([c * off[0] + s * off[1], -s * off[0] + c * off[1]])
            r = math.radians(rot_err)
            b.append([math.cos(r) * body[0] - math.sin(r) * body[1], math.sin(r) * body[0] + math.cos(r) * body[1]])
        b = np.array(b) + rng.normal(0, 0.01, (len(t), 2))
        if mirror:
            b[:, 1] = -b[:, 1]
        late = np.maximum(0, np.arange(len(t)) - int(round(px4_lag / 0.1)))   # PX4 reports where it was
        return dict(t=t, tag=np.zeros_like(t), fwd=b[:, 0], right=b[:, 1], x=true[late, 0], y=true[late, 1],
                    yaw=yaw[late])

    ok, lines = check(log(180, 0.4))
    assert not ok and any("rotated" in line for line in lines) and any("0.40 s old" in line for line in lines), lines
    ok, lines = check(log(0, 0.0, mirror=True))
    assert not ok and any("mirrored" in line for line in lines), lines
    ok, lines = check(log(0, 0.0, px4_lag=1.0))
    assert not ok and any("OLDER than the camera" in line for line in lines), lines
    ok, lines = check(log(0, 0.0))
    assert ok, lines
    ok, lines = check(log(0, 0.0, px4_lag=1.0), flown=False)   # carry: timing isn't judged, direction is
    assert ok and not any("OLDER" in line for line in lines), lines
    ok, lines = check(log(180, 0.0), flown=False)
    assert not ok and any("rotated" in line for line in lines), lines
    def pushes(away):      # hover pushing at a tag 0.3 m ahead; it closes (or opens) 5 cm per 0.6 s
        rows, err = [], 0.3
        for i in range(60):
            err += 0.05 / 6 * (1 if away else -1)
            rows.append({"t": str(i * 0.1), "armed": "1", "mode": "offboard", "tag_age": "0.05", "yaw": "0",
                         "push_n": "0.2", "push_e": "0", "tag_fwd": str(err), "tag_right": "0"})
        return push_report(rows)
    assert pushes(away=False)[0] and not pushes(away=True)[0]
    frozen = log(0, 0.0)                                   # PX4 barely follows (disarmed flow / stalled link)
    frozen["x"], frozen["y"] = frozen["x"] * 0.1, frozen["y"] * 0.1
    ok, lines = check(frozen)
    assert not ok and "isn't tracking" in lines[0] and not any("rotated" in line for line in lines), lines
    print("PASS: flight_check finds camera rotation, mirror, camera delay and PX4 delay, and won't judge a frozen PX4")


if __name__ == "__main__":
    if "--selftest" in sys.argv:
        selftest()
        sys.exit(0)
    args = [a for a in sys.argv[1:] if not a.startswith("-")]
    path = Path(args[0]) if args else max([*LOGS.glob("*/tags.csv"), *LOGS.glob("flight-*.csv")],
                                          key=lambda p: p.stat().st_mtime, default=None)
    if path is not None and path.is_dir():
        path = path / "tags.csv"            # a recorder folder
    if path is None or not path.exists():
        sys.exit(f"no logs in {LOGS} - press Prepare (or fly the hover test) with AprilTag scan on")
    d, rows = load(path)
    keep = live_pose(path, rows)
    if not keep.all():
        print(f"  dropped {np.sum(~keep)} of {len(keep)} sightings with no live PX4 pose (telemetry dropout)")
        d, rows = {k: v[keep] for k, v in d.items()}, [r for r, k in zip(rows, keep) if k]
    tags, counts = np.unique(d["tag"], return_counts=True)
    best = tags[np.argmax(counts)]
    d = {k: v[d["tag"] == best] for k, v in d.items()}
    rows = [r for r in rows if float(r["tag"]) == best]
    print(f"{path.parent.name if path.name == 'tags.csv' else path.name}: tag {best:.0f}")
    ticks = path.with_name("ticks.csv")
    armed = False
    if ticks.exists():
        with open(ticks) as f:
            armed = any(r.get("armed") == "1" for r in csv.DictReader(f))
    ok, lines = check(d, flown=armed or not ticks.exists())
    if ticks.exists():
        with open(ticks) as f:
            push_ok, push_lines = push_report(list(csv.DictReader(f)))
        ok, lines = ok and push_ok, lines + push_lines
    for line in lines + hover_report(rows):
        print(" ", line)
    sys.exit(0 if ok else 1)
