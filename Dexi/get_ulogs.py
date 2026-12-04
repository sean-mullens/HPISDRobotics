#!/usr/bin/env python3
"""Pulls PX4's flight logs (.ulg) off the drone's SD card - no QGC needed (QGC can stay open).

The dashboard does this by itself at the end of every recording (recorder.py -> pull(), into the flight's folder).
By hand, for older ones:

    cd ~/Projects/HPISDRobotics/Dexi && python3 get_ulogs.py 10_11_13 10_00_01     # into Dexi/ulogs/
    python3 get_ulogs.py --list                                                     # what's on the card

Laptop on DEXI Wi-Fi, drone powered, NOT armed. Skips ones already there (full size).
Names come from log.txt: "[logger] /fs/microsd/log/<day>/<name>.ulg" when each flight armed.
"""
import json, sys, time
from datetime import datetime
from pathlib import Path

# ===== SETTINGS =====
LOG_DIR = "/fs/microsd/log/2026-09-14"   # PX4 has no clock battery - every boot is "2026-09-14"
OUT = Path(__file__).with_name("ulogs")
TIMEOUT_S = 600                          # per file. Nov 9: 0.3-0.8 MB each, a few seconds
WINDOW_SLACK_S = 90                      # file names are PX4's UTC time of day at arming; Nov 9 its clock ran ~20 s behind the laptop
SEEN = "ulog_seen.json"                  # next to the flight folders: what was on the card at the last pull. Nov 12: PX4's clock
                                         # drifted 2+ min off -> 6 of 7 flights matched no file by time. new on the card = this flight's

def say(msg): print(f"[{datetime.now():%H:%M:%S}] {msg}", flush=True)


def in_window(name, t0, t1, slack=WINDOW_SLACK_S):
    """Is HH_MM_SS(.ulg) - PX4's UTC time of day when it armed - inside the wall-clock window t0..t1 (+- slack)?"""
    try:
        h, m, sec = (int(v) for v in name.removesuffix(".ulg").split("_"))
    except ValueError:
        return False
    return (h * 3600 + m * 60 + sec - (t0 - slack)) % 86400 <= t1 - t0 + 2 * slack


def pick_new(names, seen, window):
    """This flight's logs out of a card listing: not there at the last pull. No record of a last pull yet -> by PX4's clock."""
    return sorted(names - seen) if seen is not None else sorted(n for n in names if in_window(n, *window))


def pull(paths, out_dir, say=say, window=None):
    """Copy each remote .ulg path into out_dir. Returns the local files it has. Raises RuntimeError if PX4 is unreachable/armed.
    paths empty + window=(t0, t1) wall clock: takes whatever on the card was started in that window instead."""
    from pymavlink.mavftp import MAVFTP
    import px4_mcp as px4
    px4.connect()
    try:
        if px4.armed():
            raise RuntimeError("drone is ARMED - not pulling logs mid-flight")
        ftp, sizes, got = MAVFTP(px4.link, *px4.target), {}, []
        out_dir.mkdir(parents=True, exist_ok=True)
        seen_file, names = out_dir.parent / SEEN, set()
        if not paths and window:
            listing = ftp.cmd_list([LOG_DIR])
            names = set() if listing.error_code else {e.name for e in ftp.list_result if e.name.endswith(".ulg")}
            try:
                seen = set(json.loads(seen_file.read_text()))
            except (OSError, ValueError):
                seen = None
            paths = [f"{LOG_DIR}/{n}" for n in pick_new(names, seen, window)]
            say(f"PX4 logs for this flight ({'new since the last pull' if seen is not None else 'by time - no last pull on record'}, "
                f"{len(names)} on the card{f', listing error {listing.error_code}' if listing.error_code else ''}): {[p.rsplit('/', 1)[1] for p in paths] or 'none'}")
        for path in paths:
            folder, name = path.rsplit("/", 1)
            if folder not in sizes:
                listing = ftp.cmd_list([folder])
                sizes[folder] = {} if listing.error_code else {e.name: e.size_b for e in ftp.list_result}
            size, dest = sizes[folder].get(name), out_dir / name
            if size is None:
                say(f"{name}: not on the card"); continue
            if dest.exists() and dest.stat().st_size == size:
                got.append(dest); continue
            started = time.monotonic()
            ftp.cmd_get([path, str(dest)])
            ret = ftp.process_ftp_reply("OpenFileRO", timeout=TIMEOUT_S)
            if ret.error_code or not dest.exists() or dest.stat().st_size != size:     # half a log = parser chokes, bin it
                dest.unlink(missing_ok=True)
                say(f"{name}: FAILED ({ret.error_code!r})"); continue
            got.append(dest)
            say(f"PX4 log {name} ({size / 1e6:.1f} MB, {time.monotonic() - started:.0f} s) -> {out_dir}")
        if names:                        # a failed one stays 'new' -> next flight's pull picks it up
            seen_file.write_text(json.dumps(sorted(names - ({p.rsplit("/", 1)[1] for p in paths} - {g.name for g in got}))))
        return got
    finally:
        px4.link.close()                 # own TCP connection; a parked one just fills with unread telemetry
        px4.link = None


if __name__ == "__main__":
    _t = 17 * 3600 + 34 * 60                          # self-check: 17:34 UTC flight, 60 s long
    assert in_window("17_34_41.ulg", _t, _t + 60) and in_window("17_33_10", _t, _t + 60)      # PX4 clock a bit behind: still it
    assert not in_window("17_25_00.ulg", _t, _t + 60) and not in_window("log.txt", _t, _t + 60)
    assert in_window("00_00_30.ulg", 86400 * 3 - 20, 86400 * 3 + 40)                          # across midnight
    _card = {"01_12_31.ulg", "01_40_02.ulg", "02_01_10.ulg"}
    assert pick_new(_card, {"01_12_31.ulg"}, (0, 1)) == ["01_40_02.ulg", "02_01_10.ulg"]       # clock off, still the new ones
    assert pick_new(_card, set(_card), (0, 1)) == [] and pick_new(_card, None, (_t, _t + 60)) == []
    try:
        import pymavlink  # noqa: F401
    except ImportError:
        sys.exit("pymavlink missing - run:  python3 -m pip install -U pymavlink")
    try:
        if "--list" in sys.argv:
            from pymavlink.mavftp import MAVFTP
            import px4_mcp as px4
            px4.connect()
            ftp = MAVFTP(px4.link, *px4.target)
            ftp.cmd_list([LOG_DIR])
            for e in sorted(ftp.list_result, key=lambda e: e.name): say(f"{e.name}  {e.size_b / 1e6:6.1f} MB")
            sys.exit(0)
        names = [a.removesuffix(".ulg") for a in sys.argv[1:]]
        if not names:
            sys.exit("which ones? e.g.  python3 get_ulogs.py 10_11_13   (names from log.txt '[logger]' lines; --list shows all)")
        got = pull([f"{LOG_DIR}/{n}.ulg" for n in names], OUT)
        say(f"{len(got)}/{len(names)} in {OUT}")
    except RuntimeError as e:
        sys.exit(str(e))
