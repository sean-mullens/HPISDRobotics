#!/usr/bin/env python3
"""Read-only field data collector for DEXI. Hand the output folder back to Claude.

Drone powered, props OFF, disarmed. Two runs, both on DEXI Wi-Fi:

  1. QGC computer (the one MAVLink works on) - copy just this file over, CLOSE
     QGroundControl (it holds UDP 14550), then:
         python3 -m pip install pymavlink
         python3 collect_field_data.py
     Without the repo next to it, it only does the MAVLink part.
  2. Repo laptop, from the repo root:
         python3 collect_field_data.py
     Pi over SSH, MAVLink if this machine can hear PX4, then the laptop tests.

Each run makes reports/field-<time>/. Copy the QGC computer's folder into this
repo's reports/ and hand both folders to Claude.

Never arms, never sets a parameter, never sends a HEARTBEAT (so PX4 can't count us
as a GCS and trip datalink-loss when we leave). MAVLink requests it does make:
parameter list, log list/download, one-shot message requests and PX4's prearm
report. If the vehicle is armed it only listens. Pi commands are read-only; the
native DDS check only publishes on /dexi/test/*.
"""
import os
import shlex
import struct
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
VENV_PYTHON = ROOT / "Dexi" / ".venv" / "bin" / "python"
if VENV_PYTHON.exists() and Path(sys.prefix).resolve() != VENV_PYTHON.parent.parent.resolve():
    os.execv(VENV_PYTHON, [str(VENV_PYTHON), __file__, *sys.argv[1:]])
sys.path.insert(0, str(ROOT / "Dexi"))
try:
    from config import PI_ADDRESS, PI_SSH, PI_URL
    hasRepo = True
except ImportError:  # copied alone to the QGC computer - MAVLink only
    PI_ADDRESS, PI_SSH, PI_URL, hasRepo = "192.168.4.1", "dexi@192.168.4.1", "http://192.168.4.1:8090", False

# ------==== [SETTINGS] ====------
MAVLINK_LINKS = (                         # tried in order, first one with a PX4 heartbeat wins
    "udpin:0.0.0.0:14550",                # standard GCS port - QGC must be closed or it eats this
    "udpin:0.0.0.0:14540",                # api port some router configs forward to
    "udpin:0.0.0.0:14445",                # QGC's "MAVLink forwarding" default, if you'd rather keep QGC open
    f"tcp:{PI_ADDRESS}:5760",             # mavlink-router tcp server on the Pi
    f"udpout:{PI_ADDRESS}:14550",         # router in server mode - we have to talk first
)
LINK_WAIT_S = 6.0                         # per link; heartbeats are 1 Hz so 6 s is plenty
SAMPLE_S = 30.0                           # telemetry window; longer catches slow attitude/height drift
LOGS_NEWEST = 3                           # newest .ulg files to download (0 = only list them)
LOG_IDS = ()                              # extra log ids to grab, e.g. (12, 15) after reading log_list.txt
LOG_MAX_MB = 150                          # skip bigger logs, wifi does maybe 100-300 KB/s
RUN_MAVLINK = True                        # off on the laptop if PX4 only talks to the QGC computer
RUN_PI = hasRepo                          # ssh into the Pi (one password prompt if there's no key)
PI_STEP_S = 60                            # per Pi step; a wedged ros2 daemon hangs forever without this
PI_SLOW = {"native test": 170}            # steps that legitimately take longer (test_pi --native waits up to 150 s)
RUN_TESTS = hasRepo                       # laptop audit + live readiness + AVR suite, takes a few min
# --------------------------------

OUT = ROOT / "reports" / f"field-{time.strftime('%Y%m%d-%H%M%S')}"
OUT.mkdir(parents=True)
summary = []


def log(msg):
    line = f"[{time.strftime('%H:%M:%S')}] {msg}"
    print(line, flush=True)
    with open(OUT / "collect.log", "a") as f:
        f.write(line + "\n")


def note(msg):
    summary.append(msg)
    log(msg)


def run(command, timeout, stdin=None):
    """shell command from the repo root, output kept even when it fails"""
    try:
        done = subprocess.run(command, shell=True, cwd=ROOT, text=True, input=stdin, timeout=timeout,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        return done.returncode, done.stdout
    except subprocess.TimeoutExpired as exc:
        out = exc.stdout.decode(errors="replace") if isinstance(exc.stdout, bytes) else (exc.stdout or "")
        return 124, out + "\nTIMED OUT"


log(f"Writing to {OUT}")

# ===== 1. Pi over SSH =====
# all read-only. ROS overlays are found the same way setup.sh finds them
PI_COMMANDS = (
    ("system",          "head -4 /etc/os-release; uname -a; uptime; df -h / | tail -1; free -h | head -2; vcgencmd get_throttled 2>/dev/null; date -u"),
    ("network",         "ip -br addr"),
    ("services",        "systemctl list-units --type=service --all --no-pager | grep -Ei 'dexi|ros|px4|mavlink|micro|xrce|node'"),
    ("dexi services",   "systemctl status dexi-agent dexi-rosbridge dexi --no-pager -n 0"),
    ("journal",         "journalctl -u dexi-agent -u dexi-rosbridge -u dexi --no-pager -n 400"),
    ("processes",       "ps -eo pid,etime,args | grep -Ei 'ros|px4|micro|xrce|mavlink|offboard|python|docker' | grep -v grep"),
    ("docker",          "docker ps -a 2>/dev/null || sudo -n docker ps -a"),
    ("bringup script",  "cat ~/dexi_ws/src/dexi_bringup/scripts/start.bash"),
    ("rosbridge runner","cat ~/Dexi/pi/run_rosbridge.sh"),
    ("mavlink-router",  "cat /etc/mavlink-router/*.conf 2>&1 | head -100"),
    ("ros env",         "echo sourced: $SOURCED; env | grep -E '^(ROS|RMW|FASTRTPS|CYCLONE)'"),
    ("px4_msgs source", "ros2 pkg prefix px4_msgs; for d in $(find ~ /opt -maxdepth 4 -type d -name px4_msgs -path '*src*' 2>/dev/null); do echo \"== $d\"; git -C \"$d\" log -1 --format='%H %cd %s'; git -C \"$d\" describe --tags --always; git -C \"$d\" branch -a --contains HEAD | head -5; done"),
    ("px4_msgs types",  "ros2 interface package px4_msgs | sort | tr '\\n' ' '"),
    ("VehicleStatus",   "ros2 interface show px4_msgs/msg/VehicleStatus | head -30"),
    ("nodes",           "ros2 node list"),
    ("topics",          "ros2 topic list -t"),
    ("offboard owners", "for t in /fmu/in/offboard_control_mode /fmu/in/trajectory_setpoint /fmu/in/vehicle_command; do ros2 topic info -v $t; done"),
    ("status topics",   "for t in /fmu/out/vehicle_status /fmu/out/vehicle_status_v1 /fmu/out/vehicle_land_detected; do ros2 topic info -v $t; done"),
    ("rates",           "for t in /fmu/out/vehicle_status /fmu/out/vehicle_status_v1 /fmu/out/vehicle_land_detected /fmu/out/vehicle_odometry /fmu/out/vehicle_control_mode /fmu/out/failsafe_flags /fmu/out/vehicle_local_position /fmu/out/timesync_status /cam0/image_raw/compressed; do (echo \"$t: $(timeout 10 ros2 topic hz $t 2>&1 | grep -m1 'average rate' || echo NOTHING)\") & done; wait"),
    ("status sample",   "for t in /fmu/out/vehicle_status_v1 /fmu/out/vehicle_status /fmu/out/vehicle_land_detected /fmu/out/timesync_status; do echo \"-- $t\"; timeout 6 ros2 topic echo --once --no-arr --qos-reliability best_effort $t; done"),
    ("camera_info",     "timeout 6 ros2 topic echo --once /cam0/camera_info"),
    ("board",           "tr -d '\\0' < /proc/device-tree/model; echo; cat /etc/dexi-platform; ls -la --time-style=long-iso / | grep -E 'boot|etc'"),
    ("boot config",     "grep -v -E '^\\s*(#|$)' /boot/firmware/config.txt"),
    ("dexi configs",    "for f in ~/.dexi-config.yaml ~/dexi_ws/src/dexi_bringup/config/dexi_config*.yaml; do echo \"== $f\"; cat \"$f\"; done"),
    ("bringup launch",  "f=$(ls ~/dexi_ws/src/dexi_bringup/launch/*ark_cm4*.py | head -1); echo \"== $f\"; grep -n -i -E 'led|camera|cam0|condition|executable' \"$f\""),
    ("camera detect",   "rpicam-hello --list-cameras 2>&1 || libcamera-hello --list-cameras 2>&1; ls -l /dev/video* /dev/media* 2>&1 | head -20"),
    ("camera kernel",   "(sudo -n dmesg 2>/dev/null || dmesg) | grep -i -E 'imx|ov5647|ov9281|ov64|arducam|unicam|csi|camera|i2c' | tail -40"),
    ("camera journal",  "journalctl -u dexi -b --no-pager | grep -E 'camera_node|cam0|libcamera' | tail -40"),
    ("led processes",   "ps -eo pid,user,etime,args | grep -i -E 'led|neopixel|ws281|pi_agent' | grep -v grep"),
    ("led journal",     "journalctl -u dexi -b --no-pager | grep -i led | tail -40"),
    ("led pins",        "pinctrl get 18 2>&1 || raspi-gpio get 18 2>&1; ls -l /dev/spidev* /dev/gpiomem* /dev/mem 2>&1"),
    ("led code",        "grep -n -E '^[A-Z_]+ *=' ~/Dexi/pi/hardware.py; grep -rn -i -E 'pin|board\\.D|num_pixels|led_count|brightness|spi' ~/dexi_ws/src/dexi_led --include=*.py | grep -v test | head -30"),
    ("agent journal",   "journalctl -u dexi-agent -b --no-pager | tail -60"),
    ("native test",     "cd ~/Dexi && timeout 150 python3 pi/test_pi.py --native"),
    ("pi agent log",    "tail -100 ~/Dexi/pi/log.txt"),
)

if RUN_PI:
    # UDP only: the bringup runs as another user, and fastdds shared memory across users
    # discovers topics but delivers no data - every hz/echo here came back NOTHING that way
    script = ["export SOURCED='' FASTDDS_BUILTIN_TRANSPORTS=UDPv4",
              "for f in /opt/ros/*/setup.bash \"$HOME\"/ros2_jazzy/install/setup.bash \"$HOME\"/*_ws/install/setup.bash /opt/*_ws/install/setup.bash; do [ -f \"$f\" ] && . \"$f\" && SOURCED=\"$SOURCED $f\"; done"]
    for label, command in PI_COMMANDS:
        script.append(f"echo; echo '===== {label}'; timeout {PI_SLOW.get(label, PI_STEP_S)} bash -c {shlex.quote(command)} 2>&1; echo \"(exit $?)\"")
    (OUT / "pi_script.sh").write_text("\n".join(script) + "\n")
    log(f"Pi: ssh {PI_SSH} - the password doesn't show while you type it. Then ~3-5 min, output streams below")
    # tee instead of capturing, so a slow step is visible instead of looking frozen
    try:
        subprocess.run(f"ssh -o ConnectTimeout=8 -o StrictHostKeyChecking=accept-new {PI_SSH} bash -s < {shlex.quote(str(OUT / 'pi_script.sh'))} | tee {shlex.quote(str(OUT / 'pi.txt'))}",
                       shell=True, cwd=ROOT, timeout=1200)
    except subprocess.TimeoutExpired:
        log("Pi: gave up after 20 min, keeping what came back")
    lines = (OUT / "pi.txt").read_text(errors="replace").splitlines() if (OUT / "pi.txt").exists() else []
    note(f"Pi: {len(lines)} lines -> pi.txt")

# ===== 2. PX4 over MAVLink =====
os.environ["MAVLINK20"] = "1"
try:
    from pymavlink import mavutil
except ImportError:
    sys.exit("pymavlink missing - run: python3 -m pip install pymavlink")
mav = mavutil.mavlink

ONE_SHOT = (                              # asked for once; whatever PX4 streams on its own is recorded too
    mav.MAVLINK_MSG_ID_AUTOPILOT_VERSION,
    mav.MAVLINK_MSG_ID_SYS_STATUS,
    mav.MAVLINK_MSG_ID_EXTENDED_SYS_STATE,
    mav.MAVLINK_MSG_ID_ESTIMATOR_STATUS,
    mav.MAVLINK_MSG_ID_VIBRATION,
    mav.MAVLINK_MSG_ID_ATTITUDE,
    mav.MAVLINK_MSG_ID_LOCAL_POSITION_NED,
    mav.MAVLINK_MSG_ID_ODOMETRY,
    mav.MAVLINK_MSG_ID_DISTANCE_SENSOR,
    mav.MAVLINK_MSG_ID_OPTICAL_FLOW_RAD,
    mav.MAVLINK_MSG_ID_BATTERY_STATUS,
    mav.MAVLINK_MSG_ID_RC_CHANNELS,
    mav.MAVLINK_MSG_ID_HOME_POSITION,
)
INT_PARAM_TYPES = {1, 2, 3, 4, 5, 6}      # PX4 sends ints bytewise inside the float field

stats = {}                                # "TYPE@sys.comp" -> count/first/last/numeric field min,max,sum
statustext = []
link = None
target = (1, 1)


def record(msg):
    kind = msg.get_type()
    if kind == "BAD_DATA": return
    now = time.time()
    data = msg.to_dict()
    s = stats.setdefault(f"{kind}@{msg.get_srcSystem()}.{msg.get_srcComponent()}", {"count": 0, "first": now, "fields": {}})
    s["count"] += 1
    s["lastAt"], s["last"] = now, data
    for k, v in data.items():
        if isinstance(v, bool) or not isinstance(v, (int, float)): continue
        f = s["fields"].setdefault(k, [v, v, 0.0])
        f[0], f[1], f[2] = min(f[0], v), max(f[1], v), f[2] + v
    if kind == "STATUSTEXT": statustext.append(f"{time.strftime('%H:%M:%S')} sev{msg.severity} {msg.text}")
    if kind == "EVENT": statustext.append(f"{time.strftime('%H:%M:%S')} EVENT id={msg.id} seq={msg.sequence} args={bytes(msg.arguments).hex()}")
    raw = bytes(data.get("data", b""))
    if kind == "UNKNOWN_410" and raw[:1] == b"\xfd":  # EVENT, no pymavlink dialect has it - unpack the v2 payload by hand
        eid, ms, seq, _, _, levels, args = struct.unpack("<IIHBBB40s", raw[10:10 + raw[1]].ljust(53, b"\0"))
        statustext.append(f"{time.strftime('%H:%M:%S')} EVENT id=0x{eid:08x} t={ms}ms seq={seq} levels=0x{levels:02x} args={args.rstrip(bytes(1)).hex()}")


def pump(seconds, stop=None):
    """read and record everything for up to `seconds`; return the first msg stop() likes"""
    end = time.time() + seconds
    while time.time() < end:
        msg = link.recv_match(blocking=True, timeout=0.2)
        if msg is None: continue
        record(msg)
        if stop and stop(msg): return msg
    return None


def isPx4Heartbeat(msg):
    return msg.get_type() == "HEARTBEAT" and msg.autopilot == mav.MAV_AUTOPILOT_PX4


def request(command, *params):
    params = (list(params) + [0] * 7)[:7]
    link.mav.command_long_send(*target, command, 0, *params)


def fetchParams():
    params, total = {}, None
    link.mav.param_request_list_send(*target)
    for attempt in range(4):
        while True:
            msg = pump(3, lambda m: m.get_type() == "PARAM_VALUE")
            if msg is None: break
            total = msg.param_count
            if msg.param_index < total: params[msg.param_index] = msg
            if len(params) >= total: break
        missing = [i for i in range(total or 0) if i not in params]
        if total is None or not missing: break
        log(f"MAVLink: params {len(params)}/{total}, re-asking for {len(missing)}")
        for i in missing[:300]:
            link.mav.param_request_read_send(*target, b"", i)
    return params, total


def paramValue(msg):
    if msg.param_type in INT_PARAM_TYPES: return struct.unpack("<i", struct.pack("<f", msg.param_value))[0]
    return f"{msg.param_value:.9g}"


def listLogs():
    entries = {}
    for attempt in range(2):
        link.mav.log_request_list_send(*target, 0, 0xFFFF)
        while True:
            msg = pump(3, lambda m: m.get_type() == "LOG_ENTRY")
            if msg is None or msg.num_logs == 0: break
            entries[msg.id] = msg
            if len(entries) >= msg.num_logs: break
        if entries and len(entries) >= max(e.num_logs for e in entries.values()): break
    return entries


def downloadLog(entry, path):
    """ask for each hole in turn until the whole file is covered - drops just become new holes"""
    buf, got = bytearray(entry.size), bytearray(entry.size)
    start, stalls, lastPrint = 0, 0, time.time()
    while start != -1 and stalls < 10:
        end = got.find(1, start)
        end = entry.size if end == -1 else end
        link.mav.log_request_data_send(*target, entry.id, start, end - start)
        packets = 0
        while True:
            msg = link.recv_match(type="LOG_DATA", blocking=True, timeout=1.0)
            if msg is None: break
            if msg.id != entry.id or msg.count == 0: continue
            count = min(msg.count, entry.size - msg.ofs)
            buf[msg.ofs:msg.ofs + count] = bytes(msg.data[:count])
            got[msg.ofs:msg.ofs + count] = b"\x01" * count
            packets += 1
            if time.time() - lastPrint > 5:
                log(f"MAVLink: log {entry.id} {msg.ofs / entry.size:.0%}")
                lastPrint = time.time()
            if msg.ofs + count >= end: break
        stalls = 0 if packets else stalls + 1
        start = got.find(0)
    link.mav.log_request_end_send(*target)
    done = start == -1
    path = path if done else path.with_suffix(".ulg.partial")
    path.write_bytes(buf)
    return done, path


# connect: never a heartbeat. udpout/tcp peers won't talk until we do, so poke with a harmless request
for url in MAVLINK_LINKS if RUN_MAVLINK else ():
    log(f"MAVLink: trying {url}")
    try:
        link = mavutil.mavlink_connection(url, source_system=254, source_component=190, retries=1)
        link.mav.command_long_send(0, 0, mav.MAV_CMD_REQUEST_MESSAGE, 0, mav.MAVLINK_MSG_ID_AUTOPILOT_VERSION, 0, 0, 0, 0, 0, 0)
    except Exception as e:
        log(f"MAVLink: can't open {url}: {e}")
        link = None
        continue
    heartbeat = pump(LINK_WAIT_S, isPx4Heartbeat)
    if heartbeat: break
    link.close()
    link = None

if not RUN_MAVLINK:
    pass
elif link is None:
    note("MAVLink: no PX4 heartbeat on any link - close QGC, check MAVLINK_LINKS at the top of this script")
else:
    target = (heartbeat.get_srcSystem(), heartbeat.get_srcComponent())
    armed = bool(heartbeat.base_mode & mav.MAV_MODE_FLAG_SAFETY_ARMED)
    note(f"MAVLink: {url} PX4 sys {target[0]} comp {target[1]} mode {mavutil.mode_string_v10(heartbeat)} armed={armed}")
    if armed:
        note("MAVLink: vehicle ARMED - listening only, no params/logs/prearm. Disarm and rerun for the full set")
        pump(SAMPLE_S)
    else:
        for msg_id in ONE_SHOT:
            request(mav.MAV_CMD_REQUEST_MESSAGE, msg_id)
        request(mav.MAV_CMD_RUN_PREARM_CHECKS)

        params, total = fetchParams()
        lines = ["# Onboard parameters (QGC format) from collect_field_data.py", "# Vehicle-Id\tComponent-Id\tName\tValue\tType"]
        for msg in sorted(params.values(), key=lambda m: m.param_id):
            lines.append(f"{target[0]}\t{target[1]}\t{msg.param_id}\t{paramValue(msg)}\t{msg.param_type}")
        (OUT / "px4.params").write_text("\n".join(lines) + "\n")
        note(f"MAVLink: {len(params)}/{total} params -> px4.params")

        log(f"MAVLink: sampling telemetry for {SAMPLE_S:.0f}s, leave the drone still")
        request(mav.MAV_CMD_RUN_PREARM_CHECKS)   # again, some reasons only show once sensors settle
        pump(SAMPLE_S)

        entries = listLogs()
        lines = [f"{'id':>4}  {'utc':19}  {'MB':>7}"]
        for e in sorted(entries.values(), key=lambda e: e.id):
            stamp = time.strftime("%Y-%m-%d %H:%M:%S", time.gmtime(e.time_utc)) if e.time_utc else "no clock"
            lines.append(f"{e.id:>4}  {stamp:19}  {e.size / 1e6:7.1f}")
        (OUT / "log_list.txt").write_text("\n".join(lines) + "\n")
        note(f"MAVLink: {len(entries)} logs on the SD card -> log_list.txt")

        wanted = sorted(entries)[-LOGS_NEWEST:] if LOGS_NEWEST else []
        wanted += [i for i in LOG_IDS if i in entries and i not in wanted]
        (OUT / "ulog").mkdir(exist_ok=True)
        for log_id in wanted:
            entry = entries[log_id]
            if entry.size > LOG_MAX_MB * 1e6:
                note(f"MAVLink: log {log_id} is {entry.size / 1e6:.0f} MB, over LOG_MAX_MB - skipped")
                continue
            log(f"MAVLink: downloading log {log_id} ({entry.size / 1e6:.1f} MB)")
            started = time.time()
            done, path = downloadLog(entry, OUT / "ulog" / f"log{log_id}.ulg")
            note(f"MAVLink: log {log_id} {'ok' if done else 'INCOMPLETE'} in {time.time() - started:.0f}s -> ulog/{path.name}")

    # rates/ranges for every message type that showed up
    lines = []
    for key in sorted(stats):
        s = stats[key]
        span = max(s["lastAt"] - s["first"], 1e-6)
        lines.append(f"\n{key}  count {s['count']}  {(s['count'] - 1) / span:.1f} Hz")
        for name, (lo, hi, total_sum) in s["fields"].items():
            lines.append(f"    {name:28} min {lo:<14.6g} mean {total_sum / s['count']:<14.6g} max {hi:<14.6g}")
        lines.append(f"    last: {s['last']}")
    (OUT / "mavlink_stream.txt").write_text("\n".join(lines) + "\n")
    (OUT / "statustext.txt").write_text("\n".join(statustext) + "\n")
    note(f"MAVLink: {len(stats)} message types, {len(statustext)} status/event messages -> mavlink_stream.txt, statustext.txt")
    link.close()

# ===== 3. laptop =====
PY = shlex.quote(str(VENV_PYTHON if VENV_PYTHON.exists() else sys.executable))
LAPTOP_COMMANDS = (
    ("git",             "git log -3 --format='%H %cd %s'; git status --short; git diff --stat",       30),
    ("reach pi",        f"ping -c 3 -t 6 {PI_ADDRESS}; curl -s -m 5 {PI_URL}/",                        20),
    ("digital audit",   f"{PY} audit_everything.py {shlex.quote(str(OUT / 'digital-audit.md'))}",       900),
    ("live readiness",  f"{PY} Dexi/backend/test_dexi.py",                                             900),
    ("AVR suite",       f"{PY} AVR/backend/test_avr.py",                                               600),
)

if RUN_TESTS:
    text = []
    for label, command, timeout in LAPTOP_COMMANDS:
        log(f"Laptop: {label}")
        code, out = run(command, timeout)
        text += [f"\n===== {label}  (exit {code})", f"$ {command}", out]
        note(f"Laptop: {label} exit {code}")
    (OUT / "laptop.txt").write_text("\n".join(text) + "\n")

(OUT / "summary.txt").write_text("\n".join(summary) + "\n")
log(f"Done. Tell Claude: read {OUT.relative_to(ROOT)}")
