"""Wi-Fi health, once a second: signal, noise, link rate (the Mac's Wi-Fi card) + ping delay/loss to the drone.

Nov 12 16:16: telemetry fell 1 s+ behind 2.5 s into a climb, the Land command took 3.7 s to get through - and nothing
in the flight folder said whether the Wi-Fi was the problem. Now every flight gets wifi.csv (recorder.py, bus topic
"wifi") and the newest reading rides along in every ticks.csv row; a slow/lost ping goes in log.txt + events.txt too.

Signal/noise/rate need the CoreWLAN binding (macOS only):  .venv/bin/python -m pip install pyobjc-framework-CoreWLAN
Without it - or off a Mac - those columns stay blank and the ping still logs.
"""
import re
import socket
import subprocess
import threading
import time

from config import ONBOARD, PI_ADDRESS
from logsetup import get_logger

log = get_logger("wifi")

# ------==== [WIFI LOG SETTINGS] ====------
ENABLED = not ONBOARD       # on the Pi there's no laptop link to measure from here
PERIOD_S = 1.0                # one reading + one ping this often (a ping is ~100 bytes: nothing next to the camera)
SLOW_MS = 150.0               # ping slower than this, or lost, gets a log line. same-room Wi-Fi is a few ms
STALE_S = 3.0                 # reading older than this goes in ticks.csv as blank
# -----------------------------------------
KEYS = ("wifi_rssi", "wifi_noise", "wifi_rate", "wifi_chan", "ping_ms", "ping_lost")
PING_TIME = re.compile(r"icmp_seq=(\d+).*time=([\d.]+) ms")
PING_LOST = re.compile(r"timeout for icmp_seq (\d+)")

latest = {"at": 0.0, "row": dict.fromkeys(KEYS, "")}
state = {"ping": None, "lost": 0, "bad": False}


def parse_ping(line):
    """One line of `ping` output -> (ms or None for a lost one), or False if it isn't a reply/timeout line."""
    if hit := PING_TIME.search(line):
        return float(hit.group(2))
    return None if PING_LOST.search(line) else False


def radio():
    """dBm signal, dBm noise, Mbps link rate, channel - blank without CoreWLAN or with the Wi-Fi off."""
    try:
        import CoreWLAN
        card = CoreWLAN.CWWiFiClient.sharedWiFiClient().interface()
        channel = card.wlanChannel()
        return card.rssiValue() or "", card.noiseMeasurement() or "", round(card.transmitRate(), 1) or "", channel.channelNumber() if channel else ""
    except Exception:           # no pyobjc / not a Mac / no Wi-Fi card
        return "", "", "", ""


def row():
    """ticks.csv columns. Every key, every time."""
    return latest["row"] if time.monotonic() - latest["at"] < STALE_S else dict.fromkeys(KEYS, "")


def pinger():
    """One long-running ping (1/s): each reply or timeout lands in state. Restarts if it dies (Wi-Fi off = 'No route')."""
    while True:
        try:
            proc = subprocess.Popen(["ping", "-i", str(PERIOD_S), PI_ADDRESS], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            for line in proc.stdout:
                got = parse_ping(line)
                if got is not False:
                    state["ping"], state["lost"] = got, 0 if got is not None else state["lost"] + 1
        except OSError as exc:
            log.debug(f"ping: {exc}")
        state["ping"] = None
        time.sleep(5.0)


def mac_ip():
    """the Mac's own address toward the Pi. Nov 23: 'no service response' for minutes = Mac had hopped to the phone hotspot (172.20.10.x)"""
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.connect((PI_ADDRESS, 9))
            return s.getsockname()[0]
    except OSError:
        return "no network"


def where():
    ip = mac_ip()
    same = ip.rsplit(".", 1)[0] == PI_ADDRESS.rsplit(".", 1)[0]
    return f"Mac at {ip}" + ("" if same else " - NOT ON DEXI Wi-Fi (phone hotspot / other network grabbed it), rejoin DEXI")


def run(bus):
    if radio() == ("", "", "", ""):
        log.info("Wi-Fi signal/rate unavailable (pip install pyobjc-framework-CoreWLAN) - logging ping to the drone only")
    threading.Thread(target=pinger, daemon=True, name="wifi-ping").start()
    while True:
        time.sleep(PERIOD_S)
        rssi, noise, rate, chan = radio()
        ping, lost = state["ping"], state["lost"]
        latest["row"] = dict(zip(KEYS, (rssi, noise, rate, chan, "" if ping is None else round(ping, 1), lost)))
        latest["at"] = time.monotonic()
        bus.emit("wifi", {"wall": round(time.time(), 3), **latest["row"]})
        bad = lost > 0 or (ping is not None and ping > SLOW_MS)
        if bad != state["bad"]:
            state["bad"] = bad
            detail = f"signal {rssi} dBm, noise {noise} dBm, rate {rate} Mbps, {where()}"
            (log.warning if bad else log.info)(f"Wi-Fi to the drone: {'ping LOST' if lost else f'ping {ping:.0f} ms'} - {detail}" if bad
                                                 else f"Wi-Fi to the drone back to normal: ping {ping:.0f} ms - {detail}")


def start(bus):
    if ENABLED:
        threading.Thread(target=run, args=(bus,), daemon=True, name="wifi-log").start()


if __name__ == "__main__":      # self-check: cd backend && PYTHONPATH=.. python3 wifi_log.py
    assert parse_ping("64 bytes from 192.168.4.1: icmp_seq=3 ttl=64 time=4.512 ms") == 4.512
    assert parse_ping("Request timeout for icmp_seq 7") is None
    assert parse_ping("PING 192.168.4.1 (192.168.4.1): 56 data bytes") is False
    assert set(row()) == set(KEYS) and len(radio()) == 4
    print("PASS: wifi_log", radio())
