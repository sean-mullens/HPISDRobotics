#!/usr/bin/env python3
"""MCP server: lets Claude read/change PX4 params on Dexi - what you'd do in QGC's Parameters screen.

Talks MAVLink to mavlink-router's TCP server on the Pi (works with QGC open). Never sends a
HEARTBEAT (so PX4 can't count us as a GCS and failsafe when we leave). Refuses writes/reboot while armed.
Every change is appended to px4_param_changes.log next to this file.

Register:  claude mcp add px4 -- python3 /path/to/Dexi/px4_mcp.py
Self-check: python3 px4_mcp.py --test
"""
import json, os, socket, struct, sys, time
from datetime import datetime
from pathlib import Path

# ===== SETTINGS =====
LINK = os.environ.get("PX4_LINK", "tcp:192.168.4.1:5760")   # mavlink-router on the DEXI Pi
TIMEOUT_S = 3.0
LOG = Path(__file__).with_name("px4_param_changes.log")
INT_TYPES = {1, 2, 3, 4, 5, 6}                             # MAV_PARAM_TYPE_*INT8..INT32 - PX4 packs these bytewise

def log(msg): print(f"[{datetime.now():%H:%M:%S}] {msg}", file=sys.stderr, flush=True)

# ===== MAVLink =====
link = target = None

def connect():
    global link, target
    if link: return link
    os.environ["MAVLINK20"] = "1"
    from pymavlink import mavutil
    if LINK.startswith("tcp:"):                   # pymavlink's connect has no timeout - off DEXI Wi-Fi it hangs ~7 min
        try: socket.create_connection(tuple(LINK[4:].rsplit(":", 1)), timeout=TIMEOUT_S).close()
        except OSError as e: raise RuntimeError(f"can't reach the drone at {LINK} ({e}) - is the laptop on DEXI Wi-Fi and the drone powered?")
    try:
        link = mavutil.mavlink_connection(LINK, source_system=254, source_component=190, autoreconnect=True)
    except OSError as e:
        raise RuntimeError(f"can't reach the drone at {LINK} ({e}) - is the laptop on DEXI Wi-Fi and the drone powered?")
    hb = px4_heartbeat(TIMEOUT_S * 2)
    if not hb:
        link = None
        raise RuntimeError(f"connected to {LINK} but no PX4 heartbeat")
    target = (hb.get_srcSystem(), hb.get_srcComponent())
    log(f"PX4 sys {target[0]} comp {target[1]} on {LINK}")
    return link

def px4_heartbeat(timeout):
    """QGC's heartbeat comes through mavlink-router too (sys 255, armed bit set) - only PX4's counts."""
    end = time.time() + timeout
    while time.time() < end:
        hb = link.recv_match(type="HEARTBEAT", blocking=True, timeout=max(0.1, end - time.time()))
        if hb and hb.autopilot == 12 and hb.type != 6:     # MAV_AUTOPILOT_PX4, not MAV_TYPE_GCS
            return hb

def decode(msg): return struct.unpack("<i", struct.pack("<f", msg.param_value))[0] if msg.param_type in INT_TYPES else round(msg.param_value, 6)
def encode(value, ptype): return struct.unpack("<f", struct.pack("<i", int(value)))[0] if ptype in INT_TYPES else float(value)
def pid(msg): return msg.param_id if isinstance(msg.param_id, str) else msg.param_id.decode().rstrip("\0")

def armed():
    connect()
    hb = px4_heartbeat(TIMEOUT_S)
    if not hb: raise RuntimeError("no PX4 heartbeat - can't tell if it's armed")
    return bool(hb and hb.base_mode & 128)

def read_one(name):
    l = connect()
    for _ in range(3):
        l.mav.param_request_read_send(*target, name.encode(), -1)
        end = time.time() + TIMEOUT_S / 3
        while time.time() < end:
            m = l.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.2)
            if m and pid(m) == name: return m
    raise RuntimeError(f"no such param {name} (or PX4 didn't answer)")

def read_all():
    l, got, total = connect(), {}, None
    l.mav.param_request_list_send(*target)
    end = time.time() + 20
    while time.time() < end and (total is None or len(got) < total):
        m = l.recv_match(type="PARAM_VALUE", blocking=True, timeout=1)
        if m: got[pid(m)], total = m, m.param_count
    return got

# ===== tools =====
def get_params(names):
    """Exact names, or a prefix ending in * (e.g. EKF2_BARO*)."""
    out, everything = {}, None
    for n in names:
        n = n.strip().upper()
        if n.endswith("*"):
            everything = everything or read_all()
            out.update({k: decode(m) for k, m in sorted(everything.items()) if k.startswith(n[:-1])})
        else:
            out[n] = decode(read_one(n))
    return out

def set_param(name, value):
    name = name.strip().upper()
    if armed(): raise RuntimeError("drone is ARMED - not touching params in flight")
    old = read_one(name)
    connect().mav.param_set_send(*target, name.encode(), encode(value, old.param_type), old.param_type)
    end = time.time() + TIMEOUT_S
    while time.time() < end:
        m = link.recv_match(type="PARAM_VALUE", blocking=True, timeout=0.3)
        if m and pid(m) == name:
            new = decode(m)
            ok = abs(float(new) - float(value)) < 1e-4
            with LOG.open("a") as f: f.write(f"{datetime.now():%Y-%m-%d %H:%M:%S}  {name}: {decode(old)} -> {new}{'' if ok else f'  (asked {value}, PX4 clamped/refused)'}\n")
            return {"name": name, "old": decode(old), "new": new, "accepted": ok}
    raise RuntimeError(f"PX4 didn't confirm {name}")

def reboot():
    if armed(): raise RuntimeError("drone is ARMED - not rebooting")
    connect().mav.command_long_send(*target, 246, 0, 1, 0, 0, 0, 0, 0, 0)    # MAV_CMD_PREFLIGHT_REBOOT_SHUTDOWN, 1 = reboot autopilot
    with LOG.open("a") as f: f.write(f"{datetime.now():%Y-%m-%d %H:%M:%S}  reboot\n")
    global link
    link = None
    return "reboot sent - PX4 is back in ~10 s, the dashboard reconnects on its own"

TOOLS = {
    "px4_get_params": (lambda a: get_params(a["names"]), "Read PX4 parameters from Dexi. Exact names or a prefix with * (EKF2_BARO*).",
                       {"names": {"type": "array", "items": {"type": "string"}}}, ["names"]),
    "px4_set_param": (lambda a: set_param(a["name"], a["value"]), "Set one PX4 parameter on Dexi (saved by PX4 immediately; some EKF2 ones need px4_reboot). Refused while armed. Logged to px4_param_changes.log.",
                      {"name": {"type": "string"}, "value": {"type": "number"}}, ["name", "value"]),
    "px4_reboot": (lambda a: reboot(), "Reboot the PX4 flight controller (needed after some EKF2 changes). Refused while armed.", {}, []),
}

# ===== MCP over stdio (JSON-RPC, one message per line) =====
def handle(req):
    method, rid = req.get("method"), req.get("id")
    if method == "initialize":
        result = {"protocolVersion": req["params"].get("protocolVersion", "2024-11-05"), "capabilities": {"tools": {}},
                  "serverInfo": {"name": "px4", "version": "1"}}
    elif method == "tools/list":
        result = {"tools": [{"name": n, "description": d, "inputSchema": {"type": "object", "properties": p, "required": r}}
                            for n, (_, d, p, r) in TOOLS.items()]}
    elif method == "tools/call":
        p = req["params"]
        try:
            text, err = json.dumps(TOOLS[p["name"]][0](p.get("arguments") or {}), indent=1), False
        except Exception as e:
            text, err = f"{type(e).__name__}: {e}", True
        result = {"content": [{"type": "text", "text": text}], "isError": err}
    elif method == "ping":
        result = {}
    elif rid is None:
        return None                          # notifications need no reply
    else:
        return {"jsonrpc": "2.0", "id": rid, "error": {"code": -32601, "message": f"unknown method {method}"}}
    return {"jsonrpc": "2.0", "id": rid, "result": result}

def test():
    assert decode(type("M", (), {"param_type": 6, "param_value": encode(2, 6)})) == 2        # int bytewise round-trip
    assert decode(type("M", (), {"param_type": 9, "param_value": encode(15, 9)})) == 15.0
    init = handle({"jsonrpc": "2.0", "id": 1, "method": "initialize", "params": {"protocolVersion": "2025-06-18"}})
    assert init["result"]["protocolVersion"] == "2025-06-18"
    global link
    HB = lambda sys_, ap, typ, mode: type("H", (), {"autopilot": ap, "type": typ, "base_mode": mode, "get_srcSystem": lambda s: sys_})()
    beats = [HB(255, 8, 6, 192), HB(1, 12, 2, 81)]                # QGC (armed bit!) then PX4 disarmed - the Nov 3 bug
    link = type("L", (), {"recv_match": lambda self, **k: beats.pop(0) if beats else None})()
    hb = px4_heartbeat(1)
    assert hb.get_srcSystem() == 1 and not hb.base_mode & 128
    link = None
    assert [t["name"] for t in handle({"id": 2, "method": "tools/list"})["result"]["tools"]] == list(TOOLS)
    assert handle({"method": "notifications/initialized"}) is None
    bad = handle({"id": 3, "method": "tools/call", "params": {"name": "px4_get_params", "arguments": {}}})["result"]
    assert bad["isError"] and "names" in bad["content"][0]["text"]
    print("px4_mcp self-check OK")

if __name__ == "__main__":
    if "--test" in sys.argv: sys.exit(test())
    out, sys.stdout = sys.stdout, sys.stderr       # pymavlink prints retries to stdout - that would corrupt the MCP stream
    for line in sys.stdin:
        if line.strip() and (resp := handle(json.loads(line))):
            print(json.dumps(resp), file=out, flush=True)
