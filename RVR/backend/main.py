import asyncio
import glob
import json
import time
import serial
import websockets
import pyautogui
from pynput import keyboard

# LilyGO A (arduinostuff/ClawReceiver) on USB. Sends 'x' = toggle claw,
# 'u'/'d' = winch up/down (resent while held), 's' = winch stop.
CLAW_PORT_GLOB = "/dev/cu.usbserial-*"
CLAW_BAUD = 115200


def open_claw():
    ports = glob.glob(CLAW_PORT_GLOB)
    if not ports:
        print("No claw board on USB - driving only. Plug it in and restart for the claw.")
        return None
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = ports[0], CLAW_BAUD, 0
    s.dtr = s.rts = False   # don't hold the ESP32 in reset / bootloader
    s.open()
    print("Claw board on", ports[0])
    return s


arduino = open_claw()

# ===================== keyboard (no controller needed) =====================
# Works in any window, so WASD can keep driving in Sphero EDU.
# macOS: give your terminal Input Monitoring in System Settings > Privacy & Security.
WINCH_UP_KEY = "r"
WINCH_DOWN_KEY = "f"
WINCH_RESEND = 0.15     # firmware stops the winch 0.4 s after the last resend

PAD_UP, PAD_DOWN = 7, 6  # PS5 on the computer: R2 = up, L2 = down (browser button index)

held = set()            # winch keys/triggers down right now ("R2"/"L2" for the pad)

WINCH_MSG = {b"u": "Winch: UP", b"d": "Winch: DOWN", b"s": "Winch: stop"}


def write(cmd, what=""):
    if not arduino:
        return
    try:
        arduino.write(cmd)
        if what:
            print(what)
    except serial.SerialException as e:
        print("LilyGO write failed:", e)


def winch_cmd():
    up = bool(held & {WINCH_UP_KEY, "R2"})
    down = bool(held & {WINCH_DOWN_KEY, "L2"})
    if up == down:          # neither or both = stop
        return b"s"
    return b"u" if up else b"d"


def on_press(key):
    ch = getattr(key, "char", None)
    if ch is None:
        return
    ch = ch.lower()
    if ch in (WINCH_UP_KEY, WINCH_DOWN_KEY) and ch not in held:
        held.add(ch)
        cmd = winch_cmd()
        write(cmd, WINCH_MSG[cmd])


def on_release(key):
    ch = (getattr(key, "char", None) or "").lower()
    if ch in held:
        held.discard(ch)
        cmd = winch_cmd()
        write(cmd, WINCH_MSG[cmd])


async def winch_resend():
    # keep a held key alive; firmware's 0.4 s timeout stops the winch if this dies
    while True:
        await asyncio.sleep(WINCH_RESEND)
        cmd = winch_cmd()
        if cmd != b"s":
            write(cmd)
# ===========================================================================

toggle = False
last_press = 0
debounce = 0.4

pressed_keys = set()
speedToggle = False


async def websocket_handler(websocket):
    global toggle, last_press, pressed_keys, speedToggle
    speedToggle = False

    try:
        await handle_pad(websocket)
    finally:
        # page closed / pad gone: don't leave the winch running
        if held & {"R2", "L2"}:
            held.difference_update({"R2", "L2"})
            cmd = winch_cmd()
            write(cmd, WINCH_MSG[cmd])


async def handle_pad(websocket):
    global toggle, last_press, pressed_keys, speedToggle
    async for msg in websocket:
        try:
            data = json.loads(msg)
        except:
            continue

        # Button events
        if data.get("type") == "button":
            index = data["index"]
            state = data["state"]

            # Button 0 (PS5 X) toggles the claw on the LilyGO
            if index == 0 and state == "pressed" and arduino:
                now = time.time()
                if now - last_press < debounce:
                    continue
                last_press = now

                toggle = not toggle
                try:
                    arduino.write(b"x")
                    print("Claw:", "CLOSED" if toggle else "OPEN")
                except serial.SerialException as e:
                    print("Claw board write failed:", e)

            # R2 / L2 run the winch up / down while held
            if index in (PAD_UP, PAD_DOWN):
                trig = "R2" if index == PAD_UP else "L2"
                was = trig in held
                if state == "pressed":
                    held.add(trig)
                else:
                    held.discard(trig)
                if (trig in held) != was:
                    cmd = winch_cmd()
                    write(cmd, WINCH_MSG[cmd])

            # Button 5 (R1) toggles speed (shift) - was R2 before the winch took it
            if index == 5:
                if state == "pressed":
                    if speedToggle:
                        pyautogui.keyUp("shiftleft")
                    else:
                        pyautogui.keyDown("shiftleft")
                    speedToggle = not speedToggle

        # Stick control
        elif data.get("type") == "drive":
            forward = data.get("forward", 0)
            turn = data.get("turn", 0)

            keys_to_press = set()

            # Forward/back (left stick Y)
            if forward < -0.3:
                keys_to_press.add("w")
            elif forward > 0.3:
                keys_to_press.add("s")

            # Left/right (right stick X)
            if turn < -0.3:
                keys_to_press.add("a")
            elif turn > 0.3:
                keys_to_press.add("d")

            # Release keys no longer held
            for k in pressed_keys - keys_to_press:
                pyautogui.keyUp(k)

            # Press new ones
            for k in keys_to_press - pressed_keys:
                pyautogui.keyDown(k)

            pressed_keys = keys_to_press


async def main():
    keyboard.Listener(on_press=on_press, on_release=on_release, daemon=True).start()
    print(f"Keyboard: {WINCH_UP_KEY.upper()} = winch up, {WINCH_DOWN_KEY.upper()} = winch down")
    asyncio.create_task(winch_resend())
    async with websockets.serve(websocket_handler, "localhost", 8765):
        print("WebSocket listening on ws://localhost:8765")
        await asyncio.Future()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("Shutting down…")
    finally:
        if arduino:
            write(b"s")
            arduino.close()
        for k in pressed_keys:
            pyautogui.keyUp(k)
        pyautogui.keyUp("shiftleft")
