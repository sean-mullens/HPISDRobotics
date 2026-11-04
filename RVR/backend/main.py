import asyncio
import json
import time
import serial
import websockets
import pyautogui

#arduino = serial.Serial('/dev/tty.usbmodem101', 9600, timeout=0.1)

toggle = False
last_press = 0
debounce = 0.4

pressed_keys = set()
speedToggle = False


async def websocket_handler(websocket):
    global toggle, last_press, pressed_keys, speedToggle
    speedToggle = False

    async for msg in websocket:
        try:
            data = json.loads(msg)
        except:
            continue

        # Button events
        if data.get("type") == "button":
            index = data["index"]
            state = data["state"]

            # Button 0 toggles Arduino servo angle
            '''
            if index == 0 and state == "pressed":
                now = time.time()
                if now - last_press < debounce:
                    continue
                last_press = now

                toggle = not toggle
                angle = 180 if toggle else 0
                arduino.write(bytes([angle]))
                print("Arduino angle:", angle)
            '''

            # Button 7 toggles speed (shift)
            if index == 7:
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
                keys_to_press.add("s")
            elif forward > 0.3:
                keys_to_press.add("w")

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
    async with websockets.serve(websocket_handler, "localhost", 8765):
        print("WebSocket listening on ws://localhost:8765")
        await asyncio.Future()


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        print("Shutting down…")
    finally:
        #arduino.close()
        for k in pressed_keys:
            pyautogui.keyUp(k)
        pyautogui.keyUp("shiftleft")
