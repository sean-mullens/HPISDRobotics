# Setup from scratch

This guide takes a laptop with nothing installed to a running dashboard. Follow
the section for the robot you have. Each robot's README covers the details;
this page covers the order to do things in.

## 1. Laptop prerequisites (once)

You need a Mac or Linux laptop with:

| Tool | Check | Install if missing |
|---|---|---|
| git | `git --version` | macOS: `xcode-select --install` · Linux: `sudo apt install git` |
| Python 3 with venv | `python3 -m venv --help` | macOS: [python.org](https://www.python.org/downloads/) or `brew install python` · Linux: `sudo apt install python3 python3-venv` |
| ssh + rsync | `ssh -V; rsync --version` | Included on macOS · Linux: `sudo apt install openssh-client rsync` |

Windows: use WSL (Ubuntu). The scripts are bash.

Clone the repo:

```sh
git clone git@github.com:sean-mullens/HPISDRobotics.git
cd HPISDRobotics
```

No GitHub SSH key? Use `https://github.com/sean-mullens/HPISDRobotics.git` instead.

## 2. An SSH key for the drone (once per laptop)

`setup.sh`, `update.sh` and `doctor.sh` connect to the drone's Pi over SSH many
times. Without a key, you type the password each time.

```sh
ls ~/.ssh/id_ed25519.pub || ssh-keygen -t ed25519      # press Enter through the prompts
```

You'll copy the key to the drone in step 3, once you're on its network.

## 3. DEXI-5 drone (`Dexi/`)

1. **Install the laptop side.** You need internet for this step.
   ```sh
   cd Dexi
   ./install.sh
   ```
   This creates `Dexi/.venv` and installs Flask, OpenCV, roslibpy, numpy and
   pymavlink into it. Re-run it whenever `backend/requirements.txt` changes.

2. **Power the drone and join its Wi-Fi.** Wait about 60 s after power-on for
   the access point to appear. The Pi is always at `192.168.4.1`, user `dexi`
   (password: the one on the stock DroneBlocks image; ask a team lead).
   ```sh
   ssh-copy-id dexi@192.168.4.1     # one password prompt, then never again
   ssh dexi@192.168.4.1 true        # must return with no prompt
   ```

3. **Set up the Pi** (once per new or reimaged Pi):
   ```sh
   ./setup.sh
   ```
   This copies `pi/` to `~/Dexi` on the drone, turns off Node-RED and the stock
   offboard/LED nodes, and installs two boot services: `dexi-agent` on port
   8090 and `dexi-rosbridge` on port 9090. **Power-cycle the drone when it
   asks**: PX4 telemetry stays dead until you do.

   If it says it's installing packages, the Pi needs internet for that run. The
   drone's own Wi-Fi has none, so connect the Pi to a network that does
   (Ethernet, or `sudo nmcli dev wifi connect <ssid> password <pw>` on the Pi),
   run `./setup.sh` again, then go back to the drone Wi-Fi.

4. **Run it:**
   ```sh
   python3 main.py
   ```
   The dashboard opens at <http://127.0.0.1:1881/>. The header chips for Pi,
   ROS and vision should all turn green.

5. **Check it:**
   ```sh
   .venv/bin/python backend/test_dexi.py --offline   # no drone needed
   .venv/bin/python backend/test_dexi.py             # on drone Wi-Fi: live readiness report
   ```

If a chip stays red or telemetry is stale, run `./doctor.sh`. It walks
Wi-Fi → Pi → rosbridge → PX4 topics → camera, fixes what's safe to fix, and
prints the rest.

## 4. AVR / DEXI-10 drone (`AVR/`)

These are the same steps as DEXI-5, run from `AVR/`. Differences:

- The dashboard runs on port **1880**, so both dashboards can run side by side.
  You can only be on one drone's Wi-Fi at a time.
- The services are named `avr-agent` and `avr-rosbridge`. The code lives in
  `~/AVR` on the Pi.
- **Cable instead of Wi-Fi (recommended):** plug Ethernet into the Compute Kit
  and set `PI_ADDRESS = "10.42.0.1"` in `AVR/config.py`. This keeps your laptop's
  normal Wi-Fi, and its internet, connected. The default `192.168.4.1` means
  you're on the AVR's Wi-Fi.
- `./hop.sh '<command>'` joins the AVR Wi-Fi, runs one command and switches back
  (macOS only). Put the Wi-Fi passwords in `AVR/wifi.local` as `SSID=password`,
  one per line. That file is gitignored.
- Tests: `.venv/bin/python backend/test_avr.py --offline` and `python3 pi/test_pi.py`.

```sh
cd AVR
./install.sh
ssh-copy-id dexi@192.168.4.1     # or dexi@10.42.0.1 on the cable
./setup.sh
python3 main.py
```

## 5. Sphero RVR (`RVR/`)

```sh
python3 -m venv RVR/.venv
RVR/.venv/bin/pip install bleak websockets pyserial pyautogui
RVR/.venv/bin/python RVR/backend/main.py      # listens on ws://localhost:8765
```

Then open `RVR/frontend/dashboard.html` in a browser and connect a gamepad.

- macOS: the backend presses keys with pyautogui. Give your terminal app
  Accessibility access in System Settings → Privacy & Security, or the keys
  silently do nothing.
- The Arduino servo is currently commented out in `RVR/backend/main.py`. To use
  it, uncomment the `serial.Serial(...)` line, the button-0 block and
  `arduino.close()`, and set the port. Run `ls /dev/tty.usb*` to find it.

## Before anything flies

> Flight is off unless `ENABLE_PX4 = True` in that drone's `config.py`. Leave it
> `False` until the acceptance checklist in [`todo.md`](todo.md) is done for that
> airframe, with props off first. The tests here are offline checks, not flight
> approval.

## Where things go wrong

| Symptom | Fix |
|---|---|
| `ssh: connect to host 192.168.4.1 ... timed out` | Not on the drone's Wi-Fi yet, or the drone has been on less than 60 s. |
| `setup.sh` asks for the password over and over | Do step 2 (`ssh-copy-id`). |
| `setup.sh` fails at `apt-get` | The Pi has no internet; see step 3.3. |
| Dashboard opens but Pi/ROS chips are red | `./doctor.sh` |
| Telemetry dead after `setup.sh` | Power-cycle the drone (battery off/on). |
| `ModuleNotFoundError` on the laptop | Re-run `./install.sh`; `main.py` uses `.venv` automatically. |
| Something else | Laptop log: `<drone>/backend/log.txt`. Pi: `ssh dexi@192.168.4.1 'journalctl -u dexi-agent -u dexi-rosbridge -f'` (`avr-*` on the AVR). |
