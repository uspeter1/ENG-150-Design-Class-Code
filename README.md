# ENG-150 Design Class Code

PID line follower for an Arduino Nano car, with Bluetooth control, a browser dashboard,
and a Claude Code skill so Claude can drive and tune **your** car for you.

`line_follower_pid/line_follower_pid.ino` is the exact code running on our car. It runs
full laps at full speed (PWM 255).

```
line_follower_pid/      the car's sketch (upload this)
bridge/                 Bluetooth/USB <-> WebSocket bridge, CLI client, phone page
workbench.html          browser dashboard (tuning wizard, run history, lap times)
bluetooth-tests/        small sketches for checking / configuring an HC-05
.claude/skills/         the Claude Code skill (see "Let Claude drive" below)
```

---

## 1. Hardware

| Part | Notes |
|---|---|
| Arduino Nano (clone, CH340 USB) | Most clones need the **old bootloader** board setting |
| L298N motor driver | Drops ~2-2.5 V. A TB6612FNG is a good upgrade |
| 2 DC gear motors | |
| 5-channel digital line sensor | Digital outputs, line reads LOW by default (`invert` flips it) |
| HC-05 Bluetooth module | 9600 baud data mode (the factory default) |
| Run switch | Any switch or button from D7 to GND |
| 2x 18650 Li-ion in series (2S) | 8.4 V full. Lap times get slower as the battery drains, so charge before timed runs |

### Wiring

| From | To |
|---|---|
| L298N ENA / IN1 / IN2 (left motor) | D9 (PWM) / D2 / D3 |
| L298N ENB / IN3 / IN4 (right motor) | D10 (PWM) / D4 / D5 |
| Sensors, leftmost to rightmost | A0, A1, A2 (center), A3, A4 |
| Run switch | D7 to GND (no resistor, uses the internal pull-up) |
| HC-05 TXD | **D8** (SoftwareSerial receive) |
| HC-05 RXD | **D1** through a voltage divider (e.g. 1k from D1, 2k to GND) |
| HC-05 VCC / GND | 5 V (the ICSP header's 5 V pin works) / GND |
| Battery | L298N 12 V input, **and** power the Nano from the battery (VIN or the L298N 5 V out), so it stays on when you unplug USB |

HC-05 TXD goes to D8, not D0, so you can keep it plugged in while uploading and use USB and
Bluetooth together. (The comment block in the middle of the sketch that mentions D0 is out of
date. The wiring at the top of the sketch is correct.)

Wire the motors so `drive 150 150 500` turns **both** wheels **forward**. If one spins
backwards, swap its two motor wires on the L298N.

---

## 2. Upload the sketch

Arduino IDE: open `line_follower_pid/line_follower_pid.ino`.
- Board: **Arduino Nano**. Processor: **ATmega328P (Old Bootloader)**. If the upload fails
  with `not in sync`, try the other processor option.
- Close the Serial Monitor and stop the bridge before uploading, because they hold the port.

arduino-cli:
```
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328old line_follower_pid
arduino-cli upload  --fqbn arduino:avr:nano:cpu=atmega328old -p COM5 line_follower_pid
```
(Replace `COM5` with your Nano's USB port.)

Check it: Serial Monitor at **9600 baud** with **Newline** line ending, then type `status`.

---

## 3. Bluetooth bridge setup

The bridge is a small Python program. It opens the car's serial port (Bluetooth or USB) and
shares it over a WebSocket. Then the dashboard, your phone, and Claude can all talk to the car
at the same time.

```
 car (HC-05) ~~Bluetooth~~> PC COM port -> bridge.py -> ws://localhost:8765 -> workbench.html
                                                                            -> ws_client.py (Claude)
                                                     -> https://<PC IP>:8766/phone (phone page)
```

### a. Pair the HC-05 (Windows)
1. Power the car. The HC-05 LED blinks fast.
2. Settings -> Bluetooth & devices -> Add device -> Bluetooth -> **HC-05**. PIN `1234` (or `0000`).
3. Find its COM port: More Bluetooth settings -> **COM Ports** tab. Use the **Outgoing** port.
   The number can change when you re-pair, so check it again if the bridge can't connect.
4. Quick test: open that COM port in the Serial Monitor (9600) and type `status`.

If the port times out ("semaphore timeout") even though the LED is blinking, remove the
device in Windows and pair it again. The sketches in `bluetooth-tests/` help you check a
module on its own. `BT_AT_Mode` is for changing its name, PIN, or baud rate on an
Arduino Mega.

### b. Install and run the bridge
Python 3.9 or newer:
```
cd bridge
pip install -r requirements.txt
python bridge.py --port COM8        # your Bluetooth COM port (or the USB port)
python bridge.py                    # or let it auto-detect a single Bluetooth port
python bridge.py --mock             # fake car, no hardware, for trying things out
```
On Windows you can also double-click `run_bridge.bat`.

The bridge reconnects by itself if the car turns off. Leave it running.

### c. Use it
- **Dashboard:** open `workbench.html` in Chrome or Edge, set *Connect via* to
  **Bluetooth bridge**, and click Connect. The dashboard also works without the bridge over
  USB (Web Serial).
- **Phone:** the bridge prints `https://<your PC's IP>:8766/phone`. Open that on a phone on
  the same network or hotspot and accept the one-time certificate warning. From there you can
  start and stop the car and record video. `/dashboard` serves the full workbench.
- **Command line:**
  ```
  python bridge/ws_client.py send status
  python bridge/ws_client.py send "kp 0.1"
  python bridge/ws_client.py send log --wait 4
  python bridge/ws_client.py listen --wait 10
  ```

The bridge writes `bridge/guide_state.json` (your run history), `bridge/recordings/` (phone
videos and photos), and a self-signed certificate plus private key (`*.pem`). All of these
are in `.gitignore`. Don't commit them.

---

## 4. Driving and tuning

Every command works over USB, Bluetooth, the dashboard, or `ws_client.py`. Type `status` to
see all settings. `save` stores them in EEPROM so they survive a power cycle.

**Our best settings** (2S 18650, L298N, rebuilt car, 2026-12-05). Laps took about 40 s on a
fresh battery:
```
speed 255
kp 0.1
ki 0
kd 0.002
trim -6
slow 0
mem off
save
```
`diamond left` is already the default at power-up.

**Your car will be different.** Start slower and work up:
1. `speed 125`, `kp 0.125`, `ki 0`, `kd 0.001`, `trim 0`, `slow 0`, `save`
2. Put the car on a straight, type `autotrim`, then `go`. Do it twice. It saves the trim
   by itself.
3. Run a full lap with `go`. Read `log` afterwards.
4. Raise the speed in steps. Keep `kp` around speed / 1000, and raise `kd` a little if it
   wobbles.

Starting without a laptop: close the run switch. The car counts down (`delay`, default 5 s),
then drives. Opening the switch stops it. Picking the car up also stops it.

### Command reference

| Command | What it does |
|---|---|
| `go` / `stop` | Start / stop |
| `status`, `sensors` | Show all settings / show one sensor reading |
| `kp <f>`, `ki <f>`, `kd <f>` | PID gains |
| `speed <0-255>` | Base speed |
| `trim <-30..30>` | Motor balance in %. Car drifts left: use +. Drifts right: use - |
| `autotrim [sec]` | Automatic trim on a straight (then `go`). Saves the result |
| `slow <0-1>` | Slow down when the line is near the edge of the sensor bar |
| `rev on/off` | Let the inside wheel run backwards in sharp turns |
| `invert` | Flip line polarity (use it if `sensors` shows the line backwards) |
| `log` / `log clear` | Summary of the last run (stored in EEPROM) |
| `tele on/off` | Stream `mask err corr L R` lines while driving |
| `drive L R [ms]` | Spin the wheels directly, for a motor test |
| `straight [sec]` | Drive straight with no sensors, to test the trim (then `go`) |
| `lost <ms> [grace]` | How long the line can be lost before the car stops |
| `delay <0-30>` | Countdown after closing the run switch |
| `bootmode off/learn/mem` | What the car does at power-up |
| `save` / `load` | Store / recall settings |
| `diamond left/on/off`, `split`, `patch`, `curve`, `steer` | Track-feature options. These reset at power-up |
| `bars`, `laps`, `fast`, `look`, `learn`, `memrun`, `mem off`, `map`, `savemap`, `loadmap` | Track memory (slows for learned corners). See the sketch header |

The full explanation, including how track memory works and the control law, is in the
comment at the top of the sketch.

---

## 5. Let Claude drive

This repo includes a [Claude Code](https://claude.com/claude-code) skill in
`.claude/skills/line-follower-robot/`. It explains the car, the bridge, every command, and
the tuning process we used, so Claude can send commands, read the run logs, and tune your car.

1. Clone this repo and run the bridge with your car connected (section 3).
2. Open Claude Code in the repo folder (`claude`).
3. Ask, for example: *"Check my car is connected and show its settings"*, *"Help me tune my
   line follower from scratch"*, or *"Read the last run log and tell me what to change"*.

Claude asks before starting the car (`go`), so make sure it is on the track and that you are
ready to catch it.
