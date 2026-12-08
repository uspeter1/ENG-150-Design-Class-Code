# ENG-150 Design Class Code

Code for our PID line-follower car (Arduino Nano, L298N, 5 line sensors, HC-05). It is the
same code that runs on our car. The full command list is in the comment at the top of
`line_follower_pid/line_follower_pid.ino`.

```
line_follower_pid/   car sketch
motor_sensor_test/   simple USB test console for motors and sensors
bridge/              Bluetooth bridge + command-line client
workbench.html       dashboard
AGENT_START.md       start here for Claude Code
.claude/skills/      Claude Code skill
```

## Testing motors and sensors first

`motor_sensor_test/motor_sensor_test.ino` is a small test program. It's the easiest way to
check a new car's wiring before dealing with PID, Bluetooth or the dashboard. Upload it,
open the Serial Monitor (9600 baud, Newline), and type:
- `watch` to see the sensors live as you slide the car over the line.
- `enable` then `speed 150` to spin both wheels forward. Use `stop` to stop them.
- `left on`, `rfwd`, `lspeed 120` and so on to test each motor on its own.
- `help` for the rest.

The motors start disabled. It only works over USB (not Bluetooth), and it doesn't touch
the line follower's saved settings. Upload `line_follower_pid` again when you're done.

## Uploading and running the sketch

**Upload** with the Arduino IDE: open `line_follower_pid/line_follower_pid.ino`, then set
Board to **Arduino Nano** and Processor to **ATmega328P (Old Bootloader)**. Most clone Nanos
need the old bootloader. If the upload fails with `not in sync`, try the other option. Close
the Serial Monitor and stop the bridge first, because they hold the port. The HC-05 can stay
plugged in.

**First check:** open the Serial Monitor at **9600 baud** with **Newline** line ending.
- `status` shows the settings.
- `sensors` shows the sensors. Each `#` is a sensor that sees the line. If the line reads
  backwards, use `invert`.
- `drive 150 150 500` should turn both wheels forward. If one spins backwards, swap that
  motor's wires.

**Settings:** type `save` to keep settings in EEPROM. Our car's settings:
`speed 255`, `kp 0.1`, `ki 0`, `kd 0.002`, `trim -6`, `slow 0`, `save`. On a new car, start
lower with `speed 125`, `kp 0.125`, `kd 0.001`, `trim 0`. Then put it on a straight and run
`autotrim` + `go` twice, and raise the speed from there.

**Tuning over USB or Bluetooth:** every command works the same way over either link. You
can type commands into a terminal, or use the dashboard (`workbench.html`), which has a
step-by-step PID tuning guide and keeps a history of your runs.
- **USB:** the Serial Monitor, or the dashboard with *Connect via: USB (direct)* (Chrome or
  Edge). The cable has to come off before the car drives. Opening the USB port resets the
  Nano, so settings you haven't saved are lost.
- **Bluetooth:** the dashboard or `ws_client.py` through the bridge (below). Nothing needs
  plugging in, so you can change a setting, run, read `log`, and adjust again, all from
  the track. Bluetooth doesn't reset the car.

**Run switch** (a switch between D7 and GND). Every flip, in either direction, toggles the car:
- **Stopped:** a flip starts the countdown (`delay`, default 5 s) while the LED blinks fast,
  so you have time to unplug USB and put the car down. Then it drives, and the LED stays on.
- **Counting down:** a flip cancels.
- **Moving:** a flip stops the car. That includes a run started with `go`.

You can also type `go` and `stop` over USB or Bluetooth (from the dashboard), whatever
position the switch is in. `go` starts the car immediately, with no countdown. The car stops by itself if it loses the line for 1.5 s
or is picked up. After a run, `log` shows a summary: time, why it stopped, and how well it
tracked. Power the Nano from the battery as well, not just USB, or it turns off when you
unplug the cable.

## Bluetooth control and the bridge

The car reads text commands (`go`, `stop`, `status`, `kp 0.1`, ...) at 9600 baud from USB
or from the HC-05. The HC-05's TXD goes to D8, so it can stay plugged in during uploads.
Once you pair the HC-05 with your PC, it shows up as a COM port.

`bridge/bridge.py` opens that COM port and shares it over a WebSocket
(`ws://localhost:8765`). The dashboard on the PC, the dashboard on a phone, and Claude can
then all use the car at the same time:

```
car ~~Bluetooth~~> COM port -> bridge.py -> workbench.html (dashboard)
                                         -> ws_client.py (command line / Claude)
                                         -> https://<PC IP>:8766/dashboard (phone)
```

```
cd bridge
pip install -r requirements.txt
python bridge.py --port COM8        # your HC-05's outgoing Bluetooth COM port
python ws_client.py send status     # test it
```

- **Dashboard:** open `workbench.html`, choose *Connect via: Bluetooth bridge*, and click Connect.
- **Port:** the Bluetooth COM number can change after you re-pair. Only one program can hold
  the port, so close the Arduino Serial Monitor first.

## Using the dashboard from a phone (Bluetooth access point)

The bridge also serves the dashboard over HTTPS. That lets you drive and tune from a phone
at the track while the laptop holds the Bluetooth link to the car. The phone and laptop
connect over Bluetooth too, so you don't need Wi-Fi:

1. On the phone, turn on **Bluetooth tethering** (Android: Hotspot & tethering) or
   **Personal Hotspot** (iPhone).
2. Pair the phone with the laptop. Then, in Windows, open **Control Panel -> Devices and
   Printers**, right-click the phone, and choose **Connect using -> Access point**.
3. Start the bridge (or restart it, if it was already running). It prints a line for each
   network address, such as `Full dashboard: https://192.168.44.12:8766/dashboard`. Use the
   address on the phone's Bluetooth network.
4. Open that link on the phone. Accept the certificate warning once: the certificate is
   self-signed, made by the bridge.
5. Choose *Connect via: Bluetooth bridge* and press Connect. The address
   (`wss://<laptop IP>:8767`) is filled in for you.

If the page won't load, allow Python through the Windows firewall for private networks
(Windows usually asks the first time the bridge starts). Start the bridge after the access
point is connected, because the certificate only covers the addresses that existed when
the bridge started. Because the page is served over HTTPS, the dashboard's camera recording
also works on the phone.

## Using Claude

Open [Claude Code](https://claude.com/claude-code) in this folder while the bridge is
running. The skill in `.claude/skills/line-follower-robot/` lets Claude talk to the car,
read its run logs, and help you tune it. Claude will ask before it makes the car move.
