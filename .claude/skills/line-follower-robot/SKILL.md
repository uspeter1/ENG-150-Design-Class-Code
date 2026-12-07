---
name: line-follower-robot
description: Drive, diagnose, and tune the ENG-150 PID line-follower car (Arduino Nano + L298N + 5 digital sensors + HC-05) through the Bluetooth/USB WebSocket bridge in this repo. Use when the user wants to connect to their car, send it commands, read its run log or telemetry, tune PID/speed/trim, set up Bluetooth or the bridge, upload the sketch, or debug why the car loses the line.
---

# ENG-150 line-follower car

You are helping a student with **their own copy** of our car. Their parts, wiring, motors,
battery, and track can differ from ours, so check the car's own replies before assuming
anything. The README covers hardware setup for humans. This file is how *you* work with the car.

## The pieces

- `line_follower_pid/line_follower_pid.ino`: the car firmware. The comment block at the top
  is the authoritative manual: commands, track memory, control law. Read it if you need detail
  that isn't here. (A later comment block says the HC-05 is on D0. That is out of date: its TXD
  goes to **D8**, which is a SoftwareSerial receive pin, and replies go out on D1.)
- `bridge/bridge.py`: runs on the computer that has the car's serial port. It relays the
  car's text lines to every WebSocket client on `ws://localhost:8765`.
- `bridge/ws_client.py`: **your tool for talking to the car.** Run every command from the
  repo root:
  ```
  python bridge/ws_client.py send status                 # replies print one line each
  python bridge/ws_client.py send "kp 0.1"
  python bridge/ws_client.py send log --wait 4           # long replies need a longer --wait
  python bridge/ws_client.py listen --wait 15            # just watch (e.g. during a run)
  python bridge/ws_client.py state                       # the dashboard's saved run history (JSON)
  python bridge/ws_client.py note pid "kd 0.002 fixed the wobble" --which latest
  ```
  stderr shows `[conn] open=True port=COM8` when the bridge has the car. `open=False` means the
  bridge is running but can't reach the car. "Could not reach the bridge" means the bridge
  isn't running.
- `workbench.html`: the student's dashboard. It connects to the same bridge, so whatever you
  send also shows up there.

On WSL, the bridge usually runs on Windows (where the Bluetooth COM port is). WSL can usually
still reach `ws://localhost:8765`. If it can't, run the client with Windows Python
(`python.exe bridge/ws_client.py ...`), or pass `--url ws://<windows-ip>:8765` and start the
bridge with `--ws-host 0.0.0.0`.

## Getting connected (check in this order)

1. Is the bridge running? If not, ask the user to start it: `cd bridge && python bridge.py --port COMx`.
   `--mock` runs a fake car, which is useful if they have no hardware yet.
2. Which port? On Windows, the HC-05's *outgoing* Bluetooth COM port. The number changes when
   the module is re-paired, so don't trust an old number. The bridge auto-detects it only when
   exactly one Bluetooth port exists. USB works too (the Nano's CH340 port).
3. Only one program can hold a COM port. Arduino Serial Monitor, an upload, or a second bridge
   blocks it. Close them first.
4. A port that times out ("semaphore timeout") while the HC-05 LED blinks fast usually needs the
   device removed and re-paired in Windows.
5. Baud rate is 9600 everywhere: sketch, HC-05 data mode, and the bridge default.
6. Opening the **USB** port resets the Nano, which wipes RAM-only settings. Bluetooth does not
   reset it.

Then run `send status`. Expected reply (5 lines, the last one starting with `bootmode=`):
```
running=no  switch=open
kp=0.1000  ki=0.0000  kd=0.0020
speed=255  slow=0.00  trim=-6  reverse=on  line=LOW
memory=OFF  map=none  fast=180  look=3  laps=3  bars=5
bootmode=off  delay=6 s
```

## Safety: ask before moving the car

`go`, `drive`, an armed `autotrim`/`straight`/`learn` followed by `go`: **each of these makes
a real car move.** Before sending one, confirm the user has the car on the track (or on blocks)
and is ready to catch it, unless they already told you to go ahead for this session. `stop`
always works. The car also stops by itself when the line is lost for `lost` ms (default 1500),
when it is picked up (all sensors dark for 0.6 s), or when the run switch opens. Settings
commands are refused while it runs ("Stop first."), so `stop` before changing them.

## Commands

All commands are case-insensitive, one per line. The ones you'll use most:

| Command | Meaning |
|---|---|
| `status`, `sensors` | All settings / one reading of the 5 sensors (`#` = on line) |
| `go`, `stop` | Run / halt |
| `kp`/`ki`/`kd <f>` | PID gains. `corr = kp*err + ki*∫err + kd*d(err)/dt`, err in -2000..+2000 (+ = line is to the right) |
| `speed <0-255>` | Base PWM |
| `trim <-30..30>` | Wheel balance %. Car drifts left: +. Drifts right: -. Only the faster wheel is slowed, so it works at 255 |
| `autotrim [sec]` | Arms a trim run: put the car on a straight, then `go`. It stops at the first curve and **saves** the new trim. Repeat until the reported average is within about ±2 |
| `slow <0-1>` | Off-center slowdown (0 = off) |
| `rev on/off` | Inside wheel may reverse in sharp turns |
| `log`, `log clear` | Last run summary from EEPROM: duration, stop reason, avg/worst error, swings per second, line-lost count, bars seen, average steering, error trace. Needs `--wait 4` |
| `tele on/off` | While running, streams `mask err corr L R [seg]` every step. Use `listen` to capture |
| `drive L R [ms]` | Raw wheel PWM test (max 2000 ms). Both positive = forward |
| `straight [sec]` | Sensor-free straight run at speed + trim, to check the trim by eye (then `go`) |
| `lost <ms> [grace]` | Line-lost stop time / shortest dropout that gets logged |
| `delay <0-30>` | Countdown after the run switch closes |
| `bootmode off/learn/mem`, `save`, `load` | Power-up behavior / EEPROM |
| `diamond left/on/off`, `diamond confirm <ms>`, `diamond after <n>` | See "Track features" |
| `split`, `patch`, `curve on/off`, `steer inner/both` | Line-reading options. All default on/inner |
| `bars`, `laps`, `fast`, `look`, `learn`, `memrun`, `mem off`, `map`, `savemap`, `loadmap` | Track memory, explained in the sketch header |

**Saved vs RAM-only:** kp/ki/kd, speed, trim, slow, rev, invert, fast, look, laps, bars,
bootmode, and delay are saved by `save` (autotrim saves itself). `diamond`, `split`, `patch`,
`curve`, `steer`, `lost`, `tele`, and the memory mode are **RAM-only**: they go back to their
defaults at every reset, so resend them if needed.

## Tuning process (what worked for us)

1. Check the hardware first: `sensors` over the line and off it, and `drive 150 150 500` with the
   wheels off the ground. Both wheels must go forward. If a sensor reads backwards, use `invert`.
   If a wheel runs backwards, the motor wires need swapping. That is a wiring job for the user.
2. Safe start: `speed 125`, `kp 0.125`, `ki 0`, `kd 0.001`, `trim 0`, `slow 0`, `save`.
3. `autotrim` + `go` on a straight, twice.
4. One full lap, then read `log`. Judge the run:
   - Many swings per second, or a short regular wobble period: kp is too high, or kd too low.
     Lower kp about 20% or double kd.
   - Large average error and line lost on curves: kp is too low, or the speed is too high
     for this kp.
   - Average steering far from 0 on a straight: redo autotrim.
5. Raise speed in steps (125, 150, 200, 255), with kp about speed/1000. Retrim at each new
   speed. Motors are often mismatched near full PWM, so the trim at 255 can differ a lot from
   the trim at 200.
6. Change **one** thing per run and keep notes. `ws_client.py note pid "..."` attaches a note to
   the latest run in the dashboard history.

Our final settings (2S 18650, L298N, our track): `speed 255, kp 0.1, ki 0, kd 0.002,
trim -6, slow 0, mem off`. Laps took about 40 s, and about 45 s as the battery dropped
(lap time tracks battery voltage). Treat these as a reference point, not a target for a
different car.

Things we tried that made it **worse** on our car: edge boost (full reverse/forward at the
sensor edge), a weaker lost-line spin (it stalled), `slow 0.15`, and "soft center" steering.
The current code spins toward the last-seen side at full power when the line is lost.

## Track features

- **Bars** (4 or more sensors on at once): full-width marks. The car drives straight across
  them. They are the checkpoints for track memory (`bars` per lap, default 5). At speed it may
  count more bars than are painted, because crossings count too.
- **Diamond:** the line splits into two and rejoins. **Default is `diamond off`**: plain PID
  through it, which was fastest on our track. `diamond left` follows the left branch when two
  lines appear while the car is centered, and keeps preferring the left line for 2 s. On our
  car it false-triggered about 6 times a lap on wide readings (`###..`), and the laps got
  slower. If `log` shows `diamond:` above 1 per lap, it is false-triggering. `diamond on`
  drives straight through instead.
- **Curves:** the `curve` option assumes U-shaped curves, where a car turning one way keeps
  turning that way. If the student's track has S-bends, try `curve off`.

## Uploading firmware

Needs the port free (bridge stopped, Serial Monitor closed). Most Nano clones need the old
bootloader:
```
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328old line_follower_pid
arduino-cli upload  --fqbn arduino:avr:nano:cpu=atmega328old -p <USB port> line_follower_pid
```
If it fails with `not in sync`, try `arduino:avr:nano` (new bootloader). Flash is 93% (RAM 67%)
full, so keep any additions small and use `F("...")` for strings. After uploading, the EEPROM
settings remain, but `status` will show defaults if the `Settings` struct layout changed.
Before editing the sketch, keep a copy of the version that works.
