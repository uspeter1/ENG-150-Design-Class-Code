# Start here (for Claude Code)

You are helping a student team get an ENG-150 line-follower car running. Their car is built
the same way as ours: Arduino Nano clone, L298N, 5 digital line sensors on A0-A4, HC-05 on
D8, and a run switch on D7. Parts still vary from car to car, so go by what their car
reports, not by our numbers.

## 1. Set up

1. Clone https://github.com/uspeter1/ENG-150-Design-Class-Code into the current folder.
2. Read `.claude/skills/line-follower-robot/SKILL.md`. It explains how to talk to the car,
   lists every command, gives the safety rules, and describes the tuning process. Also read
   `README.md`, which is the human setup guide.
3. Find the car's ports. The Nano's USB port uses a CH340 chip. The HC-05 appears as a
   Bluetooth COM port after pairing. You need `arduino-cli` (the Arduino IDE includes one)
   and Python with `pyserial` and `websockets` (`pip install -r bridge/requirements.txt`).

## 2. Work through these in order

1. **Motors and sensors.**
   - Upload `motor_sensor_test/` (FQBN `arduino:avr:nano:cpu=atmega328old`).
   - Talk to it over USB serial at 9600 baud, with newline-terminated commands.
   - Check the sensors (`sensors`, `watch`) while the students move the car over the line
     and off it.
   - Check each motor's direction and speed (`left on`, `speed 150`, `stop`, and so on)
     while the wheels are off the ground.
   - Fix problems now: a backwards motor means swapping its wires, and backwards sensors
     need `invert`.
2. **Main sketch.**
   - Upload `line_follower_pid/`.
   - Check `status`, `sensors` and `drive 150 150 500`.
   - Set the safe starting values from the skill, then `save`.
3. **Tuning.**
   - Run `autotrim` on a straight.
   - Then do full laps. Read `log` after each one and change one setting at a time.
   - Work the speed up toward ours: `speed 255, kp 0.1, kd 0.002`.
4. **Bluetooth.**
   - Pair the HC-05.
   - Run `bridge/bridge.py --port COMx`.
   - From then on, use `bridge/ws_client.py`, which leaves the car free of the USB cable.
   - Show the students the dashboard (`workbench.html`) and the phone access-point setup
     in the README.

## 3. How to work with the team

- **The students decide when the car moves.** Send `go`, `drive`, or an armed
  `autotrim`/`straight` only when they say the car is ready. `stop` is always fine.
- You have direct access to the car. After every run, read `log`. During a run, use
  `tele on` + `listen` if you need more detail. Explain what happened from the data, in
  plain language. They have to understand it for their report.
- Opening the USB port resets the Nano, and only one program can hold a port at a time.
  Stop the bridge before uploading.
- You may change the code when the data shows a real problem. Before you do:
  - Keep a copy of the working sketch.
  - Make the smallest change that fixes it. Flash is about 95% full, so use `F("...")`
    strings.
  - Say what you changed and why.
  - If a change makes runs worse, revert it.
