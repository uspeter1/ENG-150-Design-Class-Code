# ENG-150 Design Class Code

Code for our PID line-follower car (Arduino Nano, L298N, 5 line sensors, HC-05). It is the
same code that runs on our car. The full command list is in the comment at the top of
`line_follower_pid/line_follower_pid.ino`.

```
line_follower_pid/   car sketch
bridge/              Bluetooth bridge + command-line client
workbench.html       dashboard
bluetooth-tests/     HC-05 test sketches
.claude/skills/      Claude Code skill
```

## Bluetooth control and the bridge

The car reads text commands (`go`, `stop`, `status`, `kp 0.1`, ...) at 9600 baud from USB
or from the HC-05. The HC-05's TXD goes to D8, so it can stay plugged in during uploads.
Once you pair the HC-05 with your PC, it shows up as a COM port.

`bridge/bridge.py` opens that COM port and shares it over a WebSocket
(`ws://localhost:8765`). The dashboard, the phone page, and Claude can then all use the car
at the same time:

```
car ~~Bluetooth~~> COM port -> bridge.py -> workbench.html (dashboard)
                                         -> ws_client.py (command line / Claude)
                                         -> https://<PC IP>:8766/phone
```

```
cd bridge
pip install -r requirements.txt
python bridge.py --port COM8        # your HC-05's outgoing Bluetooth COM port
python ws_client.py send status     # test it
```

- **Dashboard:** open `workbench.html`, choose *Connect via: Bluetooth bridge*, and click Connect.
- **Phone:** use the `/phone` link the bridge prints. Accept the certificate warning once.
- **Port:** the Bluetooth COM number can change after you re-pair. Only one program can hold
  the port, so close the Arduino Serial Monitor first.

## Using Claude

Open [Claude Code](https://claude.com/claude-code) in this folder while the bridge is
running. The skill in `.claude/skills/line-follower-robot/` lets Claude talk to the car,
read its run logs, and help you tune it. Claude will ask before it makes the car move.
