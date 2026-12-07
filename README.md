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

## Using the dashboard from a phone (access point)

The bridge also serves the dashboard over HTTPS, so you can drive and tune from a phone at
the track while the laptop holds the Bluetooth link:

1. Turn on the phone's **hotspot**. Connect the laptop to it. Phone and laptop are now on
   the same network.
2. Start the bridge. It prints one line per network address, for example
   `Full dashboard: https://172.20.10.3:8766/dashboard`. Use the hotspot address.
3. Open that link on the phone. Accept the certificate warning once: the certificate is
   self-signed, made by the bridge.
4. Choose *Connect via: Bluetooth bridge* and press Connect. The address
   (`wss://<laptop IP>:8767`) is filled in for you.

If the page won't load, allow Python through the Windows firewall for private networks
(Windows usually asks the first time the bridge starts). If you join a new network, restart
the bridge: it remakes the certificate to cover the new address. Because the page is served
over HTTPS, the dashboard's camera recording also works on the phone.

## Using Claude

Open [Claude Code](https://claude.com/claude-code) in this folder while the bridge is
running. The skill in `.claude/skills/line-follower-robot/` lets Claude talk to the car,
read its run logs, and help you tune it. Claude will ask before it makes the car move.
