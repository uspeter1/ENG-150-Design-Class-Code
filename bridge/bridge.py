#!/usr/bin/env python3
"""Serial <-> WebSocket bridge for the line-follower car.

Run this on whichever machine holds the car's serial port - the HC-05's
paired Bluetooth COM port, or a plain USB-serial port. Any number of
WebSocket clients can connect at once (the workbench.html dashboard, and
Claude's ws_client.py): every line the car sends is broadcast to all of
them, and a command from any client is written to the car. Writes are
serialized through one lock so two clients sending at once can never
interleave mid-line on the wire.

Usage:
  python bridge.py --mock                   fake car, no hardware needed
  python bridge.py --port COM7              force a specific port
  python bridge.py                          auto-detect a Bluetooth/HC-05 port
  python bridge.py --baud 115200 --ws-port 9000

Also serves a phone-friendly control + camera page (phone.html) over
self-signed HTTPS/WSS, so a phone (e.g. on its own hotspot, with the laptop
joined to it - nothing touches the home network) can drive the car and
record video + timestamped stills for Claude to compare against telemetry.
Open https://<this machine's LAN IP>:<--https-port> on the phone (printed at
startup) and accept the one-time "certificate isn't trusted" warning.
"""
import argparse
import asyncio
import datetime
import http.server
import ipaddress
import math
import mimetypes
import json
import os
import queue
import re
import socket
import ssl
import sys
import threading
import time
from urllib.parse import urlparse, parse_qs

import websockets

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    serial = None
    list_ports = None

RECONNECT_INTERVAL = 3.0
BT_NAME_RE = re.compile(r'bluetooth|hc-0?5|standard serial over bluetooth', re.I)

# Guide state (workbench.html's own dbCache: track times, wheel/PID run
# history, wizard progress, dials) - the bridge persists the last copy any
# client published, so it survives a restart and so a note can be applied
# even when no browser tab is attached. TARGET_KEY maps the short names used
# by the note protocol to workbench.html's actual storage keys.
TARGET_KEY = {'time': 'lf-times-v1', 'wheel': 'lf-wheel-history-v2', 'pid': 'lf-pid-history-v2'}

# ---- Two-way merge, mirroring workbench.html's mergeState()/mergeLists() exactly ----
LIST_KEYS = ['lf-times-v1', 'lf-wheel-history-v2', 'lf-pid-history-v2']
_RUN_FIELDS = ['speed', 'kp', 'kd', 'trim', 'avgErr', 'worst', 'sps', 'lost', 'steer', 'dur', 'why']


def _same_entry(a, b, list_key):
    if list_key == 'lf-times-v1':
        if a.get('key') and b.get('key'):
            return a['key'] == b['key']
        return (a.get('t'), a.get('label'), a.get('at'), a.get('src')) == (b.get('t'), b.get('label'), b.get('at'), b.get('src'))
    return all(a.get(f) == b.get(f) for f in _RUN_FIELDS)


def _merge_list(a, b, list_key):
    out = [dict(x) for x in (a or [])]
    for x in (b or []):
        i = next((n for n, y in enumerate(out) if _same_entry(y, x, list_key)), None)
        if i is None:
            out.append(dict(x))
        elif len(str(x.get('label') or '')) > len(str(out[i].get('label') or '')):
            out[i] = dict(x)
    return out


# Run log: unioned by run identity (copies of one run recorded by several tabs
# are combined field by field), minus deleted runs ("tombstones", themselves a
# unioned list), so a tab holding an old copy can never bring a deleted run back.
# Mirrors workbench.html's mergeRunLogs()/runLogKey()/mergeKeyLists() exactly.
RUNLOG_KEY = 'lf-runlog-v1'
RUNLOG_DEL = 'lf-runlog-deleted-v1'


def runlog_key(e):
    return ('id:' + str(e['runId'])) if e.get('runId') else ('at:' + str(e.get('at') or ''))


def _merge_keys(a, b):
    out, seen = [], set()
    for k in list(a or []) + list(b or []):
        if k not in seen:
            seen.add(k); out.append(k)
    return out[-500:]


def merge_runlog(a, b, dels):
    dead = set(dels or [])
    out, idx = [], {}
    for e in list(a or []) + list(b or []):
        if not isinstance(e, dict):
            continue
        k = runlog_key(e)
        if k in dead:
            continue
        if k not in idx:
            idx[k] = len(out); out.append(json.loads(json.dumps(e)))
            continue
        t = out[idx[k]]
        for f, v in e.items():
            cur = t.get(f)
            if (cur is None or (cur == 0 and not isinstance(cur, bool))) and v is not None:
                t[f] = v
    return out[:50]


def merge_state(base, incoming, prefer_incoming_scalars=True):
    """Unions the list-shaped keys (nothing from either side is dropped,
    same-run entries keep whichever has the longer/more-annotated label).
    For the singular keys (wizard progress, dials, prefs) there's no history
    to union, so whichever side is the fresher one for the caller's purpose
    just wins outright when it has a value - 'incoming' for an ordinary
    publish from a live browser (it's always the newest), 'base' (the
    bridge's current copy) when importing an old backup blob instead."""
    base = base or {}; incoming = incoming or {}
    merged = {}
    first, second = (incoming, base) if prefer_incoming_scalars else (base, incoming)
    merged[RUNLOG_DEL] = _merge_keys(first.get(RUNLOG_DEL), second.get(RUNLOG_DEL))
    merged[RUNLOG_KEY] = merge_runlog(first.get(RUNLOG_KEY), second.get(RUNLOG_KEY), merged[RUNLOG_DEL])
    for k in LIST_KEYS:
        merged[k] = _merge_list(base.get(k), incoming.get(k), k)
    for k in set(base) | set(incoming):
        if k in merged:
            continue
        fresh, other = (incoming, base) if prefer_incoming_scalars else (base, incoming)
        merged[k] = fresh[k] if fresh.get(k) is not None else other.get(k)
    return merged


def apply_note(state, target, which, text):
    """Returns (ok, result): result is the updated state on success, or a
    reason string on failure. Mirrors workbench.html's applyNote() exactly -
    same 'which' semantics (latest / 0-based index / key) - so a note applied
    here (no browser attached) and one applied live in the browser land the
    same way."""
    key = TARGET_KEY.get(target)
    if key is None:
        return False, 'unknown target: %r' % target
    state = dict(state or {})
    arr = state.get(key)
    if not isinstance(arr, list) or not arr:
        return False, 'no %s entries yet - nothing to note' % target
    arr = list(arr)
    if which is None or which == 'latest':
        i = len(arr) - 1
    elif isinstance(which, (int, float)):
        i = int(which)
        if i < 0 or i >= len(arr):
            return False, 'index %d is out of range (0..%d)' % (i, len(arr) - 1)
    else:
        i = next((n for n, e in enumerate(arr) if isinstance(e, dict) and e.get('key') == which), None)
        if i is None:
            return False, 'no entry with key %r' % which
    entry = dict(arr[i])
    entry['label'] = (str(entry['label']) + ' — ' + text) if entry.get('label') else text
    arr[i] = entry
    state[key] = arr
    return True, state


def find_bt_port():
    if list_ports is None:
        return None
    hits = []
    for p in list_ports.comports():
        desc = ' '.join(filter(None, [p.description, p.manufacturer]))
        if BT_NAME_RE.search(desc):
            hits.append(p.device)
    if len(hits) == 1:
        return hits[0]
    if len(hits) > 1:
        print('Multiple Bluetooth-looking ports found: %s - pass --port to pick one.' % hits, file=sys.stderr)
    elif list_ports is not None:
        all_ports = [p.device for p in list_ports.comports()]
        if all_ports:
            print('No Bluetooth-looking port found. Ports present: %s - pass --port to pick one.' % all_ports, file=sys.stderr)
    return None


def local_ipv4s():
    """Every non-loopback IPv4 address this machine currently has - e.g. the
    one on the phone's hotspot once the laptop joins it. Tries two ways since
    neither is reliable alone (the hostname may not resolve on an isolated
    hotspot with no DNS; the "connect" trick needs some default route)."""
    ips = set()
    try:
        for info in socket.getaddrinfo(socket.gethostname(), None, socket.AF_INET):
            ip = info[4][0]
            if not ip.startswith('127.') and not ip.startswith('169.254.'):
                ips.add(ip)
    except OSError:
        pass
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        try:
            s.connect(('8.8.8.8', 80))
            ips.add(s.getsockname()[0])
        finally:
            s.close()
    except OSError:
        pass
    return sorted(ips)


def ensure_cert(cert_path, key_path, ips):
    """Makes sure cert_path/key_path hold a self-signed cert covering every
    address in ips (plus localhost/127.0.0.1), regenerating only if the
    cached one doesn't already cover them - e.g. a new hotspot subnet."""
    from cryptography import x509   # caller is expected to handle ImportError

    def covers(cert_bytes):
        try:
            cert = x509.load_pem_x509_certificate(cert_bytes)
            san = cert.extensions.get_extension_for_class(x509.SubjectAlternativeName).value
            have = {str(v) for v in san.get_values_for_type(x509.IPAddress)}
            return all(ip in have for ip in ips)
        except Exception:
            return False

    if os.path.exists(cert_path) and os.path.exists(key_path):
        with open(cert_path, 'rb') as f:
            if covers(f.read()):
                return

    from cryptography.hazmat.primitives import hashes, serialization
    from cryptography.hazmat.primitives.asymmetric import rsa
    from cryptography.x509.oid import NameOID

    key = rsa.generate_private_key(public_exponent=65537, key_size=2048)
    name = x509.Name([x509.NameAttribute(NameOID.COMMON_NAME, 'line-follower-bridge')])
    san = [x509.DNSName('localhost'), x509.IPAddress(ipaddress.ip_address('127.0.0.1'))]
    for ip in ips:
        try:
            san.append(x509.IPAddress(ipaddress.ip_address(ip)))
        except ValueError:
            pass
    now = datetime.datetime.now(datetime.timezone.utc)
    cert = (x509.CertificateBuilder()
            .subject_name(name).issuer_name(name)
            .public_key(key.public_key())
            .serial_number(x509.random_serial_number())
            .not_valid_before(now - datetime.timedelta(days=1))
            .not_valid_after(now + datetime.timedelta(days=3650))
            .add_extension(x509.SubjectAlternativeName(san), critical=False)
            .sign(key, hashes.SHA256()))
    with open(key_path, 'wb') as f:
        f.write(key.private_bytes(encoding=serialization.Encoding.PEM,
                                   format=serialization.PrivateFormat.TraditionalOpenSSL,
                                   encryption_algorithm=serialization.NoEncryption()))
    with open(cert_path, 'wb') as f:
        f.write(cert.public_bytes(serialization.Encoding.PEM))
    print('Generated a self-signed certificate covering: %s' % ', '.join(ips + ['127.0.0.1', 'localhost']))


_UPLOAD_NAME_RE = re.compile(r'^[A-Za-z0-9_.-]+$')


def _safe_component(s):
    # Must be non-empty, allowlisted characters only, and never a dot-segment -
    # this is what keeps /upload from being used to write outside recordings/.
    return bool(s) and bool(_UPLOAD_NAME_RE.match(s)) and s not in ('.', '..')


def make_phone_handler(recordings_dir, routes, wss_port):
    """routes: {url path -> html file path}. Each path also answers at
    "<path>.html", e.g. routes={'/phone': ...} serves both /phone and
    /phone.html."""
    def resolve(path):
        for p, file_path in routes.items():
            if path == p or path == p + '.html':
                return file_path
        return None

    class PhoneHTTPHandler(http.server.BaseHTTPRequestHandler):
        def _send(self, code, body=b'', content_type='text/plain; charset=utf-8'):
            if isinstance(body, str):
                body = body.encode('utf-8')
            self.send_response(code)
            self.send_header('Content-Type', content_type)
            self.send_header('Content-Length', str(len(body)))
            self.end_headers()
            if body:
                self.wfile.write(body)

        def do_GET(self):
            path = urlparse(self.path).path
            file_path = resolve(path)
            if file_path:
                try:
                    with open(file_path, 'r', encoding='utf-8') as f:
                        html = f.read()
                except OSError:
                    self._send(404, '%s not found next to bridge.py' % os.path.basename(file_path))
                    return
                html = html.replace('__WSS_PORT__', str(wss_port))
                self._send(200, html, 'text/html; charset=utf-8')
                return
            if path.startswith('/recordings/'):
                self._serve_recording(path[len('/recordings/'):])
                return
            self._send(404, 'not found')

        def _serve_recording(self, rel):
            # rel is "<run-id>/<name>" - same strict validation as uploads, so this
            # can't be used to read anything outside recordings_dir.
            parts = rel.split('/')
            if len(parts) != 2 or not _safe_component(parts[0]) or not _safe_component(parts[1]):
                self._send(400, 'bad path')
                return
            full = os.path.join(recordings_dir, parts[0], parts[1])
            if not os.path.isfile(full):
                self._send(404, 'not found')
                return
            try:
                with open(full, 'rb') as f:
                    body = f.read()
            except OSError:
                self._send(500, 'could not read file')
                return
            ctype = mimetypes.guess_type(parts[1])[0] or 'application/octet-stream'
            self._send(200, body, ctype)

        def do_POST(self):
            if urlparse(self.path).path != '/upload':
                self._send(404, 'not found')
                return
            q = parse_qs(urlparse(self.path).query)
            run_id = (q.get('run') or [''])[0]
            name = (q.get('name') or [''])[0]
            if not _safe_component(run_id) or not _safe_component(name):
                self._send(400, 'bad run or name')
                return
            try:
                length = int(self.headers.get('Content-Length', 0))
            except ValueError:
                length = 0
            if length <= 0 or length > 200 * 1024 * 1024:
                self._send(400, 'bad content-length')
                return
            run_dir = os.path.join(recordings_dir, run_id)
            os.makedirs(run_dir, exist_ok=True)
            target = os.path.join(run_dir, name)
            remaining = length
            with open(target, 'wb') as f:
                while remaining > 0:
                    chunk = self.rfile.read(min(65536, remaining))
                    if not chunk:
                        break
                    f.write(chunk)
                    remaining -= len(chunk)
            print('Saved upload: %s (%d bytes)' % (os.path.join(run_id, name), length))
            self._send(200, 'ok')

        def log_message(self, fmt, *args):
            pass  # the bridge prints what matters itself; keep the console quiet

    return PhoneHTTPHandler


def serve_https(host, port, cert_path, key_path, recordings_dir, routes, wss_port):
    handler = make_phone_handler(recordings_dir, routes, wss_port)
    httpd = http.server.ThreadingHTTPServer((host, port), handler)
    ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
    ctx.load_cert_chain(cert_path, key_path)
    httpd.socket = ctx.wrap_socket(httpd.socket, server_side=True)
    httpd.serve_forever()


class MockCar:
    """In-process fake car: enough of the firmware's serial protocol to
    exercise the whole bridge + workbench pipeline without real hardware."""

    def __init__(self):
        self.running = False
        self.switch_closed = False
        self.kp, self.ki, self.kd = 0.04, 0.0, 0.001
        self.speed, self.slow, self.trim, self.delay = 120, 0.0, 0, 5
        self.fast, self.look, self.laps, self.bars = 180, 3, 3, 5
        self.memory, self.map_saved, self.bootmode = 'OFF', False, 'off'
        self.tele = False
        self._last_tele = 0.0
        self.trim_armed = False      # 'autotrim' typed: the next go is a 2 s trim run
        self.last_log = None         # text 'log' prints, like the car's EEPROM run log
        self._out = queue.Queue()
        for l in ("PID line follower ready. Car is STOPPED - type 'go' to run.",):
            self._out.put(l)

    def write(self, data):
        for raw in data.decode('utf-8', 'ignore').splitlines():
            self._handle(raw.strip())

    def _emit(self, line):
        self._out.put(line)

    def _status(self):
        self._emit('running=%s  switch=%s' % ('YES' if self.running else 'no', 'CLOSED' if self.switch_closed else 'open'))
        self._emit('kp=%.4f  ki=%.4f  kd=%.4f' % (self.kp, self.ki, self.kd))
        self._emit('speed=%d  slow=%.2f  trim=%d  reverse=on  line=LOW' % (self.speed, self.slow, self.trim))
        self._emit('memory=%s  map=%s  fast=%d  look=%d  laps=%d  bars=%d' % (self.memory, 'yes' if self.map_saved else 'none', self.fast, self.look, self.laps, self.bars))
        self._emit('bootmode=%s  delay=%d s' % (self.bootmode, self.delay))

    def _handle(self, cmd):
        low = cmd.lower()
        if not low:
            return
        parts = low.split(None, 1)
        name, arg = parts[0], (parts[1] if len(parts) > 1 else '')
        try:
            if name == 'go':
                self.running = True; self._emit('GO')
                if self.trim_armed:
                    self.trim_armed = False
                    threading.Timer(2.0, self._finish_trim_run).start()
            elif name == 'autotrim':
                self.trim_armed = True
                self._emit('Trim run ARMED (max 6 s). On a straight: go or switch.')
            elif name == 'stop':
                self.running = False; self._emit('STOPPED')
            elif name == 'status':
                self._status()
            elif name == 'sensors':
                self._emit('..#..')
            elif name == 'kp':
                self.kp = float(arg); self._status()
            elif name == 'ki':
                self.ki = float(arg); self._status()
            elif name == 'kd':
                self.kd = float(arg); self._status()
            elif name in ('speed', 'base'):
                self.speed = int(float(arg)); self._status()
            elif name == 'trim':
                self.trim = int(float(arg)); self._status()
            elif name == 'slow':
                self.slow = float(arg); self._status()
            elif name == 'fast':
                self.fast = int(float(arg)); self._status()
            elif name == 'look':
                self.look = int(float(arg)); self._status()
            elif name == 'laps':
                self.laps = int(float(arg)); self._status()
            elif name == 'bars':
                self.bars = int(float(arg)); self._status()
            elif name == 'delay':
                self.delay = int(float(arg)); self._status()
            elif name == 'log':
                for l in (self.last_log or 'No run logged yet.').split('\n'):
                    self._emit(l)
            elif name == 'tele':
                self.tele = (arg == 'on')
                self._emit('mask  err corr L R [seg]' if self.tele else 'Telemetry off')
            else:
                self._emit('Unknown: ' + name)
        except ValueError:
            self._emit('Usage: ' + name + ' <number>')

    def _finish_trim_run(self):
        # Same order as the real car: log written, trim result, then STOPPED.
        if not self.running:
            return
        self.running = False
        old, avg = self.trim, -2.9
        self.trim = max(-30, min(30, old + round(200 * avg / max(self.speed, 1))))
        self.last_log = '\n'.join([
            'LAST RUN: 2.0 s, ended by autotrim finishing',
            'settings: kp %.4f  ki %.4f  kd %.4f  speed %d  trim %d  slow %.2f' % (self.kp, self.ki, self.kd, self.speed, old, self.slow),
            'TRIM RUN: 1.5 s of straight used, ended by a curve. Average steering %.1f. Trim %d -> %d (saved).' % (avg, old, self.trim),
            'error (0 = centered, 2000 = outermost sensor): average 120  worst 500',
            'swings across the line: 2 (1.0 per second)  line lost: 0  bars seen: 0',
            'average steering: -3  (near 0 on a straight when trim is right; + = kept steering right)',
            'trace, worst error every 100 ms (+ = line was right of center):',
            '0 0 496 0 -496 0 0 0 0 0 0 0 0 -496 0',
            '0 0 0 0 0'])
        self._emit('Run logged (2.0 s). Re-plug the laptop and type \'log\'.')
        self._emit('Trim run: 1.5 s of straight, ended by a curve')
        self._emit('average steering needed = %.1f   trim %d -> %d' % (avg, old, self.trim))
        self._emit("Trim saved. Run 'autotrim' again until the average is within about +/-2.")
        self._emit('STOPPED')

    def readline(self):
        if self.running and self.tele:
            now = time.monotonic()
            if now - self._last_tele >= 0.1:
                self._last_tele = now
                return self._fake_tele_line(now)
        try:
            return self._out.get(timeout=0.2)
        except queue.Empty:
            return None

    def _fake_tele_line(self, now):
        # A believable gentle wander, just so the telemetry-capture feature has
        # something real to parse and save when testing with no hardware.
        err = int(400 * math.sin(now * 1.3))
        corr = int(err * 0.05)
        L = max(0, min(255, self.speed - corr))
        R = max(0, min(255, self.speed + corr))
        mask = '..#..' if abs(err) < 300 else ('.#...' if err < 0 else '...#.')
        return '%s %d %d %d %d' % (mask, err, corr, L, R)

    def close(self):
        pass


class RealCar:
    """Thin wrapper so RealCar and MockCar present the same interface."""

    def __init__(self, port, baud):
        # write_timeout: a Bluetooth link that has half-dropped can block a write
        # forever, which used to freeze every client of the bridge.
        self._ser = serial.Serial(port, baud, timeout=0.2, write_timeout=2)

    def write(self, data):
        self._ser.write(data)

    def readline(self):
        line = self._ser.readline()
        if not line:
            return None
        return line.decode('utf-8', 'ignore').rstrip('\r\n')

    def close(self):
        self._ser.close()


class Bridge:
    def __init__(self, open_car, loop, state_file=None):
        self.open_car = open_car   # callable () -> car object
        self.loop = loop
        self.car = None
        self.port_name = None
        self.write_lock = threading.Lock()
        self.clients = set()
        self.connected = False
        self.state_file = state_file
        self.last_state = self._load_state_file()   # the guide's last known state, file-backed

    def _load_state_file(self):
        if not self.state_file or not os.path.exists(self.state_file):
            return None
        try:
            with open(self.state_file, 'r', encoding='utf-8') as f:
                return json.load(f)
        except (OSError, ValueError) as e:
            print('Could not read %s (%s) - starting with no saved guide state.' % (self.state_file, e), file=sys.stderr)
            return None

    def _save_state_file(self):
        if not self.state_file:
            return
        tmp = self.state_file + '.tmp'
        try:
            with open(tmp, 'w', encoding='utf-8') as f:
                json.dump(self.last_state, f)
            os.replace(tmp, self.state_file)
        except OSError as e:
            print('Could not save %s: %s' % (self.state_file, e), file=sys.stderr)

    # ---- car connection lifecycle (runs on the reader thread) ----
    def reader_thread(self):
        while True:
            try:
                self.car, self.port_name = self.open_car()
            except Exception as e:
                self._set_connected(False, None)
                print('Could not open car: %s - retrying in %.0fs' % (e, RECONNECT_INTERVAL), file=sys.stderr)
                time.sleep(RECONNECT_INTERVAL)
                continue
            self._set_connected(True, self.port_name)
            print('Connected to %s' % self.port_name)
            try:
                while True:
                    line = self.car.readline()
                    if line is not None:
                        self._broadcast_line(line)
            except Exception as e:
                print('Lost the car (%s) - reconnecting...' % e, file=sys.stderr)
            finally:
                try:
                    self.car.close()
                except Exception:
                    pass
                self.car = None
                self._set_connected(False, self.port_name)
            time.sleep(RECONNECT_INTERVAL)

    def _set_connected(self, open_, port):
        self.connected = open_
        asyncio.run_coroutine_threadsafe(self._broadcast({'type': 'conn', 'open': open_, 'port': port}), self.loop)

    def _broadcast_line(self, line):
        asyncio.run_coroutine_threadsafe(self._broadcast({'type': 'line', 'data': line}), self.loop)

    async def _broadcast(self, obj, except_ws=None):
        if not self.clients:
            return
        msg = json.dumps(obj)
        dead = []
        for ws in list(self.clients):
            if ws is except_ws:
                continue
            try:
                await ws.send(msg)
            except Exception:
                dead.append(ws)
        for ws in dead:
            self.clients.discard(ws)

    def send_to_car(self, text):
        car = self.car
        if not car:
            return False
        try:
            with self.write_lock:
                car.write((text + '\n').encode('utf-8'))
        except Exception as e:
            print('Write to the car failed (%s)' % e, file=sys.stderr)
            return False
        return True

    # ---- websocket side ----
    # Besides relaying the car's own serial lines, the bridge carries a second,
    # content-agnostic lane for the workbench's own app state ("the guide"):
    #   state        - a client (the workbench) publishes its current state;
    #                the bridge merges it into its own copy (so a note Claude
    #                left between two publishes never gets clobbered by a
    #                slightly-stale one) and saves it, no broadcast (so the
    #                publisher never gets its own state echoed back - that
    #                would otherwise be a feedback loop since the workbench
    #                re-publishes on every change).
    #   get_state    - any client (typically Claude) asks for the latest known
    #                state; the bridge replies to that client only, straight
    #                from its own file-backed copy - works with no browser
    #                attached, and survives a bridge restart.
    #   import_state - a client (typically Claude, importing an old backup
    #                export) merges a whole blob in at once, preferring the
    #                bridge's own current values for anything the import and
    #                the bridge both have (the import is the stale side here),
    #                while still pulling in every run the import has that the
    #                bridge doesn't. Broadcasts the merged result so a live
    #                workbench tab picks it up too.
    #   note         - a client (typically Claude) asks to leave a note on a
    #                run. The bridge applies it directly to its own canonical
    #                copy (and saves it) regardless of who is connected, AND
    #                broadcasts it to every OTHER client so a live workbench
    #                tab applies it to its own view immediately too. The ack
    #                reports both: whether it was saved durably, and whether
    #                a live tab was there to show it right away.
    async def handler(self, websocket):
        self.clients.add(websocket)
        try:
            await websocket.send(json.dumps({'type': 'conn', 'open': self.connected, 'port': self.port_name}))
            async for raw in websocket:
                try:
                    obj = json.loads(raw)
                except ValueError:
                    continue
                t = obj.get('type')
                if t == 'send':
                    # in a worker thread, so a slow write never stalls the other clients
                    ok = await asyncio.get_running_loop().run_in_executor(None, self.send_to_car, str(obj.get('data', '')))
                    if not ok:
                        await websocket.send(json.dumps({'type': 'error', 'why': 'car not connected'}))
                elif t == 'state':
                    before = self.last_state
                    self.last_state = merge_state(self.last_state, obj.get('data'), prefer_incoming_scalars=True)
                    self._save_state_file()
                    await websocket.send(json.dumps({'type': 'state_ack', 'ok': True}))
                    # Let other open tabs pick up run-log changes (a new run, or a
                    # deletion). Only when the run log actually changed, so tabs
                    # re-publishing the merged result can't ping-pong forever.
                    def _canon(st):
                        st = st or {}
                        return (sorted(json.dumps(e, sort_keys=True) for e in (st.get(RUNLOG_KEY) or [])),
                                sorted(str(k) for k in (st.get(RUNLOG_DEL) or [])))
                    changed = _canon(before) != _canon(self.last_state)
                    if changed and len(self.clients) > 1:
                        await self._broadcast({'type': 'state', 'data': self.last_state}, except_ws=websocket)
                elif t == 'get_state':
                    await websocket.send(json.dumps({'type': 'state', 'data': self.last_state}))
                elif t == 'import_state':
                    self.last_state = merge_state(self.last_state, obj.get('data'), prefer_incoming_scalars=False)
                    self._save_state_file()
                    await self._broadcast({'type': 'state', 'data': self.last_state}, except_ws=websocket)
                    await websocket.send(json.dumps({'type': 'import_ack', 'ok': True}))
                elif t == 'note':
                    ok, result = apply_note(self.last_state, obj.get('target'), obj.get('which'), obj.get('text'))
                    why = None
                    if ok:
                        self.last_state = result
                        self._save_state_file()
                    else:
                        why = result
                    others = len(self.clients) - 1
                    if others > 0:
                        await self._broadcast({'type': 'note', 'target': obj.get('target'), 'which': obj.get('which'), 'text': obj.get('text')}, except_ws=websocket)
                    await websocket.send(json.dumps({'type': 'note_ack', 'ok': ok, 'why': why, 'live': others > 0}))
        finally:
            self.clients.discard(websocket)


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--port', help='serial port, e.g. COM7 (default: auto-detect a Bluetooth port)')
    p.add_argument('--baud', type=int, default=9600, help='baud rate (default 9600, matches the sketch)')
    p.add_argument('--ws-host', default='localhost')
    p.add_argument('--ws-port', type=int, default=8765)
    p.add_argument('--mock', action='store_true', help='fake car in-process, no hardware needed')
    p.add_argument('--state-file', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), 'guide_state.json'),
                    help='where the guide state (history, notes) is saved so it survives a restart and works with no browser attached; pass "" to disable')
    here = os.path.dirname(os.path.abspath(__file__))
    p.add_argument('--no-phone', action='store_true', help='skip the phone control/camera page entirely (no cert needed)')
    p.add_argument('--phone-host', default='0.0.0.0', help='interface the phone-facing servers bind to (default: all interfaces, e.g. the hotspot)')
    p.add_argument('--https-port', type=int, default=8766, help='phone control page + upload endpoint')
    p.add_argument('--wss-port', type=int, default=8767, help='secure WebSocket for the phone page (separate from --ws-port, which stays plain for the desktop workbench)')
    p.add_argument('--cert', default=os.path.join(here, 'bridge_cert.pem'))
    p.add_argument('--key', default=os.path.join(here, 'bridge_key.pem'))
    p.add_argument('--recordings-dir', default=os.path.join(here, 'recordings'))
    args = p.parse_args()
    state_file = args.state_file or None

    if args.mock:
        def open_car():
            return MockCar(), 'MOCK'
    else:
        if serial is None:
            sys.exit('pyserial is not installed. Run: pip install pyserial')

        def open_car():
            port = args.port or find_bt_port()
            if not port:
                raise RuntimeError('no serial port specified or detected')
            return RealCar(port, args.baud), port

    async def run():
        loop = asyncio.get_running_loop()
        bridge = Bridge(open_car, loop, state_file=state_file)
        threading.Thread(target=bridge.reader_thread, daemon=True).start()

        phone_servers = []
        if not args.no_phone:
            ips = local_ipv4s()
            try:
                ensure_cert(args.cert, args.key, ips)
            except ImportError:
                print('Skipping the phone control page: "cryptography" is not installed (pip install cryptography). Everything else still works.', file=sys.stderr)
            else:
                os.makedirs(args.recordings_dir, exist_ok=True)
                # workbench.html lives at the project root, one level up from
                # bridge.py (which sits in bridge/ with phone.html).
                workbench_path = os.path.join(os.path.dirname(here), 'workbench.html')
                routes = {'/phone': os.path.join(here, 'phone.html'), '/': os.path.join(here, 'phone.html'),
                          '/dashboard': workbench_path, '/workbench': workbench_path}
                wss_ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
                wss_ctx.load_cert_chain(args.cert, args.key)
                phone_servers.append(await websockets.serve(bridge.handler, args.phone_host, args.wss_port, ssl=wss_ctx))
                threading.Thread(target=serve_https, args=(args.phone_host, args.https_port, args.cert, args.key, args.recordings_dir, routes, args.wss_port), daemon=True).start()
                if ips:
                    for ip in ips:
                        print('Phone control:  https://%s:%d/phone      (accept the one-time certificate warning)' % (ip, args.https_port))
                        print('Full dashboard: https://%s:%d/dashboard' % (ip, args.https_port))
                else:
                    print('Phone control/dashboard: https://<this machine\'s IP>:%d/phone or /dashboard - no LAN/hotspot IP detected yet; join it first.' % args.https_port)

        async with websockets.serve(bridge.handler, args.ws_host, args.ws_port):
            print('Bridge listening on ws://%s:%d%s' % (args.ws_host, args.ws_port, ' (mock car)' if args.mock else ''))
            if state_file:
                print('Guide state: %s%s' % (state_file, ' (loaded)' if bridge.last_state is not None else ' (none yet)'))
            await asyncio.Future()  # run forever

    try:
        asyncio.run(run())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
