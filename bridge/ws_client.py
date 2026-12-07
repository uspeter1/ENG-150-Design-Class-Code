#!/usr/bin/env python3
"""Tiny CLI client for bridge.py's WebSocket bridge.

Talks to the car (send a command, or just listen), and - separately - to the
workbench's own "guide" state (history tables, wizard stage, track times).
The bridge keeps its own durable copy of this (guide_state.json next to
bridge.py), so 'state' and 'note' both work with no browser tab open at all;
if a workbench tab IS connected, notes also show up there live.
No parsing of the car's own text format happens here on purpose; that's left
to the caller.

Usage:
  python ws_client.py send status
  python ws_client.py send "kp 0.05"
  python ws_client.py send log --wait 4        multi-line replies need longer
  python ws_client.py listen --wait 10         send nothing, just watch
  python ws_client.py state                    dump the guide's current state as JSON
  python ws_client.py note time "lap 3, new kd worked well"
  python ws_client.py note wheel "this run felt off-center, retrim" --which 0
  python ws_client.py note pid "good, ready for the map" --which latest
  python ws_client.py import backup.json       merge an old "Save backup file" export in
  python ws_client.py push update.json         overwrite specific fields (e.g. wizard state)

A note needs an existing entry to land on (it only appends text to one that's
already there, it won't invent a run) - so the very first run still has to
come from the workbench itself (or an import) at least once.
--which: 'latest' (default), a 0-based index, or (for 'time' only) the
entry's own key.

'import' is a two-way merge, same rules as the workbench's own backup loader:
every run in the file that the bridge doesn't already have gets added, same
runs keep whichever copy has the longer (more-annotated) label, and the
bridge's own current wizard/dial settings win over the file's (the file is
assumed to be the older, stale side). It accepts either a raw file (just the
{"lf-times-v1": [...], ...} object) or a full backup file (the
{"app": "line-follower-workbench", ..., "data": {...}} wrapper).

'push' is the opposite of 'import': the given value WINS for any singular key
it includes (wizard progress, dials, prefs) - use it to deliberately set
something, like queuing up the wizard's next kp. List-shaped keys (times,
wheel/pid history) are still unioned, never overwritten wholesale, so this
can't accidentally erase history.
"""
import argparse
import asyncio
import json
import sys

import websockets


async def run(url, outgoing, wait):
    try:
        async with websockets.connect(url, open_timeout=5) as ws:
            if outgoing is not None:
                await ws.send(json.dumps(outgoing))
            loop = asyncio.get_event_loop()
            end = loop.time() + wait
            while True:
                remaining = end - loop.time()
                if remaining <= 0:
                    break
                try:
                    msg = await asyncio.wait_for(ws.recv(), timeout=remaining)
                except asyncio.TimeoutError:
                    break
                try:
                    obj = json.loads(msg)
                except ValueError:
                    continue
                t = obj.get('type')
                if t == 'line':
                    print(obj.get('data', ''))
                elif t == 'conn':
                    print('[conn] open=%s port=%s' % (obj.get('open'), obj.get('port')), file=sys.stderr)
                elif t == 'error':
                    print('[error] %s' % obj.get('why'), file=sys.stderr)
                elif t == 'state':
                    print(json.dumps(obj.get('data'), indent=2))
                elif t == 'note_ack':
                    if obj.get('ok'):
                        print('[note] saved' + (' and shown live in the open workbench tab' if obj.get('live') else ' (no workbench tab open right now - it will show up next time one connects)'), file=sys.stderr)
                    else:
                        print('[note] could not apply: %s' % obj.get('why'), file=sys.stderr)
                elif t == 'import_ack':
                    print('[import] merged into the bridge\'s guide state' if obj.get('ok') else '[import] failed', file=sys.stderr)
                elif t == 'state_ack':
                    print('[push] saved to the bridge\'s guide state', file=sys.stderr)
    except OSError as e:
        sys.exit('Could not reach the bridge at %s: %s' % (url, e))


def main():
    parent = argparse.ArgumentParser(add_help=False)
    parent.add_argument('--url', default='ws://localhost:8765')
    parent.add_argument('--wait', type=float, default=1.5, help='seconds to wait for replies (default 1.5)')

    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest='action', required=True)

    sp = sub.add_parser('send', parents=[parent], help='send one command to the car')
    sp.add_argument('command')

    sub.add_parser('listen', parents=[parent], help='send nothing, just watch')

    sub.add_parser('state', parents=[parent], help="dump the guide's current state (history, wizard stage, track times)")

    sp = sub.add_parser('note', parents=[parent], help='leave a note on a run in the guide')
    sp.add_argument('target', choices=['time', 'wheel', 'pid'])
    sp.add_argument('text')
    sp.add_argument('--which', default='latest')

    sp = sub.add_parser('import', parents=[parent], help='merge an old backup export into the bridge\'s guide state')
    sp.add_argument('file', help='a "Save backup file" export, or a raw {"lf-times-v1": [...], ...} JSON object')

    sp = sub.add_parser('push', parents=[parent], help='overwrite specific singular fields (e.g. wizard state) - list keys still only merge')
    sp.add_argument('file', help='a raw {"lf-pid-wiz-v2": {...}, ...} JSON object with just the fields to set')

    args = p.parse_args()

    outgoing = None
    if args.action == 'send':
        outgoing = {'type': 'send', 'data': args.command}
    elif args.action == 'state':
        outgoing = {'type': 'get_state'}
    elif args.action == 'note':
        which = args.which
        if which != 'latest' and which.lstrip('-').isdigit():
            which = int(which)
        outgoing = {'type': 'note', 'target': args.target, 'text': args.text, 'which': which}
    elif args.action == 'import':
        try:
            with open(args.file, 'r', encoding='utf-8') as f:
                blob = json.load(f)
        except (OSError, ValueError) as e:
            sys.exit('Could not read %s: %s' % (args.file, e))
        data = blob.get('data') if isinstance(blob, dict) and blob.get('app') == 'line-follower-workbench' else blob
        if not isinstance(data, dict):
            sys.exit('%s does not look like a workbench backup or state object' % args.file)
        outgoing = {'type': 'import_state', 'data': data}
    elif args.action == 'push':
        try:
            with open(args.file, 'r', encoding='utf-8') as f:
                data = json.load(f)
        except (OSError, ValueError) as e:
            sys.exit('Could not read %s: %s' % (args.file, e))
        if not isinstance(data, dict):
            sys.exit('%s does not look like a JSON object' % args.file)
        outgoing = {'type': 'state', 'data': data}

    asyncio.run(run(args.url, outgoing, args.wait))


if __name__ == '__main__':
    main()
