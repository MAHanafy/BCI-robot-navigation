#!/usr/bin/env python3
"""fake_eegthingy_test.py -- stand-in for eegthingy's online decoder, to test
eeg_ws_bridge.py without a headset. Broadcasts the payload shape the bridge
reads ({"smoothed": {"decision": 0|1|2}, "buffer": [{"vote", "confidence"}]})
every 0.2 s on ws://127.0.0.1:8765.

    python3 fake_eegthingy_test.py stuck_right [seconds]   # vote RIGHT the whole time, conf 0.9
    python3 fake_eegthingy_test.py unsure      [seconds]   # RIGHT 1 s / none 1 s, conf 0.6
    python3 fake_eegthingy_test.py stuck_breaks [seconds]  # RIGHT 2.6 s / none 0.4 s, conf 0.9
"""
import asyncio
import json
import sys
import time

import websockets

MODE = sys.argv[1] if len(sys.argv) > 1 else 'stuck_right'
DUR = float(sys.argv[2]) if len(sys.argv) > 2 else 120
clients = set()


def payload(t):
    if MODE == 'stuck_right':
        vote, conf = 2, 0.9
    elif MODE == 'stuck_breaks':
        vote, conf = (2 if (t % 3.0) < 2.6 else 0), 0.9
    else:
        vote, conf = (2 if int(t) % 2 == 0 else 0), 0.6
    buf = [{'vote': vote, 'confidence': conf} for _ in range(5)]
    return json.dumps({'smoothed': {'decision': vote}, 'buffer': buf, 'final': 0})


async def handler(ws, *_):
    clients.add(ws)
    try:
        await ws.wait_closed()
    finally:
        clients.discard(ws)


async def main():
    async with websockets.serve(handler, '127.0.0.1', 8765):
        t0 = time.time()
        while time.time() - t0 < DUR:
            msg = payload(time.time() - t0)
            for c in list(clients):
                try:
                    await c.send(msg)
                except Exception:
                    pass
            await asyncio.sleep(0.2)


asyncio.run(main())
