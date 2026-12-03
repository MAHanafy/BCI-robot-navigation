#!/usr/bin/env python3
"""
eeg_ws_bridge.py -- forwards eegthingy's motor-imagery decisions to
/bci_decision, only while the coordinator's decision window is open.

eegthingy (classifier/run.py online, or sbc/lean_online) broadcasts its smoother
state over a websocket every stride (0.2 s). Like eegthingy's own robot
controller (simulation/src/tiago_maze, and the ablation's complete system),
the bridge acts on the M-of-N vote (`smoothed.decision` 1/2), not the
dwell-gated `final`, and takes the first vote that arrives while the robot is
waiting, imagery started before the stop included. One decision per imagery
episode: after sending, the vote must break (`decision` 0) or the window must
close before another is sent.

Retry limits (2026-11-19): with a vote that never broke, every reopened window
re-sent the same wrong answer at once, so the robot could loop dead end ->
back out -> same answer until the operator cancelled. Now:
  1. after a WRONG decision, the vote must break (`decision` 0, seen at any
     time) before the bridge sends again: a new imagery episode, not the old vote;
  2. after --max-wrong (default 3) wrong decisions at one corner of a trial,
     the bridge stops sending there and prints "operator decides"; the operator
     answers with the keyboard terminal. Logged as outcome `max_wrong`.

Runs in a lab shell next to the coordinator (same clock):
  python3 eeg_ws_bridge.py --subject S01 --ws ws://<eegthingy host>:8765
Events go to bci_data/<subject>/eegthingy_<time>_events.csv.
"""
import argparse
import asyncio
import json
import os
import threading
import time

import websockets
import websockets.exceptions

from mi_bci import WAYPOINTS, Events, RobotTracker, stamp, subj_dir

CONFIG = dict(
    ws_url='ws://127.0.0.1:8765',
    labels={1: 'LEFT', 2: 'RIGHT'},  # eegthingy config.LABELS: 1 left_hand, 2 right_hand
    reject_wait_s=1.5,
    outcome_wait_s=1.0,
    reconnect_s=2.0,
    max_wrong=3,
)


class Bridge:
    def __init__(self, tracker, publish, events, corners, turns, min_windows=0):
        self.tr = tracker
        self.publish = publish
        self.ev = events
        self.corners, self.turns = corners, turns
        self.min_windows = min_windows
        self.windows, self.armed, self.attempt = 0, True, 0
        self.pending = None
        self.max_wrong = CONFIG['max_wrong']
        self.need_fresh = False     # rule 1: a wrong decision was sent; wait for the vote to break
        self.wrong = {}             # rule 2: (trial, corner index) -> wrong decisions sent there
        self.handed_over = set()
        self.ignored_votes = set()

    def corner(self):
        return self.corners[min(self.tr.corner, len(self.corners) - 1)]

    def on_payload(self, p):
        self._resolve_pending()
        vote = p['smoothed']['decision']
        if vote == 0 and self.pending is None:
            self.need_fresh = False          # the decoder reset: the next vote is a new decision
        if not self.tr.window_open:
            self.windows, self.attempt = 0, 0
            self.armed = not self.need_fresh
            return
        self.windows += 1
        key = (self.tr.trial, self.tr.corner)
        if self.windows == 1:
            print(f'{self.corner()}: window open, target {self.turns[self.corner()]}'
                  + ('  (waiting for a new decision after the wrong turn)' if self.need_fresh else ''), flush=True)

        if self.max_wrong and self.wrong.get(key, 0) >= self.max_wrong:
            if key not in self.handed_over:
                self.handed_over.add(key)
                print(f'  {self.corner()}: {self.max_wrong} wrong decisions here -- operator decides '
                      f'(keyboard l/r)', flush=True)
                self.ev.row(mode='eegthingy', trial=self.tr.trial, corner=self.corner(),
                            target=self.turns[self.corner()], sent='no', outcome='max_wrong')
            return
        if vote == 0:
            self.armed = True
            return
        if vote not in CONFIG['labels']:
            # The decoder knows 4 classes (config.LABELS: 3 left_foot, 4 right_foot);
            # only the hands steer the robot. A foot vote is not a decision (it used
            # to raise KeyError and stop the bridge, 2026-11-20).
            if vote not in self.ignored_votes:
                self.ignored_votes.add(vote)
                print(f'  ignoring decoder class {vote} (not LEFT/RIGHT hand)', flush=True)
            return
        if not self.armed or self.need_fresh or self.pending or self.windows < self.min_windows:
            return

        votes = [e['confidence'] for e in p['buffer'] if e['vote'] == vote]
        decision, confidence = CONFIG['labels'][vote], sum(votes) / len(votes)
        self.armed = False
        self.attempt += 1
        self.tr.outcomes.clear()
        self.tr.awaiting = True
        self.publish(json.dumps({'decision': decision, 'confidence': confidence, 'timestamp': time.time(),
                                 'source': 'EEGTHINGY'}))
        self.pending = dict(sent=time.time(), decision=decision, confidence=confidence,
                            corner=self.corner(), attempt=self.attempt, trial=self.tr.trial,
                            key=(self.tr.trial, self.tr.corner))

    def _resolve_pending(self):
        if self.pending is None:
            return
        elapsed = time.time() - self.pending['sent']
        if self.tr.outcomes:
            outcome = self.tr.outcomes.popleft()
        elif elapsed < CONFIG['reject_wait_s']:
            return
        elif self.tr.state == 'WAITING_FOR_DECISION':
            self.tr.awaiting = False
            outcome = 'rejected'
        elif elapsed < CONFIG['reject_wait_s'] + CONFIG['outcome_wait_s']:
            return
        else:
            outcome = 'accepted'
        p, self.pending = self.pending, None
        if outcome == 'wrong':
            self.need_fresh = True
            self.wrong[p['key']] = self.wrong.get(p['key'], 0) + 1
        self.ev.row(mode='eegthingy', trial=p['trial'], corner=p['corner'], attempt=p['attempt'],
                    target=self.turns[p['corner']], decoded=p['decision'], conf=p['confidence'],
                    sent='yes', outcome=outcome)
        print(f"  {p['corner']} attempt {p['attempt']}: {p['decision']} conf {p['confidence']:.2f} -> {outcome}",
              flush=True)


async def stream(url, bridge):
    while True:
        try:
            async with websockets.connect(url) as ws:
                print(f'connected to eegthingy at {url}', flush=True)
                bridge.windows = 0
                async for msg in ws:
                    bridge.on_payload(json.loads(msg))
        # WebSocketException covers ConnectionClosed and the failed handshake seen when the
        # SSH tunnel accepts the connection before the laptop's decoder listens (2026-12-02).
        except (OSError, asyncio.TimeoutError, websockets.exceptions.WebSocketException) as e:
            print(f'eegthingy not reachable at {url} ({type(e).__name__}: {e}); retrying', flush=True)
        await asyncio.sleep(CONFIG['reconnect_s'])


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--subject', default='S00')
    ap.add_argument('--ws', default=CONFIG['ws_url'])
    ap.add_argument('--waypoints', default=WAYPOINTS)
    ap.add_argument('--decision-topic', default='/bci_decision')
    ap.add_argument('--state-topic', default='/experiment/state')
    ap.add_argument('--min-windows', type=int, default=0,
                    help="broadcasts to wait after the window opens before acting (eegthingy's validated "
                         'system: 0); 15 keeps all EEG from before the window out of the vote '
                         '(2 s epoch + 5-window vote at 0.2 s stride)')
    ap.add_argument('--max-wrong', type=int, default=CONFIG['max_wrong'],
                    help='wrong decisions at one corner before the operator takes over (0 = no limit)')
    a = ap.parse_args()

    import rclpy
    import yaml
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String

    with open(a.waypoints) as f:
        wp = yaml.safe_load(f)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('eeg_ws_bridge', enable_rosout=False)
    pub = node.create_publisher(String, a.decision_topic, 10)
    tracker = RobotTracker()
    node.create_subscription(String, a.state_topic, lambda m: tracker.on_state(m.data), 10)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    events = Events(os.path.join(subj_dir(a), f'eegthingy_{stamp()}_events.csv'))
    bridge = Bridge(tracker, lambda s: pub.publish(String(data=s)), events,
                    wp['corner_sequence'], wp['turn_directions'], a.min_windows)
    bridge.max_wrong = a.max_wrong
    try:
        asyncio.run(stream(a.ws, bridge))
    except KeyboardInterrupt:
        print('stopped (Ctrl-C)')
    finally:
        events.f.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
