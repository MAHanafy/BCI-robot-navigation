#!/usr/bin/env python3
"""fake_coordinator_test.py -- stand-in for experiment_coordinator to test
mi_bci.py robot mode WITHOUT the robot. Run both on an unused ROS domain
(e.g. ROS_DOMAIN_ID=99, no lab_env.sh). Plays one six-corner trial: same
state strings, same 0.65 confidence gate, same wrong-turn flow (dead end,
back out, window reopens).

    python3 fake_coordinator_test.py [seconds] [--accept-after K] [--operator-after S]

--accept-after K: after K wrong answers at a corner, accept the next one anyway
  (default 2, so a test always finishes; 0 = never).
--operator-after S: if a window stays open S seconds with no accepted decision,
  play the keyboard operator and send the correct turn (default 0 = off).
"""
import argparse
import json
import threading
import time

import rclpy
from std_msgs.msg import String

TURNS = ['RIGHT', 'RIGHT', 'LEFT', 'LEFT', 'RIGHT', 'RIGHT']
ap = argparse.ArgumentParser()
ap.add_argument('limit', nargs='?', type=float, default=240)
ap.add_argument('--accept-after', type=int, default=2)
ap.add_argument('--operator-after', type=float, default=0)
A = ap.parse_args()
rclpy.init()
n = rclpy.create_node('fake_coordinator')
pub = n.create_publisher(String, '/experiment/state', 10)
G = {'state': 'IDLE', 'corner': 0, 'wrong': 0, 'log': [], 'opened': 0.0}
lock = threading.Lock()


def st(s, sel='NONE'):
    G['state'] = s
    if s == 'WAITING_FOR_DECISION':
        G['opened'] = time.time()
    pub.publish(String(data=f'{s}:1:{sel}'))
    print(f'{time.strftime("%H:%M:%S")} state {s}', flush=True)


def on_dec(m):
    d = json.loads(m.data)
    with lock:
        if G['state'] != 'WAITING_FOR_DECISION':
            return
        if d['confidence'] < 0.65:
            print(f'  rejected {d["decision"]} {d["confidence"]:.2f}', flush=True)
            G['log'].append('rejected')
            return
        st('VALIDATING_INPUT', d['decision'])
        forced = A.accept_after and G['wrong'] >= A.accept_after
        ok = d['decision'] == TURNS[G['corner']] or forced
        G['log'].append(d.get('source', '') == 'OPERATOR' and 'operator' or ('correct' if ok else 'wrong'))
        threading.Thread(target=advance, args=(ok,), daemon=True).start()


def advance(ok):
    if ok:
        G['corner'] += 1
        G['wrong'] = 0
        if G['corner'] >= len(TURNS):
            st('NAVIGATING_TO_GOAL'); time.sleep(1.0); st('TRIAL_COMPLETE')
            return
        st('NAVIGATING_TO_DECISION_POINT')
    else:
        G['wrong'] += 1
        st('NAVIGATING_WRONG_BRANCH'); time.sleep(1.0); st('NAVIGATING_TO_DECISION_POINT')
    time.sleep(1.0); st('SETTLING_AT_DECISION_POINT'); time.sleep(0.5); st('WAITING_FOR_DECISION')


n.create_subscription(String, '/bci_decision', on_dec, 10)
threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()
while pub.get_subscription_count() == 0:
    time.sleep(0.2)
time.sleep(1.0)
st('IDLE'); time.sleep(0.5)
st('NAVIGATING_TO_DECISION_POINT'); time.sleep(1.0); st('SETTLING_AT_DECISION_POINT'); time.sleep(0.5)
st('WAITING_FOR_DECISION')
limit = A.limit
t0 = time.time()
op = n.create_publisher(String, '/bci_decision', 10)
while G['state'] != 'TRIAL_COMPLETE' and time.time() - t0 < limit:
    time.sleep(0.2)
    if A.operator_after and G['state'] == 'WAITING_FOR_DECISION' and time.time() - G['opened'] > A.operator_after:
        print(f'  operator answers {TURNS[G["corner"]]}', flush=True)
        G['opened'] = time.time()
        on_dec(String(data=json.dumps({'decision': TURNS[G['corner']], 'confidence': 1.0,
                                       'timestamp': time.time(), 'source': 'OPERATOR'})))
print('RESULT', G['state'], 'decisions:', G['log'], flush=True)
