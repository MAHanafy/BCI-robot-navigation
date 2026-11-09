#!/usr/bin/env python3
"""fake_coordinator_test.py -- stand-in for experiment_coordinator to test
mi_bci.py robot mode WITHOUT the robot. Run both on an unused ROS domain
(e.g. ROS_DOMAIN_ID=99, no lab_env.sh). Plays one six-corner trial: same
state strings, same 0.65 confidence gate, same wrong-turn flow (dead end,
back out, window reopens). After 2 wrong answers at a corner it accepts the
next one so the test always finishes.
"""
import json
import sys
import threading
import time

import rclpy
from std_msgs.msg import String

TURNS = ['RIGHT', 'RIGHT', 'LEFT', 'LEFT', 'RIGHT', 'RIGHT']
rclpy.init()
n = rclpy.create_node('fake_coordinator')
pub = n.create_publisher(String, '/experiment/state', 10)
G = {'state': 'IDLE', 'corner': 0, 'wrong': 0, 'log': []}
lock = threading.Lock()


def st(s, sel='NONE'):
    G['state'] = s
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
        ok = d['decision'] == TURNS[G['corner']] or G['wrong'] >= 2
        G['log'].append('correct' if ok else 'wrong')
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
limit = float(sys.argv[1]) if len(sys.argv) > 1 else 240
t0 = time.time()
while G['state'] != 'TRIAL_COMPLETE' and time.time() - t0 < limit:
    time.sleep(0.2)
print('RESULT', G['state'], 'decisions:', G['log'], flush=True)
