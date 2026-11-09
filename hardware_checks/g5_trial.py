#!/usr/bin/env python3
"""g5_trial.py -- G5: one supervised trial THROUGH THE EXPERIMENT COORDINATOR
on the real robot (lab network only). Sends START on /experiment/cmd, then
answers each decision window from a scripted list, the way the keyboard
operator would (/experiment/cmd LEFT|RIGHT, confidence 1.0). In every
decision window it first runs no-motion AMCL updates (our /lab/amcl only),
because AMCL doesn't update while the robot stands still and the end of
each leg's turn widens its estimate (G2, 2026-11-08).

    python3 g5_trial.py LEFT,RIGHT,RIGHT,RIGHT,LEFT,LEFT,LEFT,RIGHT,RIGHT
    python3 g5_trial.py HOME      # coordinator's multi-hop return to START, then settle
Hardware maze correct turns: C1 R, C2 R, C3 L, C4 L, C5 R, C6 R.
A wrong answer sends the robot into that corner's dead-end stub, then the
same corner's window reopens -- the next item in the list answers it.
Ctrl-C or --timeout sends CANCEL.
"""
import argparse
import sys
import time

import rclpy
from std_msgs.msg import String
from std_srvs.srv import Empty

ap = argparse.ArgumentParser()
ap.add_argument('decisions')
ap.add_argument('--settle', type=int, default=25)
ap.add_argument('--timeout', type=float, default=600)
a = ap.parse_args()
seq = [d.strip().upper() for d in a.decisions.split(',') if d.strip()]
HOME = seq == ['HOME']
assert HOME or all(d in ('LEFT', 'RIGHT') for d in seq), seq

rclpy.init()
n = rclpy.create_node('lab_g5_trial', enable_rosout=False)
cmd = n.create_publisher(String, '/experiment/cmd', 10)
nomo = n.create_client(Empty, '/lab/request_nomotion_update')
g = {'state': None, 'changed': False}


def on_state(m):
    s = m.data.split(':')[0]
    if s != g['state']:
        g['state'], g['changed'] = s, True
        print(f'{time.time() - t0:6.1f}s  state {s}', flush=True)


n.create_subscription(String, '/experiment/state', on_state, 10)
t0 = time.time()
while cmd.get_subscription_count() == 0 and time.time() - t0 < 10:
    rclpy.spin_once(n, timeout_sec=0.2)
if cmd.get_subscription_count() == 0:
    sys.exit('coordinator not listening on /experiment/cmd')
for _ in range(5):
    rclpy.spin_once(n, timeout_sec=0.1)


def send(text):
    cmd.publish(String(data=text))
    print(f'{time.time() - t0:6.1f}s  -> {text}', flush=True)


def settle():
    if not a.settle or not nomo.wait_for_service(timeout_sec=3):
        return
    for _ in range(a.settle):
        rclpy.spin_until_future_complete(n, nomo.call_async(Empty.Request()), timeout_sec=2)
        time.sleep(0.3)
        rclpy.spin_once(n, timeout_sec=0)


t0 = time.time()
send('HOME' if HOME else 'START')
i, end = 0, None
try:
    while time.time() - t0 < a.timeout:
        rclpy.spin_once(n, timeout_sec=0.1)
        if not g['changed']:
            continue
        g['changed'] = False
        s = g['state']
        if HOME:
            if s == 'IDLE':
                settle(); end = 'HOME_REACHED'; break
            if s in ('TRIAL_FAILED', 'ABORTED'):
                end = s; break
            continue
        if s == 'WAITING_FOR_DECISION':
            if i >= len(seq):
                print('ran out of scripted decisions -- cancelling', flush=True)
                send('CANCEL'); end = 'OUT_OF_DECISIONS'; break
            settle()
            send(seq[i]); i += 1
        elif s in ('TRIAL_COMPLETE', 'TRIAL_FAILED', 'ABORTED'):
            end = s; break
    else:
        send('CANCEL'); end = 'TIMEOUT'
except KeyboardInterrupt:
    send('CANCEL'); end = 'OPERATOR_CTRL_C'
print(f'END: {end} after {time.time() - t0:.1f} s, {i}/{len(seq)} decisions used', flush=True)
