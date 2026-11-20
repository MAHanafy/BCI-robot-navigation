#!/usr/bin/env python3
"""
mi_bci.py -- motor-imagery (LEFT hand / RIGHT hand) BCI for the TIAGo maze.
OpenBCI Cyton + Daisy (16 ch, 125 Hz, gel cap) via BrainFlow; CSP + shrinkage
LDA; decisions go to /bci_decision exactly like the keyboard terminal, so the
experiment coordinator is unchanged (its 0.65 confidence gate still applies).
Runs on the lab machine only (container tiago-128-dev); nothing on the robot.

Modes (one subject folder per participant: tiago_ws/bci_data/<subject>/):
  check        10 s signal check: per-channel RMS, railed/flat channels
  calibrate    cue paradigm (fixation 2 s, arrow + imagery 4 s, rest 1.5-2.5 s),
               default 2 runs x 40 trials, balanced; saves raw EEG + events
  train        CSP+LDA on all calibration runs; 5-fold CV; saves model.npz
  screen-test  online decisions on screen with feedback, no robot (go/no-go)
  robot        listens to /experiment/state; in each decision window shows the
               cue, classifies, publishes /bci_decision; retries if rejected
  selftest     synthetic mu-rhythm data -> train -> must separate (pipeline check)

Board: --board cyton-daisy --port /dev/ttyUSB0 (default), or --board synthetic
for testing without hardware. Every mode that streams saves raw data
(<mode>_<time>.npz, BrainFlow rows incl. unix timestamps + markers) and an
events CSV with wall-clock times (same clock as the coordinator's trial CSV).

Electrode montage (Cyton N1-N8, Daisy N1-N8; SRB2 reference = left earlobe,
BIAS = right earlobe):
  Cyton: FC3 FC1 C5 C3 C1 CP3 CP1 Cz     Daisy: FC2 FC4 C2 C4 C6 CP2 CP4 CPz
"""
import argparse
import csv
import json
import os
import random
import sys
import threading
import time
from collections import deque

import numpy as np
from scipy.linalg import eigh
from scipy.signal import butter, sosfiltfilt

LABELS = ['FC3', 'FC1', 'C5', 'C3', 'C1', 'CP3', 'CP1', 'Cz',
          'FC2', 'FC4', 'C2', 'C4', 'C6', 'CP2', 'CP4', 'CPz']
# Paths relative to the repository (works in the lab container and on a
# collaborator's machine); BCI_DATA_ROOT overrides where EEG data is stored.
REPO = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', '..'))
DATA_ROOT = os.environ.get('BCI_DATA_ROOT', os.path.join(REPO, 'bci_data'))
WAYPOINTS = os.path.join(REPO, 'src', 'config', 'waypoints', 'hardware_room_v2_waypoints.yaml')
# marker codes (BrainFlow marker channel)
M_FIX, M_LEFT, M_RIGHT, M_END = 3, 1, 2, 9
M_ROBOT = {'LEFT': 11, 'RIGHT': 12, 'FREE': 13}
BAND = (8.0, 30.0)
SEG = (-1.0, 4.0)       # filtered segment around cue onset (s)
WIN = (0.5, 3.5)        # analysis window inside it (s)
CUE_S = 4.0
RAILED_UV = 180000.0


# --------------------------------------------------------------------- EEG I/O
class Stream:
    """BrainFlow session + background reader keeping every sample."""

    def __init__(self, board, port):
        from brainflow.board_shim import BoardShim, BoardIds, BrainFlowInputParams
        BoardShim.disable_board_logger()
        bid = {'cyton-daisy': BoardIds.CYTON_DAISY_BOARD, 'synthetic': BoardIds.SYNTHETIC_BOARD}[board].value
        p = BrainFlowInputParams()
        if board == 'cyton-daisy':
            p.serial_port = port
        self.bid = bid
        self.fs = BoardShim.get_sampling_rate(bid)
        self.eeg = BoardShim.get_eeg_channels(bid)[:16]
        self.ts_row = BoardShim.get_timestamp_channel(bid)
        self.mk_row = BoardShim.get_marker_channel(bid)
        self.shim = BoardShim(bid, p)
        self.chunks, self.recent = [], deque()
        self.lock = threading.Lock()
        self.run = False

    def start(self):
        self.shim.prepare_session()
        self.shim.start_stream(450000)
        self.run = True
        threading.Thread(target=self._reader, daemon=True).start()
        time.sleep(1.0)

    def _reader(self):
        while self.run:
            d = self.shim.get_board_data()
            if d.shape[1]:
                with self.lock:
                    self.chunks.append(d)
                    self.recent.append(d)
                    while sum(c.shape[1] for c in self.recent) > self.fs * 30:
                        self.recent.popleft()
            time.sleep(0.05)

    def marker(self, code):
        self.shim.insert_marker(float(code))

    def recent_data(self):
        with self.lock:
            return np.concatenate(list(self.recent), axis=1) if self.recent else None

    def all_data(self):
        with self.lock:
            return np.concatenate(self.chunks, axis=1) if self.chunks else None

    def stop(self, path=None):
        self.run = False
        time.sleep(0.15)
        try:
            d = self.shim.get_board_data()
            if d.shape[1]:
                self.chunks.append(d)
            self.shim.stop_stream()
        finally:
            self.shim.release_session()
        if path:
            save_raw(path, self.all_data(), self)


def save_raw(path, data, s):
    np.savez_compressed(path, data=data, fs=s.fs, eeg_rows=np.array(s.eeg), ts_row=s.ts_row,
                        mk_row=s.mk_row, labels=np.array(LABELS), board_id=s.bid)
    print(f'saved raw EEG: {path} ({data.shape[1] / s.fs:.0f} s)' if data is not None else 'no data')


class Events:
    def __init__(self, path):
        self.f = open(path, 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['wall_time', 'mode', 'trial', 'corner', 'attempt', 'target', 'decoded',
                         'p_right', 'confidence', 'sent', 'outcome', 'max_abs_uv'])

    def row(self, **k):
        self.w.writerow([f"{time.time():.3f}", k.get('mode', ''), k.get('trial', ''), k.get('corner', ''),
                         k.get('attempt', ''), k.get('target', ''), k.get('decoded', ''),
                         f"{k['p_right']:.3f}" if 'p_right' in k else '', f"{k['conf']:.3f}" if 'conf' in k else '',
                         k.get('sent', ''), k.get('outcome', ''), f"{k['maxabs']:.0f}" if 'maxabs' in k else ''])
        self.f.flush()  # write each row now, so a crash can't lose the session's log


class RobotTracker:
    """Follows the coordinator's /experiment/state strings: whether a trial is
    running, which corner is next, and the outcome ('correct' / 'wrong') of a
    decision sent while `awaiting` is set."""

    TRIAL_END = ('IDLE', 'TRIAL_COMPLETE', 'TRIAL_FAILED', 'ABORTED')

    def __init__(self):
        self.state, self.trial = 'UNKNOWN', ''
        self.in_trial, self.corner, self.awaiting = False, 0, False
        self.outcomes = deque()

    def on_state(self, data):
        parts = data.split(':')
        s = parts[0]
        prev, self.state = self.state, s
        self.trial = parts[1] if len(parts) > 1 else ''
        if s == 'NAVIGATING_TO_DECISION_POINT' and not self.in_trial and \
                prev in self.TRIAL_END + ('UNKNOWN', 'SETTLING_DURING_RETURN'):
            self.in_trial, self.corner = True, 0
        elif s in self.TRIAL_END:
            self.in_trial = False
        if prev == 'VALIDATING_INPUT':
            # Advance on ANY accepted correct decision, including the keyboard
            # operator's: tracking only our own decisions lost the corner after
            # an operator answer (2026-11-19).
            correct = s in ('NAVIGATING_TO_DECISION_POINT', 'NAVIGATING_TO_GOAL', 'RECENTERING_BEFORE_GOAL')
            if correct:
                self.corner += 1
            if self.awaiting:
                self.awaiting = False
                if correct:
                    self.outcomes.append('correct')
                elif s == 'NAVIGATING_WRONG_BRANCH':
                    self.outcomes.append('wrong')

    @property
    def window_open(self):
        return self.in_trial and self.state == 'WAITING_FOR_DECISION'


# ------------------------------------------------------------------ processing
def bandpass(x, fs):
    sos = butter(4, [BAND[0] / (fs / 2), BAND[1] / (fs / 2)], btype='band', output='sos')
    return sosfiltfilt(sos, x, axis=-1)


def epoch_at(eeg, idx, fs):
    """eeg: ch x samples (uV). Cue onset sample idx -> analysis window (ch x n) or None."""
    a, b = idx + int(SEG[0] * fs), idx + int(SEG[1] * fs)
    if a < 0 or b > eeg.shape[1]:
        return None
    seg = bandpass(eeg[:, a:b] - eeg[:, a:b].mean(axis=1, keepdims=True), fs)
    o = -int(SEG[0] * fs)
    return seg[:, o + int(WIN[0] * fs): o + int(WIN[1] * fs)]


def raw_window_maxabs(eeg, idx, fs):
    a, b = max(0, idx + int(WIN[0] * fs)), min(eeg.shape[1], idx + int(WIN[1] * fs))
    seg = eeg[:, a:b]
    return float(np.max(np.abs(seg - seg.mean(axis=1, keepdims=True)))) if seg.size else 0.0


class CSPLDA:
    def __init__(self, n_pairs=3, shrink=0.1):
        self.n_pairs, self.shrink = n_pairs, shrink
        # Platt scaling of the LDA output, fitted on cross-validated outputs so
        # the confidence is honest (raw LDA posteriors were >0.65 for 92% of
        # trials on chance-level synthetic data). a <= 0 -> always ~0.5.
        self.a, self.c = 1.0, 0.0

    @staticmethod
    def _cov(x):
        c = x @ x.T
        return c / np.trace(c)

    def fit(self, X, y):           # X: trials x ch x n ; y: 0=LEFT 1=RIGHT
        C = [np.mean([self._cov(x) for x, t in zip(X, y) if t == k], axis=0) for k in (0, 1)]
        vals, vecs = eigh(C[0], C[0] + C[1] + 1e-9 * np.eye(C[0].shape[0]))
        order = np.argsort(vals)
        pick = np.r_[order[:self.n_pairs], order[-self.n_pairs:]]
        self.W = vecs[:, pick].T
        F = self.features(X)
        m0, m1 = F[y == 0].mean(0), F[y == 1].mean(0)
        S = np.cov(np.r_[F[y == 0] - m0, F[y == 1] - m1].T)
        S = (1 - self.shrink) * S + self.shrink * np.trace(S) / len(S) * np.eye(len(S))
        self.w = np.linalg.solve(S, m1 - m0)
        self.b = -self.w @ (m0 + m1) / 2
        return self

    def features(self, X):
        Z = np.einsum('fc,tcn->tfn', self.W, np.asarray(X))
        v = Z.var(axis=2)
        return np.log(v / v.sum(axis=1, keepdims=True))

    def decision(self, X):
        return self.features(X) @ self.w + self.b

    def p_right(self, X):
        return 1 / (1 + np.exp(-np.clip(self.a * self.decision(X) + self.c, -50, 50)))

    def save(self, path, **meta):
        np.savez(path, W=self.W, w=self.w, b=self.b, a=self.a, c=self.c, n_pairs=self.n_pairs, shrink=self.shrink,
                 band=np.array(BAND), seg=np.array(SEG), win=np.array(WIN), meta=json.dumps(meta))

    @classmethod
    def load(cls, path):
        z = np.load(path)
        m = cls(int(z['n_pairs']), float(z['shrink']))
        m.W, m.w, m.b = z['W'], z['w'], float(z['b'])
        m.a, m.c = float(z['a']), float(z['c'])
        m.meta = json.loads(str(z['meta']))
        return m


def load_epochs(files, reject_uv):
    X, y, rej = [], [], 0
    for f in files:
        z = np.load(f)
        d, fs = z['data'], int(z['fs'])
        eeg, mk = d[z['eeg_rows']], d[int(z['mk_row'])]
        for i in np.flatnonzero(np.isin(mk, [M_LEFT, M_RIGHT])):
            e = epoch_at(eeg, i, fs)
            if e is None:
                continue
            if reject_uv and raw_window_maxabs(eeg, i, fs) > reject_uv:
                rej += 1
                continue
            X.append(e)
            y.append(0 if mk[i] == M_LEFT else 1)
    return np.array(X), np.array(y), rej, fs


def cv_decisions(X, y, k=5, seed=0):
    """Cross-validated raw LDA outputs (each trial scored by a model that never saw it)."""
    rng = np.random.default_rng(seed)
    idx = [rng.permutation(np.flatnonzero(y == c)) for c in (0, 1)]
    folds = [np.r_[idx[0][f::k], idx[1][f::k]] for f in range(k)]
    dv = np.zeros(len(y))
    for f in folds:
        tr = np.setdiff1d(np.arange(len(y)), f)
        dv[f] = CSPLDA().fit(X[tr], y[tr]).decision(X[f])
    return dv


def fit_platt(dv, y, l2=1e-2, iters=50):
    """1-D logistic fit p = sigmoid(a*dv + c) with Platt's smoothed targets."""
    n1, n0 = np.sum(y == 1), np.sum(y == 0)
    t = np.where(y == 1, (n1 + 1) / (n1 + 2), 1 / (n0 + 2))
    a, c = 0.0, 0.0
    for _ in range(iters):
        p = 1 / (1 + np.exp(-np.clip(a * dv + c, -50, 50)))
        g = np.array([np.sum((p - t) * dv) + l2 * a, np.sum(p - t)])
        wgt = p * (1 - p)
        H = np.array([[np.sum(wgt * dv * dv) + l2, np.sum(wgt * dv)], [np.sum(wgt * dv), np.sum(wgt) + 1e-9]])
        a, c = np.array([a, c]) - np.linalg.solve(H, g)
    return (max(a, 0.0), c) if a > 0 else (0.0, 0.0)


def summarize(p, y, thr):
    pred = (p > 0.5).astype(int)
    conf = np.maximum(p, 1 - p)
    hi = conf >= thr
    return (pred == y).mean(), hi.mean(), ((pred == y)[hi].mean() if hi.any() else float('nan'))


def cross_val(X, y, k=5, seed=0, thr=0.65):
    """Accuracy and gate statistics with Platt calibration fitted inside each
    outer fold (nested), so the reported numbers are not optimistic."""
    rng = np.random.default_rng(seed + 1)
    idx = [rng.permutation(np.flatnonzero(y == c)) for c in (0, 1)]
    folds = [np.r_[idx[0][f::k], idx[1][f::k]] for f in range(k)]
    p = np.zeros(len(y))
    for f in folds:
        tr = np.setdiff1d(np.arange(len(y)), f)
        m = CSPLDA().fit(X[tr], y[tr])
        m.a, m.c = fit_platt(cv_decisions(X[tr], y[tr], k=min(k, 4)), y[tr])
        p[f] = m.p_right(X[f])
    return summarize(p, y, thr)


# ---------------------------------------------------------------------- display
class Display:
    """Big-text cue window (tkinter) or console fallback (--headless)."""

    def __init__(self, headless, windowed):
        self.tk = None
        self.escape = threading.Event()
        self.space = threading.Event()
        import signal
        for sig in (signal.SIGINT, signal.SIGTERM):
            signal.signal(sig, lambda *_: self.escape.set())
        if headless:
            return
        import tkinter as tk
        self.tk = tk.Tk()
        self.tk.title('TIAGo BCI')
        self.tk.configure(bg='black')
        if not windowed:
            self.tk.attributes('-fullscreen', True)
        else:
            self.tk.geometry('1000x700')
        self.big = tk.Label(self.tk, text='', fg='white', bg='black', font=('Helvetica', 200, 'bold'))
        self.big.pack(expand=True)
        self.small = tk.Label(self.tk, text='', fg='#bbbbbb', bg='black', font=('Helvetica', 36))
        self.small.pack(pady=60)
        self.tk.bind('<Escape>', lambda e: self.escape.set())
        self.tk.bind('<space>', lambda e: self.space.set())

        def tick():  # lets Python signal handlers run while tk's loop is in C
            self.tk.after(200, tick)
        tick()

    def show(self, big='', small='', color='white'):
        if self.tk is None:
            print(f'[screen] {big} {small}'.rstrip(), flush=True)
            return
        self.tk.after(0, lambda: (self.big.config(text=big, fg=color), self.small.config(text=small)))

    def beep(self):
        if self.tk is not None:
            self.tk.after(0, self.tk.bell)

    def wait_space(self, prompt):
        self.show('', prompt)
        if self.tk is None:
            time.sleep(1.0)
            return
        self.space.clear()
        while not self.space.is_set() and not self.escape.is_set():
            time.sleep(0.05)

    def run(self, fn):
        """Runs fn() in a worker thread while the UI loop runs here."""
        out = {}

        def work():
            try:
                out['r'] = fn()
            except Exception as e:  # surface errors
                out['e'] = e
            finally:
                if self.tk is not None:
                    self.tk.after(300, self.tk.destroy)
        t = threading.Thread(target=work, daemon=True)
        t.start()
        if self.tk is not None:
            self.tk.mainloop()
        while t.is_alive():
            t.join(0.2)
        if 'e' in out:
            raise out['e']
        return out.get('r')


ARROW = {'LEFT': '←', 'RIGHT': '→', 'FREE': '?'}


def sleep_or_abort(ui, s):
    end = time.time() + s
    while time.time() < end:
        if ui.escape.is_set():
            raise KeyboardInterrupt('escape pressed')
        time.sleep(0.02)


def cue_trial(ui, st, target, imagery_label=None):
    """Fixation, beep, arrow + imagery. Returns the cue-onset wall time."""
    ui.show('+', '')
    st.marker(M_FIX)
    sleep_or_abort(ui, 2.0)
    ui.beep()
    code = M_LEFT if target == 'LEFT' else M_RIGHT if target == 'RIGHT' else M_ROBOT['FREE']
    if imagery_label:
        code = M_ROBOT[imagery_label]
    st.marker(code)
    ui.show(ARROW[target], f'imagine your {target.lower()} hand' if target != 'FREE' else 'imagine the hand for your turn',
            color='#7fd1ff')
    sleep_or_abort(ui, CUE_S)
    st.marker(M_END)
    return code


def classify_last(st, model, code):
    """Classifies the window after the most recent marker == code."""
    time.sleep(0.25)
    d = st.recent_data()
    mk = d[st.mk_row]
    hits = np.flatnonzero(mk == code)
    if not len(hits):
        return None
    i = hits[-1]
    eeg = d[st.eeg]
    e = epoch_at(eeg, i, st.fs)
    if e is None:
        return None
    p = float(model.p_right(e[None])[0])
    return p, raw_window_maxabs(eeg, i, st.fs)


# ------------------------------------------------------------------------ modes
def subj_dir(a):
    d = os.path.join(DATA_ROOT, a.subject)
    os.makedirs(d, exist_ok=True)
    return d


def stamp():
    return time.strftime('%Y%m%d_%H%M%S')


def mode_check(a):
    st = Stream(a.board, a.port)
    st.start()
    print('recording 10 s, sit still, eyes open...')
    time.sleep(10)
    d = st.all_data()
    st.stop()
    eeg = d[st.eeg]
    bp = bandpass(eeg - eeg.mean(axis=1, keepdims=True), st.fs)
    print(f'{d.shape[1]} samples ({d.shape[1] / st.fs:.1f} s at {st.fs} Hz)')
    print(' ch  label  raw-railed  8-30Hz RMS uV   verdict')
    for k, lab in enumerate(LABELS):
        railed = np.mean(np.abs(eeg[k]) > RAILED_UV) * 100
        rms = float(np.sqrt(np.mean(bp[k] ** 2)))
        v = 'RAILED (no contact?)' if railed > 5 else 'flat (bad contact?)' if rms < 0.5 else \
            'noisy (re-gel?)' if rms > 30 else 'ok'
        print(f' {k + 1:2d}  {lab:5s}  {railed:5.1f}%     {rms:8.1f}       {v}')


def mode_calibrate(a):
    d = subj_dir(a)
    ui = Display(a.headless, a.windowed)
    st = Stream(a.board, a.port)
    ev = Events(os.path.join(d, f'calibrate_{stamp()}_events.csv'))
    raw = os.path.join(d, f'calibrate_{stamp()}.npz')

    def proto():
        st.start()
        try:
            for r in range(a.runs):
                ui.wait_space(f'Run {r + 1}/{a.runs}: imagine squeezing the hand the arrow points to. '
                              f'Keep still. SPACE to start.')
                seq = ['LEFT', 'RIGHT'] * (a.trials // 2)
                random.shuffle(seq)
                for t, target in enumerate(seq):
                    cue_trial(ui, st, target)
                    ev.row(mode='calibrate', trial=f'{r + 1}.{t + 1}', target=target)
                    ui.show('', f'rest   ({t + 1}/{len(seq)})')
                    sleep_or_abort(ui, random.uniform(1.5, 2.5))
            ui.show('', 'Done. Thank you!')
            time.sleep(1.0)
        except KeyboardInterrupt:
            print('aborted by Escape; saving what was recorded')
        finally:
            st.stop(raw)
    ui.run(proto)
    print('next: python3 mi_bci.py train --subject', a.subject)


def mode_train(a):
    d = subj_dir(a)
    files = sorted(os.path.join(d, f) for f in os.listdir(d) if f.startswith('calibrate_') and f.endswith('.npz'))
    if not files:
        sys.exit(f'no calibration files in {d}')
    X, y, rej, fs = load_epochs(files, a.reject_uv)
    print(f'{len(files)} calibration file(s): {len(y)} trials (LEFT {np.sum(y == 0)}, RIGHT {np.sum(y == 1)}), '
          f'{rej} rejected for artifacts > {a.reject_uv:.0f} uV')
    if len(y) < 20 or min(np.sum(y == 0), np.sum(y == 1)) < 8:
        sys.exit('too few clean trials to train')
    acc, frac_hi, acc_hi = cross_val(X, y, thr=a.threshold)
    print(f'5-fold CV accuracy: {acc * 100:.1f}%  (chance 50%; confidence calibrated inside each fold)')
    print(f'  at confidence >= {a.threshold:.2f}: {frac_hi * 100:.0f}% of trials pass, {acc_hi * 100:.1f}% of those correct')
    m = CSPLDA().fit(X, y)
    m.a, m.c = fit_platt(cv_decisions(X, y), y)
    print(f'confidence calibration: a={m.a:.3f} c={m.c:+.3f}' + ('  (no usable signal: outputs ~0.5, every decision will be rejected)' if m.a == 0 else ''))
    out = os.path.join(d, 'model.npz')
    m.save(out, subject=a.subject, cv_acc=acc, n_trials=int(len(y)), files=[os.path.basename(f) for f in files],
           fs=fs, trained=stamp())
    print(f'saved {out}')
    print('READ:', 'usable -- run screen-test next' if acc >= 0.65 else
          'below 65% -- record another calibration run, then retrain')


def mode_screen_test(a):
    d = subj_dir(a)
    model = CSPLDA.load(os.path.join(d, 'model.npz'))
    ui = Display(a.headless, a.windowed)
    st = Stream(a.board, a.port)
    ev = Events(os.path.join(d, f'screentest_{stamp()}_events.csv'))
    raw = os.path.join(d, f'screentest_{stamp()}.npz')
    res = []

    def proto():
        st.start()
        try:
            ui.wait_space('Screen test: imagine the hand the arrow points to. You will see the result. SPACE to start.')
            seq = ['LEFT', 'RIGHT'] * (a.trials // 2)
            random.shuffle(seq)
            for t, target in enumerate(seq):
                code = cue_trial(ui, st, target)
                r = classify_last(st, model, code)
                if r is None:
                    ui.show('', 'no data -- check the board')
                    continue
                p, mx = r
                dec = 'RIGHT' if p > 0.5 else 'LEFT'
                conf = max(p, 1 - p)
                ok = dec == target
                acc_flag = conf >= a.threshold
                res.append((ok, acc_flag))
                ev.row(mode='screen-test', trial=t + 1, target=target, decoded=dec, p_right=p, conf=conf,
                       outcome=('correct' if ok else 'wrong') + ('' if acc_flag else '_lowconf'), maxabs=mx)
                ui.show(ARROW[dec], f"{'correct' if ok else 'wrong'}   confidence {conf:.2f}"
                        + ('' if acc_flag else '  (would be rejected)'),
                        color='#6fdc8c' if ok else '#ff7b6b')
                sleep_or_abort(ui, 1.5)
                ui.show('', f'rest   ({t + 1}/{len(seq)})')
                sleep_or_abort(ui, random.uniform(1.0, 2.0))
        except KeyboardInterrupt:
            print('aborted by Escape')
        finally:
            st.stop(raw)
    ui.run(proto)
    if res:
        ok = np.array([r[0] for r in res])
        hi = np.array([r[1] for r in res])
        print(f'screen test: {ok.mean() * 100:.0f}% correct of {len(ok)}; '
              f'{hi.mean() * 100:.0f}% pass confidence {a.threshold:.2f}, '
              f'{(ok[hi].mean() * 100 if hi.any() else float("nan")):.0f}% of those correct')
        print('READ:', 'GO for robot trials' if ok.mean() >= a.go_acc else
              f'NO-GO (below {a.go_acc * 100:.0f}%) -- more calibration before the robot')


def mode_robot(a):
    import rclpy
    import yaml
    from std_msgs.msg import String
    d = subj_dir(a)
    model = CSPLDA.load(os.path.join(d, 'model.npz'))
    wp = yaml.safe_load(open(a.waypoints))
    corners, turns = wp['corner_sequence'], wp['turn_directions']
    ui = Display(a.headless, a.windowed)
    st = Stream(a.board, a.port)
    ev = Events(os.path.join(d, f'robot_{stamp()}_events.csv'))
    raw = os.path.join(d, f'robot_{stamp()}.npz')

    from rclpy.signals import SignalHandlerOptions
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('mi_bci', enable_rosout=False)
    pub = node.create_publisher(String, a.decision_topic, 10)
    S = RobotTracker()
    node.create_subscription(String, a.state_topic, lambda m: S.on_state(m.data), 10)
    threading.Thread(target=rclpy.spin, args=(node,), daemon=True).start()

    def proto():
        st.start()
        print(f'robot mode: cue={a.cue}, threshold (coordinator) {a.threshold}, max {a.max_attempts} attempts per window')
        try:
            ui.show('', 'Waiting for the robot...')
            last_shown = None
            wrong = {}            # (trial, corner index) -> wrong decisions; operator takes over at --max-wrong
            while True:
                if ui.escape.is_set():
                    raise KeyboardInterrupt
                s = S.state
                if s != 'WAITING_FOR_DECISION' or not S.in_trial:
                    msg = 'Robot moving...' if S.in_trial else 'Waiting for the robot...'
                    if msg != last_shown:
                        ui.show('', msg)
                        last_shown = msg
                    time.sleep(0.05)
                    continue
                last_shown = None
                ci = min(S.corner, len(corners) - 1)
                corner = corners[ci]
                target = turns[corner] if a.cue == 'target' else 'FREE'
                key = (S.trial, S.corner)
                if a.max_wrong and wrong.get(key, 0) >= a.max_wrong:
                    ui.show('', f'{a.max_wrong} wrong turns here -- operator decides', color='#ffd166')
                    print(f'  {corner}: {a.max_wrong} wrong decisions -- operator decides (keyboard l/r)', flush=True)
                    ev.row(mode='robot', trial=S.trial, corner=corner, target=turns[corner], sent='no',
                           outcome='max_wrong')
                    while S.state == 'WAITING_FOR_DECISION' and not ui.escape.is_set():
                        time.sleep(0.1)
                    continue
                for attempt in range(1, a.max_attempts + 1):
                    if S.state != 'WAITING_FOR_DECISION':
                        break
                    code = cue_trial(ui, st, target, imagery_label=target)
                    r = classify_last(st, model, code)
                    if r is None:
                        ui.show('', 'no EEG data -- operator check')
                        time.sleep(2)
                        continue
                    p, mx = r
                    dec = 'RIGHT' if p > 0.5 else 'LEFT'
                    conf = max(p, 1 - p)
                    if S.state != 'WAITING_FOR_DECISION':
                        ev.row(mode='robot', trial=S.trial, corner=corner, attempt=attempt, target=turns[corner],
                               decoded=dec, p_right=p, conf=conf, sent='no', outcome='window_closed', maxabs=mx)
                        break
                    S.outcomes.clear()
                    S.awaiting = True
                    pub.publish(String(data=json.dumps({'decision': dec, 'confidence': conf, 'timestamp': time.time(),
                                                        'source': 'MI_BCI'})))
                    t0 = time.time()
                    while S.state == 'WAITING_FOR_DECISION' and time.time() - t0 < 1.5:
                        time.sleep(0.02)
                    if S.state == 'WAITING_FOR_DECISION':
                        S.awaiting = False
                        outcome = 'rejected_lowconf'
                    else:
                        t1 = time.time()
                        while not S.outcomes and time.time() - t1 < 1.0:
                            time.sleep(0.02)
                        outcome = S.outcomes.popleft() if S.outcomes else 'accepted'
                    ev.row(mode='robot', trial=S.trial, corner=corner, attempt=attempt, target=turns[corner],
                           decoded=dec, p_right=p, conf=conf, sent='yes', outcome=outcome, maxabs=mx)
                    print(f'  {corner} attempt {attempt}: {dec} conf {conf:.2f} -> {outcome}', flush=True)
                    if outcome == 'wrong':
                        wrong[key] = wrong.get(key, 0) + 1
                    if outcome == 'rejected_lowconf':
                        ui.show('', 'Not sure -- once more', color='#ffd166')
                        sleep_or_abort(ui, 1.5)
                        continue
                    ui.show(ARROW[dec], 'robot turning ' + dec.lower(), color='#6fdc8c' if outcome == 'correct' else '#ff7b6b')
                    sleep_or_abort(ui, 1.5)
                    break
                else:
                    ui.show('', f'{a.max_attempts} unsure attempts -- operator decides', color='#ffd166')
                    ev.row(mode='robot', trial=S.trial, corner=corner, target=turns[corner], outcome='max_attempts')
                    while S.state == 'WAITING_FOR_DECISION' and not ui.escape.is_set():
                        time.sleep(0.1)
        except KeyboardInterrupt:
            print('stopped (Escape / Ctrl-C)')
        finally:
            st.stop(raw)
    try:
        ui.run(proto)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


def _synthetic_file(path, imag_amp, seed=1, fs=125, n_tr=80):
    """16-ch synthetic calibration file: 8 uV mu (10 Hz) + 8 uV noise; during
    imagery the mu over the hemisphere opposite the imagined hand drops to
    imag_amp uV (8.0 = no effect = chance)."""
    rng = np.random.default_rng(seed)
    left_hemi = [LABELS.index(c) for c in ('C3', 'C5', 'CP3', 'FC3')]
    right_hemi = [LABELS.index(c) for c in ('C4', 'C6', 'CP4', 'FC4')]
    per = int(9 * fs)
    total = n_tr * per + 2 * fs
    t = np.arange(total) / fs
    eeg = rng.normal(0, 8, (16, total))
    mu = np.sin(2 * np.pi * 10 * t + rng.uniform(0, 6))
    amp = np.full((16, total), 8.0)
    mk = np.zeros(total)
    for k, lab in enumerate(rng.permutation([0, 1] * (n_tr // 2))):
        on = fs + k * per + 2 * fs
        mk[on] = M_LEFT if lab == 0 else M_RIGHT
        amp[right_hemi if lab == 0 else left_hemi, on: on + 4 * fs] = imag_amp
    d = np.zeros((32, total))
    d[1:17], d[31] = eeg + amp * mu, mk
    np.savez_compressed(path, data=d, fs=fs, eeg_rows=np.arange(1, 17), ts_row=30, mk_row=31,
                        labels=np.array(LABELS), board_id=-1)


def mode_selftest(a):
    """Pipeline check on synthetic data: a moderate lateralised mu drop must be
    learned (CV > 75%), and pure noise must stay near chance AND be mostly
    rejected by the 0.65 confidence gate."""
    sd = os.path.join(DATA_ROOT, '_selftest')
    os.makedirs(sd, exist_ok=True)
    ok = True
    for name, amp, check in (('signal', 6.0, lambda acc, hi: acc > 0.75),
                             ('noise', 8.0, lambda acc, hi: acc < 0.65 and hi < 0.35)):
        f = os.path.join(sd, f'calibrate_{name}.npz')
        _synthetic_file(f, amp)
        X, y, _, _ = load_epochs([f], 0)
        acc, hi, acc_hi = cross_val(X, y, thr=a.threshold)
        good = check(acc, hi)
        ok &= good
        print(f'selftest {name:6s}: CV accuracy {acc * 100:5.1f}%, {hi * 100:3.0f}% pass the {a.threshold:.2f} gate '
              f'({acc_hi * 100:.0f}% of those correct)  {"ok" if good else "FAIL"}')
    print('selftest', 'PASS' if ok else 'FAIL')


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('mode', choices=['check', 'calibrate', 'train', 'screen-test', 'robot', 'selftest'])
    ap.add_argument('--subject', default='S00')
    ap.add_argument('--board', default='cyton-daisy', choices=['cyton-daisy', 'synthetic'])
    ap.add_argument('--port', default='/dev/ttyUSB0')
    ap.add_argument('--runs', type=int, default=2)
    ap.add_argument('--trials', type=int, default=40, help='per run (calibrate) or total (screen-test); even')
    ap.add_argument('--threshold', type=float, default=0.65, help="coordinator's confidence_threshold")
    ap.add_argument('--go-acc', type=float, default=0.65, help='screen-test accuracy needed for robot trials')
    ap.add_argument('--reject-uv', type=float, default=150.0)
    ap.add_argument('--cue', default='target', choices=['target', 'free'],
                    help='robot mode: show the correct turn (target) or let the subject choose (free)')
    ap.add_argument('--max-attempts', type=int, default=6)
    ap.add_argument('--max-wrong', type=int, default=3,
                    help='robot mode: wrong decisions at one corner before the operator takes over (0 = no limit)')
    ap.add_argument('--waypoints', default=WAYPOINTS)
    ap.add_argument('--decision-topic', default='/bci_decision')
    ap.add_argument('--state-topic', default='/experiment/state')
    ap.add_argument('--headless', action='store_true', help='print cues instead of showing a window')
    ap.add_argument('--windowed', action='store_true', help='window instead of full screen')
    a = ap.parse_args()
    if a.mode in ('screen-test',) and a.trials % 2:
        a.trials += 1
    {'check': mode_check, 'calibrate': mode_calibrate, 'train': mode_train, 'screen-test': mode_screen_test,
     'robot': mode_robot, 'selftest': mode_selftest}[a.mode](a)


if __name__ == '__main__':
    main()
