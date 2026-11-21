"""Simulation next to the Unreal twin: live graphs on the left, the 3D rig on the right, in real time.

    python desktop/scripts/sim_twin.py closed --stab 1          # swing-up + PID (stab 1), pushes at 6 s and 10 s
    python desktop/scripts/sim_twin.py closed --stab 3          # swing-up + LQR
    python desktop/scripts/sim_twin.py closed --stab 2          # pole placement (once its gains are in onboard_design.h)
    python desktop/scripts/sim_twin.py open RUN_DIR [--resync 2] # a recorded open-loop run: rig vs model
    python desktop/scripts/sim_twin.py open --demo               # open-loop bang-bang at the pendulum frequency

closed: the identified model with its own copy of the onboard controller (twin_core.ClosedLoopGhost: supervisor,
energy swing-up, stabilizer, numbers from firmware/include/onboard_design.h), started hanging at rest. Sent to the
twin as the model (source 1).
open: the model driven by the duty the firmware applied in a recording, from the recorded initial state (put back on
the measured state every --resync s, 0 = never). The recording is sent as the rig (source 0) and the model as the
ghost (source 1), so Unreal shows both.
Poses go as RIP1 UDP packets to 127.0.0.1:7400 at 60 Hz (the Unreal twin's port). Start the twin with --unreal, or
start it yourself (dist/RIPTwin/Windows/RIPTwin.exe). Space pauses, R restarts, Esc closes.
"""
import argparse
import math
import socket
import subprocess
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE.parent)); sys.path.insert(0, str(HERE))
from furuta_lab import twin_core as T  # noqa: E402

UNREAL = ROOT / 'dist/RIPTwin/Windows/RIPTwin.exe'
MODES = {0: 'SafeStop', 1: 'Swing-up', 2: 'Stabilize'}


def wrap(a):
    return (np.asarray(a) + np.pi) % (2 * np.pi) - np.pi


# ------------------------------------------------------------------ simulations (precomputed, then played back)
def sim_closed(stab, T_end=15.0, pushes=(6.0, 10.0), push=1.5, Ts=0.004):
    g = T.ClosedLoopGhost(stab=stab, resync_s=0)
    if stab not in (1, 3) and not any(k.startswith('pp_') for k in g.c):
        sys.exit(f'stab {stab}: onboard_design.h has no gains for it yet (pull the pole-placement update first)')
    for k in range(3):                                   # hanging at rest
        g.feed(k * 1e-3, 0., 0., math.pi)
    t0 = 2e-3; out = {k: [] for k in ('t', 'th0', 'th1', 'd', 'mode')}
    pushed = set()
    for k in range(int(T_end / Ts)):
        t = t0 + (k + 1) * Ts
        for tp in pushes:
            if tp not in pushed and t >= tp:
                g.x[3] += push; pushed.add(tp)
        x = g.feed(t, 0., 0., 0.)
        out['t'].append(t - t0); out['th0'].append(x[0]); out['th1'].append(x[1]); out['d'].append(g.d)
        out['mode'].append(g.mode)
    o = {k: np.array(v) for k, v in out.items()}
    name = {1: 'PID', 2: 'pole placement', 3: 'LQR'}.get(stab, f'stab {stab}')
    return dict(title=f'Simulation: swing-up + {name} (model + onboard controller), pushes at '
                      + ', '.join(f'{p:g} s' for p in pushes),
                t=o['t'], model=(o['th0'], o['th1']), rig=None, duty=o['d'], mode=o['mode'])


def sim_open(run, resync):
    from furuta_lab.backend import load_run
    import rig_suite as rs
    a, m = load_run(run); c = m['config']
    t = (a['device_us'] - a['device_us'][0]) / 1e6
    th0, th1 = rs.angles(a, c); th0 = np.radians(th0); th1 = np.unwrap(np.radians(th1))
    duty = a['applied'].astype(float)
    g = T.ModelGhost(resync_s=resync)
    xs = []
    for k in range(len(t)):
        x = g.feed(t[k], duty[k], th0[k], th1[k]); xs.append(x if x is not None else [th0[k], th1[k], 0, 0])
    X = np.array(xs)
    return dict(title=f'Open loop: {Path(run).name} - rig (solid) vs model (dashed)'
                      + (f', model re-synced every {resync:g} s' if resync else ', model never re-synced'),
                t=t, model=(X[:, 0], X[:, 1]), rig=(th0, th1), duty=duty, mode=None)


def sim_demo(T_end=8.0, dt=1e-3):
    p, Vs = T.load_model(); w0 = 12.5
    x = [0., math.pi, 0., 0.]; out = []
    for k in range(int(T_end / dt)):
        t = k * dt; d = 0.5 * np.sign(math.sin(w0 * t)) * (t < 2.5)
        x = T._rk4(x, d, p, Vs, dt); out.append((t, x[0], x[1], d))
    o = np.array(out)
    return dict(title='Open loop: bang-bang duty at the pendulum frequency (model only)',
                t=o[:, 0], model=(o[:, 1], o[:, 2]), rig=None, duty=o[:, 3], mode=None)


# ------------------------------------------------------------------ playback window
def play(S, unreal, autoclose=False):
    from PySide6 import QtCore, QtWidgets
    import pyqtgraph as pg
    if unreal and UNREAL.exists() and not _running('RIPTwin'):
        subprocess.Popen([str(UNREAL), '-windowed', '-WinX=960', '-WinY=0', '-ResX=960', '-ResY=1000'])
    app = QtWidgets.QApplication.instance() or QtWidgets.QApplication(sys.argv)
    pg.setConfigOptions(antialias=True, background='w', foreground='k')
    win = pg.GraphicsLayoutWidget(title='Furuta simulation -> Unreal twin'); win.resize(950, 1000); win.move(0, 0)
    win.addLabel(S['title'], row=0, col=0)
    t = S['t']; deg = np.degrees
    rows = [('Arm angle θ0 [deg]', deg(S['model'][0]), deg(S['rig'][0]) if S['rig'] else None),
            ('Pendulum angle θ1 [deg] (0 = upright)', deg(wrap(S['model'][1])), deg(wrap(S['rig'][1])) if S['rig'] else None),
            ('Duty', S['duty'], None)]
    curves = []; cursors = []
    for i, (lab, ym, yr) in enumerate(rows):
        pl = win.addPlot(row=i + 1, col=0); pl.setLabel('left', lab); pl.showGrid(x=True, y=True, alpha=.3)
        pl.setXRange(t[0], t[-1]); allv = np.r_[ym, yr if yr is not None else []]
        lo, hi = np.nanmin(allv), np.nanmax(allv); pad = .05 * (hi - lo + 1e-9); pl.setYRange(lo - pad, hi + pad)
        cr = pl.plot(pen=pg.mkPen('#1f5fa8', width=2)) if yr is not None else None
        cm = pl.plot(pen=pg.mkPen('#d2691e', width=2, style=QtCore.Qt.DashLine if yr is not None else QtCore.Qt.SolidLine))
        curves.append((cm, ym, cr, yr)); cursors.append(pl.addLine(x=t[0], pen=pg.mkPen('#888', width=1)))
        if i == 2:
            pl.setLabel('bottom', 'time [s]')
    status = win.addLabel('', row=len(rows) + 1, col=0)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    st = {'t0': time.perf_counter(), 'paused': False, 'tp': 0.}

    def now_k():
        if not st['paused']:
            st['tp'] = time.perf_counter() - st['t0']
        tp = min(st['tp'], t[-1] - t[0]) + t[0]
        k = int(np.searchsorted(t, tp)); return max(1, min(k, len(t) - 1))

    def send():                                          # poses to Unreal at ~100 Hz, independent of the plots
        k = now_k()
        sock.sendto(T.pack(1, S['model'][0][k], wrap(S['model'][1][k] + math.pi)), ('127.0.0.1', T.UDP_PORT))
        if S['rig']:
            sock.sendto(T.pack(0, S['rig'][0][k], wrap(S['rig'][1][k] + math.pi)), ('127.0.0.1', T.UDP_PORT))

    def tick():
        k = now_k()
        for (cm, ym, cr, yr), cur in zip(curves, cursors):
            cm.setData(t[:k], ym[:k])
            if cr is not None:
                cr.setData(t[:k], yr[:k])
            cur.setValue(t[k])
        md = f"   mode {MODES.get(int(S['mode'][k]), '?')}" if S['mode'] is not None else ''
        if autoclose and st['tp'] > t[-1] - t[0] + 1.5:
            win.close()
        status.setText(f"t = {t[k]:5.2f} s{md}   {'(paused) ' if st['paused'] else ''}Space pause, R restart, Esc close")

    class Keys(QtCore.QObject):
        def eventFilter(self, obj, ev):
            if ev.type() == QtCore.QEvent.KeyPress:
                if ev.key() == QtCore.Qt.Key_Space:
                    st['paused'] = not st['paused']
                    if not st['paused']:
                        st['t0'] = time.perf_counter() - st['tp']
                elif ev.key() == QtCore.Qt.Key_R:
                    st.update(t0=time.perf_counter(), tp=0., paused=False)
                elif ev.key() == QtCore.Qt.Key_Escape:
                    win.close()
            return False
    keys = Keys(); win.installEventFilter(keys)
    timer = QtCore.QTimer(); timer.timeout.connect(tick); timer.start(40)
    fast = QtCore.QTimer(); fast.setTimerType(QtCore.Qt.PreciseTimer); fast.timeout.connect(send); fast.start(10)
    win.show(); app.exec()


def _running(name):
    try:
        out = subprocess.run(['tasklist'], capture_output=True, text=True).stdout
        return name.lower() in out.lower()
    except OSError:
        return False


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sp = ap.add_subparsers(dest='cmd', required=True)
    c = sp.add_parser('closed'); c.add_argument('--stab', type=int, default=1); c.add_argument('--seconds', type=float, default=15.)
    c.add_argument('--pushes', type=float, nargs='*', default=[6., 10.])
    o = sp.add_parser('open'); o.add_argument('run', nargs='?'); o.add_argument('--resync', type=float, default=2.)
    o.add_argument('--demo', action='store_true')
    for q in (c, o):
        q.add_argument('--unreal', action='store_true', help='start the packaged Unreal twin if it is not running')
        q.add_argument('--autoclose', action='store_true', help='close the window 1.5 s after the end (for recording)')
    a = ap.parse_args()
    if a.cmd == 'closed':
        S = sim_closed(a.stab, a.seconds, tuple(a.pushes))
    elif a.demo or not a.run:
        S = sim_demo()
    else:
        S = sim_open(a.run, a.resync)
    play(S, a.unreal, a.autoclose)
