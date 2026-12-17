"""Sim-to-rig gap: drive the nominal plant model with the duty the rig actually applied, compare with what the rig measured.
    .venv/Scripts/python rl/gap_replay.py data/runs/<run> [...]
Plant error = the model cannot reproduce the rig under the same duty; if it can, the gap is on the control side."""
import math, sys
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / 'desktop'))
from furuta_lab import twin_core as T, estimation as E
from furuta_lab.backend import load_run
p, Vs = T.load_model()
def rk4(x, d, h):
    k1, c = E.rhs(x, d, p, Vs); k2, _ = E.rhs([x[i] + .5*h*k1[i] for i in range(4)], d, p, Vs)
    k3, _ = E.rhs([x[i] + .5*h*k2[i] for i in range(4)], d, p, Vs); k4, _ = E.rhs([x[i] + h*k3[i] for i in range(4)], d, p, Vs)
    return [x[i] + h/6*(k1[i] + 2*k2[i] + 2*k3[i] + k4[i]) for i in range(4)], c
LAG = .0105
def angles(rows, c):
    th0 = c['armSign'] * rows['count'].astype(float) * 2 * math.pi / c['countsPerRev']
    a = c['pendSign'] * (rows['pend_raw'].astype(float) - c['pendDownRaw']) * 2 * math.pi / 4096 + math.pi
    return th0, (a + math.pi) % (2 * math.pi) - math.pi
for path in sys.argv[1:]:
    rows, man = load_run(path); c = man['config']
    th0, th1 = angles(rows, c); t = rows['device_us'].astype(float) * 1e-6; duty = rows['applied'].astype(float); ctrl = rows['ctrl']
    i0 = int(np.argmax(ctrl == 2)); i1 = int(np.argmax(ctrl == 3)) if (ctrl == 3).any() else len(t) - 1
    x = [th0[i0], th1[i0], 0., 0.]; sim = []; hist = [x[1]] * 40; tt = t[i0]
    for k in range(i0, i1 + 1):
        nxt = t[k + 1] if k + 1 <= i1 else t[k] + .004
        while tt < nxt - 1e-9:
            h = min(.001, nxt - tt); x, _ = rk4(x, duty[k], h); tt += h; hist.append(x[1])
        lag_i = int(round(LAG / .001)); sim.append((x[0], hist[-1 - lag_i]))
    sim = np.array(sim); n = len(sim)
    e0 = np.degrees(sim[:, 0] - th0[i0:i1 + 1]); e1 = np.degrees(((sim[:, 1] - th1[i0:i1 + 1]) + math.pi) % (2 * math.pi) - math.pi)
    ks = [int(n * f) - 1 for f in (.25, .5, .75, 1.)]
    print(Path(path).name, f'swing {t[i1]-t[i0]:.2f} s ({n} rows): arm err deg at 25/50/75/100% ', [round(float(e0[k]), 1) for k in ks],
          '; pend err deg', [round(float(e1[k]), 1) for k in ks], f'; rms arm {np.sqrt((e0**2).mean()):.1f} pend {np.sqrt((e1**2).mean()):.1f}',
          f'; rig arm max {np.degrees(np.abs(th0[i0:i1+1]).max()):.0f} sim {np.degrees(np.abs(sim[:,0]).max()):.0f}')
