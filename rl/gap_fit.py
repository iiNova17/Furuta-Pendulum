"""Grid over supply-voltage scale and pendulum lag: which values make the model reproduce the rig runs best (rms arm / pendulum error)."""
import math, sys, itertools
from pathlib import Path
import numpy as np
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / 'desktop'))
from furuta_lab import twin_core as T, estimation as E
from furuta_lab.backend import load_run
p0, Vs0 = T.load_model()
def run(rows, c, vs, lag, scale_tc=1.):
    p = dict(p0); p['tcp'] *= scale_tc; p['tcn'] *= scale_tc; p['tsp'] *= scale_tc; p['tsn'] *= scale_tc
    def rk4(x, d, h):
        k1, _ = E.rhs(x, d, p, vs); k2, _ = E.rhs([x[i] + .5*h*k1[i] for i in range(4)], d, p, vs)
        k3, _ = E.rhs([x[i] + .5*h*k2[i] for i in range(4)], d, p, vs); k4, _ = E.rhs([x[i] + h*k3[i] for i in range(4)], d, p, vs)
        return [x[i] + h/6*(k1[i] + 2*k2[i] + 2*k3[i] + k4[i]) for i in range(4)]
    th0 = c['armSign'] * rows['count'].astype(float) * 2 * math.pi / c['countsPerRev']
    a = c['pendSign'] * (rows['pend_raw'].astype(float) - c['pendDownRaw']) * 2 * math.pi / 4096 + math.pi
    th1 = (a + math.pi) % (2 * math.pi) - math.pi
    t = rows['device_us'].astype(float) * 1e-6; duty = rows['applied'].astype(float); ctrl = rows['ctrl']
    i0 = int(np.argmax(ctrl == 2)); i1 = int(np.argmax(ctrl == 3)); x = [th0[i0], th1[i0], 0., 0.]; hist = [x[1]] * 40; tt = t[i0]; e0 = []; e1 = []
    li = int(round(lag / .001))
    for k in range(i0, i1 + 1):
        nxt = t[k + 1] if k < i1 else t[k] + .004
        while tt < nxt - 1e-9:
            h = min(.001, nxt - tt); x = rk4(x, duty[k], h); tt += h; hist.append(x[1])
        e0.append(x[0] - th0[k]); e1.append(((hist[-1 - li] - th1[k]) + math.pi) % (2*math.pi) - math.pi)
    return np.array(e0), np.array(e1)
runs = [load_run(d) for d in sorted(Path(sys.argv[1]).glob(sys.argv[2]))]
res = []
for vs_f, lag, tc in itertools.product((.8, .85, .9, .95, 1.), (.0085, .0105, .0125), (.8, 1., 1.2)):
    r0 = r1 = 0.
    for rows, man in runs:
        e0, e1 = run(rows, man['config'], Vs0 * vs_f, lag, tc); r0 += np.sqrt((e0**2).mean()); r1 += np.sqrt((e1**2).mean())
    res.append((math.degrees(r0 / len(runs)), math.degrees(r1 / len(runs)), vs_f, lag, tc))
res.sort(key=lambda r: r[0] + r[1])
print('rms arm deg, rms pend deg, Vs scale, lag, friction scale (best 6 of', len(res), ')')
for r in res[:6]: print([round(v, 4) for v in r])
print('current model:', [round(v, 4) for v in next(r for r in res if r[2] == 1. and r[3] == .0105 and r[4] == 1.)])
