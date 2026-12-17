"""Refit the arm friction / breakaway / supply / arm inertia on the first --window s of the rig swing-ups (rig duty in, arm + pendulum out).
    .venv/Scripts/python rl/gap_refit.py data/runs "20261211_224*" --window 0.5"""
import math, sys, argparse, json
from pathlib import Path
import numpy as np
from scipy.optimize import least_squares
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / 'desktop'))
from furuta_lab import twin_core as T, estimation as E
from furuta_lab.backend import load_run
ap = argparse.ArgumentParser(); ap.add_argument('root'); ap.add_argument('glob'); ap.add_argument('--window', type=float, default=.5); ap.add_argument('--lag', type=float, default=.0115); ap.add_argument('--since', default='20261211_2240'); ap.add_argument('--until', default='99'); ap.add_argument('--validate', action='store_true', help='no fit: compare the model with gap_refit.json against the current one')
a = ap.parse_args(); p0, Vs0 = T.load_model()
runs = []
for d in sorted(Path(a.root).glob(a.glob)):
    rows, man = load_run(d); c = man['config']
    if not (rows['ctrl'] == 2).any() or d.name < a.since or d.name > a.until: continue
    t = rows['device_us'].astype(float) * 1e-6; i0 = int(np.argmax(rows['ctrl'] == 2)); i1 = int(np.searchsorted(t, t[i0] + a.window))
    th0 = c['armSign'] * rows['count'].astype(float) * 2 * math.pi / c['countsPerRev']
    th1 = ((c['pendSign'] * (rows['pend_raw'].astype(float) - c['pendDownRaw']) * 2 * math.pi / 4096 + math.pi) + math.pi) % (2 * math.pi) - math.pi
    runs.append((t[i0:i1 + 1], th0[i0:i1 + 1], th1[i0:i1 + 1], rows['applied'][i0:i1 + 1].astype(float)))
print(len(runs), 'runs, window', a.window, 's')
NAMES = ['Vs', 'Beq', 'tc', 'ts', 'Ja', 'b1']
def make(q):
    p = dict(p0); p['Beq'] *= q[1]; p['tcp'] *= q[2]; p['tcn'] *= q[2]; p['tsp'] *= q[3]; p['tsn'] *= q[3]; p['Ja'] *= q[4]; p['b1'] *= q[5]
    return p, Vs0 * q[0]
def resid(q):
    p, Vs = make(q); out = []; li = int(round(a.lag / .001))
    def rk4(x, d, h):
        k1, _ = E.rhs(x, d, p, Vs); k2, _ = E.rhs([x[i] + .5*h*k1[i] for i in range(4)], d, p, Vs)
        k3, _ = E.rhs([x[i] + .5*h*k2[i] for i in range(4)], d, p, Vs); k4, _ = E.rhs([x[i] + h*k3[i] for i in range(4)], d, p, Vs)
        return [x[i] + h/6*(k1[i] + 2*k2[i] + 2*k3[i] + k4[i]) for i in range(4)]
    for t, th0, th1, duty in runs:
        x = [th0[0], th1[0], 0., 0.]; hist = [x[1]] * 40; tt = t[0]
        for k in range(len(t)):
            nxt = t[k + 1] if k + 1 < len(t) else t[k] + .004
            while tt < nxt - 1e-9:
                h = min(.001, nxt - tt); x = rk4(x, duty[k], h); tt += h; hist.append(x[1])
            out.append(math.degrees(x[0] - th0[k]) / 3.); out.append(math.degrees(((hist[-1 - li] - th1[k]) + math.pi) % (2*math.pi) - math.pi) / 3.)
    return np.array(out)
if a.validate:
    q = np.array([json.load(open(ROOT / 'rl' / 'gap_refit.json'))[k] for k in NAMES])
    for lab, qq in (('current model', np.ones(6)), ('refitted', q)):
        e = resid(qq).reshape(-1, 2) * 3.; print(lab, 'rms arm %.1f deg, pend %.1f deg' % (np.sqrt((e[:,0]**2).mean()), np.sqrt((e[:,1]**2).mean())))
    raise SystemExit
r0 = resid(np.ones(6)); print('current model: rms (arm,pend mixed, deg/3):', round(float(np.sqrt((r0**2).mean())), 3))
sol = least_squares(resid, np.ones(6), bounds=([.6, .3, .3, .3, .6, .3], [1.2, 3., 3., 3., 1.6, 3.]), diff_step=.03, max_nfev=40)
print('fit:', dict(zip(NAMES, np.round(sol.x, 3))), 'rms', round(float(np.sqrt((sol.fun**2).mean())), 3))
e = sol.fun.reshape(-1, 2) * 3.
print('rms arm deg %.1f, pend deg %.1f (before: %.1f, %.1f)' % (np.sqrt((e[:,0]**2).mean()), np.sqrt((e[:,1]**2).mean()), np.sqrt(((r0.reshape(-1,2)[:,0]*3)**2).mean()), np.sqrt(((r0.reshape(-1,2)[:,1]*3)**2).mean())))
json.dump(dict(zip(NAMES, map(float, sol.x))), open(ROOT / 'rl' / 'gap_refit.json', 'w'))
