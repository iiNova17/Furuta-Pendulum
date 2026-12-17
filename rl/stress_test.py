"""Stress tests: the energy law and the residual policies on the same plants, in conditions harder than training.

    .venv-rl/Scripts/python rl/stress_test.py                    # candidates/residual_*.zip, 100 plants per case
    .venv-rl/Scripts/python rl/stress_test.py -n 30 --models candidates/residual_125k.zip

The simulation is optimistic in a few ways the rig is not; each case removes one of them:
    base late     the energy law runs on the observer's estimate on the rig, not the true state: here it sees the
                  true state 4 or 8 ms late (the observer compensates 12 ms; the measured lag is ~10.5 ms)
    LQR late      same for the LQR that has to hold the catch
    lag 15-20 ms  more pendulum lag than training (7-15 ms)
    plants x2     every randomisation range doubled (friction +-50-60 %, Ja +-30 %, ...)
    combined      base and LQR 4 ms late, lag 12-18 ms, ranges x1.5
Reported: caught and held, median catch time, arm max (median / worst), duty step (mean |change of the duty target|
per 4 ms tick: ripple), current peak (median of the per-episode peak of the 4 ms rms current).
Writes stress_results.csv next to this script.
"""
import argparse
import csv
import math
import time
from pathlib import Path

import numpy as np

from furuta_swingup_env import FurutaSwingUpEnv, env_kwargs_for

HERE = Path(__file__).resolve().parent
CASES = [
    ('training conditions', {}),
    ('base 4 ms late', dict(base_delay=.004)),
    ('base 8 ms late', dict(base_delay=.008)),
    ('LQR 4 ms late', dict(lqr_delay=.004)),
    ('lag 15-20 ms', dict(lag_range=(.015, .020))),
    ('plants x2', dict(rand_scale=2.)),
    ('combined', dict(base_delay=.004, lqr_delay=.004, lag_range=(.012, .018), rand_scale=1.5)),
]


def run(env, act, n, seed):
    rows = []
    for k in range(n):
        obs, info = env.reset(seed=seed + k); done = False
        while not done:
            obs, _, term, trunc, info = env.step(act(obs)); done = term or trunc
        rows.append((info['success'], info['t_catch'] or math.nan, math.degrees(info['arm_max']),
                     info['duty_step'], info['i_peak'], info['reason'] or 'timeout'))
    return rows


def stats(rows):
    ok = np.array([r[0] for r in rows]); tc = np.array([r[1] for r in rows]); arm = np.array([r[2] for r in rows])
    return dict(caught=100 * ok.mean(), t_catch=float(np.nanmedian(tc[ok])) if ok.any() else math.nan,
                arm_med=float(np.median(arm)), arm_worst=float(arm.max()),
                duty_step=float(np.mean([r[3] for r in rows])), i_peak=float(np.median([r[4] for r in rows])),
                arm_out=sum(r[5] == 'arm_out' for r in rows))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-n', type=int, default=100); ap.add_argument('--seed', type=int, default=5000)
    ap.add_argument('--models', nargs='*', default=sorted(str(p) for p in (HERE / 'candidates').glob('residual_*.zip')))
    a = ap.parse_args()
    from stable_baselines3 import SAC
    models = [(Path(m).stem, SAC.load(m, device='cpu'), env_kwargs_for(m)) for m in a.models]
    residual = models[0][2].get('residual', .15) if models else .15
    out = []; t0 = time.time()
    for case, extra in CASES:
        print(f'\n== {case} ==')
        print(f'  {"controller":16s} {"caught":>7s} {"catch":>6s} {"arm med/worst":>14s} {"duty step":>10s} '
              f'{"I peak":>7s} {"arm out":>8s}')
        ctrls = [('energy law', None, dict(residual=residual))] + [(nm, m, kw) for nm, m, kw in models]
        for name, model, kw in ctrls:
            env = FurutaSwingUpEnv(start='hanging', **kw, **extra)
            act = (lambda o: np.zeros(1)) if model is None else (lambda o, m=model: m.predict(o, deterministic=True)[0])
            s = stats(run(env, act, a.n, a.seed))
            print(f'  {name:16s} {s["caught"]:6.0f}% {s["t_catch"]:5.2f}s {s["arm_med"]:6.0f}/{s["arm_worst"]:3.0f} deg '
                  f'{s["duty_step"]:10.3f} {s["i_peak"]:6.2f}A {s["arm_out"]:8d}', flush=True)
            out.append(dict(case=case, controller=name, **s))
    with open(HERE / 'stress_results.csv', 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(out[0])); w.writeheader(); w.writerows(out)
    print(f'\n{len(out)} rows -> stress_results.csv ({time.time() - t0:.0f} s)')


if __name__ == '__main__':
    main()
