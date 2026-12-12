"""Diagnosis (sim only): trace the residual policy tick by tick (a, base, target, duty, state) and compare catch
times under different sensor-information settings.  ../.venv-rl/Scripts/python diag_trace.py"""
import json, math, sys
import numpy as np
from stable_baselines3 import SAC
from furuta_swingup_env import FurutaSwingUpEnv, wrap, DESIGN

FIT = json.load(open('gap_refit.json'))
KW = dict(residual=.9, u_max=.9, i_soft=2.2, plant_fit=FIT, lag_range_s=(.010, .014), arm_soft=math.radians(45),
          arm_limit=math.radians(80))
model = SAC.load('cand_u09s/residual_u09s.zip', device='cpu')


def run(lag=.012, noise=False, trace=False, seed=1, x0=(0., math.pi, 0., 0.), randomize=False):
    env = FurutaSwingUpEnv(randomize=randomize, record=True, sensor_noise=noise, lag=lag, **KW)
    o, _ = env.reset(seed=seed, options={'x0': list(x0)} if x0 is not None else None)
    rows = []; R = 0.
    for k in range(750):
        a = float(model.predict(o, deterministic=True)[0][0])
        base = env._base(); tgt = min(max(base + .9 * a, -.9), .9)
        x = list(env.x)
        o, r, term, trunc, info = env.step(np.array([a], np.float32)); R += r
        rows.append((k * .004, x[0], wrap(x[1]), x[2], x[3], a, base, tgt, env.duty, r))
        if term or trunc: break
    return info, rows, R, env


if __name__ == '__main__':
    print('sw_u_max', DESIGN['sw_u_max'], 'sw_i_max', DESIGN['sw_i_max'])
    info, rows, R, env = run(trace=True)
    print('nominal lag 12 ms, no noise:', info['t_catch'], 'arm_max_deg %.1f' % math.degrees(info['arm_max']), 'R %.1f' % R)
    print(' t_ms  th0deg  th1deg    w0     w1      a     base   target  duty   r   | sat')
    for t, th0, th1, w0, w1, a, b, tg, d, r in rows:
        want = b + .9 * a
        sat = ('TANH' if abs(a) > .98 else '') + (' CLIPu' if abs(want) > .9 else '') + \
              (' BASEblocks' if abs(a) > .98 and abs(want) < .88 else '')
        print('%5.0f %7.1f %7.1f %6.2f %6.2f %6.2f %6.2f %6.2f %6.2f %6.2f | %s' % (
            t * 1e3, math.degrees(th0), math.degrees(th1), w0, w1, a, b, tg, d, r, sat))
    for lag in (0., .004, .008, .010, .012, .014):
        for noise in (False, True):
            ts = [run(lag=lag, noise=noise, seed=s)[0]['t_catch'] for s in range(3 if noise else 1)]
            print('lag %4.1f ms noise %d: t_catch %s' % (lag * 1e3, noise, ts))
