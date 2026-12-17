"""How does the time-optimal duty schedule alone (policy action 0) do on randomised refitted plants?  residual>0 so a = 0 means duty = base."""
import json, math, numpy as np
from furuta_swingup_env import FurutaSwingUpEnv
f = json.load(open('gap_refit.json')); ff = [x for x in json.load(open('floor_results_03.json')) if x['umax'] == .9 and x['arm0_deg'] == 0.][0]['verify']['duty_seq']
print('schedule ticks', len(ff), '= %.0f ms' % (4 * len(ff)))
for name, kw in (('nominal plant, no noise', dict(randomize=False, sensor_noise=False)), ('randomised plants', dict(randomize=True))):
    ok = []; tc = []; ip = []
    for s in range(100 if kw['randomize'] else 1):
        e = FurutaSwingUpEnv(residual=.5, u_max=.9, i_soft=3., plant_fit=f, lag_range_s=(.010, .014), catch_stab=1, ff=ff, arm_limit=math.radians(100), arm_soft=math.radians(95), **kw)
        o, _ = e.reset(seed=9500 + s, options=None if kw['randomize'] else {'x0': [0., np.pi, 0., 0.]}); d = False
        while not d: o, r, te, tr, i = e.step(np.zeros(1, np.float32)); d = te or tr
        ok.append(i['success']); tc.append(i['t_catch'] or np.nan); ip.append(i['i_peak'])
    print(f'{name:26s} caught {100*np.mean(ok):3.0f}%  median catch {np.nanmedian(tc):.3f} s  best {np.nanmin(tc) if np.any(ok) else float("nan"):.3f}  I peak {np.median(ip):.2f} A')
