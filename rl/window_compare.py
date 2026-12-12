"""Catch time of the rig policies with the firmware box vs the fitted ellipsoid as the take-over test (PID holds, refitted plant)."""
import json, sys, numpy as np
from furuta_swingup_env import FurutaSwingUpEnv
from stable_baselines3 import SAC
P = np.load(sys.argv[1]); f = json.load(open('gap_refit.json'))
pol = {'rig-now 0.45': ('cand_refit/residual_refit.zip', dict(residual=.4)), '0.9 policy': ('cand_u09s/residual_u09s.zip', dict(residual=.9, u_max=.9, i_soft=3.))}
print(f"{'policy':14s} {'take-over test':12s} caught  median catch  worst")
for pn, (path, pk) in pol.items():
    m = SAC.load(path, device='cpu')
    for wn, wp in (('box', None), ('ellipsoid', P)):
        ok = []; tc = []
        for s in range(8000, 8100):
            e = FurutaSwingUpEnv(randomize=True, plant_fit=f, lag_range_s=(.010, .014), catch_stab=1, window_P=wp, **pk)
            o, _ = e.reset(seed=s); d = False
            while not d: o, r, te, tr, i = e.step(m.predict(o, deterministic=True)[0]); d = te or tr
            ok.append(i['success']); tc.append(i['t_catch'] or np.nan)
        print(f"{pn:14s} {wn:12s} {100*np.mean(ok):4.0f}%  {np.nanmedian(tc):.3f} s     {np.nanmax(tc):.2f} s", flush=True)
