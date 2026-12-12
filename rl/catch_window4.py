"""4-state catch map: random (theta0, theta1, w0, w1) starts, each held by the firmware LQR on every one of --plants plants?
    .venv-rl/Scripts/python rl/catch_window4.py --n 3000 --plants 3  ->  rl/catch_window4.npz"""
import argparse, time
import numpy as np
from furuta_swingup_env import FurutaSwingUpEnv
ap = argparse.ArgumentParser(); ap.add_argument('--n', type=int, default=3000); ap.add_argument('--plants', type=int, default=3); ap.add_argument('--stab', type=int, default=3, help='holding stabiliser: 3 LQR, 1 PID (the rig runs PID)'); ap.add_argument('--refit', action='store_true', help='rig-refitted plant, lag 10-14 ms'); ap.add_argument('--out', default='catch_window4.npz')
ap.add_argument('--lim', type=float, nargs=4, default=[.7, .6, 4., 14.], help='theta0 theta1 w0 w1 sampling half-ranges')
a = ap.parse_args()
import json
kw = dict(plant_fit=json.load(open('gap_refit.json')), lag_range_s=(.010, .014)) if a.refit else {}
env = FurutaSwingUpEnv(randomize=True, residual=.15, catch_stab=a.stab, **kw)
lim = np.array(a.lim); rng = np.random.default_rng(5)
X = rng.uniform(-1, 1, (a.n, 4)) * lim                  # theta0, theta1, w0, w1
hold = np.zeros((a.n, a.plants), bool); t0 = time.time()
for k in range(a.plants):
    env.reset(seed=300 + k)
    for i in range(a.n):
        env.x = X[i].copy(); env.duty = 0.; env.x_hist = [env.x.copy()] * env.x_hist_len
        hold[i, k] = env._lqr_holds()
        if i % 500 == 0: print('plant', k, i, f'{time.time() - t0:.0f}s', flush=True)
np.savez(a.out, X=X, hold=hold, lim=lim)
print('done; holds on all plants:', hold.all(1).mean())
