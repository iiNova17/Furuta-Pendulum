"""Where does the firmware LQR really hold a catch? Maps (theta1, w1) at arm centre over randomised plants and compares
the firmware's catch box (|th1| < catchTh1, |w1| < catchW1) with the states that hold on EVERY drawn plant.

    .venv-rl/Scripts/python rl/catch_window.py [--plants 12] [--n 21]
Writes rl/catch_window.npz and prints, per box corner / edge, the share of plants that hold the catch.
"""
import argparse
import numpy as np
from furuta_swingup_env import FurutaSwingUpEnv, DESIGN

ap = argparse.ArgumentParser(); ap.add_argument('--plants', type=int, default=12); ap.add_argument('--n', type=int, default=21)
ap.add_argument('--th', type=float, default=.6); ap.add_argument('--w', type=float, default=14.)
a = ap.parse_args()
env = FurutaSwingUpEnv(randomize=True, residual=.15)
th = np.linspace(-a.th, a.th, a.n); w = np.linspace(-a.w, a.w, a.n)
hold = np.zeros((a.plants, a.n, a.n), bool)
for k in range(a.plants):
    env.reset(seed=100 + k)
    for i, t in enumerate(th):
        for j, v in enumerate(w):
            env.x = np.array([0., t, 0., v]); env.duty = 0.
            env.x_hist = [env.x.copy()] * env.x_hist_len
            hold[k, i, j] = env._lqr_holds()
    print('plant', k, 'done', flush=True)
allp = hold.all(0); frac = hold.mean(0)
np.savez('catch_window.npz', th=th, w=w, hold=hold)
c1, cw = DESIGN['catchTh1'], DESIGN['catchW1']
inbox = (np.abs(th)[:, None] < c1) & (np.abs(w)[None, :] < cw)
print(f'box |th1|<{c1:.3f} |w1|<{cw}: grid points {inbox.sum()}, hold on every plant {np.logical_and(inbox, allp).sum()},'
      f' mean plant share {frac[inbox].mean():.3f}, worst point {frac[inbox].min():.2f}')
print('box points that fail on some plant (th1 deg, w1 rad/s, share holding):')
for i, j in zip(*np.where(inbox & ~allp)):
    print(f'  {np.degrees(th[i]):6.1f} {w[j]:6.1f} {frac[i, j]:.2f}')
print('guaranteed region outside the box:', int((allp & ~inbox).sum()), 'points')
