"""Held-out check: random states INSIDE catch_P4's ellipsoid, new plants (other seeds): how many does the LQR hold?"""
import numpy as np
from furuta_swingup_env import FurutaSwingUpEnv
P = np.load('catch_P4.npy'); Li = np.linalg.cholesky(np.linalg.inv(P)); rng = np.random.default_rng(99)
env = FurutaSwingUpEnv(randomize=True, residual=.15); fails = []; n = 0
for k in range(6):
    env.reset(seed=900 + k)
    for _ in range(150):
        u = rng.normal(size=4); u *= rng.random() ** .25 / np.linalg.norm(u)     # uniform in the unit ball
        x = Li @ u; env.x = x.copy(); env.duty = 0.; env.x_hist = [env.x.copy()] * env.x_hist_len
        n += 1
        if not env._lqr_holds(): fails.append(x)
print(f'{n} states inside the ellipsoid on 6 new plants: {len(fails)} failed')
for x in fails[:10]: print('  th0 %.1f deg th1 %.1f deg w0 %.2f w1 %.2f' % (np.degrees(x[0]), np.degrees(x[1]), x[2], x[3]))
