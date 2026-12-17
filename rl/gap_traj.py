"""Rig run vs sim, same policy: arm angle, pendulum angle and applied duty every 0.1 s from the start of the swing-up."""
import math, sys
from pathlib import Path
import numpy as np
from stable_baselines3 import SAC
ROOT = Path(__file__).resolve().parents[1]; sys.path.insert(0, str(ROOT / 'desktop'))
from furuta_lab.backend import load_run
from furuta_swingup_env import FurutaSwingUpEnv
rows, man = load_run(sys.argv[1]); c = man['config']
t = rows['device_us'].astype(float) * 1e-6; ctrl = rows['ctrl']; i0 = int(np.argmax(ctrl == 2)); i1 = int(np.argmax(ctrl == 3))
th0 = c['armSign'] * rows['count'].astype(float) * 2 * math.pi / c['countsPerRev']
th1 = (c['pendSign'] * (rows['pend_raw'].astype(float) - c['pendDownRaw']) * 2 * math.pi / 4096 + 2 * math.pi) % (2 * math.pi)  # 0 = down
model = SAC.load(sys.argv[2], device='cpu'); env = FurutaSwingUpEnv(randomize=False, residual=.4, record=True)
o, _ = env.reset(seed=1, options={'x0': [th0[i0], math.pi, 0., 0.]}); done = False
while not done:
    o, r, te, tr, info = env.step(model.predict(o, deterministic=True)[0]); done = te or tr
L = np.array(env.log)       # t, th0, th1, w0, w1, duty, i, m1, r
print('t[s] | rig: arm deg, pend-from-down deg, duty | sim: arm deg, pend-from-down deg, duty')
for tq in np.arange(.1, 1.0, .1):
    k = int(np.argmin(np.abs(t[i0:i1 + 1] - t[i0] - tq))) + i0; j = int(np.argmin(np.abs(L[:, 0] - tq)))
    pr = math.degrees(abs((th1[k] + math.pi) % (2*math.pi) - math.pi)); ps = math.degrees(abs((L[j, 2] - math.pi + math.pi) % (2*math.pi) - math.pi)); ps = 180 - math.degrees(abs((L[j, 2] + math.pi) % (2*math.pi) - math.pi))
    print(f'{tq:.1f} | {math.degrees(th0[k]):6.1f} {180 - pr:6.1f} {rows["applied"][k]:+.2f} | {math.degrees(L[j,1]):6.1f} {ps:6.1f} {L[j,5]:+.2f}')
print(f'rig caught at {t[i1]-t[i0]:.2f} s; sim at {L[-1,0]:.2f} s')
