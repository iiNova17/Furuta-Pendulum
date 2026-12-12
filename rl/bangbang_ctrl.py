"""Bang-bang swing-up baseline (sim only). Uses only the env's measured frames (lagged/quantised th0, th1, speeds).
Params: tk (initial kick [s]), sg (pump sign), thl (arm turn-around angle [rad]), wdb (w1 deadband [rad/s]),
        ecut (stop pumping when pendulum energy e > ecut), kd (arm-speed brake near limit)."""
import sys, json, math, time
import numpy as np
sys.path.insert(0, '.')
from furuta_swingup_env import FurutaSwingUpEnv, NOMINAL_PARAMS

FIT = json.load(open('gap_refit.json'))
KEYS = ['tk', 'thl', 'wdb', 'ecut', 'ksw']

def make_env(u_max):
    return FurutaSwingUpEnv(randomize=True, residual=0, plant_fit=FIT, lag_range_s=(0.010, 0.014), u_max=u_max, start='hanging')

def policy(env, P, st):
    fr = env.frames[-1]
    th0 = fr[0]; th1 = math.atan2(fr[1], fr[2]); w0 = fr[3] * 20; w1 = fr[4] * 30
    t = env.tick * env.Ts
    Jp, G = NOMINAL_PARAMS['Jp'], NOMINAL_PARAMS['G']
    e = (.5 * Jp * w1 * w1 + G * (math.cos(th1) - 1)) / (2 * G)
    if t < P['tk']:
        return 1.0
    # arm turn-around: keep arm inside +-thl
    if abs(th0) > P['thl'] and th0 * w0 > 0:
        return -math.copysign(1.0, th0)
    if e > P['ecut']:
        return 0.0
    # pump: arm acceleration direction follows pendulum speed (with ksw: switch on w1 reversal, deadband)
    if abs(w1) < P['wdb']:
        return st.get('last', 0.0)
    a = P['sgn'] * math.copysign(1.0, w1) if 'sgn' in P else math.copysign(1.0, w1)
    st['last'] = a
    return a

def run(u_max, seeds, P):
    env = make_env(u_max); out = []
    for s in seeds:
        o, _ = env.reset(seed=int(s)); st = {}; done = False
        while not done:
            o, r, te, tr, info = env.step([policy(env, P, st)]); done = te or tr
        out.append((bool(info.get('success')), info['t_catch'], math.degrees(info['arm_max']), info['i_peak']))
    return out

def score(res):
    n = len(res); ok = sum(r[0] for r in res)
    tc = [r[1] for r in res if r[0]]
    return ok / n - 0.02 * (np.mean(tc) if tc else 3)

def summarize(res):
    ok = [r for r in res if r[0]]; tc = [r[1] for r in ok]
    return dict(rate=len(ok) / len(res), med=float(np.median(tc)) if tc else None, worst=max(tc) if tc else None,
                arm_max=max(r[2] for r in res), ipeak=max(r[3] for r in res))
