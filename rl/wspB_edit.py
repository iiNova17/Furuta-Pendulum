"""wspB: cut the action-history self-feedback loop of the 32x32 student (see wspB_plan.md).
  python wspB_edit.py sweep            strength sweep on selection seeds 8100-8199
  python wspB_edit.py hold S           hold-out 9100-9299: baseline, edit at strength S, 3 random-direction controls
  python wspB_edit.py lag S            100 plants with pendulum lag 14-18 ms, baseline vs edit
  python wspB_edit.py save S           write cand_u09s/residual_u09s_s32_wspB.npz"""
import json, sys, numpy as np
from multiprocessing import Pool
from furuta_swingup_env import FurutaSwingUpEnv
from wspB_diag import load
COLS = slice(25, 30); _env = {}; _f = json.load(open('gap_refit.json'))

def act(P, o):
    h1 = np.maximum(P['W1'] @ o + P['b1'], 0); h2 = np.maximum(P['W2'] @ h1 + P['b2'], 0)
    return np.tanh(float(P['W3'] @ h2 + P['b3']))

def episode(args):
    P, seed, lag = args
    if lag not in _env:
        _env[lag] = FurutaSwingUpEnv(randomize=True, residual=.9, u_max=.9, i_soft=3., plant_fit=_f, lag_range_s=lag, catch_stab=1)
    env = _env[lag]; o, _ = env.reset(seed=seed); d = False
    while not d:
        o, r, te, tr, i = env.step(np.array([act(P, o.astype(np.float64))], np.float32)); d = te or tr
    return bool(i['success']), (i['t_catch'] if i['success'] else np.nan), i['i_peak'], np.degrees(i['arm_max']), i['duty_step'], env.tick

def evaluate(pool, P, seeds, lag=(.010, .014)):
    R = pool.map(episode, [(P, s, lag) for s in seeds], chunksize=4)
    ok, tc, ip, arm, ds, n = (np.array(c, float) for c in zip(*R)); long = n >= 10   # chatter over real swing-ups only
    return dict(caught=ok.mean(), fails=int((~ok.astype(bool)).sum()), med=np.nanmedian(tc), mean=np.nanmean(tc), chatter=ds[long].mean(),
                ip_med=np.median(ip), ip_p95=np.percentile(ip, 95), arm_max=arm.max())

def edited(P0, s):
    P = {k: (v.copy() if isinstance(v, np.ndarray) else v) for k, v in P0.items()}; P['W1'][:, COLS] *= (1 - s); return P

SPEED = [[3, 8, 13, 18, 23], [4, 9, 14, 19, 24]]       # w0 and w1 columns of the 5 frames

def smooth(P0, s):
    """Blend each speed group's per-frame weights towards their mean over the frames: same summed (DC) gain, no frame differences."""
    P = {k: (v.copy() if isinstance(v, np.ndarray) else v) for k, v in P0.items()}
    for ix in SPEED:
        W = P['W1'][:, ix]; P['W1'][:, ix] = (1 - s) * W + s * W.mean(1, keepdims=True)
    return P

def random_ctrl(P0, s, seed):
    P = {k: (v.copy() if isinstance(v, np.ndarray) else v) for k, v in P0.items()}
    nrm = np.linalg.norm(s * P0['W1'][:, COLS]); R = np.random.default_rng(seed).normal(size=P['W1'][:, COLS].shape)
    P['W1'][:, COLS] += R / np.linalg.norm(R) * nrm; return P

def fmt(name, m): return f'{name:22s} ' + '  '.join(f'{k} {v:.3f}' if isinstance(v, float) else f'{k} {v}' for k, v in m.items())

if __name__ == '__main__':
    P0 = load(); cmd = sys.argv[1]; s = float(sys.argv[2]) if len(sys.argv) > 2 else 0.
    with Pool(2) as pool:
        if cmd == 'sweep':
            sel = list(range(8100, 8200))
            for st in (0., .25, .5, .75, 1.):
                print(fmt(f'scale ahist s={st}', evaluate(pool, edited(P0, st), sel)), flush=True)
            print(fmt('random ctrl s=.5 #1', evaluate(pool, random_ctrl(P0, .5, 1), sel)), flush=True)
        elif cmd == 'sweep2':        # second hypothesis: the speed inputs are differentiated across frames (noise -> acceleration)
            sel = list(range(8100, 8200))
            for st in (.5, 1.):
                print(fmt(f'avg speed frames s={st}', evaluate(pool, smooth(P0, st), sel)), flush=True)
            print(fmt('avg speed s=1 + ahist .5', evaluate(pool, edited(smooth(P0, 1.), .5), sel)), flush=True)
        elif cmd == 'hold':
            hold = list(range(9100, 9300))
            print(fmt('baseline', evaluate(pool, P0, hold)), flush=True)
            print(fmt(f'edit s={s}', evaluate(pool, edited(P0, s), hold)), flush=True)
            for k in (1, 2, 3): print(fmt(f'random ctrl #{k}', evaluate(pool, random_ctrl(P0, s, k), hold)), flush=True)
        elif cmd == 'lag':
            st = list(range(9400, 9500))
            print(fmt('baseline lag14-18', evaluate(pool, P0, st, (.014, .018))), flush=True)
            print(fmt(f'edit s={s} lag14-18', evaluate(pool, edited(P0, s), st, (.014, .018))), flush=True)
        elif cmd == 'save':
            P = edited(P0, s); d = np.load('cand_u09s/residual_u09s_s32.npz')
            np.savez('cand_u09s/residual_u09s_s32_wspB.npz', **{k: P[k].reshape(d[k].shape).astype(d[k].dtype) for k in d.files})
            print('saved')
