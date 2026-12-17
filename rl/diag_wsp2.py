"""Oracle check before any further weight edit: does ANY change of the student's output in the coast window (ticks 10-42,
40-170 ms after a hanging start) shorten the catch? If even a time-gated output offset does not help, no weight-space
edit aimed at that window can.  ../.venv-rl/Scripts/python diag_wsp2.py"""
import numpy as np, json
from multiprocessing import Pool
import wsp_edit as W
from diag_wsp import load
from furuta_swingup_env import FurutaSwingUpEnv

_env = None


def ep(args):
    global _env
    P, seed, delta, k0, k1 = args
    if _env is None:
        _env = FurutaSwingUpEnv(randomize=True, residual=.9, u_max=.9, i_soft=3., plant_fit=W._f, lag_range_s=(.010, .014), catch_stab=1)
    o, _ = _env.reset(seed=seed, options={'x0': None}); k = 0; d = False
    while not d:
        a = W.act(P, o.astype(np.float64))
        if k0 <= k <= k1: a = float(np.clip(a + delta, -1, 1))
        o, r, te, tr, i = _env.step(np.array([a], np.float32)); d = te or tr; k += 1
    return i['t_catch'] if i['success'] else 2.


if __name__ == '__main__':
    P = load(); res = {}
    with Pool(2) as pool:
        for (k0, k1) in ((10, 42), (10, 25), (26, 42)):
            for delta in (-.3, -.15, 0., .15, .3):
                t = np.array(pool.map(ep, [(P, s, delta, k0, k1) for s in W.TRAIN]))
                res[f'{k0}-{k1} {delta:+.2f}'] = (float(t.mean()), float(np.median(t)))
                print(f'window ticks {k0}-{k1} offset {delta:+.2f}: mean {t.mean():.4f} median {np.median(t):.3f}', flush=True)
    json.dump(res, open('diag_wsp2.json', 'w'), indent=1)
