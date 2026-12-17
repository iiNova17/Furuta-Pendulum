"""Evaluate a swing-up controller in the RL environment.

    .venv-rl/Scripts/python rl/evaluate.py --baseline energy            # the firmware energy law
    .venv-rl/Scripts/python rl/evaluate.py --policy rl/runs/<run>/best_model.zip
    add --nominal for the identified model only (no randomisation), --plot to save a figure of the first episode

Prints the success rate, the catch time and the largest arm angle over N episodes from hanging.
"""
import argparse
import math
from pathlib import Path

import numpy as np

from furuta_swingup_env import FurutaSwingUpEnv, energy_law_action, env_kwargs_for


def run(env, act, n, seed):
    rows = []
    for k in range(n):
        obs, info = env.reset(seed=seed + k)
        done = False; ret = 0.
        while not done:
            obs, r, term, trunc, info = env.step(act(env, obs)); ret += r; done = term or trunc
        rows.append((info['success'], info['t_catch'] or math.nan, math.degrees(info['arm_max']),
                     info['reason'] or 'timeout', ret, info['lag'] * 1e3))
        if k == 0 and env.log is not None:
            first_log = np.array(env.log)
    return rows, (first_log if env.log is not None else None)


def summary(rows, label):
    ok = np.array([r[0] for r in rows]); tc = np.array([r[1] for r in rows]); arm = np.array([r[2] for r in rows])
    ret = np.array([r[4] for r in rows]); reasons = {}
    for r in rows:
        reasons[r[3]] = reasons.get(r[3], 0) + 1
    print(f'{label}: {ok.sum()}/{len(rows)} caught and held by the LQR ({100 * ok.mean():.0f} %)')
    if ok.any():
        print(f'  catch time  median {np.nanmedian(tc[ok]):.2f} s, range {np.nanmin(tc[ok]):.2f}-{np.nanmax(tc[ok]):.2f} s')
    print(f'  arm max     median {np.median(arm):.0f} deg, worst {arm.max():.0f} deg')
    print(f'  return      mean {ret.mean():.1f}; outcomes {reasons}')


def plot(log, path):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    t, th0, th1, _, w1, duty, i_rms, th1m, _ = log.T
    fig, ax = plt.subplots(3, 1, sharex=True, figsize=(8, 7))
    ax[0].plot(t, np.degrees(th0)); ax[0].set_ylabel('arm theta0 [deg]')
    ax[1].plot(t, np.degrees(np.mod(th1 + np.pi, 2 * np.pi) - np.pi), label='true')
    ax[1].plot(t, np.degrees(np.mod(th1m + np.pi, 2 * np.pi) - np.pi), '--', label='measured (lagged)')
    ax[1].set_ylabel('pendulum theta1 [deg]\n(0 upright)'); ax[1].legend()
    ax[2].plot(t, duty, label='duty'); ax[2].plot(t, i_rms, label='current rms [A]')
    ax[2].set_xlabel('t [s]'); ax[2].legend()
    fig.tight_layout(); fig.savefig(path, dpi=120); print('figure:', path)


def main():
    ap = argparse.ArgumentParser()
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument('--policy'); g.add_argument('--baseline', choices=['energy'])
    ap.add_argument('-n', type=int, default=50); ap.add_argument('--seed', type=int, default=1000)
    ap.add_argument('--nominal', action='store_true'); ap.add_argument('--plot')
    a = ap.parse_args()
    kw = env_kwargs_for(a.policy) if a.policy else {}
    env = FurutaSwingUpEnv(randomize=not a.nominal, start='hanging', record=bool(a.plot), **kw)
    if a.baseline:
        act = lambda e, o: energy_law_action(e); label = 'energy law (firmware)'
    else:
        from stable_baselines3 import SAC
        model = SAC.load(a.policy, device='cpu')
        act = lambda e, o: model.predict(o, deterministic=True)[0]
        label = Path(a.policy).name + (f" (residual {kw['residual']})" if kw.get('residual') else '')
    rows, log = run(env, act, a.n, a.seed)
    summary(rows, label + (' [nominal]' if a.nominal else ' [randomised]'))
    if a.plot:
        plot(log, a.plot)


if __name__ == '__main__':
    main()
