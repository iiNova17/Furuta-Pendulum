"""Distil a residual policy into a small network for the ESP32 (31 -> 64 -> 64 -> 1 instead of 256 x 256).

    .venv-rl/Scripts/python rl/distill.py candidates/residual_125k.zip            # -> candidates/residual_125k_s64.npz
    .venv-rl/Scripts/python rl/distill.py <teacher.zip> --hidden 32 --rounds 4

The student has the same shape as the teacher's actor (ReLU, ReLU, linear, tanh), so the firmware evaluates
tanh(W3 relu(W2 relu(W1 o + b1) + b2) + b3). Training is DAgger-style: round 0 collects the states the teacher visits
(with some exploration noise, so nearby states are covered too); every later round runs the *student*, labels the
states it reaches with the teacher's action and retrains on everything so far. A plain copy of the teacher's own
trajectories tends to fail once the student drifts off them.

At the end the student is tested on 100 randomised plants and the nominal one, next to the teacher.
Output: <teacher>_s<hidden>.npz (weights, float32) + .json (results and the environment settings).
"""
import argparse
import json
import math
from pathlib import Path

import numpy as np
import torch
import torch.nn as nn

from furuta_swingup_env import FurutaSwingUpEnv, env_kwargs_for


class Student(nn.Module):
    def __init__(self, n_in, hidden):
        super().__init__()
        self.net = nn.Sequential(nn.Linear(n_in, hidden), nn.ReLU(), nn.Linear(hidden, hidden), nn.ReLU(),
                                 nn.Linear(hidden, 1))

    def forward(self, o):
        return torch.tanh(self.net(o))

    def act(self, o):
        with torch.no_grad():
            return self(torch.as_tensor(o, dtype=torch.float32)[None])[0].numpy()


def teacher_fn(model):
    def f(obs_batch):
        with torch.no_grad():
            return model.actor(torch.as_tensor(obs_batch, dtype=torch.float32), deterministic=True).numpy()
    return f


def collect(env, policy, label, n_episodes, seed, noise=0.):
    """Run `policy` (obs -> action), record every observation, label all of them with `label` at the end."""
    rng = np.random.default_rng(seed); obs_list = []
    for k in range(n_episodes):
        o, _ = env.reset(seed=seed + k); done = False
        while not done:
            obs_list.append(o)
            a = policy(o)
            if noise:
                a = np.clip(a + rng.normal(0, noise, a.shape), -1, 1)
            o, _, te, tr, _ = env.step(a); done = te or tr
    X = np.array(obs_list, np.float32)
    return X, label(X)


def fit(student, X, Y, epochs, lr=1e-3, batch=1024):
    opt = torch.optim.Adam(student.parameters(), lr=lr)
    Xt, Yt = torch.as_tensor(X), torch.as_tensor(Y)
    for ep in range(epochs):
        perm = torch.randperm(len(Xt))
        for i in range(0, len(Xt), batch):
            j = perm[i:i + batch]
            loss = ((student(Xt[j]) - Yt[j]) ** 2).mean()
            opt.zero_grad(); loss.backward(); opt.step()
    with torch.no_grad():
        return float(((student(Xt) - Yt) ** 2).mean().sqrt())


def test(env, policy, n, seed):
    ok, tc, arm = [], [], []
    for k in range(n):
        o, _ = env.reset(seed=seed + k); done = False
        while not done:
            o, _, te, tr, info = env.step(policy(o)); done = te or tr
        ok.append(info['success']); tc.append(info['t_catch'] or math.nan); arm.append(math.degrees(info['arm_max']))
    ok = np.array(ok); tc = np.array(tc); arm = np.array(arm)
    return dict(caught=int(ok.sum()), n=n, t_catch=float(np.nanmedian(tc[ok])) if ok.any() else math.nan,
                arm_median=float(np.median(arm)), arm_worst=float(arm.max()))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('teacher'); ap.add_argument('--hidden', type=int, default=64)
    ap.add_argument('--rounds', type=int, default=3); ap.add_argument('--episodes', type=int, default=300)
    ap.add_argument('--epochs', type=int, default=40); ap.add_argument('--seed', type=int, default=0)
    a = ap.parse_args()
    torch.manual_seed(a.seed)
    from stable_baselines3 import SAC
    teacher = SAC.load(a.teacher, device='cpu'); kw = env_kwargs_for(a.teacher)
    label = teacher_fn(teacher)
    t_act = lambda o: label(o[None])[0]
    train_env = FurutaSwingUpEnv(start='mixed', **kw)                       # hanging, swinging and near-top starts
    student = Student(train_env.observation_space.shape[0], a.hidden)

    X, Y = collect(train_env, t_act, label, a.episodes, a.seed + 1, noise=.2)
    for r in range(a.rounds + 1):
        rmse = fit(student, X, Y, a.epochs)
        print(f'round {r}: {len(X)} samples, fit rms error {rmse:.4f} (action units, residual scale 1)', flush=True)
        if r < a.rounds:
            Xs, Ys = collect(train_env, student.act, label, a.episodes, a.seed + 100 * (r + 2))
            X = np.concatenate([X, Xs]); Y = np.concatenate([Y, Ys])

    res = {}
    for name, pol in (('teacher', t_act), (f'student {a.hidden}', student.act)):
        for case, env in (('randomised', FurutaSwingUpEnv(start='hanging', **kw)),
                          ('nominal', FurutaSwingUpEnv(randomize=False, start='hanging', **kw))):
            s = test(env, pol, 100 if case == 'randomised' else 20, 5000)
            res[f'{name} {case}'] = s
            print(f'{name:12s} {case:10s} caught {s["caught"]}/{s["n"]}, catch {s["t_catch"]:.2f} s, '
                  f'arm {s["arm_median"]:.0f}/{s["arm_worst"]:.0f} deg', flush=True)

    out = Path(a.teacher).with_name(Path(a.teacher).stem + f'_s{a.hidden}')
    lin = [m for m in student.net if isinstance(m, nn.Linear)]
    np.savez(out.with_suffix('.npz'), **{f'W{i + 1}': l.weight.detach().numpy().astype(np.float32) for i, l in enumerate(lin)},
             **{f'b{i + 1}': l.bias.detach().numpy().astype(np.float32) for i, l in enumerate(lin)})
    json.dump(dict(teacher=str(a.teacher), hidden=a.hidden, env=kw, results=res), open(out.with_suffix('.json'), 'w'), indent=2)
    print('saved', out.with_suffix('.npz'))


if __name__ == '__main__':
    main()
