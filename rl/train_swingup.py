"""Train a SAC swing-up policy in FurutaSwingUpEnv.

    .venv-rl/Scripts/python rl/train_swingup.py                       # 1.5 M steps, 8 parallel environments
    .venv-rl/Scripts/python rl/train_swingup.py --steps 200000 --envs 4  # quick try
    .venv-rl/Scripts/tensorboard --logdir rl/runs                      # learning curves

Every --eval-every steps the policy is tested on the same --eval-n randomised plants (fixed seeds, so the numbers
are comparable) and on 5 runs of the nominal plant. Writes rl/runs/<timestamp>/:
    best_model.zip    the checkpoint that catches most randomised plants (ties: the faster median catch)
    ckpt_<k>k.zip     every evaluated checkpoint, so any of them can be picked later
    evaluations.csv   one row per evaluation; config.json; TensorBoard logs (eval/success_rate, eval/nominal_success, ...)
The best model is picked by catch rate, not by return: in the second run the two often disagreed (2026-11-21).
"""
import argparse
import csv
import json
import math
import time
from pathlib import Path

import numpy as np
import torch
from stable_baselines3 import SAC
from stable_baselines3.common.callbacks import BaseCallback, CallbackList
from stable_baselines3.common.env_util import make_vec_env
from stable_baselines3.common.vec_env import SubprocVecEnv

from furuta_swingup_env import FurutaSwingUpEnv, REWARD, RANDOMIZE

HERE = Path(__file__).resolve().parent


def test_policy(model, env, seeds):
    """(caught flags, catch times, arm max [deg], returns, duty steps, current peaks), one deterministic episode per seed."""
    ok, tc, arm, ret, ds, ip = [], [], [], [], [], []
    for s in seeds:
        obs, info = env.reset(seed=int(s)); done = False; R = 0.
        while not done:
            obs, r, term, trunc, info = env.step(model.predict(obs, deterministic=True)[0]); R += r; done = term or trunc
        ok.append(info['success']); tc.append(info['t_catch'] or math.nan); arm.append(math.degrees(info['arm_max']))
        ret.append(R); ds.append(info['duty_step']); ip.append(info['i_peak'])
    return np.array(ok), np.array(tc), np.array(arm), np.array(ret), np.array(ds), np.array(ip)


class CatchEval(BaseCallback):
    """Evaluates, keeps checkpoints and the best model, and rolls back when training collapses.

    Collapse: `patience` evaluations in a row catching less than a third of the best so far (once the best has at
    least `min_best` catches). SAC sometimes falls apart like that and stays there (run 3, 2026-11-22: 8/30 at 250k,
    then 0/30 with the arm barely moving). Rollback = the best model's weights, optimiser states and entropy
    coefficient put back in place (set_parameters); the replay buffer and the step count are kept.
    """
    def __init__(self, out, every, n, seed, env_kw, patience=2, min_best=3, max_rollbacks=8,
                 select='fast', arm_cap=90.):
        """select: 'fast' = most catches, then the faster median catch; 'smooth' = most catches, then the least
        harsh duty (duty step / 0.013, the energy law's, plus current peak [A]). A checkpoint whose worst arm
        exceeds arm_cap [deg] counts as catching nothing."""
        super().__init__()
        self.select, self.arm_cap = select, arm_cap
        self.out, self.every, self.next = out, every, every
        self.patience, self.min_best, self.max_rollbacks = patience, min_best, max_rollbacks
        self.bad = 0; self.rollbacks = 0
        self.env = FurutaSwingUpEnv(randomize=True, start='hanging', **env_kw)
        self.nominal = FurutaSwingUpEnv(randomize=False, start='hanging', **env_kw)
        self.seeds = seed + 10_000 + np.arange(n); self.best = (-1, -math.inf)
        self.csv = out / 'evaluations.csv'
        with open(self.csv, 'w', newline='') as f:
            csv.writer(f).writerow(['steps', 'caught', 'n', 'median_catch_s', 'arm_max_median_deg', 'arm_max_worst_deg',
                                    'mean_return', 'nominal_caught', 'nominal_n', 'duty_step', 'i_peak_median_a', 'best'])

    def _on_training_start(self):
        self._evaluate()                     # step 0: in residual mode this is the energy law, the first "best"

    def _on_step(self):
        if self.num_timesteps < self.next:
            return True
        self.next += self.every
        return self._evaluate()

    def _evaluate(self):
        k = self.num_timesteps
        ok, tc, arm, ret, ds, ip = test_policy(self.model, self.env, self.seeds)
        nok = test_policy(self.model, self.nominal, self.seeds[:5])[0]
        med = float(np.nanmedian(tc[ok])) if ok.any() else math.nan
        duty_step, i_peak = float(ds.mean()), float(np.median(ip))
        caught = int(ok.sum()) if arm.max() <= self.arm_cap else -1
        if self.select == 'smooth':
            score = (caught, -(duty_step / .013 + i_peak))
        else:
            score = (caught, -med if ok.any() else -math.inf)
        is_best = score > self.best
        self.model.save(self.out / f'ckpt_{k // 1000}k')
        if is_best:
            self.best = score; self.model.save(self.out / 'best_model')
            self.best_log_ent = self.model.log_ent_coef.detach().clone()   # set_parameters does not restore it
        for name, v in (('success_rate', ok.mean()), ('median_catch_s', med), ('arm_max_worst_deg', arm.max()),
                        ('mean_return', ret.mean()), ('nominal_success', nok.mean()), ('duty_step', duty_step),
                        ('i_peak_median', i_peak)):
            self.logger.record('eval/' + name, v)
        with open(self.csv, 'a', newline='') as f:
            csv.writer(f).writerow([k, int(ok.sum()), len(ok), med, float(np.median(arm)), float(arm.max()),
                                    float(ret.mean()), int(nok.sum()), len(nok), duty_step, i_peak, int(is_best)])
        print(f'Eval {k // 1000}k: caught {ok.sum()}/{len(ok)} randomised, {nok.sum()}/{len(nok)} nominal, '
              f'median catch {med:.2f} s, arm worst {arm.max():.0f} deg, duty step {duty_step:.3f}, '
              f'I peak {i_peak:.2f} A, return {ret.mean():.0f}'
              + ('  <- new best' if is_best else ''), flush=True)

        best_n = self.best[0]
        self.bad = self.bad + 1 if best_n >= self.min_best and ok.sum() < best_n / 3 else 0
        if self.bad >= self.patience and self.rollbacks < self.max_rollbacks:
            self.model.set_parameters(str(self.out / 'best_model.zip'), exact_match=True, device='cpu')
            with torch.no_grad():
                self.model.log_ent_coef.copy_(self.best_log_ent)
            self.rollbacks += 1; self.bad = 0
            print(f'Rollback {self.rollbacks}/{self.max_rollbacks} at {k // 1000}k: collapsed ({ok.sum()}/{len(ok)} '
                  f'vs best {best_n}/{len(ok)}), back to the best model', flush=True)
        self.logger.record('eval/rollbacks', self.rollbacks)
        return True


class CriticWarmup(BaseCallback):
    """Residual RL: keep the actor frozen for the first `steps` while the critic learns what the energy law plus
    exploration is worth. Without it, run 5 (2026-11-22) followed the untrained critic and fell from the energy law's
    25/30 catches to 3/30 by 25k steps. Frozen = requires_grad off, so the actor optimiser skips those weights."""
    def __init__(self, steps):
        super().__init__(); self.steps = steps; self.frozen = False

    def _set(self, frozen):
        for p in self.model.actor.parameters():
            p.requires_grad_(not frozen)
        self.frozen = frozen

    def _on_training_start(self):
        if self.steps > 0:
            self._set(True); print(f'Actor frozen until {self.steps // 1000}k steps (critic warm-up)', flush=True)

    def _on_step(self):
        if self.frozen and self.num_timesteps >= self.steps:
            self._set(False); print(f'Actor unfrozen at {self.num_timesteps // 1000}k', flush=True)
        return True


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--steps', type=int, default=1_500_000)
    ap.add_argument('--envs', type=int, default=8)
    ap.add_argument('--gamma', type=float, default=.995)    # 1 / (1 - gamma) = 200 ticks = 0.8 s of look-ahead
    ap.add_argument('--seed', type=int, default=0)
    ap.add_argument('--eval-every', type=int, default=25_000)
    ap.add_argument('--eval-n', type=int, default=30)
    ap.add_argument('--residual', type=float, default=.15,
                    help='0: the policy outputs the duty; >0: energy law + residual * action')
    ap.add_argument('--near-top', type=float, default=.3, help='share of training episodes that start below upright')
    ap.add_argument('--critic-warmup', type=int, default=50_000,
                    help='residual mode: steps with the actor frozen (0 = none)')
    ap.add_argument('--init', help='start from this model (fine-tuning); its weights, optimisers and entropy coefficient')
    ap.add_argument('--reward', default='{}', help='JSON overrides of REWARD weights, e.g. {"du": 1, "current": 2}')
    ap.add_argument('--select', choices=['fast', 'smooth'], default='fast')
    ap.add_argument('--arm-cap', type=float, default=90., help='worst arm [deg] a checkpoint may have to count as best')
    ap.add_argument('--arm-start', type=float, default=.15, help='hanging starts: theta0 drawn from +-this [rad] (1.5 = anywhere)')
    ap.add_argument('--arm-soft', type=float, default=45., help='[deg] arm angle beyond which the arm wall penalty starts')
    ap.add_argument('--arm-limit', type=float, default=80., help='[deg] episode ends with arm_out beyond this (firmware SafeStop: 100)')
    ap.add_argument('--vs-range', type=float, nargs=2, default=[.95, 1.05], help='supply voltage scale range (rig fit: ~0.85-1.0)')
    ap.add_argument('--lag-range', type=float, nargs=2, default=None, help='pendulum lag range [s] (default 0.007 0.015)')
    ap.add_argument('--plant-fit', help='JSON of plant scales (rl/gap_refit.json): train on the plant refitted to the rig')
    ap.add_argument('--u-max', type=float, help='duty ceiling of the swing-up (design: 0.45); the firmware maxDuty / design must be raised with it')
    ap.add_argument('--i-soft', type=float, help='[A] current beyond which the reward penalises (design: 1)')
    ap.add_argument('--i-cap', type=float, help='[A] model-current limiter in the loop (duty clipped so |(d Vs - Kb w0)/Rm| <= cap)')
    ap.add_argument('--arm-min', type=float, default=0., help='edge starts: |theta0| of the hanging start in [arm-min, arm-start] [rad]')
    ap.add_argument('--ff-file', help='JSON list of feedforward duty fractions of u_max (one per 4 ms tick) used as the base instead of the energy law')
    ap.add_argument('--clues', action='store_true', help='observe the pendulum energy and the arm range left')
    ap.add_argument('--nominal', action='store_true', help='no domain randomisation (debugging only)')
    a = ap.parse_args()
    torch.set_num_threads(4)                                # leave cores for the 8 environment processes

    out = HERE / 'runs' / time.strftime('%Y%m%d_%H%M%S'); out.mkdir(parents=True)
    env_kw = dict(residual=a.residual, near_top=a.near_top)
    if a.arm_start != .15 or a.clues or a.arm_soft != 45. or a.arm_limit != 80.:        # only recorded when changed: old configs stay valid
        env_kw.update(arm_start=a.arm_start, clues=a.clues, arm_soft=math.radians(a.arm_soft), arm_limit=math.radians(a.arm_limit))
    if a.vs_range != [.95, 1.05] or a.lag_range:
        env_kw.update(vs_range=tuple(a.vs_range), **({'lag_range_s': tuple(a.lag_range)} if a.lag_range else {}))
    if a.u_max: env_kw.update(u_max=a.u_max)
    if a.i_cap: env_kw.update(i_cap=a.i_cap)
    if a.arm_min: env_kw.update(arm_min=a.arm_min)
    if a.ff_file: env_kw.update(ff=json.load(open(a.ff_file)))
    if a.i_soft: env_kw.update(i_soft=a.i_soft)
    if a.plant_fit:
        env_kw.update(plant_fit=json.load(open(a.plant_fit)))
    reward = dict(REWARD, **json.loads(a.reward))
    kw = dict(randomize=not a.nominal, start='mixed', reward=reward, **env_kw)
    json.dump(dict(vars(a), env=kw, reward=reward, randomize=RANDOMIZE), open(out / 'config.json', 'w'), indent=2)

    env = make_vec_env(FurutaSwingUpEnv, n_envs=a.envs, seed=a.seed, env_kwargs=kw, vec_env_cls=SubprocVecEnv)
    model = SAC('MlpPolicy', env, learning_rate=3e-4, buffer_size=1_000_000, batch_size=256, gamma=a.gamma,
                tau=.005, train_freq=1, gradient_steps=max(1, a.envs // 4), learning_starts=10_000,
                policy_kwargs=dict(net_arch=[256, 256]), tensorboard_log=str(out), seed=a.seed, device='cpu', verbose=0)
    if a.init:
        model.set_parameters(a.init, exact_match=True, device='cpu')
        with torch.no_grad():
            model.log_ent_coef.copy_(SAC.load(a.init, device='cpu').log_ent_coef)
    elif a.residual:
        with torch.no_grad():                               # mean action exactly 0 = exactly the energy law at the start
            model.actor.mu.weight.zero_(); model.actor.mu.bias.zero_()
    cbs = [CatchEval(out, a.eval_every, a.eval_n, a.seed, env_kw, select=a.select, arm_cap=a.arm_cap)]
    if a.residual and a.critic_warmup:
        cbs.append(CriticWarmup(a.critic_warmup))
    model.learn(total_timesteps=a.steps, callback=CallbackList(cbs), progress_bar=False)
    model.save(out / 'final_model')
    print('saved', out, flush=True)


if __name__ == '__main__':
    main()
