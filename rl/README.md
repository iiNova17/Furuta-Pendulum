# RL swing-up

A learned replacement for the **SwingUp** mode of the onboard supervisor. The LQR (stab 3) still does the balancing,
and the firmware safety limits stay active.

```
hanging ──policy (this folder)──▶ catch window ──LQR (onboard.h)──▶ balanced
           |th1| < 20°, |w1| < 8 rad/s  (catchTh1, catchW1 of onboard_design.h)
```

## Set-up (once)

The RL packages (torch, stable-baselines3, gymnasium) go in their own environment, `.venv-rl`, so the lab app's
`.venv` stays small:

```
py -3.11 -m venv .venv-rl
.venv-rl/Scripts/python -m pip install -r rl/requirements.txt
```

## Use

```
cd rl
../.venv-rl/Scripts/python -m pytest test_env.py -q                 # checks of the environment
../.venv-rl/Scripts/python evaluate.py --baseline energy             # firmware energy law, randomised plants
../.venv-rl/Scripts/python train_swingup.py --steps 1500000          # SAC, 8 parallel envs -> runs/<time>/
../.venv-rl/Scripts/python evaluate.py --policy runs/<time>/best_model.zip --plot ep0.png
../.venv-rl/Scripts/tensorboard --logdir runs
```

## Residual mode (default since run 5, 2026-11-22)

`--residual 0.15`: the duty is **the firmware energy law + 0.15 · action**, clipped to ±0.45. A zero action is exactly
the energy law (85 % on the randomised plants, `test_residual_with_zero_action_is_the_energy_law`), so training starts
there and the policy only learns corrections: the plants the energy law misses, faster catches, less arm. The energy
law's duty is added to the observation. On the rig the correction is added to the existing `onboard.h` swing-up.

`--near-top 0.3`: 30 % of training episodes start below upright (up to 45° off, |w1| up to 6 rad/s, never inside the
catch window), so the policy practises the catch far more often than once per 3 s episode. Evaluation always starts
hanging.

`--residual 0 --near-top 0` gives the plain policy of runs 1–4. Each run's `config.json` stores these settings, and
`evaluate.py` and `watch.py` read them back.

## From the trained policy to the ESP32

```
cd rl
../.venv-rl/Scripts/python stress_test.py                                   # harder-than-training cases -> stress_results.csv
../.venv-rl/Scripts/python distill.py candidates/residual_125k.zip           # 256x256 -> 64x64 student (.npz + .json)
../.venv-rl/Scripts/python export_policy.py candidates/residual_125k_s64.npz # -> export/onboard_policy.h + C++ check
```

- `distill.py` trains a 31 → 64 → 64 → 1 student (same shape as the actor: ReLU, ReLU, tanh) DAgger-style: the
  teacher's states first, then rounds on the states the student reaches, labelled by the teacher. It tests the
  student next to the teacher on 100 randomised plants and the nominal one.
- `export_policy.py` writes `export/onboard_policy.h`: weights, `reset(state, th0, th1)` when SwingUp starts and
  `step(state, th0, th1, base) -> duty` every 4 ms tick, with the readings in model convention and `base` the energy
  law's duty. It is self-contained, so the same file compiles in the firmware and in the native check, which replays
  a Python episode through g++ and requires the duty to match within 1e-4 every tick. 64×64 is about 6.2k
  multiply-adds per tick.
- Not done yet: calling it from `onboard.h` (a swing-up option, shared file, so coordinate it) and a rig test.

Fine-tuning for a smoother duty (lower current and ripple), from a trained model:
```
../.venv-rl/Scripts/python train_swingup.py --init candidates/residual_125k.zip --reward '{"du": 1.0, "current": 2.0}' --select smooth --arm-cap 55 --steps 250000 --critic-warmup 30000
```

## Training safeguards (`train_swingup.py`)

- The best model is picked by **catch rate** on 30 fixed randomised plants (ties: faster median catch), not by
  return, and every evaluated checkpoint is kept as `ckpt_<k>k.zip`.
- **Automatic rollback:** if two evaluations in a row catch less than a third of the best so far, the best model's
  weights and entropy coefficient are put back and training continues with the same replay buffer (at most 8
  times; `Rollback n/8` in the log, `eval/rollbacks` in TensorBoard).

## Environment design (`furuta_swingup_env.py`)

| Part | Choice | Why |
|---|---|---|
| Plant | `estimation.rhs` with breakaway, params of `twin_assets/model_params.json` (2026-11-20), 1 ms RK4 | the same model as the twin and the harness |
| Control period | Ts = 4 ms (`onboard_design.h`) | the policy runs in the same loop as the energy law it replaces |
| Action | a ∈ [-1, 1] → duty target 0.45 a, slew 100 /s, zero = standby | the firmware duty path (`sw_u_max`, ClosedLoopGhost) |
| Observation | the last 5 frames of [θ0, sin θ1, cos θ1, Δθ0/Ts, Δθ1/Ts] from the *sensors*, plus the last 5 actions (30 numbers) | the rig has no true velocity, and θ1 lags by ~10.5 ms; the history lets the network estimate the speeds and the lag |
| Sensors | encoder quantised to 1496 CPR; AS5600 quantised to 12 bit, **delayed by 7–15 ms**, noise 0–3 mrad | the lag measured on 2026-11-19 is the main sim-to-real gap |
| Randomisation | per episode: Ja ±15 %, Beq ±25 %, Coulomb/breakaway ±25–30 %, b1 ±30 %, Jp/h ±10 %, Rm ±10 %, Vs ±5 %, … | the policy can't overfit the nominal model |
| Start | 75 % hanging near rest (arm ±9°), 25 % random swing | from rest is the real case; the rest teach recovery |
| Episode | 3 s (750 ticks) | the energy law catches in ~1.4 s in the model and 0.8–1.2 s on the rig |
| Success | entering the catch window **and** the firmware LQR then holding for 1 s (`_lqr_holds`) | a catch that is too fast or too far out on the arm, which the LQR would drop, doesn't count |
| Failure | \|θ0\| > 80° ends the episode (SafeStop is at 100°) | margin to the travel limit |

### Reward (per 4 ms tick, weights in `REWARD`)

```
r =  0.5 · (1 + cos θ1)/2              height (1 upright)
   + 0.5 · max(0, 1 − |e|)             energy, e = E/(2G): −1 hanging, 0 upright at rest
   − 0.02 · height⁴ · (w1/10)²         don't fly through the top
   − 0.3 · θ0²  − 5 · (|θ0| − 45°)²₊   keep the arm in the middle; the rig went to 86–101° with the energy law
   − 0.01 · a² − 0.05 · (a − a_prev)²  effort and chatter
   − 0.05 · (i_rms − 1 A)²₊             current (sw_i_max)
terminal:  +50 + 1.0 · (ticks left)   caught and held by the LQR
           −100                        arm beyond 80°
           −10                         the LQR lost a catch (the episode continues)
```

The energy term is what makes learning fast. A height-only reward gives almost nothing until the pendulum is already
near the top, whereas the energy error improves with every pump. The success bonus is always worth at least as much as
staying near the top until the end, so the policy has no reason to put off the catch.

The main terms are never negative, so ending an episode early always loses reward. The first run (2026-11-21) used
a −|e| penalty instead: hanging then cost −0.5 per tick, crashing the arm in 0.18 s (−136) beat trying for 3 s
(−376), and after a good start (14/20 catches at 75k steps) the policy drifted towards that.
`test_crashing_the_arm_never_pays` guards against it.

## Known simplifications

- `_lqr_holds` gives the LQR the true state. On the rig the model observer (estLag 12 ms) does that job, so the catch
  test is slightly optimistic. If the rig drops catches that the sim keeps, give the LQR the delayed state there.
- The firmware runs the policy from the observer's state or from raw readings. This environment assumes **raw readings**
  (the observation above), so the deployed policy needs only the sensor history, not the observer.
- The policy uses model angle signs (`modelPendSign` is applied in the firmware before the controller, as for the LQR).

## Next steps

1. Train, then compare it with `--baseline energy` on the randomised plants: success rate, catch time and arm max.
2. Export the actor (2×256 → or retrain at 2×64 for the ESP32) to a generated header, the same way
   `onboard_rates.h` is made, and add it as a SwingUp option in `onboard.h`.
3. Replay on the rig behind the firmware limits, swing-up only.
