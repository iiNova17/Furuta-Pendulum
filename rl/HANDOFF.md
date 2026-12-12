# RL swing-up: state on 2026-11-24 (local, uncommitted)

## Done
- Env `rl/furuta_swingup_env.py` (identified model, 4 ms control, sensor lag/quantisation, domain randomisation);
  residual mode: duty = energy law + 0.15 * policy. Tests: `.venv-rl/Scripts/python rl/test_env.py` (10 pass).
- Training `rl/train_swingup.py` (SAC, catch-rate selection, automatic rollback on collapse, critic warm-up).
- Chosen model `rl/candidates/residual_125k.zip`, distilled to 64x64 `residual_125k_s64.npz`
  (sim 299/300 randomised plants vs energy law 223/300; stress tests in `rl/stress_results.csv`).
- Export `rl/export_policy.py` -> `firmware/include/onboard_policy.h` (g++ check passes, worst diff 5e-7).
- Firmware 1.15 (`swKind` 0 = energy law, 1 = RL) flashed on the rig (COM9). Furuta Lab entry
  "RL swing-up + PID balance (test)". Lab tests: 42 OK.
- Rig 2026-11-22 (`rl/rig_run.py`, PID balance): RL caught at 0.99 s and 0.96 s, arm ~41 deg, ~1.4 A;
  third RL run 3.69 s because the arm was physically blocked at +7.9 deg. Energy law same session: 4.24 s.
  No overruns; the policy adds ~350 us per step (1.0 ms mean).

## Open
1. Check what blocked the arm at +8 deg (at the rig).
2. Comparison series, ~5 energy + 5 RL, alternating:
   `.venv/Scripts/python rl/rig_run.py --port COM9 --center --go energy rl energy rl energy rl energy rl energy rl`
   (arm must be at centre when using --center; centering is lost on every reboot). Look at why the energy law took 4.24 s.
3. Optional: a 32x32 student (`rl/distill.py`) to cut the step time.
4. Pre-existing, not RL: pole-placement native replays fail (duty error 0.11-0.14) on committed 10d941f too.
5. The app's 2000-step bench button may time out now (rpc timeout 1.2 s); 300 steps works.
