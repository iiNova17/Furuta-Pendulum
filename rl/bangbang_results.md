# Bang-bang swing-up baseline vs RL (sim, 100 plants, seeds 7000-7099, gap_refit plant, lag 10-14 ms, hanging start, 3 s episodes)
Controller (bangbang_ctrl.py): duty = +u_max for tk s, then duty = u_max*sign(measured w1) (hold last sign inside deadband wdb),
arm turn-around (full reverse when |th0|>thl and still moving outward), duty 0 once pendulum energy e>ecut, then firmware catch handoff.
Only lagged/quantised readings used. Tuned by random search + local refinement (bangbang_tune.py / _tune2.py), tuning seeds 1000-1039, ranking seeds 2000-2099.

| controller | ceiling | caught | median t | worst t | arm max | i_peak |
|---|---|---|---|---|---|---|
| bang-bang | 0.45 | 0% | - | - | 82 deg (arm_out, ends at 80) | 3.5 A |
| RL residual_refit | 0.45 | 100% | 0.73 s | 1.50 s | 65 deg | 2.3 A |
| bang-bang | 0.75 | 58% | 0.46 s | 2.86 s | 80 deg | 5.4 A |
| bang-bang (0.75 params) | 0.90 | 47% | 1.32 s | 2.98 s | 81 deg | 6.6 A |
| RL residual_u09s | 0.90 | 100% | 0.38 s | 0.72 s | 62 deg | 4.5 A |

Caveats: 0.45 search found no catches at all (best shaped score: pendulum never gets near the top within the 80 deg arm limit), so a
smarter hand design (e.g. energy-law-based) might do better; this simple bang-bang family does not. Bang-bang tuned only at 0.75, not retuned at 0.9.
Files: bangbang_ctrl.py, bangbang_tune.py, bangbang_tune2.py, bangbang_eval.py, bangbang_eval.json, bangbang_best_*.json.
