# Time-optimal swing-up floor (sim only)

Method: open-loop duty, piecewise constant per 4 ms tick, 3/4/5 segments with free levels (|d| <= ceiling) and durations; differential evolution (pop 10x params, 45 gens) + 2x Nelder-Mead polish, 3 restarts per segment count = 9 independent runs per cell. Catch = |th1|<0.349 and |w1|<8 AND env._lqr_holds() true; |arm| <= 100 deg throughout. Every optimum re-run through env._advance (slew 100/s) and env._lqr_holds. Pendulum lag/sensors ignored; the 1 ms reversal standby is not modelled (the env's _advance does not have it). Start: hanging at rest. Script: floor_swingup.py (+ floor_table.py), raw: floor_results_03.json, floor_results_12.json.

| plant | arm0 [deg] | duty ceiling | catch time [s] | arm reversals (duty sign changes) | arm max [deg] | LQR holds | restarts |
|---|---|---|---|---|---|---|---|
| refit | -90 | 0.45 | 0.744 | 3 | 99.8 | True | 9 |
| refit | -90 | 0.6 | 0.496 | 2 | 90.0 | True | 9 |
| refit | -90 | 0.75 | 0.444 | 2 | 97.6 | True | 9 |
| refit | -90 | 0.9 | 0.416 | 3 | 98.9 | True | 9 |
| refit | 0 | 0.45 | 0.696 | 3 | 99.6 | True | 9 |
| refit | 0 | 0.6 | 0.608 | 3 | 92.9 | True | 9 |
| refit | 0 | 0.75 | 0.420 | 2 | 57.5 | True | 9 |
| refit | 0 | 0.9 | 0.288 | 3 | 91.0 | True | 9 |
| refit | 90 | 0.45 | 0.756 | 3 | 96.9 | True | 9 |
| refit | 90 | 0.6 | 0.488 | 2 | 90.0 | True | 9 |
| refit | 90 | 0.75 | 0.436 | 2 | 99.0 | True | 9 |
| refit | 90 | 0.9 | 0.428 | 2 | 90.0 | True | 9 |
| nominal | 0 | 0.45 | 0.596 | 2 | 97.3 | True | 9 |
| nominal | 0 | 0.6 | 0.416 | 2 | 53.4 | True | 9 |
| nominal | 0 | 0.75 | 0.280 | 2 | 96.1 | True | 9 |
| nominal | 0 | 0.9 | 0.184 | 2 | 96.8 | True | 9 |

Caveats: the optimum is not provably global. Times are not monotone in the ceiling in places (refit arm 0: 0.6 -> 0.608 s vs 0.75 -> 0.420 s), which cannot be true of a real optimum, so the 0.6 cell (and probably 0.45) are upper bounds; the 0.9 / 0.75 cells are probably within ~0.02-0.05 s of the optimum. Several optima sit on the 100 deg arm limit (arm-limit-bound).
