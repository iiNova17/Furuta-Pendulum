# wspB: weight-space edit of the 32x32 swing-up student against duty chatter

Written before any edit (after the diagnosis in `wspB_diag.py`, seeds 8000-8029, realistic plant:
`FurutaSwingUpEnv(randomize=True, residual=.9, u_max=.9, i_soft=3., plant_fit=gap_refit.json, lag_range_s=(.010,.014), catch_stab=1)`).

## Objective
Duty chatter: mean |change of the duty target| per tick (`info['duty_step']`), 0.158 on the diagnosis seeds.
Chatter is what wrecked the LQR handover on the rig before, and it costs current.

## Diagnosis (before editing)
- Chatter comes from the network, not from the energy law: |d(0.9 a)| = 0.183 per tick vs |d base| = 0.023.
- Local Jacobian along trajectories: the action depends on its own history with negative gains
  da/da_{t-1..t-5} = -0.62, -0.62, -0.48, -0.26, -0.01 (median). As a recursion a_t = sum J_k a_{t-k} this is a
  lightly damped internal oscillator: dominant root |z| = 0.83 median (p90 0.91), at 75 deg/tick = 52 Hz.
- First-order attribution of each tick's da to input groups: the action-history inputs carry the largest share
  (0.31; th0 0.02, sin 0.05, cos 0.14, w0 0.14, w1 0.14, base 0.10).
- Hypothesis: the self-feedback through the action-history inputs (W1 columns 25-29) creates/amplifies the chatter.

## Edit
Scale the action-history input columns W1[:, 25:30] by (1 - s) (160 of 2113 weights, 7.6 %; one structured
direction), strength s swept 0.25 / 0.5 / 0.75 / 1.0 (1.0 = the loop is cut). Sweep scored on selection seeds
8100-8199 (100 plants); choose the largest s that meets the criteria there. No gradient, no search over individual weights.

## Held-out evaluation (200 plants, seeds 9100-9299, same plants for every variant)
Variants: unedited baseline; chosen edit; random-direction control = the same 160 weights changed by a random
direction with the same Frobenius norm as the edit (3 draws, seeds 1-3).
Reported: catch rate, median / mean catch time, chatter, median and p95 peak current, max arm angle.

## Success criterion (all on the hold-out)
1. chatter at least 30 % below baseline;
2. catch rate not worse than baseline by more than 1 pp (2 plants of 200);
3. median catch time not worse than baseline by more than 0.010 s;
4. median peak current not above baseline + 0.1 A;
5. specificity: the random controls (mean of 3) do NOT also give >= 30 % less chatter while meeting 2-4
   (otherwise the gain is just "any perturbation of these weights").
Extra check (not part of the criterion): 100 plants with heavier lag 14-18 ms, baseline vs edit.
If 1-5 hold -> save `cand_u09s/residual_u09s_s32_wspB.npz`. Otherwise report it as did-not-work.

## Results (added after the runs)
Selection seeds 8100-8199 (chatter / mean catch s / median peak A): s=0 0.178/0.370/3.61, s=.25 0.156/0.388/3.65,
s=.5 0.143/0.405/3.73, s=.75 0.139/0.415/3.82, s=1 0.147/0.431/4.14. Never -30 %; s=.5 kept as best trade-off.
Post-hoc (outside the plan, selection seeds only): averaging the speed weights over frames -10 % chatter; both edits
together -28 % but mean catch +0.115 s and +0.26 A. Not taken to the hold-out.
Phase probe: chatter is spread over the whole swing (0.14-0.20 in the coast at |duty| ~0.2-0.3, 0.2-0.3 on the final
approach), i.e. a distributed dithering habit, not one localisable circuit.

Hold-out 9100-9299 (200 plants): caught / median / mean catch / chatter / I median / I p95
- baseline        1.000 / 0.380 / 0.361 / 0.178 / 3.59 / 4.01
- edit s=0.5      1.000 / 0.376 / 0.407 / 0.142 / 3.65 / 4.12
- random ctrl 1-3 1.000, 0.995, 1.000 / 0.388, 0.388, 0.376 / 0.388, 0.428, 0.384 / 0.336, 0.416, 0.284 / 3.72, 4.10, 3.91

Verdict: did not work by the pre-registered criterion (chatter -20 %, needed -30 %; mean catch +0.046 s).
The direction is specific (same-norm random edits of the same weights double the chatter), so the mechanism is real but
accounts for only a fifth of the chatter. No npz saved.
