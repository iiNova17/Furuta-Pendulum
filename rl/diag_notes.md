# Diagnosis 2026-12-12: why the residual policy coasts mid-swing, and the 0.376 s vs 0.288 s gap (sim only)

Scripts: `diag_trace.py` (policy trace + lag/noise sweep), `diag_floor.py ARM RESID` (floor re-solved under the
policy's constraints; logs `diag_floor_*.log`, `diag_floor_*_*.json`), `diag_wsp.py` (weight edit, see below).

## 1. Policy trace (cand_u09s SAC, refitted plant, lag 12 ms, no noise, hanging start): catch 0.376 s, arm max 58 deg
- 0-36 ms: target +0.9 (clip by u_max, a ~ +0.95, base +0.14..+0.43).
- 40-170 ms: target ~ -0.1..+0.4 ("coast"). base is +0.30..+0.44 there and the policy actively cancels it (a = -0.2..-0.5).
  It is NOT tanh-saturated (|a| < 0.65). Pendulum turns back at 41 deg from hanging, arm drifts to +58 deg.
- 172-252 ms: target -0.9 (base -0.2..-0.45, a only -0.5..-0.9: base helps here, never blocks).
- 312-316 ms is the only tanh saturation. Over the whole run "a = -1 still cannot reach -0.9 because of base" never
  bound the policy's choice - but see 3: it binds the *floor's* phase 2.

## 2. Information limit? No (for this policy)
Catch time vs pendulum lag (no noise / noise 3 seeds): 0 ms 0.376 / 0.38-0.40; 4 ms 0.388; 8 ms 0.372; 10 ms 0.372;
12 ms 0.376; 14 ms 0.376 / 0.368-0.376. The policy is essentially open-loop through the swing; removing the lag gains nothing.

## 3. Floor re-solved under the policy's constraints (same DE budget, n = 3..5 segments, umax 0.9)
| arm limit | duty restricted to clip(base +- 0.9) | floor t_catch | arm max |
|---|---|---|---|
| 100 deg (control, = floor_results_03) | no | **0.288** (reproduced) | 91 deg |
| 80 deg (training env arm_limit -> episode ends) | no | 0.432 | 76 deg |
| 100 deg | yes | 0.380 | 72 deg |
| 80 deg | yes | 0.392 | 51 deg |
The 0.288 floor needs (a) a 91 deg arm excursion, which in the training env is an arm_out termination (-100) and
arm_wall penalties past 45 deg, and (b) -0.9 duty during 44-176 ms while the energy law outputs +0.3..+0.45, so even
a = -1 gives only about -0.5. Either constraint alone costs the open-loop floor >= 0.09 s. The policy (0.376) already
matches or beats the constrained floors (closed loop, more freedom than 5 segments). **The gap is a constraint artefact,
not an information or learning limit.**

## 4. Penalties / exploration
The zero du/u/current-penalty run (runs/20261212_021801, read only) evaluates 0.364-0.38 s at 150-250k steps: the
same plateau, consistent with 3. Entropy/exploration and action-history smoothing are not needed to explain the gap.

## Recommendation
To get towards 0.3 s: allow the floor's trajectory family, i.e. (1) residual range wide enough to override the energy
law (residual 1.8, or plain duty policy, or base scaled down during the first ~200 ms), and (2) arm_limit ~95-100 deg with
arm_wall starting later (safeTh0 on the rig must allow it too - check the rig's mechanical range first). With only one of
the two the floor stays >= 0.38 s, so both are needed. Without them 0.37 s is already the floor.

## 5. Weight-space edit of the 32x32 student (diag_wsp.py, diag_wsp2.py; logs diag_wsp.log, diag_wsp2.log)
Diagnose-then-lesion: train seeds 9000-9039, 28 hanging starts, h2 captured at ticks 10-42 (40-170 ms, the coast),
split at the median catch time (0.378 s). Direction = mean h2(fast) - mean h2(slow) on the 6 units with the largest
effect size (units 28,16,20,29,26,23; effect sizes only 0.27-0.50 sigma; W3.d = 0.06, i.e. the direction barely moves a:
the fast/slow split is driven by the plant draw, not by the policy's choice). Edit b2 += alpha*sigma*d.
Train mean catch: orig 0.3448; alpha -1 0.3611, -0.5 0.3449, +0.5 0.3470, +1 0.3647, +2 0.4554; random dir (-0.5) 0.3446.
Hold-out 200 plants (9100-9299), all 100 % caught:
| | mean | median | I peak (median) | worst arm |
|---|---|---|---|---|
| unedited | 0.3614 | 0.380 | 3.59 A | 62.9 deg |
| edit (alpha -0.5) | 0.3692 | 0.380 | 3.60 A | 64.8 deg |
| random control | 0.3656 | 0.378 | 3.58 A | 61.7 deg |
The edit does not beat the control or the original. Saved anyway as cand_u09s/residual_u09s_s32_wsp2.npz - do NOT use it.

Oracle upper bound (diag_wsp2.py): add a constant offset to a in the coast window, gated by time (more than any weight
edit could do). Train mean catch: offset 0 -> 0.3448; best (-0.3 over ticks 10-42 or 26-42) -> 0.3438 (-1 ms);
+0.3 -> 0.3567. The coast is locally optimal; there are ~1 ms to win there, so a spare-unit macro gated from the
observation was not attempted. Weight-space programming cannot close the gap, because the gap is not in the policy
(see 3).
