"""Diagnose-then-lesion weight-space edit of the 32x32 student (sim only).
  ../.venv-rl/Scripts/python diag_wsp.py
1. Train seeds 9000-9039 (wsp_edit.py env: randomised refitted plant, PID holds): roll out the student, keep the episodes that
   start hanging, capture h1/h2 in the mid-swing window 40-170 ms (where the policy coasts), split fast vs slow/failed catches.
2. Direction d = mean h2(fast) - mean h2(slow) (unit norm), restricted to the K units with the largest |d|.
3. Edit b2 += alpha * sigma * d_K (steer toward 'fast'), alpha swept; random-direction control on the same K units, same norm.
4. Pick alpha on the train seeds, verdict on hold-out seeds 9100-9299 vs unedited and vs the random control.
Writes cand_u09s/residual_u09s_s32_wsp2.npz (best edit) and diag_wsp.json."""
import json, math, time, numpy as np
from multiprocessing import Pool
import wsp_edit as W
from furuta_swingup_env import FurutaSwingUpEnv

K = 6


def load():
    d = np.load(W.SRC); P = {k: d[k].astype(np.float64) for k in ('W1', 'b1', 'W2', 'b2', 'W3', 'b3')}
    P['W3'] = P['W3'].reshape(-1); P['b3'] = np.array(float(np.asarray(P['b3']).reshape(-1)[0])); return P


def capture(P, seed):
    env = FurutaSwingUpEnv(randomize=True, residual=.9, u_max=.9, i_soft=3., plant_fit=W._f, lag_range_s=(.010, .014), catch_stab=1)
    o, _ = env.reset(seed=seed); hanging = abs(abs(env.x[1]) - math.pi) < .2 and abs(env.x[3]) < .5
    H1, H2, A = [], [], []; d = False; k = 0
    while not d:
        x = o.astype(np.float64); h1 = np.maximum(P['W1'] @ x + P['b1'], 0); h2 = np.maximum(P['W2'] @ h1 + P['b2'], 0)
        a = np.tanh(float(P['W3'] @ h2 + P['b3']))
        if 10 <= k <= 42: H1.append(h1); H2.append(h2); A.append(a)
        o, r, te, tr, i = env.step(np.array([a], np.float32)); d = te or tr; k += 1
    return hanging, bool(i['success']), (i['t_catch'] if i['success'] else np.nan), np.array(H1), np.array(H2), np.array(A)


def cap_job(args): return capture(*args)


def summ(m): return {k: round(v, 4) for k, v in m.items()}


if __name__ == '__main__':
    P0 = load(); log = {}; t0 = time.time()
    with Pool(2) as pool:
        caps = pool.map(cap_job, [(P0, s) for s in W.TRAIN])
        hang = [c for c in caps if c[0]]
        tc = np.array([c[2] if c[1] else 9. for c in hang]); med = np.median(tc)
        fast = [c for c, t in zip(hang, tc) if t <= med]; slow = [c for c, t in zip(hang, tc) if t > med]
        mf = np.concatenate([c[4] for c in fast]).mean(0); ms = np.concatenate([c[4] for c in slow]).mean(0)
        allh2 = np.concatenate([c[4] for c in hang]); sig = allh2.std(0) + 1e-6
        d = (mf - ms); dn = d / sig                                  # effect size per unit
        units = np.argsort(-np.abs(dn))[:K]
        dK = np.zeros(32); dK[units] = d[units]; dK /= np.linalg.norm(dK)
        scale = float(np.linalg.norm(sig[units]))                     # typical activation spread on those units
        log['n_hang'] = len(hang); log['median_tc_train_hang'] = float(med)
        log['units'] = units.tolist(); log['effect_size'] = dn[units].round(2).tolist()
        log['W3_on_units'] = P0['W3'][units].round(3).tolist(); log['dK'] = dK[units].round(3).tolist()
        log['a_fast_mean'] = float(np.concatenate([c[5] for c in fast]).mean()); log['a_slow_mean'] = float(np.concatenate([c[5] for c in slow]).mean())
        log['W3.dK'] = float(P0['W3'] @ dK)
        print(json.dumps(log), flush=True)
        rng = np.random.default_rng(0); rK = np.zeros(32); rK[units] = rng.normal(size=K); rK /= np.linalg.norm(rK)

        def edited(vec, alpha):
            Q = W.copyP(P0); Q['b2'] = Q['b2'] + alpha * scale * vec; return Q
        c0, m0 = W.evaluate(pool, P0, W.TRAIN); print('train orig', round(c0, 4), summ(m0), f'{time.time()-t0:.0f}s', flush=True)
        sweep = []
        for alpha in (-1., -.5, .5, 1., 2.):
            c, m = W.evaluate(pool, edited(dK, alpha), W.TRAIN); sweep.append((c, alpha))
            print(f'train dir alpha {alpha:+.1f}', round(c, 4), summ(m), f'{time.time()-t0:.0f}s', flush=True)
        cb, ab = min(sweep)
        cr, mr = W.evaluate(pool, edited(rK, ab), W.TRAIN); print(f'train RANDOM alpha {ab:+.1f}', round(cr, 4), summ(mr), flush=True)
        log['train'] = dict(orig=c0, sweep=sweep, random=cr)
        hold = {}
        for nm, Q in (('orig', P0), ('edit', edited(dK, ab)), ('random', edited(rK, ab))):
            c, m = W.evaluate(pool, Q, W.HOLD); hold[nm] = dict(cost=c, **m)
            print(f'HOLD {nm:6s} cost {c:.4f}', summ(m), f'{time.time()-t0:.0f}s', flush=True)
        log['hold'] = hold; log['alpha'] = ab
        Q = edited(dK, ab); np.savez('cand_u09s/residual_u09s_s32_wsp2.npz', **{k: (v if v.ndim else v.reshape(1)) for k, v in Q.items()})
        json.dump(log, open('diag_wsp.json', 'w'), indent=1, default=float)
