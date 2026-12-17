"""Weight-space programming on the 32x32 rig policy: edit the network's weights directly (no gradients, no retraining) and keep
what the refitted-plant simulation (PID holding, as on the rig) rewards.  .venv-rl/Scripts/python rl/wsp_edit.py
Stage 1: structured edits (output gain/bias, input scales for the speed/history/base columns).
Stage 2: greedy coordinate edits of the output layer and biases, one weight at a time.
Cost = mean over plants of (catch time if caught else 2 s) + 0.02 * mean peak current above 3.5 A; common plants (seeds) for every edit.
Validation: 200 held-out plants. Writes cand_u09s/residual_u09s_s32_wsp.npz and wsp_log.txt."""
import json, sys, time, numpy as np
from multiprocessing import Pool
from furuta_swingup_env import FurutaSwingUpEnv
SRC = 'cand_u09s/residual_u09s_s32.npz'; OUT = 'cand_u09s/residual_u09s_s32_wsp.npz'
TRAIN = list(range(9000, 9040)); HOLD = list(range(9100, 9300))
_env = None; _f = json.load(open('gap_refit.json'))

def act(P, o):
    h1 = np.maximum(P['W1'] @ o + P['b1'], 0); h2 = np.maximum(P['W2'] @ h1 + P['b2'], 0)
    return np.tanh(float(P['W3'].reshape(-1) @ h2 + P['b3']))

def episode(args):
    global _env
    P, seed = args
    if _env is None:
        _env = FurutaSwingUpEnv(randomize=True, residual=.9, u_max=.9, i_soft=3., plant_fit=_f, lag_range_s=(.010, .014), catch_stab=1)
    o, _ = _env.reset(seed=seed); d = False
    while not d:
        o, r, te, tr, i = _env.step(np.array([act(P, o.astype(np.float64))], np.float32)); d = te or tr
    return bool(i['success']), (i['t_catch'] if i['success'] else np.nan), i['i_peak'], np.degrees(i['arm_max'])

def evaluate(pool, P, seeds):
    R = pool.map(episode, [(P, s) for s in seeds], chunksize=2)
    ok = np.array([r[0] for r in R]); tc = np.array([r[1] for r in R]); ip = np.array([r[2] for r in R]); arm = np.array([r[3] for r in R])
    cost = float(np.mean(np.where(ok, tc, 2.0)) + .02 * np.mean(np.maximum(ip - 3.5, 0)))
    return cost, dict(caught=float(ok.mean()), med=float(np.nanmedian(tc)) if ok.any() else np.nan, mean=float(np.nanmean(tc)) if ok.any() else np.nan,
                      ipeak=float(np.median(ip)), armw=float(arm.max()))

def copyP(P): return {k: v.copy() for k, v in P.items()}

if __name__ == '__main__':
    d = np.load(SRC); P0 = {k: d[k].astype(np.float64) for k in ('W1', 'b1', 'W2', 'b2', 'W3', 'b3')}
    P0['W3'] = P0['W3'].reshape(-1); P0['b3'] = np.array(float(np.asarray(P0['b3']).reshape(-1)[0]))
    log = open('wsp_log.txt', 'w'); 
    def say(*a):
        s = ' '.join(str(x) for x in a); print(s, flush=True); log.write(s + '\n'); log.flush()
    with Pool(4) as pool:
        t0 = time.time(); best_c, best_m = evaluate(pool, P0, TRAIN); P = P0; say(f'baseline train cost {best_c:.4f}', best_m)
        edits = []
        def try_edit(name, Pn):
            global best_c
            c, m = evaluate(pool, Pn, TRAIN)
            keep = c < best_c - 1e-4
            say(f'{"KEEP" if keep else "    "} {name:34s} cost {c:.4f} caught {m["caught"]:.2f} med {m["med"]:.3f} I {m["ipeak"]:.2f}  ({time.time()-t0:.0f}s)')
            return keep, c, m
        # ---- stage 1: structured edits
        for name, fn in [
            ('output gain x0.8', lambda Q: Q.__setitem__('W3', Q['W3'] * .8)), ('output gain x1.2', lambda Q: Q.__setitem__('W3', Q['W3'] * 1.2)),
            ('output gain x1.5', lambda Q: Q.__setitem__('W3', Q['W3'] * 1.5)),
            ('b3 -0.1', lambda Q: Q.__setitem__('b3', Q['b3'] - .1)), ('b3 +0.1', lambda Q: Q.__setitem__('b3', Q['b3'] + .1)),
            ('w0/w1 input columns x0.85', lambda Q: Q['W1'].__setitem__((slice(None), [3, 4, 8, 9, 13, 14, 18, 19, 23, 24]), Q['W1'][:, [3, 4, 8, 9, 13, 14, 18, 19, 23, 24]] * .85)),
            ('w0/w1 input columns x1.15', lambda Q: Q['W1'].__setitem__((slice(None), [3, 4, 8, 9, 13, 14, 18, 19, 23, 24]), Q['W1'][:, [3, 4, 8, 9, 13, 14, 18, 19, 23, 24]] * 1.15)),
            ('action-history columns x0.8', lambda Q: Q['W1'].__setitem__((slice(None), slice(25, 30)), Q['W1'][:, 25:30] * .8)),
            ('action-history columns x1.2', lambda Q: Q['W1'].__setitem__((slice(None), slice(25, 30)), Q['W1'][:, 25:30] * 1.2)),
            ('base input column x0.8', lambda Q: Q['W1'].__setitem__((slice(None), 30), Q['W1'][:, 30] * .8)),
            ('base input column x1.2', lambda Q: Q['W1'].__setitem__((slice(None), 30), Q['W1'][:, 30] * 1.2))]:
            Q = copyP(P); fn(Q); keep, c, m = try_edit(name, Q)
            if keep: P, best_c, best_m = Q, c, m; edits.append(name)
        # ---- stage 2: greedy coordinate edits (two passes, step 0.1 then 0.05)
        for step in (.10, .05):
            for layer, size in (('W3', 32), ('b2', 32), ('b1', 32)):
                for j in range(size):
                    for sgn in (1, -1):
                        Q = copyP(P); sc = max(abs(Q[layer][j]), .05)
                        Q[layer][j] = Q[layer][j] + sgn * step * (sc if layer == 'W3' else 1.0) * (1.0 if layer == 'W3' else .5)
                        c, m = evaluate(pool, Q, TRAIN)
                        if c < best_c - 1e-4:
                            P, best_c, best_m = Q, c, m; edits.append(f'{layer}[{j}] {sgn*step:+.2f}')
                            say(f'KEEP {layer}[{j}] {sgn*step:+.2f} cost {c:.4f} caught {m["caught"]:.2f} med {m["med"]:.3f} I {m["ipeak"]:.2f} ({time.time()-t0:.0f}s)'); break
        np.savez(OUT, **{k: (v if v.ndim else v.reshape(1)) for k, v in P.items()}); json.dump(edits, open('wsp_edits.json', 'w'))
        say('edits kept:', len(edits))
        # ---- hold-out validation
        for nm, Q in (('original', P0), ('edited', P)):
            c, m = evaluate(pool, Q, HOLD); say(f'HOLD-OUT 200 plants {nm:9s} cost {c:.4f}', {k: round(v, 3) for k, v in m.items()})
