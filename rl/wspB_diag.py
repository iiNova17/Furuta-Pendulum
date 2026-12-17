"""wspB diagnosis: run the 32x32 student on diagnosis seeds (8000+), record obs, hidden activations, action, duty.
Probes: chatter (|da|, |dduty|), sign alternation of da (period-2 oscillation), the local gain of the action on each input
group (Jacobian along the trajectory), and which hidden units carry the tick-to-tick action flips.
.venv-rl/Scripts/python wspB_diag.py"""
import json, sys, numpy as np
from multiprocessing import Pool
from furuta_swingup_env import FurutaSwingUpEnv
SRC = 'cand_u09s/residual_u09s_s32.npz'
_env = None; _f = json.load(open('gap_refit.json'))

def load(path=SRC):
    d = np.load(path); P = {k: d[k].astype(np.float64) for k in ('W1', 'b1', 'W2', 'b2', 'W3', 'b3')}
    P['W3'] = P['W3'].reshape(-1); P['b3'] = float(np.asarray(P['b3']).reshape(-1)[0]); return P

def fwd(P, o):
    z1 = P['W1'] @ o + P['b1']; h1 = np.maximum(z1, 0); z2 = P['W2'] @ h1 + P['b2']; h2 = np.maximum(z2, 0)
    pre = float(P['W3'] @ h2 + P['b3']); return np.tanh(pre), h1, h2, pre

def jac(P, o, h1, h2, a):
    """d a / d o (exact, piecewise linear net + tanh)."""
    D1 = (h1 > 0).astype(float); D2 = (h2 > 0).astype(float)
    g = (1 - a * a) * (P['W3'] * D2) @ P['W2']            # d pre / d h1 times tanh'
    return (g * D1) @ P['W1']

def rollout(args):
    global _env
    P, seed = args
    if _env is None:
        _env = FurutaSwingUpEnv(randomize=True, residual=.9, u_max=.9, i_soft=3., plant_fit=_f, lag_range_s=(.010, .014), catch_stab=1, record=True)
    o, _ = _env.reset(seed=seed); d = False; rec = []
    while not d:
        o64 = o.astype(np.float64); a, h1, h2, pre = fwd(P, o64); J = jac(P, o64, h1, h2, a)
        base = float(o64[30]) * .9
        o, r, te, tr, i = _env.step(np.array([a], np.float32)); d = te or tr
        rec.append(dict(o=o64, a=a, h1=h1, h2=h2, J=J, base=base, duty=_env.target_prev, x=list(_env.x)))
    return dict(ok=bool(i['success']), tc=i['t_catch'], ip=i['i_peak'], ds=i['duty_step'], rec=rec)

if __name__ == '__main__':
    P = load(); seeds = list(range(8000, 8030))
    with Pool(2) as pool: R = pool.map(rollout, [(P, s) for s in seeds])
    ok = np.array([r['ok'] for r in R]); print('caught', ok.mean(), 'med tc', np.nanmedian([r['tc'] or np.nan for r in R]),
                                                 'duty_step', np.mean([r['ds'] for r in R]))
    A = []; Jall = []; H2 = []; dA = []; alt = []; dbase = []; dduty = []
    for r in R:
        a = np.array([q['a'] for q in r['rec']]); b = np.array([q['base'] for q in r['rec']]); du = np.array([q['duty'] for q in r['rec']])
        if len(a) < 10: continue
        da = np.diff(a); dA.append(np.mean(np.abs(da)) * .9); dbase.append(np.mean(np.abs(np.diff(b)))); dduty.append(np.mean(np.abs(np.diff(du))))
        if len(a) < 10: continue                      # 'mixed' starts that begin inside the catch window
        alt.append(np.mean(da[1:] * da[:-1] < 0))
        Jall += [q['J'] for q in r['rec']]; H2 += [q['h2'] for q in r['rec']]
    print(f'|d(0.9a)| {np.mean(dA):.3f}  |d base| {np.mean(dbase):.3f}  |d duty| {np.mean(dduty):.3f}  sign-alternation of da {np.mean(alt):.2f}')
    J = np.array(Jall)
    groups = {'th0': [0, 5, 10, 15, 20], 'sin1': [1, 6, 11, 16, 21], 'cos1': [2, 7, 12, 17, 22], 'w0': [3, 8, 13, 18, 23], 'w1': [4, 9, 14, 19, 24]}
    for k, ix in groups.items(): print(f'J {k:5s} by frame (old..new):', np.round(np.median(J[:, ix], 0), 2))
    print('J action hist (a_t-5..a_t-1):', np.round(np.median(J[:, 25:30], 0), 3), ' J base', round(float(np.median(J[:, 30])), 3))
    # the policy's own loop through its action history: a_t = sum_k J_k a_{t-k} (+ everything else). Per-tick roots.
    rad = []; ang = []
    for j in J[:, 25:30]:
        r = np.roots([1] + list(-j[::-1])); k = np.argmax(np.abs(r)); rad.append(abs(r[k])); ang.append(abs(np.degrees(np.angle(r[k]))))
    rad = np.array(rad); ang = np.array(ang)
    print(f'action-history loop: dominant root |z| median {np.median(rad):.2f}, p90 {np.percentile(rad, 90):.2f}, share |z|>0.9 {np.mean(rad > .9):.2f};'
          f' angle median {np.median(ang):.0f} deg/tick (= {np.median(ang) / 360 * 250:.0f} Hz)')
    # first-order attribution of each tick's action change to input groups: da_t ~ J_t . (o_t - o_{t-1})
    G = dict(groups, ahist=list(range(25, 30)), base=[30]); att = {k: [] for k in G}; tot = []
    for r in R:
        if len(r['rec']) < 10: continue
        for q0, q1 in zip(r['rec'][:-1], r['rec'][1:]):
            do = q1['o'] - q0['o']; Jm = .5 * (q0['J'] + q1['J'])
            for k, ix in G.items(): att[k].append(Jm[ix] @ do[ix])
            tot.append(q1['a'] - q0['a'])
    tot = np.array(tot); print('attribution of da (share of sum da*part / sum da^2):',
                               {k: round(float(np.sum(np.array(v) * tot) / np.sum(tot ** 2)), 3) for k, v in att.items()},
                               ' mean|part|:', {k: round(float(np.mean(np.abs(v))), 3) for k, v in att.items()})
    # noise gain: output std from per-input observation noise. Speeds are finite differences of quantised/noisy readings
    # (w1 noise: sqrt(2)*~1.5e-3 rad/4ms/30 ~ 0.018 per frame, adjacent frames anti-correlated)
    # Which hidden-2 units carry the tick-to-tick flips: correlation of W3_j*dh2_j with d pre
    dpre_parts = [];
    for r in R:
        h2 = np.array([q['h2'] for q in r['rec']]); dpre_parts.append(np.diff(h2, axis=0) * P['W3'])
    Dp = np.vstack(dpre_parts); tot = Dp.sum(1)
    share = np.mean(np.abs(Dp), 0); contrib = (Dp * tot[:, None]).sum(0) / (tot ** 2).sum()
    order = np.argsort(-contrib)
    print('h2 units by share of d(pre) variance:', [(int(j), round(float(contrib[j]), 3)) for j in order[:10]])
    act_frac = (np.array(H2) > 0).mean(0); print('h2 active fraction:', np.round(act_frac, 2))
