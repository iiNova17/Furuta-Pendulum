"""What made the 0.25 s episodes fast?  Re-run the wide-range 0.9 policy on many randomised starts; record start arm angle, lag, supply and the plant
parameters with every episode, then rank-correlate with the catch time and trace the fastest."""
import json, math, numpy as np, pickle
from furuta_swingup_env import FurutaSwingUpEnv, env_kwargs_for, NOMINAL_PARAMS
from stable_baselines3 import SAC
P = 'runs/20261211_235416/best_model.zip'; m = SAC.load(P, device='cpu'); kw = env_kwargs_for(P)
keys = ['Rm', 'Kb', 'Ja', 'Jp', 'h', 'G', 'Beq', 'b1', 'tcp', 'tcn', 'tsp']
rows = []
for s in range(6000, 6400):
    e = FurutaSwingUpEnv(randomize=True, start='hanging', **kw); o, _ = e.reset(seed=s); a0 = math.degrees(e.x[0]); d = False
    rec = dict(seed=s, arm0=a0, lag=e.lag, Vs=e.Vs, **{k: e.p[k] / NOMINAL_PARAMS[k] for k in keys})
    while not d: o, r, te, tr, i = e.step(m.predict(o, deterministic=True)[0]); d = te or tr
    rec.update(t=(i['t_catch'] if i['success'] else np.nan), ok=bool(i['success']), ipk=i['i_peak'], armmax=math.degrees(i['arm_max'])); rows.append(rec)
pickle.dump(rows, open('lucky_025.pkl', 'wb'))
T = np.array([r['t'] for r in rows]); ok = ~np.isnan(T)
print('episodes', len(rows), 'caught', ok.sum(), 'median %.3f' % np.nanmedian(T), 'fastest', np.nanmin(T))
fast = sorted([r for r in rows if r['ok']], key=lambda r: r['t'])[:10]
print('10 fastest: seed  t    arm0   lag   Vs   Ja   Beq   tcp   Rm   Kb   Jp   ipk')
for r in fast: print('  %d  %.3f  %+6.1f  %.1f  %.1f  %.2f  %.2f  %.2f  %.2f  %.2f  %.2f  %.1f' % (r['seed'], r['t'], r['arm0'], 1000*r['lag'], r['Vs'], r['Ja'], r['Beq'], r['tcp'], r['Rm'], r['Kb'], r['Jp'], r['ipk']))
def rank(x): return np.argsort(np.argsort(x)).astype(float)
print('Spearman correlation with catch time (caught episodes):')
for k in ['arm0_abs', 'lag', 'Vs'] + keys:
    x = np.array([abs(r['arm0']) if k == 'arm0_abs' else r[k] for r in rows])[ok]; y = T[ok]
    c = np.corrcoef(rank(x), rank(y))[0, 1]; print('  %-8s %+.2f' % (k, c))
sel = ok & (np.abs([r['arm0'] for r in rows]) > 100)
print('arm start >100 deg: n=%d median %.3f best %.3f; arm start <20: median %.3f best %.3f' % (sel.sum(), np.nanmedian(T[sel]), np.nanmin(T[sel]), np.nanmedian(T[ok & (np.abs([r['arm0'] for r in rows]) < 20)]), np.nanmin(T[ok & (np.abs([r['arm0'] for r in rows]) < 20)])))
