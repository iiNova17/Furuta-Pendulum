import sys
from bangbang_ctrl import *
from stable_baselines3 import SAC
seeds = list(range(7000, 7100)); out = {}
def rl(zip_, kw, u):
    m = SAC.load(zip_, device='cpu')
    env = FurutaSwingUpEnv(randomize=True, plant_fit=FIT, lag_range_s=(0.010, 0.014), start='hanging', **kw)
    res = []
    for s in seeds:
        o, _ = env.reset(seed=s); done = False
        while not done:
            a, _ = m.predict(o, deterministic=True); o, r, te, tr, info = env.step(a); done = te or tr
        res.append((bool(info.get('success')), info['t_catch'], math.degrees(info['arm_max']), info['i_peak']))
    return res
for u in (0.45, 0.75):
    P = json.load(open(f'bangbang_best_{u}.json'))[0][1]
    out[f'bangbang u={u}'] = dict(P=P, **summarize(run(u, seeds, P)))
out['RL refit u=0.45'] = summarize(rl('cand_refit/residual_refit.zip', dict(residual=.4, u_max=.45), .45))
out['RL u09s u=0.9'] = summarize(rl('cand_u09s/residual_u09s.zip', dict(residual=.9, u_max=.9, i_soft=3.), .9))
# bang-bang at 0.9 as well, with params tuned at 0.75
out['bangbang(u0.75 params) u=0.9'] = summarize(run(0.9, seeds, json.load(open('bangbang_best_0.75.json'))[0][1]))
# RL refit applied at 0.75? not trained for it; skip
for k, v in out.items(): print(k, v)
json.dump(out, open('bangbang_eval.json', 'w'), indent=1)
