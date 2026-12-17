import sys
from bangbang_ctrl import *
u = float(sys.argv[1]); rng = np.random.default_rng(int(u*100))
def draw():
    return dict(tk=rng.uniform(0, .3), thl=rng.uniform(.4, 1.3), wdb=rng.uniform(0, 2.), ecut=rng.uniform(-.6, .1), sgn=1)
tune = list(range(1000, 1040)); cand = []
for i in range(300):
    P = draw(); cand.append((score(run(u, tune, P)), P))
cand.sort(key=lambda c: -c[0])
# local refinement around the best
best = cand[:8]
for it in range(150):
    base = best[rng.integers(0, 3)][1]
    P = dict(base); k = rng.choice(['tk', 'thl', 'wdb', 'ecut']); P[k] = base[k] + rng.normal(0, {'tk': .05, 'thl': .1, 'wdb': .3, 'ecut': .1}[k])
    P['tk'] = max(0, P['tk']); P['wdb'] = max(0, P['wdb'])
    best.append((score(run(u, tune, P)), P)); best.sort(key=lambda c: -c[0]); best = best[:8]
# re-rank on fresh 100 tuning plants
fin = sorted([(score(run(u, list(range(2000, 2100)), P)), P) for _, P in best], key=lambda c: -c[0])
json.dump([(s, P) for s, P in fin], open(f'bangbang_best_{u}.json', 'w'), indent=1)
print(u, fin[0])
