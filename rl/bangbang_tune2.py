# 0.45 retune with a shaped score (max pendulum height reached) because the catch rate was 0 everywhere
from bangbang_ctrl import *
import bangbang_ctrl as B
u=0.45; rng=np.random.default_rng(5)
def run_h(seeds,P):
    env=make_env(u); hs=[]; ok=0
    for s in seeds:
        env.reset(seed=int(s)); st={}; done=False; h=-1
        while not done:
            _,_,te,tr,info=env.step([policy(env,P,st)]); done=te or tr
            h=max(h,math.cos(env.x[1]))
        hs.append(h); ok+=bool(info.get('success'))
    return ok/len(seeds)+0.3*np.mean(hs)
res=[]
for i in range(250):
    P=dict(tk=rng.uniform(0,.5),thl=rng.uniform(.3,1.2),wdb=rng.uniform(0,3.),ecut=rng.uniform(-.8,.3),sgn=1)
    res.append((run_h(range(1000,1025),P),P))
res.sort(key=lambda c:-c[0]); top=res[:6]
fin=sorted([(score(run(u,range(2000,2100),P)),P) for _,P in top],key=lambda c:-c[0])
json.dump(fin,open('bangbang_best_0.45.json','w'),indent=1); print(fin[0], res[0][0])
