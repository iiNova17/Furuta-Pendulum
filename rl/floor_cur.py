"""Time-optimal open-loop floor WITH a current cap: same search as floor_swingup.py but a sequence whose peak 4 ms rms current exceeds the cap pays
time + 2 s/A beyond it.   .venv-rl/Scripts/python floor_cur.py <cap_A> [umax]    -> floor_cur_<cap>.json"""
import json, math, sys, numpy as np
import floor_swingup as F
from furuta_swingup_env import rk4, wrap
CAP = float(sys.argv[1]); UMAX = float(sys.argv[2]) if len(sys.argv) > 2 else .9

def simulate(env, par, n, umax, x0, check=True, trace=None):
    lev, ends = F.schedule(par, n, umax)
    x = list(x0); d = 0.; k = 0; best = 9.; amax = abs(x[0]); rhs = env.rhs; inwin = False; ipk = 0.
    for tick in range(F.H_TICKS):
        while k < n - 1 and tick >= ends[k]: k += 1
        tgt = lev[k]; i2 = 0.
        for _ in range(F.NSUB):
            d += min(max(tgt - d, -F.SLEW), F.SLEW)
            x, cur = rk4(rhs, x, d, .001); i2 += cur * cur
        ipk = max(ipk, math.sqrt(i2 / F.NSUB))
        amax = max(amax, abs(x[0]))
        if abs(x[0]) > F.ARM: return None, 3. + (amax - F.ARM), amax, 0
        t1 = wrap(x[1]); m = max(abs(t1) / F.CTH, abs(x[3]) / F.CW); best = min(best, m)
        w = m < 1.
        if w and not inwin and check:
            F.set_state(env, x, d)
            if env._lqr_holds(): return (tick + 1) * F.TS + 2.0 * max(0., ipk - CAP), 0., amax, ipk
        inwin = w
    return None, best, amax, 0

F.simulate = simulate
if __name__ == '__main__':
    fit = F.FIT; env = F.make_env(fit); x0 = [0., math.pi, 0., 0.]
    (f, p, n), runs = F.solve(env, UMAX, x0, ns=(3, 4, 5), restarts=2)
    lev, ends = F.schedule(p, n, UMAX)
    t, _, amax, ipk = simulate(env, p, n, UMAX, x0)
    rec = dict(cap=CAP, umax=UMAX, cost=f, t_with_penalty=t, ipeak=ipk, arm_max_deg=math.degrees(amax), n=n, par=list(map(float, p)))
    print(json.dumps(rec)); json.dump(rec, open(f'floor_cur_{CAP}.json', 'w'))
