"""Time-optimal open-loop swing-up floor (sim only). Piecewise-constant duty (per 4 ms tick), N segments with free
levels and durations, differential evolution + Nelder-Mead polish, verified through env._advance and env._lqr_holds.
  ../.venv-rl/Scripts/python floor_swingup.py [--quick]"""
import sys, json, math, time
import numpy as np
from scipy.optimize import differential_evolution, minimize
from furuta_swingup_env import FurutaSwingUpEnv, rk4, wrap, DESIGN

FIT = json.load(open('gap_refit.json'))
CTH, CW = DESIGN['catchTh1'], DESIGN['catchW1']; ARM = math.radians(100)
TS = DESIGN['Ts']; NSUB = int(round(TS / .001)); H_TICKS = 300; SLEW = .1   # duty change per 1 ms step


def make_env(fit):
    env = FurutaSwingUpEnv(randomize=False, plant_fit=fit, arm_start=0.)
    env.reset(seed=0); return env


def set_state(env, x, d):
    env.x = list(x); env.duty = d; env.x_hist = [list(x)] * env.x_hist_len


def schedule(par, n, umax):
    lev = np.clip(par[:n], -1, 1) * umax
    ends = np.cumsum(np.round(np.maximum(par[n:2 * n - 1], 0))).astype(int)
    return lev, ends


def simulate(env, par, n, umax, x0, check=True, trace=None):
    """returns (t_catch or None, miss metric, arm_max, duty reversals)."""
    lev, ends = schedule(par, n, umax)
    x = list(x0); d = 0.; k = 0; best = 9.; amax = abs(x[0]); rhs = env.rhs; inwin = False
    for tick in range(H_TICKS):
        while k < n - 1 and tick >= ends[k]: k += 1
        tgt = lev[k]
        for _ in range(NSUB):
            d += min(max(tgt - d, -SLEW), SLEW)
            x, _ = rk4(rhs, x, d, .001)
        if trace is not None: trace.append((tick + 1, x[0], x[1], d))
        amax = max(amax, abs(x[0]))
        if abs(x[0]) > ARM: return None, 3. + (amax - ARM), amax, 0
        t1 = wrap(x[1]); m = max(abs(t1) / CTH, abs(x[3]) / CW); best = min(best, m)
        w = m < 1.
        if w and not inwin and check:
            set_state(env, x, d)
            if env._lqr_holds(): return (tick + 1) * TS, 0., amax, 0
        inwin = w
    return None, best, amax, 0


def cost(par, env, n, umax, x0):
    t, m, _, _ = simulate(env, par, n, umax, x0)
    return t if t is not None else H_TICKS * TS + .5 * m


def reversals(lev, ends, tmax):
    s = [np.sign(l) for l, e in zip(lev, [0] + list(ends)) if True]
    segs = [(l, (ends[i - 1] if i else 0)) for i, l in enumerate(lev)]
    segs = [l for l, st in segs if st * TS < tmax]
    sg = [np.sign(l) for l in segs if abs(l) > 1e-3]
    return sum(1 for a, b in zip(sg, sg[1:]) if a != b)


def solve(env, umax, x0, ns=(3, 4, 5, 6), restarts=3, quick=False, log=print):
    best = (1e9, None, None); runs = 0
    for n in ns:
        for r in range(restarts):
            bounds = [(-1, 1)] * n + [(0, 90)] * (n - 1)
            res = differential_evolution(cost, bounds, args=(env, n, umax, x0), seed=1000 * n + r, popsize=10 if not quick else 8,
                                         maxiter=45 if not quick else 25, tol=0, polish=False, mutation=(.5, 1.), recombination=.8, init='sobol')
            p = res.x.copy(); f = res.fun
            for _ in range(2):
                q = minimize(cost, p, args=(env, n, umax, x0), method='Nelder-Mead', options=dict(xatol=.05, fatol=1e-4, maxiter=400)).x
                fq = cost(q, env, n, umax, x0)
                if fq <= f: p, f = q, fq
            runs += 1; log(f'   n={n} restart {r}: {f:.3f} s')
            if f < best[0]: best = (f, p, n)
    return best, runs


def verify(fit, umax, x0, par, n):
    """re-run through the env's own _advance path tick by tick, then _lqr_holds at the catch."""
    env = make_env(fit); set_state(env, x0, 0.); env.th1_buf = [x0[1]] * env.lag_buf_len
    lev, ends = schedule(par, n, umax); k = 0; amax = abs(x0[0]); inwin = False; hist = []
    for tick in range(H_TICKS):
        while k < n - 1 and tick >= ends[k]: k += 1
        env._advance(lev[k]); x = env.x; amax = max(amax, abs(x[0])); hist.append(lev[k])
        if abs(x[0]) > ARM: return dict(ok=False, why='arm')
        w = abs(wrap(x[1])) < CTH and abs(x[3]) < CW
        if w and not inwin:
            if env._lqr_holds():
                lv = [h for h in hist if abs(h) > 1e-3]; sg = [np.sign(h) for h in lv]
                rev = sum(1 for a, b in zip(sg, sg[1:]) if a != b)
                return dict(ok=True, t=(tick + 1) * TS, arm_max_deg=math.degrees(amax), reversals=rev, holds=True,
                            th1=wrap(x[1]), w1=x[3], th0=x[0], duty_seq=[round(h / umax, 2) for h in hist[::max(1, len(hist) // 40)]])
        inwin = w
    return dict(ok=False, why='no catch')


if __name__ == '__main__':
    quick = '--quick' in sys.argv
    nom = None
    cases = [('refit', FIT, 0.), ('refit', FIT, math.radians(90)), ('refit', FIT, -math.radians(90)), ('nominal', None, 0.)]
    ceilings = [.45, .6, .75, .9]
    out = []
    sel = [int(a) for a in sys.argv[1:] if a.isdigit()]
    tag = ''.join(map(str, sel))
    for ci, (name, fit, a0) in enumerate(cases):
        if sel and ci not in sel: continue
        env = make_env(fit)
        for u in ceilings:
            t0 = time.time(); x0 = [a0, math.pi, 0., 0.]
            (f, p, n), runs = solve(env, u, x0, quick=quick, ns=(3, 4, 5), restarts=2 if quick else 3)
            v = verify(fit, u, x0, p, n)
            rec = dict(plant=name, arm0_deg=math.degrees(a0), umax=u, cost=f, restarts=runs, verify=v, n=n, par=p.tolist(), secs=time.time() - t0)
            out.append(rec); print(json.dumps({k: rec[k] for k in ('plant', 'arm0_deg', 'umax', 'cost', 'restarts', 'verify')}, default=float), flush=True)
            json.dump(out, open(f'floor_results_{tag}.json', 'w'), default=float, indent=1)
