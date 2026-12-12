"""Diagnosis (sim only): re-solve the open-loop time-optimal floor under the constraints the RL policy actually has.
  ../.venv-rl/Scripts/python diag_floor.py ARM_DEG RESID LAG_MS
ARM_DEG: arm limit (training env arm_limit = 80 deg terminates the episode; floor_swingup.py used 100).
RESID 1: the duty target is restricted to what the residual policy can ask: clip(base + 0.9*a, +-0.9), a in [-1, 1],
         base = firmware energy law on the true state (as in FurutaSwingUpEnv.step).
LAG_MS: >0 makes the floor a feedback-free schedule anyway, so lag only matters for the base (true state) -> unused here;
        kept 0."""
import sys, json, math, time
import numpy as np
from scipy.optimize import differential_evolution, minimize
import floor_swingup as F
from furuta_swingup_env import rk4, wrap

ARM = math.radians(float(sys.argv[1])); RESID = int(sys.argv[2]); UMAX = .9


def simulate(env, par, n, x0, trace=None):
    lev, ends = F.schedule(par, n, UMAX)
    x = list(x0); d = 0.; k = 0; best = 9.; amax = 0.; inwin = False
    for tick in range(F.H_TICKS):
        while k < n - 1 and tick >= ends[k]: k += 1
        tgt = lev[k]
        if RESID:
            b = env.ghost._energy_law([x[0], wrap(x[1]), x[2], x[3]])
            tgt = min(max(tgt, b - .9), b + .9)
        for _ in range(F.NSUB):
            d += min(max(tgt - d, -F.SLEW), F.SLEW)
            x, _ = rk4(env.rhs, x, d, .001)
        if trace is not None: trace.append((tick + 1, math.degrees(x[0]), math.degrees(wrap(x[1])), lev[k], tgt))
        amax = max(amax, abs(x[0]))
        if abs(x[0]) > ARM: return None, 3. + (amax - ARM), amax
        t1 = wrap(x[1]); m = max(abs(t1) / F.CTH, abs(x[3]) / F.CW); best = min(best, m)
        w = m < 1.
        if w and not inwin:
            F.set_state(env, x, d)
            if env._lqr_holds(): return (tick + 1) * F.TS, 0., amax
        inwin = w
    return None, best, amax


def cost(par, env, n, x0):
    t, m, _ = simulate(env, par, n, x0)
    return t if t is not None else F.H_TICKS * F.TS + .5 * m


if __name__ == '__main__':
    env = F.make_env(F.FIT); x0 = [0., math.pi, 0., 0.]; t0 = time.time(); best = (1e9, None, None)
    for n in (3, 4, 5):
        for r in range(2):
            res = differential_evolution(cost, [(-1, 1)] * n + [(0, 90)] * (n - 1), args=(env, n, x0), seed=1000 * n + r,
                                         popsize=10, maxiter=40, tol=0, polish=False, mutation=(.5, 1.), recombination=.8, init='sobol')
            p, f = res.x.copy(), res.fun
            q = minimize(cost, p, args=(env, n, x0), method='Nelder-Mead', options=dict(xatol=.05, fatol=1e-4, maxiter=400)).x
            if cost(q, env, n, x0) <= f: p, f = q, cost(q, env, n, x0)
            print(f'n={n} r={r}: {f:.3f}', flush=True)
            if f < best[0]: best = (f, p, n)
    f, p, n = best; tr = []; t, m, amax = simulate(env, p, n, x0, tr)
    lev, ends = F.schedule(p, n, UMAX)
    out = dict(arm_deg=math.degrees(ARM), resid=RESID, t=t, arm_max_deg=math.degrees(amax), levels=(lev / UMAX).round(2).tolist(),
               ends_ms=(ends * 4).tolist(), secs=time.time() - t0)
    print(json.dumps(out), flush=True)
    for row in tr[::5]: print('  t %3d ms th0 %6.1f th1 %7.1f req %5.2f got %5.2f' % (row[0] * 4, row[1], row[2], row[3], row[4]))
    json.dump(out, open(f'diag_floor_{int(math.degrees(ARM))}_{RESID}.json', 'w'))
