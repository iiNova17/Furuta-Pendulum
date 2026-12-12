"""Open-loop test of the 'start at the edge, sweep once, brake' idea on the nominal plant: best pendulum energy reachable."""
import math, itertools
import numpy as np
from furuta_swingup_env import NOMINAL_PARAMS, NOMINAL_VS, make_rhs, rk4, DESIGN
rhs = make_rhs(NOMINAL_PARAMS, NOMINAL_VS); G, Jp = NOMINAL_PARAMS['G'], NOMINAL_PARAMS['Jp']
def run(th_start, U, t_push, t_brake, lim=math.radians(120), umax=.5, slew=100.):
    x = [th_start, math.pi - 1e-3, 0., 0.]; d = 0.; best = -1; hit = False; t = 0.
    plan = lambda t: (U if t < t_push else (-math.copysign(umax, U) * (t < t_push + t_brake)))
    while t < 1.5:
        tgt = plan(t)
        if d * tgt < 0: tgt = 0.
        d += max(-slew * .001, min(slew * .001, tgt - d))
        x, _ = rk4(rhs, x, d, .001); t += .001
        if abs(x[0]) > lim: hit = True; break
        e = (.5 * Jp * x[3] ** 2 + G * (math.cos(x[1]) - 1)) / (2 * G); best = max(best, e)
    return best, hit
for th_start in (-120, -100, -60, 0):
    res = max(((run(math.radians(th_start), s * .45, tp, tb), s, tp, tb) for s in (1,) for tp in np.arange(.05, .5, .05) for tb in np.arange(0, .3, .03)), key=lambda r: r[0][0])
    print(f'arm start {th_start:5d} deg: best e = {res[0][0]:+.2f} (0 = upright energy), push {res[2]:.2f} s, brake {res[3]:.2f} s, hit limit {res[0][1]}')
