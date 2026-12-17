"""Time-optimal open-loop floor from an EDGE start with a larger arm limit and a current cap.  floor_edge.py <arm0_deg> <arm_limit_deg> <cap_A> [umax]"""
import json, math, sys
import floor_swingup as F
import floor_cur
A0 = math.radians(float(sys.argv[1])); F.ARM = math.radians(float(sys.argv[2])); floor_cur.CAP = float(sys.argv[3]); U = float(sys.argv[4]) if len(sys.argv) > 4 else .9
env = F.make_env(F.FIT); x0 = [A0, math.pi, 0., 0.]
(f, p, n), runs = F.solve(env, U, x0, ns=(3, 4, 5), restarts=2)
t, _, amax, ipk = floor_cur.simulate(env, p, n, U, x0)
rec = dict(arm0=float(sys.argv[1]), arm_limit=float(sys.argv[2]), cap=floor_cur.CAP, umax=U, t_with_penalty=t, ipeak=ipk, arm_max_deg=math.degrees(amax), n=n)
print(json.dumps(rec)); json.dump(rec, open(f'floor_edge_{sys.argv[1]}_{sys.argv[2]}_{sys.argv[3]}.json', 'w'))
