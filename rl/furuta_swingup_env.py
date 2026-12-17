"""Gymnasium environment for learning the Furuta swing-up with reinforcement learning (see rl/README.md).

What the policy does: it is the SwingUp mode of the onboard supervisor. Every Ts (4 ms, the firmware period) it gets
what the ESP32 can measure and returns a duty. Once the pendulum enters the firmware's catch window, the existing LQR
(stab 3 of onboard.h) takes over, as on the rig. The episode only counts as a success if that LQR then holds the
pendulum for `handoff_s` seconds. So the policy learns to deliver catches the LQR can actually hold, not just pass
near the top.

Plant: the identified model with breakaway (furuta_lab.estimation.rhs, data/estimation/suite_20261120), 1 ms RK4.
The duty goes through the firmware path: clipped to +-u_max, slew limited, and zero duty means standby (i = 0).

What the policy sees (one frame per controller tick; the last n_hist frames plus the last n_hist actions):
    theta0 (encoder, CPR 1496), sin/cos theta1 (AS5600 12 bit, delayed by `lag`), and the speeds from finite
    differences of those readings between ticks. No velocities from the true state: on the rig the pendulum reading
    lags the arm by ~10.5 ms (rig-runs 2026-11-19), and the policy has to cope with that. The frame history gives it
    the data to do so.

Angles: theta1 = 0 upright and pi hanging, the same convention as the model and onboard.h.

Domain randomisation (randomize=True): every episode draws new plant parameters around the identified ones, a new
pendulum lag (7-15 ms), a new supply voltage and new sensor noise. That way the policy can't overfit the nominal model.
"""
import math
import sys
from pathlib import Path

import numpy as np
import gymnasium as gym
from gymnasium import spaces

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT / 'desktop') not in sys.path:
    sys.path.insert(0, str(ROOT / 'desktop'))
from furuta_lab import estimation as E          # noqa: E402
from furuta_lab import twin_core as T           # noqa: E402

CPR = 1496.                                     # arm encoder counts per revolution (simbench.CPR)
AS5600 = 4096.                                  # pendulum sensor counts per revolution
NOMINAL_PARAMS, NOMINAL_VS = T.load_model()     # twin_assets/model_params.json (= furuta_params_20261120.m)
DESIGN = T.load_design()                        # firmware/include/onboard_design.h

# Relative half-widths of the uniform parameter draws (x_nominal * U(1 - w, 1 + w)).
RANDOMIZE = dict(Rm=.10, Kb=.05, Ja=.15, Jp=.10, h=.10, G=.05, Beq=.25, b1=.30,
                 tcp=.25, tcn=.25, tp=.50, tsp=.30, tsn=.30)

# Reward weights (per controller tick). See README "Reward" for what each term is for.
REWARD = dict(
    up=.5,          # + (1 + cos theta1) / 2: pendulum height, 0 hanging, 1 upright
    energy=.5,      # + max(0, 1 - |e|), e = E / (2 G): -1 hanging at rest, 0 upright at rest. Pumping pays at once.
                    # Kept >= 0 on purpose: with a -|e| penalty, crashing the arm early (-100) beat trying for 3 s
                    # (-376), and the first run learned that (2026-11-21).
                    # Above upright energy (e > 0) it is max(0, 1 - energy_over * e) instead: zero at e = 0.1, about
                    # the catch-window speed (|w1| = 8 rad/s at the top). Run 3 (2026-11-22) failed 21 of 22 misses by
                    # passing within 1 deg of upright too fast: spinning over the top still paid ~0.45 per tick
    energy_over=10.,
    w1_top=.1,      # - h^4 (w1 / 10)^2: do not fly through the top too fast (h = height term above); was .02
    arm=.3,         # - (theta0 / 1 rad)^2: keep the arm near the middle
    arm_wall=5.,    # - (|theta0| - arm_soft)^2 beyond arm_soft: the rig swung to 86-101 deg with the energy law
    u=.01,          # - a^2
    du=.05,         # - (a - a_prev)^2: no chatter, which is what wrecked the LQR on the rig
    current=.05,    # - (i_rms - i_soft)^2 beyond i_soft [A]
    arm_out=100.,   # one-off penalty when |theta0| > arm_limit (episode ends)
    bad_catch=10.,  # one-off penalty when the LQR loses a catch
    success=300.,   # one-off bonus for a catch the LQR holds, plus the most the remaining ticks could have earned.
                    # 300, not 50: with 50, swinging close to the top without catching scored about as well as a
                    # catch, and the second run (2026-11-21) wandered between 3/20 and 15/20 catches
)


def make_rhs(p, Vs):
    """estimation.rhs with the parameters unpacked once (about 5x faster). test_env.py checks they match."""
    Rm, Kb, Ja, Jp, h, Gk, Beq, b1, tcp, tcn, tp, tsp, tsn = [float(p.get(k, 0.)) for k in E.PARAMS + E.STICK]
    eps, eps1, band, tst = E.SIM_EPS, E.SIM_EPS1, E.STICK_BAND, E.STICK_T

    def rhs(x, d):
        w0, w1 = x[2], x[3]; s = math.sin(x[1]); c = math.cos(x[1])
        cur = (d * Vs - Kb * w0) / Rm if d != 0 else 0.
        fr = (tcp if w0 > 0 else tcn) * math.tanh(w0 / eps)
        f0 = cur - Beq * w0 - 2 * Jp * s * c * w0 * w1 + h * s * w1 * w1
        f1 = Jp * s * c * w0 * w0 - b1 * w1 - tp * math.tanh(w1 / eps1) + Gk * s
        m00 = Ja + Jp * s * s; m01 = h * c; det = m00 * Jp - m01 * m01
        if tsp > 0 and abs(w0) < band:
            need = f0 - m01 * f1 / Jp + det * w0 / (Jp * tst)
            if -tsn <= need <= tsp:
                fr = need
        f0 -= fr
        return (w0, w1, (Jp * f0 - m01 * f1) / det, (-m01 * f0 + m00 * f1) / det), cur
    return rhs


def rk4(rhs, x, d, h):
    """One RK4 step; returns the new state and the current at the start of the step."""
    k1, cur = rhs(x, d)
    k2, _ = rhs([x[q] + .5 * h * k1[q] for q in range(4)], d)
    k3, _ = rhs([x[q] + .5 * h * k2[q] for q in range(4)], d)
    k4, _ = rhs([x[q] + h * k3[q] for q in range(4)], d)
    return [x[q] + h / 6 * (k1[q] + 2 * k2[q] + 2 * k3[q] + k4[q]) for q in range(4)], cur


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class FurutaSwingUpEnv(gym.Env):
    """Swing-up from hanging; success = a catch the firmware LQR holds. Action: duty / u_max in [-1, 1]."""
    metadata = {'render_modes': []}

    def __init__(self, randomize=True, episode_s=3., Ts=DESIGN['Ts'], dt=.001, n_hist=5,
                 u_max=DESIGN['sw_u_max'], slew=100., lag=.0105, lag_range=(.007, .015),
                 arm_soft=math.radians(45), arm_limit=math.radians(80), i_soft=DESIGN['sw_i_max'],
                 handoff_s=1., start='mixed', sensor_noise=True, record=False, reward=None,
                 residual=0., near_top=0., base_delay=0., lqr_delay=0., rand_scale=1., catch_stab=3, arm_start=.15, clues=False, vs_range=(.95, 1.05), lag_range_s=None, plant_fit=None, window_P=None, ff=None, i_cap=None, arm_min=0.):
        """residual > 0: residual RL. The duty is the firmware energy law plus residual * action (clipped to
        +-u_max), so a zero action is exactly the energy law and the policy only learns corrections. The energy law
        runs on the true state (on the rig: the observer's estimate, as for the LQR). Its duty / u_max is added to
        the observation. near_top: share of 'mixed' starts placed below upright (up to 45 deg off, |w1| up to
        6 rad/s, outside the catch window), so the policy practises the catch far more often.
        Stress tests (stress_test.py): base_delay / lqr_delay [s] feed the energy law / the catch LQR the true state
        from that long ago (an imperfect observer instead of the true state); rand_scale widens every RANDOMIZE range."""
        super().__init__()
        self.residual, self.near_top = float(residual), float(near_top)
        # arm_start [rad]: the hanging starts draw theta0 from +-arm_start (0.15 = near the centre, as before; ~1.5 = anywhere
        # in the range, e.g. the edge, where one long sweep can carry the energy). clues: two extra observations the policy
        # could work out itself but is given, the pendulum energy from the readings (0 = upright energy, -1 = hanging
        # still) and how much arm range is left (1 at the centre, 0 at arm_limit).
        self.arm_start, self.clues = float(arm_start), bool(clues)
        self.arm_min = float(arm_min)     # >0: hanging starts have |theta0| in [arm_min, arm_start] with a random sign (edge starts)
        # plant_fit: scales of the identified plant refitted on the rig's swing-up starts (rl/gap_refit.py, 2026-12-11):
        # {'Vs','Beq','tc','ts','Ja','b1'}; the randomisation then runs around the refitted plant
        # ff: feedforward duty schedule [fractions of u_max, one per controller tick from the start]. When given it REPLACES the energy
        # law as the base of the residual (duty = ff[tick]*u_max + residual*a); after the schedule ends the energy law takes over.
        self.ff = None if ff is None else np.asarray(ff, float)
        # i_cap [A]: model-current limiter. Every tick the duty target is clipped so that (duty Vs - Kb w0) / Rm stays within +-i_cap
        # (the same estimate as the firmware's model-current trip), whatever the policy asks.
        self.i_cap = None if i_cap is None else float(i_cap)
        self.plant_fit = dict(plant_fit) if plant_fit else None
        # window_P: 4x4 matrix of a catch ellipsoid x'Px < 1, x = [th0, th1, w0, w1] (rl/fit_window4.py), used instead of the
        # firmware's box |th1| < catchTh1, |w1| < catchW1 to decide when the stabiliser takes over
        self.window_P = None if window_P is None else np.asarray(window_P, float)
        self.vs_range = tuple(vs_range)       # supply voltage scale drawn per episode (the rig measured ~0.9, 2026-12-11 replay)
        if lag_range_s is not None: lag_range = tuple(lag_range_s)
        self.base_delay, self.lqr_delay, self.rand_scale = float(base_delay), float(lqr_delay), float(rand_scale)
        self.catch_stab = int(catch_stab)     # stabilizer that must hold the catch: 3 LQR (trained with), 1 PID, 2 pole placement
        self.n_base = int(round(base_delay / dt)); self.n_lqr = int(round(lqr_delay / dt))
        self.x_hist_len = max(self.n_base, self.n_lqr) + 2
        self.randomize, self.episode_s, self.Ts, self.dt, self.n_hist = randomize, episode_s, Ts, dt, n_hist
        self.u_max, self.slew, self.lag_nominal, self.lag_range = u_max, slew, lag, lag_range
        self.arm_soft, self.arm_limit, self.i_soft, self.handoff_s = arm_soft, arm_limit, i_soft, handoff_s
        self.start, self.sensor_noise, self.record = start, sensor_noise, record
        self.w = dict(REWARD, **(reward or {}))
        self.n_sub = int(round(Ts / dt)); self.n_ticks = int(round(episode_s / Ts))
        self.lag_buf_len = int(math.ceil(max(lag, lag_range[1]) / dt)) + 3
        self.frame_dim = 5
        obs_dim = n_hist * (self.frame_dim + 1) + (1 if self.residual else 0) + (2 if self.clues else 0)
        self.observation_space = spaces.Box(-10., 10., (obs_dim,), np.float32)
        self.action_space = spaces.Box(-1., 1., (1,), np.float32)
        self.ghost = T.ClosedLoopGhost(params=NOMINAL_PARAMS, Vs=NOMINAL_VS, stab=3, design=DESIGN)

    # ------------------------------------------------------------ episode set-up
    def _draw_plant(self):
        rng = self.np_random
        base, vs0 = dict(NOMINAL_PARAMS), NOMINAL_VS
        f = self.plant_fit
        if f:
            for k, g in (('Beq', 'Beq'), ('Ja', 'Ja'), ('b1', 'b1'), ('tcp', 'tc'), ('tcn', 'tc'), ('tsp', 'ts'), ('tsn', 'ts')):
                base[k] *= f.get(g, 1.)
            vs0 = NOMINAL_VS * f.get('Vs', 1.)
        if not self.randomize:
            return base, vs0, self.lag_nominal
        p = {k: v * max(.2, 1 + self.rand_scale * RANDOMIZE.get(k, 0.) * rng.uniform(-1, 1))
             for k, v in base.items()}
        return p, vs0 * rng.uniform(*self.vs_range), rng.uniform(*self.lag_range)

    def _draw_start(self):
        rng = self.np_random
        th0 = rng.uniform(-self.arm_start, self.arm_start)
        if self.arm_min > 0: th0 = rng.choice([-1., 1.]) * rng.uniform(self.arm_min, self.arm_start)
        if self.start == 'mixed' and rng.random() < self.near_top:  # just below upright: practise the catch
            while True:
                x = [rng.uniform(-.5, .5), rng.uniform(-.8, .8), rng.uniform(-2, 2), rng.uniform(-6, 6)]
                if not (abs(x[1]) < DESIGN['catchTh1'] and abs(x[3]) < DESIGN['catchW1']):   # no free catches
                    return x
        if self.start == 'mixed' and rng.random() < .25:            # some episodes start already swinging
            return [th0, rng.uniform(-math.pi, math.pi), rng.uniform(-1, 1), rng.uniform(-6, 6)]
        return [th0, math.pi + rng.normal(0, .03), rng.normal(0, .05), rng.normal(0, .1)]

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        self.p, self.Vs, self.lag = self._draw_plant()
        self.rhs = make_rhs(self.p, self.Vs)
        rng = self.np_random
        self.noise1 = rng.uniform(0, .003) if self.sensor_noise else 0.     # pendulum reading noise [rad]
        self.x = (options or {}).get('x0') or self._draw_start()
        self.duty = 0.; self.a_prev = 0.; self.tick = 0; self.in_window = False
        self.arm_max = abs(self.x[0]); self.t_catch = None
        self.th1_buf = [self.x[1]] * self.lag_buf_len                     # true theta1 at every 1 ms step
        self.x_hist = [list(self.x)] * self.x_hist_len                    # true state at every 1 ms step
        self.target_prev = None; self.dtarget_sum = 0.; self.i_peak = 0.
        m = self._measure(); self.m_prev = m
        frame = self._frame(m, m)
        self.frames = [frame] * self.n_hist; self.actions = [0.] * self.n_hist
        self.log = [] if self.record else None
        return self._obs(), self._info()

    # ------------------------------------------------------------ sensors and observation
    def _measure(self):
        """(theta0, theta1) as the firmware reads them: quantised, theta1 delayed by self.lag (linear interpolation)."""
        k = self.lag / self.dt; i = int(k); f = k - i; b = self.th1_buf
        th1 = (1 - f) * b[-1 - i] + f * b[-2 - i]
        if self.noise1:
            th1 += self.np_random.normal(0, self.noise1)
        q0 = 2 * math.pi / CPR; q1 = 2 * math.pi / AS5600
        return round(self.x[0] / q0) * q0, round(th1 / q1) * q1

    def _frame(self, m, m_prev):
        w0 = (m[0] - m_prev[0]) / self.Ts; w1 = wrap(m[1] - m_prev[1]) / self.Ts
        return [m[0], math.sin(m[1]), math.cos(m[1]), w0 / 20., w1 / 30.]

    def _obs(self):
        extra = [self._base() / self.u_max] if self.residual else []
        if self.clues:
            fr = self.frames[-1]; th1 = math.atan2(fr[1], fr[2]); w1 = fr[4] * 30.
            e = (.5 * NOMINAL_PARAMS['Jp'] * w1 * w1 + NOMINAL_PARAMS['G'] * (math.cos(th1) - 1)) / (2 * NOMINAL_PARAMS['G'])
            extra += [max(-2., min(2., e)), 1. - abs(fr[0]) / self.arm_limit]
        o = np.array([v for fr in self.frames for v in fr] + self.actions + extra, np.float32)
        return np.clip(o, -10., 10.)

    def _info(self, **kw):
        n = max(1, self.tick - 1)
        return dict(arm_max=self.arm_max, t_catch=self.t_catch, lag=self.lag, i_peak=self.i_peak,
                    duty_step=self.dtarget_sum / n, **kw)      # duty_step: mean |change of the duty target| per tick

    def _base(self):
        """The firmware energy law's duty for the current state (onboard.h, via ClosedLoopGhost._energy_law),
        or for the state base_delay ago."""
        if self.ff is not None and self.tick < len(self.ff):
            return float(self.ff[self.tick]) * self.u_max
        x = self.x_hist[-1 - self.n_base] if self.n_base else self.x
        return self.ghost._energy_law([x[0], wrap(x[1]), x[2], x[3]])

    # ------------------------------------------------------------ plant
    def _advance(self, target):
        """One controller tick of the firmware duty path and the plant; returns the rms current [A]."""
        i2 = 0.; s = self.slew * self.dt
        for _ in range(self.n_sub):
            self.duty += min(max(target - self.duty, -s), s)
            if abs(self.duty) < 1e-9:
                self.duty = 0.
            self.x, cur = rk4(self.rhs, self.x, self.duty, self.dt)
            i2 += cur * cur
            self.th1_buf.append(self.x[1]); del self.th1_buf[0]
            self.x_hist.append(self.x); del self.x_hist[0]
        return math.sqrt(i2 / self.n_sub)

    def _lqr_holds(self):
        """Run the firmware stabilizer (onboard.h stab 3 with friction compensation) from a copy of the current state
        for handoff_s seconds. True if it keeps |theta1| < exitTh1 and |theta0| < safeTh0 (onboard.h exit rules).
        The LQR sees the true state: on the rig the model observer compensates the pendulum lag (estLag 12 ms)."""
        x, d = list(self.x), self.duty; c = DESIGN; s = self.slew * self.dt; umax = .5   # ClosedLoopGhost max_duty
        hist = list(self.x_hist); self.ghost.stab = self.catch_stab; self.ghost.pid_sum = 0.
        for _ in range(int(round(self.handoff_s / self.Ts))):
            xs = hist[-1 - self.n_lqr] if self.n_lqr else x                       # what the LQR is told
            u = self.ghost._stabilizer([xs[0], wrap(xs[1]), xs[2], xs[3]])
            if self.catch_stab == 1:                                            # PID arm integral (onboard.h, forward Euler)
                self.ghost.pid_sum += self.Ts * xs[0]
            tgt = min(max(u, -umax), umax)
            for _ in range(self.n_sub):
                d += min(max(tgt - d, -s), s)
                x, _ = rk4(self.rhs, x, d, self.dt)
                hist.append(x); del hist[0]
            if not all(math.isfinite(v) for v in x) or abs(wrap(x[1])) > c['exitTh1'] or abs(x[0]) > c['safeTh0']:
                return False
        return True

    # ------------------------------------------------------------ step
    def step(self, action):
        a = float(np.clip(np.asarray(action, float).ravel()[0], -1., 1.))
        if self.residual:
            target = min(max(self._base() + self.residual * a, -self.u_max), self.u_max)
        else:
            target = a * self.u_max
        if self.i_cap is not None:
            lo = (-self.i_cap * self.p['Rm'] + self.p['Kb'] * self.x[2]) / self.Vs; hi = (self.i_cap * self.p['Rm'] + self.p['Kb'] * self.x[2]) / self.Vs
            target = min(max(target, lo), hi)
        if self.target_prev is not None:
            self.dtarget_sum += abs(target - self.target_prev)
        self.target_prev = target
        i_rms = self._advance(target)
        self.i_peak = max(self.i_peak, i_rms)
        self.tick += 1
        th0, th1, w0, w1 = self.x; t1 = wrap(th1); self.arm_max = max(self.arm_max, abs(th0))

        w = self.w
        height = (1 + math.cos(t1)) / 2
        e = (.5 * self.p['Jp'] * w1 * w1 + self.p['G'] * (math.cos(t1) - 1)) / (2 * self.p['G'])
        r_e = 1 - abs(e) if e <= 0 else 1 - w['energy_over'] * e
        r = (w['up'] * height + w['energy'] * max(0., r_e) - w['w1_top'] * height ** 4 * (w1 / 10) ** 2
             - w['arm'] * th0 ** 2 - w['arm_wall'] * max(0., abs(th0) - self.arm_soft) ** 2
             - w['u'] * a * a - w['du'] * (a - self.a_prev) ** 2
             - w['current'] * max(0., i_rms - self.i_soft) ** 2)

        terminated = False; success = False; reason = None
        if not all(math.isfinite(v) for v in self.x) or abs(th0) > self.arm_limit:
            r -= w['arm_out']; terminated = True; reason = 'arm_out'
        else:
            if self.window_P is None:
                in_window = abs(t1) < DESIGN['catchTh1'] and abs(w1) < DESIGN['catchW1']
            else:
                xw = np.array([th0, t1, self.x[2], w1]); in_window = bool(xw @ self.window_P @ xw < 1.)
            if in_window and not self.in_window:                       # just entered: the supervisor switches to LQR
                if self._lqr_holds():
                    best = w['up'] + w['energy']                        # the most one tick can earn
                    r += w['success'] + best * (self.n_ticks - self.tick)
                    terminated = True; success = True; reason = 'caught'
                    self.t_catch = self.tick * self.Ts
                else:
                    r -= w['bad_catch']
            self.in_window = in_window
        truncated = not terminated and self.tick >= self.n_ticks

        m = self._measure()
        self.frames = self.frames[1:] + [self._frame(m, self.m_prev)]; self.m_prev = m
        self.actions = self.actions[1:] + [a]; self.a_prev = a
        if self.log is not None:
            self.log.append((self.tick * self.Ts, th0, th1, w0, w1, self.duty, i_rms, m[1], r))
        info = self._info(success=success, reason=reason)
        if terminated or truncated:
            info['is_success'] = success                                # read by stable-baselines3's loggers
        return self._obs(), float(r), terminated, truncated, info


def energy_law_action(env):
    """The firmware's energy swing-up (onboard.h, via ClosedLoopGhost._energy_law) on the true state, as an action.
    A baseline to compare the learned policy with, and a check that the environment is right."""
    x = env.x
    return np.array([env.ghost._energy_law([x[0], wrap(x[1]), x[2], x[3]]) / env.u_max], np.float32)


ENV_KEYS = ('residual', 'near_top', 'clues', 'arm_start', 'arm_soft', 'arm_limit', 'vs_range', 'lag_range_s', 'plant_fit', 'u_max', 'i_soft', 'window_P', 'ff', 'i_cap', 'arm_min')     # settings that change what an action means or what the policy sees


def env_kwargs_for(model_path):
    """The environment settings a model was trained with (config.json next to it): residual, near_top.
    Older runs (no such keys) were plain duty policies."""
    import json
    try:
        cfg = json.loads((Path(model_path).parent / 'config.json').read_text())
        return {k: v for k, v in cfg.get('env', {}).items() if k in ENV_KEYS}
    except Exception:
        return {}


gym.register(id='FurutaSwingUp-v0', entry_point='furuta_swingup_env:FurutaSwingUpEnv')
