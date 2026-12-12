"""Checks of the swing-up environment:  .venv-rl/Scripts/python -m pytest rl/test_env.py -q"""
import math

import numpy as np
from gymnasium.utils.env_checker import check_env

from furuta_swingup_env import FurutaSwingUpEnv, NOMINAL_PARAMS, NOMINAL_VS, E, make_rhs, energy_law_action


def test_rhs_matches_estimation():
    rhs = make_rhs(NOMINAL_PARAMS, NOMINAL_VS); rng = np.random.default_rng(0)
    for _ in range(500):
        x = [rng.uniform(-1, 1), rng.uniform(-4, 4), rng.choice([0., rng.uniform(-.04, .04), rng.uniform(-20, 20)]),
             rng.uniform(-15, 15)]
        d = rng.choice([0., rng.uniform(-.5, .5)])
        a, ia = rhs(x, d); b, ib = E.rhs(x, d, NOMINAL_PARAMS, NOMINAL_VS)
        assert np.allclose(a, b, rtol=1e-12, atol=1e-12) and math.isclose(ia, ib, abs_tol=1e-12)


def test_gymnasium_api():
    check_env(FurutaSwingUpEnv(), skip_render_check=True)


def test_hanging_at_rest_stays_put():
    env = FurutaSwingUpEnv(randomize=False, sensor_noise=False)
    env.reset(seed=0, options=dict(x0=[0., math.pi, 0., 0.]))
    for _ in range(100):
        _, _, term, trunc, _ = env.step(np.zeros(1))
    assert not term and abs(env.x[1] - math.pi) < 1e-6 and abs(env.x[0]) < 1e-6


def test_pendulum_reading_is_delayed():
    env = FurutaSwingUpEnv(randomize=False, sensor_noise=False, lag=.010)
    env.reset(seed=0, options=dict(x0=[0., math.pi - .5, 0., 0.]))     # released from 0.5 rad off hanging
    for _ in range(20):
        env.step(np.zeros(1))
    true_10ms_ago = env.th1_buf[-11]
    assert abs(env._measure()[1] - true_10ms_ago) < 2 * math.pi / 4096


def _episode_return(env, act):
    env.reset(seed=0); R = 0.; done = False
    while not done:
        _, r, term, trunc, _ = env.step(act(env)); R += r; done = term or trunc
    return R


def test_crashing_the_arm_never_pays():
    """Ending the episode early at the arm limit must score below doing nothing (the bug of the first run)."""
    env = FurutaSwingUpEnv(randomize=False, start='hanging')
    idle = _episode_return(env, lambda e: np.zeros(1)); crash = _episode_return(env, lambda e: np.ones(1))
    swing = _episode_return(env, energy_law_action)
    assert crash < idle < swing, (crash, idle, swing)


def test_spinning_over_the_top_pays_less_than_hovering_below_it():
    """Passing upright at the catch-window speed must earn less per tick than being upright and slow."""
    env = FurutaSwingUpEnv(randomize=False, sensor_noise=False)
    def tick_reward(x):
        env.reset(seed=0, options=dict(x0=list(x))); env.a_prev = 0.
        return env.step(np.zeros(1))[1]
    slow = tick_reward([0., .5, 0., 0.]); spin = tick_reward([0., .5, 0., 9.])
    assert spin < slow - .3, (spin, slow)


def test_energy_law_swings_up_nominal():
    """The firmware energy law catches in the model in ~1.4 s (report); the env must reproduce that."""
    env = FurutaSwingUpEnv(randomize=False, start='hanging')
    env.reset(seed=1); done = False
    while not done:
        _, _, term, trunc, info = env.step(energy_law_action(env)); done = term or trunc
    assert info['success'], info
    assert 0.8 < info['t_catch'] < 2.5


def test_residual_with_zero_action_is_the_energy_law():
    """residual env + zero action and plain env + energy-law action give the same trajectory."""
    a = FurutaSwingUpEnv(randomize=True, start='hanging', residual=.15)
    b = FurutaSwingUpEnv(randomize=True, start='hanging')
    oa, _ = a.reset(seed=3); b.reset(seed=3)
    assert oa.shape == a.observation_space.shape
    for _ in range(400):
        ra = a.step(np.zeros(1)); rb = b.step(np.array([b._base() / b.u_max]))   # float64, not energy_law_action's float32
        assert np.allclose(a.x, b.x, atol=1e-12)
        if ra[2] or ra[3]:
            break
    assert ra[4]['success'] == rb[4]['success']


def test_near_top_starts_are_outside_the_catch_window():
    from furuta_swingup_env import DESIGN, wrap
    env = FurutaSwingUpEnv(start='mixed', near_top=1.)
    for k in range(300):
        env.reset(seed=k); t1, w1 = wrap(env.x[1]), env.x[3]
        assert abs(t1) < .81
        assert not (abs(t1) < DESIGN['catchTh1'] and abs(w1) < DESIGN['catchW1'])


def test_residual_env_api():
    check_env(FurutaSwingUpEnv(residual=.15, near_top=.3), skip_render_check=True)
