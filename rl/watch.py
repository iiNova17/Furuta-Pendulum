"""Watch the swing-up policy while it trains: plays the newest best_model.zip in real time, episode after episode,
and reloads it whenever training saves a better one. After a catch, the firmware LQR balances for 1.5 s, as on the rig.

    .venv-rl/Scripts/python rl/watch.py                    # newest run in rl/runs
    .venv-rl/Scripts/python rl/watch.py --run rl/runs/<t>  # a given run
    add --twin to also send the poses to the Unreal twin (RIP1 UDP, port 7400), --nominal for the identified plant only,
    --baseline to watch the firmware energy law instead
"""
import argparse
import math
import time
from pathlib import Path

import numpy as np
import matplotlib.pyplot as plt

from furuta_swingup_env import FurutaSwingUpEnv, energy_law_action, env_kwargs_for, rk4, wrap, T

HERE = Path(__file__).resolve().parent
FRAME_S = 1 / 30


def newest_model(run):
    runs = [Path(run)] if run else sorted((HERE / 'runs').glob('*'), key=lambda p: p.stat().st_mtime)
    for r in reversed(runs):
        f = r / 'best_model.zip'
        if f.exists():
            return f
    return None


def eval_info(model_path):
    """Text about the best checkpoint and the newest evaluation, from evaluations.csv (train_swingup.py)."""
    import csv
    try:
        rows = list(csv.DictReader(open(model_path.parent / 'evaluations.csv')))
        b = [r for r in rows if r['best'] == '1'][-1]; last = rows[-1]
        return (f"  best: {int(b['steps']) // 1000}k steps, caught {b['caught']}/{b['n']} in its test;"
                f" training at {int(last['steps']) // 1000}k")
    except Exception:
        return ''


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--run'); ap.add_argument('--twin', action='store_true')
    ap.add_argument('--nominal', action='store_true'); ap.add_argument('--baseline', action='store_true')
    ap.add_argument('--tmax', type=float, default=1.2, help='time axis of the trace plot [s] (sub-second: 1.2)')
    a = ap.parse_args()

    env = FurutaSwingUpEnv(randomize=not a.nominal, start='hanging')
    link = None
    if a.twin:
        link = T.UdpLink(); link.forward()

    plt.ion()
    fig = plt.figure(figsize=(10, 5.2)); fig.canvas.manager.set_window_title('Furuta RL swing-up')
    ax_top = fig.add_subplot(1, 3, 1); ax_side = fig.add_subplot(1, 3, 2); ax_tr = fig.add_subplot(1, 3, 3)
    for ax, title in ((ax_top, 'arm, from above'), (ax_side, 'pendulum, seen along the arm')):
        ax.set_xlim(-1.2, 1.2); ax.set_ylim(-1.2, 1.2); ax.set_aspect('equal'); ax.set_xticks([]); ax.set_yticks([])
        ax.set_title(title, fontsize=10)
    lim_lines = [ax_top.plot([], [], ':', color='tab:red', lw=1)[0] for _ in (-1, 1)]

    def set_limit(lim):                       # the red lines show the run's own arm limit (env.arm_limit), not a fixed 80 deg
        for s, ln in zip((-1, 1), lim_lines):
            ln.set_data([0, 1.1 * math.sin(s * lim)], [0, 1.1 * math.cos(s * lim)])
    set_limit(env.arm_limit)
    ax_top.add_patch(plt.Circle((0, 0), .08, color='0.3'))
    arm, = ax_top.plot([], [], lw=6, color='tab:blue', solid_capstyle='round')
    ax_side.add_patch(plt.Circle((0, 0), .05, color='0.3'))
    ax_side.add_patch(plt.Polygon([[0, 0], [math.sin(.349), math.cos(.349)], [-math.sin(.349), math.cos(.349)]],
                                  color='tab:green', alpha=.12))
    pend, = ax_side.plot([], [], lw=5, color='tab:orange', solid_capstyle='round')
    ghost, = ax_side.plot([], [], lw=2, color='tab:orange', alpha=.35, ls='--')
    ax_tr.set_xlim(0, a.tmax); ax_tr.set_xticks(np.arange(0, a.tmax + 1e-9, .2 if a.tmax <= 2 else 1.)); ax_tr.grid(alpha=.3); ax_tr.set_ylim(-190, 190); ax_tr.axhline(0, color='0.8', lw=.8)
    ax_tr.set_xlabel('t [s]'); ax_tr.set_title('angles [deg]', fontsize=10)
    tr0, = ax_tr.plot([], [], label='arm θ0'); tr1, = ax_tr.plot([], [], label='pendulum θ1 (0 up)')
    ax_tr.legend(loc='lower right', fontsize=8)
    status = fig.text(.01, .01, '', fontsize=9, family='monospace', va='bottom')
    fig.tight_layout(rect=(0, .1, 1, 1))

    model = None; model_path = None; mtime = None; ep = 0; tally = [0, 0]
    while plt.fignum_exists(fig.number):
        if not a.baseline:
            f = newest_model(a.run)
            if f is None:
                status.set_text('waiting for the first evaluation (best_model.zip appears after 25k steps)...')
                plt.pause(2.); continue
            if f != model_path or f.stat().st_mtime != mtime:
                from stable_baselines3 import SAC
                try:
                    model = SAC.load(f, device='cpu'); model_path = f; mtime = f.stat().st_mtime; tally = [0, 0]
                    env = FurutaSwingUpEnv(randomize=not a.nominal, start='hanging', **env_kwargs_for(f)); set_limit(env.arm_limit)
                except Exception:
                    plt.pause(1.); continue                                    # file still being written
        obs, info = env.reset(seed=int(time.time() * 1000) % 2**31); ep += 1
        mode = 'policy'; t = 0.; hold_ticks = 0; outcome = ''; T0, T1, TT = [], [], []
        x = env.x; d = 0.; done = False; t_wall = time.perf_counter()
        while plt.fignum_exists(fig.number):
            for _ in range(int(round(FRAME_S / env.Ts))):                     # one frame = ~8 controller ticks
                if mode == 'policy':
                    act = energy_law_action(env) if a.baseline else model.predict(obs, deterministic=True)[0]
                    obs, r, term, trunc, info = env.step(act); x = env.x; d = env.duty
                    if term or trunc:
                        outcome = info['reason'] or 'timeout'
                        if info['success']:
                            mode = 'LQR'
                        else:
                            done = True; break
                else:                                                         # firmware LQR after the catch
                    u = min(max(env.ghost._stabilizer([x[0], wrap(x[1]), x[2], x[3]]), -.5), .5)
                    for _ in range(env.n_sub):
                        d += min(max(u - d, -env.slew * env.dt), env.slew * env.dt)
                        x, _ = rk4(env.rhs, x, d, env.dt)
                    hold_ticks += 1
                    if hold_ticks * env.Ts > 1.5 or abs(wrap(x[1])) > .61:
                        done = True; break
                t += env.Ts; T0.append(math.degrees(x[0])); T1.append(math.degrees(wrap(x[1]))); TT.append(t)
            th0, th1 = x[0], x[1]
            arm.set_data([0, math.sin(th0)], [0, math.cos(th0)])
            pend.set_data([0, math.sin(th1)], [0, math.cos(th1)])
            m1 = env.m_prev[1]; ghost.set_data([0, math.sin(m1)], [0, math.cos(m1)])
            tr0.set_data(TT, T0); tr1.set_data(TT, T1)
            who = 'energy law (firmware)' if a.baseline else f'{model_path.parent.name}/best_model.zip'
            evs = '' if a.baseline else eval_info(model_path)
            status.set_text(f'{who}{evs}\nepisode {ep}  t {t:4.2f} s  mode {mode:6s}  duty {d:+.2f}  '
                            f'lag {env.lag * 1e3:.1f} ms  caught {tally[0]}/{tally[1]}  {outcome}\n'
                            f'dashed = what the lagged pendulum sensor reads; green = catch window; red = arm limit of the run')
            if link:
                link.tx.sendto(T.pack(1, th0, th1 - math.pi), link.tx_addr)       # source 1 = model
            fig.canvas.draw_idle(); plt.pause(max(.001, FRAME_S - (time.perf_counter() - t_wall))); t_wall = time.perf_counter()
            if done:
                tally[1] += 1; tally[0] += outcome == 'caught'
                plt.pause(.8); break


if __name__ == '__main__':
    main()
