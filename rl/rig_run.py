"""Rig test of the RL swing-up (firmware 1.15, swKind 1) next to the energy law, through the lab app's device API.

    .venv/Scripts/python rl/rig_run.py --port COM9                       # preflight only: no motion
    .venv/Scripts/python rl/rig_run.py --port COM9 --go energy rl rl rl  # the runs, in this order

Uses the lab app's own Device class and the same gates as Furuta Lab's Start button (DISARMED, arm centered, maxDuty and
travel limits set, profile signs = the model's, pendulum-down reference). Every run: wait until the pendulum hangs at
rest and the arm is near centre, record to data/runs/<time> (same format as the app), START_ONBOARD swing-up + PID
balance (stab 1) with swKind 0 (energy law) or 1 (RL), stop after --seconds, then print catch time, arm max and
current. The firmware's own trips (travel, current, heartbeat, SafeStop at 100 deg) stay active.
Run it with the lab's .venv (pyserial), not .venv-rl.
"""
import argparse
import math
import sys
import time
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'desktop'))
from furuta_lab.device import Device      # noqa: E402
from furuta_lab.backend import load_run   # noqa: E402

MODEL_SIGNS = (1, -1)                      # onboard_design.h modelArmSign, modelPendSign


def angles(rows, cfg):
    """Model-convention angles (firmware armAngle / pendAngle): theta0 [rad], theta1 [rad] (0 upright)."""
    th0 = cfg['armSign'] * rows['count'].astype(float) * 2 * math.pi / cfg['countsPerRev']   # centred: count 0 = centre
    a = cfg['pendSign'] * (rows['pend_raw'].astype(float) - cfg['pendDownRaw']) * 2 * math.pi / 4096 + math.pi
    return th0, (a + math.pi) % (2 * math.pi) - math.pi


def preflight(d):
    c, s, h = d.config, d.status, d.identity
    print(f"firmware {h.get('firmware')}, swing-ups: {h.get('onboardSwingUps', '-')}, stabilizers: {h.get('onboardStabilizers')}")
    print(f"state {s.get('state')}, centered {s.get('centered')}, maxDuty {c.get('maxDuty')}, travelCounts {c.get('travelCounts')}, "
          f"maxDuration {c.get('maxDuration')} s, signs ({c.get('armSign')}, {c.get('pendSign')}), "
          f"countsPerRev {c.get('countsPerRev')}, pendDownRaw {c.get('pendDownRaw')}, slew {c.get('slewPerSecond')}/s")
    problems = []
    if 'rl' not in str(h.get('onboardSwingUps', '')).split(','):
        problems.append('firmware without the RL swing-up (flash 1.15)')
    if s.get('state') != 'DISARMED':
        problems.append(f"device is {s.get('state')}, not DISARMED")
    if not s.get('centered'):
        problems.append('arm not centered (put the arm at its centre, then run with --center)')
    if not c.get('maxDuty', 0) > 0:
        problems.append('maxDuty is 0')
    if not c.get('travelCounts', 0) > 0:
        problems.append('travel limit is 0')
    if (c.get('armSign'), c.get('pendSign')) != MODEL_SIGNS:
        problems.append(f'profile signs differ from the model {MODEL_SIGNS}')
    if c.get('pendDownRaw') is None or c.get('pendDownRaw', -1) < 0:
        problems.append('no pendulum-down reference')
    if not c.get('countsPerRev'):
        problems.append('no encoder scale')
    return problems


def wait_hanging(d, cfg, timeout=90.):
    """Until the pendulum hangs still (within 6 deg of down, moving < 0.6 rad/s over 1 s) and the arm is near centre."""
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        rows = d.snapshot(400)
        if len(rows) > 300:
            r = rows[-250:]; th0, th1 = angles(r, cfg); t = r['device_us'] * 1e-6
            down = np.abs(np.abs(th1) - math.pi) < math.radians(6)
            w1 = np.abs(np.diff(np.unwrap(th1)) / np.maximum(np.diff(t), 1e-4))
            if down.all() and np.percentile(w1, 90) < .6 and np.abs(th0).max() < math.radians(10):
                return True
        time.sleep(.25)
    return False


def summarize(path, cfg, label):
    rows, _ = load_run(path)                     # samples.bin = length-prefixed stream batches (backend.load_run)
    run = rows[rows['ctrl'] > 0]
    if not len(run):
        print(f'  {label}: no controller rows recorded'); return None
    th0, th1 = angles(run, cfg); t = (run['device_us'] - run['device_us'][0]) * 1e-6
    stab = np.flatnonzero(run['ctrl'] == 3); safe = np.flatnonzero(run['ctrl'] == 1)
    t_catch = t[stab[0]] if len(stab) else math.nan
    sw = slice(0, stab[0] if len(stab) else len(run))
    held = len(stab) and (run['ctrl'][stab[0]:] == 3).mean() > .95
    cur = np.abs(run['filtered_mv'] - cfg.get('currentZeroMv', 2500)) / cfg.get('sensitivityMvA', 185)
    out = dict(label=label, caught=bool(len(stab)), t_catch=t_catch, held=bool(held),
               arm_swing=math.degrees(np.abs(th0[sw]).max()), arm_all=math.degrees(np.abs(th0).max()),
               duty_max=float(np.abs(run['applied'][sw]).max()), i_max=float(cur.max()), safe_stop=bool(len(safe)),
               seconds=float(t[-1]))
    print(f"  {label}: {'caught at %.2f s' % t_catch if out['caught'] else 'NOT caught'}"
          f"{', held' if out['held'] else (', lost after the catch' if out['caught'] else '')}; "
          f"arm max {out['arm_swing']:.0f} deg while swinging, {out['arm_all']:.0f} deg overall; "
          f"duty max {out['duty_max']:.2f}; current max ~{out['i_max']:.1f} A"
          f"{'; SAFE STOP' if out['safe_stop'] else ''}  [{path.name}]")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='COM9'); ap.add_argument('--go', nargs='*', choices=['energy', 'rl'])
    ap.add_argument('--seconds', type=float, default=6.); ap.add_argument('--center', action='store_true')
    ap.add_argument('--stab', type=int, default=1, choices=[1, 2, 3], help='balance law after the catch: 1 PID (default), 2 pole placement, 3 LQR')
    ap.add_argument('--i-limit', type=float, help='firmware 1.18 model-current limiter [A] on the onboard duty (restored to 0 at the end)')
    ap.add_argument('--max-duty', type=float, help='set the profile maxDuty for this session (restored at the end)')
    a = ap.parse_args()
    d = Device(); d.connect(a.port); time.sleep(1.)
    try:
        if a.center:
            d.calibrate('arm'); print('arm centered here (count zeroed)'); time.sleep(.5)
        orig_duty = d.config.get('maxDuty')
        if a.max_duty is not None and a.max_duty != orig_duty:
            import copy
            c2 = copy.deepcopy(d.config); c2['maxDuty'] = a.max_duty; d.apply(c2); print(f'maxDuty {orig_duty} -> {d.config.get("maxDuty")}')
        if a.i_limit is not None:
            d.rpc('ONBOARD_CONFIG', params={'iLimit': a.i_limit}); print('iLimit', a.i_limit, 'A')
        problems = preflight(d)
        bench = None
        try:                       # 300 steps: 2000 at ~0.6 ms outlast the 1.2 s reply timeout of Device.rpc
            d.rpc('ONBOARD_CONFIG', params={'swKind': 1}); bench = d.onboard_bench(300)
        except Exception as e:
            print('controller timing failed:', e)
        finally:
            d.rpc('ONBOARD_CONFIG', params={'swKind': 0})
        if bench:
            print('controller step time with the RL swing-up:', {k: v for k, v in bench.items() if k not in ('ok', 'op', 'seq')})
        if problems:
            print('NOT READY:\n  - ' + '\n  - '.join(problems)); return 2
        print('READY')
        if not a.go:
            return 0
        cfg = d.config; results = []
        for k, kind in enumerate(a.go):
            if d.status.get('state') == 'FAULT':
                print(f"  device fault before the run: {d.status.get('fault')}; clearing"); d.rpc('CLEAR_FAULT'); time.sleep(.4)
            print(f'\nrun {k + 1}/{len(a.go)}: {kind} -> waiting for the pendulum to hang still ...', flush=True)
            if not wait_hanging(d, cfg):
                print('  pendulum did not settle within 90 s; stopping the series'); break
            path = ROOT / 'data' / 'runs' / (time.strftime('%Y%m%d_%H%M%S') + f'_{time.time_ns() % 1000000:06d}')
            start = {'swingUp': True, 'stab': a.stab, 'swKind': 1 if kind == 'rl' else 0}
            meta = {'purpose': 'onboard', 'controller': 'rl_swingup_pid' if kind == 'rl' else 'swingup_pid',
                    'controller_label': ('RL swing-up' if kind == 'rl' else 'Swing-up') + ' + ' + {1: 'PID', 2: 'pole placement', 3: 'LQR'}[a.stab] + ' balance (test)',
                    'start': start, 'controller_period_s': .004, 'onboard_params': d.onboard_params(),
                    'source_script': 'rl/rig_run.py', 'policy': 'rl/candidates/residual_125k_s64.npz' if kind == 'rl' else None}
            d.start_record(path, meta)
            try:
                d.inhibit = False
                r = d.run_onboard(**start); print(f"  started: {r.get('mode')}", flush=True)
                t0 = time.monotonic(); seen = False
                while time.monotonic() - t0 < a.seconds:
                    st = d.status.get('state'); seen = seen or st == 'RUNNING'
                    if (seen and st != 'RUNNING') or st in ('FAULT', 'CONNECTION_ERROR', 'DISCONNECTED'):
                        print(f'  run ended by the device: {st}'); break
                    time.sleep(.05)
            finally:
                d.stop(); time.sleep(.5); d.finish_record()
            for _, e in list(d.events)[-6:]:
                if any(w in e for w in ('SAFE', 'TRIP', 'LOST', 'FAULT', 'limit')):
                    print('  event:', e)
            results.append(summarize(path, cfg, kind))
        print('\nsummary:')
        for kind in ('energy', 'rl'):
            rs = [r for r in results if r and r['label'] == kind]
            if rs:
                ok = [r for r in rs if r['held']]
                print(f"  {kind:6s}: held {len(ok)}/{len(rs)}"
                      + (f", catch {np.median([r['t_catch'] for r in ok]):.2f} s, arm max while swinging "
                         f"{np.median([r['arm_swing'] for r in rs]):.0f} deg (worst {max(r['arm_swing'] for r in rs):.0f})" if ok else ''))
        return 0
    finally:
        d.stop()
        try:
            if a.i_limit is not None:
                time.sleep(.3); d.rpc('ONBOARD_CONFIG', params={'iLimit': 0}); print('iLimit restored to 0')
        except Exception as e:
            print('could not restore iLimit:', e)
        try:
            if d.status.get('state') == 'FAULT':
                time.sleep(.3); d.rpc('CLEAR_FAULT'); time.sleep(.3)
            if a.max_duty is not None and d.config.get('maxDuty') != orig_duty:
                time.sleep(.5); import copy; c2 = copy.deepcopy(d.config); c2['maxDuty'] = orig_duty; d.apply(c2); print('maxDuty restored to', d.config.get('maxDuty'))
        except Exception as e:
            print('could not restore maxDuty:', e)
        d.close()


if __name__ == '__main__':
    raise SystemExit(main())
