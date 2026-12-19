"""HIL bridge (firmware 1.16): the rig's state goes to MATLAB/Simulink over UDP, the duty comes back.

    cd desktop; ..\\.venv\\Scripts\\python -m furuta_lab.hil_bridge --port COM9 --center --seconds 30

State packet to MATLAB (UDP 127.0.0.1:47001), 6 little-endian float64:
    [t_s, theta0, theta1, current_A, applied_duty, n]
    t_s device time [s]; theta0 arm angle [rad] (0 = centre); theta1 pendulum angle [rad], wrapped, 0 = upright;
    current_A from the filtered ADC reading; applied_duty what the H-bridge got; n a row counter (gaps = lost rows).
The same state packet also goes to the twin window (furuta_lab.twin_window, UDP 127.0.0.1:47003, --twin-port 0 = off),
which draws the rig and the identified model driven by the applied duty, as the Digital twin tab of Furuta Lab.
Duty packet from MATLAB (UDP 127.0.0.1:47002): 2 float64 [duty, n]. Duty is in [-1, 1]; the firmware clips it to maxDuty,
slew-limits it, and faults HOST_TIMEOUT (motor off) if none arrives for --timeout-ms. If MATLAB/Simulink pauses for more
than --keepalive-ms, the bridge sends duty 0 itself (the motor coasts, no fault), and it ends the run if MATLAB stays
silent for --silent-s. The bridge also sends duty 0 and STOP when it ends, or on Ctrl+C. Safety trips of the firmware
stay active, and HOST_TIMEOUT still stops the motor if the bridge itself stops.
"""
import argparse
import math
import socket
import struct
import threading
import time

import numpy as np

from .device import Device

STATE = struct.Struct('<6d'); DUTY = struct.Struct('<2d')


def angles(rows, cfg):
    th0 = cfg['armSign'] * rows['count'].astype(float) * 2 * math.pi / cfg['countsPerRev']
    a = cfg['pendSign'] * (rows['pend_raw'].astype(float) - cfg['pendDownRaw']) * 2 * math.pi / 4096 + math.pi
    return th0, (a + math.pi) % (2 * math.pi) - math.pi


def preflight(d):
    c, s = d.config, d.status; p = []
    if not d.identity.get('hostControl'): p.append('firmware without HIL mode (flash 1.16)')
    if s.get('state') != 'DISARMED': p.append(f"device is {s.get('state')}, not DISARMED")
    if not s.get('centered'): p.append('arm not centered (put it at its centre and use --center)')
    if not c.get('maxDuty', 0) > 0: p.append('maxDuty is 0')
    if not c.get('travelCounts', 0) > 0: p.append('travel limit is 0')
    if c.get('pendDownRaw') is None or c.get('pendDownRaw', -1) < 0: p.append('no pendulum-down reference')
    if not c.get('countsPerRev'): p.append('no encoder scale')
    return p


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument('--port', default='COM9'); ap.add_argument('--center', action='store_true')
    ap.add_argument('--seconds', type=float, default=30.); ap.add_argument('--timeout-ms', type=int, default=50)
    ap.add_argument('--state-port', type=int, default=47001); ap.add_argument('--duty-port', type=int, default=47002)
    ap.add_argument('--matlab-host', default='127.0.0.1')
    ap.add_argument('--twin-port', type=int, default=47003, help='also send the state to the twin window (0 = off)')
    ap.add_argument('--preflight', action='store_true', help='check and exit, no motion')
    ap.add_argument('--keepalive-ms', type=float, default=30., help='MATLAB silent this long: send duty 0 (0 = off)')
    ap.add_argument('--silent-s', type=float, default=1., help='MATLAB silent this long after its first duty: end the run')
    a = ap.parse_args(argv)
    d = Device(); d.connect(a.port); time.sleep(1.)
    out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); dest = (a.matlab_host, a.state_port)
    inn = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); inn.bind(('127.0.0.1', a.duty_port)); inn.settimeout(.01)
    tw = socket.socket(socket.AF_INET, socket.SOCK_DGRAM) if a.twin_port else None   # send only (a closed port is harmless)
    try:
        if a.center:
            d.calibrate('arm'); print('arm centered here (count zeroed)'); time.sleep(.5)
        if d.status.get('state') == 'FAULT':
            print('clearing the previous fault:', d.status.get('fault')); d.rpc('CLEAR_FAULT'); time.sleep(.3)
        problems = preflight(d)
        if problems:
            print('NOT READY:\n  - ' + '\n  - '.join(problems)); return 2
        print('READY'); cfg = d.config
        zero, sens = cfg.get('currentZeroMv', 0.) or 0., cfg.get('sensitivityMvA', 1.) or 1.
        if a.preflight: return 0
        n = [0]
        def hook(rows):                        # every new block of rows -> one UDP datagram per row
            th0, th1 = angles(rows, cfg)
            cur = (rows['filtered_mv'].astype(float) - zero) / sens
            for k in range(len(rows)):
                n[0] += 1
                pkt = STATE.pack(rows['device_us'][k] * 1e-6, th0[k], th1[k], cur[k], float(rows['applied'][k]), n[0])
                out.sendto(pkt, dest)
                if tw is not None:
                    try: tw.sendto(pkt, ('127.0.0.1', a.twin_port))
                    except OSError: pass
        d.row_hook = hook
        d.inhibit = False
        r = d.run_host(a.timeout_ms); print('started:', r.get('mode'), 'timeout', r.get('timeoutMs'), 'ms; waiting for MATLAB duty on UDP', a.duty_port)
        t0 = time.monotonic(); got = 0; last_n = -1; lost = 0; d.send_duty(0.); fed = time.monotonic()
        heard = None; fills = 0; longest = 0.      # last MATLAB duty, zero duties sent for it, longest silence
        while time.monotonic() - t0 < a.seconds:
            if d.status.get('state') not in ('RUNNING', 'ARMED_IDLE'):
                print('run ended by the device:', d.status.get('state'), d.status.get('fault', '')); break
            try:
                b, _ = inn.recvfrom(64)
            except socket.timeout:
                now = time.monotonic()
                if not got:
                    if now - fed > .015:       # before MATLAB's first duty: keep the firmware fed with 0
                        d.send_duty(0.); fed = now
                    continue
                silent = now - heard; longest = max(longest, silent)
                if silent > a.silent_s:
                    print(f'MATLAB silent for {silent:.1f} s: ending the run'); break
                if a.keepalive_ms > 0 and silent > a.keepalive_ms * 1e-3 and now - fed > .015:
                    d.send_duty(0.); fed = now; fills += 1             # MATLAB paused: motor coasts on duty 0
                continue
            if len(b) == DUTY.size:
                duty, k = DUTY.unpack(b); got += 1
                if last_n >= 0 and k != last_n + 1: lost += 1
                last_n = k; d.send_duty(max(-1., min(1., duty)) if math.isfinite(duty) else 0.)
                now = time.monotonic()
                if heard is not None: longest = max(longest, now - heard)
                heard = now; fed = now
        print(f'{got} duty packets, {lost} gaps; longest MATLAB silence {1e3 * longest:.0f} ms, {fills} zero duties sent '
              f'while it was silent; final state {d.status.get("state")} {d.status.get("fault", "")}')
    except KeyboardInterrupt:
        print('Ctrl+C')
    finally:
        d.row_hook = None
        try: d.send_duty(0.)
        except Exception: pass
        d.stop(); time.sleep(.3); d.close()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
