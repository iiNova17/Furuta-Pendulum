"""Stand-in for hil_bridge.py without hardware: simulates the identified plant in real time (250 Hz state packets,
duty with 4 ms hold, slew 100/s, +-0.45 clip as the firmware) and speaks the same UDP protocol. For testing the MATLAB side.
    desktop\\.venv: ..\\.venv\\Scripts\\python matlab/hil/fake_rig.py --seconds 12 [--th1 3.1]"""
import argparse, math, socket, struct, sys, time
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'desktop'))
from furuta_lab import twin_core as T, estimation as E
ap = argparse.ArgumentParser(); ap.add_argument('--seconds', type=float, default=12.); ap.add_argument('--th1', type=float, default=math.pi - .02)
ap.add_argument('--maxduty', type=float, default=.5); ap.add_argument('--twin-port', type=int, default=47003); ap.add_argument('--timeout-ms', type=float, default=50)
a = ap.parse_args()
p, Vs = T.load_model()
def rk4(x, d, h):
    k1, _ = E.rhs(x, d, p, Vs); k2, _ = E.rhs([x[i] + .5*h*k1[i] for i in range(4)], d, p, Vs)
    k3, _ = E.rhs([x[i] + .5*h*k2[i] for i in range(4)], d, p, Vs); k4, _ = E.rhs([x[i] + h*k3[i] for i in range(4)], d, p, Vs)
    return [x[i] + h/6*(k1[i] + 2*k2[i] + 2*k3[i] + k4[i]) for i in range(4)], _
out = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); inn = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
inn.bind(('127.0.0.1', 47002)); inn.setblocking(False)
gaps = []
x = [0., a.th1, 0., 0.]; d = 0.; thbuf = [a.th1] * 40; target = 0.; stamp = None; n = 0; t = 0.; t0 = time.perf_counter(); next_t = t0
# th1 in the model: 0 = upright?  the model's theta1 = 0 upright (twin_core); the packet sends the same wrapped angle
while time.perf_counter() - t0 < a.seconds:
    for _ in range(4):                                   # 4 ms = 4 x 1 ms
        while True:
            try: b, _ = inn.recvfrom(64)
            except BlockingIOError: break
            v = struct.unpack('<2d', b)[0]; target = max(-a.maxduty, min(a.maxduty, v)); now_ = time.perf_counter(); gaps.append(now_ - stamp) if stamp is not None else None; stamp = now_
        s = 100 * .001; d += max(-s, min(s, target - d))
        x, cur = rk4(x, d, .001); t += .001; thbuf.append(x[1]); del thbuf[0]
    n += 1
    th1 = (thbuf[-1 - 10] + math.pi) % (2*math.pi) - math.pi      # the pendulum sensor reads ~10.5 ms late
    th1 = round(th1 / (2*math.pi/4096)) * (2*math.pi/4096)
    pkt = struct.pack('<6d', t, x[0], th1, cur, d, n); out.sendto(pkt, ('127.0.0.1', 47001))
    if a.twin_port: out.sendto(pkt, ('127.0.0.1', a.twin_port))     # the twin window, as hil_bridge.py does
    if stamp is not None and time.perf_counter() - stamp > a.timeout_ms * 1e-3: print('HOST_TIMEOUT'); break
    next_t += .004; time.sleep(max(0, next_t - time.perf_counter()))
print('end; arm %.1f deg pend %.1f deg' % (math.degrees(x[0]), math.degrees(th1)))
if gaps:
    g = sorted(gaps); print('duty gaps: %d, median %.1f ms, p99 %.1f ms, max %.1f ms, > 50 ms: %d' % (len(g), 1e3*g[len(g)//2], 1e3*g[int(.99*len(g))], 1e3*g[-1], sum(x > .05 for x in g)))
