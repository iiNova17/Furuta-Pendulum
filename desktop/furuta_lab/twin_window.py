"""Digital twin in its own window, for hardware in the loop (Simulink drives the rig, Furuta Lab is closed).

    cd desktop; ..\\.venv\\Scripts\\pythonw -m furuta_lab.twin_window [--port 47003] [--no-ghost] [--resync 2]

The same Qt Quick 3D twin as the Digital twin tab of Furuta Lab (twin_view.TwinView, twin_assets/twin.qml): the solid
rig is posed from the rig's readings, and the translucent cyan ghost is the identified model driven by the duty the
firmware applied, re-synced to the measured state every --resync seconds (twin_core.ModelGhost, as in the tab).

Input, UDP on 127.0.0.1:--port (default 47003):
  - the HIL state packet that hil_bridge.py sends to MATLAB (6 little-endian float64:
    [t_s, theta0, theta1, current_A, applied_duty, n], theta1 wrapped, 0 = upright), which hil_bridge.py and
    matlab/hil/fake_rig.py also send here; or
  - RIP1 pose packets (twin_core.pack, source 0 = rig, 1 = model), e.g. from MATLAB twin_send / twin_play.
Only one window listens on a port: a second start exits at once, so every Run can start it without piling up windows.
"""
import argparse
import math
import socket
import struct
import sys
import time

from PySide6 import QtCore, QtWidgets as W

from . import twin_core as T
from .twin_view import TwinView

STATE = struct.Struct('<6d')
PORT = 47003


def q_pend(theta1):
    """Twin pendulum angle (0 hanging) from theta1 (0 upright), in [-pi, pi)."""
    return (theta1 % (2 * math.pi)) - math.pi


def deg(pose, i, pend=False):
    if pose is None:
        return '   —  '
    v = math.degrees(pose[i] + (math.pi if pend else 0.))
    v = (v + 180) % 360 - 180 if pend else v
    return f'{v:+7.1f}°'


class TwinWindow(W.QWidget):
    def __init__(self, sock, ghost=True, resync=2.):
        super().__init__()
        self.setWindowTitle('Furuta pendulum - digital twin (hardware in the loop)')
        self.sock = sock
        self.view = TwinView(self)
        lay = W.QVBoxLayout(self); lay.setContentsMargins(0, 0, 0, 0); lay.addWidget(self.view)
        self.ghost = T.ModelGhost(resync_s=resync) if ghost else None
        self.view.show_ghost(False)
        self.rig = self.model = None
        self.n = 0; self.t_dev = None; self.last_rx = None; self.rx_t = []; self.fps_t = []; self.hud_at = 0.
        self.timer = QtCore.QTimer(self); self.timer.setTimerType(QtCore.Qt.PreciseTimer); self.timer.setInterval(8)
        self.timer.timeout.connect(self.tick); self.timer.start()
        if not self.view.ok:
            W.QMessageBox.critical(self, 'Digital twin', f'The 3D view could not start: {self.view.error}')

    def poll(self):
        while True:
            try:
                data, _ = self.sock.recvfrom(128)
            except (BlockingIOError, OSError):
                return
            now = time.perf_counter()
            if len(data) == STATE.size:
                t, th0, th1, _i, duty, n = STATE.unpack(data)
                if not (math.isfinite(th0) and math.isfinite(th1)):
                    continue
                if self.t_dev is not None and t < self.t_dev - .5:      # a new run: start the model ghost again
                    if self.ghost is not None:
                        self.ghost.reset()
                    self.model = None
                self.t_dev = t; self.n = int(n); self.last_rx = now; self.rx_t.append(now)
                self.rig = (th0, q_pend(th1))
                if self.ghost is not None and math.isfinite(duty):
                    x = self.ghost.feed(t, duty, th0, th1)
                    if x is not None and x[0] is not None and x[1] is not None:
                        self.model = (x[0], q_pend(x[1]))
            else:
                r = T.unpack(data)
                if r:
                    self.last_rx = now; self.rx_t.append(now)
                    if r[0] == 0:
                        self.rig = (r[1], r[2])
                    else:
                        self.model = (r[1], r[2])

    def tick(self):
        if not self.view.ok:
            return
        self.poll()
        now = time.perf_counter()
        self.fps_t.append(now); self.fps_t = [x for x in self.fps_t if now - x < 1.]
        self.rx_t = [x for x in self.rx_t if now - x < 1.]
        if self.rig is not None:
            self.view.set_pose('rig', *self.rig)
        if self.model is not None:
            self.view.show_ghost(True); self.view.set_pose('ghost', *self.model)
        if now - self.hud_at > .1:
            self.hud_at = now
            live = self.last_rx is not None and now - self.last_rx < 1.
            hud = [f'rig    arm {deg(self.rig, 0)}   pend {deg(self.rig, 1, True)}']
            if self.model is not None:
                hud.append(f'model  arm {deg(self.model, 0)}   pend {deg(self.model, 1, True)}')
            hud.append(f'hardware in the loop  ·  {len(self.rx_t)} readings/s  ·  {len(self.fps_t)} fps' if live else
                       f'waiting for the rig on UDP port {self.sock.getsockname()[1]} (press Run in Simulink)')
            self.view.set_hud('\n'.join(hud))

    def closeEvent(self, e):
        self.timer.stop()
        try:
            self.sock.close()
        except OSError:
            pass
        super().closeEvent(e)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--port', type=int, default=PORT)
    ap.add_argument('--no-ghost', action='store_true', help='rig only, no model ghost')
    ap.add_argument('--resync', type=float, default=2., help='re-sync the model ghost to the rig every N s (0 = never)')
    a = ap.parse_args(argv)
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.bind(('127.0.0.1', a.port))
    except OSError:
        return 0                                    # a twin window already listens on this port
    sock.setblocking(False)
    app = W.QApplication.instance() or W.QApplication(sys.argv)
    w = TwinWindow(sock, ghost=not a.no_ghost, resync=a.resync); w.resize(960, 720); w.show()
    return app.exec()


if __name__ == '__main__':
    raise SystemExit(main())
