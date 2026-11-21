"""Record each sim_twin scenario (graphs left, Unreal right) to an MP4 with ffmpeg gdigrab."""
import ctypes
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(r'D:\Furuta-Pendulum')
import imageio_ffmpeg  # noqa: E402  (pip install imageio-ffmpeg: bundles an ffmpeg binary)
FF = Path(imageio_ffmpeg.get_ffmpeg_exe())
OUT = ROOT / 'videos'; OUT.mkdir(exist_ok=True)
PYW = ROOT / '.venv/Scripts/pythonw.exe'; SIM = ROOT / 'desktop/scripts/sim_twin.py'
U = ctypes.windll.user32

JOBS = [
    ('closed_swingup_pid', ['closed', '--stab', '1']),
    ('closed_swingup_lqr', ['closed', '--stab', '3']),
    ('openloop_demo_bangbang', ['open', '--demo']),
    ('openloop_freeswing', ['open', 'data/runs/20261120_190625_b0_freeswing1']),
    ('openloop_validation1', ['open', 'data/runs/20261120_194652_b1_validation']),
    ('openloop_validation2', ['open', 'data/runs/20261120_201250_b1_validation2']),
    ('openloop_validation3', ['open', 'data/runs/20261120_201405_b1_validation3']),
    ('openloop_chirp', ['open', 'data/runs/20261120_200513_b1_chirp']),
]
if len(sys.argv) > 1:
    JOBS = [j for j in JOBS if j[0] in sys.argv[1:]] + [(n, n.split(':')[1].split()) for n in sys.argv[1:] if ':' in n]


def find(title_part):
    found = []
    @ctypes.WINFUNCTYPE(ctypes.c_bool, ctypes.c_void_p, ctypes.c_void_p)
    def cb(h, _):
        if U.IsWindowVisible(h):
            b = ctypes.create_unicode_buffer(256); U.GetWindowTextW(h, b, 256)
            if title_part in b.value:
                found.append(h)
        return True
    U.EnumWindows(cb, 0)
    return found


for name, args in JOBS:
    for h in find('RIPTwin'):
        U.ShowWindow(h, 9); U.SetWindowPos(ctypes.c_void_p(h), ctypes.c_void_p(-1), 0, 0, 0, 0, 0x0003)   # topmost
    p = subprocess.Popen([str(PYW), str(SIM), *args, '--autoclose'], cwd=ROOT)
    t0 = time.time()
    while not find('Furuta simulation') and time.time() - t0 < 120:
        time.sleep(0.1)
    for h in find('Furuta simulation'):
        U.SetWindowPos(ctypes.c_void_p(h), ctypes.c_void_p(-1), 0, 0, 0, 0, 0x0003)
    time.sleep(0.3)
    f = subprocess.Popen([str(FF), '-y', '-loglevel', 'error', '-f', 'gdigrab', '-framerate', '30', '-i', 'desktop',
                          '-c:v', 'libx264', '-preset', 'veryfast', '-pix_fmt', 'yuv420p', '-crf', '23',
                          str(OUT / f'{name}.mp4')], stdin=subprocess.PIPE)
    p.wait()
    f.communicate(b'q', timeout=60)
    for h in find('RIPTwin'):
        U.SetWindowPos(ctypes.c_void_p(h), ctypes.c_void_p(-2), 0, 0, 0, 0, 0x0003)   # not topmost
    print(f'{name}: {(OUT / f"{name}.mp4").stat().st_size / 1e6:.1f} MB', flush=True)
