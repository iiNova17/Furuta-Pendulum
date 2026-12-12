"""Fit the largest tilted ellipse [th1, w1] P [th1, w1]' < 1 that contains no state some plant fails to hold (catch_window.npz)."""
import numpy as np
d = np.load('catch_window.npz'); th, w, hold = d['th'], d['w'], d['hold']
allp = hold.all(0); T, W = np.meshgrid(th, w, indexing='ij')
bad = np.c_[T[~allp], W[~allp]]; good = np.c_[T[allp], W[allp]]
best = None; rng = np.random.default_rng(0)
for _ in range(200000):
    sc = 10 ** rng.uniform(-1.5, 1.5)            # w scale [rad/s per rad]
    rho = rng.uniform(-.95, .95)                 # tilt
    P = np.array([[1, rho / sc], [rho / sc, 1 / sc ** 2]])
    if np.linalg.eigvalsh(P).min() <= 0: continue
    q = np.einsum('ni,ij,nj->n', bad, P, bad).min()
    if q <= 0: continue
    P = P / q * .9                               # 10 % margin on the squared form
    mx_th = 1 / np.sqrt(P[0, 0] - P[0, 1] ** 2 / P[1, 1]); mx_w = 1 / np.sqrt(P[1, 1] - P[0, 1] ** 2 / P[0, 0])
    if mx_th > th.max() or mx_w > w.max(): continue          # only trust what the grid covered
    area = np.pi / np.sqrt(np.linalg.det(P))
    inc = np.einsum('ni,ij,nj->n', good, P, good) < 1
    if best is None or area > best[0]: best = (area, P, inc.sum())
area, P, n = best
print('P =', P.tolist(), 'area', round(area, 3), 'good grid pts inside', n, '/', len(good), '(box area', round(4 * .349 * 8, 3), ')')
e = np.linalg.eigh(P)
print('semi-axes', 1 / np.sqrt(e[0]), 'max |th1| deg', np.degrees(1 / np.sqrt(P[0, 0] - P[0, 1] ** 2 / P[1, 1])), 'max |w1|', 1 / np.sqrt(P[1, 1] - P[0, 1] ** 2 / P[0, 0]))
np.save('catch_P.npy', P)
