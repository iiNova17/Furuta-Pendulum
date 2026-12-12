"""Largest 4D ellipsoid x'Px < 1 (x = theta0, theta1, w0, w1) with no failing sample inside (catch_window4.npz), 10 % margin."""
import sys
import numpy as np
src = sys.argv[1] if len(sys.argv) > 1 else 'catch_window4.npz'; dst = sys.argv[2] if len(sys.argv) > 2 else 'catch_P4.npy'
d = np.load(src); X, hold = d['X'], d['hold'].all(1)
good, bad = X[hold], X[~hold]; print('samples', len(X), 'hold on all plants', hold.mean().round(3))
LIM = d['lim'] if 'lim' in d else np.array([.7, .6, 4., 14.])                       # only trust what was sampled
def build(L):
    P = L @ L.T + 1e-9 * np.eye(4); q = np.einsum('ni,ij,nj->n', bad, P, bad).min()
    ext = np.sqrt(np.diag(np.linalg.inv(P)))
    return P * max(1 / (q * .81), ((ext / LIM) ** 2).max())                                 # amplitude margin 10 %
def vol(P):
    return 1 / np.sqrt(np.linalg.det(P))
def ncov(P): return (np.einsum('ni,ij,nj->n', good, P, good) < 1).mean()
L = np.linalg.cholesky(np.linalg.inv(np.cov(good.T)) )
best = (vol(build(L)), L); rng = np.random.default_rng(0)
for it in range(30000):
    Ln = best[1] * np.exp(rng.normal(0, .08, (4, 4)) * (rng.random((4, 4)) < .4)) + np.tril(rng.normal(0, .02, (4, 4)))
    Ln = np.tril(Ln)
    if np.any(np.diag(Ln) <= 0): continue
    v = vol(build(Ln))
    if v > best[0]: best = (v, Ln)
P = build(best[1]); np.save(dst, P)
half = 1 / np.sqrt(np.diag(np.linalg.inv(P)) ** -1 * 0 + 1) if False else np.sqrt(np.diag(np.linalg.inv(P)))
print('P =\n', np.array2string(P, precision=4))
print('max extent per state [th0 rad, th1 rad, w0, w1]:', half.round(3), '= th0', round(np.degrees(half[0]), 1), 'deg, th1', round(np.degrees(half[1]), 1), 'deg')
print('good samples inside', ncov(P).round(3), 'bad inside', (np.einsum('ni,ij,nj->n', bad, P, bad) < 1).sum())
# same slice as the old box: th0 = w0 = 0
Q = np.linalg.inv(np.linalg.inv(P)[np.ix_([1, 3], [1, 3])])
print('slice th0=w0=0 area', round(np.pi / np.sqrt(np.linalg.det(Q)), 2), '(2D ellipse 12.9, box 11.2)')
