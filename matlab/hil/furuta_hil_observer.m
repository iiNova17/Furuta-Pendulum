function varargout = furuta_hil_observer(varargin)
%FURUTA_HIL_OBSERVER The firmware's model-assisted observer (onboard.h observe(), est_observer.slx) in MATLAB.
%   obs = furuta_hil_observer('init', D)                      once per run
%   [obs, x] = furuta_hil_observer('step', obs, th0, th1, u)  once per 4 ms tick; th1 any angle, u = duty commanded on the
%                                                             previous tick; x = [th0 th1 w0 w1] estimated at the present time
%   The pendulum reading lags the arm encoder by ~10-12 ms; the observer runs the identified model on the duty history,
%   corrects it with an alpha-beta gain against the (delayed) readings and rolls it forward over the lag.
[varargout{1:nargout}] = feval(['f_' varargin{1}], varargin{2:end});
end

function obs = f_init(D)
Ts = D.Ts; nd = max(1, min(16, round(D.estLag/Ts)));
lam = exp(-2*pi*D.estFab*Ts);
obs = struct('D', D, 'Ts', Ts, 'nd', nd, 'uh', zeros(1, nd+1), 'th0b', zeros(1, nd), 'xd', [0 pi 0 0], 'started', false, 'n', 0, ...
    'al', 1 - lam^2, 'be', (1 - lam)^2, 'sub', D.estSub);
end

function [obs, x] = f_step(obs, th0, th1, u)
D = obs.D; Ts = obs.Ts; nd = obs.nd; th1w = wrap(th1);
uNow = min(max(u, -.5), .5);
obs.uh = [obs.uh(2:end), uNow];                      % duty history, oldest first (index 1 = oldest)
th0then = obs.th0b(1); obs.th0b = [obs.th0b(2:end), th0];
if ~obs.started
    obs.started = true; xp = [th0, th1w, 0, 0];
else
    q = [obs.xd(1), wrap(obs.xd(2)), obs.xd(3), obs.xd(4)];
    for k = 1:obs.sub, q = rk4(q, obs.uh(1), Ts/obs.sub, D); end
    xp = q;
end
obs.n = obs.n + 1;
r0 = th0then - xp(1); r1 = wrap(th1w - xp(2));
if obs.n <= nd, r0 = 0; end
obs.xd = [xp(1) + obs.al*r0, xp(2) + obs.al*r1, xp(3) + obs.be/Ts*r0, xp(4) + obs.be/Ts*r1];
xr = obs.xd;
for j = 2:nd+1, for k = 1:obs.sub, xr = rk4(xr, obs.uh(j), Ts/obs.sub, D); end, end
x = [xr(1), wrap(xr(2)), xr(3), xr(4)];
if ~all(isfinite(x)), x = [th0, th1w, 0, 0]; end
end

function s = rk4(s, d, h, D)
k1 = rhs(s, d, D); k2 = rhs(s + h/2*k1, d, D); k3 = rhs(s + h/2*k2, d, D); k4 = rhs(s + h*k3, d, D);
s = s + h/6*(k1 + 2*k2 + 2*k3 + k4);
end

function dx = rhs(s0, d, D)
w0 = s0(3); w1 = s0(4); sn = sin(s0(2)); c = cos(s0(2));
if d ~= 0, i = (d*D.pl_Vs - D.pl_Kb*w0)/D.pl_Rm; else, i = 0; end
if w0 > 0, tc = D.pl_tcp; else, tc = D.pl_tcn; end
fr = tc*tanh(w0/D.pl_eps);
f0 = i - D.pl_Beq*w0 - 2*D.pl_Jp*sn*c*w0*w1 + D.pl_h*sn*w1^2;
f1 = D.pl_Jp*sn*c*w0^2 - D.pl_b1*w1 - D.pl_tp*tanh(w1/D.pl_eps1) + D.pl_G*sn;
m11 = D.pl_Ja + D.pl_Jp*sn^2; m12 = D.pl_h*c; m22 = D.pl_Jp; det = m11*m22 - m12^2;
if D.pl_tsp > 0 && abs(w0) < D.pl_stick_band
    need = f0 - m12*f1/m22 + det*w0/(m22*D.pl_stick_T);
    if need <= D.pl_tsp && need >= -D.pl_tsn, fr = need; end
end
f0 = f0 - fr;
dx = [w0, w1, (m22*f0 - m12*f1)/det, (-m12*f0 + m11*f1)/det];
end

function a = wrap(a), a = mod(a + pi, 2*pi) - pi; end
