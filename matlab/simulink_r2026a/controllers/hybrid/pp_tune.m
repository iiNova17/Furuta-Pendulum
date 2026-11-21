function S = pp_tune(varargin)
%PP_TUNE Pole-placement design cases for stab_pole_placement.slx, checked in the harness (2026-11-21).
%   S = pp_tune()                 all cases below, harness runs, results in pp_tune_results.mat
%   S = pp_tune('Cases', idx)     only those rows of the case table
%   S = pp_tune('Harness', false) linear checks only (seconds)
%   S = pp_tune('OnlyMC', true)   add the perturbed-plant push tests to an existing pp_tune_results.mat
%
%   A case is a dominant pair from an overshoot OS and a 2 % settling time Ts,
%       zeta = -ln(OS) / sqrt(pi^2 + ln^2(OS)),  sigma = 4 / Ts,  wd = sigma sqrt(1 - zeta^2) / zeta,
%   plus two further poles. The open-loop poles of the design model (20 Nov) are 0, +12.128, -12.714 and
%   -33.496 rad/s. K = place(Ad, Bd, exp(poles Ts)) on the 4 ms discrete model, exactly as ctrl_hybrid_design.m.
%   Linear checks: phase and delay margin of the loop broken at the duty, peak duty for a 5 deg lean, and a 10 deg arm
%   step. Harness: balance, push, arm_step (45 deg) and swingup at 10 and 15 ms pendulum lag (rig 9-15 ms), with the
%   PID (stab 1) and LQR (stab 3) for reference. Also the linear sweep that relaxes OS by 2 %-points and Ts by 5 ms per
%   step from the specs (10 %, 0.15 s), and a grid of delay margin and duty over (OS, Ts). Finally the push test of the
%   chosen case on 10 plants drawn from twice the parameter standard errors (run_sim 'Perturb', 2), as for the PID.
o = struct('Cases', [], 'Harness', true, 'OnlyMC', false);
for k = 1:2:numel(varargin), o.(varargin{k}) = varargin{k + 1}; end
here = fileparts(mfilename('fullpath'));
if o.OnlyMC
    L = load(fullfile(here, 'pp_tune_results.mat')); S = L.S; S = add_mc(S);
    save(fullfile(here, 'pp_tune_results.mat'), 'S'); return
end
cfg0 = harness_config(); A = cfg0.lin.A_up; B = cfg0.lin.Bd_up; Ts = cfg0.Ts;
Pd = c2d(ss(A, B, eye(4), 0), Ts);
ol = eig(A); mirror = -max(real(ol));                  % mirror of the unstable pole, -12.128
% name, OS, Ts, two further poles, note
C = {'A',       0.10,  0.15, [-33.496, 4*mirror],  'specs; keep -33.5, 4 x mirror of the unstable pole'
     'B',       0.10,  0.15, [-4, -5]*(4/0.15),    'specs; 4 x and 5 x the dominant real part'
     'C0',      0.10,  0.15, [-33.496, 1.5*mirror], 'specs; keep -33.5, 1.5 x mirror'
     'C1',      0.05,  0.20, [-33.496, 1.5*mirror], ''
     'C2',      0.02,  0.23, [-33.496, 1.5*mirror], 'first to pass at 15 ms lag'
     'C3',      0.01,  0.22, [-33.496, 1.5*mirror], ''
     'C4',      0.005, 0.20, [-33.496, 1.5*mirror], ''
     'C5',      0.005, 0.22, [-33.496, 1.5*mirror], 'chosen (ctrl_hybrid_design.m)'};
if ~isempty(o.Cases), C = C(o.Cases, :); end
S.ol = ol; S.Ts = Ts; S.when = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm'));
for k = 1:size(C, 1)
    c = lin_case(Pd, Ts, C{k, 2}, C{k, 3}, C{k, 4});
    c.name = C{k, 1}; c.note = C{k, 5};
    fprintf('%-3s OS %5.1f %%  Ts %.3f s  poles %s\n    K [%.4f %.4f %.4f %.4f]  PM %.1f deg  DM %.1f ms  duty(5 deg) %.2f  arm step OS %.1f %%\n', ...
        c.name, 100*c.os, c.ts, mat2str(round(c.poles, 2)), c.K, c.pm, 1e3*c.dm, c.duty5, c.armOS);
    S.cases(k) = c; %#ok<AGROW>
end
% the linear sweep that relaxed OS faster than Ts (case C0 onwards), and the (OS, Ts) grid
for k = 0:40
    S.sweep(k + 1) = lin_case(Pd, Ts, 0.10 + 0.02*k, 0.15 + 0.005*k, [-33.496, 1.5*mirror]);
end
S.grid.os = [0.005 0.01 0.02 0.05 0.10 0.15 0.20 0.30]; S.grid.ts = 0.15:0.01:0.40;
for i = 1:numel(S.grid.os)
    for j = 1:numel(S.grid.ts)
        g = lin_case(Pd, Ts, S.grid.os(i), S.grid.ts(j), [-33.496, 1.5*mirror]);
        S.grid.dm(i, j) = g.dm; S.grid.duty(i, j) = g.duty5; S.grid.pm(i, j) = g.pm;
    end
end
if o.Harness
    scs = {'balance', 'push', 'arm_step', 'swingup'}; lags = [10 15];
    ref = {'pid', struct('stab', 1); 'lqr', struct('stab', 3)};
    for k = 1:numel(S.cases)
        ctrl = struct('stab', 2, 'pp', struct('poles', S.cases(k).poles));
        S.cases(k).runs = run_set(ctrl, scs, lags, cfg0);
        fprintf('%-3s harness: %s\n', S.cases(k).name, summary(S.cases(k).runs));
    end
    for k = 1:size(ref, 1)
        S.ref.(ref{k, 1}) = run_set(ref{k, 2}, scs, lags, cfg0);
        fprintf('%-3s harness: %s\n', upper(ref{k, 1}), summary(S.ref.(ref{k, 1})));
    end
    P0 = ctrl_hybrid_design(cfg0);
    S.ref.lqr_lin = lin_K(Pd, Ts, P0.lqr.K);
    if isempty(o.Cases), S = add_mc(S); end
end
if isempty(o.Cases) && o.Harness
    save(fullfile(here, 'pp_tune_results.mat'), 'S');
    fprintf('wrote %s\n', fullfile(here, 'pp_tune_results.mat'));
end
end

function S = add_mc(S)
% push test of the chosen case (last row) on 10 perturbed plants, each with its own noise seed
c = S.cases(end); ctrl = struct('stab', 2, 'pp', struct('poles', c.poles));
for m = 1:10
    R = run_sim('ctrl_hybrid.slx', 'push', 'Params', ctrl, 'Perturb', 2, 'Seed', m);
    S.mc.pass(m) = R.pass; S.mc.fault(m) = R.fault; S.mc.itae(m) = R.metrics.ITAE;
end
fprintf('%s on 10 perturbed plants: %d passed, ITAE %s\n', c.name, sum(S.mc.pass), mat2str(round(S.mc.itae, 3)));
end

function c = lin_case(Pd, Ts, os, ts, extra)
zeta = -log(os)/sqrt(pi^2 + log(os)^2); sig = 4/ts; wn = sig/zeta; wd = wn*sqrt(1 - zeta^2);
poles = [-sig + 1j*wd, -sig - 1j*wd, extra];
K = place(Pd.A, Pd.B, exp(poles*Ts));
c = lin_K(Pd, Ts, K);
c.os = os; c.ts = ts; c.zeta = zeta; c.wn = wn; c.poles = poles;
end

function c = lin_K(Pd, Ts, K)
m = allmargin(ss(Pd.A, Pd.B, K, 0, Ts));
c.K = K; c.pm = min(m.PhaseMargin); c.dm = Ts*min(m.DelayMargin); c.gm = m.GainMargin;
N = 500; t = (1:N)*Ts;
x = [0; deg2rad(5); 0; 0]; u = zeros(1, N); th1 = zeros(1, N);
for n = 1:N, u(n) = -K*x; x = Pd.A*x + Pd.B*u(n); th1(n) = x(2); end
c.duty5 = max(abs(u)); c.lean = struct('t', t, 'th1', th1, 'u', u);
r = deg2rad(10); x = zeros(4, 1); u = zeros(1, N); th0 = zeros(1, N);
for n = 1:N, u(n) = -K*(x - [r; 0; 0; 0]); x = Pd.A*x + Pd.B*u(n); th0(n) = x(1); end
y = th0/r; c.armOS = 100*max(0, max(y) - 1); c.armTs = t(min(N, find(abs(y - 1) > 0.02, 1, 'last') + 1));
c.step = struct('t', t, 'th0', th0, 'u', u);
end

function R = run_set(ctrl, scs, lags, cfg0)
for s = 1:numel(scs)
    for L = lags
        cfg = cfg0; cfg.sens.pend_delay = L/1e3;
        r = run_sim('ctrl_hybrid.slx', scs{s}, 'Params', ctrl, 'Cfg', cfg);
        R.(sprintf('%s_%d', scs{s}, L)) = struct('t', r.t, 'th0', r.th0, 'th1', r.th1, 'r', r.r, 'u', r.u, 'i', r.i, ...
            'mode', r.mode, 'pass', r.pass, 'fault', r.fault, 'metrics', r.metrics);
    end
end
end

function s = summary(R)
s = '';
for f = fieldnames(R)'
    r = R.(f{1}); s = [s sprintf(' %s %d/%d %.3f', f{1}, r.pass, r.fault, r.metrics.ITAE)]; %#ok<AGROW>
end
end
