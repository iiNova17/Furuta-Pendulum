function S = hil_report(out, file)
%HIL_REPORT Summary of a run of furuta_harness on the real rig (Rig = Hardware), from the Run button's output.
%   hil_report(out)                 prints the summary (out = the Simulink output in the base workspace)
%   hil_report(out, 'run.mat')      also saves the logged signals to run.mat
%   S = hil_report(...)             returns the numbers
%   Reports the run length, the controller modes (1 SwingUp, 2 Stabilize, 0 SafeStop), the catch time, the pendulum
%   and arm in the last 3 s, and the round trip of the HIL link: how many controller periods pass between the duty
%   Simulink sends and the duty the ESP32 reports applying (cross-correlation of the two signals).
lg = out.logsout;
v = @(n) squeeze_sig(lg.get(n).Values);
[t, x] = v('x'); [tu, u] = v('duty'); [td, d] = v('d'); [tm, md] = v('mode');
S.T = t(end) - t(1);
S.modes = unique(md(:))';
k = find(md == 2, 1); S.t_catch = NaN; if ~isempty(k), S.t_catch = tm(k) - tm(1); end
s = t >= t(end) - 3;
S.th1_last3 = rad2deg(max(abs(wrap_pi(x(s, 2)))));
S.th0_last3 = rad2deg([min(x(s, 1)), max(x(s, 1))]);
S.closest = rad2deg(min(abs(wrap_pi(x(t > t(1) + 0.2, 2)))));    % closest the pendulum came to upright
% round trip: the applied duty is the sent duty, Ts * lag later (clip and slew aside)
Ts = median(diff(tu)); di = interp1(td, d, tu, 'previous', 'extrap');
a = u - mean(u); b = di - mean(di); L = 12;            % up to 12 periods (48 ms)
c = arrayfun(@(l) sum(a(1:end-l).*b(1+l:end)), 0:L);
[~, j] = max(c); S.lag_periods = j - 1; S.lag_ms = 1e3*(j - 1)*Ts;
fprintf('run %.1f s, modes %s, ', S.T, mat2str(S.modes));
if isnan(S.t_catch), fprintf('never caught\n'); else, fprintf('caught after %.2f s\n', S.t_catch); end
fprintf('closest to upright during the run: %.1f deg (catch zone: within 20 deg)\n', S.closest);
fprintf('last 3 s: pendulum within %.1f deg of upright, arm %.0f..%.0f deg\n', S.th1_last3, S.th0_last3);
fprintf('HIL round trip (sent duty -> applied duty): %d periods = %.0f ms\n', S.lag_periods, S.lag_ms);
if nargin > 1
    save(file, 't', 'x', 'tu', 'u', 'td', 'd', 'tm', 'md', 'S'); fprintf('saved %s\n', file);
end
end

function [t, y] = squeeze_sig(ts)
t = ts.Time; y = ts.Data;
if ndims(y) == 3, y = reshape(permute(y, [3 1 2]), size(y, 3), []); end
end
