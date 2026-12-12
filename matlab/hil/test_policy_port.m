% Checks the MATLAB policy port against the firmware's own replay recording (rl/export/check_recording.csv: th0r,th1r,th0,th1,base,duty).
here = fileparts(mfilename('fullpath')); addpath(here); root = fileparts(fileparts(here));
pol = furuta_hil_policy_load(); fprintf('weights: W1 %dx%d W2 %dx%d W3 %d, residual %.2f uMax %.2f\n', size(pol.W1), size(pol.W2), numel(pol.W3), pol.residual, pol.uMax);
T = readmatrix(fullfile(root, 'rl', 'export', 'check_recording.csv'));
if size(T, 2) < 6, T = readmatrix(fullfile(root, 'rl', 'export', 'check_recording.csv'), 'NumHeaderLines', 1); end
st = struct('ph', [], 'pa', zeros(1,5), 'pth0', 0, 'pth1', 0, 'polOn', false);
worst = 0;
for k = 1:size(T, 1)
    th0 = T(k,3); th1 = T(k,4); base = T(k,5);
    if k == 1
        f = [th0, sin(th1), cos(th1), 0, 0]; st.ph = repmat(f, 5, 1); st.pth0 = th0; st.pth1 = th1;
    end
    [st, d] = local_step(st, pol, th0, th1, base); worst = max(worst, abs(d - T(k,6)));
end
fprintf('worst duty difference over %d ticks: %.2e\n', size(T,1), worst);
exit(0)
function [st, duty] = local_step(st, pol, th0, th1, base)
Ts = 0.004; w = @(a) mod(a + pi, 2*pi) - pi;
f = [th0, sin(th1), cos(th1), (th0 - st.pth0)/Ts/20, w(th1 - st.pth1)/Ts/30]; st.pth0 = th0; st.pth1 = th1;
st.ph = [st.ph(2:end, :); f];
o = [reshape(st.ph.', 1, []), st.pa, base/pol.uMax]; o = min(max(o, -10), 10);
h1 = max(pol.W1*o.' + pol.b1, 0); h2 = max(pol.W2*h1 + pol.b2, 0); a = tanh(pol.W3*h2 + pol.b3);
st.pa = [st.pa(2:end), a]; duty = min(max(base + pol.residual*a, -pol.uMax), pol.uMax);
end
