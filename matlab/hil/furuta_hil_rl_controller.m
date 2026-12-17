function [duty, st] = furuta_hil_rl_controller(s, st, D)
%FURUTA_HIL_RL_CONTROLLER The rig's RL swing-up (energy law + residual policy, firmware/include/onboard_policy.h) + LQR balance, in MATLAB.
%   Same signature as furuta_hil_controller. The policy is the network compiled into the firmware (weights parsed from the
%   header), run once per 4 ms row exactly as onboard.h does: raw readings, its own 5-frame / 5-action history, the energy
%   law's duty as one input. Rows the link skipped are filled in by interpolating the readings, so the history keeps its 4 ms
%   spacing. Differences from the firmware: velocities for the energy law's base duty come from filtered differences (the
%   firmware uses its model observer), and the policy sees this link's rows (no extra delay beyond USB + UDP).
if isempty(st)
    st = struct('t', s.t, 'th0', s.th0, 'th1', s.th1, 'w0', 0, 'w1', 0, 'mode', 1, 'first', true, 'n', s.n, ...
        'pol', furuta_hil_policy_load(), 'obs', furuta_hil_observer('init', D), 'uLast', 0, 'pidSum', 0, 'wasStab', false, 'polOn', false, 'ph', [], 'pa', zeros(1, 5), 'pth0', 0, 'pth1', 0, 'uBase', 0);
end
P = D.pl; pol = st.pol;
% interpolate skipped rows for the policy history
gap = s.n - st.n;
if gap > 1 && st.polOn
    for k = 1:min(gap - 1, 10)
        f = k / gap; a0 = st.th0 + f*(s.th0 - st.th0); a1 = st.th1 + f*wrap(s.th1 - st.th1);
        [st, ~] = pol_step(st, pol, a0, a1, st.uBase);
        [st.obs, ~] = furuta_hil_observer('step', st.obs, a0, a1, st.uLast);
    end
end
st.n = s.n;
[st.obs, x] = furuta_hil_observer('step', st.obs, s.th0, s.th1, st.uLast);   % the firmware's observer: state now, lag compensated
st.t = s.t; st.th0 = s.th0; st.th1 = s.th1;
catchOk = abs(x(2)) < D.catchTh1 && abs(x(4)) < D.catchW1;
if st.first, st.mode = 1 + catchOk; st.first = false; end
if st.mode == 1
    if abs(x(1)) > D.safeTh0, st.mode = 0; elseif catchOk, st.mode = 2; end
elseif st.mode == 2
    if abs(x(1)) > D.safeTh0, st.mode = 0; elseif abs(x(2)) > D.exitTh1, st.mode = 1; end
end
switch st.mode
    case 2
        % the PID balance the rig runs use (stab 1: stab_pid.slx): PD on theta1, PID on theta0, arm integral reset on each catch
        if ~st.wasStab, st.pidSum = 0; end
        duty = D.pid_Kp1*x(2) + D.pid_Kd1*x(4) + D.pid_Kp0*x(1) + D.pid_Ki0*st.pidSum + D.pid_Kd0*x(3); st.polOn = false;
    case 1
        st.uBase = energy_law(x, D, P);
        if ~st.polOn, st = pol_reset(st, s.th0, s.th1); end
        [st, duty] = pol_step(st, pol, s.th0, s.th1, st.uBase);
    otherwise, duty = 0; st.polOn = false;
end
st.pidSum = st.pidSum + D.Ts*x(1); st.wasStab = st.mode == 2;
duty = min(max(duty, -.5), .5); st.uLast = duty;
end

function st = pol_reset(st, th0, th1)
f = pol_frame(th0, th1, th0, th1);
st.ph = repmat(f, 5, 1); st.pa = zeros(1, 5); st.pth0 = th0; st.pth1 = th1; st.polOn = true;
end

function f = pol_frame(th0, th1, th0p, th1p)
Ts = 0.004;
f = [th0, sin(th1), cos(th1), (th0 - th0p)/Ts/20, wrap(th1 - th1p)/Ts/30];
end

function [st, duty] = pol_step(st, pol, th0, th1, base)
f = pol_frame(th0, th1, st.pth0, st.pth1); st.pth0 = th0; st.pth1 = th1;
st.ph = [st.ph(2:end, :); f];
o = [reshape(st.ph.', 1, []), st.pa, base/pol.uMax]; o = min(max(o, -10), 10);
h1 = max(pol.W1*o.' + pol.b1, 0); h2 = max(pol.W2*h1 + pol.b2, 0); a = tanh(pol.W3*h2 + pol.b3);
st.pa = [st.pa(2:end), a];
duty = min(max(base + pol.residual*a, -pol.uMax), pol.uMax);
end

function u = energy_law(x, D, P)
th0 = x(1); th1 = x(2); w0 = x(3); w1 = x(4);
e = (0.5*P.Jp*w1^2 + P.G*(cos(th1) - 1)) / (2*P.G);
a0 = -D.sw_a_push * min(1, max(-1, D.sw_k_E*(D.sw_E0 - e))) * tanh(w1*cos(th1)/D.sw_w_sign);
if e < -1 + D.sw_kick_E, a0 = D.sw_a_kick; end
a0 = a0 - D.sw_wc^2*th0 - 2*D.sw_zc*D.sw_wc*w0;
sf = tanh(w0/D.sw_w_fric); coul = P.tcp*max(sf, 0) + P.tcn*min(sf, 0);
sa = tanh(a0/D.sw_a_stick); stat = P.tsp*max(sa, 0) + P.tsn*min(sa, 0);
g = exp(-(w0/D.sw_w_stick)^2);
i = P.Ja*a0 + P.Beq*w0 + coul + D.sw_stick_gain*g*(stat - coul);
i = min(D.sw_i_max, max(-D.sw_i_max, i));
u = (P.Rm*i + P.Kb*w0)/P.Vs;
u = min(D.sw_u_max, max(-D.sw_u_max, u));
end

function a = wrap(a), a = mod(a + pi, 2*pi) - pi; end
