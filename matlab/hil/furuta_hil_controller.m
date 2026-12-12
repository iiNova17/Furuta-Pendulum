function [duty, st] = furuta_hil_controller(s, st, D)
%FURUTA_HIL_CONTROLLER Energy-law swing-up + LQR balance, a MATLAB port of the firmware's design (onboard.h, no RL).
%   [duty, st] = furuta_hil_controller(s, st, D) with s = FurutaHilLink.read, D = furuta_hil_design, st = state ([] first).
%   Differences from the firmware: velocities come from first-order filtered differences (velFc) instead of the model
%   observer, and the sample time is the bridge's (250 Hz), not the firmware tick. Replace this function with your own.
%   st.mode: 1 swing-up, 2 balance, 0 safe stop.
P = D.pl;
if isempty(st)
    st = struct('t', s.t, 'th0', s.th0, 'th1', s.th1, 'w0', 0, 'w1', 0, 'mode', 1, 'first', true);
end
dt = s.t - st.t;
if dt > 0
    a = 1 - exp(-2*pi*D.velFc*dt);
    st.w0 = st.w0 + a*(wrap(s.th0 - st.th0)/dt - st.w0);
    st.w1 = st.w1 + a*(wrap(s.th1 - st.th1)/dt - st.w1);
    st.t = s.t; st.th0 = s.th0; st.th1 = s.th1;
end
x = [s.th0, s.th1, st.w0, st.w1];
catchOk = abs(x(2)) < D.catchTh1 && abs(x(4)) < D.catchW1;
if st.first, st.mode = 1 + catchOk; st.first = false; end
if st.mode == 1
    if abs(x(1)) > D.safeTh0, st.mode = 0; elseif catchOk, st.mode = 2; end
elseif st.mode == 2
    if abs(x(1)) > D.safeTh0, st.mode = 0; elseif abs(x(2)) > D.exitTh1, st.mode = 1; end
end
switch st.mode
    case 2, duty = -(D.K * x(:));
    case 1, duty = energy_law(x, D, P);
    otherwise, duty = 0;
end
duty = min(max(duty, -1), 1);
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
