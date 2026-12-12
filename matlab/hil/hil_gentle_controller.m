function [duty, st] = hil_gentle_controller(s, st, ~)
%HIL_GENTLE_CONTROLLER First rig check of the HIL link: a slow 0.08 duty sine on the arm (about 3 deg of arm swing), no feedback.
if isempty(st), st = struct('t0', s.t, 'mode', 1); end
duty = 0.08 * sin(2*pi*0.5*(s.t - st.t0));
end
