function log = furuta_hil_run(controller, seconds)
%FURUTA_HIL_RUN Run a controller on the rig from MATLAB (HIL mode). Start the bridge first:
%       cd desktop; ..\.venv\Scripts\python -m furuta_lab.hil_bridge --port COM9 --center --seconds 30
%   log = furuta_hil_run()                     % default controller: swing-up + LQR (furuta_hil_controller)
%   log = furuta_hil_run(@my_ctrl, 20)         % my_ctrl(s, st, D) -> [duty, st], same signature
%   Returns the log (t, th0, th1, i, duty, mode, n, lag) and plots it. Ends after `seconds`, when the rig stops
%   sending (device fault / STOP), or on Ctrl+C; always sends duty 0 last.
if nargin < 1 || isempty(controller), controller = @furuta_hil_controller; end
if nargin < 2, seconds = 15; end
D = furuta_hil_design(); link = FurutaHilLink(); cleanup = onCleanup(@() delete(link)); %#ok<NASGU>
% Warm-up: the first call of everything is slow (JIT, file loads) and the firmware faults HOST_TIMEOUT after ~50 ms
w = struct('t', 0, 'th0', 0, 'th1', pi, 'i', 0, 'applied', 0, 'n', 0, 'skipped', 0); wst = [];
for k = 1:20, [~, wst] = controller(setfield(w, 't', k*0.004), wst, D); end %#ok<SFLD>
link.read(0.02); for k = 1:20, link.write(0); end     % warm up the UDP path too (udpport's first sends are slow)
st = []; rows = zeros(0, 8); t0 = tic;
fprintf('waiting for the bridge...\n');
while toc(t0) < seconds
    s = link.read(0.5);
    if isempty(s)
        if ~isempty(rows), fprintf('no state for 0.5 s: run ended\n'); break, end
        continue
    end
    if isempty(rows), t0 = tic; fprintf('running\n'); end
    c0 = tic;
    [duty, st] = controller(s, st, D);
    link.write(duty);
    md = 0; if isfield(st, 'mode'), md = st.mode; end
    rows(end+1, :) = [s.t, s.th0, s.th1, s.i, duty, md, s.n, toc(c0)*1e3]; %#ok<AGROW>
end
link.write(0);
log = array2table(rows, 'VariableNames', {'t','th0','th1','i','duty','mode','n','calc_ms'});
if ~isempty(rows)
    fprintf('%d samples, %.1f Hz, calc time mean %.2f ms max %.2f ms, skipped rows %d\n', height(log), ...
        (height(log)-1)/(log.t(end)-log.t(1)), mean(log.calc_ms), max(log.calc_ms), sum(diff(log.n) > 1));
end
if ~isempty(rows) && usejava('jvm')                 % MATLAB started with -nojvm has no figures
    figure('Name', 'HIL run'); tl = tiledlayout(3, 1);
    nexttile; plot(log.t, rad2deg(log.th0), log.t, rad2deg(log.th1)); ylabel('deg'); legend('arm', 'pendulum'); grid on
    nexttile; plot(log.t, log.duty, log.t, log.i); ylabel('duty / A'); legend('duty', 'current'); grid on
    nexttile; stairs(log.t, log.mode); ylabel('mode'); xlabel('t [s]'); grid on; title(tl, 'MATLAB control (HIL)');
end
end
