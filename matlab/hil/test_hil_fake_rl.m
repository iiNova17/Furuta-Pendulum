% Runs furuta_hil_run against matlab/hil/fake_rig.py (simulated plant, no hardware).
here = fileparts(mfilename('fullpath')); cd(here); addpath(here);
system(['start /b "" "' fullfile(here, '..', '..', '.venv', 'Scripts', 'python.exe') '" fake_rig.py --seconds 13 > fake_out.txt 2>&1']);
log = furuta_hil_run(@furuta_hil_rl_controller, 12);
pause(2); disp(fileread('fake_out.txt'));
i1 = find(log.mode == 2, 1);
if isempty(i1), disp('never caught'); else, fprintf('first balance mode at t=%.2f s\n', log.t(i1) - log.t(1)); end
fprintf('final th1 %.1f deg, arm %.1f deg, max arm %.1f deg\n', rad2deg(log.th1(end)), rad2deg(log.th0(end)), rad2deg(max(abs(log.th0))));
[m, k] = max(log.calc_ms); fprintf('max calc %.1f ms at sample %d of %d; samples >10 ms: %d\n', m, k, height(log), sum(log.calc_ms > 10));
exit(0)
