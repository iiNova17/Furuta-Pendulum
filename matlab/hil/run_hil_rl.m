here = fileparts(mfilename('fullpath')); cd(here); addpath(here);
log = furuta_hil_run(@furuta_hil_rl_controller, 8);
writetable(log, fullfile(here, 'last_hil_rl_run.csv'));
i1 = find(log.mode == 2, 1);
if isempty(i1), fprintf('never reached balance mode\n'); else, fprintf('balance mode first at %.2f s\n', log.t(i1) - log.t(1)); end
fprintf('arm max %.0f deg, final pend %.1f deg, final arm %.1f deg, duty max %.2f, current max %.2f A\n', rad2deg(max(abs(log.th0))), rad2deg(log.th1(end)), rad2deg(log.th0(end)), max(abs(log.duty)), max(abs(log.i)));
[m, k] = max(log.calc_ms); fprintf('max calc %.1f ms at %d of %d; >10 ms: %d\n', m, k, height(log), sum(log.calc_ms > 10));
exit(0)
