here = fileparts(mfilename('fullpath')); cd(here); addpath(here);
log = furuta_hil_run(@hil_gentle_controller, 6);
fprintf('arm range %.1f..%.1f deg, applied duty range %.2f..%.2f\n', rad2deg(min(log.th0)), rad2deg(max(log.th0)), min(log.duty), max(log.duty));
[m, k] = max(log.calc_ms); fprintf('max calc %.1f ms at %d of %d; >10 ms: %d\n', m, k, height(log), sum(log.calc_ms > 10));
exit(0)
