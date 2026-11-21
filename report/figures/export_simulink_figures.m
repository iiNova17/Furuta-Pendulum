% Export Simulink diagrams of the report to PDF (fig_slx_*.pdf). No model is saved.
here = fileparts(mfilename('fullpath'));
cd('D:/Furuta-Pendulum/matlab/simulink_r2026a');
harness_setup;
load_system('furuta_harness');
load_system('stab_lqr');
load_system('stab_pole_placement');
load_system('est_observer');
rig = 'furuta_harness/Rig/Simulation';
jobs = { ...
    'fig_slx_firmware', [rig '/Firmware']; ...
    'fig_slx_sensors',  [rig '/Sensors']; ...
    'fig_slx_plant',    [rig '/Plant']; ...
    'fig_slx_lqr',      'stab_lqr'; ...
    'fig_slx_observer', 'est_observer'};
for k = 1:size(jobs,1)
    try
        out = fullfile(here, [jobs{k,1} '.pdf']);
        print(['-s' jobs{k,2}], '-dpdf', out);
        fprintf('OK %s\n', out);
    catch e
        fprintf('FAIL %s: %s\n', jobs{k,1}, e.message);
    end
end
bdclose all;
