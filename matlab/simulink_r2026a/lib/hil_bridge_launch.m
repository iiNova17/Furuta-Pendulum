function hil_bridge_launch(port, seconds, timeoutMs)
%HIL_BRIDGE_LAUNCH Start desktop/furuta_lab/hil_bridge.py in its own window (called by FurutaHilBridge at Run).
%   hil_bridge_launch('COM11', 600, 100)
%   The bridge connects to the ESP32 on PORT, zeroes the arm where it is (--center), checks the rig (preflight),
%   switches the firmware to host mode with a TIMEOUTMS duty timeout and forwards state and duty over UDP until the
%   run ends, for at most SECONDS. It uses the repository's Python environment (.venv, see Setup-Furuta-Lab.ps1).
%   It also opens the digital twin window (twin_window_launch), which shows the rig and the model during the run.
here = fileparts(mfilename('fullpath'));
repo = fileparts(fileparts(fileparts(here)));             % lib -> simulink_r20xxa -> matlab -> repository
py = fullfile(repo, '.venv', 'Scripts', 'python.exe');
if ~isfile(py), error('hil:python', 'No Python environment at %s: run Setup-Furuta-Lab.ps1 once.', py); end
cmd = sprintf(['start "HIL bridge (%s)" /D "%s" /high cmd /k ""%s" -m furuta_lab.hil_bridge --port %s --center ' ...
    '--seconds %d --timeout-ms %d""'], port, fullfile(repo, 'desktop'), py, port, round(seconds), round(timeoutMs));
status = system(cmd);
if status ~= 0, error('hil:bridge', 'Could not start the HIL bridge (%s).', cmd); end
twin_window_launch(47003);
fprintf('HIL bridge started on %s (window "HIL bridge (%s)"); waiting for the rig...\n', port, port);
end
