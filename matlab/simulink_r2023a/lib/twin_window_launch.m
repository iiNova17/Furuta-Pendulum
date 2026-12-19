function twin_window_launch(port)
%TWIN_WINDOW_LAUNCH Open the digital twin window for hardware in the loop (called by hil_bridge_launch at Run).
%   twin_window_launch()        UDP port 47003, where hil_bridge.py sends the rig's state
%   twin_window_launch(port)
%   The window (desktop/furuta_lab/twin_window.py) is the twin of Furuta Lab's Digital twin tab: the solid rig follows
%   the rig's readings and the cyan ghost is the identified model driven by the applied duty. If a twin window already
%   listens on the port, the new one exits at once, so every Run can call this.
if nargin < 1, port = 47003; end
here = fileparts(mfilename('fullpath'));
repo = fileparts(fileparts(fileparts(here)));             % lib -> simulink_r20xxa -> matlab -> repository
py = fullfile(repo, '.venv', 'Scripts', 'pythonw.exe');
if ~isfile(py), py = fullfile(repo, '.venv', 'Scripts', 'python.exe'); end
if ~isfile(py), warning('hil:twin', 'No Python environment at %s: no twin window.', py); return, end
cmd = sprintf('start "" /D "%s" "%s" -m furuta_lab.twin_window --port %d', fullfile(repo, 'desktop'), py, round(port));
if system(cmd) ~= 0, warning('hil:twin', 'Could not start the twin window (%s).', cmd); end
end
