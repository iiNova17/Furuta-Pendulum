function D = furuta_hil_design()
%FURUTA_HIL_DESIGN The firmware design (onboard_design.h) and the identified model (model_params.json) as one struct.
here = fileparts(mfilename('fullpath')); root = fileparts(fileparts(here));
txt = fileread(fullfile(root, 'firmware', 'include', 'onboard_design.h'));
tok = regexp(txt, 'constexpr\s+(?:double|int)\s+(\w+)\s*=\s*([-+0-9.eE]+)\s*;', 'tokens');
D = struct();
for k = 1:numel(tok), D.(tok{k}{1}) = str2double(tok{k}{2}); end
m = regexp(txt, '(?<!\w)K\[4\]\s*=\s*\{([^}]*)\}', 'tokens', 'once'); D.K = str2double(strsplit(m{1}, ','));
m = jsondecode(fileread(fullfile(root, 'desktop', 'furuta_lab', 'twin_assets', 'model_params.json')));
D.pl = m.params; D.pl.Vs = m.Vs;
end
