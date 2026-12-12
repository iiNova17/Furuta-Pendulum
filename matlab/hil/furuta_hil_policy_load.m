function pol = furuta_hil_policy_load()
%FURUTA_HIL_POLICY_LOAD Weights of the policy compiled into the firmware (firmware/include/onboard_policy.h).
persistent cache
if ~isempty(cache), pol = cache; return, end
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
txt = fileread(fullfile(root, 'firmware', 'include', 'onboard_policy.h'));
pol.W1 = mat('W1'); pol.b1 = mat('b1'); pol.W2 = mat('W2'); pol.b2 = mat('b2'); pol.W3 = mat('W3').'; pol.W3 = reshape(pol.W3, 1, []);
pol.b3 = num(txt, 'b3');
pol.residual = num(txt, 'residual');
pol.uMax = num(txt, 'uMax');
assert(size(pol.W1, 2) == 31 && size(pol.W2, 1) == 32 && numel(pol.W3) == 32, 'unexpected policy shape');
cache = pol;
    function v = num(t, name)
        tk = regexp(t, [name '\s*=\s*([-+0-9.eE]+)f'], 'tokens', 'once'); v = str2double(tk{1});
    end
    function m = mat(name)
        t = regexp(txt, ['float ' name '\[[^\]]*\](?:\[[^\]]*\])?\s*=\s*\{(.*?)\};'], 'tokens', 'once');
        rows = regexp(t{1}, '\{([^{}]*)\}', 'tokens');
        if isempty(rows), m = str2double(regexp(t{1}, '[-+0-9.eE]+(?=f)', 'match')).'; else
            m = cell2mat(cellfun(@(r) str2double(regexp(r{1}, '[-+0-9.eE]+(?=f)', 'match')), rows(:), 'UniformOutput', false)); end
    end
end
