function vfopid_simulink_check()
%VFOPID_SIMULINK_CHECK Compare the Simulink demos with VFOPID_SIM.
%
%   Runs vfopid_demo.slx and vfopid_demo_var.slx and the same loops with
%   vfopid_sim, then prints the largest output difference and plots both.
%   Run VFOPID_SIMULINK_BUILD first.

    here = fileparts(mfilename('fullpath'));
    addpath(here, fileparts(here));
    G = {1, conv([1 1], conv([0.5 1], [0.2 1]))};

    % Same controllers as in the demo models
    C1 = vfopid(2, 1, 0.5, 0.9, 0.6, 0.01, 'Memory', 1000);
    C2 = vfopid(2, 1, 0.5, @(t) 0.8 + 0.4*exp(-t/2), ...
                @(t,e) 0.5 + 0.3*min(abs(e), 1), 0.01, 'Memory', 1000);

    cases = {'vfopid_demo', C1; 'vfopid_demo_var', C2};
    for i = 1:size(cases, 1)
        mdl = cases{i,1};
        load_system(fullfile(here, [mdl '.slx']));
        out = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
        ys  = out.get('y_out');
        res = vfopid_sim(cases{i,2}, G, 10);
        yS  = interp1(ys.Time, squeeze(ys.Data), res.t);
        err = max(abs(yS - res.y));
        if err < 1e-2, verdict = 'OK'; else, verdict = 'CHECK'; end
        fprintf('%-16s max |y_simulink - y_vfopid_sim| = %.2e  %s\n', mdl, err, verdict);
        figure; plot(res.t, res.y, 'b', res.t, yS, 'r--', 'LineWidth', 1.2);
        grid on; legend('vfopid\_sim', 'Simulink'); xlabel('t [s]'); ylabel('y');
        title(strrep(mdl, '_', '\_'));
    end
end
