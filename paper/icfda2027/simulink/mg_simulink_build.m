function [mdl, src] = mg_simulink_build(blockSource)
%MG_SIMULINK_BUILD  Builds the microgrid of the paper (Fig. 4) in Simulink, with the VFOPID block.
%
%   [MDL, SRC] = MG_SIMULINK_BUILD             uses FOMCON's VFOPID block if it is there
%   [MDL, SRC] = MG_SIMULINK_BUILD('fomcon')   FOMCON's block only (error if missing)
%   [MDL, SRC] = MG_SIMULINK_BUILD('toolbox')  the VFOPID toolbox's own block
%
%   Creates mg_vfopid_simulink.slx in this folder: four copies of the loop of Fig. 4,
%   one per controller of Table 1, fed by the same scenario signals:
%     Loop 1  PID, fixed       classical PID (mg_pid_sys), constant gains
%     Loop 2  FOPID, fixed     VFOPID block, constant [Kp Ki Kd lambda mu] = theta_d
%     Loop 3  PID, tuned       classical PID, gains from the NN tuner (mg_tuner_sys)
%     Loop 4  VFOPID, tuned    VFOPID block, all five ports driven by the NN tuner
%   Plant (Simulink blocks): swing equation 2H d(df)/dt = Pm + P1 + P2 + Pess - PL - D df,
%   droop 1/R and secondary integral Kt, governor 1/(Tg s+1), dead band, limit,
%   turbine 1/(Tt s+1); RES1 1/(Twt s+1), RES2 1/(Tpv s+1); ESS 1/(Tvi s+1) with the
%   limit +-EssMax (0.25 p.u., time-varying in some scenarios).
%   Controller output limit [-1, 1], h = 0.02 s, GL memory L = 2000 samples,
%   fixed-step ode4 (RK4) with step h, as in paper_mg_sim_sched.
%   Scenario input: base-workspace variable mgScen (columns PL W1 W2 H EssMax, one row per
%   sample); mg_simulink_run sets it. SRC says which VFOPID block was used.
%
%   See also: mg_simulink_run, vfopid_sys_in, vfopid_add_to_fomcon

if nargin < 1 || isempty(blockSource), blockSource = 'auto'; end
here = fileparts(mfilename('fullpath')); root = fileparts(here);       % root = paper/icfda2027
addpath(here, fullfile(root, 'microgrid', 'code'));
if exist('vfopid_sys_in', 'file') ~= 2
    addpath(root); setup_toolbox();
    if exist('vfopid_sys_in', 'file') ~= 2
        error('MG:Simulink', ['vfopid_sys_in.m (VFOPID toolbox, folder simulink) is not on the path. ' ...
            'Run vfopid_install in the toolbox root first.']);
    end
end

P = vfopid_mg_params(); P.Memory = 2000;
pol = fullfile(root, 'microgrid', 'policies');
polVF = fullfile(pol, 'sched_policy.mat'); polPID = fullfile(pol, 'schedpid_policy.mat');
qs = load(polVF);
thF = (qs.T.LB + (qs.T.UB - qs.T.LB) .* qs.T.a0).';                   % fixed design theta_d
T1 = paper_sched('init', [thF(1:3) 1 1], true); thPID = T1.LB + (T1.UB - T1.LB) .* T1.a0;
T2 = paper_sched('init', thF);                  thFO  = T2.LB + (T2.UB - T2.LB) .* T2.a0;

[vfLib, src] = pick_block(blockSource);

mdl = 'mg_vfopid_simulink';
if bdIsLoaded(mdl), close_system(mdl, 0); end
f = fullfile(here, [mdl '.slx']); if exist(f, 'file'), delete(f); end
new_system(mdl);
g = @(v) sprintf('%.17g', v);

add_block('simulink/Sources/From Workspace', [mdl '/Scenario'], 'Position', [30 180 130 220], ...
    'VariableName', 'mgScen', 'SampleTime', g(P.Ts), 'Interpolate', 'off', ...
    'OutputAfterFinalValue', 'Holding final value');
add_block('simulink/Signal Routing/Demux', [mdl '/Demux'], 'Outputs', '5', 'Position', [170 120 175 280]);
add_line(mdl, 'Scenario/1', 'Demux/1');
names = {'Loop 1  PID, fixed', 'Loop 2  FOPID, fixed', 'Loop 3  PID, tuned', 'Loop 4  VFOPID, tuned'};
kinds = {'pidfixed', 'fopidfixed', 'pidtuned', 'vfopidtuned'};
for c = 1:4
    y = 40 + 110 * (c - 1); nm = strrep(names{c}, ',', '');
    switch kinds{c}
        case 'pidfixed',    par = thPID;
        case 'fopidfixed',  par = thFO;
        case 'pidtuned',    par = polPID;
        case 'vfopidtuned', par = polVF;
    end
    build_loop(mdl, nm, kinds{c}, [300 y 420 y + 80], vfLib, src, P, par, g);
    for i = 1:5, add_line(mdl, sprintf('Demux/%d', i), sprintf('%s/%d', nm, i), 'autorouting', 'on'); end
end
add_block('simulink/Signal Routing/Mux', [mdl '/Mux'], 'Inputs', '4', 'Position', [520 60 525 420]);
for c = 1:4, add_line(mdl, [strrep(names{c}, ',', '') '/1'], sprintf('Mux/%d', c), 'autorouting', 'on'); end
add_block('simulink/Sinks/To Workspace', [mdl '/df (4 controllers)'], 'Position', [580 225 680 255], ...
    'VariableName', 'df_sl', 'SaveFormat', 'Array', 'SampleTime', g(P.Ts), 'MaxDataPoints', 'inf');
add_line(mdl, 'Mux/1', 'df (4 controllers)/1');
add_block('simulink/Sinks/Scope', [mdl '/Frequency deviation'], 'Position', [580 160 610 190]);
add_line(mdl, 'Mux/1', 'Frequency deviation/1', 'autorouting', 'on');
add_block('simulink/Sinks/To Workspace', [mdl '/theta (tuned VFOPID)'], 'Position', [580 420 680 450], ...
    'VariableName', 'th_sl', 'SaveFormat', 'Array', 'SampleTime', g(P.Ts), 'MaxDataPoints', 'inf');
add_line(mdl, [strrep(names{4}, ',', '') '/2'], 'theta (tuned VFOPID)/1', 'autorouting', 'on');

set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', g(P.Ts), ...
    'StopTime', g(P.Tf), 'SaveTime', 'off', 'SaveOutput', 'off', 'SaveState', 'off');
try, set_param(mdl, 'EnableMultiTasking', 'off'); catch, end
save_system(mdl, f);
fprintf('Built %s with the VFOPID block from %s\n', f, src);
end

% -------------------------------------------------------------------------------------------
function [lib, src] = pick_block(how)
nameC = sprintf('Variable-order\nFOPID controller');
if any(strcmpi(how, {'auto', 'fomcon'}))
    f = which('fod');
    if ~isempty(f) && numel(f) > 4 && strcmpi(f(end-3:end), '.slx')
        load_system(f);
        if getSimulinkBlockHandle(['fod/' nameC]) > 0
            lib = ['fod/' nameC]; src = 'FOMCON library (fod.slx)'; return
        end
    end
    if strcmpi(how, 'fomcon')
        error('MG:Simulink', ['FOMCON''s library has no VFOPID block. Put FOMCON on the path and ' ...
            'run vfopid_add_to_fomcon first.']);
    end
end
if ~isempty(which('vfopid_lib'))
    load_system('vfopid_lib'); lib = 'vfopid_lib/VFOPID'; src = 'VFOPID toolbox library (vfopid_lib.slx)';
else
    lib = ''; src = 'VFOPID toolbox engine (MATLAB System vfopid_sys_in)';
end
end

function b = blk(sys, lib, name, pos, varargin)
b = [sys '/' name];
add_block(lib, b, 'Position', pos, varargin{:});
end

function ln(sys, a, b)
add_line(sys, a, b, 'autorouting', 'on');
end

function build_loop(mdl, name, kind, pos, vfLib, src, P, par, g)
sb = [mdl '/' name];
add_block('built-in/Subsystem', sb, 'Position', pos);
in = {'PL', 'W1', 'W2', 'H', 'EssMax'};
for i = 1:5, blk(sb, 'built-in/Inport', in{i}, [20 40+70*(i-1) 50 54+70*(i-1)]); end
tf = @(T) ['[' g(T) ' 1]'];
M = 'simulink/Math Operations/'; C = 'simulink/Continuous/'; Dc = 'simulink/Discontinuities/';

% ---- plant (Fig. 4)
blk(sb, [M 'Sum'], 'Swing sum', [520 30 545 250], 'Inputs', '++++--', 'IconShape', 'rectangular');
blk(sb, [M 'Gain'], '2H', [440 270 480 300], 'Gain', '2');
blk(sb, [M 'Divide'], 'Inv 2H', [580 120 610 170], 'Inputs', '*/');
blk(sb, [C 'Integrator'], 'Integrator df', [650 130 680 160], 'InitialCondition', '0');
blk(sb, [M 'Gain'], 'D', [580 250 620 280], 'Gain', g(P.D), 'Orientation', 'left');
blk(sb, [M 'Gain'], '-Kt', [720 330 760 360], 'Gain', g(-P.Kt), 'Orientation', 'left');
blk(sb, [C 'Integrator'], 'Integrator xi', [660 330 690 360], 'InitialCondition', '0', 'Orientation', 'left');
blk(sb, [M 'Gain'], 'Droop', [720 390 760 420], 'Gain', g(-1/P.R), 'Orientation', 'left');
blk(sb, [M 'Sum'], 'Sum gov', [620 360 640 400], 'Inputs', '++', 'Orientation', 'left');
blk(sb, [C 'Transfer Fcn'], 'Governor', [510 365 590 395], 'Numerator', '1', 'Denominator', tf(P.Tg), 'Orientation', 'left');
blk(sb, [Dc 'Dead Zone'], 'Dead band', [430 365 470 395], 'LowerValue', g(-P.DeadBand), 'UpperValue', g(P.DeadBand), 'Orientation', 'left');
blk(sb, [Dc 'Saturation'], 'Governor limit', [360 365 400 395], 'UpperLimit', g(P.GovMax), 'LowerLimit', g(-P.GovMax), 'Orientation', 'left');
blk(sb, [C 'Transfer Fcn'], 'Turbine', [280 365 340 395], 'Numerator', '1', 'Denominator', tf(P.Tt), 'Orientation', 'left');
blk(sb, [C 'Transfer Fcn'], 'RES1', [100 100 170 130], 'Numerator', '1', 'Denominator', tf(P.Twt));
blk(sb, [C 'Transfer Fcn'], 'RES2', [100 170 170 200], 'Numerator', '1', 'Denominator', tf(P.Tpv));
blk(sb, [C 'Transfer Fcn'], 'ESS', [330 480 400 510], 'Numerator', '1', 'Denominator', tf(P.Tvi));
blk(sb, [Dc 'Saturation Dynamic'], 'ESS limit', [440 460 480 530]);
blk(sb, [M 'Gain'], '-1', [100 320 130 340], 'Gain', '-1');
ln(sb, 'Turbine/1', 'Swing sum/1'); ln(sb, 'RES1/1', 'Swing sum/2'); ln(sb, 'RES2/1', 'Swing sum/3');
ln(sb, 'ESS limit/1', 'Swing sum/4'); ln(sb, 'PL/1', 'Swing sum/5'); ln(sb, 'D/1', 'Swing sum/6');
ln(sb, 'H/1', '2H/1'); ln(sb, 'Swing sum/1', 'Inv 2H/1'); ln(sb, '2H/1', 'Inv 2H/2');
ln(sb, 'Inv 2H/1', 'Integrator df/1');
ln(sb, 'Integrator df/1', 'D/1'); ln(sb, 'Integrator df/1', '-Kt/1'); ln(sb, '-Kt/1', 'Integrator xi/1');
ln(sb, 'Integrator df/1', 'Droop/1'); ln(sb, 'Droop/1', 'Sum gov/1'); ln(sb, 'Integrator xi/1', 'Sum gov/2');
ln(sb, 'Sum gov/1', 'Governor/1'); ln(sb, 'Governor/1', 'Dead band/1'); ln(sb, 'Dead band/1', 'Governor limit/1');
ln(sb, 'Governor limit/1', 'Turbine/1');
ln(sb, 'W1/1', 'RES1/1'); ln(sb, 'W2/1', 'RES2/1');
ln(sb, 'EssMax/1', 'ESS limit/1'); ln(sb, 'ESS/1', 'ESS limit/2'); ln(sb, 'EssMax/1', '-1/1'); ln(sb, '-1/1', 'ESS limit/3');

% ---- controller: e = 0 - df, output u = ESS power command
blk(sb, [M 'Gain'], 'e = -df', [740 200 780 230], 'Gain', '-1');
ln(sb, 'Integrator df/1', 'e = -df/1');
isVF = any(strcmp(kind, {'fopidfixed', 'vfopidtuned'}));
if isVF
    cn = 'VFOPID';
    if isempty(vfLib)
        blk(sb, 'simulink/User-Defined Functions/MATLAB System', cn, [880 440 980 640], 'System', 'vfopid_sys_in');
    else
        blk(sb, vfLib, cn, [880 440 980 640]);
    end
    set_param([sb '/' cn], 'Ts', g(P.Ts), 'Memory', g(P.Memory), 'UMin', g(P.ULim(1)), 'UMax', g(P.ULim(2)));
    np = 5;
else
    cn = 'PID';
    blk(sb, 'simulink/User-Defined Functions/MATLAB System', cn, [880 440 980 600], 'System', 'mg_pid_sys');
    set_param([sb '/' cn], 'Ts', g(P.Ts), 'UMin', g(P.ULim(1)), 'UMax', g(P.ULim(2)));
    np = 3;
end
ln(sb, 'e = -df/1', [cn '/1']);
lab = {'Kp', 'Ki', 'Kd', 'lambda', 'mu'};
if ischar(par)          % tuned: NN tuner block
    blk(sb, 'simulink/User-Defined Functions/MATLAB System', 'NN tuner', [740 450 820 630], 'System', 'mg_tuner_sys');
    set_param([sb '/NN tuner'], 'PolicyFile', ['''' strrep(par, '''', '''''') ''''], 'Ts', g(P.Ts));
    ln(sb, 'Integrator df/1', 'NN tuner/1'); ln(sb, 'ESS limit/1', 'NN tuner/2');
    for i = 1:np, ln(sb, sprintf('NN tuner/%d', i), sprintf('%s/%d', cn, i + 1)); end
    for i = np+1:5
        blk(sb, 'simulink/Sinks/Terminator', ['unused ' lab{i}], [860 640+30*(i-np) 880 655+30*(i-np)]);
        ln(sb, sprintf('NN tuner/%d', i), ['unused ' lab{i} '/1']);
    end
    if strcmp(kind, 'vfopidtuned')
        blk(sb, 'simulink/Signal Routing/Mux', 'Mux theta', [860 700 865 800], 'Inputs', '5');
        for i = 1:5, ln(sb, sprintf('NN tuner/%d', i), sprintf('Mux theta/%d', i)); end
    end
else                    % fixed: constants
    for i = 1:np
        blk(sb, 'simulink/Sources/Constant', lab{i}, [760 440+40*i 820 460+40*i], 'Value', g(par(i)));
        ln(sb, [lab{i} '/1'], sprintf('%s/%d', cn, i + 1));
    end
end
ln(sb, [cn '/1'], 'ESS/1');
blk(sb, 'built-in/Outport', 'df', [1060 135 1090 149]);
ln(sb, 'Integrator df/1', 'df/1');
if strcmp(kind, 'vfopidtuned')
    blk(sb, 'built-in/Outport', 'theta', [1060 745 1090 759]);
    ln(sb, 'Mux theta/1', 'theta/1');
end
set_param(sb, 'Description', sprintf('Microgrid loop of Fig. 4 (%s). VFOPID block: %s.', kind, src));
end
