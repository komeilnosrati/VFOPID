function res = mg_simulink_run(scenarios, blockSource)
%MG_SIMULINK_RUN  Runs Table 1 of the paper in Simulink, with the VFOPID block, and compares.
%
%   MG_SIMULINK_RUN                 all 11 runs (7 scenarios + outage at 200/100/50/25 % inertia)
%   MG_SIMULINK_RUN(1:3)            only some of them (1..7 scenarios, 8..11 outage runs)
%   MG_SIMULINK_RUN([], 'toolbox')  use the toolbox's own VFOPID block even if FOMCON has one
%   RES = MG_SIMULINK_RUN(...)      also returns the numbers
%
%   1. Builds mg_vfopid_simulink.slx (mg_simulink_build): the loop of Fig. 4 with the four
%      controllers of Table 1. FOMCON's "Variable-order FOPID controller" block is used when
%      FOMCON is on the path and vfopid_add_to_fomcon has been run; otherwise the toolbox's block.
%   2. For each run: the same scenario as paper_mg_case (same seeds), h = 0.02 s, L = 2000,
%      the stored NN tuners in microgrid/policies, Simulink fixed-step ode4.
%   3. Runs the same case with the MATLAB script (paper_mg_sim_sched, the code behind Table 1)
%      and prints, per controller: window IAE (300-700 s) in Simulink, in the script, the stored
%      paper value (microgrid/data/table1_result.csv), and the largest difference of the
%      frequency deviation between Simulink and the script.
%   Results: simulink/out/simulink_table1.csv (comparison) and simulink/data/ (Simulink signals and
%   Table 1 in the format of microgrid/data, for fig56_plot(<simulink/data>) and mg_table1(<simulink/data>)). Simulink is needed; one run takes about 20 s
%   (the blocks run as interpreted MATLAB System objects).
%
%   See also: mg_simulink_build, mg_table1

if nargin < 1 || isempty(scenarios), scenarios = 1:11; end
if nargin < 2 || isempty(blockSource), blockSource = 'auto'; end
here = fileparts(mfilename('fullpath')); root = fileparts(here);
addpath(here, root, fullfile(root, 'microgrid'), fullfile(root, 'microgrid', 'code'));
if exist('vfopid_sys_in', 'file') ~= 2, setup_toolbox(); end

[mdl, src] = mg_simulink_build(blockSource);

pol = fullfile(root, 'microgrid', 'policies');
qs = load(fullfile(pol, 'sched_policy.mat')); qp = load(fullfile(pol, 'schedpid_policy.mat'));
thF = (qs.T.LB + (qs.T.UB - qs.T.LB) .* qs.T.a0).';
Tc = {paper_sched('init', [thF(1:3) 1 1], true), paper_sched('init', thF), qp.T, qs.T};
names = {'PID, fixed', 'FOPID, fixed', 'PID, tuned', 'VFOPID, tuned'};
scen = {'Base', 'ProfileA', 'ProfileB', 'LowH', 'LoadStep', 'VolatileRES', 'SmallESS', ...
        'Outage200', 'Outage100', 'Outage50', 'Outage25'};
hp = [200 100 50 25];
Wst = stored_table(fullfile(root, 'microgrid', 'data', 'table1_result.csv'));

[Wsl, Wsc, Asl, Asc, dmax] = deal(NaN(4, 11)); thmax = NaN(1, 11);
DD = fullfile(here, 'data'); if ~exist(DD, 'dir'), mkdir(DD); end     % Simulink results for Figs. 5 and 6
fprintf('\nVFOPID block: %s\n', src);
for s = scenarios(:).'
    if s <= 7, [P, S, win] = paper_mg_case(s, 2000);
    else,      [P, S, win] = paper_mg_case(8, 2000, hp(s - 7)); end
    N = numel(S.t);
    H = P.H * ones(N, 1);      if isfield(S, 'H'),      H = S.H(:); end
    E = P.EssMax * ones(N, 1); if isfield(S, 'EssMax'), E = S.EssMax(:); end
    mgScen = struct('time', [], 'signals', struct('values', [S.PL(:) S.W1(:) S.W2(:) H E], 'dimensions', 5));
    assignin('base', 'mgScen', mgScen);
    tic;
    out = sim(mdl, 'ReturnWorkspaceOutputs', 'on', 'StopTime', sprintf('%.17g', S.t(end)));
    tsim = toc;
    D = out.get('df_sl'); TH = out.get('th_sl');
    if size(D, 1) < N, error('MG:Simulink', 'Simulink returned %d samples instead of %d.', size(D, 1), N); end
    D = D(1:N, :); TH = TH(1:N, :);
    for c = 1:4
        R = paper_mg_sim_sched(P, S, Tc{c});
        Wsl(c, s) = P.Ts * sum(abs(D(win, c)));  Asl(c, s) = P.Ts * sum(abs(D(:, c)));
        Wsc(c, s) = P.Ts * sum(abs(R.df(win)));  Asc(c, s) = R.IAE;
        dmax(c, s) = max(abs(D(:, c) - R.df));
        if c == 4, thmax(s) = max(max(abs(TH - R.theta))); end
    end
    % signals for Figs. 5 and 6, same format as microgrid/data (every 0.1 s)
    i = 1:round(0.1 / P.Ts):N; M = [S.t(i), D(i, :)];
    if s <= 7
        fn = sprintf('mg_s%d.csv', s); hd = 't,pid_fixed,fopid_fixed,pid_tuned,vfopid_tuned';
    else
        fn = sprintf('mg_outage%d.csv', hp(s - 7)); hd = 't,pid_fixed,fopid_fixed,pid_tuned,vfopid_tuned,Kp,Ki,Kd,lambda,mu'; M = [M, TH(i, :)];
    end
    fid = fopen(fullfile(DD, fn), 'w'); fprintf(fid, '%s\n', hd); fprintf(fid, [repmat('%.6g,', 1, size(M, 2) - 1) '%.6g\n'], M.'); fclose(fid);
    fprintf('\n%s  (Simulink %.0f s)\n', scen{s}, tsim);
    fprintf('  %-15s %10s %10s %10s %14s\n', 'controller', 'Simulink', 'script', 'paper', 'max|df diff|');
    for c = 1:4
        fprintf('  %-15s %10.4f %10.4f %10.4f %14.2e\n', names{c}, Wsl(c, s), Wsc(c, s), Wst(c, s), dmax(c, s));
    end
    fprintf('  tuned VFOPID parameters, max |Simulink - script| = %.2e\n', thmax(s));
    if exist('OCTAVE_VERSION', 'builtin') == 0, drawnow; end
end

% ---- summary in the layout of Table 1
k = scenarios(:).';
fprintf('\nWindow IAE, Simulink (paper value in brackets)\n%-15s', '');
fprintf('%-18s', scen{k}); fprintf('\n');
for c = 1:4
    fprintf('%-15s', names{c});
    for s = k, fprintf('%-18s', sprintf('%.2f (%.2f)', Wsl(c, s), Wst(c, s))); end
    fprintf('\n');
end
rel = abs(Wsl(:, k) - Wst(:, k)) ./ Wst(:, k);
fprintf('\nLargest relative difference Simulink vs paper: %.2e\n', max(rel(:)));
fprintf('Largest relative difference Simulink vs script (this MATLAB): %.2e\n', ...
    max(max(abs(Wsl(:, k) - Wsc(:, k)) ./ Wsc(:, k))));
fprintf('Largest |df| difference Simulink vs script: %.2e p.u.\n', max(max(dmax(:, k))));
fprintf('Same at two decimals as Table 1: %s\n', yesno(all(all(round(100 * Wsl(:, k)) == round(100 * Wst(:, k))))));

odir = fullfile(here, 'out'); if ~exist(odir, 'dir'), mkdir(odir); end
fid = fopen(fullfile(odir, 'simulink_table1.csv'), 'w');
fprintf(fid, 'controller,metric'); fprintf(fid, ',%s', scen{:}); fprintf(fid, '\n');
rows = {'window IAE Simulink', Wsl; 'window IAE script', Wsc; 'window IAE paper', Wst; ...
        'whole-run IAE Simulink', Asl; 'whole-run IAE script', Asc; 'max abs df diff', dmax};
for r = 1:size(rows, 1)
    for c = 1:4
        fprintf(fid, '"%s",%s', names{c}, rows{r, 1}); fprintf(fid, ',%.6g', rows{r, 2}(c, :)); fprintf(fid, '\n');
    end
end
fclose(fid);
fprintf('Written %s\n', fullfile(odir, 'simulink_table1.csv'));
if ~any(isnan(Wsl(:)))      % all 11 runs: Table 1 files in the format of microgrid/data, for mg_table1 and fig56_plot
    fid = fopen(fullfile(DD, 'table1_result.csv'), 'w');
    fprintf(fid, 'controller,metric'); fprintf(fid, ',%s', scen{:}); fprintf(fid, '\n');
    for c = 1:4
        fprintf(fid, '%s,window IAE', names{c}); fprintf(fid, ',%.4f', Wsl(c, :)); fprintf(fid, '\n');
        fprintf(fid, '%s,whole-run IAE', names{c}); fprintf(fid, ',%.4f', Asl(c, :)); fprintf(fid, '\n');
    end
    fclose(fid);
    fid = fopen(fullfile(DD, 'table1_window_iae.csv'), 'w'); fprintf(fid, [repmat('%.4f,', 1, 10) '%.4f\n'], Wsl.'); fclose(fid);
    fprintf('Simulink results for Table 1 and Figs. 5-6 written to %s\n', DD);
    fprintf('Draw the figures from them with:  fig56_plot(''%s'')\n', DD);
else
    fprintf('Signals written to %s (Table 1 files only after all 11 runs)\n', DD);
end
res = struct('block', src, 'scenarios', {scen}, 'controllers', {names}, 'W_simulink', Wsl, ...
    'W_script', Wsc, 'W_paper', Wst, 'A_simulink', Asl, 'A_script', Asc, 'maxdf', dmax, 'maxtheta', thmax);
end

function W = stored_table(fn)
% window IAE rows of table1_result.csv (4 x 11)
fid = fopen(fn, 'r'); L = {}; s = fgetl(fid);
while ischar(s), L{end + 1} = s; s = fgetl(fid); end %#ok<AGROW>
fclose(fid);
W = zeros(4, 11);
for c = 1:4
    p = strsplit(L{2 * c}, ','); W(c, :) = str2double(p(4:14));
end
end

function s = yesno(b)
if b, s = 'yes'; else, s = 'no'; end
end
