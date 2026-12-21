function res = fig3_simulink(blockSource, fopid)
%FIG3_SIMULINK  Fig. 3(c)-(f) of the paper computed in Simulink, with the VFOPID block.
%
%   FIG3_SIMULINK              uses FOMCON's VFOPID block if it is there
%   FIG3_SIMULINK('toolbox')   uses the toolbox's own VFOPID block
%   FIG3_SIMULINK([], 'paper') leaves FOMCON's FOPID block out (only Oustaloup and VFOPID)
%   RES = FIG3_SIMULINK(...)   also returns the numbers
%
%   Builds small Simulink models and runs the validation of Fig. 3 with constant parameters,
%   h = 0.01 s, plant 1/(s+1)^3 (Transfer Fcn block, fixed-step ode4), unit step reference at
%   0 s and a load of -0.5 at the plant input at 30 s, exactly as vfopid_fopid_simple_plant:
%     VFOPID     the VFOPID Simulink block, constant inputs, memory = whole run (6000 samples)
%                and L = 500 samples (panel f)
%     Oustaloup  the paper's Oustaloup FOPID (band [1e-3, 1e3] and [0.2, 1e3], N = 5, Tustin)
%                as a Discrete State-Space block
%     FOMCON     FOMCON's own "Discrete fractional PID controller" block (oustapid: Ki/s^lambda
%                as 1/s^ceil(lambda) times the Oustaloup filter of the rest, plain Oustaloup,
%                Tustin, same band and N). With FOMCON on the path the figure shows three
%                controllers: Oustaloup (generic filter), FOMCON FOPID and VFOPID.
%   Panel (e): the controller output for a unit step error (open loop), for the nine order
%   pairs, against the exact FOPID step response Kp + Ki t^lambda/G(1+lambda) + Kd t^-mu/G(1-mu).
%   Panels (a), (b) are frequency responses of the control laws (formulas, no simulation);
%   the exact closed-loop output (inverse Laplace transform) and the fine-step reference are
%   references, not controllers. These are taken from data/ (fig3_from_toolbox).
%
%   Writes data_simulink/fig3ab.csv, fig3cdf.csv, fig3e.csv (same format as data/), prints the
%   Simulink results next to the stored ones, and draws the figure into out_simulink/ with
%   fig3_plot. Simulink is needed (FOMCON's block also needs the Control System Toolbox).
%
%   See also: fig3_from_toolbox, fig3_plot, vfopid_sys_in

if nargin < 1 || isempty(blockSource), blockSource = 'auto'; end
if nargin < 2 || isempty(fopid), fopid = 'auto'; end
here = fileparts(mfilename('fullpath')); root = fileparts(here);
addpath(here, root);
if exist('vfopid_sys_in', 'file') ~= 2
    setup_toolbox();
    if exist('vfopid_sys_in', 'file') ~= 2
        error('FIG3:Simulink', 'vfopid_sys_in.m (VFOPID toolbox, folder simulink) is not on the path. Run vfopid_install first.');
    end
end
D0 = fullfile(here, 'data'); DS = fullfile(here, 'data_simulink');
if ~exist(DS, 'dir'), mkdir(DS); end

th = [1.2 0.6 0.8 0.9 0.8]; h = 0.01; Tf = 60; L = 500; band = [1e-3 1e3]; Nou = 5;
t = (0:h:Tf).'; N = numel(t);
[vfLib, src] = pick_block(blockSource);
hasF = has_fomcon_fopid();
fprintf('VFOPID block: %s\nFOMCON Discrete fractional PID block: %s\n', src, yesno(hasF));
if strcmpi(fopid, 'fomcon') && ~hasF
    error('FIG3:Simulink', 'FOMCON''s Discrete fractional PID block (and the Control System Toolbox) is needed for FOPID = ''fomcon''.');
end
useF = hasF && ~strcmpi(fopid, 'paper');
if useF, fprintf('Figure: Oustaloup, FOMCON FOPID and VFOPID\n'); else, fprintf('Figure: Oustaloup and VFOPID (no FOMCON FOPID)\n'); end

% ---------------------------------------------------------------- (c), (d), (f): closed loop
C = dlmread(fullfile(D0, 'fig3cdf.csv'), ',', 1, 0);     % t, yfine, gl, glmem, oust, oustmem, yexact
ctr = {struct('kind', 'vf', 'th', th, 'mem', N - 1), struct('kind', 'vf', 'th', th, 'mem', L), ...
       struct('kind', 'ou', 'th', th, 'band', band), struct('kind', 'ou', 'th', th, 'band', [1 / (L * h) band(2)])};
Y = run_model('fig3_loop_simulink', ctr, true, h, Tf, vfLib);
names = {'VFOPID, full memory', sprintf('VFOPID, L = %d', L), 'Oustaloup [1e-3 1e3]', 'Oustaloup [0.2 1e3]'};
fprintf('\nClosed loop with 1/(s+1)^3: Simulink against the stored (toolbox) curves\n');
fprintf('  %-24s %14s %14s %14s\n', 'controller', 'max|dy| stored', 'max|y-yexact|', 'stored');
for c = 1:4
    fprintf('  %-24s %14.2e %14.2e %14.2e\n', names{c}, max(abs(Y(:, c) - C(:, 2 + c))), ...
        max(abs(Y(:, c) - C(:, 7))), max(abs(C(:, 2 + c) - C(:, 7))));
end
YF = [];
if hasF
    try
        cf = {struct('kind', 'fomcon', 'th', th, 'band', band), struct('kind', 'fomcon', 'th', th, 'band', [1 / (L * h) band(2)])};
        YF = run_model('fig3_loop_fomcon', cf, true, h, Tf, vfLib);
        fprintf('  %-24s %14s %14.2e\n', 'FOMCON block [1e-3 1e3]', '-', max(abs(YF(:, 1) - C(:, 7))));
        fprintf('  %-24s %14s %14.2e\n', 'FOMCON block [0.2 1e3]', '-', max(abs(YF(:, 2) - C(:, 7))));
    catch err
        fprintf('  FOMCON block skipped: %s\n', err.message); YF = [];
    end
end
if useF && isempty(YF), error('FIG3:Simulink', 'The FOMCON block could not be simulated (see above).'); end
T = [t, C(:, 2), Y, C(:, 7)]; hd = 't,yfine,gl,glmem,oust,oustmem,yexact';
if useF, T = [T, YF]; hd = [hd ',fomcon,fomconmem']; end          % columns 8, 9: FOMCON FOPID block
fid = fopen(fullfile(DS, 'fig3cdf.csv'), 'w'); fprintf(fid, '%s\n', hd);
fprintf(fid, [repmat('%.8f,', 1, size(T, 2) - 1) '%.8f\n'], T.'); fclose(fid);

% ---------------------------------------------------------------- (e): controller step response
E0 = dlmread(fullfile(D0, 'fig3e.csv'), ',', 1, 0);     % lam, mu, dyGL, dyOu, stepGL, stepOu
E = E0; EF = NaN(9, 1); k0 = t >= 1;
for i = 1:9
    t9 = [th(1:3) E0(i, 1) E0(i, 2)];
    uEx = t9(1) + t9(2) * t.^t9(4) / gamma(t9(4) + 1) + t9(3) * t.^(-t9(5)) / gamma(1 - t9(5));
    rel = @(u) max(abs(u(k0) - uEx(k0)) ./ abs(uEx(k0)));
    U = run_model('fig3_step_simulink', {struct('kind', 'vf', 'th', t9, 'mem', N - 1), struct('kind', 'ou', 'th', t9, 'band', band)}, false, h, Tf, vfLib);
    E(i, 5) = 100 * rel(U(:, 1)); E(i, 6) = 100 * rel(U(:, 2));
    if ~isempty(YF)
        try
            UF = run_model('fig3_step_fomcon', {struct('kind', 'fomcon', 'th', t9, 'band', band)}, false, h, Tf, vfLib);
            EF(i) = 100 * rel(UF(:, 1));
        catch err
            fprintf('  FOMCON step test skipped: %s\n', err.message);
        end
    end
end
fprintf('\nStep error of the controller [%%], t = 1..60 s (Simulink | stored)\n');
fprintf('  %-12s %18s %18s %14s\n', 'lambda, mu', 'VFOPID', 'Oustaloup', 'FOMCON block');
for i = 1:9
    fprintf('  %4.1f, %4.1f   %8.4f | %7.4f %8.4f | %7.4f %14.4f\n', E(i, 1), E(i, 2), E(i, 5), E0(i, 5), E(i, 6), E0(i, 6), EF(i));
end
hd = 'lam,mu,dyGL,dyOu,stepGL,stepOu';
if useF
    if any(isnan(EF)), error('FIG3:Simulink', 'The FOMCON step test failed (see above).'); end
    E = [E, EF]; hd = [hd ',stepFo'];                                 % column 7: FOMCON FOPID block
end
fid = fopen(fullfile(DS, 'fig3e.csv'), 'w'); fprintf(fid, '%s\n', hd);
fprintf(fid, ['%.1f,%.1f' repmat(',%.6g', 1, size(E, 2) - 2) '\n'], E.'); fclose(fid);
% (a), (b): frequency responses (no simulation). VFOPID and exact FOPID from data/; with FOMCON the
% fixed-order curve is the frequency response of the FOMCON block's own discrete transfer function.
A = dlmread(fullfile(D0, 'fig3ab.csv'), ',', 1, 0); hd = 'w,magRef,phRef,magGL,phGL,magOu,phOu';
if useF
    Gd = c2d(toproper(oustapid(th(1), th(2), th(4), th(3), th(5), band(1), band(2), Nou, 'oust'), band(2)), h, 'tustin');
    H = squeeze(freqresp(Gd, A(:, 1))); H = H(:);
    A(:, 8) = 20 * log10(abs(H)); A(:, 9) = unwrap(angle(H)) * 180 / pi; hd = [hd ',magFo,phFo'];   % columns 8, 9
    k = A(:, 1) < 1; dv = @(c) [max(abs(A(:, c) - A(:, 2))), max(abs(A(:, c + 1) - A(:, 3))), max(abs(A(k, c) - A(k, 2))), max(abs(A(k, c + 1) - A(k, 3)))];
    fprintf('\nFrequency response against the exact FOPID [dB, deg]: up to 30 rad/s | below 1 rad/s\n');
    fprintf('  VFOPID        %6.3f %6.2f | %6.3f %6.2f\n', dv(4)); fprintf('  Oustaloup     %6.3f %6.2f | %6.3f %6.2f\n', dv(6));
    fprintf('  FOMCON FOPID  %6.3f %6.2f | %6.3f %6.2f\n', dv(8));
end
fid = fopen(fullfile(DS, 'fig3ab.csv'), 'w'); fprintf(fid, '%s\n', hd);
fprintf(fid, ['%.6g' repmat(',%.6f', 1, size(A, 2) - 1) '\n'], A.'); fclose(fid);
if exist(fullfile(DS, 'fopid_label.txt'), 'file'), delete(fullfile(DS, 'fopid_label.txt')); end
fprintf('\nWritten %s (columns dyGL, dyOu of fig3e.csv are the stored ones; the figure does not use them)\n', DS);

fig3_plot(DS, fullfile(here, 'out_simulink'));
res = struct('fomcon', useF, 'block', src, 'y', Y, 'yFomcon', YF, 'stepErr', E, 'stepErrFomcon', EF);
end

% ===========================================================================================
function Y = run_model(mdl, ctr, closed, h, Tf, vfLib)
% builds model MDL with one copy of the test per controller and returns its outputs (N x n)
if bdIsLoaded(mdl), close_system(mdl, 0); end
new_system(mdl); g = @(v) sprintf('%.17g', v); n = numel(ctr);
add_block('simulink/Signal Routing/Mux', [mdl '/Mux'], 'Inputs', g(n), 'Position', [700 20 705 40 + 120 * n]);
add_block('simulink/Sinks/To Workspace', [mdl '/out'], 'VariableName', 'y_sl', 'SaveFormat', 'Array', ...
    'SampleTime', g(h), 'MaxDataPoints', 'inf', 'Position', [760 40 840 70]);
add_line(mdl, 'Mux/1', 'out/1');
for c = 1:n
    y0 = 20 + 120 * (c - 1); p = sprintf('%d', c);
    add_block('simulink/Sources/Step', [mdl '/r' p], 'Time', '0', 'Before', '0', 'After', '1', 'SampleTime', g(h), 'Position', [20 y0 50 y0 + 30]);
    cn = ['C' p];
    q = ctr{c}; t9 = q.th;
    switch q.kind
        case 'vf'
            if isempty(vfLib)
                add_block('simulink/User-Defined Functions/MATLAB System', [mdl '/' cn], 'System', 'vfopid_sys_in', 'Position', [250 y0 330 y0 + 110]);
            else
                add_block(vfLib, [mdl '/' cn], 'Position', [250 y0 330 y0 + 110]);
            end
            set_param([mdl '/' cn], 'Ts', g(h), 'Memory', g(q.mem), 'UMin', '-Inf', 'UMax', 'Inf');
            lab = {'Kp', 'Ki', 'Kd', 'lambda', 'mu'};
            for i = 1:5
                b = [lab{i} p];
                add_block('simulink/Sources/Constant', [mdl '/' b], 'Value', g(t9(i)), 'Position', [180 y0 + 20 * i 210 y0 + 20 * i + 15]);
                add_line(mdl, [b '/1'], sprintf('%s/%d', cn, i + 1));
            end
        case 'ou'
            S = oust_fopid(t9, q.band(1), q.band(2), 5, h);
            add_block('simulink/Discrete/Discrete State-Space', [mdl '/' cn], 'A', mat2str(S.A, 17), 'B', mat2str(S.B, 17), ...
                'C', mat2str(S.C, 17), 'D', mat2str(S.D, 17), 'InitialCondition', '0', 'SampleTime', g(h), 'Position', [250 y0 330 y0 + 40]);
        case 'fomcon'
            add_block(sprintf('fod/Discrete fractional\nPID controller'), [mdl '/' cn], 'Position', [250 y0 330 y0 + 40]);
            set_param([mdl '/' cn], 'Kp', g(t9(1)), 'Ki', g(t9(2)), 'lambda', g(t9(4)), 'Kd', g(t9(3)), 'mu', g(t9(5)), ...
                'freqRange', sprintf('[%s; %s]', g(q.band(1)), g(q.band(2))), 'N', '5', 'useRef', 'off', ...
                'dscrMethod', 'Bilinear (Tustin)', 'ts', g(h));
    end
    if closed
        add_block('simulink/Math Operations/Sum', [mdl '/e' p], 'Inputs', '|+-', 'Position', [100 y0 + 5 120 y0 + 25]);
        add_block('simulink/Sources/Step', [mdl '/load' p], 'Time', '30', 'Before', '0', 'After', '-0.5', 'SampleTime', g(h), 'Position', [380 y0 + 50 410 y0 + 80]);
        add_block('simulink/Math Operations/Sum', [mdl '/u+d' p], 'Inputs', '++', 'Position', [420 y0 + 5 440 y0 + 25]);
        add_block('simulink/Continuous/Transfer Fcn', [mdl '/plant' p], 'Numerator', '1', 'Denominator', '[1 3 3 1]', 'Position', [480 y0 560 y0 + 30]);
        add_line(mdl, ['r' p '/1'], ['e' p '/1']); add_line(mdl, ['e' p '/1'], [cn '/1'], 'autorouting', 'on');
        add_line(mdl, [cn '/1'], ['u+d' p '/1'], 'autorouting', 'on'); add_line(mdl, ['load' p '/1'], ['u+d' p '/2'], 'autorouting', 'on');
        add_line(mdl, ['u+d' p '/1'], ['plant' p '/1']); add_line(mdl, ['plant' p '/1'], ['e' p '/2'], 'autorouting', 'on');
        add_line(mdl, ['plant' p '/1'], sprintf('Mux/%d', c), 'autorouting', 'on');
    else
        add_line(mdl, ['r' p '/1'], [cn '/1'], 'autorouting', 'on');
        add_line(mdl, [cn '/1'], sprintf('Mux/%d', c), 'autorouting', 'on');
    end
end
set_param(mdl, 'SolverType', 'Fixed-step', 'Solver', 'ode4', 'FixedStep', g(h), 'StopTime', g(Tf), ...
    'SaveTime', 'off', 'SaveOutput', 'off', 'SaveState', 'off');
out = sim(mdl, 'ReturnWorkspaceOutputs', 'on');
Y = out.get('y_sl'); Y = Y(1:round(Tf / h) + 1, :);
close_system(mdl, 0);
end

function S = oust_fopid(th, wb, wh, N, h)
% the paper's Oustaloup FOPID (as vfopid_fopid_simple_plant): Kp + Ki s^-lambda + Kd s^mu,
% each power by the Oustaloup filter on [wb, wh] of order N, Tustin at h. Discrete state space
% x(k+1) = A x(k) + B e(k), u(k) = C x(k) + D e(k).
[A1, B1, C1, D1] = oust_ss(-th(4), wb, wh, N); [A2, B2, C2, D2] = oust_ss(th(5), wb, wh, N);
A = blkdiag(A1, A2); B = [B1; B2]; Cc = [th(2) * C1, th(3) * C2]; Dc = th(1) + th(2) * D1 + th(3) * D2;
n = size(A, 1); Q = inv(eye(n) - A * h / 2);
S = struct('A', (eye(n) + A * h / 2) * Q, 'B', Q * B * sqrt(h), 'C', sqrt(h) * Cc * Q, 'D', Dc + Cc * Q * B * h / 2);
end

function [A, B, C, D] = oust_ss(g, wb, wh, N)
k = (-N:N).';
wz = wb * (wh / wb).^((k + N + 0.5 * (1 - g)) / (2 * N + 1));
wp = wb * (wh / wb).^((k + N + 0.5 * (1 + g)) / (2 * N + 1));
n = numel(k); A = zeros(n); B = zeros(n, 1); Cy = zeros(1, n); Dy = wh^g;
for i = 1:n
    A(i, :) = Cy; A(i, i) = A(i, i) - wp(i); B(i) = Dy; Cy(i) = Cy(i) + (wz(i) - wp(i));
end
C = Cy; D = Dy;
end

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
        error('FIG3:Simulink', 'FOMCON''s library has no VFOPID block. Run vfopid_add_to_fomcon first.');
    end
end
if ~isempty(which('vfopid_lib'))
    load_system('vfopid_lib'); lib = 'vfopid_lib/VFOPID'; src = 'VFOPID toolbox library (vfopid_lib.slx)';
else
    lib = ''; src = 'VFOPID toolbox engine (MATLAB System vfopid_sys_in)';
end
end

function ok = has_fomcon_fopid()
ok = false;
f = which('fod');
if isempty(f) || numel(f) < 5 || ~strcmpi(f(end-3:end), '.slx') || exist('oustapid', 'file') == 0 || exist('c2d', 'file') == 0, return; end
load_system(f);
ok = getSimulinkBlockHandle(sprintf('fod/Discrete fractional\nPID controller')) > 0;
end

function s = yesno(b)
if b, s = 'yes'; else, s = 'no'; end
end
