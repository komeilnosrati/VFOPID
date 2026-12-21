function run_all_tests()
%RUN_ALL_TESTS Run every automatic check of the VFOPID toolbox.
%
%   Raises an error if any check fails, so it can be used in continuous
%   integration (see .github/workflows/ci.yml). Takes about a minute.

    root = fileparts(fileparts(mfilename('fullpath')));
    addpath(root, fullfile(root, 'tests'), fullfile(root, 'simulink'), ...
        fullfile(root, 'paper', 'icfda2027', 'microgrid', 'code'));
    isOctave = exist('OCTAVE_VERSION', 'builtin') > 0;
    nfail = 0;

    fprintf('\n=== 1. Operator and controller self-checks (vfopid_tests) ===\n');
    try
        vfopid_tests;
    catch err
        fprintf('FAIL  vfopid_tests: %s\n', err.message); nfail = nfail + 1;
    end

    fprintf('\n=== 2. FOMCON-style interface ===\n');
    t = (0:0.01:5).'; e = sin(t) + 0.3;
    u1 = control(vfracpid(1.2, 0.6, 0.9, 0.8, 0.7, 0.01), e, t);   % (Kp,Ki,lambda,Kd,mu)
    u2 = control(vfopid(1.2, 0.6, 0.8, 0.9, 0.7, 0.01), e, t);     % (Kp,Ki,Kd,lambda,mu)
    nfail = nfail + check('vfracpid(Kp,Ki,lambda,Kd,mu,Ts) = vfopid(Kp,Ki,Kd,lambda,mu,Ts)', ...
        max(abs(u1 - u2)) == 0);

    fprintf('\n=== 3. Variable order: online update = whole-sequence control ===\n');
    C = vfracpid(2, @(t) 1 + 0.5*sin(t), @(t) 0.6 + 0.3*(t > 2), 0.4, @(t, e) 0.5 + 0.2*min(abs(e), 1), ...
        0.01, 'Memory', 200);
    uSeq = control(C, e, t);
    uOn = zeros(size(t)); Cu = C;
    for k = 1:numel(t), [Cu, uOn(k)] = update(Cu, e(k), t(k)); end
    nfail = nfail + check('update() sample by sample = control()', max(abs(uSeq - uOn)) < 1e-12);

    fprintf('\n=== 4. Constant orders: VFOPID = FOPID ===\n');
    q = vfopid_fopid_equivalence([], 'Plot', false, 'Loop', false);
    nfail = nfail + check('step response, full memory, within 1 % of the exact FOPID', ...
        q.step.relErrGL < 0.01);
    s = vfopid_fopid_simple_plant('Plot', false);
    nfail = nfail + check('closed loop on 1/(s+1)^3, full memory, |dy| < 1e-2 vs reference', ...
        s.table(1, 1) < 1e-2);
    nfail = nfail + check('closed loop, Oustaloup FOPID, |dy| < 1e-2 vs reference', ...
        s.table(3, 1) < 1e-2);

    fprintf('\n=== 5. Simulink block engine = vfopid ===\n');
    if isOctave
        fprintf('SKIP  vfopid_sys_in (matlab.System is MATLAB only)\n');
    else
        L = 300; h = 0.01;
        S = vfopid_sys_in('Ts', h, 'Memory', L);
        Cb = vfracpid(1.5, 0.8, 0.7, 0.3, 0.6, h, 'Memory', L);
        ub = zeros(size(t)); uc = zeros(size(t));
        for k = 1:numel(t)
            ub(k) = S(e(k), 1.5, 0.8, 0.3, 0.7, 0.6);
            [Cb, uc(k)] = update(Cb, e(k), t(k));
        end
        nfail = nfail + check('block engine vfopid_sys_in = vfopid (memory 300)', ...
            max(abs(ub - uc)) < 1e-10);
    end

    fprintf('\n=== 6. Microgrid case study (200 s, base scenario) ===\n');
    try
        P = vfopid_mg_params(); P.Tf = 200;
        S = vfopid_mg_scenario(P);
        R0 = vfopid_mg_sim(P, S, 'none');
        R1 = vfopid_mg_sim(P, S, 'vfopid', [7.112 0.6925 1.994 0.9998 0.988]);
        fprintf('      IAE of the frequency deviation: no control %.2f, fixed FOPID %.2f\n', R0.IAE, R1.IAE);
        nfail = nfail + check('ESS control with VFOPID lowers the frequency IAE', ...
            all(isfinite(R1.df)) && R1.IAE < R0.IAE);
    catch err
        fprintf('FAIL  microgrid: %s\n', err.message); nfail = nfail + 1;
    end

    fprintf('\n');
    if nfail > 0
        error('VFOPID:Tests', '%d check(s) failed.', nfail);
    end
    fprintf('ALL VFOPID CHECKS PASSED (%s).\n', vfopid_version());
end

function f = check(name, ok)
    if ok
        fprintf('PASS  %s\n', name); f = 0;
    else
        fprintf('FAIL  %s\n', name); f = 1;
    end
end
