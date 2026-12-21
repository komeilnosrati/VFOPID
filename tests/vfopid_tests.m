function vfopid_tests()
%VFOPID_TESTS Self-checks for the VFOPID toolbox. Run: vfopid_tests
%
%   Each check prints PASS or FAIL. An error is raised if any check fails.

    here = fileparts(mfilename('fullpath'));
    addpath(fileparts(here));
    nfail = 0;

    % 1) GL half derivative of x(t) = t equals t^0.5 / Gamma(1.5)
    h = 1e-3; t = (0:h:1).';
    y = vfo_gl(t, 0.5, h);
    nfail = nfail + check('D^0.5 t (constant order GL)', ...
        abs(y(end) - 1/gamma(1.5)) < 2e-3);

    % 2) Integral of order 1 of a constant 1 equals t (GL gives t + h)
    y = vfo_gl(ones(size(t)), -1, h);
    nfail = nfail + check('I^1 of 1 = t', abs(y(end) - (t(end) + h)) < 1e-9);

    % 3) Order 1 derivative of t equals 1 (backward difference)
    y = vfo_gl(t, 1, h);
    nfail = nfail + check('D^1 t = 1', all(abs(y(2:end) - 1) < 1e-9));

    % 4) Half integral of 1 equals t^0.5 / Gamma(1.5)
    y = vfo_gl(ones(size(t)), -0.5, h);
    nfail = nfail + check('I^0.5 of 1', abs(y(end) - 1/gamma(1.5)) < 2e-3);

    % 5) Variable order: each sample equals the constant-order GL value
    %    at the current order (order taken at the current time)
    q = 0.3 + 0.6 * t;            % order ramps from 0.3 to 0.9
    x = sin(3*t);
    yv = vfo_gl(x, q, h);
    k  = [100 500 1001];
    ok = true;
    for i = 1:numel(k)
        yc = vfo_gl(x(1:k(i)), q(k(i)), h);
        ok = ok && abs(yv(k(i)) - yc(end)) < 1e-10;
    end
    nfail = nfail + check('variable order = frozen order at each sample', ok);

    % 6) Online update() matches batch control()
    C = vfopid(2, 1.5, 0.3, @(t) 0.8 + 0.2*exp(-t), 0.6, 0.01);
    tt = (0:0.01:2).'; e = exp(-tt) .* cos(5*tt);
    ub = control(C, e, tt);
    uo = zeros(size(e)); Co = C;
    for i = 1:numel(e)
        [Co, uo(i)] = update(Co, e(i), tt(i));
    end
    nfail = nfail + check('online update == batch control', max(abs(ub - uo)) < 1e-10);

    % 7) Short memory: finite memory close to full memory
    Cm = vfopid(2, 1.5, 0.3, 0.9, 0.6, 0.01, 'Memory', 150);
    Cf = vfopid(2, 1.5, 0.3, 0.9, 0.6, 0.01);
    e2 = ones(size(tt));
    um = control(Cm, e2, tt); uf = control(Cf, e2, tt);
    nfail = nfail + check('short memory approximates full memory', ...
        max(abs(um - uf)) / max(abs(uf)) < 0.1);

    % 8) Integer PI (alpha = 1) on first-order plant: zero steady-state error
    G = {1, [1 1]};
    C = vfopid(1, 1, 0, 1, 1, 0.01);
    res = vfopid_sim(C, G, 15);
    nfail = nfail + check('PI on 1/(s+1) settles at 1', abs(res.y(end) - 1) < 1e-3);

    % 9) Plant given as state space struct gives the same response
    Gs = struct('A', -1, 'B', 1, 'C', 1, 'D', 0);
    res2 = vfopid_sim(C, Gs, 15);
    nfail = nfail + check('TF and SS plant forms agree', max(abs(res.y - res2.y)) < 1e-12);

    % 10) Nonlinear plant form (same linear dynamics) agrees with ZOH
    Gn = struct('f', @(t,x,u) -x + u, 'h', @(t,x) x, 'x0', 0);
    res3 = vfopid_sim(C, Gn, 15);
    nfail = nfail + check('nonlinear (RK4) plant form agrees', max(abs(res.y - res3.y)) < 1e-6);

    % 11) Tuning reduces the cost
    G3 = {1, conv([1 1], conv([0.5 1], [0.2 1]))};
    [~, ~, info] = vfopid_tune(G3, [1 0.5 0.1 1 1], 'Tf', 8, 'Ts', 0.02, ...
        'MaxIter', 60, 'Display', 'off', 'Memory', 200);
    nfail = nfail + check('vfopid_tune lowers ITAE', info.J < info.J0);

    if nfail > 0
        error('VFOPID_TESTS:Failed', '%d check(s) failed.', nfail);
    end
    fprintf('All VFOPID checks passed.\n');
end

function f = check(name, ok)
    if ok
        fprintf('PASS  %s\n', name); f = 0;
    else
        fprintf('FAIL  %s\n', name); f = 1;
    end
end
