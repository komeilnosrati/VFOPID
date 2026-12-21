function [C, p, info] = vfopid_tune(plant, p0, varargin)
%VFOPID_TUNE Optimise Kp, Ki, Kd, alpha and beta of a VFOPID controller.
%
%   Usage: [C, P, INFO] = VFOPID_TUNE(PLANT, P0)
%          [C, P, INFO] = VFOPID_TUNE(PLANT, P0, 'Name', value, ...)
%
%   where  PLANT - plant in any form accepted by VFOPID_SIM,
%          P0    - initial parameter vector (see 'Profile'),
%
%          C     - tuned VFOPID controller,
%          P     - tuned parameter vector,
%          INFO  - struct: J0, J (initial/final cost), S (step info),
%                  exitflag, output, res (final simulation).
%
%   The cost is a closed-loop performance index from VFOPID_COST,
%   minimised with FMINSEARCH (base MATLAB, no extra toolbox needed).
%   Bounds are enforced with a sine transformation. FMINCON can be used
%   instead when the Optimization Toolbox is installed.
%
%   Options:
%     'Profile'     - how the parameter vector maps to the controller:
%         'const' (default): P = [Kp Ki Kd alpha beta], constant orders.
%         'time'          : P = [Kp Ki Kd alpha0 beta0 alphaInf betaInf tau]
%                           with alpha(t) = alphaInf + (alpha0-alphaInf)*exp(-t/tau)
%                           (same form for beta).
%         'error'         : P = [Kp Ki Kd alpha0 beta0 alpha1 beta1 c]
%                           with alpha(e) = alpha0 + (alpha1-alpha0)*(1-exp(-|e|/c)),
%                           i.e. orders alpha0/beta0 near the set-point and
%                           alpha1/beta1 for large errors (same for beta).
%         @(p, Ts) ...    : your own builder returning a VFOPID object
%                           (then give 'LB' and 'UB' too).
%     'Ts'          - sampling step [s]. Default 0.01.
%     'Tf'          - simulation time [s]. Default 10.
%     'Metric'      - 'ISE', 'IAE', 'ITSE', 'ITAE'. Default 'ITAE'.
%     'WeightU'     - weight on integral(u^2). Default 0.
%     'MaxOvershoot'- overshoot limit [%], soft constraint. Default Inf.
%     'Penalty'     - weight of the overshoot penalty. Default 10.
%     'LB', 'UB'    - parameter bounds (defaults depend on 'Profile').
%     'Fixed'       - logical mask of parameters kept at P0 (e.g. tune the
%                     orders only: [1 1 1 0 0]). Default none.
%     'Algorithm'   - 'fminsearch' (default) or 'fmincon'.
%     'MaxIter'     - maximum iterations. Default 400.
%     'Display'     - 'iter', 'final' or 'off'. Default 'iter'.
%     'Memory'      - GL memory length [samples]. Default Inf.
%     'DerivativeOn'- 'error' or 'output'. Default 'error'.
%     'SimOptions'  - cell array of extra VFOPID_SIM options,
%                     e.g. {'ULim', [-10 10], 'Delay', 0.2}.
%
%   See also: vfopid, vfopid_sim, vfopid_cost, fminsearch

    opt = struct('profile', 'const', 'ts', 0.01, 'tf', 10, ...
        'metric', 'ITAE', 'weightu', 0, 'maxovershoot', Inf, 'penalty', 10, ...
        'lb', [], 'ub', [], 'fixed', [], 'algorithm', 'fminsearch', ...
        'maxiter', 400, 'display', 'iter', 'memory', Inf, ...
        'derivativeon', 'error', 'simoptions', {{}});
    for i = 1:2:numel(varargin)
        key = lower(varargin{i});
        if ~isfield(opt, key)
            error('VFOPID_TUNE:UnknownOption', 'Unknown option ''%s''.', varargin{i});
        end
        opt.(key) = varargin{i+1};
    end

    [build, lb, ub] = profile(opt);
    if ~isempty(opt.lb), lb = opt.lb; end
    if ~isempty(opt.ub), ub = opt.ub; end
    p0 = p0(:).'; lb = lb(:).'; ub = ub(:).';
    np = numel(p0);
    if numel(lb) ~= np || numel(ub) ~= np
        error('VFOPID_TUNE:BadBounds', ...
            'P0, LB and UB must have the same length (%d parameters).', np);
    end
    p0 = min(max(p0, lb), ub);

    fixed = false(1, np);
    if ~isempty(opt.fixed), fixed = logical(opt.fixed(:).'); end
    free = find(~fixed);

    assemble = @(pf) setfree(p0, free, pf);
    fromz    = @(z) lb(free) + (ub(free) - lb(free)) .* (1 + sin(z)) / 2;
    cost     = @(pf) costfun(assemble(pf), plant, build, opt);

    J0 = cost(p0(free));
    if ~strcmpi(opt.display, 'off')
        fprintf('VFOPID_TUNE: initial %s = %g\n', upper(opt.metric), J0);
    end

    switch lower(opt.algorithm)
        case 'fminsearch'
            o = optimset('Display', opt.display, 'MaxIter', opt.maxiter, ...
                'MaxFunEvals', 4 * opt.maxiter, 'TolX', 1e-4, 'TolFun', 1e-6);
            z0 = asin(max(-1, min(1, 2 * (p0(free) - lb(free)) ./ (ub(free) - lb(free)) - 1)));
            fz = @(z) cost(fromz(z));
            [zopt, ~, exitflag, output] = fminsearch(fz, z0, o);
            pfree = fromz(zopt);
        case 'fmincon'
            if ~exist('fmincon', 'file')
                error('VFOPID_TUNE:NoOptimToolbox', ...
                    'fmincon needs the Optimization Toolbox; use ''fminsearch''.');
            end
            o = optimset('Display', opt.display, 'MaxIter', opt.maxiter, ...
                'Algorithm', 'interior-point');
            [pfree, ~, exitflag, output] = fmincon(cost, p0(free), ...
                [], [], [], [], lb(free), ub(free), [], o);
        otherwise
            error('VFOPID_TUNE:BadAlgorithm', 'Unknown algorithm ''%s''.', opt.algorithm);
    end

    p = assemble(pfree);
    C = build(p, opt.ts);
    res = vfopid_sim(C, plant, opt.tf, opt.simoptions{:});
    [J, S] = vfopid_cost(res, opt.metric, opt.weightu);

    info = struct('J0', J0, 'J', J, 'S', S, 'exitflag', exitflag, ...
        'output', output, 'res', res, 'p0', p0, 'lb', lb, 'ub', ub);

    if ~strcmpi(opt.display, 'off')
        fprintf('VFOPID_TUNE: final %s = %g (overshoot %.1f %%, settling %.3g s)\n', ...
            upper(opt.metric), J, S.overshoot, S.settling);
    end

end

% -------------------------------------------------------------------------
function J = costfun(p, plant, build, opt)
    try
        C   = build(p, opt.ts);
        res = vfopid_sim(C, plant, opt.tf, opt.simoptions{:});
        [J, S] = vfopid_cost(res, opt.metric, opt.weightu);
        if isfinite(opt.maxovershoot) && isfinite(J) && S.overshoot > opt.maxovershoot
            J = J + opt.penalty * (S.overshoot - opt.maxovershoot)^2;
        end
    catch
        J = Inf;
    end
    if ~isfinite(J), J = 1e10; end
end

function [build, lb, ub] = profile(opt)
    Ts = opt.ts; Tf = opt.tf;
    mem = opt.memory; don = opt.derivativeon;
    if isa(opt.profile, 'function_handle')
        build = opt.profile;
        lb = []; ub = [];
        if isempty(opt.lb) || isempty(opt.ub)
            error('VFOPID_TUNE:NeedBounds', 'A custom profile needs LB and UB.');
        end
        return;
    end
    switch lower(opt.profile)
        case 'const'
            build = @(p, Ts) vfopid(p(1), p(2), p(3), p(4), p(5), Ts, ...
                'Memory', mem, 'DerivativeOn', don);
            lb = [0 0 0 0.05 0.05];
            ub = [100 100 100 1.5 1.5];
        case 'time'
            build = @(p, Ts) vfopid(p(1), p(2), p(3), ...
                @(t) p(6) + (p(4) - p(6)) * exp(-t / p(8)), ...
                @(t) p(7) + (p(5) - p(7)) * exp(-t / p(8)), Ts, ...
                'Memory', mem, 'DerivativeOn', don);
            lb = [0 0 0 0.05 0.05 0.05 0.05 10*Ts];
            ub = [100 100 100 1.5 1.5 1.5 1.5 Tf];
        case 'error'
            build = @(p, Ts) vfopid(p(1), p(2), p(3), ...
                @(t, e) p(4) + (p(6) - p(4)) * (1 - exp(-abs(e) / p(8))), ...
                @(t, e) p(5) + (p(7) - p(5)) * (1 - exp(-abs(e) / p(8))), Ts, ...
                'Memory', mem, 'DerivativeOn', don);
            lb = [0 0 0 0.05 0.05 0.05 0.05 1e-3];
            ub = [100 100 100 1.5 1.5 1.5 1.5 10];
        otherwise
            error('VFOPID_TUNE:BadProfile', 'Unknown profile ''%s''.', opt.profile);
    end
end

function pp = setfree(p0, free, pf)
    pp = p0;
    pp(free) = pf;
end
