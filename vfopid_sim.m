function res = vfopid_sim(C, plant, Tf, varargin)
%VFOPID_SIM Closed-loop time-domain simulation with a VFOPID controller.
%
%   Usage: RES = VFOPID_SIM(C, PLANT, TF)
%          RES = VFOPID_SIM(C, PLANT, TF, 'Name', value, ...)
%          VFOPID_SIM(...)            % no output: plots the response
%
%   where  C     - VFOPID controller object (its Ts is the simulation step),
%          PLANT - the controlled plant, any of:
%                  * {num, den}  continuous transfer function coefficients
%                                in descending powers of s,
%                  * struct with fields A, B, C, D (continuous state space),
%                  * a TF/ZPK/SS object (Control System Toolbox),
%                  * a FOMCON FOTF object (approximated with Oustaloup's
%                    method, see options 'OustaloupW' and 'OustaloupN'),
%                  * struct with fields f, h, x0 for a nonlinear plant
%                    dx/dt = f(t,x,u), y = h(t,x), integrated with RK4,
%          TF    - final time [s].
%
%   Options:
%       'Ref'        - reference: number (step), vector (length of time)
%                      or function handle @(t). Default 1.
%       'Disturbance'- load disturbance added to the plant input: number,
%                      vector or @(t). Default 0.
%       'ULim'       - control saturation [umin umax]. Default [-Inf Inf].
%       'Delay'      - plant input delay [s]. Default 0.
%       'x0'         - plant initial state. Default zeros.
%       'SubSteps'   - RK4 sub-steps per sample (nonlinear plant). Default 10.
%       'OustaloupW' - [wb wh] for FOTF plants. Default [1e-3 1e3].
%       'OustaloupN' - Oustaloup approximation order. Default 5.
%
%   RES fields: t, r, y, u, e, alpha, beta, terms ([P I D] per sample)
%
%   Notes: the plant is discretised with a zero-order hold (exact for
%   LTI plants). A direct feedthrough D ~= 0 uses the previous control
%   value to avoid an algebraic loop.
%
%   See also: vfopid, vfopid_cost, vfopid_tune

    if nargin < 3
        error('VFOPID_SIM:NotEnoughInputArguments', 'Not enough input arguments.');
    end

    opt = struct('ref', 1, 'disturbance', 0, 'ulim', [-Inf Inf], ...
        'delay', 0, 'x0', [], 'substeps', 10, ...
        'oustaloupw', [1e-3 1e3], 'oustaloupn', 5);
    for i = 1:2:numel(varargin)
        key = lower(varargin{i});
        if ~isfield(opt, key)
            error('VFOPID_SIM:UnknownOption', 'Unknown option ''%s''.', varargin{i});
        end
        opt.(key) = varargin{i+1};
    end

    Ts = C.Ts;
    t  = (0:Ts:Tf).';
    N  = numel(t);

    r = sigvec(opt.ref, t);
    d = sigvec(opt.disturbance, t);
    nd = round(opt.delay / Ts);

    % --- Plant model ---------------------------------------------------
    [P, nonlin] = plantmodel(plant, Ts, opt);
    if nonlin
        x = P.x0(:);
    else
        x = zeros(size(P.A,1), 1);
    end
    if ~isempty(opt.x0), x = opt.x0(:); end

    % --- Controller memory ---------------------------------------------
    [wI, wD] = vfopid.constweights(C, N);
    useY = strcmp(C.DerivativeOn, 'output');

    y = zeros(N,1); u = zeros(N,1); e = zeros(N,1); ds = zeros(N,1);
    a = nan(N,1); b = nan(N,1); terms = zeros(N,3);
    ua = zeros(N,1);  % control actually applied (delayed + disturbance)
    uprev = 0;

    for k = 1:N
        % Output
        if nonlin
            y(k) = P.h(t(k), x);
        else
            y(k) = P.C * x + P.D * uprev;
        end
        e(k) = r(k) - y(k);
        if useY, ds(k) = -y(k); else, ds(k) = e(k); end

        % Controller
        [u(k), terms(k,:)] = vfopid.law(C, t(k), e(k), e, ds, k, wI, wD);
        [a(k), b(k)] = orders(C, t(k), e(k));
        u(k) = min(max(u(k), opt.ulim(1)), opt.ulim(2));

        % Applied input (delay + load disturbance)
        if k > nd, uk = u(k-nd); else, uk = 0; end
        ua(k) = uk + d(k);

        % Plant update
        if nonlin
            hs = Ts / opt.substeps; tt = t(k);
            for s = 1:opt.substeps
                k1 = P.f(tt,        x,           ua(k));
                k2 = P.f(tt + hs/2, x + hs/2*k1, ua(k));
                k3 = P.f(tt + hs/2, x + hs/2*k2, ua(k));
                k4 = P.f(tt + hs,   x + hs*k3,   ua(k));
                x  = x + hs/6 * (k1 + 2*k2 + 2*k3 + k4);
                tt = tt + hs;
            end
        else
            x = P.Ad * x + P.Bd * ua(k);
        end
        uprev = ua(k);

        if ~all(isfinite(x)) || any(abs(x) > 1e12)
            y(k+1:end) = NaN; u(k+1:end) = NaN; e(k+1:end) = NaN;
            break;
        end
    end

    res = struct('t', t, 'r', r, 'y', y, 'u', u, 'e', e, ...
        'alpha', a, 'beta', b, 'terms', terms, 'Ts', Ts);

    if nargout == 0
        vfopid_plot(res);
        clear res;
    end

end

% -------------------------------------------------------------------------
function v = sigvec(s, t)
    if isa(s, 'function_handle')
        v = arrayfun(s, t);
    elseif isscalar(s)
        v = s * ones(size(t));
    else
        v = s(:);
        if numel(v) ~= numel(t)
            error('VFOPID_SIM:SignalLength', ...
                'Signal vectors must have the same length as the time vector.');
        end
    end
end

function [P, nonlin] = plantmodel(plant, Ts, opt)
    nonlin = false;
    if isstruct(plant) && isfield(plant, 'f')
        nonlin = true;
        P = plant;
        if ~isfield(P, 'x0'), error('VFOPID_SIM:NoX0', 'Nonlinear plant needs field x0.'); end
        return;
    end
    if iscell(plant)
        [A, B, Cm, D] = tf2ss_local(plant{1}, plant{2});
    elseif isstruct(plant)
        A = plant.A; B = plant.B; Cm = plant.C; D = plant.D;
    elseif isa(plant, 'fotf')
        G = oustapp(plant, opt.oustaloupw(1), opt.oustaloupw(2), opt.oustaloupn);
        [A, B, Cm, D] = ssdata(ss(G));
    elseif isa(plant, 'lti')
        [A, B, Cm, D] = ssdata(ss(plant));
    else
        error('VFOPID_SIM:BadPlant', 'Unsupported plant type.');
    end
    n = size(A,1);
    % Zero-order-hold discretisation (base MATLAB expm)
    M  = expm([A B; zeros(1, n+1)] * Ts);
    P.A = A; P.Ad = M(1:n, 1:n); P.Bd = M(1:n, n+1);
    P.C = Cm; P.D = D;
end

function [A, B, C, D] = tf2ss_local(num, den)
    num = num(:).'; den = den(:).';
    while numel(den) > 1 && den(1) == 0, den(1) = []; end
    while numel(num) > 1 && num(1) == 0, num(1) = []; end
    n = numel(den) - 1;
    if numel(num) > n + 1
        error('VFOPID_SIM:Improper', 'Plant transfer function must be proper.');
    end
    num = [zeros(1, n + 1 - numel(num)), num] / den(1);
    den = den / den(1);
    D = num(1);
    if n == 0
        A = zeros(0); B = zeros(0,1); C = zeros(1,0);
        return;
    end
    A = [-den(2:end); eye(n-1), zeros(n-1,1)];
    B = [1; zeros(n-1,1)];
    C = num(2:end) - num(1) * den(2:end);
end
