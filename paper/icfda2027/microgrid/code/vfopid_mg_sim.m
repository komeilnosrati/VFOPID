function R = vfopid_mg_sim(P, S, mode, arg)
%VFOPID_MG_SIM Simulate the microgrid episode with a VFOPID ESS controller.
%
%   Usage: R = VFOPID_MG_SIM(P, S, MODE, ARG)
%
%   P    - parameters (vfopid_mg_params), S - scenario (vfopid_mg_scenario)
%          optional S.H and S.EssMax (N x 1) make the inertia and the ESS
%          limit time-varying
%   MODE - 'none'   : no ESS control (u = 0)
%          'vfopid' : VFOPID with fixed ARG = [Kp Ki Kd alpha beta]
%          'ss'     : any linear controller as a discrete state space on
%                     e = -df: ARG = struct with fields A, B, C, D
%                     (for example an Oustaloup FOPID, discretised with Ts)
%
%   R fields: t, df (frequency deviation), u (ESS command), Pess, Pm, Pres,
%             PL, theta (N x 5), reward (per sample), meanReward, IAE,
%             maxDev (max |df|), ISU (integral of u^2), obs (N x 4
%             observations), PessRaw (ESS output before its limiter)
%
%   Reward (adapted from the "calculate reward" block of the original
%   model): r = 10/(|df| + 0.5) - 10*max(0, |df| - 0.05); maximum 20.

    h = P.Ts;
    t = S.t;
    N = numel(t);
    M = P.Memory;

    x = zeros(7, 1);     % [df; xi; Pg; Pm; P1; P2; Pe]
    [df, u, Pess, Pm, Pres, rew, PessRaw] = deal(zeros(N, 1));
    theta = zeros(N, 5);
    obs = zeros(N, 4);
    intdf = 0;
    jj = (1:M).';
    ebuf = zeros(M + 1, 1);

    switch mode
        case 'none'
            th = zeros(5, 1);
        case 'vfopid'
            th = arg(:);
            wI = cumprod([1; 1 - (1 - th(4)) ./ (1:M).']);   % order -alpha
            wD = cumprod([1; 1 - (th(5) + 1) ./ (1:M).']);   % order  beta
            cI = h^th(4); cD = h^(-th(5));
        case 'ss'
            Ac = arg.A; Bc = arg.B(:); Cc = arg.C(:).'; Dc = arg.D;
            xc = zeros(size(Ac, 1), 1); th = zeros(5, 1);
        otherwise
            error('VFOPID_MG_SIM:Mode', 'Unknown mode ''%s''.', mode);
    end

    tvH = isfield(S, 'H'); tvE = isfield(S, 'EssMax');   % optional time-varying plant
    for k = 1:N
        if tvH, P.H = S.H(k); end
        if tvE, P.EssMax = S.EssMax(k); end
        df(k) = x(1);
        e = -df(k);                         % reference 0
        % observations [df, int df, d df/dt, dP]
        if k > 1, ddf = (df(k) - df(k-1)) / h; else, ddf = 0; end
        Pnet = x(4) + x(5) + x(6) + min(max(x(7), -P.EssMax), P.EssMax) - S.PL(k);
        obs(k, :) = [df(k), intdf, ddf, Pnet];
        intdf = intdf + h * df(k);
        switch mode
            case 'none'
                uk = 0;
            case 'vfopid'
                ebuf = [e; ebuf(1:end-1)];
                uk = th(1) * e + th(2) * cI * (wI.' * ebuf) + th(3) * cD * (wD.' * ebuf);
            case 'ss'
                uk = Cc * xc + Dc * e;
                xc = Ac * xc + Bc * e;
        end
        uk = min(max(uk, P.ULim(1)), P.ULim(2));
        u(k) = uk; theta(k, :) = th.';

        % plant: RK4 over one step with inputs held
        d = [S.PL(k); S.W1(k); S.W2(k); uk];
        k1 = f(x, d, P);
        k2 = f(x + h/2 * k1, d, P);
        k3 = f(x + h/2 * k2, d, P);
        k4 = f(x + h * k3, d, P);
        Pm(k) = x(4); Pres(k) = x(5) + x(6);
        Pess(k) = min(max(x(7), -P.EssMax), P.EssMax);
        PessRaw(k) = x(7);
        x = x + h/6 * (k1 + 2*k2 + 2*k3 + k4);

        a = abs(df(k));
        rew(k) = 10 / (a + 0.5) - 10 * max(0, a - 0.05);
        if ~all(isfinite(x)), break; end
    end

    R = struct('t', t, 'df', df, 'u', u, 'Pess', Pess, 'Pm', Pm, 'Pres', Pres, ...
        'PL', S.PL, 'theta', theta, 'reward', rew, 'meanReward', mean(rew), ...
        'IAE', h * sum(abs(df)), 'maxDev', max(abs(df)), 'ISU', h * sum(u.^2), 'obs', obs, 'PessRaw', PessRaw);
end

function dx = f(x, d, P)
    df = x(1); xi = x(2); Pg = x(3); Pm = x(4); P1 = x(5); P2 = x(6); Pe = x(7);
    PL = d(1); W1 = d(2); W2 = d(3); u = d(4);
    Pess = min(max(Pe, -P.EssMax), P.EssMax);
    g = Pg;                                   % governor dead band
    if abs(g) <= P.DeadBand, g = 0; else, g = g - sign(g) * P.DeadBand; end
    g = min(max(g, -P.GovMax), P.GovMax);
    dx = [ (Pm + P1 + P2 + Pess - PL - P.D * df) / (2 * P.H);
           -P.Kt * df;
           (-df / P.R + xi - Pg) / P.Tg;
           (g - Pm) / P.Tt;
           (W1 - P1) / P.Twt;
           (W2 - P2) / P.Tpv;
           (u - Pe) / P.Tvi ];
end
