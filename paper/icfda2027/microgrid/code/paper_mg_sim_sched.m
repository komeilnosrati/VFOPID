function R = paper_mg_sim_sched(P, S, T)
%PAPER_MG_SIM_SCHED Microgrid episode with the VFOPID tuned by the two-stage
%   NN tuner T (see paper_sched). The tuner sets [Kp Ki Kd lambda mu] every
%   T.Tc seconds; the VFOPID (GL, memory P.Memory) runs at P.Ts.
%   With T.pid = true the law is an integer-order PID with anti-windup (NN-PID).
%   Plant as in vfopid_mg_sim (optional S.H, S.EssMax).
    h = P.Ts; N = numel(S.t); M = P.Memory; nd = round(T.Tc / h);
    x = zeros(7, 1); [df, u] = deal(zeros(N, 1)); theta = zeros(N, 5);
    ebuf = zeros(M + 1, 1); jj = (1:M).';
    tvH = isfield(S, 'H'); tvE = isfield(S, 'EssMax');
    st = []; th = T.LB + (T.UB - T.LB) .* T.a0; ord = [NaN NaN];
    tvD = isfield(S, 'Delay'); ubuf = zeros(1000, 1);    % S.Delay: actuation delay [samples]
    ctx = isfield(S, 'Ctx');                             % S.Ctx: N x 2 context for the tuner
    pid = isfield(T, 'pid') && T.pid; isum = 0; ePrev = 0; uPrev = 0;
    for k = 1:N
        if tvH, P.H = S.H(k); end
        if tvE, P.EssMax = S.EssMax(k); end
        df(k) = x(1); e = -df(k);
        if mod(k - 1, nd) == 0
            if ctx, cx = S.Ctx(k, :).'; else, cx = []; end
            [th, st] = paper_sched('act', T, st, df(k), min(max(x(7), -P.EssMax), P.EssMax), cx);
        end
        if pid      % integer-order PID: running integral with conditional integration
            if ~((uPrev >= P.ULim(2) && e > 0) || (uPrev <= P.ULim(1) && e < 0)), isum = isum + e; end
            uk = th(1) * e + th(2) * h * isum + th(3) * (e - ePrev) / h; ePrev = e;
        else
        if th(4) ~= ord(1), wI = cumprod([1; 1 - (1 - th(4)) ./ jj]); ord(1) = th(4); end
        if th(5) ~= ord(2), wD = cumprod([1; 1 - (th(5) + 1) ./ jj]); ord(2) = th(5); end
        ebuf = [e; ebuf(1:end-1)];
        uk = th(1) * e + th(2) * h^th(4) * (wI.' * ebuf) + th(3) * h^(-th(5)) * (wD.' * ebuf);
        end
        uk = min(max(uk, P.ULim(1)), P.ULim(2));
        u(k) = uk; uPrev = uk; theta(k, :) = th.';
        ua = uk; if tvD, ubuf = [uk; ubuf(1:end-1)]; ua = ubuf(1 + S.Delay(k)); end
        d = [S.PL(k); S.W1(k); S.W2(k); ua];
        k1 = f(x, d, P); k2 = f(x + h/2 * k1, d, P); k3 = f(x + h/2 * k2, d, P); k4 = f(x + h * k3, d, P);
        x = x + h/6 * (k1 + 2*k2 + 2*k3 + k4);
        if ~all(isfinite(x)), df(k+1:end) = 1; break; end
    end
    R = struct('t', S.t, 'df', df, 'u', u, 'theta', theta, ...
        'IAE', h * sum(abs(df)), 'maxDev', max(abs(df)), 'ISU', h * sum(u.^2));
end

function dx = f(x, d, P)
    df = x(1); xi = x(2); Pg = x(3); Pm = x(4); P1 = x(5); P2 = x(6); Pe = x(7);
    PL = d(1); W1 = d(2); W2 = d(3); u = d(4);
    Pess = min(max(Pe, -P.EssMax), P.EssMax);
    g = Pg;
    if abs(g) <= P.DeadBand, g = 0; else, g = g - sign(g) * P.DeadBand; end
    g = min(max(g, -P.GovMax), P.GovMax);
    dx = [ (Pm + P1 + P2 + Pess - PL - P.D * df) / (2 * P.H); -P.Kt * df; (-df / P.R + xi - Pg) / P.Tg;
           (g - Pm) / P.Tt; (W1 - P1) / P.Twt; (W2 - P2) / P.Tpv; (u - Pe) / P.Tvi ];
end
