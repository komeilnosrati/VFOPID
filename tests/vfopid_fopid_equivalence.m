function out = vfopid_fopid_equivalence(theta, varargin)
%VFOPID_FOPID_EQUIVALENCE Is VFOPID with constant parameters the classic FOPID?
%
%   Usage: OUT = VFOPID_FOPID_EQUIVALENCE                 episode-tuned values
%          OUT = VFOPID_FOPID_EQUIVALENCE(THETA)          THETA = [Kp Ki Kd lambda mu]
%          OUT = VFOPID_FOPID_EQUIVALENCE(THETA, 'Name', value, ...)
%
%   Compares, for the same constant [Kp Ki Kd lambda mu]:
%     EXACT  - the ideal FOPID  C(s) = Kp + Ki s^-lambda + Kd s^mu
%              (analytic step response and frequency response)
%     GL     - the VFOPID block/class with constant orders, Grunwald-
%              Letnikov at sample time Ts, full memory
%     GL-L   - the same with the short memory used in the microgrid
%     OUST   - the usual FOPID implementation: Oustaloup approximation of
%              s^-lambda and s^mu (band [wb, wh], order N), discretised
%              at Ts with Tustin (default) or zero-order hold
%     FOMCON - fracpid + oustapp from FOMCON, if FOMCON and the Control
%              System Toolbox are on the path (MATLAB only)
%   in three tests:
%     1) controller output for a unit step error (open loop)
%     2) frequency response (Bode) of the controller
%     3) the closed microgrid loop (vfopid_mg_sim, base scenario), also
%        with an Oustaloup FOPID whose low corner wb = 1/(Memory*Ts)
%        matches the GL memory
%
%   Options: 'Ts' (0.02), 'Memory' (500), 'Band' ([1e-3 1e3]), 'N' (5),
%            'Method' ('tustin' or 'zoh', discretisation of Oustaloup),
%            'Plot' (true), 'Loop' (run test 3; default true when the
%            microgrid model in paper/icfda2027/microgrid/code is on the path)
%
%   OUT - struct with the errors of each test (printed as well).

    here = fileparts(mfilename('fullpath'));
    root = fileparts(here);
    addpath(root, fullfile(root, 'paper', 'icfda2027', 'microgrid', 'code'));
    if nargin < 1 || isempty(theta), theta = [9.984 2 2 0.680 0.741]; end
    o = struct('ts', 0.02, 'memory', 500, 'band', [1e-3 1e3], 'n', 5, ...
        'method', 'tustin', 'plot', true, 'loop', exist('vfopid_mg_sim', 'file') == 2);
    for i = 1:2:numel(varargin), o.(lower(varargin{i})) = varargin{i+1}; end
    Kp = theta(1); Ki = theta(2); Kd = theta(3); lam = theta(4); mu = theta(5);
    h = o.ts; L = o.memory;
    fprintf('FOPID [Kp Ki Kd lambda mu] = [%g %g %g %g %g], Ts = %g s, memory %d samples (%g s)\n', ...
        Kp, Ki, Kd, lam, mu, h, L, L * h);

    % ---- discrete Oustaloup FOPID (always available) ----------------------
    Css = oustFOPID(Kp, Ki, Kd, lam, mu, o.band(1), o.band(2), o.n, h, o.method);

    %% 1) step response of the controller (e = 1 for t >= 0)
    Tend = 60; t = (0:h:Tend).'; e = ones(size(t));
    uEx = Kp + Ki * t.^lam / gamma(lam + 1) + Kd * t.^(-mu) / gamma(1 - mu);
    uEx(1) = NaN;                               % derivative of a step is infinite at t = 0
    uGL  = control(vfopid(Kp, Ki, Kd, lam, mu, h), e, t);
    uGLL = control(vfopid(Kp, Ki, Kd, lam, mu, h, 'Memory', L), e, t);
    uOu  = dlsimss(Css, e);
    k0 = t >= 1;                                % compare after the first second
    rel = @(u) max(abs(u(k0) - uEx(k0)) ./ abs(uEx(k0)));
    out.step = struct('relErrGL', rel(uGL), 'relErrGLmem', rel(uGLL), 'relErrOust', rel(uOu));
    fprintf('\n1) Step response, t = 1..%g s, max relative error to the exact FOPID:\n', Tend);
    fprintf('   VFOPID (GL, full memory)      %8.4f %%\n', 100 * out.step.relErrGL);
    fprintf('   VFOPID (GL, memory %4d)      %8.4f %%   (integral stops growing after %g s)\n', ...
        L, 100 * out.step.relErrGLmem, L * h);
    fprintf('   Oustaloup FOPID (N=%d, %s)  %8.4f %%\n', o.n, o.method, 100 * out.step.relErrOust);

    %% 2) frequency response
    w = logspace(-3, log10(pi / h), 300).';     % up to the Nyquist frequency
    s = 1i * w; z = exp(1i * w * h);
    CEx  = Kp + Ki * s.^(-lam) + Kd * s.^mu;
    del  = (1 - 1 ./ z) / h;                    % GL: (1 - z^-1)/h, full memory
    CGL  = Kp + Ki * del.^(-lam) + Kd * del.^mu;
    CGLL = Kp + Ki * h^lam * glTrunc(-lam, L, z) + Kd * h^(-mu) * glTrunc(mu, L, z);
    COu  = freqss(Css, z);
    m = @(C) 20 * log10(abs(C)); p = @(C) angle(C) * 180 / pi;
    bands = {[1e-2 1], 'w = 0.01-1 rad/s'; [1 10], 'w = 1-10 rad/s'; [10 pi/h], sprintf('w = 10-%.0f rad/s', pi/h)};
    fprintf('\n2) Frequency response, max |error| to the exact FOPID [dB / deg]:\n');
    fprintf('   %-18s %18s %18s %18s\n', '', 'GL full memory', sprintf('GL memory %d', L), 'Oustaloup');
    for b = 1:size(bands, 1)
        ib = w >= bands{b,1}(1) & w <= bands{b,1}(2);
        em = @(C) max(abs(m(C(ib)) - m(CEx(ib))));
        ep = @(C) max(abs(p(C(ib)) - p(CEx(ib))));
        fprintf('   %-18s %8.3f / %6.2f  %8.3f / %6.2f  %8.3f / %6.2f\n', bands{b,2}, ...
            em(CGL), ep(CGL), em(CGLL), ep(CGLL), em(COu), ep(COu));
        out.freq(b) = struct('band', bands{b,1}, 'GL', [em(CGL) ep(CGL)], ...
            'GLmem', [em(CGLL) ep(CGLL)], 'Oust', [em(COu) ep(COu)]);
    end

    % FOMCON's own FOPID, if available
    CFo = [];
    if exist('fracpid', 'file') && exist('oustapp', 'file') && exist('freqresp', 'file')
        try
            Cf = fracpid(Kp, Ki, lam, Kd, mu);
            Gz = oustapp(Cf, o.band(1), o.band(2), o.n);
            CFo = squeeze(freqresp(Gz, w));
            ib = w >= 1e-2 & w <= pi / h;
            fprintf('   FOMCON fracpid+oustapp (continuous) vs our Oustaloup, 0.01 rad/s - Nyquist: %.3g dB\n', ...
                max(abs(m(CFo(ib)) - m(freqss(Css, z(ib)) ))));
            fprintf('   FOMCON fracpid+oustapp (continuous) vs exact FOPID,  0.01 rad/s - Nyquist: %.3g dB\n', ...
                max(abs(m(CFo(ib)) - m(CEx(ib)))));
        catch err
            fprintf('   (FOMCON comparison skipped: %s)\n', err.message);
            CFo = [];
        end
    else
        fprintf('   (FOMCON not on the path: FOMCON comparison skipped)\n');
    end

    %% 3) closed microgrid loop
    if o.loop
        P = vfopid_mg_params(); P.Ts = h; P.Memory = L;
        S = vfopid_mg_scenario(P);
        Rg  = vfopid_mg_sim(P, S, 'vfopid', theta);
        P2 = P; P2.Memory = 10 * L;
        Rg2 = vfopid_mg_sim(P2, S, 'vfopid', theta);
        Ro  = vfopid_mg_sim(P, S, 'ss', Css);
        % Oustaloup with its low corner matched to the GL memory: wb = 1/(L*Ts)
        wbm = 1 / (L * h);
        Cm  = oustFOPID(Kp, Ki, Kd, lam, mu, wbm, o.band(2), o.n, h, o.method);
        Rm  = vfopid_mg_sim(P, S, 'ss', Cm);
        d = @(a, b) max(abs(a.df - b.df));
        fprintf('\n3) Microgrid loop (base scenario, 1000 s):\n');
        fprintf('   %-34s %8s %10s %10s\n', '', 'IAE', 'max |df|', 'reward');
        pr = @(n, R) fprintf('   %-34s %8.3f %10.4f %10.4f\n', n, R.IAE, R.maxDev, R.meanReward);
        pr(sprintf('VFOPID, GL memory %d', L), Rg);
        pr(sprintf('VFOPID, GL memory %d', 10 * L), Rg2);
        pr(sprintf('Oustaloup FOPID, band [%g %g]', o.band), Ro);
        pr(sprintf('Oustaloup FOPID, band [%g %g]', wbm, o.band(2)), Rm);
        fprintf('   time ESS command saturated: GL %.1f %%, Oustaloup %.1f %%, matched Oustaloup %.1f %%\n', ...
            100 * mean(abs(Rg.u) >= 0.999 * P.ULim(2)), 100 * mean(abs(Ro.u) >= 0.999 * P.ULim(2)), ...
            100 * mean(abs(Rm.u) >= 0.999 * P.ULim(2)));
        fprintf('   max |df difference|: GL %d vs Oustaloup %.2e, GL %d vs matched Oustaloup %.2e, GL %d vs GL %d %.2e\n', ...
            L, d(Rg, Ro), L, d(Rg, Rm), L, 10 * L, d(Rg, Rg2));
        out.loop = struct('IAE', [Rg.IAE Rg2.IAE Ro.IAE Rm.IAE], ...
            'maxDev', [Rg.maxDev Rg2.maxDev Ro.maxDev Rm.maxDev], ...
            'maxDiffGLvsOust', d(Rg, Ro), 'maxDiffGLvsMatched', d(Rg, Rm), 'maxDiffGLvsGL10', d(Rg, Rg2));
    end

    %% plots
    if o.plot
        figure('Name', 'VFOPID (constant orders) vs FOPID: step response');
        plot(t, uEx, 'k', t, uGL, 'r--', t, uGLL, 'b-.', t, uOu, 'g:', 'LineWidth', 1.2); grid on;
        xlabel('t [s]'); ylabel('u for a unit step error');
        legend('exact FOPID', 'VFOPID GL, full memory', sprintf('VFOPID GL, memory %d', L), ...
            sprintf('Oustaloup FOPID, N=%d', o.n), 'Location', 'best');
        figure('Name', 'VFOPID (constant orders) vs FOPID: Bode');
        subplot(2,1,1);
        semilogx(w, m(CEx), 'k', w, m(CGL), 'r--', w, m(CGLL), 'b-.', w, m(COu), 'g:', 'LineWidth', 1.2);
        if ~isempty(CFo), hold on; semilogx(w, m(CFo), 'm:'); end
        grid on; ylabel('|C| [dB]');
        lg = {'exact FOPID', 'VFOPID GL, full memory', sprintf('VFOPID GL, memory %d', L), ...
              sprintf('Oustaloup FOPID, N=%d', o.n)};
        if ~isempty(CFo), lg{end+1} = 'FOMCON fracpid+oustapp'; end
        legend(lg, 'Location', 'best');
        subplot(2,1,2);
        semilogx(w, p(CEx), 'k', w, p(CGL), 'r--', w, p(CGLL), 'b-.', w, p(COu), 'g:', 'LineWidth', 1.2);
        if ~isempty(CFo), hold on; semilogx(w, p(CFo), 'm:'); end
        grid on; ylabel('phase [deg]'); xlabel('\omega [rad/s]');
        if o.loop
            figure('Name', 'VFOPID (constant orders) vs FOPID: microgrid loop');
            subplot(2,1,1);
            plot(S.t, Ro.df, 'g', S.t, Rm.df, 'b', S.t, Rg.df, 'r--'); grid on; ylabel('\Delta f [p.u.]');
            legend(sprintf('Oustaloup FOPID [%g %g]', o.band), sprintf('Oustaloup FOPID [%g %g]', wbm, o.band(2)), ...
                sprintf('VFOPID GL, memory %d', L), 'Location', 'best');
            subplot(2,1,2);
            plot(S.t, Ro.u, 'g', S.t, Rm.u, 'b', S.t, Rg.u, 'r--'); grid on;
            ylabel('ESS command u'); xlabel('t [s]');
        end
    end
end

% -------------------------------------------------------------------------
function C = oustFOPID(Kp, Ki, Kd, lam, mu, wb, wh, N, h, method)
% Oustaloup FOPID Kp + Ki*s^-lam + Kd*s^mu as a continuous state space
% (cascade of first-order sections, well conditioned), discretised with
% Tustin (bilinear) or zero-order hold.
    [A1, B1, C1, D1] = oustSS(-lam, wb, wh, N);
    [A2, B2, C2, D2] = oustSS(mu, wb, wh, N);
    n1 = size(A1, 1); n2 = size(A2, 1);
    A = blkdiag(A1, A2); B = [B1; B2];
    Cc = [Ki * C1, Kd * C2]; D = Kp + Ki * D1 + Kd * D2;
    n = n1 + n2;
    if strcmpi(method, 'zoh')
        M = expm([A B; zeros(1, n + 1)] * h);
        C = struct('A', M(1:n, 1:n), 'B', M(1:n, n + 1), 'C', Cc, 'D', D);
    else
        Q = inv(eye(n) - A * h / 2);
        C = struct('A', (eye(n) + A * h / 2) * Q, 'B', Q * B * sqrt(h), ...
                   'C', sqrt(h) * Cc * Q, 'D', D + Cc * Q * B * h / 2);
    end
end

function [A, B, C, D] = oustSS(g, wb, wh, N)
% Oustaloup approximation of s^g on [wb, wh]:
%   K * prod_k (s + wz_k)/(s + wp_k), k = -N..N, as a cascade of sections
%   (s + z)/(s + p) = 1 + (z - p)/(s + p).
    k = (-N:N).';
    wz = wb * (wh / wb).^((k + N + 0.5 * (1 - g)) / (2 * N + 1));
    wp = wb * (wh / wb).^((k + N + 0.5 * (1 + g)) / (2 * N + 1));
    K = wh^g;
    n = numel(k);
    A = zeros(n); B = zeros(n, 1); C = zeros(1, n);
    % section i: x_i' = -wp_i x_i + v_i,  y_i = (wz_i - wp_i) x_i + v_i,  v_1 = K e
    % v_i = y_{i-1}; write y_i in terms of the states and e
    Cy = zeros(1, n); Dy = K;            % y_0 = K e
    for i = 1:n
        A(i, :) = Cy; A(i, i) = A(i, i) - wp(i);
        B(i) = Dy;
        Cy = Cy; Cy(i) = Cy(i) + (wz(i) - wp(i));    % y_i = y_{i-1} + (z-p) x_i
    end
    C = Cy; D = Dy;
end

function y = dlsimss(C, e)
    x = zeros(size(C.A, 1), 1); y = zeros(size(e));
    for k = 1:numel(e)
        y(k) = C.C * x + C.D * e(k);
        x = C.A * x + C.B * e(k);
    end
end

function H = freqss(C, z)
    n = size(C.A, 1); H = zeros(size(z));
    for i = 1:numel(z)
        H(i) = C.C * ((z(i) * eye(n) - C.A) \ C.B) + C.D;
    end
end

function H = glTrunc(q, L, z)
% sum_{j=0}^{L} w_j(q) z^-j  (GL operator with memory L, without h^-q)
    w = cumprod([1; 1 - (q + 1) ./ (1:L).']);
    H = zeros(size(z));
    for i = 1:numel(z)
        H(i) = w.' * (z(i) .^ -(0:L).');
    end
end
