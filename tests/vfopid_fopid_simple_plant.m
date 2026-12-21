function out = vfopid_fopid_simple_plant(varargin)
%VFOPID_FOPID_SIMPLE_PLANT VFOPID with fixed parameters vs FOPID on a simple plant.
%
%   Usage: OUT = VFOPID_FOPID_SIMPLE_PLANT
%          OUT = VFOPID_FOPID_SIMPLE_PLANT('Name', value, ...)
%
%   Closed loop  r -> e -> controller -> u -> plant G(s) -> y, unit step
%   reference at t = 0 and a load disturbance at the plant input at
%   t = TLoad. The same constant [Kp Ki Kd lambda mu] is used in:
%     REF    - reference: GL FOPID with full memory at Ts/5 (close to the
%              continuous FOPID)
%     GL     - VFOPID (constant orders), GL, full memory, sample time Ts
%     GL-L   - the same with a short memory of 'Memory' samples
%     OUST   - classic FOPID: Oustaloup approximation of s^-lambda and
%              s^mu, band [wb wh], order N, Tustin at Ts
%     OUST-L - Oustaloup with its low corner matched to the memory,
%              wb = 1/(Memory*Ts)
%     FOMCON - fracpid + oustapp + feedback (continuous), if FOMCON and
%              the Control System Toolbox are on the path (MATLAB only)
%
%   Options:
%     'Plant'   - {num, den} of G(s)                  ({1, [1 3 3 1]} = 1/(s+1)^3)
%     'Theta'   - [Kp Ki Kd lambda mu]                ([1.2 0.6 0.8 0.9 0.8])
%     'Ts'      - sample time [s]                     (0.01)
%     'Tf'      - simulation length [s]               (60)
%     'TLoad'   - time of the load disturbance [s]    (30)
%     'Load'    - its size at the plant input         (-0.5)
%     'Memory'  - short GL memory [samples]           (500 = 5 s)
%     'Band'    - Oustaloup band [wb wh] [rad/s]      ([1e-3 1e3])
%     'N'       - Oustaloup order                     (5)
%     'ULim'    - control limits [umin umax]          ([-Inf Inf])
%     'Plot'    - true/false                          (true)
%
%   OUT - struct with y, u for each controller and the error table.

    o = struct('plant', {{1, [1 3 3 1]}}, 'theta', [1.2 0.6 0.8 0.9 0.8], ...
        'ts', 0.01, 'tf', 60, 'tload', 30, 'load', -0.5, 'memory', 500, ...
        'band', [1e-3 1e3], 'n', 5, 'ulim', [-Inf Inf], 'plot', true);
    for i = 1:2:numel(varargin), o.(lower(varargin{i})) = varargin{i+1}; end
    th = o.theta; h = o.ts; L = o.memory;
    Kp = th(1); Ki = th(2); Kd = th(3); lam = th(4); mu = th(5);

    t = (0:h:o.tf).';
    fprintf('Plant G(s) = %s / %s,  FOPID [Kp Ki Kd lambda mu] = [%g %g %g %g %g]\n', ...
        mat2str(o.plant{1}), mat2str(o.plant{2}), th);
    fprintf('Ts = %g s, short memory %d samples (%g s), Oustaloup N = %d\n', h, L, L * h, o.n);

    % reference at Ts/5, full memory
    r10 = 5; h10 = h / r10; t10 = (0:h10:o.tf).';
    [y10, u10] = loopGL(o, h10, t10, Inf);
    yRef = y10(1:r10:end); uRef = u10(1:r10:end);

    names = {'VFOPID GL, full memory', sprintf('VFOPID GL, memory %d', L), ...
             sprintf('Oustaloup FOPID [%g %g]', o.band), ...
             sprintf('Oustaloup FOPID [%g %g]', 1 / (L * h), o.band(2))};
    Y = zeros(numel(t), 4); U = Y;
    [Y(:,1), U(:,1)] = loopGL(o, h, t, Inf);
    [Y(:,2), U(:,2)] = loopGL(o, h, t, L);
    C1 = oustFOPID(Kp, Ki, Kd, lam, mu, o.band(1), o.band(2), o.n, h);
    C2 = oustFOPID(Kp, Ki, Kd, lam, mu, 1 / (L * h), o.band(2), o.n, h);
    [Y(:,3), U(:,3)] = loopSS(o, h, t, C1);
    [Y(:,4), U(:,4)] = loopSS(o, h, t, C2);

    % optional FOMCON (continuous Oustaloup FOPID, no disturbance input here:
    % compared on the reference step only, up to TLoad)
    yFo = [];
    if exist('fracpid', 'file') && exist('oustapp', 'file') && exist('lsim', 'file')
        try
            Cf = oustapp(fracpid(Kp, Ki, lam, Kd, mu), o.band(1), o.band(2), o.n);
            G  = tf(o.plant{1}, o.plant{2});
            yFo = lsim(feedback(Cf * G, 1), ones(size(t)), t);
        catch err
            fprintf('(FOMCON comparison skipped: %s)\n', err.message);
        end
    else
        fprintf('(FOMCON not on the path: FOMCON comparison skipped)\n');
    end

    % metrics
    iae = @(y) h * sum(abs(1 - y));
    fprintf('\n%-34s %10s %10s %9s %9s %11s\n', 'Controller', 'max|dy|', 'max|du|', 'IAE', 'overshoot', 'load peak');
    fprintf('%-34s %10s %10s %9.4f %8.2f%% %11.4f\n', 'Reference (GL full memory, Ts/5)', '-', '-', ...
        iae(yRef), 100 * (max(yRef(t < o.tload)) - 1), min(yRef(t >= o.tload)));
    out.table = zeros(4, 5);
    for i = 1:4
        k1 = t >= 0.5 & abs(t - o.tload) > 0.5;   % skip the derivative kicks
        row = [max(abs(Y(:,i) - yRef)), max(abs(U(k1,i) - uRef(k1))), iae(Y(:,i)), ...
               100 * (max(Y(t < o.tload, i)) - 1), min(Y(t >= o.tload, i))];
        out.table(i, :) = row;
        fprintf('%-34s %10.2e %10.2e %9.4f %8.2f%% %11.4f\n', names{i}, row);
    end
    if ~isempty(yFo)
        k = t < o.tload;
        fprintf('%-34s %10.2e %10s\n', 'FOMCON fracpid+oustapp (to TLoad)', max(abs(yFo(k) - yRef(k))), '-');
    end
    fprintf('max|dy|: largest output difference to the reference; max|du|: same for u, outside 0.5 s around the steps\n');
    out.t = t; out.y = Y; out.u = U; out.yRef = yRef; out.uRef = uRef; out.names = names;

    if o.plot
        col = [0.85 0.1 0.1; 0.0 0.45 0.9; 0.0 0.6 0.3; 0.6 0.3 0.8];
        sty = {'-', '--', '-.', ':'};
        figure('Name', 'VFOPID (fixed) vs FOPID on a simple plant');
        subplot(3,1,1); hold on; grid on;
        plot(t, yRef, 'k', 'LineWidth', 2);
        for i = 1:4, plot(t, Y(:,i), sty{i}, 'Color', col(i,:), 'LineWidth', 1.2); end
        lg = [{'reference (GL, Ts/5)'}, names];
        if ~isempty(yFo), plot(t, yFo, 'm:'); lg{end+1} = 'FOMCON fracpid+oustapp'; end
        ylabel('y'); legend(lg, 'Location', 'best');
        title('Unit step reference at 0 s, load disturbance at the plant input');
        subplot(3,1,2); hold on; grid on;
        plot(t, uRef, 'k', 'LineWidth', 2);
        for i = 1:4, plot(t, U(:,i), sty{i}, 'Color', col(i,:), 'LineWidth', 1.2); end
        ylabel('u'); ylim(sort([min(uRef(10:end)) max(uRef(10:end))]) .* [1.2 1.2] + [-0.5 0.5]);
        subplot(3,1,3); hold on; grid on;
        for i = 1:4, plot(t, Y(:,i) - yRef, sty{i}, 'Color', col(i,:), 'LineWidth', 1.2); end
        ylabel('y - y_{ref}'); xlabel('t [s]');
    end
end

% -------------------------------------------------------------------------
function [Ad, Bd, Cd, Dd] = plantd(o, h)
    num = o.plant{1}; den = o.plant{2};
    num = num / den(1); den = den / den(1);
    n = numel(den) - 1;
    num = [zeros(1, n + 1 - numel(num)), num];
    A = [-den(2:end); eye(n - 1), zeros(n - 1, 1)];
    B = [1; zeros(n - 1, 1)];
    Dd = num(1);
    Cd = num(2:end) - num(1) * den(2:end);
    M = expm([A B; zeros(1, n + 1)] * h);
    Ad = M(1:n, 1:n); Bd = M(1:n, n + 1);
end

function [y, u] = loopGL(o, h, t, L)
    [Ad, Bd, Cd, Dd] = plantd(o, h);
    th = o.theta; N = numel(t);
    M = min(N, L + 1);
    wI = cumprod([1; 1 - (1 - th(4)) ./ (1:M-1).']) * h^th(4);    % order -lambda
    wD = cumprod([1; 1 - (th(5) + 1) ./ (1:M-1).']) * h^(-th(5)); % order  mu
    ebuf = zeros(M, 1); x = zeros(size(Ad, 1), 1);
    y = zeros(N, 1); u = y; uprev = 0;
    for k = 1:N
        y(k) = Cd * x + Dd * uprev;
        e = 1 - y(k);
        ebuf = [e; ebuf(1:end-1)];
        uk = th(1) * e + th(2) * (wI.' * ebuf) + th(3) * (wD.' * ebuf);
        uk = min(max(uk, o.ulim(1)), o.ulim(2));
        u(k) = uk; uprev = uk;
        d = o.load * (t(k) >= o.tload);
        x = Ad * x + Bd * (uk + d);
    end
end

function [y, u] = loopSS(o, h, t, C)
    [Ad, Bd, Cd, Dd] = plantd(o, h);
    N = numel(t);
    x = zeros(size(Ad, 1), 1); xc = zeros(size(C.A, 1), 1);
    y = zeros(N, 1); u = y; uprev = 0;
    for k = 1:N
        y(k) = Cd * x + Dd * uprev;
        e = 1 - y(k);
        uk = C.C * xc + C.D * e;
        xc = C.A * xc + C.B * e;
        uk = min(max(uk, o.ulim(1)), o.ulim(2));
        u(k) = uk; uprev = uk;
        d = o.load * (t(k) >= o.tload);
        x = Ad * x + Bd * (uk + d);
    end
end

function C = oustFOPID(Kp, Ki, Kd, lam, mu, wb, wh, N, h)
% Oustaloup FOPID Kp + Ki*s^-lam + Kd*s^mu, Tustin at h
    [A1, B1, C1, D1] = oustSS(-lam, wb, wh, N);
    [A2, B2, C2, D2] = oustSS(mu, wb, wh, N);
    A = blkdiag(A1, A2); B = [B1; B2];
    Cc = [Ki * C1, Kd * C2]; D = Kp + Ki * D1 + Kd * D2;
    n = size(A, 1);
    Q = inv(eye(n) - A * h / 2);
    C = struct('A', (eye(n) + A * h / 2) * Q, 'B', Q * B * sqrt(h), ...
               'C', sqrt(h) * Cc * Q, 'D', D + Cc * Q * B * h / 2);
end

function [A, B, C, D] = oustSS(g, wb, wh, N)
% Oustaloup s^g on [wb, wh] as a cascade of (s + wz)/(s + wp) sections
    k = (-N:N).';
    wz = wb * (wh / wb).^((k + N + 0.5 * (1 - g)) / (2 * N + 1));
    wp = wb * (wh / wb).^((k + N + 0.5 * (1 + g)) / (2 * N + 1));
    n = numel(k);
    A = zeros(n); B = zeros(n, 1);
    Cy = zeros(1, n); Dy = wh^g;
    for i = 1:n
        A(i, :) = Cy; A(i, i) = A(i, i) - wp(i);
        B(i) = Dy;
        Cy(i) = Cy(i) + (wz(i) - wp(i));
    end
    C = Cy; D = Dy;
end
