function fig3_from_toolbox()
% FIG3_FROM_TOOLBOX  Data and plots of Fig. 3(a)-(f) from the VFOPID toolbox code.
%
%   Run in MATLAB with FOMCON's controllers/vfopid folder and its
%   tests subfolder on the path. Writes fig3ab.csv, fig3cdf.csv, fig3e.csv
%   and fig3_info.txt, and draws the six plots.
%
%   (a), (b) frequency response of the controller with constant parameters:
%            ideal FOPID, VFOPID law (GL sum, eq. P1) and Oustaloup filter.
%            The GL curve is the transfer function of the law; it is checked
%            here against the weights returned by vfo_gl_weights.
%            The Oustaloup curve uses FOMCON's fracpid + oustapp when they
%            are on the path, otherwise the same formula.
%   (c), (d), (f) closed loop with 1/(s+1)^3: toolbox test
%            vfopid_fopid_simple_plant (the law run sample by sample).
%            The comparison curve "exact FOPID" in (c), (d) is the exact
%            closed-loop output with the ideal FOPID, obtained by numerical
%            inverse Laplace transform (local function invlap_dehoog).
%   (e)      the same test and vfopid_fopid_equivalence for nine order pairs.

th = [1.2 0.6 0.8 0.9 0.8]; h = 0.01; N = 5; wb = 1e-3; wh = 1e3;
Kp = th(1); Ki = th(2); Kd = th(3); lam = th(4); mu = th(5);
info = fopen('fig3_info.txt', 'w'); fprintf(info, 'version: %s\n', version);

% ---------------------------------------------------------------- (a), (b)
w  = logspace(-3, log10(30), 400).'; s = 1i * w; z = exp(1i * w * h);
Cex = Kp + Ki * s.^(-lam) + Kd * s.^mu;                      % ideal FOPID
dgl = (1 - 1 ./ z) / h;                                       % backward difference
Cgl = Kp + Ki * dgl.^(-lam) + Kd * dgl.^mu;                   % transfer function of the law (P1)
% check of this transfer function against the toolbox weights (tapered sum, w >= 0.05 rad/s)
n = 400000; j = (0:n).'; tap = cos(pi / 2 * j / n).^2;
wI = vfo_gl_weights(-lam, n) .* tap; wD = vfo_gl_weights(mu, n) .* tap;
wc = [0.05 0.2 1 5 30]; dev = zeros(size(wc));
for i = 1:numel(wc)
    zz = exp(-1i * wc(i) * h * j); d1 = (1 - exp(-1i * wc(i) * h)) / h;
    Csum = Kp + Ki * h^lam * (wI.' * zz) + Kd * h^(-mu) * (wD.' * zz);
    dev(i) = abs(Csum - (Kp + Ki * d1^(-lam) + Kd * d1^mu)) / abs(Csum);
end
fprintf('GL transfer function against vfo_gl_weights: largest relative difference %.1e\n', max(dev));
fprintf(info, 'GL transfer function vs vfo_gl_weights, max relative difference: %.3e\n', max(dev));
% Oustaloup filter, Tustin at h
st = 2 / h * (z - 1) ./ (z + 1); src = 'formula of oustapp (FOMCON not on the path)';
Cou = Kp + Ki * oustf(-lam, st, wb, wh, N) + Kd * oustf(mu, st, wb, wh, N);
if exist('fracpid', 'file') && exist('oustapp', 'file') && exist('zpkdata', 'file')
    try
        Cf = oustapp(fracpid(Kp, Ki, lam, Kd, mu), wb, wh, N);
        [zz, pp, kk] = zpkdata(zpk(Cf), 'v'); Cfo = zeros(size(st));
        for i = 1:numel(st), Cfo(i) = kk * prod(st(i) - zz) / prod(st(i) - pp); end
        fprintf(info, 'oustapp against the formula, max relative difference: %.3e\n', max(abs(Cfo - Cou) ./ abs(Cou)));
        Cou = Cfo; src = 'FOMCON fracpid + oustapp';
    catch err
        src = ['formula of oustapp (FOMCON call failed: ' err.message ')'];
    end
end
fprintf('Oustaloup curve from: %s\n', src); fprintf(info, 'Oustaloup curve from: %s\n', src);
db = @(H) 20 * log10(abs(H)); ph = @(H) unwrap(angle(H)) * 180 / pi;
T = [w, db(Cex), ph(Cex), db(Cgl), ph(Cgl), db(Cou), ph(Cou)];
fid = fopen('fig3ab.csv', 'w'); fprintf(fid, 'w,magRef,phRef,magGL,phGL,magOu,phOu\n');
fprintf(fid, '%.6g,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n', T.'); fclose(fid);
k = w < 1;
fprintf(info, 'below 1 rad/s, VFOPID vs ideal: %.3f dB, %.3f deg; Oustaloup vs ideal (whole range): %.2f dB, %.1f deg\n', ...
    max(abs(T(k,4) - T(k,2))), max(abs(T(k,5) - T(k,3))), max(abs(T(:,6) - T(:,2))), max(abs(T(:,7) - T(:,3))));

% ---------------------------------------------------------------- (c), (d), (f)
out = vfopid_fopid_simple_plant('Theta', th, 'Ts', h, 'Plot', false);
% exact output of the loop with the ideal FOPID C(s) = Kp + Ki s^-lambda + Kd s^mu:
% numerical inverse Laplace transform (de Hoog et al., 1982) of the closed-loop
% responses to the reference step and to the load step (o.load = -0.5 at 30 s)
Cs = @(s) Kp + Ki * s.^(-lam) + Kd * s.^mu;  Gs = @(s) 1 ./ (s + 1).^3;
Yr = @(s) Cs(s) .* Gs(s) ./ (1 + Cs(s) .* Gs(s)) ./ s;      % reference step -> y
Yd = @(s) Gs(s) ./ (1 + Cs(s) .* Gs(s)) ./ s;               % load step      -> y
tt = out.t(:); yEx = zeros(size(tt));
for i = 1:numel(tt)
    if tt(i) > 0,  yEx(i) = invlap_dehoog(Yr, tt(i)); end
    if tt(i) > 30, yEx(i) = yEx(i) - 0.5 * invlap_dehoog(Yd, tt(i) - 30); end
end
T = [out.t(:) out.yRef(:) out.y yEx];      % y columns: GL, GL short memory, Oustaloup, Oustaloup matched; then exact
fid = fopen('fig3cdf.csv', 'w'); fprintf(fid, 't,yfine,gl,glmem,oust,oustmem,yexact\n');
fprintf(fid, '%.2f,%.8f,%.8f,%.8f,%.8f,%.8f,%.8f\n', T.'); fclose(fid);
fprintf(info, 'IAE exact: %.3f; max |y - y_exact|: VFOPID %.2e, Oustaloup %.2e, fine-step GL (h/5) %.2e; for 40-60 s: VFOPID %.2e, Oustaloup %.2e\n', ...
    h * sum(abs(1 - yEx)), max(abs(out.y(:,1) - yEx)), max(abs(out.y(:,3) - yEx)), max(abs(out.yRef(:) - yEx)), ...
    max(abs(out.y(tt > 40,1) - yEx(tt > 40))), max(abs(out.y(tt > 40,3) - yEx(tt > 40))));
iae = @(y) h * sum(abs(1 - y));
fprintf(info, 'IAE fine-step GL, VFOPID, Oustaloup: %.3f %.3f %.3f; short window VFOPID, matched Oustaloup: %.2f %.2f\n', ...
    iae(out.yRef), iae(out.y(:,1)), iae(out.y(:,3)), iae(out.y(:,2)), iae(out.y(:,4)));

% ---------------------------------------------------------------- (e)
M = [];
for la = [0.4 0.7 1.0]
    for m = [0.3 0.6 0.9]
        t9 = [Kp Ki Kd la m];
        o = vfopid_fopid_simple_plant('Theta', t9, 'Ts', h, 'Plot', false);
        q = vfopid_fopid_equivalence(t9, 'Ts', h, 'Loop', false, 'Plot', false);
        M(end+1, :) = [la, m, max(abs(o.y(:,1) - o.yRef)), max(abs(o.y(:,3) - o.yRef)), ...
            100 * q.step.relErrGL, 100 * q.step.relErrOust]; %#ok<SAGROW>
    end
end
fid = fopen('fig3e.csv', 'w'); fprintf(fid, 'lam,mu,dyGL,dyOu,stepGL,stepOu\n');
fprintf(fid, '%.1f,%.1f,%.6g,%.6g,%.6g,%.6g\n', M.'); fclose(fid); fclose(info);

% ---------------------------------------------------------------- plots
g1 = [0.75 0.75 0.75]; g2 = [0.35 0.35 0.35]; t = out.t(:);
figure('Color', 'w');
subplot(2, 3, 1); semilogx(w, db(Cex), 'Color', g1, 'LineWidth', 3); hold on; semilogx(w, db(Cou), '--', 'Color', g2); semilogx(w, db(Cgl), 'k');
xlabel('\omega [rad/s]'); ylabel('magnitude [dB]'); title('(a)'); legend('exact FOPID', 'Oustaloup', 'VFOPID');
subplot(2, 3, 2); semilogx(w, ph(Cex), 'Color', g1, 'LineWidth', 3); hold on; semilogx(w, ph(Cou), '--', 'Color', g2); semilogx(w, ph(Cgl), 'k');
xlabel('\omega [rad/s]'); ylabel('phase [deg]'); title('(b)');
subplot(2, 3, 3); plot(t, yEx, 'Color', g1, 'LineWidth', 3); hold on; plot(t, out.y(:,3), '--', 'Color', g2); plot(t, out.y(:,1), 'k');
xlabel('t [s]'); ylabel('output y'); title('(c)');
subplot(2, 3, 4); semilogy(t, abs(out.y(:,3) - yEx) + 1e-9, '--', 'Color', g2); hold on; semilogy(t, abs(out.y(:,1) - yEx) + 1e-9, 'k');
xlabel('t [s]'); ylabel('|y - y_{exact}|'); title('(d)');
subplot(2, 3, 5); semilogy(1:9, M(:,6), 's', 'Color', g2); hold on; semilogy(1:9, M(:,5), 'ko', 'MarkerFaceColor', 'k');
xlabel('order pair'); ylabel('step error [%]'); title('(e)');
subplot(2, 3, 6); plot(t, out.y(:,1), ':', 'Color', g1); hold on; plot(t, out.y(:,4), '--', 'Color', g2); plot(t, out.y(:,2), 'k');
xlabel('t [s]'); ylabel('output y'); title('(f) L = 500');
end

function H = oustf(g, sv, wb, wh, N)
% Oustaloup approximation of s^g evaluated at the points sv
    k  = -N:N;
    wz = wb * (wh / wb).^((k + N + 0.5 * (1 - g)) / (2 * N + 1));
    wp = wb * (wh / wb).^((k + N + 0.5 * (1 + g)) / (2 * N + 1));
    H  = wh^g * ones(size(sv));
    for i = 1:numel(k), H = H .* (sv + wz(i)) ./ (sv + wp(i)); end
end

function f = invlap_dehoog(F, t)
% Inverse Laplace transform of F(s) at one time t > 0: Fourier series on the
% Bromwich line, accelerated by a continued fraction (de Hoog, Knight and
% Stokes, SIAM J. Sci. Stat. Comput. 3(3), 1982). Checked for this loop against
% 40-digit inversions: error below 1e-9.
    M = 40; T = 2 * t; g = -log(1e-10) / (2 * T);
    a = F(g + 1i * pi * (0:2*M).' / T); a(1) = a(1) / 2;
    e = zeros(2*M + 1, M + 1); q = zeros(2*M, M + 1);
    q(:, 2) = a(2:end) ./ a(1:end-1);
    for r = 1:M
        n = 2 * (M - r) + 1;
        e(1:n, r + 1) = q(2:n+1, r + 1) - q(1:n, r + 1) + e(2:n+1, r);
        if r < M
            q(1:n-1, r + 2) = q(2:n, r + 1) .* e(2:n, r + 1) ./ e(1:n-1, r + 1);
        end
    end
    d = zeros(2*M + 1, 1); d(1) = a(1); d(2:2:end) = -q(1, 2:end).'; d(3:2:end) = -e(1, 2:end).';
    z = exp(1i * pi * t / T);
    A0 = 0; A1 = d(1); B0 = 1; B1 = 1;
    for n = 2:2*M
        A2 = A1 + d(n) * z * A0; B2 = B1 + d(n) * z * B0;
        A0 = A1; A1 = A2; B0 = B1; B1 = B2;
    end
    hh = 0.5 * (1 + (d(2*M) - d(2*M + 1)) * z);
    R = -hh * (1 - sqrt(1 + d(2*M + 1) * z / hh^2));
    f = exp(g * t) / T * real((A1 + R * A0) / (B1 + R * B0));
end
