% FIG2_FROM_TOOLBOX  Data and plots of Fig. 2(a)-(c) from the VFOPID toolbox code.
%
%   Run in MATLAB with FOMCON's controllers/vfopid folder on the
%   path. It calls only toolbox functions: vfracpid, update (the control
%   law), vfo_gl_weights and vfopid_sim. It draws the three plots and writes
%   fig2a.csv, fig2b.csv and fig2c.csv, from which the paper figure is drawn.
%
%   (a) error samples of a real closed loop and the window of the last L
%       samples (the same window serves the integral and the derivative);
%   (b) weights of the integral, w(-lambda), for three values of lambda;
%   (c) integral term for a constant error e = 1 when lambda is changed
%       from 0.9 to 0.5 at 5 s (Kp = Kd = 0, so mu plays no role).

% ---------------------------------------------------------------- (a)
Ts = 0.5; L = 9; Tf = 14;                 % coarse sampling so that samples are visible
Ca  = vfracpid(2.4, 0.9, 0.9, 0.6, 0.8, Ts, 'Memory', L);
res = vfopid_sim(Ca, {1, [1 3 3 1]}, Tf, 'Ref', 1, 'Disturbance', @(t) 0.9*sin(1.3*t));
ta = res.t(:); ea = res.e(:);
k  = 23;                                  % current sample: window = samples k-L ... k
inwin = (1:numel(ta)).' >= k - L & (1:numel(ta)).' <= k;
T = [ta, ea, double(inwin)];
fid = fopen('fig2a.csv', 'w'); fprintf(fid, 't,e,in_window\n'); fprintf(fid, '%.4f,%.6f,%d\n', T.'); fclose(fid);

% ---------------------------------------------------------------- (b)
n = 40; lams = [1 0.7 0.4];
W = zeros(n + 1, numel(lams));
for i = 1:numel(lams), W(:, i) = vfo_gl_weights(-lams(i), n); end
T = [(0:n).', W];
fid = fopen('fig2b.csv', 'w'); fprintf(fid, 'j,lam1.0,lam0.7,lam0.4\n'); fprintf(fid, '%d,%.8f,%.8f,%.8f\n', T.'); fclose(fid);

% ---------------------------------------------------------------- (c)
h = 0.02; tc = (0:h:10).';
lamsw = @(t) 0.9 - 0.4*(t >= 5);          % order changed while running
Iterm = zeros(numel(tc), 3);
cases = {lamsw, 0.9, 0.5};
for c = 1:3
    C = vfracpid(0, 1, cases{c}, 0, 0.5, h);      % integral term only
    for i = 1:numel(tc)
        [C, u, terms] = update(C, 1, tc(i));      % constant error e = 1
        Iterm(i, c) = terms(2);
    end
end
T = [tc, Iterm];
fid = fopen('fig2c.csv', 'w'); fprintf(fid, 't,I_switched,I_lam0.9,I_lam0.5\n'); fprintf(fid, '%.2f,%.8f,%.8f,%.8f\n', T.'); fclose(fid);

% ---------------------------------------------------------------- plots
figure('Color', 'w');
subplot(1, 3, 1); hold on;
stem(ta(~inwin), ea(~inwin), 'filled', 'Color', [0.7 0.7 0.7]);
stem(ta(inwin),  ea(inwin),  'filled', 'Color', [0 0 0]);
xlabel('time [s]'); ylabel('error samples e'); title('(a) window of the last L samples'); box on;
subplot(1, 3, 2); hold on;
plot(0:n, W(:, 1), '-o', 'Color', [0.65 0.65 0.65], 'MarkerSize', 3);
plot(0:n, W(:, 2), '-o', 'Color', [0 0 0], 'MarkerSize', 3);
plot(0:n, W(:, 3), '-o', 'Color', [0.35 0.35 0.35], 'MarkerSize', 3);
legend('\lambda = 1', '\lambda = 0.7', '\lambda = 0.4'); xlabel('lag j [samples]'); ylabel('integral weight of e_{k-j}');
title('(b) weights w(-\lambda)'); box on;
subplot(1, 3, 3); hold on;
plot(tc, Iterm(:, 2), '--', 'Color', [0.65 0.65 0.65]); plot(tc, Iterm(:, 3), '--', 'Color', [0.65 0.65 0.65]);
plot(tc, Iterm(:, 1), 'k', 'LineWidth', 2);
xlabel('t [s]'); ylabel('integral term, e = 1'); title('(c) \lambda: 0.9 \rightarrow 0.5 at 5 s'); box on;
