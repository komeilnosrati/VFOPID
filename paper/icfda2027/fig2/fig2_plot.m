function fig2_plot()
%FIG2_PLOT  Fig. 2(a)-(c) of the paper (mechanism of the VFOPID) from data/fig2a.csv, fig2b.csv, fig2c.csv.
%   The data are written by fig2_from_toolbox.m, which calls the toolbox (vfracpid, update,
%   vfo_gl_weights, vfopid_sim). Fig. 2(d) is a flowchart and is in the folder diagrams/.
here = fileparts(mfilename('fullpath')); D = fullfile(here, 'data'); O = fullfile(here, 'out');
addpath(fullfile(here, '..', 'common'));
INK = [.07 .07 .07]; MID = [.35 .35 .35]; GREY = [.65 .65 .65]; W = 4.17; H = 4.32; POS = [0.215 0.16 0.775 0.825];
T = @(varargin) text(varargin{:}, 'FontName', 'Times', 'FontSize', 15);

% (a) sliding window: error samples of a real closed loop, the window of the last L = 9 samples at one instant
A = dlmread(fullfile(D, 'fig2a.csv'), ',', 1, 0); A = A(1:28, :); t = A(:, 1); e = 0.85 * A(:, 2) / max(abs(A(:, 2))); in = A(:, 3) == 1;
h = t(2) - t(1); tk = max(t(in)); t1 = min(t(in));
[f, ax] = pf_axes(W, H, POS); set(ax, 'YGrid', 'off');
for sh = [6 3] * h                                                      % earlier positions of the window (dashed)
    rectangle(ax, 'Position', [t1 - sh - h / 2, -0.95, tk - t1 + h, 1.9], 'EdgeColor', GREY, 'LineStyle', '--', 'LineWidth', 2);
end
rectangle(ax, 'Position', [t1 - h / 2, -0.95, tk - t1 + h, 1.9], 'FaceColor', [.9 .9 .9], 'EdgeColor', INK, 'LineWidth', 3.5);
plot(ax, [t(1) - h, t(end) + h], [0 0], 'Color', [.55 .55 .55], 'LineWidth', 1.5);
for i = 1:numel(t)
    if in(i), c = INK; lw = 3.3; elseif t(i) > tk, c = [.85 .85 .85]; lw = 2.4; else, c = [.77 .77 .77]; lw = 2.4; end
    fc = c; if t(i) > tk, fc = [1 1 1]; end
    plot(ax, [t(i) t(i)], [0 e(i)], 'Color', c, 'LineWidth', lw); plot(ax, t(i), e(i), 'o', 'Color', c, 'MarkerFaceColor', fc, 'MarkerSize', 7);
end
xa = [t1 - 6 * h, tk + 2.5 * h]; plot(ax, xa, [1.2 1.2], 'Color', INK, 'LineWidth', 3); plot(ax, xa(2), 1.2, '>', 'Color', INK, 'MarkerFaceColor', INK, 'MarkerSize', 8);
T((t1 + tk) / 2 - 1.5 * h, 1.42, 'slides with time', 'HorizontalAlignment', 'center');
plot(ax, [t1 - h / 2, tk + h / 2], -[1.13 1.13], 'Color', INK, 'LineWidth', 2); plot(ax, t1 - h / 2, -1.13, '<', 'Color', INK, 'MarkerFaceColor', INK, 'MarkerSize', 6); plot(ax, tk + h / 2, -1.13, '>', 'Color', INK, 'MarkerFaceColor', INK, 'MarkerSize', 6);
T((t1 + tk) / 2, -1.32, 'last L samples', 'HorizontalAlignment', 'center'); T(t(1) - 0.5 * h, -1.32, 'dropped', 'Color', [.45 .45 .45]);
T(tk + 0.8 * h, 0.72, 'e_k', 'FontAngle', 'italic');
set(ax, 'XLim', [t(1) - h, t(end) + h], 'YLim', [-1.55 1.68], 'XTick', [], 'YTick', 0); xlabel(ax, 'time'); ylabel(ax, 'error samples e');
pf_save(f, O, 'Fig2a');

% (b) weights of the integral for three orders
B = dlmread(fullfile(D, 'fig2b.csv'), ',', 1, 0); cols = {GREY, INK, MID}; lam = [1 0.7 0.4];
[f, ax] = pf_axes(W, H, POS);
for i = 1:3
    plot(ax, B(:, 1), B(:, 1 + i), '-o', 'Color', cols{i}, 'MarkerFaceColor', cols{i}, 'MarkerSize', 4, 'LineWidth', 3.5);
    T(39.5, B(end, 1 + i) + 0.085, sprintf('\\lambda = %g', lam(i)), 'HorizontalAlignment', 'right', 'Color', min(cols{i}, .45));
end
set(ax, 'XLim', [-1.5 41.5], 'YLim', [0 1.2], 'XTick', [0 40], 'YTick', [0 0.5 1]); xlabel(ax, 'lag j [samples]'); ylabel(ax, 'integral weight of e_{k-j}');
pf_save(f, O, 'Fig2b');

% (c) the order of the integral is changed from 0.9 to 0.5 at 5 s while running (constant error e = 1)
C = dlmread(fullfile(D, 'fig2c.csv'), ',', 1, 0); t = C(:, 1);
[f, ax] = pf_axes(W, H, POS);
plot(ax, t, C(:, 3), '--', 'Color', GREY, 'LineWidth', 3); plot(ax, t, C(:, 4), '--', 'Color', GREY, 'LineWidth', 3);
plot(ax, [5 5], [0 9], 'Color', INK, 'LineWidth', 2); plot(ax, t, C(:, 2), 'Color', INK, 'LineWidth', 6);
T(9.9, C(end, 3) - 0.45, '\lambda = 0.9', 'HorizontalAlignment', 'right', 'Color', MID); T(9.9, C(end, 4) + 0.55, '\lambda = 0.5', 'HorizontalAlignment', 'right', 'Color', MID);
T(4.75, 8.2, {'\lambda:', '0.9 \rightarrow 0.5'}, 'HorizontalAlignment', 'right');
set(ax, 'XLim', [0 10], 'YLim', [0 9], 'XTick', [0 5 10]); xlabel(ax, 't [s]'); ylabel(ax, 'integral term, e = 1');
pf_save(f, O, 'Fig2c');
fprintf('Fig. 2(a)-(c) written to %s\n', O);
end
