function fig3_plot(D, O)
%FIG3_PLOT  Fig. 3(a)-(f) of the paper (validation with constant parameters), one file per subfigure.
%   It reads data/fig3ab.csv, fig3cdf.csv and fig3e.csv (written by fig3_from_toolbox.m, which runs the
%   toolbox) and writes Fig3a ... Fig3f as PNG (600 dpi at print size) and PDF into the subfolder out/.
%
%   Optional extra columns (written by fig3_simulink when FOMCON is on the path) add a third controller,
%   FOMCON's own FOPID block: fig3ab.csv columns 8-9, fig3cdf.csv columns 8-9, fig3e.csv column 7.
%   Same design as Figs. 5 and 6: greyscale, closed box, no grid lines, legend inside the box.
%     grey band = exact FOPID, dashed line / open squares = Oustaloup filter, black line / dots = VFOPID.
%   Six panels of equal size, 2 rows x 3 columns in one column (each 0.325\columnwidth).
%   Every panel is drawn K = 3 times larger than its print size and scaled back by LaTeX.
%   FIG3_PLOT(D, O) reads the CSV files from folder D and writes into folder O instead, e.g.
%   fig3_plot(<fig3>/data_simulink, <fig3>/out_simulink) for the Simulink results of fig3_simulink.
here = fileparts(mfilename('fullpath'));
if nargin < 1 || isempty(D), D = fullfile(here, 'data'); end
if nargin < 2 || isempty(O), O = fullfile(here, 'out'); end
fprintf('Fig. 3 from the data in %s\n', D);
if ~exist(O, 'dir'), mkdir(O); end
S.K = 3; S.ink = [17 17 17] / 255; S.axc = [122 122 122] / 255; S.mid = [90 90 90] / 255; S.light = [180 180 180] / 255; S.grey = [166 166 166] / 255;
CW = 3.35; W = 0.325 * CW; H = 1.12; K = S.K;
BAND = struct('name', 'exact FOPID', 'kind', 'band', 'col', S.light);
OL = 'Oustaloup'; S.dark = [45 45 45] / 255;
OUSQ = struct('name', OL, 'kind', 'linesq', 'col', S.mid);
FOTR = struct('name', 'FOMCON', 'kind', 'linetri', 'col', S.dark);   % FOMCON's FOPID block, when the data hold it
VDOT = struct('name', 'VFOPID', 'kind', 'dot', 'col', S.ink);

% (a) magnitude and (b) phase of the controller
A = dlmread(fullfile(D, 'fig3ab.csv'), ',', 1, 0); w = A(:, 1); i1 = 7:36:numel(w); i2 = 25:36:numel(w); i3 = 16:36:numel(w);
yl = {[-8 62], [-95 130]}; yt = {[0 20 40 60], [-90 -45 0 45 90]}; lab = {'magnitude [dB]', 'phase [deg]'}; loc = {'northeast', 'northwest'};
fa = size(A, 2) >= 9; LA = [BAND OUSQ VDOT]; if fa, LA = [BAND OUSQ FOTR VDOT]; yl{2} = [-95 160]; yt{2} = [-90 -45 0 45 90]; end   % room for four legend rows above the phase curves
for p = 1:2
    [f, ax, g] = new_fig(W, H, S); set(ax, 'XScale', 'log', 'XLim', [1e-3 30], 'YLim', yl{p});
    plot(ax, w, A(:, 1 + p), 'Color', S.light, 'LineWidth', 2.8 * K);
    plot(ax, w, A(:, 5 + p), '--', 'Color', S.mid, 'LineWidth', 0.8 * K);
    plot(ax, w(i2), A(i2, 5 + p), 's', 'Color', S.mid, 'MarkerFaceColor', 'w', 'MarkerSize', 2.6 * K, 'LineWidth', 0.7 * K);
    if fa
        plot(ax, w, A(:, 7 + p), '-.', 'Color', S.dark, 'LineWidth', 0.8 * K);
        plot(ax, w(i3), A(i3, 7 + p), '^', 'Color', S.dark, 'MarkerFaceColor', 'w', 'MarkerSize', 2.6 * K, 'LineWidth', 0.7 * K);
    end
    plot(ax, w(i1), A(i1, 3 + p), 'o', 'Color', S.ink, 'MarkerFaceColor', S.ink, 'MarkerSize', 2.1 * K);
    set(ax, 'XTick', [1e-3 1e-1 10], 'YTick', yt{p}, 'YTickLabel', ticklab(yt{p}, '%d'), 'XMinorTick', 'off');
    xlabel(ax, '{\it\omega} [rad/s]', 'FontSize', 6 * K, 'Color', S.ink); ylabel(ax, lab{p}, 'FontSize', 6 * K, 'Color', S.ink);
    inside_legend(ax, g, S, loc{p}, LA); save_fig(f, O, ['Fig3' char(96 + p)]);
end

% (c) closed-loop output, (d) distance from the exact output, (f) short window
C = dlmread(fullfile(D, 'fig3cdf.csv'), ',', 1, 0); t = C(:, 1); yg = C(:, 3); ygm = C(:, 4); yo = C(:, 5); yom = C(:, 6); yx = C(:, 7);
i1 = 81:480:numel(t); i2 = 321:480:numel(t); i3 = 201:480:numel(t);
fc = size(C, 2) >= 9; if fc, yf = C(:, 8); yfm = C(:, 9); end
LC = [BAND OUSQ VDOT]; if fc, LC = [BAND OUSQ FOTR VDOT]; end
[f, ax, g] = new_fig(W, H, S); set(ax, 'XLim', [0 60], 'YLim', [0 1.12]);
plot(ax, t, yx, 'Color', S.light, 'LineWidth', 2.8 * K); plot(ax, t, yo, '--', 'Color', S.mid, 'LineWidth', 0.8 * K);
plot(ax, t(i2), yo(i2), 's', 'Color', S.mid, 'MarkerFaceColor', 'w', 'MarkerSize', 2.6 * K, 'LineWidth', 0.7 * K);
if fc
    plot(ax, t, yf, '-.', 'Color', S.dark, 'LineWidth', 0.8 * K);
    plot(ax, t(i3), yf(i3), '^', 'Color', S.dark, 'MarkerFaceColor', 'w', 'MarkerSize', 2.6 * K, 'LineWidth', 0.7 * K);
end
plot(ax, t(i1), yg(i1), 'o', 'Color', S.ink, 'MarkerFaceColor', S.ink, 'MarkerSize', 2.1 * K);
set(ax, 'XTick', 0:20:60, 'YTick', [0 0.5 1], 'YTickLabel', {'0.0', '0.5', '1.0'});
xlabel(ax, '{\itt} [s]', 'FontSize', 6 * K, 'Color', S.ink); ylabel(ax, 'output {\ity}', 'FontSize', 6 * K, 'Color', S.ink);
inside_legend(ax, g, S, 'southeast', LC); save_fig(f, O, 'Fig3c');

[f, ax, g] = new_fig(W, H, S); set(ax, 'YScale', 'log', 'XLim', [0 60], 'YLim', [1e-6 1]); k = t > 0.2;
plot(ax, t(k), max(abs(yo(k) - yx(k)), 1e-7), '--', 'Color', S.mid, 'LineWidth', 1.0 * K);
if fc, plot(ax, t(k), max(abs(yf(k) - yx(k)), 1e-7), '-.', 'Color', S.dark, 'LineWidth', 1.0 * K); end
plot(ax, t(k), max(abs(yg(k) - yx(k)), 1e-7), 'Color', S.ink, 'LineWidth', 1.0 * K);
set(ax, 'XTick', 0:20:60, 'YTick', [1e-6 1e-4 1e-2], 'YMinorTick', 'off');
xlabel(ax, '{\itt} [s]', 'FontSize', 6 * K, 'Color', S.ink); ylabel(ax, '|{\ity} - {\ity}_{exact}|', 'FontSize', 6 * K, 'Color', S.ink);
LD = [struct('name', OL, 'kind', 'dash', 'col', S.mid), struct('name', 'VFOPID', 'kind', 'solid', 'col', S.ink)];
if fc, LD = [LD(1), struct('name', 'FOMCON', 'kind', 'dashdot', 'col', S.dark), LD(2)]; end
inside_legend(ax, g, S, 'northeast', LD);
save_fig(f, O, 'Fig3d');

% (e) step error of the controller for nine order pairs
G = dlmread(fullfile(D, 'fig3e.csv'), ',', 1, 0);
[f, ax, g] = new_fig(W, H, S); set(ax, 'YScale', 'log', 'XLim', [-0.6 8.6], 'YLim', [0.0008 6]);
plot(ax, 0:8, G(:, 6), 's', 'Color', S.mid, 'MarkerFaceColor', 'w', 'MarkerSize', 2.5 * K, 'LineWidth', 0.7 * K);
fe = size(G, 2) >= 7;
if fe, plot(ax, 0:8, G(:, 7), '^', 'Color', S.dark, 'MarkerFaceColor', 'w', 'MarkerSize', 2.6 * K, 'LineWidth', 0.7 * K); end
plot(ax, 0:8, G(:, 5), 'o', 'Color', S.ink, 'MarkerFaceColor', S.ink, 'MarkerSize', 2.5 * K);
set(ax, 'XTick', 0:8, 'XTickLabel', {}, 'YTick', [1e-2 1e-1 1], 'YTickLabel', {'0.01', '0.1', '1'}, 'YMinorTick', 'off');
ylabel(ax, 'step error [%]', 'FontSize', 6 * K, 'Color', S.ink);
y1 = fy(ax, -0.075); y2 = fy(ax, -0.165);                 % two rows under the axis: lambda, mu
for i = 1:9
    text(i - 1, y1, strrep(sprintf('%g', G(i, 1)), '0.', '.'), 'Parent', ax, 'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', 'FontName', 'Times', 'FontSize', 4.4 * K, 'Color', S.ink);
    text(i - 1, y2, strrep(sprintf('%g', G(i, 2)), '0.', '.'), 'Parent', ax, 'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', 'FontName', 'Times', 'FontSize', 4.4 * K, 'Color', S.ink);
end
text(-1.4, y1, '{\it\lambda}', 'Parent', ax, 'HorizontalAlignment', 'right', 'VerticalAlignment', 'middle', 'FontName', 'Times', 'FontSize', 4.8 * K, 'Color', S.ink);
text(-1.4, y2, '{\it\mu}', 'Parent', ax, 'HorizontalAlignment', 'right', 'VerticalAlignment', 'middle', 'FontName', 'Times', 'FontSize', 4.8 * K, 'Color', S.ink);
LE = [struct('name', OL, 'kind', 'sq', 'col', S.mid), struct('name', 'VFOPID', 'kind', 'dot', 'col', S.ink)];
if fe, LE = [LE(1), struct('name', 'FOMCON', 'kind', 'tri', 'col', S.dark), LE(2)]; end
inside_legend(ax, g, S, 'southeast', LE);
save_fig(f, O, 'Fig3e');

% (f) short window L = 500 against the full window and the Oustaloup filter with the matched lower band edge
[f, ax, g] = new_fig(W, H, S); set(ax, 'XLim', [0 60], 'YLim', [0 1.12]);
if fc, set(ax, 'YLim', [-0.62 1.12]); end                 % room for four legend rows below the curves
plot(ax, t, yg, ':', 'Color', S.grey, 'LineWidth', 1.2 * K); plot(ax, t, yom, '--', 'Color', S.mid, 'LineWidth', 1.0 * K); if fc, plot(ax, t, yfm, '-.', 'Color', S.dark, 'LineWidth', 1.0 * K); end
plot(ax, t, ygm, 'Color', S.ink, 'LineWidth', 1.0 * K);
set(ax, 'XTick', 0:20:60, 'YTick', [0 0.5 1], 'YTickLabel', {'0.0', '0.5', '1.0'});
xlabel(ax, '{\itt} [s]', 'FontSize', 6 * K, 'Color', S.ink); ylabel(ax, 'output {\ity}', 'FontSize', 6 * K, 'Color', S.ink);
LF = [struct('name', 'VFOPID, {\itL} = \infty', 'kind', 'dotted', 'col', S.grey), ...
    struct('name', OL, 'kind', 'dash', 'col', S.mid), struct('name', 'VFOPID, {\itL} = 500', 'kind', 'solid', 'col', S.ink)];
if fc, LF = [LF(1:2), struct('name', 'FOMCON', 'kind', 'dashdot', 'col', S.dark), LF(3)]; end
inside_legend(ax, g, S, 'southeast', LF);
save_fig(f, O, 'Fig3f');
fprintf('Fig. 3(a)-(f) written to %s\n', O);
end

% =====================================================================================================
function [f, ax, g] = new_fig(w, h, S)
% figure of w x h inches (print size) drawn K times larger; axes box with fixed margins in inches
K = S.K; ml = 0.31; mb = 0.25; g.aw = w - ml - 0.04; g.ah = h - mb - 0.05;
f = figure('Units', 'inches', 'Position', [0.5 0.5 w * K h * K], 'Color', 'w', 'PaperUnits', 'inches', 'PaperSize', [w h] * K, 'PaperPosition', [0 0 w h] * K, 'InvertHardcopy', 'off');
ax = axes('Parent', f, 'Units', 'normalized', 'Position', [ml / w, mb / h, g.aw / w, g.ah / h]);
hold(ax, 'on'); box(ax, 'off');                         % the box is closed in save_fig, without tick marks on the top and right sides
set(ax, 'FontName', 'Times', 'FontSize', 5.3 * K, 'LineWidth', 0.5 * K, 'XGrid', 'off', 'YGrid', 'off', 'XMinorGrid', 'off', 'YMinorGrid', 'off', 'TickDir', 'out', ...
    'TickLength', [2 / 72 / max(g.aw, g.ah), 0.01], 'XColor', S.axc, 'YColor', S.axc, 'Layer', 'top', 'Color', 'w');
try, set(get(ax, 'XAxis'), 'TickLabelColor', S.ink); set(get(ax, 'YAxis'), 'TickLabelColor', S.ink); catch, end   % dark numbers on a grey box (newer MATLAB only)
end

function lab = ticklab(v, fmt)
% tick labels with a typographic minus sign in MATLAB
m = '-'; if ~exist('OCTAVE_VERSION', 'builtin'), m = char(8722); end
lab = cell(size(v)); for i = 1:numel(v), lab{i} = strrep(sprintf(fmt, v(i)), '-', m); end
end

function x = fx(ax, p)
% data value at the fraction p of the x axis (linear or logarithmic)
xl = get(ax, 'XLim');
if strcmp(get(ax, 'XScale'), 'log'), x = 10 .^ (log10(xl(1)) + p * diff(log10(xl))); else, x = xl(1) + p * diff(xl); end
end

function y = fy(ax, p)
yl = get(ax, 'YLim');
if strcmp(get(ax, 'YScale'), 'log'), y = 10 .^ (log10(yl(1)) + p * diff(log10(yl))); else, y = yl(1) + p * diff(yl); end
end

function inside_legend(ax, g, S, loc, items)
% Legend inside the box, drawn with plain lines, markers and text on a white background, so that it looks
% the same in every MATLAB release. items(i).kind = band, linesq, dash, solid, dotted, dot or sq.
K = S.K; fs = 4.6; hl = 1.6 * fs; pad = 0.25 * fs; tp = 0.35 * fs; rh = 1.25 * fs; n = numel(items); nc = 0;
for i = 1:n                                    % text width in units of fs: capitals and digits wider than lower case
    tx = regexprep(regexprep(items(i).name, '\\omega|\\infty', 'w'), '\\it|[{}_]', '');
    nc = max(nc, sum(0.72 * isstrprop(tx, 'upper')) + sum(0.5 * isstrprop(tx, 'digit')) + sum(0.44 * ~(isstrprop(tx, 'upper') | isstrprop(tx, 'digit'))));
end
aw = g.aw * 72; ah = g.ah * 72; Wl = hl + tp + fs * nc + 2 * pad; Hl = n * rh + 2 * pad; m = 0.25 * fs;
if any(strcmp(loc, {'northeast', 'southeast'})), x0 = max(aw - m - Wl, m); else, x0 = m; end
if any(strcmp(loc, {'northeast', 'northwest'})), y1 = ah - m; else, y1 = m + Hl; end
X = @(p) fx(ax, p / aw); Y = @(p) fy(ax, p / ah);
patch([X(x0) X(x0 + Wl) X(x0 + Wl) X(x0)], [Y(y1 - Hl) Y(y1 - Hl) Y(y1) Y(y1)], [1 1 1], 'EdgeColor', 'none', 'Parent', ax);
for i = 1:n
    xa = x0 + pad; yc = y1 - pad - (i - 0.5) * rh; c = items(i).col; xs = [X(xa) X(xa + hl)]; ys = [Y(yc) Y(yc)]; xm = X(xa + hl / 2);
    switch items(i).kind
        case 'band',   plot(ax, xs, ys, 'Color', c, 'LineWidth', 2.8 * K);
        case 'linesq', plot(ax, xs, ys, '--', 'Color', c, 'LineWidth', 0.8 * K); plot(ax, xm, ys(1), 's', 'Color', c, 'MarkerFaceColor', 'w', 'MarkerSize', 2.6 * K, 'LineWidth', 0.7 * K);
        case 'dash',   plot(ax, xs, ys, '--', 'Color', c, 'LineWidth', 1.0 * K);
        case 'solid',  plot(ax, xs, ys, '-', 'Color', c, 'LineWidth', 1.0 * K);
        case 'dotted', plot(ax, xs, ys, ':', 'Color', c, 'LineWidth', 1.2 * K);
        case 'dot',    plot(ax, xm, ys(1), 'o', 'Color', c, 'MarkerFaceColor', c, 'MarkerSize', 2.3 * K);
        case 'sq',     plot(ax, xm, ys(1), 's', 'Color', c, 'MarkerFaceColor', 'w', 'MarkerSize', 2.5 * K, 'LineWidth', 0.7 * K);
        case 'linetri', plot(ax, xs, ys, '-.', 'Color', c, 'LineWidth', 0.8 * K); plot(ax, xm, ys(1), '^', 'Color', c, 'MarkerFaceColor', 'w', 'MarkerSize', 2.6 * K, 'LineWidth', 0.7 * K);
        case 'dashdot', plot(ax, xs, ys, '-.', 'Color', c, 'LineWidth', 1.0 * K);
        case 'tri',    plot(ax, xm, ys(1), '^', 'Color', c, 'MarkerFaceColor', 'w', 'MarkerSize', 2.6 * K, 'LineWidth', 0.7 * K);
    end
    text(X(xa + hl + tp), Y(yc), items(i).name, 'Parent', ax, 'FontSize', fs * K, 'FontName', 'Times', 'Color', S.ink, 'VerticalAlignment', 'middle');
end
end

function save_fig(f, O, name)
% closes the box of every axes, then writes the files; K = 3 times the print size at 200 dpi = 600 dpi at print size
A = findobj(f, 'Type', 'axes');
for i = 1:numel(A)
    xl = get(A(i), 'XLim'); yl = get(A(i), 'YLim');
    plot(A(i), [xl(1) xl(2) xl(2)], [yl(2) yl(2) yl(1)], 'Color', get(A(i), 'XColor'), 'LineWidth', get(A(i), 'LineWidth'), 'Clipping', 'off');
    set(A(i), 'XLim', xl, 'YLim', yl);
end
print(f, fullfile(O, [name '.png']), '-dpng', '-r200'); print(f, fullfile(O, [name '.pdf']), '-dpdf'); close(f);
end
