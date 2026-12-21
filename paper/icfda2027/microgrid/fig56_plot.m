function fig56_plot(D, O)
% FIG56_PLOT  Draws Figs. 5 and 6 of the paper (microgrid case study), one file per subfigure.
%   It reads the simulation results in the subfolder data/ (written by simulink/mg_simulink_run.m; microgrid/data holds the paper values) and writes
%   Fig5a ... Fig5e and Fig6a ... Fig6e as PNG (600 dpi at print size) and PDF into the subfolder out/.
%   The PNG names are the ones used by \includegraphics in the paper.
%
%   Design (the same in every panel):
%     - greyscale: black thick = tuned VFOPID, greys = the three comparisons, dashed = integer-order PID
%     - closed box, no grid lines, legend inside the box
%     - dotted lines = +-0.05 p.u., named inside the panel; thin vertical line = instant of the event
%     - light fill = area between zero and the tuned VFOPID
%   Every panel is drawn K = 3 times larger than its print size (fonts and lines too), so that the
%   screen figure is readable; LaTeX scales it back with width=0.49\columnwidth or 0.325\columnwidth.
%   Base MATLAB only (no toolbox is needed for plotting).
%   FIG56_PLOT(D) reads the results from folder D instead, e.g. the Simulink results in
%   ../simulink/data written by mg_simulink_run; FIG56_PLOT(D, O) also writes into folder O.
here = fileparts(mfilename('fullpath'));
if nargin < 1 || isempty(D), D = fullfile(here, 'data'); end
if nargin < 2 || isempty(O), O = fullfile(here, 'out'); end
fprintf('Figs. 5 and 6 from the results in %s\n', D);
if ~exist(O, 'dir'), mkdir(O); end
S.col  = {[180 180 180] / 255, [154 154 154] / 255, [90 90 90] / 255, [17 17 17] / 255};   % PID fixed, FOPID fixed, PID tuned, VFOPID tuned
S.ls   = {'--', '-', '--', '-'}; S.lw = [0.9 1.1 0.9 1.7];
S.mk   = {'o', 'o', 's', 's'};
S.name = {'PID, fixed', 'FOPID, fixed', 'PID, tuned', 'VFOPID, tuned'};
S.minus = '-'; if ~exist('OCTAVE_VERSION', 'builtin'), S.minus = char(8722); end   % typographic minus sign (MATLAB)
S.K    = 3;                                    % drawing scale
S.ink  = [17 17 17] / 255; S.axc = [122 122 122] / 255; S.note = [90 90 90] / 255;
CW = 3.35;                                     % column width of the paper [in]
W2 = 0.49 * CW;  H2 = 1.15;                    % panels (a), (b) of Fig. 6 and (a)-(d) of Fig. 5 [in]
W3 = 0.325 * CW; H3 = 1.12;                    % panels (c), (d), (e) of Fig. 6 [in]

T1 = dlmread(fullfile(D, 'table1_window_iae.csv'));      % 4 controllers x (7 scenarios + 4 outage runs)
R1 = round(T1 * 100) / 100;                               % two decimals, as printed in Table 1

% ---------------- Fig. 5 (a)-(d): four events, with the change of the window IAE against the fixed FOPID
sc = [1 4 5 7]; t0 = [300 300 300 300];          % (b): low-inertia scenario at 300 s, when the inertia halves
ytk = {-0.12:0.06:0.12, -0.12:0.06:0.12, -0.6:0.15:0.15, -0.6:0.2:0.2}; yfm = {'%.2f', '%.2f', '%.2f', '%.1f'};
for j = 1:4
    m = dlmread(fullfile(D, sprintf('mg_s%d.csv', sc(j))), ',', 1, 0);
    if j <= 2, yl = [-0.105 0.098]; bpos = [0.97 0.105]; band = {13.7, 0.046, 'top'};
    else,      yl = [NaN 0.14];     bpos = [0.97 0.19];  band = {13.7, 0.058, 'bottom'}; end
    [f, ax, g] = event_panel(m(:, 1), m(:, 2:5), t0(j), 14, yl, [0 5 10], ytk{j}, yfm{j}, S, W2, H2);
    ch = round(100 * (R1(4, sc(j)) / R1(2, sc(j)) - 1));
    atext(ax, g, bpos(1), bpos(2), sprintf('%s%d %%', S.minus(1:double(ch < 0)), abs(ch)), 8.2, S.ink, 'right', 'bottom', S, 'bold');
    atext(ax, g, bpos(1), bpos(2) - 0.012, 'IAE vs. fixed FOPID', 4.7, S.note, 'right', 'top', S, 'normal');
    band_label(ax, band, S);
    if j == 1, inside_legend(ax, g, S, 'north', 2, 'line', 4.9); end
    save_fig(f, O, ['Fig5' char(96 + j)]);
end

% ---------------- Fig. 5 (e): window IAE of the seven scenarios (numbers of Table 1); hatched = integer-order PID
scn = {'Base', 'Profile A', 'Profile B', 'Low inertia', 'Load step', 'Volatile', 'Small storage'}; HB = 0.74;
[f, ax, g] = new_fig(CW, HB, [0.37 0.14 CW - 0.37 - 0.04 HB - 0.14 - 0.05], S, 5.6); wd = 0.18;
set(ax, 'XLim', [-0.55 6.55], 'YLim', [0 10.5]);
for i = 1:4
    for j = 1:7, bar_box(ax, j - 1 + (i - 2.5) * (wd + 0.02), wd, R1(i, j), S.col{i}, mod(i, 2) == 1, g, S); end
end
set(ax, 'XTick', 0:6, 'XTickLabel', scn, 'YTick', [0 5 10], 'TickLength', [0 0]);
ylabel(ax, 'window IAE', 'FontSize', 5.6 * S.K, 'Color', S.ink);
relabel_x(ax, scn, 4.9, S);
inside_legend(ax, g, S, 'northwest', 2, 'patch', 4.9);
save_fig(f, O, 'Fig5e');

% ---------------- Fig. 6: renewable outage at 400-500 s, 50 % inertia
d = dlmread(fullfile(D, 'mg_outage50.csv'), ',', 1, 0); t = d(:, 1); Y = d(:, 2:5);
% (a) renewables lost
[f, ax, g] = event_panel(t, Y, 400, 20, [-0.36 0.12], [0 10 20], -0.45:0.15:0.15, '%.2f', S, W2, H2);
band_label(ax, {19.6, 0.058, 'bottom'}, S); inside_legend(ax, g, S, 'south', 2, 'line', 4.9); save_fig(f, O, 'Fig6a');
% (b) renewables back: the largest deviation after the reconnection is written next to each pair of curves
[f, ax, g] = event_panel(t, Y, 500, 20, [-0.07 0.29], [0 10 20], -0.1:0.1:0.3, '%.1f', S, W2, H2); kb = t >= 500 & t <= 520;
text(6.4, 0.243, sprintf('PIDs: peak %.2f', max(max(Y(kb, [1 3])))), 'Parent', ax, 'FontSize', 5.2 * S.K, 'Color', S.note, 'FontName', 'Times', 'VerticalAlignment', 'middle');
text(8.6, 0.160, 'FOPID, VFOPID:', 'Parent', ax, 'FontSize', 5.2 * S.K, 'Color', S.ink, 'FontName', 'Times', 'VerticalAlignment', 'middle');
text(8.6, 0.130, sprintf('peak %.2f', max(max(Y(kb, [2 4])))), 'Parent', ax, 'FontSize', 5.2 * S.K, 'Color', S.ink, 'FontName', 'Times', 'VerticalAlignment', 'middle');
band_label(ax, {19.6, 0.056, 'bottom'}, S); save_fig(f, O, 'Fig6b');

% (c) window IAE of the outage against inertia (200, 100, 50, 25 %)
M = T1(:, 8:11).';
[f, ax, g] = new_fig(W3, H3, [0.25 0.25 W3 - 0.25 - 0.04 H3 - 0.25 - 0.05], S, 5.3);
set(ax, 'XLim', [-0.3 3.3], 'YLim', [1.8 10.4]);
for i = 1:4
    fc = S.col{i}; if mod(i, 2) == 1, fc = [1 1 1]; end
    plot(ax, 0:3, M(:, i), 'LineStyle', S.ls{i}, 'Color', S.col{i}, 'LineWidth', S.lw(i) * S.K, 'Marker', S.mk{i}, 'MarkerSize', 2.8 * S.K, 'MarkerFaceColor', fc, 'MarkerEdgeColor', S.col{i});
end
set(ax, 'XTick', 0:3, 'XTickLabel', {'200', '100', '50', '25'}, 'YTick', [2 4 6]);
xlabel(ax, 'inertia [%]', 'FontSize', 6 * S.K, 'Color', S.ink); ylabel(ax, 'window IAE', 'FontSize', 6 * S.K, 'Color', S.ink);
inside_legend(ax, g, S, 'north', 1, 'marker', 4.6); save_fig(f, O, 'Fig6c');

% (d) gains and (e) orders set by the tuner: 5 s moving average; K_p is not averaged (it leaves its bound only for about 1 s)
k = t >= 360 & t <= 620; nw = round(5 / (t(2) - t(1)));
strip_panel(t(k), {d(k, 6), pick(mavg(d(:, 7), nw), k), pick(mavg(d(:, 8), nw), k)}, {'{\itK_p}', '{\itK_i}', '{\itK_d}'}, {[5 11], [0 0.85], [0.9 2.2]}, {[6 10], [0 0.5], [1 2]}, {'%d', '%.1f', '%d'}, W3, H3, S, O, 'Fig6d');
strip_panel(t(k), {pick(mavg(d(:, 9), nw), k), pick(mavg(d(:, 10), nw), k)}, {'{\it\lambda}', '{\it\mu}'}, {[0.35 1.1], [0 0.95]}, {[0.5 1], [0 0.5]}, {'%.1f', '%.1f'}, W3, H3, S, O, 'Fig6e');
fprintf('Figures written to %s\n', O);
end

% =====================================================================================================
function v = pick(v, k), v = v(k); end

function y = mavg(v, n)
% centred moving average over n samples with zero padding at the two ends (same as numpy.convolve(v, ones(n)/n, 'same'))
y = conv(v(:), ones(n, 1) / n, 'same');
end

function [f, ax, g] = new_fig(w, h, pos, S, tickfs)
% figure of w x h inches (print size) drawn K times larger; pos = axes box [left bottom width height] in inches
K = S.K;
f = figure('Units', 'inches', 'Position', [0.5 0.5 w * K h * K], 'Color', 'w', 'PaperUnits', 'inches', 'PaperSize', [w h] * K, 'PaperPosition', [0 0 w h] * K, 'InvertHardcopy', 'off');
ax = axes('Parent', f, 'Units', 'normalized', 'Position', [pos(1) / w, pos(2) / h, pos(3) / w, pos(4) / h]);
g.aw = pos(3); g.ah = pos(4);                     % axes box in inches at print size
style_axes(ax, g, S, tickfs);
end

function style_axes(ax, g, S, tickfs)
hold(ax, 'on'); box(ax, 'off');                 % the box is closed in save_fig, without tick marks on the top and right sides
set(ax, 'FontName', 'Times', 'FontSize', tickfs * S.K, 'LineWidth', 0.5 * S.K, 'XGrid', 'off', 'YGrid', 'off', 'TickDir', 'out', ...
    'TickLength', [2 / 72 / max(g.aw, g.ah), 0.01], 'XColor', S.axc, 'YColor', S.axc, 'Layer', 'top', 'Color', 'w');
try, set(get(ax, 'XAxis'), 'TickLabelColor', S.ink); set(get(ax, 'YAxis'), 'TickLabelColor', S.ink); catch, end   % dark numbers on a grey box (newer MATLAB only)
end

function [f, ax, g] = event_panel(t, Y, t0, t1, yl, xt, yt, yfmt, S, w, h)
% frequency deviation of the four controllers around an event at t0
k = t >= t0 - 2 & t <= t0 + t1; x = t(k) - t0; Y = Y(k, :);
[f, ax, g] = new_fig(w, h, [0.37 0.25 w - 0.37 - 0.04 h - 0.25 - 0.05], S, 5.6);
if isnan(yl(1)), lo = min(min(Y(:)), -0.05); hi = max(max(Y(:)), 0.05); yl(1) = min(lo - 0.05 * (hi - lo), -0.062); end
set(ax, 'XLim', [-2 t1], 'YLim', yl);
fill([x; x(end); x(1)], [Y(:, 4); 0; 0], [224 224 224] / 255, 'EdgeColor', 'none', 'Parent', ax);     % area between zero and the tuned VFOPID
plot(ax, [0 0], yl, 'Color', [201 201 201] / 255, 'LineWidth', 0.5 * S.K);                               % instant of the event
plot(ax, [-2 t1], [0.05 0.05], ':', 'Color', [138 138 138] / 255, 'LineWidth', 0.5 * S.K);
plot(ax, [-2 t1], -[0.05 0.05], ':', 'Color', [138 138 138] / 255, 'LineWidth', 0.5 * S.K);
for i = 1:4, plot(ax, x, Y(:, i), 'LineStyle', S.ls{i}, 'Color', S.col{i}, 'LineWidth', S.lw(i) * S.K); end
yt(abs(yt) < 1e-9) = 0; yt = yt(yt >= yl(1) - 1e-9 & yt <= yl(2) + 1e-9); lab = cell(size(yt));
for i = 1:numel(yt), lab{i} = strrep(sprintf(yfmt, yt(i) + 0), '-', S.minus); end
set(ax, 'XTick', xt, 'YTick', yt, 'YTickLabel', lab);
xlabel(ax, 'time after the event [s]', 'FontSize', 6.4 * S.K, 'Color', S.ink);
ylabel(ax, '\Delta{\itf} [p.u.]', 'FontSize', 6.4 * S.K, 'Color', S.ink);
end

function band_label(ax, band, S)
% names the two dotted lines
text(band{1}, band{2}, '\pm0.05', 'Parent', ax, 'FontSize', 5.0 * S.K, 'Color', S.note, 'FontName', 'Times', 'HorizontalAlignment', 'right', 'VerticalAlignment', band{3});
end

function h = atext(ax, g, fx, fy, str, fs, col, ha, va, S, wt) %#ok<INUSL>
% text at a position given as a fraction of the axes box
xl = get(ax, 'XLim'); yl = get(ax, 'YLim');
h = text(xl(1) + fx * diff(xl), yl(1) + fy * diff(yl), str, 'Parent', ax, 'FontSize', fs * S.K, 'Color', col, 'FontName', 'Times', 'HorizontalAlignment', ha, 'VerticalAlignment', va, 'FontWeight', wt);
end

function inside_legend(ax, g, S, loc, ncol, kind, fs)
% Legend of the four controllers inside the box, drawn with plain lines and text on a white background,
% so that it looks the same in every MATLAB release. kind = 'line', 'marker' or 'patch'.
xl = get(ax, 'XLim'); yl = get(ax, 'YLim'); ux = diff(xl) / g.aw / 72; uy = diff(yl) / g.ah / 72;     % data units per point (print size)
nr = ceil(4 / ncol); hl = 1.9 * fs; if strcmp(kind, 'marker'), hl = 2.2 * fs; elseif strcmp(kind, 'patch'), hl = 1.3 * fs; end
pad = 0.25 * fs; tp = 0.4 * fs; cs = 0.9 * fs; rh = 1.22 * fs; cwid = zeros(1, ncol);
for c = 1:ncol
    id = (c - 1) * nr + (1:nr); id = id(id <= 4); n = 0;
    for i = id, n = max(n, numel(S.name{i})); end
    cwid(c) = hl + tp + 0.47 * fs * n;
end
Wl = sum(cwid) + (ncol - 1) * cs + 2 * pad; Hl = nr * rh + 2 * pad; aw = g.aw * 72; ah = g.ah * 72; m = 0.25 * fs;
switch loc
    case 'north',     x0 = (aw - Wl) / 2; y1 = ah - m;
    case 'south',     x0 = (aw - Wl) / 2; y1 = m + Hl;
    case 'northwest', x0 = m;             y1 = ah - m;
end
X = @(p) xl(1) + p * ux; Yf = @(p) yl(1) + p * uy;
patch([X(x0) X(x0 + Wl) X(x0 + Wl) X(x0)], [Yf(y1 - Hl) Yf(y1 - Hl) Yf(y1) Yf(y1)], [1 1 1], 'EdgeColor', 'none', 'Parent', ax);
for i = 1:4
    c = ceil(i / nr); r = i - (c - 1) * nr; xa = x0 + pad + sum(cwid(1:c - 1)) + (c - 1) * cs; yc = y1 - pad - (r - 0.5) * rh;
    hollow = mod(i, 2) == 1; fc = S.col{i}; if hollow, fc = [1 1 1]; end
    if strcmp(kind, 'patch')
        bh = 0.7 * fs;
        patch([X(xa) X(xa + hl) X(xa + hl) X(xa)], [Yf(yc - bh / 2) Yf(yc - bh / 2) Yf(yc + bh / 2) Yf(yc + bh / 2)], fc, 'EdgeColor', S.col{i}, 'LineWidth', 0.5 * S.K, 'Parent', ax);
        if hollow
            for q = 0:3, plot(ax, [X(xa + q * hl / 4) X(xa + (q + 1) * hl / 4)], [Yf(yc - bh / 2) Yf(yc + bh / 2)], 'Color', S.col{i}, 'LineWidth', 0.4 * S.K); end
        end
    else
        plot(ax, [X(xa) X(xa + hl)], [Yf(yc) Yf(yc)], 'LineStyle', S.ls{i}, 'Color', S.col{i}, 'LineWidth', S.lw(i) * S.K);
        if strcmp(kind, 'marker')
            plot(ax, X(xa + hl / 2), Yf(yc), 'LineStyle', 'none', 'Marker', S.mk{i}, 'MarkerSize', 2.6 * S.K, 'MarkerFaceColor', fc, 'MarkerEdgeColor', S.col{i}, 'LineWidth', 0.7 * S.K);
        end
    end
    text(X(xa + hl + tp), Yf(yc), S.name{i}, 'Parent', ax, 'FontSize', fs * S.K, 'FontName', 'Times', 'Color', S.ink, 'VerticalAlignment', 'middle');
end
end

function bar_box(ax, xc, wd, v, col, hatched, g, S)
% one bar; hatched bars (integer-order PID) are a white box with diagonal lines clipped to it
x0 = xc - wd / 2; x1 = xc + wd / 2;
if ~hatched, patch([x0 x1 x1 x0], [0 0 v v], col, 'EdgeColor', col, 'LineWidth', 0.5 * S.K, 'Parent', ax); return; end
patch([x0 x1 x1 x0], [0 0 v v], [1 1 1], 'EdgeColor', col, 'LineWidth', 0.5 * S.K, 'Parent', ax);
xl = get(ax, 'XLim'); yl = get(ax, 'YLim');
r = (diff(yl) / g.ah) / (diff(xl) / g.aw);              % slope of a 45 degree line in axis units (y per x)
step = 0.028 * diff(yl) / g.ah;                         % distance between hatch lines: 0.028 in on paper, along y
for s = -wd * r : step : v
    xa = x0; ya = s; if ya < 0, xa = x0 - ya / r; ya = 0; end
    xb = x1; yb = s + wd * r; if yb > v, xb = x0 + (v - s) / r; yb = v; end
    if xb > xa, plot(ax, [xa xb], [ya yb], 'Color', col, 'LineWidth', 0.5 * S.K); end
end
end

function relabel_x(ax, lab, fs, S)
% scenario names under the bar groups in a smaller font than the numbers of the y axis
set(ax, 'XTickLabel', {}); yl = get(ax, 'YLim');
for j = 1:numel(lab), text(j - 1, yl(1) - 0.035 * diff(yl), lab{j}, 'Parent', ax, 'FontSize', fs * S.K, 'FontName', 'Times', 'Color', S.ink, 'HorizontalAlignment', 'center', 'VerticalAlignment', 'top'); end
end

function strip_panel(t, V, lab, yl, yt, yfmt, w, h, S, O, name)
% stacked strips with a common time axis, each signal on its own scale in real units; outage 400-500 s shaded
K = S.K; n = numel(V);
f = figure('Units', 'inches', 'Position', [0.5 0.5 w * K h * K], 'Color', 'w', 'PaperUnits', 'inches', 'PaperSize', [w h] * K, 'PaperPosition', [0 0 w h] * K, 'InvertHardcopy', 'off');
ml = 0.19; mb = 0.25; aw = w - ml - 0.04; ah = h - mb - 0.05; gap = 0.035; sh = (ah - (n - 1) * gap) / n; g.aw = aw; g.ah = sh;
for i = 1:n
    ax = axes('Parent', f, 'Position', [ml / w, (mb + (n - i) * (sh + gap)) / h, aw / w, sh / h]); style_axes(ax, g, S, 5.3);
    set(ax, 'XLim', [360 620], 'YLim', yl{i});
    patch([400 500 500 400], yl{i}([1 1 2 2]), [237 237 237] / 255, 'EdgeColor', 'none', 'Parent', ax);
    plot(ax, t, V{i}, 'Color', S.ink, 'LineWidth', 1.1 * K);
    tl = cell(size(yt{i})); for q = 1:numel(tl), tl{q} = sprintf(yfmt{i}, yt{i}(q)); end
    set(ax, 'YTick', yt{i}, 'YTickLabel', tl, 'XTick', [400 500 600]);
    atext(ax, g, 0.975, 0.14, lab{i}, 6.2, S.ink, 'right', 'bottom', S, 'normal');
    if i == 1, text(450, yl{i}(1) + 0.12 * diff(yl{i}), 'outage', 'Parent', ax, 'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'FontSize', 4.8 * K, 'Color', S.note, 'FontName', 'Times'); end
    if i < n, set(ax, 'XTickLabel', {}); else, xlabel(ax, '{\itt} [s]', 'FontSize', 6 * K, 'Color', S.ink); end
end
save_fig(f, O, name);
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
