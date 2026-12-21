function [f, ax] = pf_axes(w, h, pos)
%PF_AXES  New figure of w x h cm (paper size) with one axes in the common greyscale style.
%   Everything is drawn 3x larger than in the paper (fonts 16 pt, lines 3x) and scaled down by LaTeX.
f = figure('Units', 'centimeters', 'Position', [2 2 3 * w 3 * h], 'Color', 'w', 'PaperUnits', 'centimeters', 'PaperSize', [w h] * 3, 'PaperPosition', [0 0 w h] * 3);
ax = axes('Parent', f, 'Position', pos); hold(ax, 'on'); box(ax, 'on');
set(ax, 'FontName', 'Times', 'FontSize', 16, 'LineWidth', 0.5, 'YGrid', 'on', 'XGrid', 'off', 'GridColor', [.8 .8 .8], 'TickDir', 'out', 'Layer', 'top');
end
