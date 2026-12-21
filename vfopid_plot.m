function vfopid_plot(res, ttl)
%VFOPID_PLOT Plot a VFOPID_SIM result: output, control signal and orders.
%
%   Usage: VFOPID_PLOT(RES)
%          VFOPID_PLOT(RES, TITLE)
%
%   See also: vfopid_sim

    if nargin < 2, ttl = 'VFOPID closed-loop response'; end
    figure;
    subplot(3,1,1);
    plot(res.t, res.r, 'k--', res.t, res.y, 'b', 'LineWidth', 1.2);
    grid on; ylabel('y(t)'); legend('r', 'y', 'Location', 'best');
    title(ttl);
    subplot(3,1,2);
    plot(res.t, res.u, 'r', 'LineWidth', 1.2);
    grid on; ylabel('u(t)');
    subplot(3,1,3);
    plot(res.t, res.alpha, 'm', res.t, res.beta, 'g', 'LineWidth', 1.2);
    grid on; ylabel('order'); xlabel('t [s]');
    legend('\alpha(t) integral', '\beta(t) derivative', 'Location', 'best');
end
