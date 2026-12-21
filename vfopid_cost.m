function [J, S] = vfopid_cost(res, metric, wu)
%VFOPID_COST Performance index of a VFOPID_SIM result.
%
%   Usage: [J, S] = VFOPID_COST(RES, METRIC, WU)
%
%   where  RES    - result structure returned by VFOPID_SIM,
%          METRIC - 'ISE', 'IAE', 'ITSE' or 'ITAE' (default 'ITAE'),
%          WU     - optional weight on the control effort, adds
%                   WU * integral(u^2 dt). Default 0.
%
%          J      - performance index (Inf if the loop is unstable),
%          S      - step response characteristics of y (assumes the
%                   reference is a step): .overshoot [%], .settling
%                   (2% band) [s], .rise (10-90%) [s], .sse (final error).
%
%   See also: vfopid_sim, vfopid_tune

    if nargin < 2 || isempty(metric), metric = 'ITAE'; end
    if nargin < 3 || isempty(wu), wu = 0; end

    t = res.t; e = res.e; h = res.Ts;

    if any(~isfinite(res.y)) || any(~isfinite(res.u))
        J = Inf;
    else
        switch upper(metric)
            case 'ISE',  J = h * sum(e.^2);
            case 'IAE',  J = h * sum(abs(e));
            case 'ITSE', J = h * sum(t .* e.^2);
            case 'ITAE', J = h * sum(t .* abs(e));
            otherwise
                error('VFOPID_COST:BadMetric', 'Unknown metric ''%s''.', metric);
        end
        J = J + wu * h * sum(res.u.^2);
    end

    if nargout > 1
        S = stepinfo_local(res);
    end

end

function S = stepinfo_local(res)
    y = res.y; t = res.t;
    r = res.r(end);
    S = struct('overshoot', NaN, 'settling', NaN, 'rise', NaN, 'sse', NaN);
    if any(~isfinite(y)) || r == 0, return; end
    y0 = y(1);
    S.overshoot = max(0, (max(sign(r) * y) - abs(r)) / abs(r - y0) * 100);
    S.sse = r - y(end);
    i10 = find(sign(r) * (y - y0) >= 0.1 * abs(r - y0), 1);
    i90 = find(sign(r) * (y - y0) >= 0.9 * abs(r - y0), 1);
    if ~isempty(i10) && ~isempty(i90), S.rise = t(i90) - t(i10); end
    out = find(abs(y - r) > 0.02 * abs(r - y0), 1, 'last');
    if isempty(out)
        S.settling = 0;
    elseif out < numel(t)
        S.settling = t(out + 1);
    end
end
