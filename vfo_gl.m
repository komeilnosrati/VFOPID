function y = vfo_gl(x, q, h, L)
%VFO_GL Variable-order Grunwald-Letnikov fractional operator of a signal.
%
%   Usage: Y = VFO_GL(X, Q, H, L)
%
%   where  X - sampled signal x(t_k), t_k = (k-1)*H (vector),
%          Q - order: scalar (constant order) or vector of the same
%              length as X (variable order q(t_k)). Q > 0 is a
%              derivative, Q < 0 an integral of order -Q.
%          H - sampling step [s],
%          L - optional memory length in samples (short memory
%              principle). Default: Inf (full memory).
%
%          Y - D^{q(t)} x(t) evaluated at every sample, same shape as X.
%
%   Definition (variable order, order taken at the current time t_k):
%
%       D^{q(t_k)} x(t_k) = h^(-q_k) * sum_{j=0}^{n_k} c_j(q_k) x(t_{k-j}),
%       c_0 = 1, c_j(q) = c_{j-1}(q) * (1 - (q+1)/j), n_k = min(k-1, L).
%
%   For a constant order this reduces to the classical GL formula.
%
%   See also: vfo_gl_weights, vfopid

    if nargin < 3
        error('VFO_GL:NotEnoughInputArguments', 'Not enough input arguments.');
    end
    if nargin < 4 || isempty(L)
        L = Inf;
    end

    shp = size(x);
    x   = x(:);
    N   = numel(x);
    y   = zeros(N,1);

    if isscalar(q)
        % Constant order: precompute the weights once
        w = vfo_gl_weights(q, min(N-1, L));
        for k = 1:N
            n    = min(k-1, L);
            y(k) = w(1:n+1).' * x(k:-1:k-n);
        end
        y = y * h^(-q);
    else
        q = q(:);
        if numel(q) ~= N
            error('VFO_GL:SizeMismatch', ...
                'Order vector Q must have the same length as X.');
        end
        for k = 1:N
            n    = min(k-1, L);
            w    = vfo_gl_weights(q(k), n);
            y(k) = h^(-q(k)) * (w.' * x(k:-1:k-n));
        end
    end

    y = reshape(y, shp);

end
