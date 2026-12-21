function w = vfo_gl_weights(q, n)
%VFO_GL_WEIGHTS Grunwald-Letnikov binomial weights for order q.
%
%   Usage: W = VFO_GL_WEIGHTS(Q, N)
%
%   where  Q - (scalar) fractional order. Q > 0 gives a derivative,
%              Q < 0 gives an integral of order -Q, Q = 0 gives identity.
%          N - number of past samples (memory length).
%
%          W - column vector of N+1 weights c_0..c_N with
%              c_0 = 1,  c_j = c_{j-1} * (1 - (Q+1)/j),
%              i.e. c_j = (-1)^j * binom(Q, j).
%
%   The GL approximation of order Q at sample k with step h is then
%       D^Q x(t_k) ~ h^(-Q) * sum_{j=0}^{N} c_j * x(t_{k-j}).
%
%   See also: vfo_gl, vfopid

    if n < 0
        w = zeros(0,1);
        return;
    end
    j = (1:n).';
    w = cumprod([1; 1 - (q + 1) ./ j]);

end
