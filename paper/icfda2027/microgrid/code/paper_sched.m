function varargout = paper_sched(cmd, varargin)
%PAPER_SCHED NN tuner of the VFOPID trained in two stages (SRL + SPSA).
%   Policy (evaluated every Tc = 0.1 s):
%     s   = [|df|/0.05; |I|/0.05; |d df/dt|/0.1; |Pess|/0.25]   (I: leaky integral of df, 5 s)
%     hdn = tanh(W1*s + b1)                 W1, b1: fixed random features
%     phi = low-pass( e/(1+e) ),  e = s(1) + s(3)                (event term, 1 s)
%     a   = a0 + W2*hdn + b2 + ev*phi,  clipped to [0,1], rate limited
%     [Kp Ki Kd lambda mu] = LB + (UB-LB).*a
%   With context inputs x (T.nc > 0, e.g. a measured communication delay) the
%   term Cx*x is added to a, and Cx is trained as well.
%   Trained: W2, b2, ev (50 numbers). With W2 = 0, b2 = 0, ev = 0 the tuner
%   returns the fixed design theta0 exactly.
%
%   T = paper_sched('init', theta0, pid)    policy at the fixed design (pid = true: NN-PID)
%   T = paper_sched('set', T, z)            trained parameters from the search vector z
%   [th, st] = paper_sched('act', T, st, df, pess)   one policy step (st = [] to reset)
    switch cmd
        case 'init'
            th0 = varargin{1};
            if numel(varargin) > 1, T.pid = varargin{2}; end   % true: NN-PID
            T.nc = 0; if numel(varargin) > 2, T.nc = varargin{3}; end   % number of context inputs
            T.LB = [0 0 0 0.1 0.1].'; T.UB = [10 2 2 1 1].';
            T.a0 = (th0(:) - T.LB) ./ (T.UB - T.LB);
            T.nh = 8;                       % fixed pseudo-random features
            T.W1 = 1.5 * sin(12.9898 * reshape(1:4*T.nh, T.nh, 4) + 1);
            T.b1 = 1.5 * sin(78.233 * (1:T.nh).' + 2);
            T.W2 = zeros(5, T.nh); T.b2 = zeros(5, 1); T.ev = zeros(5, 1); T.Cx = zeros(5, T.nc);
            T.Tc = 0.1; T.rate = 0.5; T.tauEv = 1; T.tauI = 5;
            T.sig = [0.1 0.1 0.2 0.3];      % search scales: W2, b2, ev, Cx (fractions of the range)
            varargout{1} = T;
        case 'set'
            T = varargin{1}; z = varargin{2}(:); n = 5 * T.nh;
            T.W2 = T.sig(1) * reshape(z(1:n), 5, T.nh);
            T.b2 = T.sig(2) * z(n + (1:5)); T.ev = T.sig(3) * z(n + (6:10));
            if T.nc > 0, T.Cx = T.sig(4) * reshape(z(n + 10 + (1:5*T.nc)), 5, T.nc); end
            if isfield(T, 'pid') && T.pid       % NN-PID: orders stay at 1
                T.W2(4:5, :) = 0; T.b2(4:5) = 0; T.ev(4:5) = 0; T.Cx(4:5, :) = 0;
            end
            varargout{1} = T;
        case 'act'
            [T, st, df, pess] = deal(varargin{1:4});
            if isempty(st), st = struct('I', 0, 'dfOld', df, 'phi', 0, 'a', T.a0); end
            st.I = st.I + T.Tc * (df - st.I / T.tauI);
            s = [abs(df) / 0.05; abs(st.I) / 0.05; abs(df - st.dfOld) / T.Tc / 0.1; abs(pess) / 0.25];
            st.dfOld = df;
            e = s(1) + s(3);
            st.phi = st.phi + min(T.Tc / T.tauEv, 1) * (e / (1 + e) - st.phi);
            a = T.a0 + T.W2 * tanh(T.W1 * s + T.b1) + T.b2 + T.ev * st.phi;
            if isfield(T, 'nc') && T.nc > 0 && numel(varargin) > 4 && ~isempty(varargin{5}), a = a + T.Cx * varargin{5}(:); end   % context scheduling
            a = min(max(a, 0), 1); d = T.rate * T.Tc;
            st.a = st.a + min(max(a - st.a, -d), d);
            varargout{1} = T.LB + (T.UB - T.LB) .* st.a; varargout{2} = st;
    end
end
