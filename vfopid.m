classdef vfopid
    %VFOPID Variable-order fractional PID controller (parallel form).
    %
    %   Control law (discrete, Grunwald-Letnikov, sampling step Ts):
    %
    %       u(t) = Kp(t) e(t) + Ki(t) I^{alpha(t)} e(t) + Kd(t) D^{beta(t)} e(t)
    %
    %   where I^{alpha} = D^{-alpha} is the variable-order fractional
    %   integral and D^{beta} the variable-order fractional derivative.
    %   With constant orders this is the FOPID controller
    %       C(s) = Kp + Ki / s^alpha + Kd * s^beta
    %   (alpha = lambda and beta = mu in FOMCON's FRACPID notation).
    %
    %   Usage: C = VFOPID(KP, KI, KD, ALPHA, BETA, TS)
    %          C = VFOPID(..., 'Memory', L, 'DerivativeOn', 'error')
    %
    %   Each of KP, KI, KD, ALPHA, BETA may be
    %       - a number (constant), or
    %       - a function handle @(t) of time, or
    %       - a function handle @(t,e) of time and current error,
    %   so gains and orders can be scheduled in time or with the error.
    %
    %   Options:
    %       'Memory'       - GL memory length in samples (default Inf,
    %                        i.e. full memory). A finite value uses the
    %                        short memory principle and speeds things up.
    %       'DerivativeOn' - 'error' (default) or 'output': apply the
    %                        derivative to -y instead of e to avoid the
    %                        derivative kick on set-point steps.
    %
    %   Methods:
    %       [C, u] = update(C, e, t, y) - one online control step
    %       C      = reset(C)           - clear the controller memory
    %       u      = control(C, e, t)   - control signal for a whole
    %                                     error sequence (open loop)
    %       [a, b] = orders(C, t, e)    - orders at time t (and error e)
    %       G      = frozen(C, t, e)    - FOMCON FOTF controller with the
    %                                     orders and gains frozen at t
    %                                     (requires FOMCON on the path)
    %
    %   See also: vfopid_sim, vfopid_tune, vfopid_cost, vfo_gl

    properties
        Kp    = 1;      % Proportional gain
        Ki    = 0;      % Integral gain
        Kd    = 0;      % Derivative gain
        alpha = 1;      % Integral order (0 < alpha, usually < 2)
        beta  = 1;      % Derivative order (0 < beta, usually < 2)
        Ts    = 0.01;   % Sampling step [s]
        Memory = Inf;   % GL memory length [samples]
        DerivativeOn = 'error';  % 'error' or 'output'
    end

    properties (SetAccess = private)
        ebuf = zeros(0,1);   % error history (newest last)
        dbuf = zeros(0,1);   % history of the differentiated signal
    end

    methods

        function obj = vfopid(Kp, Ki, Kd, alpha, beta, Ts, varargin)
            if nargin == 0
                return;
            end
            if nargin < 6
                error('VFOPID:NotEnoughInputArguments', ...
                    'Usage: C = vfopid(Kp, Ki, Kd, alpha, beta, Ts)');
            end
            obj.Kp = Kp; obj.Ki = Ki; obj.Kd = Kd;
            obj.alpha = alpha; obj.beta = beta; obj.Ts = Ts;
            for i = 1:2:numel(varargin)
                switch lower(varargin{i})
                    case 'memory'
                        obj.Memory = varargin{i+1};
                    case 'derivativeon'
                        obj.DerivativeOn = lower(varargin{i+1});
                    otherwise
                        error('VFOPID:UnknownOption', ...
                            'Unknown option ''%s''.', varargin{i});
                end
            end
            if ~(obj.Ts > 0)
                error('VFOPID:BadTs', 'Ts must be positive.');
            end
        end

        function obj = reset(obj)
            %RESET Clear the controller memory.
            obj.ebuf = zeros(0,1);
            obj.dbuf = zeros(0,1);
        end

        function [a, b] = orders(obj, t, e)
            %ORDERS Integral and derivative orders at time t (error e).
            if nargin < 3, e = 0; end
            a = vfopid.evalpar(obj.alpha, t, e);
            b = vfopid.evalpar(obj.beta,  t, e);
        end

        function [obj, u, terms] = update(obj, e, t, y)
            %UPDATE One online control step.
            %
            %   [C, U, TERMS] = UPDATE(C, E, T, Y)
            %   E - current error r - y, T - current time,
            %   Y - current output (only needed when DerivativeOn is
            %       'output'). TERMS = [P I D] contributions.
            if nargin < 4, y = 0; end
            obj.ebuf(end+1,1) = e;
            if strcmp(obj.DerivativeOn, 'output')
                obj.dbuf(end+1,1) = -y;
            else
                obj.dbuf(end+1,1) = e;
            end
            if isfinite(obj.Memory) && numel(obj.ebuf) > obj.Memory + 1
                obj.ebuf = obj.ebuf(end-obj.Memory:end);
                obj.dbuf = obj.dbuf(end-obj.Memory:end);
            end
            [u, terms] = vfopid.law(obj, t, e, obj.ebuf, obj.dbuf, ...
                numel(obj.ebuf), [], []);
        end

        function u = control(obj, e, t, y)
            %CONTROL Control signal for a whole error sequence.
            %
            %   U = CONTROL(C, E, T, Y) with E, T (and Y) vectors.
            if nargin < 3 || isempty(t)
                t = (0:numel(e)-1).' * obj.Ts;
            end
            if nargin < 4, y = zeros(size(e)); end
            e = e(:); t = t(:); y = y(:);
            if strcmp(obj.DerivativeOn, 'output')
                d = -y;
            else
                d = e;
            end
            N = numel(e);
            u = zeros(N,1);
            [wI, wD] = vfopid.constweights(obj, N);
            for k = 1:N
                u(k) = vfopid.law(obj, t(k), e(k), e, d, k, wI, wD);
            end
        end

        function G = frozen(obj, t, e)
            %FROZEN FOMCON FOTF of the controller with everything frozen at t.
            if nargin < 2, t = 0; end
            if nargin < 3, e = 0; end
            if ~exist('fracpid', 'file')
                error('VFOPID:NoFOMCON', ...
                    'FOMCON toolbox (fracpid/fotf) is not on the MATLAB path.');
            end
            Kp_ = vfopid.evalpar(obj.Kp, t, e);
            Ki_ = vfopid.evalpar(obj.Ki, t, e);
            Kd_ = vfopid.evalpar(obj.Kd, t, e);
            [a, b] = orders(obj, t, e);
            G = fracpid(Kp_, Ki_, a, Kd_, b);
        end

        function disp(obj)
            fprintf('  Variable-order FOPID controller (parallel form)\n');
            fprintf('    u = Kp*e + Ki*I^alpha(e) + Kd*D^beta(e)\n');
            fprintf('    Kp    = %s\n', vfopid.par2str(obj.Kp));
            fprintf('    Ki    = %s\n', vfopid.par2str(obj.Ki));
            fprintf('    Kd    = %s\n', vfopid.par2str(obj.Kd));
            fprintf('    alpha = %s\n', vfopid.par2str(obj.alpha));
            fprintf('    beta  = %s\n', vfopid.par2str(obj.beta));
            fprintf('    Ts = %g s, Memory = %g samples, DerivativeOn = %s\n', ...
                obj.Ts, obj.Memory, obj.DerivativeOn);
        end

        function display(obj)
            disp(obj);
        end

    end

    methods (Static)

        function v = evalpar(p, t, e)
            %EVALPAR Evaluate a constant or a function handle parameter.
            if isnumeric(p)
                v = p;
            elseif isa(p, 'function_handle')
                if abs(nargin(p)) >= 2
                    v = p(t, e);
                else
                    v = p(t);
                end
            else
                error('VFOPID:BadParameter', ...
                    'Parameters must be numbers or function handles.');
            end
        end

        function [wI, wD] = constweights(obj, N)
            %CONSTWEIGHTS Precomputed GL weights when the orders are constant.
            n = min(N-1, obj.Memory);
            wI = []; wD = [];
            if isnumeric(obj.alpha), wI = vfo_gl_weights(-obj.alpha, n); end
            if isnumeric(obj.beta),  wD = vfo_gl_weights( obj.beta,  n); end
        end

        function [u, terms] = law(obj, t, ek, e, d, k, wI, wD)
            %LAW Control law at sample k given error history e and the
            %    history d of the differentiated signal (both columns).
            h  = obj.Ts;
            n  = min(k-1, obj.Memory);
            ix = k:-1:k-n;
            Kp_ = vfopid.evalpar(obj.Kp, t, ek);
            Ki_ = vfopid.evalpar(obj.Ki, t, ek);
            Kd_ = vfopid.evalpar(obj.Kd, t, ek);
            P = Kp_ * ek;
            I = 0; D = 0;
            if Ki_ ~= 0
                a = vfopid.evalpar(obj.alpha, t, ek);
                if isempty(wI), w = vfo_gl_weights(-a, n); else, w = wI(1:n+1); end
                I = h^a * (w.' * e(ix));
            end
            if Kd_ ~= 0
                b = vfopid.evalpar(obj.beta, t, ek);
                if isempty(wD), w = vfo_gl_weights(b, n); else, w = wD(1:n+1); end
                D = h^(-b) * (w.' * d(ix));
            end
            terms = [P, Ki_*I, Kd_*D];
            u = sum(terms);
        end

        function s = par2str(p)
            if isnumeric(p)
                s = num2str(p);
            else
                s = func2str(p);
            end
        end

    end

end
