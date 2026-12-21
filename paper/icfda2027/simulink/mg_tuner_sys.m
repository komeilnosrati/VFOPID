classdef mg_tuner_sys < matlab.System
    %MG_TUNER_SYS Two-stage NN tuner of the paper as a Simulink block.
    %
    %   Inputs : df    frequency deviation (sampled every Ts)
    %            pess  ESS power after its limit
    %   Outputs: Kp, Ki, Kd, lambda, mu   (held between tuner updates)
    %
    %   Loads the trained tuner T from PolicyFile (microgrid/policies/*.mat)
    %   and calls paper_sched('act', ...) every T.Tc = 0.1 s, exactly as
    %   paper_mg_sim_sched does. The outputs drive ports 2-6 of the VFOPID
    %   block (or ports 2-4 of mg_pid_sys for the tuned PID).
    %
    %   See also: paper_sched, paper_mg_sim_sched, mg_simulink_build

    properties (Nontunable)
        PolicyFile = '';   % MAT file holding the tuner struct T
        Ts = 0.02;         % Sample time [s]
    end

    properties (Access = private)
        T       % tuner
        st      % tuner state (empty = reset)
        th      % current [Kp Ki Kd lambda mu]
        k       % sample counter
    end

    methods
        function obj = mg_tuner_sys(varargin)
            setProperties(obj, nargin, varargin{:});
        end
    end

    methods (Access = protected)
        function setupImpl(obj)
            pf = strtrim(char(obj.PolicyFile));
            if numel(pf) >= 2 && pf(1) == '''' && pf(end) == '''', pf = strrep(pf(2:end-1), '''''', ''''); end
            q = load(pf);
            obj.T = q.T;
            resetImpl(obj);
        end

        function resetImpl(obj)
            obj.st = [];
            obj.k = 0;
            obj.th = obj.T.LB + (obj.T.UB - obj.T.LB) .* obj.T.a0;
        end

        function [Kp, Ki, Kd, lam, mu] = stepImpl(obj, df, pess)
            nd = round(obj.T.Tc / obj.Ts);
            if mod(obj.k, nd) == 0
                [obj.th, obj.st] = paper_sched('act', obj.T, obj.st, df, pess);
            end
            obj.k = obj.k + 1;
            Kp = obj.th(1); Ki = obj.th(2); Kd = obj.th(3); lam = obj.th(4); mu = obj.th(5);
        end

        function n = getNumInputsImpl(~),  n = 2; end
        function n = getNumOutputsImpl(~), n = 5; end
        function [a, b] = getInputNamesImpl(~), a = 'df'; b = 'Pess'; end
        function [a, b, c, d, e] = getOutputNamesImpl(~)
            a = 'Kp'; b = 'Ki'; c = 'Kd'; d = 'lambda'; e = 'mu';
        end
        function icon = getIconImpl(~), icon = sprintf('NN tuner\n(two-stage)'); end

        function [a, b, c, d, e] = getOutputSizeImpl(~),     [a, b, c, d, e] = deal([1 1]); end
        function [a, b, c, d, e] = getOutputDataTypeImpl(~), [a, b, c, d, e] = deal('double'); end
        function [a, b, c, d, e] = isOutputComplexImpl(~),   [a, b, c, d, e] = deal(false); end
        function [a, b, c, d, e] = isOutputFixedSizeImpl(~), [a, b, c, d, e] = deal(true); end

        function sts = getSampleTimeImpl(obj)
            sts = createSampleTime(obj, 'Type', 'Discrete', 'SampleTime', obj.Ts, 'OffsetTime', 0);
        end
    end

    methods (Static, Access = protected)
        function simMode = getSimulateUsingImpl, simMode = 'Interpreted execution'; end
        function flag = showSimulateUsingImpl,   flag = false; end
    end
end
