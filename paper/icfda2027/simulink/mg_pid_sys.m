classdef mg_pid_sys < matlab.System
    %MG_PID_SYS Classical (integer-order) PID of the paper's PID rows.
    %
    %   Inputs : e, Kp, Ki, Kd.   Output: u, limited to [UMin, UMax].
    %   u = Kp*e + Ki*h*sum(e) + Kd*(e - e_prev)/h, with conditional
    %   integration (the sum stops while u is at a limit and e pushes further).
    %   Same law as the "pid" branch of paper_mg_sim_sched.
    %
    %   See also: paper_mg_sim_sched, mg_simulink_build

    properties (Nontunable)
        Ts = 0.02;   % Sample time [s]
        UMin = -1;   % Lower output limit
        UMax = 1;    % Upper output limit
    end

    properties (Access = private)
        isum
        ePrev
        uPrev
    end

    methods
        function obj = mg_pid_sys(varargin)
            setProperties(obj, nargin, varargin{:});
        end
    end

    methods (Access = protected)
        function setupImpl(obj), resetImpl(obj); end

        function resetImpl(obj)
            obj.isum = 0; obj.ePrev = 0; obj.uPrev = 0;
        end

        function u = stepImpl(obj, e, Kp, Ki, Kd)
            h = obj.Ts;
            if ~((obj.uPrev >= obj.UMax && e > 0) || (obj.uPrev <= obj.UMin && e < 0))
                obj.isum = obj.isum + e;
            end
            u = Kp * e + Ki * h * obj.isum + Kd * (e - obj.ePrev) / h;
            obj.ePrev = e;
            u = min(max(u, obj.UMin), obj.UMax);
            obj.uPrev = u;
        end

        function n = getNumInputsImpl(~),  n = 4; end
        function n = getNumOutputsImpl(~), n = 1; end
        function [a, b, c, d] = getInputNamesImpl(~), a = 'e'; b = 'Kp'; c = 'Ki'; d = 'Kd'; end
        function a = getOutputNamesImpl(~), a = 'u'; end
        function icon = getIconImpl(~), icon = sprintf('PID\n(anti-windup)'); end

        function s = getOutputSizeImpl(~),     s = [1 1];    end
        function d = getOutputDataTypeImpl(~), d = 'double'; end
        function c = isOutputComplexImpl(~),   c = false;    end
        function f = isOutputFixedSizeImpl(~), f = true;     end

        function sts = getSampleTimeImpl(obj)
            sts = createSampleTime(obj, 'Type', 'Discrete', 'SampleTime', obj.Ts, 'OffsetTime', 0);
        end
    end

    methods (Static, Access = protected)
        function simMode = getSimulateUsingImpl, simMode = 'Interpreted execution'; end
        function flag = showSimulateUsingImpl,   flag = false; end
    end
end
