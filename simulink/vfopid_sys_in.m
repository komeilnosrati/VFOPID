classdef vfopid_sys_in < matlab.System
    %VFOPID_SYS_IN Variable-order FOPID with Kp, Ki, Kd, lambda, mu as inputs.
    %
    %   Engine of the main "VFOPID" Simulink block. It always has six
    %   input ports, in this order:
    %
    %       1  e      control error r - y
    %       2  Kp     proportional gain
    %       3  Ki     integral gain
    %       4  Kd     derivative gain
    %       5  lambda integral order
    %       6  mu     derivative order
    %
    %   and one output u. Any signal can drive ports 2-6, so the gains
    %   and orders can be changed online (by a tuner, a lookup table,
    %   a fuzzy system, time- or error-dependent logic, ...).
    %
    %   Control law (Grunwald-Letnikov, order at the current sample):
    %       u = Kp*e + Ki*D^(-lambda)(e) + Kd*D^(mu)(e)
    %
    %   MATLAB use:  S = vfopid_sys_in('Ts', 0.01);
    %                u = S(e, Kp, Ki, Kd, lambda, mu);
    %
    %   See also: vfracpid, vfopid, vfopid_simulink_build

    properties
        UMin = -Inf;   % Control signal lower limit
        UMax = Inf;    % Control signal upper limit
    end

    properties (Nontunable)
        Ts     = 0.01;   % Sample time Ts [s]
        Memory = 1000;   % GL memory length [samples]
    end

    properties (Access = private)
        ebuf    % error history, newest first
        k       % sample counter
    end

    methods
        function obj = vfopid_sys_in(varargin)
            setProperties(obj, nargin, varargin{:});
        end
    end

    methods (Access = protected)

        function setupImpl(obj)
            M = obj.Memory;
            if ~isfinite(M) || M < 1
                error('VFOPID_SYS_IN:Memory', 'Memory must be a finite positive integer.');
            end
            obj.ebuf = zeros(M + 1, 1);
            obj.k = 0;
        end

        function resetImpl(obj)
            obj.ebuf(:) = 0;
            obj.k = 0;
        end

        function u = stepImpl(obj, e, Kp, Ki, Kd, lam, mu)
            obj.ebuf = [e; obj.ebuf(1:end-1)];
            obj.k = obj.k + 1;
            % Fixed-length sums: entries before the first sample are zero
            n = obj.Memory;
            h = obj.Ts;
            I = 0; D = 0;
            if Ki ~= 0
                w = glweights(-lam, n);
                I = h^lam * (w.' * obj.ebuf);
            end
            if Kd ~= 0
                w = glweights(mu, n);
                D = h^(-mu) * (w.' * obj.ebuf);
            end
            u = Kp * e + Ki * I + Kd * D;
            u = min(max(u, obj.UMin), obj.UMax);
        end

        function n = getNumInputsImpl(~)
            n = 6;
        end

        function n = getNumOutputsImpl(~)
            n = 1;
        end

        function [n1, n2, n3, n4, n5, n6] = getInputNamesImpl(~)
            n1 = 'e'; n2 = 'Kp'; n3 = 'Ki'; n4 = 'Kd'; n5 = 'lambda'; n6 = 'mu';
        end

        function name = getOutputNamesImpl(~)
            name = 'u';
        end

        function icon = getIconImpl(~)
            icon = sprintf('VFOPID\nPI^{\\lambda}D^{\\mu}');
        end

        % --- output properties, so Simulink need not infer them ---------
        function s = getOutputSizeImpl(~),       s = [1 1];    end
        function d = getOutputDataTypeImpl(~),   d = 'double'; end
        function c = isOutputComplexImpl(~),     c = false;    end
        function f = isOutputFixedSizeImpl(~),   f = true;     end

        function sts = getSampleTimeImpl(obj)
            sts = createSampleTime(obj, 'Type', 'Discrete', ...
                'SampleTime', obj.Ts, 'OffsetTime', 0);
        end

        function s = saveObjectImpl(obj)
            s = saveObjectImpl@matlab.System(obj);
            if isLocked(obj)
                s.ebuf = obj.ebuf; s.k = obj.k;
            end
        end

        function loadObjectImpl(obj, s, wasLocked)
            if wasLocked
                obj.ebuf = s.ebuf; obj.k = s.k;
            end
            loadObjectImpl@matlab.System(obj, s, wasLocked);
        end

    end

    methods (Static, Access = protected)
        function header = getHeaderImpl
            header = matlab.system.display.Header('vfopid_sys_in', ...
                'Title', 'Variable-order FOPID (gains and orders as inputs)', ...
                'Text', ['Inputs: e, Kp, Ki, Kd, lambda, mu.  Output: u = Kp e + ' ...
                         'Ki D^(-lambda) e + Kd D^mu e (Grunwald-Letnikov, variable order).']);
        end

        function simMode = getSimulateUsingImpl
            simMode = 'Interpreted execution';
        end

        function flag = showSimulateUsingImpl
            flag = false;
        end
    end

end

function w = glweights(q, n)
    % n is the fixed memory length, so the size of w never changes
    w = cumprod([1; 1 - (q + 1) ./ (1:n).']);
end
