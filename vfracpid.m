function C = vfracpid(Kp, Ki, lambda, Kd, mu, Ts, varargin)
%VFRACPID Create a variable-order fractional PID controller (FOMCON style).
%
%        Parallel form with orders that may change in time:
%           u(t) = Kp*e(t) + Ki * D^(-lambda(t)) e(t) + Kd * D^(mu(t)) e(t),
%        computed with the variable-order Grunwald-Letnikov definition
%        (order taken at the current time) at sample time Ts.
%
%   Usage: C = VFRACPID(KP, KI, LAMBDA, KD, MU, TS)
%          C = VFRACPID(KP, KI, LAMBDA, KD, MU, TS, 'Memory', L, ...)
%
%   Same argument order as FRACPID(Kp, Ki, lambda, Kd, mu). Each of Kp,
%   Ki, lambda, Kd and mu may be a number, a function of time @(t) or a
%   function of time and error @(t,e). With constant values the result is
%   the FOPID of FRACPID, implemented digitally (see FROZEN).
%
%   Options (passed to VFOPID): 'Memory' (GL memory in samples, Inf),
%   'DerivativeOn' ('error' or 'output').
%
%   Returns a VFOPID object (properties Kp, Ki, Kd, alpha = lambda,
%   beta = mu). Use UPDATE / CONTROL for the control signal, VFOPID_SIM
%   for closed-loop simulation, VFOPID_TUNE for tuning, and
%   FROZEN(C, t) for the FRACPID (FOTF) controller at time t.
%
%   Simulink: "FOMCON Toolbox / Variable-order FOPID" library (VFOPID
%   block with Kp, Ki, Kd, lambda, mu input ports).
%
%   See also: fracpid, vfopid, vfopid_sim, vfopid_tune

    if nargin < 6
        error('VFRACPID:NotEnoughInputArguments', ...
            'Usage: C = vfracpid(Kp, Ki, lambda, Kd, mu, Ts, ...)');
    end
    C = vfopid(Kp, Ki, Kd, lambda, mu, Ts, varargin{:});
end
