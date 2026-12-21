% VFOPID Toolbox - Variable fractional-order PID control
% Version 1.0.0 (R2021b) 18-Dec-2026
%
% Controller
%   vfracpid              - Create a VFOPID controller (FOMCON fracpid argument order)
%   vfopid                - Controller class: update, control, orders, frozen, reset
%   vfo_gl                - Variable-order Grunwald-Letnikov operator
%   vfo_gl_weights        - Grunwald-Letnikov weights
%
% Simulation and tuning
%   vfopid_sim            - Closed-loop simulation (tf, ss, nonlinear, fotf plants)
%   vfopid_tune           - Tune constant or scheduled gains and orders
%   vfopid_cost           - Performance index (ISE, IAE, ITAE, ...)
%   vfopid_plot           - Plot a simulation result
%
% Simulink
%   vfopid_sys_in         - Block engine: inputs e, Kp, Ki, Kd, lambda, mu
%   vfopid_simulink_build - Build the stand-alone library and demos
%   vfopid_simulink_check - Compare the Simulink demos with vfopid_sim
%
% FOMCON
%   vfopid_add_to_fomcon  - Add / remove the VFOPID block in FOMCON's library fod.slx
%
% Installation and tests
%   vfopid_install        - Add to path, build library, optionally add to FOMCON
%   vfopid_version        - Toolbox version
%   run_all_tests         - All automatic checks
%
% Examples
%   vfopid_quickstart     - Five-minute tour
%   vfopid_example        - Tuning constant, time- and error-scheduled orders
%   paper/icfda2027/run_all - Figures and Table 1 of the ICFDA 2027 paper
