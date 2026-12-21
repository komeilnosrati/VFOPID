%VFOPID_QUICKSTART Five-minute tour of the VFOPID toolbox.
%
%   1) a fixed FOPID written with vfracpid (same arguments as FOMCON's fracpid)
%   2) the same controller with an integral order that changes with the error
%   3) closed-loop comparison on G(s) = 1/(s+1)^3 with a load disturbance
%   4) one online control step, as used inside a real-time loop
%   5) (with FOMCON) the frozen controller as a FOMCON fracpid object

clear; close all;
root = fileparts(fileparts(mfilename('fullpath')));
addpath(root);

G  = {1, [1 3 3 1]};          % plant 1/(s+1)^3 as {num, den}
Ts = 0.02;                    % sample time [s]
L  = Inf;                     % GL memory [samples]; Inf = full memory
d  = @(t) -0.5 * (t >= 30);   % load disturbance at the plant input

%% 1) Fixed FOPID:  C(s) = Kp + Ki s^-lambda + Kd s^mu
%        vfracpid(Kp,  Ki,  lambda, Kd,  mu,  Ts)
C1 = vfracpid(1.2, 0.6, 0.9,    0.8, 0.8, Ts, 'Memory', L)

%% 2) Variable order: when the error is large the integral order rises
%     from 0.9 to 1.1 (stronger integral action); near the set-point the
%     controller is exactly the FOPID of step 1
s   = @(e) min(abs(e) / 0.3, 1);          % 0 at the set-point, 1 for |e| >= 0.3
lam = @(t, e) 0.9 + 0.2 * s(e);
mu  = 0.8;
C2 = vfracpid(1.2, 0.6, lam, 0.8, mu, Ts, 'Memory', L)

%% 3) Closed loop
r1 = vfopid_sim(C1, G, 60, 'Ref', 1, 'Disturbance', d);
r2 = vfopid_sim(C2, G, 60, 'Ref', 1, 'Disturbance', d);
fprintf('IAE: fixed FOPID %.3f, variable-order FOPID %.3f\n', ...
    Ts * sum(abs(r1.e)), Ts * sum(abs(r2.e)));
fprintf('Largest dip after the load: fixed FOPID %.3f, variable-order FOPID %.3f\n', ...
    1 - min(r1.y(r1.t >= 30)), 1 - min(r2.y(r2.t >= 30)));

figure('Name', 'VFOPID quick start');
subplot(3, 1, 1);
plot(r1.t, r1.y, 'Color', [0.5 0.5 0.5], 'LineWidth', 1.2); hold on;
plot(r2.t, r2.y, 'k', 'LineWidth', 1.2); grid on;
ylabel('y'); legend('FOPID (fixed orders)', 'VFOPID', 'Location', 'southeast');
title('Step at t = 0, load disturbance at t = 30 s');
subplot(3, 1, 2);
plot(r1.t, r1.u, 'Color', [0.5 0.5 0.5], 'LineWidth', 1.2); hold on;
plot(r2.t, r2.u, 'k', 'LineWidth', 1.2); grid on; ylabel('u'); ylim([-1 4]);
subplot(3, 1, 3);
plot(r2.t, r2.alpha, 'k', 'LineWidth', 1.2); grid on;
xlabel('t [s]'); ylabel('\lambda(t, e) of the VFOPID');

%% 4) One online step (e.g. inside your own real-time loop)
C = vfracpid(1.2, 0.6, 0.9, 0.8, 0.8, Ts, 'Memory', 2000);   % last 2000 samples
e = 1;                         % current error r - y
[C, u] = update(C, e, 0);      % C keeps the error history
fprintf('First control value u = %.4f\n', u);

%% 5) With FOMCON: controller frozen at time t as a fracpid (FOTF) object
if exist('fracpid', 'file')
    Cf = frozen(C2, 20, 0.1)   % orders and gains at t = 20 s, e = 0.1
else
    disp('FOMCON not on the path: step 5 skipped.');
end
