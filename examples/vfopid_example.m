%VFOPID_EXAMPLE Tuning constant- and variable-order FOPID controllers.
%
%   Plant: G(s) = 1 / ((s+1)(0.5s+1)(0.2s+1))
%   1) simulate a hand-picked VFOPID controller
%   2) tune Kp, Ki, Kd, alpha, beta (constant orders, ITAE)
%   3) tune a time-varying order profile alpha(t), beta(t)
%   4) tune an error-dependent order profile alpha(e), beta(e)
%   5) (optional) fractional-order plant from FOMCON

clear; close all;
addpath(fileparts(fileparts(mfilename('fullpath'))));

G  = {1, conv([1 1], conv([0.5 1], [0.2 1]))};   % {num, den}
Ts = 0.01;      % sampling step [s]
Tf = 10;        % simulation time [s]
mem = 500;      % GL memory length (samples) for speed

%% 1) A hand-picked variable-order controller
% Integral order goes from 1.2 to 0.8 with time constant 2 s;
% derivative order depends on the error size.
C = vfopid(2, 1, 0.5, ...
           @(t)   0.8 + 0.4*exp(-t/2), ...
           @(t,e) 0.5 + 0.3*min(abs(e), 1), ...
           Ts, 'Memory', mem)
vfopid_sim(C, G, Tf);              % plots y, u, alpha(t), beta(t)

%% 2) Tune constant-order FOPID: p = [Kp Ki Kd alpha beta]
p0 = [1 1 0.5 1 1];
[C1, p1, info1] = vfopid_tune(G, p0, 'Ts', Ts, 'Tf', Tf, ...
    'Metric', 'ITAE', 'Memory', mem, 'MaxOvershoot', 5, 'MaxIter', 300);
fprintf('Constant orders: Kp=%.3f Ki=%.3f Kd=%.3f alpha=%.3f beta=%.3f\n', p1);

%% 3) Tune time-varying orders: p = [Kp Ki Kd a0 b0 aInf bInf tau]
p0 = [p1, p1(4), p1(5), 1];
[C2, p2, info2] = vfopid_tune(G, p0, 'Profile', 'time', 'Ts', Ts, 'Tf', Tf, ...
    'Metric', 'ITAE', 'Memory', mem, 'MaxOvershoot', 5, 'MaxIter', 400);

%% 4) Tune error-dependent orders: p = [Kp Ki Kd a0 b0 a1 b1 c]
p0 = [p1, p1(4), p1(5), 0.5];
[C3, p3, info3] = vfopid_tune(G, p0, 'Profile', 'error', 'Ts', Ts, 'Tf', Tf, ...
    'Metric', 'ITAE', 'Memory', mem, 'MaxOvershoot', 5, 'MaxIter', 400);

%% Compare
fprintf('\n%-22s %10s %12s %12s\n', 'Controller', 'ITAE', 'Overshoot %', 'Settling s');
R = {info1, info2, info3};
names = {'FOPID (constant)', 'VFOPID alpha(t),beta(t)', 'VFOPID alpha(e),beta(e)'};
figure; hold on; grid on;
for i = 1:3
    fprintf('%-22s %10.4f %12.2f %12.3f\n', names{i}, R{i}.J, ...
        R{i}.S.overshoot, R{i}.S.settling);
    plot(R{i}.res.t, R{i}.res.y, 'LineWidth', 1.2);
end
plot(R{1}.res.t, R{1}.res.r, 'k--');
legend([names, {'reference'}], 'Location', 'best');
xlabel('t [s]'); ylabel('y(t)'); title('Tuned controllers');

vfopid_plot(info2.res, 'Tuned VFOPID with time-varying orders');

%% 5) Fractional-order plant (requires FOMCON on the path)
if exist('fotf', 'class') || exist('fotf', 'file')
    Gf = fotf([0.8 0.5 1], [2.2 0.9 0], 1, 0);   % 1/(0.8s^2.2 + 0.5s^0.9 + 1)
    [Cf, pf, infof] = vfopid_tune(Gf, [1 1 0.5 1 1], 'Ts', Ts, 'Tf', Tf, ...
        'Memory', mem, 'MaxIter', 200);
    vfopid_plot(infof.res, 'FOPID on fractional-order plant');
    % Frozen-order FOTF of the tuned controller (FOMCON object)
    Cfotf = frozen(Cf, 0)
end
