% design_pid_linear.m (Revised)
%
% Design PID for linearized Maglev system using two methods:
%   1) pidtune with higher bandwidth (200 rad/s)
%   2) Manual pole placement at [-20, -30, -40]
%
% Note: Open-loop system is unstable, so standard Ziegler-Nichols
% is not applicable. Bandwidth must exceed 2x unstable pole (~99 rad/s).

clear; clc; close all;

% --- Load parameters and linearized matrices ---
run('init_params.m');

A = [0, 1;
     2 * params.g / params.x0, 0];
B = [0;
     -2 * params.g / params.i0];
C = [1, 0];
D = 0;

sys = ss(A, B, C, D);

% ============================================================
% METHOD 1: pidtune with higher bandwidth
% ============================================================
fprintf('\n===== METHOD 1: pidtune (Bandwidth = 200 rad/s) =====\n');

opts = pidtuneOptions('PhaseMargin', 60);
[C_pid1, info1] = pidtune(sys, 'PID', 200, opts);

Kp1 = C_pid1.Kp;
Ki1 = C_pid1.Ki;
Kd1 = C_pid1.Kd;

fprintf('Kp = %.4f\n', Kp1);
fprintf('Ki = %.4f\n', Ki1);
fprintf('Kd = %.4f\n', Kd1);
fprintf('Crossover freq: %.2f rad/s\n', info1.CrossoverFrequency);
fprintf('Phase margin:   %.2f deg\n', info1.PhaseMargin);

sys_cl1 = feedback(C_pid1 * sys, 1);
info_cl1 = stepinfo(sys_cl1);

fprintf('Rise time:      %.4f s\n', info_cl1.RiseTime);
fprintf('Settling time:  %.4f s\n', info_cl1.SettlingTime);
fprintf('Overshoot:      %.2f %%\n', info_cl1.Overshoot);

% ============================================================
% METHOD 2: Manual pole placement using Routh-Hurwitz
% ============================================================
fprintf('\n===== METHOD 2: Manual Pole Placement [-20, -30, -40] =====\n');

% Desired characteristic polynomial:
% (s+20)(s+30)(s+40) = s^3 + 90s^2 + 2600s + 24000
%
% Our characteristic equation (derived analytically):
% s^3 - 61.39*Kd*s^2 - (2452.5 + 61.39*Kp)*s - 61.39*Ki = 0
%
% Matching coefficients gives:

b_coeff = -2 * params.g / params.i0;   % B(2) = -61.3862

Kd2 = -90 / b_coeff;
Kp2 = (-2600 - 2452.5) / b_coeff;
Ki2 = -24000 / b_coeff;

% Note: 2452.5 = 2g/x0 = A(2,1)

fprintf('Kp = %.4f\n', Kp2);
fprintf('Ki = %.4f\n', Ki2);
fprintf('Kd = %.4f\n', Kd2);

% Verify closed-loop poles
C_pid2 = pid(Kp2, Ki2, Kd2);
sys_cl2 = feedback(C_pid2 * sys, 1);
poles_cl2 = pole(sys_cl2);

fprintf('Closed-loop poles:\n');
disp(poles_cl2);

info_cl2 = stepinfo(sys_cl2);
fprintf('Rise time:      %.4f s\n', info_cl2.RiseTime);
fprintf('Settling time:  %.4f s\n', info_cl2.SettlingTime);
fprintf('Overshoot:      %.2f %%\n', info_cl2.Overshoot);

% ============================================================
% Comparison plot
% ============================================================
figure('Name', 'PID Design Comparison', 'NumberTitle', 'off');
step(sys_cl1, sys_cl2, 2);
legend('Method 1: pidtune (BW=200)', 'Method 2: Pole Placement', ...
       'Location', 'best');
title('Closed-Loop Step Response: PID Design Comparison');
grid on;

% ============================================================
% Save best gains (Method 2 is guaranteed stable)
% ============================================================
Kp = Kp2; Ki = Ki2; Kd = Kd2;
save('pid_gains.mat', 'Kp', 'Ki', 'Kd', 'Kp1', 'Ki1', 'Kd1');
fprintf('\nGains saved to pid_gains.mat\n');