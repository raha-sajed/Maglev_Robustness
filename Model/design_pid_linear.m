% design_pid_linear.m (Final Revised)
%
% Design PID for linearized Maglev system using two methods:
%   Method 1: pidtune (BW = 200 rad/s, PM = 75 deg)
%   Method 2: Manual pole placement at [-20, -30, -40]
%
% Corrected sign convention for pole placement formulas.

clear; clc; close all;

% --- Load parameters and linearized matrices ---
run('init_params.m');

A = [0, 1;
     2 * params.g / params.x0, 0];
B = [0;
     -2 * params.g / params.i0];
C = [1, 0];
D = 0;

A21 = A(2,1);   % 2g/x0 = 2452.5
b   = B(2);     % -2g/i0 = -61.3862

sys = ss(A, B, C, D);

% ============================================================
% METHOD 1: pidtune
% ============================================================
fprintf('\n===== METHOD 1: pidtune (BW = 200 rad/s, PM = 75 deg) =====\n');

opts = pidtuneOptions('PhaseMargin', 75);
[C_pid1, info1] = pidtune(sys, 'PID', 200, opts);

Kp1 = C_pid1.Kp; Ki1 = C_pid1.Ki; Kd1 = C_pid1.Kd;
fprintf('Kp = %.4f  |  Ki = %.4f  |  Kd = %.4f\n', Kp1, Ki1, Kd1);
fprintf('Crossover: %.2f rad/s  |  PM: %.2f deg\n', ...
        info1.CrossoverFrequency, info1.PhaseMargin);

sys_cl1 = feedback(C_pid1 * sys, 1);
info_cl1 = stepinfo(sys_cl1);
fprintf('Rise time = %.4f s | Settling = %.4f s | Overshoot = %.2f %%\n', ...
    info_cl1.RiseTime, info_cl1.SettlingTime, info_cl1.Overshoot);

% ============================================================
% METHOD 2: Pole Placement [-20, -30, -40]
% ============================================================
fprintf('\n===== METHOD 2: Pole Placement [-20, -30, -40] =====\n');

% Desired characteristic polynomial:
% (s+20)(s+30)(s+40) = s^3 + 90s^2 + 2600s + 24000
%
% Our closed-loop char. eq.:  s^3 + b*Kd*s^2 + (b*Kp - A21)*s + b*Ki = 0
% Match coefficients:
Kd2 = 90 / b;
Kp2 = (2600 + A21) / b;
Ki2 = 24000 / b;

fprintf('Kp = %.4f  |  Ki = %.4f  |  Kd = %.4f\n', Kp2, Ki2, Kd2);

% Verify closed-loop poles
C_pid2 = pid(Kp2, Ki2, Kd2);
sys_cl2 = feedback(C_pid2 * sys, 1);
poles_cl2 = sort(pole(sys_cl2), 'descend');

fprintf('Closed-loop poles:\n');
fprintf('  %.4f\n  %.4f\n  %.4f\n', poles_cl2(1), poles_cl2(2), poles_cl2(3));

info_cl2 = stepinfo(sys_cl2);
fprintf('Rise time = %.4f s | Settling = %.4f s | Overshoot = %.2f %%\n', ...
    info_cl2.RiseTime, info_cl2.SettlingTime, info_cl2.Overshoot);

% ============================================================
% Comparison plot
% ============================================================
figure('Name', 'PID Design Comparison', 'NumberTitle', 'off');
step(sys_cl1, sys_cl2, 1);
legend('Method 1: pidtune (BW=200, PM=75)', ...
       'Method 2: Pole Placement [-20,-30,-40]', ...
       'Location', 'southeast');
title('Closed-Loop Step Response: PID Design Comparison');
grid on;

% ============================================================
% Save both sets of gains
% ============================================================
Kp = Kp2; Ki = Ki2; Kd = Kd2;   % default: Method 2 (smoother)
save('pid_gains.mat', 'Kp', 'Ki', 'Kd', 'Kp1', 'Ki1', 'Kd1', 'Kp2', 'Ki2', 'Kd2');
fprintf('\nGains saved to pid_gains.mat\n');
