% design_pid_linear.m
%
% Design a PID controller for the linearized Maglev system using pidtune.
%
% Note: Ziegler-Nichols method is not directly applicable because the
% open-loop system is unstable. pidtune handles unstable plants natively.

clear; clc; close all;

% --- Load parameters and linearized matrices ---
run('init_params.m');

A = [0, 1;
     2 * params.g / params.x0, 0];
B = [0;
     -2 * params.g / params.i0];
C = [1, 0];
D = 0;

% --- Create state-space system ---
sys = ss(A, B, C, D);

% --- Design PID using pidtune ---
% Target bandwidth: 50 rad/s (must exceed unstable pole at ~49.5)
% Target phase margin: 60 degrees
opts = pidtuneOptions('PhaseMargin', 60);
[C_pid, info] = pidtune(sys, 'PID', 50, opts);

% --- Extract PID gains ---
Kp = C_pid.Kp;
Ki = C_pid.Ki;
Kd = C_pid.Kd;

% --- Display results ---
fprintf('\n===== PID Controller Design Results =====\n');
fprintf('Kp = %.4f\n', Kp);
fprintf('Ki = %.4f\n', Ki);
fprintf('Kd = %.4f\n', Kd);
fprintf('Crossover frequency: %.2f rad/s\n', info.CrossoverFrequency);
fprintf('Phase margin: %.2f degrees\n', info.PhaseMargin);

% --- Closed-loop step response ---
sys_cl = feedback(C_pid * sys, 1);

figure('Name', 'PID Closed-Loop Response', 'NumberTitle', 'off');
step(sys_cl, 2);   % simulate for 2 seconds
title('Closed-Loop Step Response with PID Controller');
grid on;

% --- Performance metrics ---
info_cl = stepinfo(sys_cl);

fprintf('\n===== Closed-Loop Performance =====\n');
fprintf('Rise time:        %.4f s\n', info_cl.RiseTime);
fprintf('Settling time:    %.4f s\n', info_cl.SettlingTime);
fprintf('Overshoot:        %.2f %%\n', info_cl.Overshoot);
fprintf('Peak value:       %.4f\n', info_cl.Peak);
fprintf('Steady-state:     %.4f\n', dcgain(sys_cl));

% --- Save gains to file for later use ---
save('pid_gains.mat', 'Kp', 'Ki', 'Kd');
fprintf('\nGains saved to pid_gains.mat\n');