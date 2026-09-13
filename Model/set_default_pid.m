% set_default_pid.m
% Sets the default PID gains for subsequent phases.

clear; clc;

load('pid_gains.mat');

% Choose Method 1 (pidtune) as default: lower overshoot, faster response
Kp = Kp1;
Ki = Ki1;
Kd = Kd1;

fprintf('Default PID gains set:\n');
fprintf('  Kp = %.4f\n', Kp);
fprintf('  Ki = %.4f\n', Ki);
fprintf('  Kd = %.4f\n', Kd);