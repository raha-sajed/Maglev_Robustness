%% set_default_pid.m
% Load final validated PID controller

load('pid_final.mat');

fprintf('\n===== Final PID Loaded =====\n');
fprintf('Kp = %.10f\n', Kp);
fprintf('Ki = %.10f\n', Ki);
fprintf('Kd = %.10f\n', Kd);
fprintf('N  = %.4f\n', N_pid);
fprintf('Kb = %.4f\n', Kb);
fprintf('Current limits: [%.2f, %.2f] A\n', ...
    current_min, current_max);
run('Controllers/PID/setup_pid_simulation.m');
open_system('Controllers/PID/pid_simulink_nonlinear.slx');
out = sim('pid_simulink_nonlinear');
