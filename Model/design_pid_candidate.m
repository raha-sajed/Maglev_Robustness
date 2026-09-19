%% design_pid_candidate.m
% Candidate PID tuning for nonlinear Maglev validation

clear;
clc;

run('init_params.m');

A = [0, 1;
     2*params.g/params.x0, 0];

B = [0;
    -2*params.g/params.i0];

C = [1, 0];
D = 0;

sys = ss(A, B, C, D);

%% Tuning targets
target_BW = 150;     % rad/s
target_PM = 80;      % degrees

opts = pidtuneOptions('PhaseMargin', target_PM);
[C_pid, info] = pidtune(sys, 'PID', target_BW, opts);

%% Extract all controller parameters
Kp = C_pid.Kp;
Ki = C_pid.Ki;
Kd = C_pid.Kd;
Tf = C_pid.Tf;

if Tf > 0
    N_pid = 1/Tf;
else
    N_pid = 100;
end

fprintf('\n===== Candidate PID =====\n');
fprintf('Target BW = %.2f rad/s\n', target_BW);
fprintf('Target PM = %.2f deg\n', target_PM);
fprintf('Kp = %.6f\n', Kp);
fprintf('Ki = %.6f\n', Ki);
fprintf('Kd = %.6f\n', Kd);
fprintf('Tf = %.8f s\n', Tf);
fprintf('N  = %.4f\n', N_pid);
fprintf('Achieved crossover = %.2f rad/s\n', ...
    info.CrossoverFrequency);
fprintf('Achieved PM = %.2f deg\n', info.PhaseMargin);

%% Check linear closed-loop stability
sys_cl = feedback(C_pid*sys, 1);
closed_loop_poles = pole(sys_cl);

disp('Closed-loop poles:');
disp(closed_loop_poles);

if all(real(closed_loop_poles) < 0)
    fprintf('Linear closed loop is stable.\n');
else
    warning('Linear closed loop is unstable.');
end

%% Save candidate
save('pid_candidate.mat', ...
    'Kp', 'Ki', 'Kd', 'Tf', 'N_pid', ...
    'target_BW', 'target_PM');

fprintf('Candidate saved to pid_candidate.mat\n');