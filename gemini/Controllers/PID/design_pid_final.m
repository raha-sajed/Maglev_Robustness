%% design_pid_final.m
% Final PID design and verification for the Maglev system

clear;
clc;

%% Resolve project paths
this_file = mfilename('fullpath');
pid_folder = fileparts(this_file);
controllers_folder = fileparts(pid_folder);
project_root = fileparts(controllers_folder);

model_folder = fullfile(project_root, 'Model');
init_file = fullfile(model_folder, 'init_params.m');

if ~isfile(init_file)
    error('init_params.m not found at:\n%s', init_file);
end

%% Load plant parameters
run(init_file);
%% Linearized plant
A = [0, 1;
     2*params.g/params.x0, 0];

B = [0;
    -2*params.g/params.i0];

C = [1, 0];
D = 0;

sys = ss(A, B, C, D);

%% PID tuning targets
target_BW = 150;       % Target bandwidth [rad/s]
target_PM = 80;        % Target phase margin [deg]

opts = pidtuneOptions('PhaseMargin', target_PM);

% Initial filtered PID design
[C_tuned, tune_info] = pidtune( ...
    sys, 'PIDF', target_BW, opts);

%% Extract tuned gains
Kp = C_tuned.Kp;
Ki = C_tuned.Ki;
Kd = C_tuned.Kd;

%% Final manually validated derivative filter
N_pid = 1000;
Tf_final = 1/N_pid;

% Actual controller implemented in Simulink
C_final = pid(Kp, Ki, Kd, Tf_final);

%% Anti-windup and actuator settings
Kb = 20;

current_min = 0;
current_max = 1;

delta_i_min = current_min - params.i0;
delta_i_max = current_max - params.i0;

%% Verify the actual implemented controller
sys_cl_final = feedback(C_final*sys, 1);

closed_loop_poles = pole(sys_cl_final);
stable_linear = isstable(sys_cl_final);

[GM, PM, Wcg, Wcp] = margin(C_final*sys);

%% Display results
fprintf('\n===== Final PID Controller =====\n');

fprintf('Kp = %.10f\n', Kp);
fprintf('Ki = %.10f\n', Ki);
fprintf('Kd = %.10f\n', Kd);
fprintf('N  = %.4f\n', N_pid);
fprintf('Tf = %.8e s\n', Tf_final);
fprintf('Kb = %.4f\n', Kb);

fprintf('\nCurrent limits:\n');
fprintf('Physical current: [%.4f, %.4f] A\n', ...
    current_min, current_max);

fprintf('PID delta-current: [%.6f, %.6f] A\n', ...
    delta_i_min, delta_i_max);

fprintf('\nActual closed-loop poles:\n');
disp(closed_loop_poles);

fprintf('Actual phase margin: %.4f deg\n', PM);
fprintf('Actual gain margin:  %.4f\n', GM);
fprintf('Actual phase crossover: %.4f rad/s\n', Wcp);

if stable_linear
    fprintf('RESULT: Actual final PID is linearly stable.\n');
else
    error('Actual final PID is linearly unstable.');
end

%% Final controller structure
pid_final = struct();

pid_final.Kp = Kp;
pid_final.Ki = Ki;
pid_final.Kd = Kd;
pid_final.N = N_pid;
pid_final.Tf = Tf_final;
pid_final.Kb = Kb;

pid_final.current_min = current_min;
pid_final.current_max = current_max;

pid_final.delta_i_min = delta_i_min;
pid_final.delta_i_max = delta_i_max;

pid_final.target_BW = target_BW;
pid_final.target_PM = target_PM;

pid_final.closed_loop_poles = closed_loop_poles;
pid_final.actual_phase_margin = PM;
pid_final.actual_gain_margin = GM;

%% Save final controller
pid_final_file = fullfile(pid_folder, 'pid_final.mat');

save(pid_final_file, ...
    'pid_final', ...
    'Kp', 'Ki', 'Kd', 'N_pid', 'Kb', ...
    'current_min', 'current_max', ...
    'delta_i_min', 'delta_i_max', ...
    'Tf_final');

fprintf('Final PID saved to:\n%s\n', pid_final_file);