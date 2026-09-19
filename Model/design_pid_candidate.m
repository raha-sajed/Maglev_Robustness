%% design_pid_candidate.m
% Filtered PID candidate for nonlinear Maglev model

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
target_BW = 150;   % rad/s
target_PM = 80;    % degrees

opts = pidtuneOptions('PhaseMargin', target_PM);

% Use PIDF, not PID, to design derivative filter
[C_pid, info] = pidtune(sys, 'PIDF', target_BW, opts);

%% Extract controller parameters
Kp = C_pid.Kp;
Ki = C_pid.Ki;
Kd = C_pid.Kd;
Tf = C_pid.Tf;

if Tf > 0
    N_pid = 1/Tf;
else
    N_pid = NaN;
end
%% Initial conditions

x_pos_init = 0.009;     % Initial position, scalar
v_init     = 0;         % Initial velocity, scalar

% Plant state vector
state_init = [x_pos_init; v_init];

% Initial scalar tracking error
e_init = params.x0 - x_pos_init;

% Selected derivative filter coefficient
N_pid = 1000;

% Scalar filter initial condition
filter_ic = Kd * N_pid * e_init;

fprintf('x_pos_init size: %s\n', mat2str(size(x_pos_init)));
fprintf('e_init size:     %s\n', mat2str(size(e_init)));
fprintf('filter_ic size:  %s\n', mat2str(size(filter_ic)));
fprintf('filter_ic value: %.6f\n', filter_ic);
%% Closed-loop verification
sys_cl = feedback(C_pid*sys, 1);
closed_loop_poles = pole(sys_cl);
stable_linear = isstable(sys_cl);
valid_PM = isfinite(info.PhaseMargin);

%% Display results
fprintf('\n===== Filtered PID Candidate =====\n');
fprintf('Target BW = %.2f rad/s\n', target_BW);
fprintf('Target PM = %.2f deg\n', target_PM);

fprintf('\nController parameters:\n');
fprintf('Kp = %.8f\n', Kp);
fprintf('Ki = %.8f\n', Ki);
fprintf('Kd = %.8f\n', Kd);
fprintf('Tf = %.10f s\n', Tf);
fprintf('N  = %.4f rad/s\n', N_pid);

fprintf('\nTuning results:\n');
fprintf('Achieved crossover = %.4f rad/s\n', ...
    info.CrossoverFrequency);
fprintf('Achieved PM = %.4f deg\n', ...
    info.PhaseMargin);

fprintf('\nClosed-loop poles:\n');
disp(closed_loop_poles);

%% Accept or reject candidate
if stable_linear && valid_PM
    fprintf('RESULT: Candidate is linearly stable and valid.\n');

    save('pid_candidate.mat', ...
        'Kp', 'Ki', 'Kd', 'Tf', 'N_pid', ...
        'target_BW', 'target_PM', ...
        'closed_loop_poles');

    fprintf('Candidate saved to pid_candidate.mat\n');
else
    fprintf('RESULT: Candidate REJECTED.\n');

    if ~stable_linear
        fprintf('- Closed-loop system is unstable.\n');
    end

    if ~valid_PM
        fprintf('- Achieved phase margin is undefined.\n');
    end

    warning('PID candidate was not saved.');
end