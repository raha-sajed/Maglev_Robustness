%% design_lqi.m
% Augmented LQR with integral action for the linearized Maglev model
%
% Control law:
%
%   delta_i = -K_aug * [delta_x1; delta_x2; z]
%
% where:
%
%   delta_x1 = x - x0
%   delta_x2 = velocity
%   dz/dt    = delta_x1
%
% Physical current:
%
%   i = i0 + delta_i

clear;
clc;
close all;

%% ------------------------------------------------------------------------
% 1. Project paths and nominal parameters
% -------------------------------------------------------------------------

this_file = mfilename('fullpath');
lqi_folder = fileparts(this_file);
controllers_folder = fileparts(lqi_folder);
project_root = fileparts(controllers_folder);
model_folder = fullfile(project_root, 'Model');

% Load nominal parameters
run(fullfile(model_folder, 'init_params.m'));

fprintf('All nominal plant parameters loaded.\n');
fprintf('Equilibrium position: %.3f mm\n', params.x0 * 1000);
fprintf('Equilibrium current:  %.6f A\n\n', params.i0);

% Current limits
if isfield(params, 'current_min')
    current_min = params.current_min;
else
    current_min = 0;
end

if isfield(params, 'current_max')
    current_max = params.current_max;
else
    current_max = 1;
end

%% ------------------------------------------------------------------------
% 2. Linearized Maglev model
% -------------------------------------------------------------------------

A = [0, 1;
     2 * params.g / params.x0, 0];

B = [0;
    -2 * params.g / params.i0];

C = [1, 0];

D = 0;

fprintf('Linearized model:\n');
disp('A = ');
disp(A);

disp('B = ');
disp(B);

fprintf('Open-loop eigenvalues:\n');
disp(eig(A));

%% ------------------------------------------------------------------------
% 3. Augmented system with integral action
% -------------------------------------------------------------------------
%
% Augmented state:
%
%   x_aug = [delta_x1; delta_x2; z]
%
% Integral state:
%
%   dz/dt = delta_x1
%
% Therefore:
%
%   A_aug = [A  0;
%            C  0]
%
%   B_aug = [B;
%            0]

A_aug = [A, zeros(2, 1);
         C, 0];

B_aug = [B;
         0];

fprintf('\n--- Augmented system eigenvalues ---\n');
disp(eig(A_aug));

%% ------------------------------------------------------------------------
% 4. LQI weighting matrices
% -------------------------------------------------------------------------

% State weights:
% Q(1,1): position error
% Q(2,2): velocity
% Q(3,3): integral error
%
% The value 1e6 provides strong steady-state error rejection.
% If the response becomes too aggressive in nonlinear simulation,
% reduce Q(3,3) to 1e5 or 1e4.

Q = diag([1e4, 100, 1e6]);

% Control effort weight
R = 1;

% Check positive definiteness
if any(eig(Q) <= 0)
    error('Q must be positive definite.');
end

if R <= 0
    error('R must be positive.');
end

%% ------------------------------------------------------------------------
% 5. LQI gain calculation
% -------------------------------------------------------------------------

[K_aug, S, closed_loop_poles] = lqr(A_aug, B_aug, Q, R);

K1 = K_aug(1);
K2 = K_aug(2);
K3 = K_aug(3);

fprintf('\n===== LQI Controller =====\n');
fprintf('K1 = %.8f\n', K1);
fprintf('K2 = %.8f\n', K2);
fprintf('K3 = %.8f\n', K3);

fprintf('\nClosed-loop poles:\n');
disp(closed_loop_poles);

if any(real(closed_loop_poles) >= 0)
    warning('The augmented closed-loop system is not asymptotically stable.');
else
    fprintf('Closed-loop stability check: PASS\n');
end

%% ------------------------------------------------------------------------
% 6. Initial condition and simulation settings
% -------------------------------------------------------------------------

x_equilibrium = params.x0;
x_initial = 0.009;
velocity_initial = 0;

delta_x_initial = x_initial - x_equilibrium;

simulation_time = 2;
sample_time = 1e-4;
t = 0:sample_time:simulation_time;

% Integral-state initial condition
z_initial = 0;

% Augmented initial state
x_aug_initial = [
    delta_x_initial;
    velocity_initial;
    z_initial
];

%% ------------------------------------------------------------------------
% 7. Linear closed-loop simulation
% -------------------------------------------------------------------------

A_closed = A_aug - B_aug * K_aug;

% No external input; response is caused by the initial condition
sys_closed = ss(A_closed, zeros(3, 1), [1, 0, 0], 0);

[y_delta, t, x_aug] = initial(sys_closed, x_aug_initial, t);

% Convert perturbation position to physical position
position = y_delta + x_equilibrium;

% Calculate control perturbation:
%
%   delta_i = -K_aug * x_aug
%
delta_i = -(x_aug * K_aug.');

% Convert to physical current
current = params.i0 + delta_i;

%% ------------------------------------------------------------------------
% 8. Current-limit checks
% -------------------------------------------------------------------------

current_above_limit = current > current_max;
current_below_limit = current < current_min;
current_outside_limits = current_above_limit | current_below_limit;

saturation_duration = sum(current_outside_limits) * sample_time;

if any(current_outside_limits)
    fprintf('\nWARNING: The unconstrained linear LQI response exceeds current limits.\n');
    fprintf('Saturation duration: %.6f s\n', saturation_duration);
else
    fprintf('\nCurrent-limit check: PASS\n');
    fprintf('No current saturation in the linear nominal simulation.\n');
end

%% ------------------------------------------------------------------------
% 9. Performance metrics
% -------------------------------------------------------------------------

reference_position = x_equilibrium;

% Step-response metrics
info = stepinfo( ...
    position, ...
    t, ...
    reference_position, ...
    x_initial, ...
    'SettlingTimeThreshold', 0.02);

% Steady-state values
steady_state_position = position(end);
steady_state_current = current(end);

steady_state_error = reference_position - steady_state_position;

% Position metrics
maximum_position = max(position);
minimum_position = min(position);

% Current metrics
maximum_current = max(current);
minimum_current = min(current);
rms_current = sqrt(mean(current.^2));

% Control effort metrics
control_energy = trapz(t, delta_i.^2);
absolute_control_effort = trapz(t, abs(delta_i));

% Error metrics
position_error = reference_position - position;

IAE = trapz(t, abs(position_error));
ISE = trapz(t, position_error.^2);
ITAE = trapz(t, t .* abs(position_error));

%% ------------------------------------------------------------------------
% 10. Print results
% -------------------------------------------------------------------------

fprintf('\n===============================================\n');
fprintf('        LQI PERFORMANCE - LINEAR MODEL\n');
fprintf('===============================================\n');

fprintf('Rise time:              %.6f s\n', info.RiseTime);
fprintf('Settling time:          %.6f s\n', info.SettlingTime);
fprintf('Overshoot:              %.4f %%\n', info.Overshoot);
fprintf('Steady-state position:  %.6f m (%.4f mm)\n', ...
    steady_state_position, steady_state_position * 1000);
fprintf('Steady-state error:     %.6e m (%.6e mm)\n', ...
    steady_state_error, steady_state_error * 1000);

fprintf('\nPosition limits:\n');
fprintf('Maximum position:       %.6f mm\n', maximum_position * 1000);
fprintf('Minimum position:       %.6f mm\n', minimum_position * 1000);

fprintf('\nPhysical current:\n');
fprintf('Maximum current:        %.6f A\n', maximum_current);
fprintf('Minimum current:        %.6f A\n', minimum_current);
fprintf('Steady-state current:   %.6f A\n', steady_state_current);
fprintf('RMS current:            %.6f A\n', rms_current);

fprintf('\nControl effort:\n');
fprintf('Control energy:         %.6e\n', control_energy);
fprintf('Absolute effort:        %.6e\n', absolute_control_effort);
fprintf('Saturation duration:    %.6f s\n', saturation_duration);

fprintf('\nError indices:\n');
fprintf('IAE:                    %.6e\n', IAE);
fprintf('ISE:                    %.6e\n', ISE);
fprintf('ITAE:                   %.6e\n', ITAE);

%% ------------------------------------------------------------------------
% 11. Plot position and current
% -------------------------------------------------------------------------

figure( ...
    'Name', 'LQI Nominal Linear Validation', ...
    'NumberTitle', 'off', ...
    'Color', 'w');

% Position response
subplot(2, 1, 1);

h_position = plot( ...
    t, ...
    position * 1000, ...
    'b-', ...
    'LineWidth', 1.8);

hold on;

h_reference = yline( ...
    reference_position * 1000, ...
    'r--', ...
    'LineWidth', 1.2);

grid on;

xlabel('Time (s)');
ylabel('Position (mm)');
title('LQI Position Response - Linear Model');

% Use handles to avoid MATLAB interpreting "Position"
% as a legend property name.
legend( ...
    [h_position, h_reference], ...
    {'Position', 'Reference'}, ...
    'Location', 'best');

% Current response
subplot(2, 1, 2);

h_current = plot( ...
    t, ...
    current, ...
    'b-', ...
    'LineWidth', 1.8);

hold on;

h_upper_limit = yline( ...
    current_max, ...
    'r--', ...
    'LineWidth', 1.2);

h_lower_limit = yline( ...
    current_min, ...
    'k--', ...
    'LineWidth', 1.2);

grid on;

xlabel('Time (s)');
ylabel('Current (A)');
title('Physical Current');

legend( ...
    [h_current, h_upper_limit, h_lower_limit], ...
    {'Current', 'Upper limit', 'Lower limit'}, ...
    'Location', 'best');

%% ------------------------------------------------------------------------
% 12. Save final LQI controller and validation results
% -------------------------------------------------------------------------

lqi_final = struct();

% Controller information
lqi_final.controller_type = 'LQI';
lqi_final.description = ...
    'Augmented LQR with integral action for the linearized Maglev model';

% Nominal parameters
lqi_final.x0 = params.x0;
lqi_final.i0 = params.i0;
lqi_final.current_min = current_min;
lqi_final.current_max = current_max;

% State-space matrices
lqi_final.A = A;
lqi_final.B = B;
lqi_final.C = C;
lqi_final.D = D;

% Augmented model
lqi_final.A_aug = A_aug;
lqi_final.B_aug = B_aug;

% Controller design
lqi_final.Q = Q;
lqi_final.R = R;
lqi_final.K_aug = K_aug;
lqi_final.K1 = K1;
lqi_final.K2 = K2;
lqi_final.K3 = K3;
lqi_final.S = S;
lqi_final.closed_loop_poles = closed_loop_poles;

% Simulation settings
lqi_final.initial_position = x_initial;
lqi_final.initial_velocity = velocity_initial;
lqi_final.simulation_time = simulation_time;
lqi_final.sample_time = sample_time;

% Performance metrics
lqi_final.metrics.rise_time = info.RiseTime;
lqi_final.metrics.settling_time = info.SettlingTime;
lqi_final.metrics.overshoot = info.Overshoot;
lqi_final.metrics.steady_state_position = steady_state_position;
lqi_final.metrics.steady_state_error = steady_state_error;
lqi_final.metrics.maximum_position = maximum_position;
lqi_final.metrics.minimum_position = minimum_position;
lqi_final.metrics.maximum_current = maximum_current;
lqi_final.metrics.minimum_current = minimum_current;
lqi_final.metrics.steady_state_current = steady_state_current;
lqi_final.metrics.rms_current = rms_current;
lqi_final.metrics.control_energy = control_energy;
lqi_final.metrics.absolute_control_effort = absolute_control_effort;
lqi_final.metrics.saturation_duration = saturation_duration;
lqi_final.metrics.IAE = IAE;
lqi_final.metrics.ISE = ISE;
lqi_final.metrics.ITAE = ITAE;

% Save controller
save( ...
    fullfile(lqi_folder, 'lqi_final.mat'), ...
    'lqi_final');

fprintf('\nLQI controller and nominal results saved to:\n');
fprintf('%s\n', fullfile(lqi_folder, 'lqi_final.mat'));