%% design_afsmc.m
% Initial independent nonlinear validation of a minimal Adaptive Fuzzy-SMC.
%
% Required companion file:
%   afsmc_fuzzy_basis.m
%
% This script validates the controller with ode45 before Simulink work.

clear;
clc;
close all;

%% 1. Nominal plant and experiment
p.m = 0.1;
p.g = 9.81;
p.k = 6.146e-4;
p.x0 = 8e-3;
p.i0 = sqrt(p.m*p.g*p.x0^2/p.k);

p.x_ref = 8e-3;
p.x_init = 9e-3;
p.v_init = 0;
p.T_final = 2;

p.current_min = 0;
p.current_max = 1;

% The first validation uses the nominal actual plant.
plant.m = p.m;
plant.g = p.g;
plant.k = p.k;
plant.disturbance = 0;  % matched acceleration disturbance, m/s^2

%% 2. Initial AFSMC configuration
af.lambda = 50;
af.k_s = 1.0;
af.phi = 1e-4;
af.gamma = 1000;

af.e_scale = 1e-3;
af.s_scale = 5e-2;
af.centers = [-1, 0, 1];
af.mf_sigma = 0.6;

af.n_rules = 9;
af.theta_min = -6;
af.theta_max = 8;
af.theta_initial = zeros(af.n_rules,1);

fprintf('\n===== INITIAL ADAPTIVE FUZZY-SMC DESIGN =====\n');
fprintf('lambda:                 %.9g 1/s\n', af.lambda);
fprintf('residual gain k_s:      %.9g m/s^2\n', af.k_s);
fprintf('boundary layer phi:     %.9g m/s\n', af.phi);
fprintf('adaptation gain Gamma:  %.9g\n', af.gamma);
fprintf('number of fuzzy rules:  %d\n', af.n_rules);
fprintf('theta projection:       [%.6g, %.6g] m/s^2\n', ...
        af.theta_min, af.theta_max);

%% 3. Independent nonlinear simulation
X0 = [p.x_init; p.v_init; af.theta_initial];
t_span = [0, p.T_final];

solver_options = odeset( ...
    'RelTol', 1e-8, ...
    'AbsTol', 1e-10, ...
    'MaxStep', 1e-3);

[t, X] = ode45( ...
    @(time, state) afsmc_ode(time, state, p, plant, af), ...
    t_span, X0, solver_options);

x = X(:,1);
v = X(:,2);
theta_hat = X(:,3:end);

e = zeros(size(t));
s = zeros(size(t));
delta_hat = zeros(size(t));
i_cmd = zeros(size(t));
i = zeros(size(t));
accel_command = zeros(size(t));
radicand = zeros(size(t));
projection_active = false(size(t));
theta_dot_norm = zeros(size(t));

for n = 1:numel(t)
    [i_cmd(n), i(n), e(n), s(n), delta_hat(n), ...
     accel_command(n), radicand(n), theta_dot, projection_active(n)] = ...
        afsmc_control(x(n), v(n), theta_hat(n,:).', p, af);
    theta_dot_norm(n) = norm(theta_dot);
end

%% 4. Common nominal metrics
T = t(end)-t(1);
if T <= 0
    error('Simulation duration must be positive.');
end

info = stepinfo(x, t, p.x_ref, p.x_init, ...
                'SettlingTimeThreshold', 0.02);

steady_mask = t >= t(1)+0.90*T;
x_ss = mean(x(steady_mask));
e_ss_abs = mean(abs(e(steady_mask)));
i_ss = mean(i(steady_mask));
s_ss_abs = mean(abs(s(steady_mask)));

x_max = max(x);
x_min = min(x);
i_max = max(i);
i_min = min(i);

upper_sat = i >= p.current_max-1e-4;
lower_sat = i <= p.current_min+1e-4;
saturation_duration = trapz(t, double(upper_sat | lower_sat));
radicand_clip_duration = trapz(t, double(radicand < 0));
projection_duration = trapz(t, double(projection_active));

rms_current = sqrt(trapz(t, i.^2)/T);
rms_delta_i = sqrt(trapz(t, (i-p.i0).^2)/T);
control_energy = trapz(t, (i-p.i0).^2);
absolute_effort = trapz(t, abs(i-p.i0));
current_total_variation = sum(abs(diff(i)));

RMSE = sqrt(trapz(t, e.^2)/T);
MAE = trapz(t, abs(e))/T;
IAE = trapz(t, abs(e));
ISE = trapz(t, e.^2);
ITAE = trapz(t, t.*abs(e));

theta_min_measured = min(theta_hat(:));
theta_max_measured = max(theta_hat(:));
theta_final_norm = norm(theta_hat(end,:));
delta_hat_min = min(delta_hat);
delta_hat_max = max(delta_hat);

outside_boundary = find(abs(s) > af.phi);
if isempty(outside_boundary)
    reaching_time = 0;
elseif outside_boundary(end) == numel(t)
    reaching_time = NaN;
else
    reaching_time = t(outside_boundary(end)+1)-t(1);
end

%% 5. Validation checks
finite_check = all(isfinite( ...
    [t; x; v; e; s; delta_hat; i_cmd; i; radicand]));
positive_gap_check = all(x > 0);
tracking_check = e_ss_abs <= 1e-6;       % 0.001 mm
sliding_check = abs(s(end)) <= af.phi;
current_limit_check = ...
    all(i >= p.current_min-1e-10) && ...
    all(i <= p.current_max+1e-10);
raw_current_check = ...
    all(i_cmd >= p.current_min-1e-10) && ...
    all(i_cmd <= p.current_max+1e-10);
radicand_check = min(radicand) >= -1e-10;
parameter_bound_check = ...
    theta_min_measured >= af.theta_min-1e-3 && ...
    theta_max_measured <= af.theta_max+1e-3;

overall_pass = ...
    finite_check && positive_gap_check && tracking_check && ...
    sliding_check && current_limit_check && raw_current_check && radicand_check && ...
    parameter_bound_check;

%% 6. Display results
fprintf('\n=================================================\n');
fprintf('AFSMC PERFORMANCE - INITIAL NOMINAL ODE MODEL\n');
fprintf('=================================================\n');
fprintf('Initial position:       %.9f mm\n', 1000*x(1));
fprintf('Reference position:     %.9f mm\n', 1000*p.x_ref);
fprintf('Simulation duration:    %.9f s\n', T);

fprintf('\nTime-domain metrics:\n');
fprintf('Rise time:              %.9g s\n', info.RiseTime);
fprintf('Settling time:          %.9g s\n', info.SettlingTime);
fprintf('Overshoot:              %.9g %%\n', info.Overshoot);
fprintf('Steady-state position:  %.9f mm\n', 1000*x_ss);
fprintf('Absolute steady error:  %.9e mm\n', 1000*e_ss_abs);
fprintf('Maximum position:       %.9f mm\n', 1000*x_max);
fprintf('Minimum position:       %.9f mm\n', 1000*x_min);

fprintf('\nSliding and fuzzy estimator:\n');
fprintf('Initial |s|:            %.9e m/s\n', abs(s(1)));
fprintf('Final |s|:              %.9e m/s\n', abs(s(end)));
fprintf('Steady mean |s|:        %.9e m/s\n', s_ss_abs);
fprintf('Reaching time:          %.9g s\n', reaching_time);
fprintf('Estimated Delta range:  [%.9f, %.9f] m/s^2\n', ...
        delta_hat_min, delta_hat_max);
fprintf('Theta measured range:   [%.9f, %.9f] m/s^2\n', ...
        theta_min_measured, theta_max_measured);
fprintf('Final theta norm:       %.9f\n', theta_final_norm);
fprintf('Projection duration:    %.9g s\n', projection_duration);

fprintf('\nPhysical current and feasibility:\n');
fprintf('Maximum raw command:    %.9f A\n', max(i_cmd));
fprintf('Minimum raw command:    %.9f A\n', min(i_cmd));
fprintf('Maximum applied current %.9f A\n', i_max);
fprintf('Minimum applied current %.9f A\n', i_min);
fprintf('Steady-state current:   %.9f A\n', i_ss);
fprintf('Saturation duration:    %.9g s\n', saturation_duration);
fprintf('Minimum radicand:       %.9e A^2\n', min(radicand));
fprintf('Radicand-clip duration: %.9g s\n', radicand_clip_duration);

fprintf('\nControl effort:\n');
fprintf('RMS physical current:   %.9g A\n', rms_current);
fprintf('RMS delta-current:      %.9g A\n', rms_delta_i);
fprintf('Control energy:         %.9e A^2*s\n', control_energy);
fprintf('Absolute effort:        %.9e A*s\n', absolute_effort);
fprintf('Current total variation %.9e A\n', current_total_variation);

fprintf('\nError indices:\n');
fprintf('RMSE:                   %.9e mm\n', 1000*RMSE);
fprintf('MAE:                    %.9e mm\n', 1000*MAE);
fprintf('IAE:                    %.9e m*s\n', IAE);
fprintf('ISE:                    %.9e m^2*s\n', ISE);
fprintf('ITAE:                   %.9e m*s^2\n', ITAE);

fprintf('\nValidation checks:\n');
fprintf('Finite signals:         %s\n', pass_fail(finite_check));
fprintf('Positive gap:           %s\n', pass_fail(positive_gap_check));
fprintf('Tracking:               %s\n', pass_fail(tracking_check));
fprintf('Sliding condition:      %s\n', pass_fail(sliding_check));
fprintf('Applied current limits: %s\n', pass_fail(current_limit_check));
fprintf('Raw current limits:     %s\n', pass_fail(raw_current_check));
fprintf('Radicand feasibility:   %s\n', pass_fail(radicand_check));
fprintf('Parameter bounds:       %s\n', pass_fail(parameter_bound_check));
fprintf('Overall nominal Gate:   %s\n', pass_fail(overall_pass));

%% 7. Save controller and results
afsmc_final = struct();
afsmc_final.controller_type = ...
    'Adaptive Fuzzy-SMC with 3x3 Gaussian TSK estimator';
afsmc_final.plant_nominal = p;
afsmc_final.configuration = af;
afsmc_final.metrics.rise_time = info.RiseTime;
afsmc_final.metrics.settling_time = info.SettlingTime;
afsmc_final.metrics.overshoot = info.Overshoot;
afsmc_final.metrics.e_ss_abs = e_ss_abs;
afsmc_final.metrics.RMSE = RMSE;
afsmc_final.metrics.MAE = MAE;
afsmc_final.metrics.IAE = IAE;
afsmc_final.metrics.ISE = ISE;
afsmc_final.metrics.ITAE = ITAE;
afsmc_final.metrics.i_max = i_max;
afsmc_final.metrics.i_min = i_min;
afsmc_final.metrics.saturation_duration = saturation_duration;
afsmc_final.metrics.control_energy = control_energy;
afsmc_final.metrics.current_total_variation = current_total_variation;
afsmc_final.validation.nominal_gate_pass = overall_pass;
afsmc_final.validation.finite = finite_check;
afsmc_final.validation.positive_gap = positive_gap_check;
afsmc_final.validation.tracking = tracking_check;
afsmc_final.validation.sliding = sliding_check;
afsmc_final.validation.current_limits = current_limit_check;
afsmc_final.validation.raw_current_limits = raw_current_check;
afsmc_final.validation.radicand = radicand_check;
afsmc_final.validation.parameter_bounds = parameter_bound_check;

save('afsmc_initial_design.mat', ...
     'afsmc_final', 'p', 'plant', 'af', ...
     't', 'x', 'v', 'e', 's', 'theta_hat', 'delta_hat', ...
     'i_cmd', 'i', 'accel_command', 'radicand', ...
     'projection_active', 'theta_dot_norm');

fprintf('\nInitial AFSMC design saved to:\n');
fprintf('%s\n', fullfile(pwd, 'afsmc_initial_design.mat'));

%% 8. Plots
figure('Name', 'Initial Adaptive Fuzzy-SMC Validation', 'Color', 'w');
tiledlayout(3,2, 'Padding', 'compact', 'TileSpacing', 'compact');

nexttile;
plot(t, 1000*x, 'LineWidth', 1.2); hold on;
yline(1000*p.x_ref, '--r', 'x_{ref}');
grid on;
xlabel('Time (s)');
ylabel('Position (mm)');
title('Position response');

nexttile;
plot(t, 1000*e, 'LineWidth', 1.2);
grid on;
xlabel('Time (s)');
ylabel('Error (mm)');
title('Tracking error');

nexttile;
plot(t, s, 'LineWidth', 1.2); hold on;
yline(af.phi, ':r', '+phi');
yline(-af.phi, ':r', '-phi');
grid on;
xlabel('Time (s)');
ylabel('s (m/s)');
title('Sliding variable');

nexttile;
plot(t, i_cmd, '--', 'LineWidth', 1.0); hold on;
plot(t, i, 'LineWidth', 1.2);
yline(p.current_max, ':r');
yline(p.current_min, ':k');
grid on;
xlabel('Time (s)');
ylabel('Current (A)');
title('Raw and applied current');
legend('i_{cmd}', 'i', 'Location', 'best');

nexttile;
plot(t, delta_hat, 'LineWidth', 1.2);
grid on;
xlabel('Time (s)');
ylabel('Estimated Delta (m/s^2)');
title('Fuzzy uncertainty estimate');

nexttile;
plot(t, theta_hat, 'LineWidth', 0.9);
grid on;
xlabel('Time (s)');
ylabel('Consequent parameters');
title('Adaptive fuzzy parameters');

%% Local functions
function dX = afsmc_ode(~, X, p, plant, af)
    x = X(1);
    v = X(2);
    theta_hat = X(3:end);

    if x <= 0
        error('Position reached x <= 0; model left its valid range.');
    end

    [~, i, ~, ~, ~, ~, ~, theta_dot] = ...
        afsmc_control(x, v, theta_hat, p, af);

    acceleration = ...
        plant.g ...
        - (plant.k/plant.m)*(i^2/x^2) ...
        + plant.disturbance;

    dX = [v; acceleration; theta_dot];
end

function [i_cmd, i, e, s, delta_hat, accel_command, ...
          radicand, theta_dot, projection_active] = ...
          afsmc_control(x, v, theta_hat, p, af)

    e = x-p.x_ref;
    s = v+af.lambda*e;
    sat_s = min(max(s/af.phi, -1), 1);

    xi = afsmc_fuzzy_basis(e, s, af);
    delta_hat = theta_hat.'*xi;

    accel_command = ...
        p.g + af.lambda*v + delta_hat + af.k_s*sat_s;

    radicand = (p.m*x^2/p.k)*accel_command;
    i_cmd = sqrt(max(radicand, 0));
    i = min(max(i_cmd, p.current_min), p.current_max);

    theta_dot_raw = af.gamma*xi*s;
    theta_dot = theta_dot_raw;

    lower_block = ...
        theta_hat <= af.theta_min & theta_dot_raw < 0;
    upper_block = ...
        theta_hat >= af.theta_max & theta_dot_raw > 0;

    theta_dot(lower_block | upper_block) = 0;
    projection_active = any(lower_block | upper_block);
end

function text = pass_fail(condition)
    if condition
        text = 'PASS';
    else
        text = 'FAIL';
    end
end
