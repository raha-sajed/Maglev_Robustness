%% design_afsmc.m
% Cascaded Adaptive Fuzzy-SMC (Outer Position Loop) + PI (Inner Current Loop)
% Nominal design and 3rd-order nonlinear Quanser Maglev validation.
%
% Required companion file:
%   afsmc_fuzzy_basis.m

clear;
clc;
close all;

%% 1. Resolve paths and load nominal Quanser parameters
this_file          = mfilename('fullpath');
afsmc_folder       = fileparts(this_file);
controllers_folder = fileparts(afsmc_folder);
project_root       = fileparts(controllers_folder);
model_folder       = fullfile(project_root, 'Model');
init_file          = fullfile(model_folder, 'init_params.m');

if ~isfile(init_file)
    error('init_params.m not found at:\n%s', init_file);
end

run(init_file);
p = params;

current_min = p.current_min;
current_max = p.current_max;
voltage_min = p.voltage_min;
voltage_max = p.voltage_max;

%% 2. Inner Current-Loop PI Gains (Identical to PIDF+PI, LQI+PI, SMC+PI)
zeta_e = 0.8;
w_ne   = 350;          % [rad/s]

kpe = (2 * zeta_e * w_ne * p.tau_e - 1) / p.Ke;
kie = (w_ne^2 * p.tau_e) / p.Ke;
Kbi = kie / kpe;

%% 3. Outer-Loop AFSMC Configuration & Standardized Nominal Conditions
af = struct();
af.lambda        = 50.0;       % Sliding surface slope [1/s]
af.k_s           = 1.0;        % Residual switching gain [m/s^2]
af.phi           = 1e-2;       % Boundary-layer thickness [m/s] (chattering-free)
af.gamma         = 1000.0;     % Lyapunov adaptation gain
af.e_scale       = 1e-3;       % Error normalization scale [m]
af.s_scale       = 5e-2;       % Surface normalization scale [m/s]
af.centers       = [-1, 0, 1]; % Gaussian MF centers
af.mf_sigma      = 0.6;        % Gaussian MF width
af.n_rules       = 9;          % 3x3 TSK fuzzy rules
af.theta_min     = -6.0;       % Projection lower bound [m/s^2]
af.theta_max     = 8.0;        % Projection upper bound [m/s^2]
af.theta_initial = zeros(af.n_rules, 1);

x_ref   = p.x0;        % 6.0 mm
x_init  = 7e-3;        % 7.0 mm
v_init  = 0.0;
i_init  = p.i0;
T_final = 2.0;

p.x_ref  = x_ref;
p.x_init = x_init;
p.v_init = v_init;
p.i_init = i_init;

fprintf('\n===== CASCADED AFSMC+PI NOMINAL DESIGN (3RD-ORDER QUANSER) =====\n');
fprintf('Nominal gap x0:      %.3f mm\n', 1e3 * p.x0);
fprintf('Nominal current I0:  %.6f A\n', p.i0);
fprintf('Nominal voltage V0:  %.6f V\n', p.v0);
fprintf('x(0) = %.3f mm, x_ref = %.3f mm, T = %.1f s\n', 1e3*x_init, 1e3*x_ref, T_final);
fprintf('lambda = %.4g, k_s = %.4g, phi = %.4g, Gamma = %.4g\n', ...
    af.lambda, af.k_s, af.phi, af.gamma);

%% 4. Nonlinear 3rd-Order Simulation with ODE45
% State X (13 states): [x; v; i_coil; int_pi; theta_hat(1:9)]
X0 = [x_init; v_init; i_init; 0.0; af.theta_initial];
opts = odeset('RelTol', 1e-8, 'AbsTol', 1e-10, 'MaxStep', 1e-3);

ode_fun = @(t, st) cascaded_afsmc_ode(t, st, p, af, x_ref, ...
    kpe, kie, Kbi, current_min, current_max, voltage_min, voltage_max);

[t, X] = ode45(ode_fun, [0, T_final], X0, opts);

x         = X(:, 1);
v         = X(:, 2);
i         = X(:, 3);
theta_hat = X(:, 5:13);
e         = x - x_ref;
s         = v + af.lambda * e;

n_pts             = numel(t);
i_cmd             = zeros(n_pts, 1);
ir_sat            = zeros(n_pts, 1);
v_vol_out         = zeros(n_pts, 1);
delta_hat         = zeros(n_pts, 1);
radicand          = zeros(n_pts, 1);
projection_active = false(n_pts, 1);

for idx = 1:n_pts
    [~, ir_sat(idx), v_vol_out(idx), i_cmd(idx), delta_hat(idx), ...
        radicand(idx), projection_active(idx)] = ...
        cascaded_afsmc_ode(t(idx), X(idx, :)', p, af, x_ref, ...
        kpe, kie, Kbi, current_min, current_max, voltage_min, voltage_max);
end

%% 5. Performance Metrics
info_x        = stepinfo(x, t, x_ref, x_init, 'SettlingTimeThreshold', 0.02);
rise_time     = info_x.RiseTime;
settling_time = info_x.SettlingTime;
overshoot     = info_x.Overshoot;

T = t(end) - t(1);
tail_mask = t >= t(1) + 0.90 * T;

x_ss = mean(x(tail_mask));
i_ss = mean(i(tail_mask));
v_ss = mean(v_vol_out(tail_mask));
e_ss = abs(x_ref - x_ss);

x_max = max(x);
x_min = min(x);
i_max = max(i);
i_min = min(i);
v_max = max(v_vol_out);
v_min = min(v_vol_out);

tol = 1e-4;
i_sat_duration      = trapz(t, double((i >= current_max - tol) | (i <= current_min + tol)));
v_sat_duration      = trapz(t, double((v_vol_out >= voltage_max - tol) | (v_vol_out <= voltage_min + tol)));
projection_duration = trapz(t, double(projection_active));

delta_i        = i - p.i0;
delta_v        = v_vol_out - p.v0;
rms_delta_i    = sqrt(trapz(t, delta_i.^2) / T);
rms_delta_v    = sqrt(trapz(t, delta_v.^2) / T);
control_energy = trapz(t, delta_i.^2);
current_tv     = sum(abs(diff(i)));

rmse = sqrt(trapz(t, e.^2) / T);
mae  = trapz(t, abs(e)) / T;
IAE  = trapz(t, abs(e));
ISE  = trapz(t, e.^2);
ITAE = trapz(t, t .* abs(e));

outside_layer = find(abs(s) > af.phi);
if isempty(outside_layer)
    reaching_time = 0.0;
elseif outside_layer(end) == numel(t)
    reaching_time = NaN;
else
    reaching_time = t(outside_layer(end) + 1) - t(1);
end
boundary_fraction = trapz(t, double(abs(s) <= af.phi)) / T;

fprintf('\n===== NONLINEAR 3RD-ORDER CASCADED AFSMC+PI RESULTS =====\n');
fprintf('Rise time:              %.6f s\n', rise_time);
fprintf('Settling time:          %.6f s\n', settling_time);
fprintf('Overshoot:              %.2f %%\n', overshoot);
fprintf('Steady-state error:     %.6e m (%.6f mm)\n', e_ss, 1e3*e_ss);
fprintf('RMSE:                   %.6e mm\n', 1e3*rmse);
fprintf('MAE:                    %.6e mm\n', 1e3*mae);
fprintf('IAE:                    %.6e m.s\n', IAE);
fprintf('ISE:                    %.6e m^2.s\n', ISE);
fprintf('ITAE:                   %.6e m.s^2\n', ITAE);
fprintf('Max / Min position:     %.4f / %.4f mm\n', 1e3*x_max, 1e3*x_min);
fprintf('Max / Min current:      %.6f / %.6f A\n', i_max, i_min);
fprintf('Max / Min voltage:      %.6f / %.6f V\n', v_max, v_min);
fprintf('Current / Voltage sat:  %.6f s / %.6f s\n', i_sat_duration, v_sat_duration);
fprintf('RMS delta-i / delta-v:  %.6f A / %.6f V\n', rms_delta_i, rms_delta_v);
fprintf('Control energy:         %.6e A^2.s\n', control_energy);
fprintf('Current TV:             %.6e A\n', current_tv);
fprintf('Max |s| / Final |s|:    %.6e / %.6e m/s\n', max(abs(s)), abs(s(end)));
fprintf('Reaching time / In-BL:  %.6f s / %.2f %%\n', reaching_time, 100*boundary_fraction);
fprintf('Delta_hat range:        [%.4f, %.4f] m/s^2\n', min(delta_hat), max(delta_hat));
fprintf('Theta range:            [%.4f, %.4f] m/s^2 (Proj: %.4f s)\n', ...
    min(theta_hat(:)), max(theta_hat(:)), projection_duration);

%% 6. Standardized Plots (4-Panel Response + Fuzzy Adaptation)
figure('Name', 'Nonlinear 3rd-Order Cascaded AFSMC+PI Validation', 'NumberTitle', 'off', 'Color', 'w');
subplot(4,1,1);
plot(t, 1000*x, 'b-', 'LineWidth', 1.5); hold on;
yline(1000*x_ref, '--r', 'Reference', 'LineWidth', 1.2);
grid on; ylabel('Position (mm)');
title('3rd-Order Quanser Maglev Response with Cascaded AFSMC + PI');

subplot(4,1,2);
plot(t, 1000*e, 'k-', 'LineWidth', 1.4);
grid on; ylabel('Pos Error (mm)');

subplot(4,1,3);
plot(t, ir_sat, '--r', 'LineWidth', 1.2, 'DisplayName', 'I_{ref}'); hold on;
plot(t, i,      'b-', 'LineWidth', 1.5, 'DisplayName', 'I_{actual}');
yline(current_max, '--k', 'Max'); yline(current_min, '--k', 'Min');
grid on; ylabel('Current (A)'); legend('Location', 'best');

subplot(4,1,4);
plot(t, v_vol_out, 'm-', 'LineWidth', 1.5); hold on;
yline(voltage_max, '--r', '+24V'); yline(voltage_min, '--k', '-24V');
grid on; ylabel('Voltage (V)'); xlabel('Time (s)');

%% 7. Save Final Cascaded AFSMC+PI Controller
afsmc_final = struct();
afsmc_final.controller_type = 'Cascaded AFSMC (outer 3x3 Gaussian TSK) + PI (inner)';
afsmc_final.configuration   = af;
afsmc_final.kpe             = kpe;
afsmc_final.kie             = kie;
afsmc_final.Kbi             = Kbi;
afsmc_final.zeta_e          = zeta_e;
afsmc_final.w_ne            = w_ne;
afsmc_final.x0              = p.x0;
afsmc_final.i0              = p.i0;
afsmc_final.v0              = p.v0;
afsmc_final.x_ref           = x_ref;
afsmc_final.x_init          = x_init;
afsmc_final.current_min     = current_min;
afsmc_final.current_max     = current_max;
afsmc_final.voltage_min     = voltage_min;
afsmc_final.voltage_max     = voltage_max;

afsmc_metrics = struct();
afsmc_metrics.rise_time           = rise_time;
afsmc_metrics.settling_time       = settling_time;
afsmc_metrics.overshoot           = overshoot;
afsmc_metrics.steady_state_error  = e_ss;
afsmc_metrics.rmse                = rmse;
afsmc_metrics.mae                 = mae;
afsmc_metrics.IAE                 = IAE;
afsmc_metrics.ISE                 = ISE;
afsmc_metrics.ITAE                = ITAE;
afsmc_metrics.x_max               = x_max;
afsmc_metrics.x_min               = x_min;
afsmc_metrics.i_max               = i_max;
afsmc_metrics.i_min               = i_min;
afsmc_metrics.v_max               = v_max;
afsmc_metrics.v_min               = v_min;
afsmc_metrics.i_sat_duration      = i_sat_duration;
afsmc_metrics.v_sat_duration      = v_sat_duration;
afsmc_metrics.rms_delta_i         = rms_delta_i;
afsmc_metrics.rms_delta_v         = rms_delta_v;
afsmc_metrics.control_energy      = control_energy;
afsmc_metrics.current_tv          = current_tv;
afsmc_metrics.reaching_time       = reaching_time;
afsmc_metrics.boundary_fraction   = boundary_fraction;
afsmc_metrics.projection_duration = projection_duration;

save(fullfile(afsmc_folder, 'afsmc_final.mat'), ...
    'afsmc_final', 'afsmc_metrics', 'p', 'af', ...
    'kpe', 'kie', 'Kbi', ...
    'current_min', 'current_max', 'voltage_min', 'voltage_max', ...
    't', 'x', 'v', 'i', 'ir_sat', 'v_vol_out', 'e', 's', 'delta_hat', 'theta_hat');

fprintf('\nCascaded AFSMC+PI saved to:\n%s\n', fullfile(afsmc_folder, 'afsmc_final.mat'));

%% Local ODE Function
function [dX, ir_sat, v_sat, i_cmd, delta_hat, radicand, projection_active] = ...
    cascaded_afsmc_ode(~, st, p, af, x_ref, ...
    kpe, kie, Kbi, current_min, current_max, voltage_min, voltage_max)

    x         = st(1);
    v         = st(2);
    i_coil    = st(3);
    int_pi    = st(4);
    theta_hat = st(5:13);

    pos = max(x, 1e-5);

    % 1. Outer-Loop AFSMC Reference Current Command
    e     = x - x_ref;
    s     = v + af.lambda * e;
    sat_s = min(max(s / af.phi, -1.0), 1.0);

    xi        = afsmc_fuzzy_basis(e, s, af);
    delta_hat = theta_hat.' * xi;

    accel_cmd = p.g + af.lambda * v + delta_hat + af.k_s * sat_s;
    radicand  = (2.0 * p.m * pos^2 / p.k) * accel_cmd;
    i_cmd     = sqrt(max(radicand, 0.0));
    ir_sat    = min(max(i_cmd, current_min), current_max);

    % Lyapunov adaptation law with componentwise projection
    theta_dot_raw     = af.gamma * xi * s;
    theta_dot         = theta_dot_raw;
    lower_block       = (theta_hat <= af.theta_min) & (theta_dot_raw < 0.0);
    upper_block       = (theta_hat >= af.theta_max) & (theta_dot_raw > 0.0);
    theta_dot(lower_block | upper_block) = 0.0;
    projection_active = any(lower_block | upper_block);

    % 2. Inner-Loop PI Current Controller with Voltage Anti-Windup
    e_cur    = ir_sat - i_coil;
    v_unsat  = p.v0 + kpe * e_cur + int_pi;
    v_sat    = min(max(v_unsat, voltage_min), voltage_max);
    d_int_pi = kie * e_cur + Kbi * (v_sat - v_unsat);

    % 3. 3rd-Order Nonlinear Quanser Maglev Plant (L_eff(x) = L + k/x)
    L_eff = p.L + p.k / pos;
    dx    = v;
    dv    = p.g - (p.k / (2.0 * p.m)) * (i_coil^2 / pos^2);
    di    = (-(p.R + p.Rs) * i_coil + (p.k / p.L) * (v / pos^2) * i_coil + v_sat) / L_eff;

    dX = [dx; dv; di; d_int_pi; theta_dot];
end