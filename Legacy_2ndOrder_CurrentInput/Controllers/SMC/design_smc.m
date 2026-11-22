%% design_smc.m
% Design and nominal nonlinear validation of a sliding-mode controller
% for the current-input nonlinear Maglev model.
%
% Plant:
%   x_ddot = g - (k/m)*(i^2/x^2)
%
% Tracking error:
%   e = x - x_ref
%   e_dot = v                    % constant reference
%
% Sliding surface:
%   s = e_dot + lambda*e
%
% Reaching law:
%   s_dot = -eta*sat(s/phi)
%
% The controller uses current directly as the plant input. A boundary layer
% is used instead of sign(s) to reduce chattering.

clear;
clc;
close all;

%% 1. Nominal plant and experiment parameters
p.m = 0.1;
p.g = 9.81;
p.k = 6.146e-4;

% Nominal equilibrium / linearization point
p.x0 = 8e-3;
p.i0 = sqrt(p.m*p.g*p.x0^2/p.k);

% Reference and initial condition are independent from x0
p.x_ref = 8e-3;
p.x_init = 9e-3;
p.v_init = 0;

p.current_min = 0;
p.current_max = 1;
p.T_final = 2;

%% 2. Initial SMC tuning parameters
% lambda controls the desired sliding-surface error dynamics.
% eta controls the reaching strength.
% phi is the boundary-layer thickness in the sliding variable.
smc.lambda = 50;
smc.eta = 2.0;
smc.phi = 1e-4;
smc.controller_type = 'Nonlinear SMC with saturation boundary layer';
smc.error_definition = 'e = x - x_ref';
smc.surface_definition = 's = v + lambda*e';
smc.reaching_law = 's_dot = -eta*sat(s/phi)';

fprintf('\n===== SMC NOMINAL DESIGN =====\n');
fprintf('Nominal position x0: %.6f mm\n', 1000*p.x0);
fprintf('Nominal current i0:  %.9f A\n', p.i0);
fprintf('Reference position:  %.6f mm\n', 1000*p.x_ref);
fprintf('Initial position:    %.6f mm\n', 1000*p.x_init);
fprintf('lambda = %.6g\n', smc.lambda);
fprintf('eta    = %.6g\n', smc.eta);
fprintf('phi    = %.6g\n', smc.phi);

%% 3. Nonlinear simulation
X0 = [p.x_init; p.v_init];
t_span = [0, p.T_final];
solver_options = odeset( ...
    'RelTol', 1e-8, ...
    'AbsTol', 1e-10, ...
    'MaxStep', 1e-3);

[t, X] = ode45(@(t, X) smc_nonlinear_ode(t, X, p, smc), ...
               t_span, X0, solver_options);

x = X(:,1);
v = X(:,2);
e = x - p.x_ref;
s = v + smc.lambda*e;

% Recalculate controller signals at every solver output point.
i_cmd = zeros(size(t));
i_unsat = zeros(size(t));
i = zeros(size(t));
sat_s = zeros(size(t));
for n = 1:numel(t)
    [i_cmd(n), i_unsat(n), i(n), sat_s(n)] = ...
        smc_control(x(n), v(n), p, smc);
end

%% 4. Nominal performance metrics
info = stepinfo(x, t, p.x_ref, p.x_init, ...
                'SettlingTimeThreshold', 0.02);

T = t(end) - t(1);
steady_mask = t >= t(1) + 0.90*T;

x_ss = mean(x(steady_mask));
i_ss = mean(i(steady_mask));
e_ss = mean(abs(e(steady_mask)));

x_max = max(x);
x_min = min(x);
i_max = max(i);
i_min = min(i);

upper_sat = i >= p.current_max - 1e-4;
lower_sat = i <= p.current_min + 1e-4;
upper_sat_duration = trapz(t, double(upper_sat));
lower_sat_duration = trapz(t, double(lower_sat));
saturation_duration = upper_sat_duration + lower_sat_duration;

rms_current = sqrt(trapz(t, i.^2)/T);
rms_delta_i = sqrt(trapz(t, (i-p.i0).^2)/T);
control_energy = trapz(t, (i-p.i0).^2);
absolute_effort = trapz(t, abs(i-p.i0));

RMSE = sqrt(trapz(t, e.^2)/T);
MAE = trapz(t, abs(e))/T;
IAE = trapz(t, abs(e));
ISE = trapz(t, e.^2);
ITAE = trapz(t, t.*abs(e));

% A simple chattering indicator for later controller comparisons.
% It is not used as a stability metric.
current_total_variation = sum(abs(diff(i)));

%% 5. Display results
fprintf('\n=================================================\n');
fprintf('SMC PERFORMANCE - NOMINAL NONLINEAR MODEL\n');
fprintf('=================================================\n');
fprintf('Rise time:              %.9g s\n', info.RiseTime);
fprintf('Settling time:          %.9g s\n', info.SettlingTime);
fprintf('Overshoot:              %.9g %%\n', info.Overshoot);
fprintf('Steady-state position:  %.9f mm\n', 1000*x_ss);
fprintf('Absolute steady-state e %.9e mm\n', 1000*e_ss);

fprintf('\nSliding variable:\n');
fprintf('Maximum |s|:            %.9e m/s\n', max(abs(s)));
fprintf('Final |s|:              %.9e m/s\n', abs(s(end)));
fprintf('Boundary layer phi:     %.9e m/s\n', smc.phi);

fprintf('\nPosition limits:\n');
fprintf('Maximum position:       %.9f mm\n', 1000*x_max);
fprintf('Minimum position:       %.9f mm\n', 1000*x_min);

fprintf('\nPhysical current:\n');
fprintf('Maximum current:        %.9f A\n', i_max);
fprintf('Minimum current:        %.9f A\n', i_min);
fprintf('Steady-state current:   %.9f A\n', i_ss);
fprintf('Upper saturation time:  %.9g s\n', upper_sat_duration);
fprintf('Lower saturation time:  %.9g s\n', lower_sat_duration);
fprintf('Total saturation time:  %.9g s\n', saturation_duration);

fprintf('\nControl effort:\n');
fprintf('RMS current:            %.9g A\n', rms_current);
fprintf('RMS delta-current:      %.9g A\n', rms_delta_i);
fprintf('Control energy:          %.9e A^2*s\n', control_energy);
fprintf('Absolute effort:         %.9e A*s\n', absolute_effort);
fprintf('Current total variation: %.9e A\n', current_total_variation);

fprintf('\nError indices:\n');
fprintf('RMSE:                   %.9e mm\n', 1000*RMSE);
fprintf('MAE:                    %.9e mm\n', 1000*MAE);
fprintf('IAE:                    %.9e m*s\n', IAE);
fprintf('ISE:                    %.9e m^2*s\n', ISE);
fprintf('ITAE:                   %.9e m*s^2\n', ITAE);

%% 6. Plots
figure('Name', 'Nonlinear SMC Nominal Validation', ...
       'NumberTitle', 'off', 'Color', 'w');
tiledlayout(4,1, 'TileSpacing', 'compact');

nexttile;
plot(t, 1000*x, 'LineWidth', 1.4); hold on;
yline(1000*p.x_ref, '--r', 'Reference', 'LineWidth', 1.1);
yline(1000*p.x0, ':k', 'x_0', 'LineWidth', 1.0);
grid on; ylabel('Position (mm)');
title('Nonlinear Maglev Response with SMC');
legend('x(t)', 'x_{ref}', 'x_0', 'Location', 'best');

nexttile;
plot(t, 1000*e, 'LineWidth', 1.3); hold on;
yline(0, '--k');
grid on; ylabel('Error (mm)');
title('Tracking error');

nexttile;
plot(t, i, 'LineWidth', 1.3); hold on;
yline(p.current_max, '--r', 'Upper limit');
yline(p.current_min, '--k', 'Lower limit');
grid on; ylabel('Current (A)');
title('Applied physical current');

nexttile;
plot(t, s, 'LineWidth', 1.2); hold on;
yline(smc.phi, ':r', '+phi');
yline(-smc.phi, ':r', '-phi');
grid on; ylabel('s (m/s)'); xlabel('Time (s)');
title('Sliding variable');
legend('s(t)', '\phi', '-\phi', 'Location', 'best');

%% 7. Save controller and nominal results
smc_final = struct();
smc_final.controller_type = smc.controller_type;
smc_final.m = p.m;
smc_final.g = p.g;
smc_final.k = p.k;
smc_final.x0 = p.x0;
smc_final.i0 = p.i0;
smc_final.x_ref = p.x_ref;
smc_final.x_initial = p.x_init;
smc_final.current_min = p.current_min;
smc_final.current_max = p.current_max;
smc_final.lambda = smc.lambda;
smc_final.eta = smc.eta;
smc_final.phi = smc.phi;
smc_final.metrics.rise_time = info.RiseTime;
smc_final.metrics.settling_time = info.SettlingTime;
smc_final.metrics.overshoot = info.Overshoot;
smc_final.metrics.x_ss = x_ss;
smc_final.metrics.e_ss = e_ss;
smc_final.metrics.x_max = x_max;
smc_final.metrics.x_min = x_min;
smc_final.metrics.i_max = i_max;
smc_final.metrics.i_min = i_min;
smc_final.metrics.i_ss = i_ss;
smc_final.metrics.saturation_duration = saturation_duration;
smc_final.metrics.rms_current = rms_current;
smc_final.metrics.rms_delta_i = rms_delta_i;
smc_final.metrics.control_energy = control_energy;
smc_final.metrics.absolute_effort = absolute_effort;
smc_final.metrics.current_total_variation = current_total_variation;
smc_final.metrics.RMSE = RMSE;
smc_final.metrics.MAE = MAE;
smc_final.metrics.IAE = IAE;
smc_final.metrics.ISE = ISE;
smc_final.metrics.ITAE = ITAE;

lambda = smc.lambda;
eta = smc.eta;
phi = smc.phi;

save('smc_final.mat', 'smc_final', ...
     'lambda', 'eta', 'phi', 'p', 'smc', ...
     't', 'x', 'v', 'e', 's', 'i_cmd', 'i_unsat', 'i', ...
     'RMSE', 'MAE', 'IAE', 'ISE', 'ITAE');

fprintf('\nSMC design and nominal nonlinear results saved to:\n');
fprintf('%s\n', fullfile(pwd, 'smc_final.mat'));

%% Local functions
function dX = smc_nonlinear_ode(~, X, p, smc)
    x = X(1);
    v = X(2);

    if x <= 0
        error('Maglev position reached x <= 0; the model left its valid range.');
    end

    [~, ~, i] = smc_control(x, v, p, smc);

    dX = [ ...
        v;
        p.g - (p.k/p.m)*(i^2/x^2)];
end

function [i_cmd, i_unsat, i, sat_s] = smc_control(x, v, p, smc)
    e = x - p.x_ref;
    s = v + smc.lambda*e;

    % Saturation boundary layer: sat(q) = sign(q) outside [-1,1].
    sat_s = min(max(s/smc.phi, -1), 1);

    radicand = (p.m*x^2/p.k) * ...
               (p.g + smc.lambda*v + smc.eta*sat_s);

    % The physical current is nonnegative, so protect the square root.
    i_cmd = sqrt(max(radicand, 0));
    i_unsat = i_cmd;
    i = min(max(i_unsat, p.current_min), p.current_max);
end
