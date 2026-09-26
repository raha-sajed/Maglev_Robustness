%% analyze_smc_nonlinear.m
% Analyze the nonlinear Maglev response from SMC_simulink_nonlinear.slx.
%
% Run the Simulink model first:
%   out = sim('SMC_simulink_nonlinear');
%
% Required To Workspace signals (Timeseries):
%   x_out, v_out, i_cmd_out, i_out, s_out, e_out

clc;

%% 1. Check simulation output and required signals
if ~exist('out', 'var')
    error(['Simulation output ''out'' was not found. ', ...
           'Run the SMC Simulink model first.']);
end

required = {'x_out','v_out','i_cmd_out','i_out','s_out','e_out'};
available = out.who;

for n = 1:numel(required)
    if ~any(strcmp(available, required{n}))
        error(['Required signal ''', required{n}, ...
               ''' is not present in out. Check its To Workspace block.']);
    end
end

x_ts = out.get('x_out');
v_ts = out.get('v_out');
i_cmd_ts = out.get('i_cmd_out');
i_ts = out.get('i_out');
s_ts = out.get('s_out');
e_ts = out.get('e_out');

signals = {x_ts, v_ts, i_cmd_ts, i_ts, s_ts, e_ts};
for n = 1:numel(signals)
    if ~isa(signals{n}, 'timeseries')
        error('%s must use Save format = Timeseries.', required{n});
    end
end

%% 2. Interpolate all signals onto the position time vector
t = x_ts.Time(:);
x = x_ts.Data(:);
v = interp1(v_ts.Time(:), v_ts.Data(:), t, 'linear', 'extrap');
i_cmd = interp1(i_cmd_ts.Time(:), i_cmd_ts.Data(:), ...
                t, 'linear', 'extrap');
i = interp1(i_ts.Time(:), i_ts.Data(:), t, 'linear', 'extrap');
s = interp1(s_ts.Time(:), s_ts.Data(:), t, 'linear', 'extrap');
e = interp1(e_ts.Time(:), e_ts.Data(:), t, 'linear', 'extrap');

T = t(end) - t(1);
if T <= 0
    error('The simulation time vector must have a positive duration.');
end

%% 3. Parameters
if exist('params', 'var')
    x0 = params.x0;
    i0 = params.i0;
else
    m = 0.1;
    g = 9.81;
    k = 6.146e-4;
    x0 = 8e-3;
    i0 = sqrt(m*g*x0^2/k);
end

if exist('x_reference', 'var')
    x_ref = x_reference;
else
    x_ref = x0;
end

% Use the loaded SMC design when available.
if exist('smc', 'var') && isfield(smc, 'lambda')
    lambda = smc.lambda;
    eta = smc.eta;
    phi = smc.phi;
else
    lambda = 50;
    eta = 2.0;
    phi = 1e-4;
end

current_min = 0;
current_max = 1;
x_initial = x(1);

%% 4. Signal-consistency checks
expected_error = x - x_ref;
error_consistency = max(abs(e - expected_error));

expected_surface = v + lambda*e;
surface_consistency = max(abs(s - expected_surface));

expected_applied_current = min(max(i_cmd, current_min), current_max);
saturation_consistency = max(abs(i - expected_applied_current));

%% 5. Time-domain metrics
info = stepinfo(x, t, x_ref, x_initial, ...
                'SettlingTimeThreshold', 0.02);

rise_time = info.RiseTime;
settling_time = info.SettlingTime;
overshoot = info.Overshoot;

steady_mask = t >= t(1) + 0.90*T;
x_ss = mean(x(steady_mask));
i_ss = mean(i(steady_mask));
e_ss_signed = mean(e(steady_mask));
e_ss_abs = mean(abs(e(steady_mask)));
s_ss_abs = mean(abs(s(steady_mask)));

%% 6. Position limits
x_max = max(x);
x_min = min(x);
initial_upper_excursion = max(0, x_max - x_initial);
undershoot_below_reference = max(0, x_ref - x_min);

%% 7. Sliding-surface metrics
outside_boundary = find(abs(s) > phi);
if isempty(outside_boundary)
    sliding_reaching_time = 0;
elseif outside_boundary(end) == numel(t)
    sliding_reaching_time = NaN;
else
    sliding_reaching_time = t(outside_boundary(end) + 1) - t(1);
end

max_abs_s = max(abs(s));
final_abs_s = abs(s(end));
time_inside_boundary = trapz(t, double(abs(s) <= phi));
boundary_fraction = time_inside_boundary/T;

%% 8. Current limits and control effort
i_max = max(i);
i_min = min(i);
i_cmd_max = max(i_cmd);
i_cmd_min = min(i_cmd);

upper_sat = i >= current_max - 1e-4;
lower_sat = i <= current_min + 1e-4;
upper_sat_duration = trapz(t, double(upper_sat));
lower_sat_duration = trapz(t, double(lower_sat));
saturation_duration = upper_sat_duration + lower_sat_duration;

raw_delta_i = i_cmd - i0;
applied_delta_i = i - i0;

rms_current = sqrt(trapz(t, i.^2)/T);
rms_raw_delta_i = sqrt(trapz(t, raw_delta_i.^2)/T);
rms_applied_delta_i = sqrt(trapz(t, applied_delta_i.^2)/T);

raw_control_energy = trapz(t, raw_delta_i.^2);
applied_control_energy = trapz(t, applied_delta_i.^2);
absolute_effort = trapz(t, abs(applied_delta_i));
current_total_variation = sum(abs(diff(i)));

%% 9. Error indices: time-weighted for variable-step simulation
RMSE = sqrt(trapz(t, e.^2)/T);
MAE = trapz(t, abs(e))/T;
IAE = trapz(t, abs(e));
ISE = trapz(t, e.^2);
ITAE = trapz(t, t.*abs(e));

%% 10. Validation checks
finite_check = all(isfinite([x; v; i_cmd; i; s; e]));
tracking_check = e_ss_abs <= 1e-6;       % 0.001 mm
current_limit_check = ...
    i_min >= current_min - 1e-9 && i_max <= current_max + 1e-9;
sliding_check = final_abs_s <= phi;
connection_check = ...
    error_consistency <= 1e-9 && ...
    surface_consistency <= 1e-8 && ...
    saturation_consistency <= 1e-9;

%% 11. Display results
fprintf('\n=================================================\n');
fprintf('SMC PERFORMANCE - NONLINEAR SIMULINK MODEL\n');
fprintf('=================================================\n');
fprintf('Initial position:       %.9f mm\n', 1000*x_initial);
fprintf('Nominal position x0:    %.9f mm\n', 1000*x0);
fprintf('Reference position:     %.9f mm\n', 1000*x_ref);
fprintf('Equilibrium current i0: %.9f A\n', i0);
fprintf('Simulation duration:    %.9f s\n', T);
fprintf('lambda / eta / phi:     %.6g / %.6g / %.6g\n', ...
        lambda, eta, phi);

fprintf('\nTime-domain metrics:\n');
fprintf('Rise time:              %.9g s\n', rise_time);
fprintf('Settling time:          %.9g s\n', settling_time);
fprintf('Overshoot:              %.9g %%\n', overshoot);

fprintf('\nSteady-state values:\n');
fprintf('Steady-state position:  %.9f mm\n', 1000*x_ss);
fprintf('Signed steady-state e:  %.9e mm\n', 1000*e_ss_signed);
fprintf('Absolute steady-state e %.9e mm\n', 1000*e_ss_abs);
fprintf('Steady-state current:   %.9f A\n', i_ss);

fprintf('\nSliding-surface metrics:\n');
fprintf('Maximum |s|:            %.9e m/s\n', max_abs_s);
fprintf('Final |s|:              %.9e m/s\n', final_abs_s);
fprintf('Steady-state mean |s|:  %.9e m/s\n', s_ss_abs);
fprintf('Boundary-layer phi:     %.9e m/s\n', phi);
fprintf('Reaching time:          %.9g s\n', sliding_reaching_time);
fprintf('Fraction inside layer:  %.6f %%\n', 100*boundary_fraction);

fprintf('\nPosition limits:\n');
fprintf('Maximum position:       %.9f mm\n', 1000*x_max);
fprintf('Minimum position:       %.9f mm\n', 1000*x_min);
fprintf('Excursion above initial %.9f mm\n', 1000*initial_upper_excursion);
fprintf('Below-reference motion: %.9f mm\n', 1000*undershoot_below_reference);

fprintf('\nPhysical current:\n');
fprintf('Maximum raw command:    %.9f A\n', i_cmd_max);
fprintf('Minimum raw command:    %.9f A\n', i_cmd_min);
fprintf('Maximum applied current %.9f A\n', i_max);
fprintf('Minimum applied current %.9f A\n', i_min);
fprintf('Upper saturation time:  %.9g s\n', upper_sat_duration);
fprintf('Lower saturation time:  %.9g s\n', lower_sat_duration);
fprintf('Total saturation time:  %.9g s\n', saturation_duration);

fprintf('\nControl effort:\n');
fprintf('RMS physical current:   %.9g A\n', rms_current);
fprintf('RMS raw delta-current:  %.9g A\n', rms_raw_delta_i);
fprintf('RMS applied delta-i:    %.9g A\n', rms_applied_delta_i);
fprintf('Raw control energy:     %.9e A^2*s\n', raw_control_energy);
fprintf('Applied control energy: %.9e A^2*s\n', applied_control_energy);
fprintf('Applied absolute effort %.9e A*s\n', absolute_effort);
fprintf('Current total variation %.9e A\n', current_total_variation);

fprintf('\nError indices:\n');
fprintf('RMSE:                   %.9e mm\n', 1000*RMSE);
fprintf('MAE:                    %.9e mm\n', 1000*MAE);
fprintf('IAE:                    %.9e m*s\n', IAE);
fprintf('ISE:                    %.9e m^2*s\n', ISE);
fprintf('ITAE:                   %.9e m*s^2\n', ITAE);

fprintf('\nSignal consistency:\n');
fprintf('max|e-(x-x_ref)|:       %.9e\n', error_consistency);
fprintf('max|s-(v+lambda*e)|:    %.9e\n', surface_consistency);
fprintf('max|i-sat(i_cmd)|:      %.9e\n', saturation_consistency);

fprintf('\nValidation checks:\n');
fprintf('Finite signals:         %s\n', pass_fail(finite_check));
fprintf('Tracking:               %s\n', pass_fail(tracking_check));
fprintf('Sliding condition:      %s\n', pass_fail(sliding_check));
fprintf('Current limits:         %s\n', pass_fail(current_limit_check));
fprintf('Signal connections:     %s\n', pass_fail(connection_check));

%% 12. Save results
smc_metrics = struct();
smc_metrics.rise_time = rise_time;
smc_metrics.settling_time = settling_time;
smc_metrics.overshoot = overshoot;
smc_metrics.x0 = x0;
smc_metrics.x_ref = x_ref;
smc_metrics.x_initial = x_initial;
smc_metrics.x_ss = x_ss;
smc_metrics.e_ss_abs = e_ss_abs;
smc_metrics.x_max = x_max;
smc_metrics.x_min = x_min;
smc_metrics.max_abs_s = max_abs_s;
smc_metrics.final_abs_s = final_abs_s;
smc_metrics.sliding_reaching_time = sliding_reaching_time;
smc_metrics.boundary_fraction = boundary_fraction;
smc_metrics.i_cmd_max = i_cmd_max;
smc_metrics.i_cmd_min = i_cmd_min;
smc_metrics.i_max = i_max;
smc_metrics.i_min = i_min;
smc_metrics.i_ss = i_ss;
smc_metrics.saturation_duration = saturation_duration;
smc_metrics.rms_current = rms_current;
smc_metrics.rms_raw_delta_i = rms_raw_delta_i;
smc_metrics.rms_applied_delta_i = rms_applied_delta_i;
smc_metrics.raw_control_energy = raw_control_energy;
smc_metrics.applied_control_energy = applied_control_energy;
smc_metrics.absolute_effort = absolute_effort;
smc_metrics.current_total_variation = current_total_variation;
smc_metrics.RMSE = RMSE;
smc_metrics.MAE = MAE;
smc_metrics.IAE = IAE;
smc_metrics.ISE = ISE;
smc_metrics.ITAE = ITAE;
smc_metrics.finite_check = finite_check;
smc_metrics.tracking_check = tracking_check;
smc_metrics.sliding_check = sliding_check;
smc_metrics.current_limit_check = current_limit_check;
smc_metrics.connection_check = connection_check;

save('smc_nominal_results.mat', ...
     'smc_metrics', 't', 'x', 'v', 'e', 's', ...
     'i_cmd', 'i', 'raw_delta_i', 'applied_delta_i');

%% 13. Plots
figure('Name', 'Nonlinear SMC Simulink Performance', ...
       'NumberTitle', 'off', 'Color', 'w');
tiledlayout(4,1, 'TileSpacing', 'compact');

nexttile;
plot(t, 1000*x, 'LineWidth', 1.4); hold on;
yline(1000*x_ref, '--r', 'Reference', 'LineWidth', 1.1);
yline(1000*x0, ':k', 'x_0', 'LineWidth', 1.0);
grid on; ylabel('Position (mm)');
title('Nonlinear Maglev Response with SMC');
legend('x(t)', 'x_{ref}', 'x_0', 'Location', 'best');

nexttile;
plot(t, 1000*e, 'LineWidth', 1.3); hold on;
yline(0, '--k');
grid on; ylabel('Error (mm)');
title('Tracking error e = x - x_{ref}');

nexttile;
plot(t, i_cmd, '--', 'LineWidth', 1.0); hold on;
plot(t, i, 'LineWidth', 1.3);
yline(current_max, '--r', 'Upper limit');
yline(current_min, '--k', 'Lower limit');
grid on; ylabel('Current (A)');
title('Raw and applied physical current');
legend('i_{cmd}', 'i_{out}', 'Location', 'best');

nexttile;
plot(t, s, 'LineWidth', 1.2); hold on;
yline(phi, ':r', '+\phi');
yline(-phi, ':r', '-\phi');
grid on; ylabel('s (m/s)'); xlabel('Time (s)');
title('Sliding variable and boundary layer');
legend('s(t)', '+\phi', '-\phi', 'Location', 'best');

fprintf('\nSMC nonlinear Simulink results saved to:\n');
fprintf('%s\n', fullfile(pwd, 'smc_nominal_results.mat'));

%% Local helper
function text = pass_fail(condition)
    if condition
        text = 'PASS';
    else
        text = 'FAIL';
    end
end
