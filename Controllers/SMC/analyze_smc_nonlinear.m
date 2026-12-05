%% analyze_smc_nonlinear.m
% Analyze nonlinear 3rd-order Quanser Maglev response with Cascaded SMC + PI

clc;

%% Check simulation output and parameters
if ~exist('out', 'var')
    error('Simulation output ''out'' was not found. Run the SMC Simulink model first.');
end
if ~exist('params', 'var')
    smc_folder = fileparts(mfilename('fullpath'));
    run(fullfile(smc_folder, 'setup_smc_simulation.m'));
end

x_ts = out.x_out;
v_ts = out.v_out;
i_ts = out.i_out;
e_ts = out.e_out;
s_ts = out.s_out;

t = x_ts.Time(:);
x = x_ts.Data(:);

v = interp1(v_ts.Time(:), v_ts.Data(:), t, 'linear', 'extrap');
i = interp1(i_ts.Time(:), i_ts.Data(:), t, 'linear', 'extrap');
e = interp1(e_ts.Time(:), e_ts.Data(:), t, 'linear', 'extrap');
s = interp1(s_ts.Time(:), s_ts.Data(:), t, 'linear', 'extrap');

has_inner = isfield(out, 'ir_out') || isprop(out, 'ir_out');
if has_inner
    ir    = interp1(out.ir_out.Time(:), out.ir_out.Data(:), t, 'linear', 'extrap');
    u_vol = interp1(out.v_vol_out.Time(:), out.v_vol_out.Data(:), t, 'linear', 'extrap');
else
    ir    = i;
    u_vol = params.v0 * ones(size(t));
end

x_ref     = params.x0;
x_initial = x(1);
T         = t(end) - t(1);

%% Time-domain metrics
info_x        = stepinfo(x, t, x_ref, x_initial, 'SettlingTimeThreshold', 0.02);
rise_time     = info_x.RiseTime;
settling_time = info_x.SettlingTime;
overshoot     = info_x.Overshoot;

%% Steady-state calculation using final 10 percent
tail_start = max(1, floor(0.9 * numel(t)));
x_ss = mean(x(tail_start:end));
i_ss = mean(i(tail_start:end));
v_ss = mean(u_vol(tail_start:end));
e_ss = abs(x_ref - x_ss);

%% Position, Current, and Voltage limits
x_max = max(x);
x_min = min(x);
initial_upper_excursion = max(0, x_max - x_initial);
undershoot_below_ref    = max(0, x_ref - x_min);

i_max = max(i);
i_min = min(i);
v_max = max(u_vol);
v_min = min(u_vol);

%% Saturation duration
tol = 1e-4;
upper_sat_duration = trapz(t, double(i >= params.current_max - tol));
lower_sat_duration = trapz(t, double(i <= params.current_min + tol));
i_sat_duration     = upper_sat_duration + lower_sat_duration;

v_sat_mask     = (u_vol >= params.voltage_max - tol) | (u_vol <= params.voltage_min + tol);
v_sat_duration = trapz(t, double(v_sat_mask));

%% Sliding-surface metrics
outside_layer = find(abs(s) > phi);
if isempty(outside_layer)
    reaching_time = 0.0;
elseif outside_layer(end) == numel(t)
    reaching_time = NaN;
else
    reaching_time = t(outside_layer(end) + 1) - t(1);
end
boundary_fraction = trapz(t, double(abs(s) <= phi)) / T;
max_abs_s         = max(abs(s));
final_abs_s       = abs(s(end));

%% Control effort & Error indices
delta_i        = i - params.i0;
rms_delta_i    = sqrt(trapz(t, delta_i.^2) / T);
control_energy = trapz(t, delta_i.^2);
current_tv     = sum(abs(diff(i)));

delta_v     = u_vol - params.v0;
rms_delta_v = sqrt(trapz(t, delta_v.^2) / T);

rmse = sqrt(trapz(t, e.^2) / T);
mae  = trapz(t, abs(e)) / T;
IAE  = trapz(t, abs(e));
ISE  = trapz(t, e.^2);
ITAE = trapz(t, t .* abs(e));

%% Display results
fprintf('\n===== Nonlinear Cascaded SMC+PI Simulink Performance =====\n');
fprintf('Initial position:      %.6f m (%.4f mm)\n', x_initial, x_initial*1000);
fprintf('Reference position:    %.6f m (%.4f mm)\n', x_ref, x_ref*1000);
fprintf('Steady-state position: %.6f m (%.4f mm)\n', x_ss, x_ss*1000);
fprintf('Steady-state error:    %.6e m (%.6f mm)\n', e_ss, e_ss*1000);

fprintf('\n--- Position limits ---\n');
fprintf('Maximum position: %.4f mm\n', x_max*1000);
fprintf('Minimum position: %.4f mm\n', x_min*1000);
fprintf('Excursion above initial: %.4f mm\n', initial_upper_excursion*1000);
fprintf('Excursion below target:  %.4f mm\n', undershoot_below_ref*1000);

fprintf('\n--- Time-domain & Sliding metrics ---\n');
fprintf('Rise time:      %.6f s\n', rise_time);
fprintf('Settling time:  %.6f s\n', settling_time);
fprintf('Overshoot:      %.2f %%\n', overshoot);
fprintf('Reaching time:  %.6f s\n', reaching_time);
fprintf('In-BL fraction: %.2f %%\n', 100*boundary_fraction);
fprintf('Max |s| / Final |s|: %.6e / %.6e m/s\n', max_abs_s, final_abs_s);

fprintf('\n--- Control current & voltage ---\n');
fprintf('Steady-state current: %.6f A\n', i_ss);
fprintf('Maximum current:      %.6f A\n', i_max);
fprintf('Minimum current:      %.6f A\n', i_min);
fprintf('Steady-state voltage: %.6f V\n', v_ss);
fprintf('Maximum voltage:      %.6f V\n', v_max);
fprintf('Minimum voltage:      %.6f V\n', v_min);
fprintf('Current saturation duration: %.6f s\n', i_sat_duration);
fprintf('Voltage saturation duration: %.6f s\n', v_sat_duration);

fprintf('\n--- Control effort ---\n');
fprintf('RMS delta-current: %.6f A\n', rms_delta_i);
fprintf('RMS delta-voltage: %.6f V\n', rms_delta_v);
fprintf('Control energy:    %.6e A^2.s\n', control_energy);
fprintf('Current TV:        %.6e A\n', current_tv);

fprintf('\n--- Error indices ---\n');
fprintf('RMSE = %.6e mm\n', rmse*1000);
fprintf('MAE  = %.6e mm\n', mae*1000);
fprintf('IAE  = %.6e m.s\n', IAE);
fprintf('ISE  = %.6e m^2.s\n', ISE);
fprintf('ITAE = %.6e m.s^2\n', ITAE);

%% Save metrics
smc_metrics = struct();
smc_metrics.rise_time = rise_time;
smc_metrics.settling_time = settling_time;
smc_metrics.overshoot = overshoot;
smc_metrics.steady_state_error = e_ss;
smc_metrics.reaching_time = reaching_time;
smc_metrics.boundary_fraction = boundary_fraction;
smc_metrics.max_abs_s = max_abs_s;
smc_metrics.final_abs_s = final_abs_s;
smc_metrics.x_max = x_max;
smc_metrics.x_min = x_min;
smc_metrics.i_max = i_max;
smc_metrics.i_min = i_min;
smc_metrics.i_ss  = i_ss;
smc_metrics.v_max = v_max;
smc_metrics.v_min = v_min;
smc_metrics.v_ss  = v_ss;
smc_metrics.i_sat_duration = i_sat_duration;
smc_metrics.v_sat_duration = v_sat_duration;
smc_metrics.rms_delta_i = rms_delta_i;
smc_metrics.rms_delta_v = rms_delta_v;
smc_metrics.control_energy = control_energy;
smc_metrics.current_tv = current_tv;
smc_metrics.rmse = rmse;
smc_metrics.mae  = mae;
smc_metrics.IAE  = IAE;
smc_metrics.ISE  = ISE;
smc_metrics.ITAE = ITAE;

smc_folder = fileparts(mfilename('fullpath'));
save(fullfile(smc_folder, 'smc_nominal_results.mat'), ...
    'smc_metrics', 't', 'x', 'v', 'i', 'ir', 'u_vol', 'e', 's');

%% Plot results (4-panel standardized figure)
figure('Name', 'Nonlinear Cascaded SMC+PI Performance', 'NumberTitle', 'off', 'Color', 'w');

subplot(4,1,1);
plot(t, x*1000, 'b-', 'LineWidth', 1.5); hold on;
yline(x_ref*1000, '--r', 'Reference', 'LineWidth', 1.2);
grid on; ylabel('Position (mm)');
title('Nonlinear Quanser Maglev Response with Cascaded SMC+PI Controller');

subplot(4,1,2);
plot(t, e*1000, 'k-', 'LineWidth', 1.5);
grid on; ylabel('Pos Error (mm)');

subplot(4,1,3);
plot(t, ir, '--r', 'LineWidth', 1.2, 'DisplayName', 'I_{ref}'); hold on;
plot(t, i,  'b-', 'LineWidth', 1.5, 'DisplayName', 'I_{actual}');
yline(params.current_max, '--k', 'Max'); yline(params.current_min, '--k', 'Min');
grid on; ylabel('Current (A)'); legend('Location', 'best');

subplot(4,1,4);
plot(t, u_vol, 'm-', 'LineWidth', 1.5); hold on;
yline(params.voltage_max, '--r', '+24V'); yline(params.voltage_min, '--k', '-24V');
grid on; ylabel('Voltage (V)'); xlabel('Time (s)');