%% analyze_lqi_nonlinear.m
% Analyze nonlinear 3rd-order Quanser Maglev response with Cascaded LQI + PI

clc;

%% Check simulation output and parameters
if ~exist('out', 'var')
    error('Simulation output ''out'' was not found. Run the LQI Simulink model first.');
end
if ~exist('params', 'var')
    lqi_folder = fileparts(mfilename('fullpath'));
    run(fullfile(lqi_folder, 'setup_lqi_simulation.m'));
end

x_ts = out.x_out;
v_ts = out.v_out;
i_ts = out.i_out;
e_ts = out.e_out;

t = x_ts.Time(:);
x = x_ts.Data(:);

v = interp1(v_ts.Time(:), v_ts.Data(:), t, 'linear', 'extrap');
i = interp1(i_ts.Time(:), i_ts.Data(:), t, 'linear', 'extrap');
e = interp1(e_ts.Time(:), e_ts.Data(:), t, 'linear', 'extrap');

has_inner = isfield(out, 'ir_out') || isprop(out, 'ir_out');
if has_inner
    ir    = interp1(out.ir_out.Time(:), out.ir_out.Data(:), t, 'linear', 'extrap');
    u_vol = interp1(out.v_vol_out.Time(:), out.v_vol_out.Data(:), t, 'linear', 'extrap');
else
    ir    = i;
    u_vol = params.v0 * ones(size(t));
end

has_z = isfield(out, 'z_out') || isprop(out, 'z_out');
if has_z
    z = interp1(out.z_out.Time(:), out.z_out.Data(:), t, 'linear', 'extrap');
else
    z = nan(size(t));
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
z_ss = mean(z(tail_start:end), 'omitnan');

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

%% Control effort & Error indices
delta_i        = i - params.i0;
rms_delta_i    = sqrt(trapz(t, delta_i.^2) / T);
control_energy = trapz(t, delta_i.^2);

delta_v     = u_vol - params.v0;
rms_delta_v = sqrt(trapz(t, delta_v.^2) / T);

rmse = sqrt(trapz(t, e.^2) / T);
mae  = trapz(t, abs(e)) / T;
IAE  = trapz(t, abs(e));
ISE  = trapz(t, e.^2);
ITAE = trapz(t, t .* abs(e));

%% Display results
fprintf('\n===== Nonlinear Cascaded LQI+PI Simulink Performance =====\n');
fprintf('Initial position:      %.6f m (%.4f mm)\n', x_initial, x_initial*1000);
fprintf('Reference position:    %.6f m (%.4f mm)\n', x_ref, x_ref*1000);
fprintf('Steady-state position: %.6f m (%.4f mm)\n', x_ss, x_ss*1000);
fprintf('Steady-state error:    %.6e m (%.6f mm)\n', e_ss, e_ss*1000);

fprintf('\n--- Position limits ---\n');
fprintf('Maximum position: %.4f mm\n', x_max*1000);
fprintf('Minimum position: %.4f mm\n', x_min*1000);
fprintf('Excursion above initial: %.4f mm\n', initial_upper_excursion*1000);
fprintf('Excursion below target:  %.4f mm\n', undershoot_below_ref*1000);

fprintf('\n--- Time-domain metrics ---\n');
fprintf('Rise time:      %.6f s\n', rise_time);
fprintf('Settling time:  %.6f s\n', settling_time);
fprintf('Overshoot:      %.2f %%\n', overshoot);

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

fprintf('\n--- Error indices ---\n');
fprintf('RMSE = %.6e mm\n', rmse*1000);
fprintf('MAE  = %.6e mm\n', mae*1000);
fprintf('IAE  = %.6e m.s\n', IAE);
fprintf('ISE  = %.6e m^2.s\n', ISE);
fprintf('ITAE = %.6e m.s^2\n', ITAE);

%% Save metrics
lqi_metrics = struct();
lqi_metrics.rise_time = rise_time;
lqi_metrics.settling_time = settling_time;
lqi_metrics.overshoot = overshoot;
lqi_metrics.steady_state_error = e_ss;
lqi_metrics.z_ss = z_ss;
lqi_metrics.x_max = x_max;
lqi_metrics.x_min = x_min;
lqi_metrics.i_max = i_max;
lqi_metrics.i_min = i_min;
lqi_metrics.i_ss  = i_ss;
lqi_metrics.v_max = v_max;
lqi_metrics.v_min = v_min;
lqi_metrics.v_ss  = v_ss;
lqi_metrics.i_sat_duration = i_sat_duration;
lqi_metrics.v_sat_duration = v_sat_duration;
lqi_metrics.rms_delta_i = rms_delta_i;
lqi_metrics.rms_delta_v = rms_delta_v;
lqi_metrics.control_energy = control_energy;
lqi_metrics.rmse = rmse;
lqi_metrics.mae  = mae;
lqi_metrics.IAE  = IAE;
lqi_metrics.ISE  = ISE;
lqi_metrics.ITAE = ITAE;

lqi_folder = fileparts(mfilename('fullpath'));
save(fullfile(lqi_folder, 'lqi_nominal_results.mat'), ...
    'lqi_metrics', 't', 'x', 'v', 'i', 'ir', 'u_vol', 'e', 'z');

%% Plot results (4-panel standardized figure)
figure('Name', 'Nonlinear Cascaded LQI+PI Performance', 'NumberTitle', 'off', 'Color', 'w');

subplot(4,1,1);
plot(t, x*1000, 'b-', 'LineWidth', 1.5); hold on;
yline(x_ref*1000, '--r', 'Reference', 'LineWidth', 1.2);
grid on; ylabel('Position (mm)');
title('Nonlinear Quanser Maglev Response with Cascaded LQI+PI Controller');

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