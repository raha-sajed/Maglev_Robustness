%% analyze_pid_nonlinear.m
% Analyze nonlinear Quanser Maglev response with cascaded PID + PI controller

clc;

%% Automatically run simulation if 'out' or 'params' is missing in workspace
if ~exist('out', 'var') || ~exist('params', 'var')
    out = run_pid_nominal();
    params      = evalin('base', 'params');
    current_min = evalin('base', 'current_min');
    current_max = evalin('base', 'current_max');
end

%% Extract signals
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
    ir = interp1(out.ir_out.Time(:), out.ir_out.Data(:), t, 'linear', 'extrap');
    u_vol = interp1(out.v_vol_out.Time(:), out.v_vol_out.Data(:), t, 'linear', 'extrap');
else
    ir = i;
    u_vol = params.v0 * ones(size(t));
end

x_ref = params.x0;
x_initial = x(1);

%% Time-domain metrics
info_x = stepinfo(x, t, x_ref, x_initial, 'SettlingTimeThreshold', 0.02);

rise_time = info_x.RiseTime;
settling_time = info_x.SettlingTime;
overshoot = info_x.Overshoot;

%% Steady-state calculation using final 10 percent
tail_start = max(1, floor(0.9*numel(t)));

x_ss = mean(x(tail_start:end));
i_ss = mean(i(tail_start:end));
v_ss = mean(u_vol(tail_start:end));
e_ss = x_ref - x_ss;

%% Position limits
x_max = max(x);
x_min = min(x);

initial_upper_excursion = max(0, x_max - x_initial);
undershoot_below_ref = max(0, x_ref - x_min);

%% Current and Voltage limits
i_max = max(i);
i_min = min(i);
v_max = max(u_vol);
v_min = min(u_vol);

%% Saturation duration
upper_tolerance = 1e-4;
lower_tolerance = 1e-4;

upper_sat_mask = i >= current_max - upper_tolerance;
lower_sat_mask = i <= current_min + lower_tolerance;

upper_sat_duration = trapz(t, double(upper_sat_mask));
lower_sat_duration = trapz(t, double(lower_sat_mask));

v_upper_sat_mask = u_vol >= params.voltage_max - upper_tolerance;
v_lower_sat_mask = u_vol <= params.voltage_min + lower_tolerance;
v_sat_duration = trapz(t, double(v_upper_sat_mask | v_lower_sat_mask));

%% Control effort
delta_i = i - params.i0;
rms_delta_i = sqrt(trapz(t, delta_i.^2) / (t(end)-t(1)));
control_energy = trapz(t, delta_i.^2);

delta_v = u_vol - params.v0;
rms_delta_v = sqrt(trapz(t, delta_v.^2) / (t(end)-t(1)));

%% Error indices
IAE  = trapz(t, abs(e));
ISE  = trapz(t, e.^2);
ITAE = trapz(t, t.*abs(e));

%% Display
fprintf('\n===== Nonlinear Cascaded PID+PI Performance =====\n');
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
fprintf('Current saturation duration: %.6f s\n', upper_sat_duration + lower_sat_duration);
fprintf('Voltage saturation duration: %.6f s\n', v_sat_duration);

fprintf('\n--- Control effort ---\n');
fprintf('RMS delta-current: %.6f A\n', rms_delta_i);
fprintf('RMS delta-voltage: %.6f V\n', rms_delta_v);
fprintf('Control energy:    %.6e A^2.s\n', control_energy);

fprintf('\n--- Error indices ---\n');
fprintf('IAE  = %.6e\n', IAE);
fprintf('ISE  = %.6e\n', ISE);
fprintf('ITAE = %.6e\n', ITAE);

%% Save metrics
pid_metrics = struct();
pid_metrics.rise_time = rise_time;
pid_metrics.settling_time = settling_time;
pid_metrics.overshoot = overshoot;
pid_metrics.steady_state_error = e_ss;
pid_metrics.x_max = x_max;
pid_metrics.x_min = x_min;
pid_metrics.i_max = i_max;
pid_metrics.i_min = i_min;
pid_metrics.i_ss  = i_ss;
pid_metrics.v_max = v_max;
pid_metrics.v_min = v_min;
pid_metrics.v_ss  = v_ss;
pid_metrics.upper_sat_duration = upper_sat_duration;
pid_metrics.lower_sat_duration = lower_sat_duration;
pid_metrics.v_sat_duration = v_sat_duration;
pid_metrics.rms_delta_i = rms_delta_i;
pid_metrics.rms_delta_v = rms_delta_v;
pid_metrics.control_energy = control_energy;
pid_metrics.IAE  = IAE;
pid_metrics.ISE  = ISE;
pid_metrics.ITAE = ITAE;

save('pid_nominal_results.mat', 'pid_metrics', 't', 'x', 'v', 'i', 'ir', 'u_vol', 'e');

%% Plot results
figure('Name', 'Nonlinear Cascaded PID+PI Performance', 'NumberTitle', 'off');

subplot(4,1,1);
plot(t, x*1000, 'b-', 'LineWidth', 1.5); hold on;
yline(x_ref*1000, '--r', 'Reference', 'LineWidth', 1.2);
grid on; ylabel('Position (mm)');
title('Nonlinear Quanser Maglev Response with Cascaded PID+PI Controller');

subplot(4,1,2);
plot(t, e*1000, 'k-', 'LineWidth', 1.5);
grid on; ylabel('Pos Error (mm)');

subplot(4,1,3);
plot(t, ir, '--r', 'LineWidth', 1.2, 'DisplayName', 'I_{ref}'); hold on;
plot(t, i, 'b-', 'LineWidth', 1.5, 'DisplayName', 'I_{actual}');
yline(current_max, '--k', 'Max'); yline(current_min, '--k', 'Min');
grid on; ylabel('Current (A)'); legend('Location', 'best');

subplot(4,1,4);
plot(t, u_vol, 'm-', 'LineWidth', 1.5); hold on;
yline(params.voltage_max, '--r', '+24V'); yline(params.voltage_min, '--k', '-24V');
grid on; ylabel('Voltage (V)'); xlabel('Time (s)');