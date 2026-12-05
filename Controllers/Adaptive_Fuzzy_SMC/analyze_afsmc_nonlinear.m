%% analyze_afsmc_nonlinear.m
% Analyze nonlinear 3rd-order Quanser Maglev response with Cascaded AFSMC + PI

clc;

if ~exist('out', 'var')
    error('Simulation output ''out'' was not found. Run the AFSMC Simulink model first.');
end
if ~exist('params', 'var') || ~exist('af', 'var')
    afsmc_folder = fileparts(mfilename('fullpath'));
    run(fullfile(afsmc_folder, 'setup_afsmc_simulation.m'));
end

t = out.x_out.Time(:);
x = out.x_out.Data(:);
v = interp1(out.v_out.Time(:),         out.v_out.Data(:),         t, 'linear', 'extrap');
i = interp1(out.i_out.Time(:),         out.i_out.Data(:),         t, 'linear', 'extrap');
ir = interp1(out.ir_out.Time(:),       out.ir_out.Data(:),        t, 'linear', 'extrap');
u_vol = interp1(out.v_vol_out.Time(:), out.v_vol_out.Data(:),     t, 'linear', 'extrap');
e = interp1(out.e_out.Time(:),         out.e_out.Data(:),         t, 'linear', 'extrap');
s = interp1(out.s_out.Time(:),         out.s_out.Data(:),         t, 'linear', 'extrap');
delta_hat = interp1(out.delta_hat_out.Time(:), out.delta_hat_out.Data(:), t, 'linear', 'extrap');
proj_sig  = interp1(out.projection_out.Time(:), out.projection_out.Data(:), t, 'linear', 'extrap');

% Extract 9-element theta_hat timeseries cleanly
raw_th = squeeze(out.theta_hat_out.Data);
th_t   = out.theta_hat_out.Time(:);
if size(raw_th, 1) ~= numel(th_t) && size(raw_th, 2) == numel(th_t)
    raw_th = raw_th.';
end
theta_hat = zeros(numel(t), 9);
for col = 1:9
    theta_hat(:, col) = interp1(th_t, raw_th(:, col), t, 'linear', 'extrap');
end

x_ref     = params.x0;
x_initial = x(1);
T         = t(end) - t(1);

%% Metrics
info_x        = stepinfo(x, t, x_ref, x_initial, 'SettlingTimeThreshold', 0.02);
rise_time     = info_x.RiseTime;
settling_time = info_x.SettlingTime;
overshoot     = info_x.Overshoot;

tail_start = max(1, floor(0.9 * numel(t)));
x_ss = mean(x(tail_start:end));
i_ss = mean(i(tail_start:end));
v_ss = mean(u_vol(tail_start:end));
e_ss = abs(x_ref - x_ss);

x_max = max(x); x_min = min(x);
i_max = max(i); i_min = min(i);
v_max = max(u_vol); v_min = min(u_vol);

tol = 1e-4;
i_sat_duration = trapz(t, double((i >= params.current_max - tol) | (i <= params.current_min + tol)));
v_sat_duration = trapz(t, double((u_vol >= params.voltage_max - tol) | (u_vol <= params.voltage_min + tol)));
proj_duration  = trapz(t, double(proj_sig > 0.5));

outside_layer = find(abs(s) > af.phi);
if isempty(outside_layer)
    reaching_time = 0.0;
elseif outside_layer(end) == numel(t)
    reaching_time = NaN;
else
    reaching_time = t(outside_layer(end) + 1) - t(1);
end
boundary_fraction = trapz(t, double(abs(s) <= af.phi)) / T;

delta_i        = i - params.i0;
delta_v        = u_vol - params.v0;
rms_delta_i    = sqrt(trapz(t, delta_i.^2) / T);
rms_delta_v    = sqrt(trapz(t, delta_v.^2) / T);
control_energy = trapz(t, delta_i.^2);
current_tv     = sum(abs(diff(i)));

rmse = sqrt(trapz(t, e.^2) / T);
mae  = trapz(t, abs(e)) / T;
IAE  = trapz(t, abs(e));
ISE  = trapz(t, e.^2);
ITAE = trapz(t, t .* abs(e));

fprintf('\n===== Nonlinear Cascaded AFSMC+PI Simulink Performance =====\n');
fprintf('Initial position:      %.6f m (%.4f mm)\n', x_initial, x_initial*1000);
fprintf('Reference position:    %.6f m (%.4f mm)\n', x_ref, x_ref*1000);
fprintf('Steady-state position: %.6f m (%.4f mm)\n', x_ss, x_ss*1000);
fprintf('Steady-state error:    %.6e m (%.6f mm)\n', e_ss, e_ss*1000);

fprintf('\n--- Position limits ---\n');
fprintf('Maximum position: %.4f mm\n', x_max*1000);
fprintf('Minimum position: %.4f mm\n', x_min*1000);

fprintf('\n--- Time-domain & Sliding/Adaptive metrics ---\n');
fprintf('Rise time:      %.6f s\n', rise_time);
fprintf('Settling time:  %.6f s\n', settling_time);
fprintf('Overshoot:      %.2f %%\n', overshoot);
fprintf('Reaching time:  %.6f s\n', reaching_time);
fprintf('In-BL fraction: %.2f %%\n', 100*boundary_fraction);
fprintf('Max |s| / Final |s|: %.6e / %.6e m/s\n', max(abs(s)), abs(s(end)));
fprintf('Delta_hat range: [%.4f, %.4f] m/s^2\n', min(delta_hat), max(delta_hat));
fprintf('Theta range:     [%.4f, %.4f] m/s^2 (Proj: %.4f s)\n', ...
    min(theta_hat(:)), max(theta_hat(:)), proj_duration);

fprintf('\n--- Control current & voltage ---\n');
fprintf('Steady-state current: %.6f A (range [%.6f, %.6f] A)\n', i_ss, i_min, i_max);
fprintf('Steady-state voltage: %.6f V (range [%.6f, %.6f] V)\n', v_ss, v_min, v_max);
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

%% Save results
afsmc_metrics = struct();
afsmc_metrics.rise_time = rise_time;
afsmc_metrics.settling_time = settling_time;
afsmc_metrics.overshoot = overshoot;
afsmc_metrics.steady_state_error = e_ss;
afsmc_metrics.reaching_time = reaching_time;
afsmc_metrics.boundary_fraction = boundary_fraction;
afsmc_metrics.x_max = x_max; afsmc_metrics.x_min = x_min;
afsmc_metrics.i_max = i_max; afsmc_metrics.i_min = i_min; afsmc_metrics.i_ss = i_ss;
afsmc_metrics.v_max = v_max; afsmc_metrics.v_min = v_min; afsmc_metrics.v_ss = v_ss;
afsmc_metrics.i_sat_duration = i_sat_duration;
afsmc_metrics.v_sat_duration = v_sat_duration;
afsmc_metrics.proj_duration  = proj_duration;
afsmc_metrics.rms_delta_i = rms_delta_i;
afsmc_metrics.rms_delta_v = rms_delta_v;
afsmc_metrics.control_energy = control_energy;
afsmc_metrics.current_tv = current_tv;
afsmc_metrics.rmse = rmse; afsmc_metrics.mae = mae;
afsmc_metrics.IAE = IAE; afsmc_metrics.ISE = ISE; afsmc_metrics.ITAE = ITAE;

afsmc_folder = fileparts(mfilename('fullpath'));
save(fullfile(afsmc_folder, 'afsmc_nominal_results.mat'), ...
    'afsmc_metrics', 't', 'x', 'v', 'i', 'ir', 'u_vol', 'e', 's', 'delta_hat', 'theta_hat');

%% Standardized 4-panel plot
figure('Name', 'Nonlinear Cascaded AFSMC+PI Performance', 'NumberTitle', 'off', 'Color', 'w');
subplot(4,1,1);
plot(t, x*1000, 'b-', 'LineWidth', 1.5); hold on;
yline(x_ref*1000, '--r', 'Reference', 'LineWidth', 1.2);
grid on; ylabel('Position (mm)');
title('Nonlinear Quanser Maglev Response with Cascaded AFSMC+PI Controller');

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