%% analyze_lqi_nonlinear.m
% Analyze the nonlinear Maglev response with the LQI Simulink model.
%
% Required before running:
%   out = sim('lqi_simulink_nonlinear');
%
% Required To Workspace signals, all saved as Timeseries:
%   x_out, v_out, z_out, delta_i_out, i_out, e_out

clc;

%% Check simulation output
if ~exist('out', 'var')
    error(['Simulation output ''out'' was not found. ', ...
           'Run the LQI Simulink model first.']);
end

%% Extract required Timeseries signals
required_signals = {'x_out','v_out','z_out','delta_i_out','i_out','e_out'};
for n = 1:numel(required_signals)
    signal_name = required_signals{n};
    try
        signal = out.(signal_name);
    catch
        error(['Required signal ''', signal_name, ...
               ''' was not found in ''out''. Add a To Workspace block ', ...
               'with Save format = Timeseries.']);
    end
    if ~isa(signal, 'timeseries')
        error(['Signal ''', signal_name, ...
               ''' must be saved as a Timeseries.']);
    end
end

x_ts = out.x_out;
v_ts = out.v_out;
z_ts = out.z_out;
delta_i_ts = out.delta_i_out;
i_ts = out.i_out;
e_ts = out.e_out;

t = x_ts.Time(:);
x = x_ts.Data(:);

% Interpolate signals onto the position time vector if needed.
v = interp1(v_ts.Time(:), v_ts.Data(:), t, 'linear', 'extrap');
z = interp1(z_ts.Time(:), z_ts.Data(:), t, 'linear', 'extrap');
delta_i_raw = interp1(delta_i_ts.Time(:), delta_i_ts.Data(:), ...
                      t, 'linear', 'extrap');
i = interp1(i_ts.Time(:), i_ts.Data(:), t, 'linear', 'extrap');
e = interp1(e_ts.Time(:), e_ts.Data(:), t, 'linear', 'extrap');

%% Parameters
if exist('params', 'var')
    x0 = params.x0;
    i0 = params.i0;
else
    x0 = 8e-3;
    m = 0.1;
    g = 9.81;
    k = 6.146e-4;
    i0 = sqrt(m*g*x0^2/k);
end

if exist('x_reference', 'var')
    x_ref = x_reference;
else
    x_ref = x0;
end

current_min = 0;
current_max = 1;
x_initial = x(1);
T = t(end) - t(1);

if T <= 0
    error('The simulation time vector must contain a positive duration.');
end

%% Time-domain metrics
info_x = stepinfo(x, t, x_ref, x_initial, ...
                  'SettlingTimeThreshold', 0.02);

rise_time = info_x.RiseTime;
settling_time = info_x.SettlingTime;
overshoot = info_x.Overshoot;

%% Steady-state values: final 10 percent of the simulation
steady_mask = t >= t(1) + 0.90*T;
if ~any(steady_mask)
    steady_mask(end) = true;
end

x_ss = mean(x(steady_mask));
i_ss = mean(i(steady_mask));
e_ss_signed = mean(e(steady_mask));
e_ss_abs = mean(abs(e(steady_mask)));
z_ss = mean(z(steady_mask));

%% Position limits
x_max = max(x);
x_min = min(x);
initial_upper_excursion = max(0, x_max - x_initial);
undershoot_below_reference = max(0, x_ref - x_min);

%% Current and saturation metrics
current_max_measured = max(i);
current_min_measured = min(i);

upper_tolerance = 1e-4;
lower_tolerance = 1e-4;
upper_sat_mask = i >= current_max - upper_tolerance;
lower_sat_mask = i <= current_min + lower_tolerance;

upper_sat_duration = trapz(t, double(upper_sat_mask));
lower_sat_duration = trapz(t, double(lower_sat_mask));
saturation_duration = upper_sat_duration + lower_sat_duration;

% The applied current perturbation is preferred for effort metrics because it
% is the signal actually delivered to the plant after saturation.
delta_i_applied = i - i0;

%% Effort and error indices
rms_delta_i_raw = sqrt(trapz(t, delta_i_raw.^2) / T);
rms_delta_i_applied = sqrt(trapz(t, delta_i_applied.^2) / T);

control_energy_raw = trapz(t, delta_i_raw.^2);
control_energy_applied = trapz(t, delta_i_applied.^2);
absolute_effort_applied = trapz(t, abs(delta_i_applied));

% Time-weighted metrics are important because variable-step Simulink/ode45
% solvers do not necessarily return uniformly spaced output samples.
rmse = sqrt(trapz(t, e.^2) / T);
mae = trapz(t, abs(e)) / T;
IAE = trapz(t, abs(e));
ISE = trapz(t, e.^2);
ITAE = trapz(t, t.*abs(e));

%% Display
fprintf('\n=================================================\n');
fprintf('LQI PERFORMANCE - NONLINEAR SIMULINK MODEL\n');
fprintf('=================================================\n');
fprintf('Initial position:       %.6f m (%.6f mm)\n', ...
        x_initial, 1000*x_initial);
fprintf('Nominal x0:             %.6f m (%.6f mm)\n', ...
        x0, 1000*x0);
fprintf('Reference position:     %.6f m (%.6f mm)\n', ...
        x_ref, 1000*x_ref);
fprintf('Equilibrium current i0: %.9f A\n', i0);
fprintf('Simulation duration:    %.6f s\n', T);

fprintf('\nTime-domain metrics:\n');
fprintf('Rise time:              %.9g s\n', rise_time);
fprintf('Settling time:          %.9g s\n', settling_time);
fprintf('Overshoot:              %.9g %%\n', overshoot);

fprintf('\nSteady-state values:\n');
fprintf('Steady-state position:  %.9f m (%.9f mm)\n', ...
        x_ss, 1000*x_ss);
fprintf('Signed steady-state e:  %.9e m\n', e_ss_signed);
fprintf('Absolute steady-state e %.9e m (%.9e mm)\n', ...
        e_ss_abs, 1000*e_ss_abs);
fprintf('Steady-state current:   %.9f A\n', i_ss);
fprintf('Steady-state z:         %.9e m*s\n', z_ss);

fprintf('\nPosition limits:\n');
fprintf('Maximum position:       %.9f mm\n', 1000*x_max);
fprintf('Minimum position:       %.9f mm\n', 1000*x_min);
fprintf('Excursion above initial %.9f mm\n', 1000*initial_upper_excursion);
fprintf('Below-reference motion: %.9f mm\n', 1000*undershoot_below_reference);

fprintf('\nPhysical current:\n');
fprintf('Maximum current:        %.9f A\n', current_max_measured);
fprintf('Minimum current:        %.9f A\n', current_min_measured);
fprintf('Upper saturation time:  %.9g s\n', upper_sat_duration);
fprintf('Lower saturation time:  %.9g s\n', lower_sat_duration);
fprintf('Total saturation time:  %.9g s\n', saturation_duration);

fprintf('\nControl effort:\n');
fprintf('RMS raw delta-current:  %.9g A\n', rms_delta_i_raw);
fprintf('RMS applied delta-i:    %.9g A\n', rms_delta_i_applied);
fprintf('Raw control energy:     %.9e A^2*s\n', control_energy_raw);
fprintf('Applied control energy: %.9e A^2*s\n', control_energy_applied);
fprintf('Applied absolute effort %.9e A*s\n', absolute_effort_applied);

fprintf('\nError indices:\n');
fprintf('RMSE:                   %.9e m (%.9e mm)\n', rmse, 1000*rmse);
fprintf('MAE:                    %.9e m (%.9e mm)\n', mae, 1000*mae);
fprintf('IAE:                    %.9e m*s\n', IAE);
fprintf('ISE:                    %.9e m^2*s\n', ISE);
fprintf('ITAE:                   %.9e m*s^2\n', ITAE);

%% Save metrics and time histories
lqi_metrics = struct();
lqi_metrics.rise_time = rise_time;
lqi_metrics.settling_time = settling_time;
lqi_metrics.overshoot = overshoot;
lqi_metrics.x0 = x0;
lqi_metrics.x_ref = x_ref;
lqi_metrics.x_initial = x_initial;
lqi_metrics.x_ss = x_ss;
lqi_metrics.e_ss_signed = e_ss_signed;
lqi_metrics.e_ss_abs = e_ss_abs;
lqi_metrics.z_ss = z_ss;
lqi_metrics.x_max = x_max;
lqi_metrics.x_min = x_min;
lqi_metrics.i_max = current_max_measured;
lqi_metrics.i_min = current_min_measured;
lqi_metrics.i_ss = i_ss;
lqi_metrics.upper_sat_duration = upper_sat_duration;
lqi_metrics.lower_sat_duration = lower_sat_duration;
lqi_metrics.saturation_duration = saturation_duration;
lqi_metrics.rms_delta_i_raw = rms_delta_i_raw;
lqi_metrics.rms_delta_i_applied = rms_delta_i_applied;
lqi_metrics.control_energy_raw = control_energy_raw;
lqi_metrics.control_energy_applied = control_energy_applied;
lqi_metrics.absolute_effort_applied = absolute_effort_applied;
lqi_metrics.rmse = rmse;
lqi_metrics.mae = mae;
lqi_metrics.IAE = IAE;
lqi_metrics.ISE = ISE;
lqi_metrics.ITAE = ITAE;

save('lqi_nominal_results.mat', ...
     'lqi_metrics', 't', 'x', 'v', 'z', 'delta_i_raw', ...
     'delta_i_applied', 'i', 'e');

%% Plots
figure('Name', 'Nonlinear LQI Performance', 'NumberTitle', 'off', ...
       'Color', 'w');

tiledlayout(4,1, 'TileSpacing', 'compact');

nexttile;
plot(t, 1000*x, 'LineWidth', 1.4); hold on;
yline(1000*x_ref, '--r', 'Reference', 'LineWidth', 1.1);
yline(1000*x0, ':k', 'x_0', 'LineWidth', 1.0);
grid on;
ylabel('Position (mm)');
title('Nonlinear Maglev Response with LQI');
legend('x(t)', 'x_{ref}', 'x_0', 'Location', 'best');

nexttile;
plot(t, 1000*e, 'LineWidth', 1.3);
grid on;
ylabel('Error (mm)');
title('Tracking error e = x - x_{ref}');

nexttile;
plot(t, i, 'LineWidth', 1.3); hold on;
yline(current_max, '--r', 'Upper limit');
yline(current_min, '--k', 'Lower limit');
grid on;
ylabel('Current (A)');
title('Applied physical current');

nexttile;
plot(t, z, 'LineWidth', 1.2); hold on;
plot(t, delta_i_raw, 'LineWidth', 1.1);
grid on;
ylabel('State / current');
xlabel('Time (s)');
title('Integral state and raw current perturbation');
legend('z(t)', '\Delta i_{raw}(t)', 'Location', 'best');
