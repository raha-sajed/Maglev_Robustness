function results = validate_lqi_nonlinear(K_aug, x_ref, x_init)
%VALIDATE_LQI_NONLINEAR Validate the final LQI on the nonlinear maglev plant.
%
%   results = validate_lqi_nonlinear()
%   results = validate_lqi_nonlinear(K_aug)
%   results = validate_lqi_nonlinear(K_aug, x_ref, x_init)
%
% x0, x_ref, and x_init are independent quantities:
%   x0     : nominal equilibrium/linearization position
%   x_ref  : commanded reference position
%   x_init : initial plant position
%
% Example with a reference different from the nominal equilibrium:
%   results = validate_lqi_nonlinear([], 7.5e-3, 9e-3);
%
% The model is:
%   m*x_ddot = m*g - k*i^2/x^2
%
% The LQI controller uses separate nominal and reference coordinates:
%   dx      = x - x0       (nominal linearization point)
%   z_dot   = x - x_ref    (commanded reference)
%   delta_i = -K_aug*[dx; v; z]
%   i       = sat(i0 + delta_i, 0, 1)
%
% If x_ref ~= x0, the integral state supplies the required steady-state
% current adjustment. Do not replace x0 by x_ref in the state-feedback term.
%
% Required validation conditions:
%   x(0) = 9 mm, x_ref = 8 mm, v(0) = 0, z(0) = 0, T = 2 s
%
% The returned structure contains:
%   t, x_out, v_out, z_out, delta_i_out, i_out, e_out, metrics, params
%
% delta_i_out is the raw LQI current perturbation before current saturation.
% The applied perturbation is available as i_out - i0.

    %% Nominal plant and experiment parameters
    p.m       = 0.1;
    p.g       = 9.81;
    p.k       = 6.146e-4;
    p.x0      = 8e-3;      % nominal equilibrium / linearization point
    p.x_ref   = p.x0;       % default command; can be overridden by x_ref
    p.i_min   = 0.0;
    p.i_max   = 1.0;
    p.i0      = sqrt(p.m*p.g*p.x0^2/p.k);

    p.x_init  = 9e-3;      % default initial position
    p.v_init  = 0.0;
    p.z_init  = 0.0;
    p.T_final = 2.0;

    % Final LQI gains from design_lqi.m.
    % The negative signs are expected because the linearized input gain B is negative.
    if nargin < 1 || isempty(K_aug)
        K_aug = [-219.6725879358, -10.3516697599, -1000.0000000000];
    end
    validateattributes(K_aug, {'numeric'}, {'real','finite','vector','numel',3});
    K_aug = reshape(K_aug, 1, 3);
    p.K_aug = K_aug;

    % x_ref and x_init are optional and independent from x0.
    if nargin < 2 || isempty(x_ref)
        x_ref = p.x0;
    end
    if nargin < 3 || isempty(x_init)
        x_init = 9e-3;
    end
    validateattributes(x_ref, {'numeric'}, {'real','finite','scalar','positive'});
    validateattributes(x_init, {'numeric'}, {'real','finite','scalar','positive'});
    p.x_ref = x_ref;
    p.x_init = x_init;

    %% Nonlinear simulation
    X0 = [p.x_init; p.v_init; p.z_init];
    t_span = [0, p.T_final];
    ode_options = odeset( ...
        'RelTol', 1e-8, ...
        'AbsTol', 1e-10, ...
        'MaxStep', 1e-3);

    [t, X] = ode45(@(t, X) nonlinear_lqi_ode(t, X, p), ...
                   t_span, X0, ode_options);

    x_out = X(:,1);
    v_out = X(:,2);
    z_out = X(:,3);
    e_out = x_out - p.x_ref;

    delta_i_out = zeros(size(t));
    i_unsat_out = zeros(size(t));
    i_out = zeros(size(t));
    for n = 1:numel(t)
        [delta_i_out(n), i_unsat_out(n), i_out(n)] = ...
            lqi_control(x_out(n), v_out(n), z_out(n), p);
    end
    applied_delta_i_out = i_out - p.i0;

    %% Metrics
    metrics = calculate_metrics(t, x_out, e_out, delta_i_out, ...
                                applied_delta_i_out, i_unsat_out, i_out, p);

    %% Display results
    fprintf('\n=== Nonlinear LQI validation ===\n');
    fprintf('m = %.6g kg, g = %.6g m/s^2, k = %.6g\n', p.m, p.g, p.k);
    fprintf('x0 = %.6f mm, i0 = %.9f A\n', 1e3*p.x0, p.i0);
    fprintf('T = %.3f s, x(0) = %.6f mm, x_ref = %.6f mm\n', ...
            p.T_final, 1e3*p.x_init, 1e3*p.x_ref);
    fprintf('\nMetrics:\n');
    fprintf('Rise time                 %.9g s\n',  metrics.rise_time);
    fprintf('Settling time             %.9g s\n',  metrics.settling_time);
    fprintf('Overshoot                 %.9g %%\n', metrics.overshoot_percent);
    fprintf('Steady-state error        %.9g mm\n', 1e3*metrics.steady_state_error);
    fprintf('RMSE                      %.9g mm\n', 1e3*metrics.rmse);
    fprintf('MAE                       %.9g mm\n', 1e3*metrics.mae);
    fprintf('IAE                       %.9g m*s\n',  metrics.iae);
    fprintf('ISE                       %.9g m^2*s\n',metrics.ise);
    fprintf('ITAE                      %.9g m*s^2\n',metrics.itae);
    fprintf('Maximum position          %.9g mm\n', 1e3*max(x_out));
    fprintf('Minimum position          %.9g mm\n', 1e3*min(x_out));
    fprintf('RMS current perturbation  %.9g A\n',  metrics.rms_current_perturbation);
    fprintf('Control energy            %.9g A^2*s\n',metrics.control_energy);
    fprintf('Absolute effort           %.9g A*s\n',  metrics.absolute_effort);
    fprintf('Maximum current           %.9g A\n',   max(i_out));
    fprintf('Minimum current           %.9g A\n',   min(i_out));
    fprintf('Saturation duration       %.9g s\n',   metrics.saturation_duration);
    fprintf('Final position            %.9g mm\n',  1e3*x_out(end));
    fprintf('Final integral state z    %.9g m*s\n', z_out(end));

    %% Plots
    figure('Name', 'Nonlinear LQI validation', 'Color', 'w');
    tiledlayout(3,1, 'TileSpacing', 'compact');

    nexttile;
    plot(t, 1e3*x_out, 'LineWidth', 1.3); hold on;
    yline(1e3*p.x_ref, '--', 'Reference', 'LineWidth', 1.0);
    grid on; ylabel('Position (mm)');
    title('Nonlinear LQI: position response');
    legend('x(t)', 'x_{ref}', 'Location', 'best');

    nexttile;
    plot(t, i_out, 'LineWidth', 1.3); hold on;
    yline(p.i_min, '--', 'i_{min}');
    yline(p.i_max, '--', 'i_{max}');
    grid on; ylabel('Current (A)');
    title('Applied coil current');
    legend('i(t)', 'Location', 'best');

    nexttile;
    plot(t, z_out, 'LineWidth', 1.3); hold on;
    plot(t, delta_i_out, 'LineWidth', 1.1);
    grid on; xlabel('Time (s)');
    ylabel('State / current');
    title('Integral state and raw current perturbation');
    legend('z(t)', '\Delta i_{raw}(t)', 'Location', 'best');

    %% Return and save a reproducible result structure
    results = struct();
    results.t = t;
    results.x_out = x_out;
    results.v_out = v_out;
    results.z_out = z_out;
    results.delta_i_out = delta_i_out;
    results.i_unsat_out = i_unsat_out;
    results.i_out = i_out;
    results.applied_delta_i_out = applied_delta_i_out;
    results.e_out = e_out;
    results.metrics = metrics;
    results.params = p;

    save('lqi_nonlinear_validation.mat', '-struct', 'results');

    % CSV is convenient for later controller-to-controller comparisons.
    output_table = table(t, x_out, v_out, z_out, e_out, delta_i_out, ...
                         i_unsat_out, i_out, applied_delta_i_out, ...
        'VariableNames', {'time_s','position_m','velocity_mps','integral_state_m_s', ...
                          'error_m','delta_i_raw_A','current_unsat_A', ...
                          'current_A','delta_i_applied_A'});
    writetable(output_table, 'lqi_nonlinear_validation_timeseries.csv');
end

function dX = nonlinear_lqi_ode(~, X, p)
    x = X(1);
    v = X(2);
    z = X(3);

    % The model is singular at x = 0. This guard is only numerical protection;
    % it should never activate for a valid nominal closed-loop simulation.
    if x <= 0
        error('Maglev position reached x <= 0; the model left its valid range.');
    end

    [~, ~, i] = lqi_control(x, v, z, p);
    e = x - p.x_ref;

    dX = [ ...
        v;
        p.g - (p.k/p.m)*(i^2/x^2);
        e];
end

function [delta_i, i_unsat, i] = lqi_control(x, v, z, p)
    dx = x - p.x0;
    delta_i = -p.K_aug * [dx; v; z];
    i_unsat = p.i0 + delta_i;
    i = min(max(i_unsat, p.i_min), p.i_max);
end

function metrics = calculate_metrics(t, x, e, delta_i_raw, delta_i_applied, i_unsat, i, p)
    e0 = abs(e(1));
    if e0 == 0
        e0 = max(abs(e));
    end

    % For the specified experiment the motion is downward (9 mm -> 8 mm).
    % This definition matches the usual percentage overshoot for that motion.
    if x(1) > p.x_ref
        overshoot_percent = max(0, (p.x_ref - min(x))/e0*100);
        rise_threshold = p.x_ref + 0.1*e0;
        rise_idx = find(x <= rise_threshold, 1, 'first');
    else
        overshoot_percent = max(0, (max(x) - p.x_ref)/e0*100);
        rise_threshold = p.x_ref - 0.1*e0;
        rise_idx = find(x >= rise_threshold, 1, 'first');
    end

    if isempty(rise_idx)
        rise_time = NaN;
    else
        rise_time = t(rise_idx) - t(1);
    end

    settling_band = 0.02*e0;
    outside_band = find(abs(e) > settling_band);
    if isempty(outside_band)
        settling_time = 0;
    elseif outside_band(end) == numel(t)
        settling_time = NaN;
    else
        settling_time = t(outside_band(end) + 1) - t(1);
    end

    tail_count = max(1, round(0.05*numel(e)));
    steady_state_error = mean(abs(e(end-tail_count+1:end)));

    saturation_mask = (i <= p.i_min + 1e-10) | (i >= p.i_max - 1e-10);

    metrics = struct();
    metrics.rise_time = rise_time;
    metrics.settling_time = settling_time;
    metrics.overshoot_percent = overshoot_percent;
    metrics.steady_state_error = steady_state_error;
    % ode45 uses adaptive, nonuniform output times. Use time-weighted
    % definitions so these metrics remain comparable with Simulink/PID.
    simulation_duration = t(end) - t(1);
    metrics.rmse = sqrt(trapz(t, e.^2) / simulation_duration);
    metrics.mae = trapz(t, abs(e)) / simulation_duration;
    metrics.iae = trapz(t, abs(e));
    metrics.ise = trapz(t, e.^2);
    metrics.itae = trapz(t, t.*abs(e));
    metrics.rms_current_perturbation = ...
        sqrt(trapz(t, delta_i_applied.^2) / simulation_duration);
    metrics.control_energy = trapz(t, delta_i_applied.^2);
    metrics.absolute_effort = trapz(t, abs(delta_i_applied));
    metrics.saturation_duration = trapz(t, double(saturation_mask));
    metrics.raw_current_perturbation_peak = max(abs(delta_i_raw));
    metrics.current_limit_violation_before_saturation = ...
        trapz(t, double((i_unsat < p.i_min) | (i_unsat > p.i_max)));
end
