function results = validate_lqi_nonlinear(K_aug, x_ref, x_init)
%VALIDATE_LQI_NONLINEAR Validate cascaded LQI+PI on the 3rd-order nonlinear Quanser Maglev plant.
%
%   results = validate_lqi_nonlinear()
%   results = validate_lqi_nonlinear(K_aug)
%   results = validate_lqi_nonlinear(K_aug, x_ref, x_init)
%
% State vector X (6 states):
%   X(1) = x       : air gap position [m]
%   X(2) = v       : ball velocity [m/s]
%   X(3) = i_coil  : actual coil current [A]
%   X(4) = z_pos   : outer-loop integral state, z_dot = x - x_ref [m*s]
%   X(5) = int_lqi : outer-loop anti-windup / integral tracking state
%   X(6) = int_pi  : inner-loop PI current integrator state

    this_file  = mfilename('fullpath');
    lqi_folder = fileparts(this_file);
    proj_root  = fileparts(fileparts(lqi_folder));
    init_file  = fullfile(proj_root, 'Model', 'init_params.m');
    lqi_mat    = fullfile(lqi_folder, 'lqi_final.mat');

    run(init_file);
    p = params;

    if isfile(lqi_mat)
        S_lqi = load(lqi_mat);
    else
        S_lqi = struct();
    end

    if nargin < 1 || isempty(K_aug)
        if isfield(S_lqi, 'K_aug')
            K_aug = S_lqi.K_aug;
        else
            K_aug = [-602.3456023219, -10.1320942078, -4472.1359549996];
        end
    end
    validateattributes(K_aug, {'numeric'}, {'real','finite','vector','numel',3});
    K_aug = reshape(K_aug, 1, 3);
    p.K_aug = K_aug;

    % Inner-loop PI gains (identical to PIDF+PI baseline)
    if isfield(S_lqi, 'kpe') && isfield(S_lqi, 'kie') && isfield(S_lqi, 'Kbi')
        p.kpe = S_lqi.kpe;
        p.kie = S_lqi.kie;
        p.Kbi = S_lqi.Kbi;
    else
        p.kpe = (2 * 0.8 * 350 * p.tau_e - 1) / p.Ke;
        p.kie = (350^2 * p.tau_e) / p.Ke;
        p.Kbi = p.kie / p.kpe;
    end

    % Outer-loop anti-windup gain
    p.Kb_lqi = 50.0;

    if nargin < 2 || isempty(x_ref)
        x_ref = p.x0;
    end
    if nargin < 3 || isempty(x_init)
        x_init = 7e-3;
    end
    validateattributes(x_ref,  {'numeric'}, {'real','finite','scalar','positive'});
    validateattributes(x_init, {'numeric'}, {'real','finite','scalar','positive'});

    p.x_ref   = x_ref;
    p.x_init  = x_init;
    p.v_init  = 0.0;
    p.i_init  = p.i0;
    p.T_final = 2.0;

    X0 = [p.x_init; p.v_init; p.i_init; 0.0; 0.0; 0.0];
    opts = odeset('RelTol', 1e-8, 'AbsTol', 1e-10, 'MaxStep', 1e-3);

    [t, X] = ode45(@(t, st) cascaded_lqi_ode(t, st, p), [0, p.T_final], X0, opts);

    x_out     = X(:, 1);
    v_out     = X(:, 2);
    i_out     = X(:, 3);
    z_out     = X(:, 4);
    e_out     = x_out - p.x_ref;

    n_pts     = numel(t);
    ir_out    = zeros(n_pts, 1);
    v_vol_out = zeros(n_pts, 1);
    di_raw    = zeros(n_pts, 1);

    for idx = 1:n_pts
        [~, ir_out(idx), v_vol_out(idx), di_raw(idx)] = cascaded_lqi_ode(t(idx), X(idx, :)', p);
    end

    metrics = calculate_metrics(t, x_out, e_out, di_raw, i_out, v_vol_out, p);

    fprintf('\n=== Nonlinear 3rd-Order Cascaded LQI+PI Validation ===\n');
    fprintf('m = %.6g kg, g = %.6g m/s^2, k = %.6g, L = %.6g H\n', p.m, p.g, p.k, p.L);
    fprintf('x0 = %.6f mm, I0 = %.6f A, V0 = %.6f V\n', 1e3*p.x0, p.i0, p.v0);
    fprintf('T = %.3f s, x(0) = %.6f mm, x_ref = %.6f mm\n', p.T_final, 1e3*p.x_init, 1e3*p.x_ref);

    fprintf('\nMetrics:\n');
    fprintf('Rise time                 %.6f s\n',  metrics.rise_time);
    fprintf('Settling time             %.6f s\n',  metrics.settling_time);
    fprintf('Overshoot                 %.2f %%\n', metrics.overshoot_percent);
    fprintf('Steady-state error        %.6e m (%.6f mm)\n', metrics.steady_state_error, 1e3*metrics.steady_state_error);
    fprintf('RMSE                      %.6e mm\n', 1e3*metrics.rmse);
    fprintf('MAE                       %.6e mm\n', 1e3*metrics.mae);
    fprintf('IAE                       %.6e m*s\n',  metrics.iae);
    fprintf('ISE                       %.6e m^2*s\n',metrics.ise);
    fprintf('ITAE                      %.6e m*s^2\n',metrics.itae);
    fprintf('Maximum position          %.4f mm\n', 1e3*max(x_out));
    fprintf('Minimum position          %.4f mm\n', 1e3*min(x_out));
    fprintf('RMS delta-current         %.6f A\n',  metrics.rms_delta_i);
    fprintf('RMS delta-voltage         %.6f V\n',  metrics.rms_delta_v);
    fprintf('Control energy            %.6e A^2*s\n',metrics.control_energy);
    fprintf('Current sat duration      %.6f s\n',  metrics.i_sat_duration);
    fprintf('Voltage sat duration      %.6f s\n',  metrics.v_sat_duration);
    fprintf('Maximum current           %.6f A\n',  max(i_out));
    fprintf('Minimum current           %.6f A\n',  min(i_out));
    fprintf('Maximum voltage           %.6f V\n',  max(v_vol_out));
    fprintf('Minimum voltage           %.6f V\n',  min(v_vol_out));

    figure('Name', 'Nonlinear 3rd-Order Cascaded LQI+PI Validation', 'Color', 'w');
    tiledlayout(4, 1, 'TileSpacing', 'compact');

    nexttile;
    plot(t, 1e3*x_out, 'b-', 'LineWidth', 1.5); hold on;
    yline(1e3*p.x_ref, '--r', 'Reference', 'LineWidth', 1.2);
    grid on; ylabel('Position (mm)');
    title('3rd-Order Quanser Maglev Response with Cascaded LQI + PI');
    legend('x(t)', 'x_{ref}', 'Location', 'best');

    nexttile;
    plot(t, 1e3*e_out, 'k-', 'LineWidth', 1.4);
    grid on; ylabel('Error (mm)');
    title('Position error e = x - x_{ref}');

    nexttile;
    plot(t, ir_out, '--r', 'LineWidth', 1.2, 'DisplayName', 'I_{ref}'); hold on;
    plot(t, i_out,  'b-', 'LineWidth', 1.5, 'DisplayName', 'I_{actual}');
    yline(p.current_max, '--k', 'Max'); yline(p.current_min, '--k', 'Min');
    grid on; ylabel('Current (A)'); legend('Location', 'best');

    nexttile;
    plot(t, v_vol_out, 'm-', 'LineWidth', 1.5); hold on;
    yline(p.voltage_max, '--r', '+24V'); yline(p.voltage_min, '--k', '-24V');
    grid on; ylabel('Voltage (V)'); xlabel('Time (s)');

    results = struct();
    results.t         = t;
    results.x_out     = x_out;
    results.v_out     = v_out;
    results.i_out     = i_out;
    results.ir_out    = ir_out;
    results.v_vol_out = v_vol_out;
    results.z_out     = z_out;
    results.e_out     = e_out;
    results.metrics   = metrics;
    results.params    = p;

    save(fullfile(lqi_folder, 'lqi_nonlinear_validation.mat'), '-struct', 'results');
end

function [dX, ir_sat, v_sat, delta_i_raw] = cascaded_lqi_ode(~, st, p)
    x       = st(1);
    v       = st(2);
    i_coil  = st(3);
    z_pos   = st(4);
    int_lqi = st(5);
    int_pi  = st(6);

    pos = max(x, 1e-5);
    dx_pos = x - p.x0;
    dv_pos = v;
    e_track = x - p.x_ref;

    % Outer-loop LQI command: delta_i = -K_aug * [dx_pos; dv_pos; z_pos]
    delta_i_raw = -p.K_aug * [dx_pos; dv_pos; z_pos];
    ir_unsat    = p.i0 + delta_i_raw + int_lqi;
    ir_sat      = min(max(ir_unsat, p.current_min), p.current_max);

    dz_pos   = e_track;
    d_int_lqi = p.Kb_lqi * (ir_sat - ir_unsat);

    % Inner-loop PI current controller
    e_cur    = ir_sat - i_coil;
    v_unsat  = p.v0 + p.kpe * e_cur + int_pi;
    v_sat    = min(max(v_unsat, p.voltage_min), p.voltage_max);
    d_int_pi = p.kie * e_cur + p.Kbi * (v_sat - v_unsat);

    % 3rd-order nonlinear Quanser Maglev dynamics with L_eff(x) = L + k/x
    L_eff = p.L + p.k / pos;
    dx    = v;
    dv    = p.g - (p.k / (2 * p.m)) * (i_coil^2 / pos^2);
    di    = (-(p.R + p.Rs) * i_coil + (p.k / p.L) * (v / pos^2) * i_coil + v_sat) / L_eff;

    dX = [dx; dv; di; dz_pos; d_int_lqi; d_int_pi];
end

function metrics = calculate_metrics(t, x, e, di_raw, i_act, v_act, p)
    e0 = abs(e(1));
    if e0 == 0
        e0 = max(abs(e));
    end

    if x(1) > p.x_ref
        overshoot_percent = max(0, (p.x_ref - min(x)) / e0 * 100);
        rise_threshold = p.x_ref + 0.1 * e0;
        rise_idx = find(x <= rise_threshold, 1, 'first');
    else
        overshoot_percent = max(0, (max(x) - p.x_ref) / e0 * 100);
        rise_threshold = p.x_ref - 0.1 * e0;
        rise_idx = find(x >= rise_threshold, 1, 'first');
    end

    if isempty(rise_idx)
        rise_time = NaN;
    else
        rise_time = t(rise_idx) - t(1);
    end

    settling_band = 0.02 * e0;
    outside_band = find(abs(e) > settling_band);
    if isempty(outside_band)
        settling_time = 0;
    elseif outside_band(end) == numel(t)
        settling_time = NaN;
    else
        settling_time = t(outside_band(end) + 1) - t(1);
    end

    T = t(end) - t(1);
    tail_mask = t >= t(1) + 0.90 * T;
    steady_state_error = mean(abs(e(tail_mask)));

    i_sat_mask = (i_act <= p.current_min + 1e-4) | (i_act >= p.current_max - 1e-4);
    v_sat_mask = (v_act <= p.voltage_min + 1e-4) | (v_act >= p.voltage_max - 1e-4);

    delta_i = i_act - p.i0;
    delta_v = v_act - p.v0;

    metrics = struct();
    metrics.rise_time          = rise_time;
    metrics.settling_time      = settling_time;
    metrics.overshoot_percent  = overshoot_percent;
    metrics.steady_state_error = steady_state_error;
    metrics.rmse               = sqrt(trapz(t, e.^2) / T);
    metrics.mae                = trapz(t, abs(e)) / T;
    metrics.iae                = trapz(t, abs(e));
    metrics.ise                = trapz(t, e.^2);
    metrics.itae               = trapz(t, t .* abs(e));
    metrics.rms_delta_i        = sqrt(trapz(t, delta_i.^2) / T);
    metrics.rms_delta_v        = sqrt(trapz(t, delta_v.^2) / T);
    metrics.control_energy     = trapz(t, delta_i.^2);
    metrics.i_sat_duration     = trapz(t, double(i_sat_mask));
    metrics.v_sat_duration     = trapz(t, double(v_sat_mask));
    metrics.di_raw_peak        = max(abs(di_raw));
end