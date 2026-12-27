%% run_noise_4controllers_3rd_order.m
% Modular white Gaussian noise (AWGN) test for cascaded controllers on the
% 3rd-order nonlinear Quanser MAGLEV plant (no state estimator yet).
% Switch noise_level between 'gentle' and 'aggressive' to compare impact.

clear; clc; close all;

%% 1. Configuration (Noise Level & Plug-and-Play Controller List)
noise_level = 'aggressive';   % 'gentle' (10 um) | 'aggressive' (60 um)
rng_seed    = 42;
T_final     = 6.0;        % [s] Regulation + disturbance window for clear noise inspection
dt_noise    = 1e-3;       % [s] Regular grid for reproducible pre-generated noise

ctrl_list = {'PIDF+PI', 'LQI+PI', 'SMC+PI', 'AFSMC+PI'};

%% 2. Resolve Project Root, Output Folder & Load Nominal Plant / Controller Parameters
this_file  = mfilename('fullpath');
script_dir = fileparts(this_file);
proj_root  = find_project_root(script_dir);

results_dir = fullfile(proj_root, 'Results', '3rd_Order_Quanser', 'Noise_AWGN');
if ~isfolder(results_dir)
    mkdir(results_dir);
end

addpath(fullfile(proj_root, 'Controllers', 'Adaptive_Fuzzy_SMC'));
run(fullfile(proj_root, 'Model', 'init_params.m'));
p = params;

S_pid   = load(fullfile(proj_root, 'Controllers', 'PID', 'pid_final.mat'));
S_lqi   = load(fullfile(proj_root, 'Controllers', 'LQI', 'lqi_final.mat'));
S_smc   = load(fullfile(proj_root, 'Controllers', 'SMC', 'smc_final.mat'));
S_afsmc = load(fullfile(proj_root, 'Controllers', 'Adaptive_Fuzzy_SMC', 'afsmc_final.mat'));

% Standardized inner-loop PI gains
zeta_e = 0.8;
w_ne   = 350;
kpe = (2 * zeta_e * w_ne * p.tau_e - 1) / p.Ke;
kie = (w_ne^2 * p.tau_e) / p.Ke;
Kbi = kie / kpe;

% Outer-loop parameters bundle
cfg = struct();
if isfield(S_pid, 'pid_final') && isfield(S_pid.pid_final, 'Kp')
    cfg.Kp = S_pid.pid_final.Kp; cfg.Ki = S_pid.pid_final.Ki; cfg.Kd = S_pid.pid_final.Kd;
    cfg.N_pid = S_pid.pid_final.N; cfg.Kb_pid = S_pid.pid_final.Kb;
else
    cfg.Kp = -205.7890; cfg.Ki = -651.2897; cfg.Kd = -2.9127; cfg.N_pid = 500.0; cfg.Kb_pid = 50.0;
end

if isfield(S_lqi, 'K_aug')
    cfg.K_aug = reshape(S_lqi.K_aug, 1, 3);
else
    cfg.K_aug = [S_lqi.K1, S_lqi.K2, S_lqi.K3];
end
cfg.Kb_lqi = 50.0;

cfg.smc = S_smc.smc;
cfg.smc.phi = 1e-2;

cfg.af = S_afsmc.af;
cfg.af.phi = 1e-2;

%% 3. Generate Reproducible Sensor Noise (AWGN on Position Measurement)
t_grid = (0:dt_noise:T_final)';
[w_x_grid, sigma_x_m] = generate_position_noise(t_grid, 'awgn', noise_level, rng_seed);

x_init = 7.0e-3;
v_init = 0.0;
i_init = p.i0;
x_ref_fn = @(t) 6.0e-3;

%% 4. Run All Registered Controllers Under Identical Noisy Feedback
opts = odeset('RelTol', 1e-5, 'AbsTol', 1e-7, 'MaxStep', dt_noise);
results = struct();
summary_tbl = table();

for c_idx = 1:numel(ctrl_list)
    cname = ctrl_list{c_idx};
    X0 = get_initial_state(cname, x_init, v_init, i_init, p, cfg);

    [t_out, X_out] = ode45(@(tt, st) noisy_cascade_ode(tt, st, cname, p, cfg, ...
        x_ref_fn, dt_noise, w_x_grid, kpe, kie, Kbi), [0, T_final], X0, opts);

    n_pts = numel(t_out);
    x_true = X_out(:, 1);
    v_true = X_out(:, 2);
    i_act  = X_out(:, 3);

    w_x_out = interp1(t_grid, w_x_grid, t_out, 'linear', 'extrap');
    x_meas  = x_true + w_x_out;

    xref_v  = zeros(n_pts, 1);
    ir_v    = zeros(n_pts, 1);
    v_cmd_v = zeros(n_pts, 1);
    dhat_v  = zeros(n_pts, 1);

    for k_i = 1:n_pts
        [~, xr_k, ir_k, v_k, d_k] = noisy_cascade_ode(t_out(k_i), X_out(k_i, :)', ...
            cname, p, cfg, x_ref_fn, dt_noise, w_x_grid, kpe, kie, Kbi);
        xref_v(k_i)  = xr_k;
        ir_v(k_i)    = ir_k;
        v_cmd_v(k_i) = v_k;
        dhat_v(k_i)  = d_k;
    end

    e_true = x_true - xref_v;
    T_span = t_out(end) - t_out(1);

    rmse_mm     = 1e3 * sqrt(trapz(t_out, e_true.^2) / T_span);
    iae_ms      = trapz(t_out, abs(e_true));
    curr_tv_a   = sum(abs(diff(i_act)));
    rms_di_a    = sqrt(trapz(t_out, (i_act - p.i0).^2) / T_span);
    rms_dv_v    = sqrt(trapz(t_out, (v_cmd_v - p.v0).^2) / T_span);
    energy_a2s  = trapz(t_out, (i_act - p.i0).^2);
    vsat_dur_s  = trapz(t_out, double(abs(v_cmd_v) >= p.voltage_max - 1e-4));

    key = matlab.lang.makeValidName(cname);
    results.(key) = struct('t', t_out, 'x_true', x_true, 'x_meas', x_meas, ...
        'x_ref', xref_v, 'e_true', e_true, 'i_ref', ir_v, 'i', i_act, ...
        'v_cmd', v_cmd_v, 'delta_hat', dhat_v);

    summary_tbl = [summary_tbl; ...
        table(string(cname), rmse_mm, iae_ms, curr_tv_a, rms_di_a, rms_dv_v, ...
              energy_a2s, vsat_dur_s, ...
              'VariableNames', {'Controller', 'RMSE_mm', 'IAE_ms', 'CurrentTV_A', ...
                                'RMS_dI_A', 'RMS_dV_V', 'Energy_A2s', 'VolSatDur_s'})]; %#ok<AGROW>
end

fprintf('\n===== AWGN SENSOR NOISE TEST (%s: sigma_x = %.1f um, seed = %d) =====\n', ...
    upper(noise_level), 1e6 * sigma_x_m, rng_seed);
disp(summary_tbl);

%% 5. Visual Comparison Plot
colors_ctrl = [ ...
    0.10 0.45 0.85;  % PIDF+PI
    0.05 0.65 0.35;  % LQI+PI
    0.85 0.25 0.20;  % SMC+PI
    0.55 0.15 0.75]; % AFSMC+PI

figure('Name', sprintf('AWGN Noise Test (%s, %.1f um)', noise_level, 1e6*sigma_x_m), ...
    'Color', 'w', 'Position', [90 70 1120 760]);
tiledlayout(4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

ax1 = nexttile; hold(ax1, 'on');
for c_idx = 1:numel(ctrl_list)
    d = results.(matlab.lang.makeValidName(ctrl_list{c_idx}));
    plot(ax1, d.t, 1e3*d.x_true, 'Color', colors_ctrl(c_idx,:), 'LineWidth', 1.4, ...
        'DisplayName', ctrl_list{c_idx});
end
plot(ax1, [0 T_final], [6.0 6.0], '--k', 'LineWidth', 1.25, 'DisplayName', 'Setpoint');
ylabel(ax1, 'True Pos (mm)');
title(ax1, sprintf('3rd-Order Quanser Maglev Under Position AWGN (%s: \\sigma_x = %.1f \\mum, No Estimator)', ...
    noise_level, 1e6*sigma_x_m));
legend(ax1, 'Location', 'northeast', 'NumColumns', 4); grid(ax1, 'on');

ax2 = nexttile; hold(ax2, 'on');
for c_idx = 1:numel(ctrl_list)
    d = results.(matlab.lang.makeValidName(ctrl_list{c_idx}));
    plot(ax2, d.t, 1e3*d.e_true, 'Color', colors_ctrl(c_idx,:), 'LineWidth', 1.25);
end
yline(ax2, 0, ':k'); ylabel(ax2, 'True Err (mm)'); grid(ax2, 'on');

ax3 = nexttile; hold(ax3, 'on');
for c_idx = 1:numel(ctrl_list)
    d = results.(matlab.lang.makeValidName(ctrl_list{c_idx}));
    plot(ax3, d.t, d.i, 'Color', colors_ctrl(c_idx,:), 'LineWidth', 1.2);
end
ylabel(ax3, 'Current (A)'); grid(ax3, 'on');

ax4 = nexttile; hold(ax4, 'on');
for c_idx = 1:numel(ctrl_list)
    d = results.(matlab.lang.makeValidName(ctrl_list{c_idx}));
    plot(ax4, d.t, d.v_cmd, 'Color', colors_ctrl(c_idx,:), 'LineWidth', 1.15);
end
yline(ax4, p.voltage_max, '--r', '+24V');
yline(ax4, p.voltage_min, '--k', '-24V');
ylabel(ax4, 'Voltage (V)'); xlabel(ax4, 'Time (s)'); grid(ax4, 'on');

save(fullfile(results_dir, sprintf('noise_awgn_%s_4ctrl.mat', noise_level)), ...
    'results', 'summary_tbl', 'sigma_x_m', 'rng_seed');

%% 6. Plot Injected Position Sensor Noise w_x(t)
figure('Name', sprintf('Injected Sensor Noise (%s)', noise_level), ...
    'Color', 'w', 'Position', [130 110 1050 340]);
plot(t_grid, 1e6 * w_x_grid, 'Color', [0.25 0.25 0.25], 'LineWidth', 0.9);
yline( 1e6 * sigma_x_m, '--r', sprintf('+1\\sigma = +%.1f \\mum', 1e6*sigma_x_m), 'HandleVisibility', 'off');
yline(-1e6 * sigma_x_m, '--r', sprintf('-1\\sigma = -%.1f \\mum', 1e6*sigma_x_m), 'HandleVisibility', 'off');
xlim([0 T_final]);
xlabel('Time (s)');
ylabel('Noise w_x (\mum)');
title(sprintf('Injected Position Sensor AWGN (%s: \\sigma_x = %.1f \\mum, seed = %d)', ...
    noise_level, 1e6*sigma_x_m, rng_seed));
grid on;

%% ========================================================================
%  MODULAR HELPERS (Noise Generator, Initial State & Controller Dispatch)
%  ========================================================================
function [w_x, sigma_m] = generate_position_noise(t_vec, ntype, level, seed)
    rng(seed);
    switch lower(level)
        case 'gentle'
            sigma_m = 10e-6;  % 10 um
        case 'aggressive'
            sigma_m = 60e-6;  % 60 um
        otherwise
            error('Unknown noise_level: %s', level);
    end
    switch lower(ntype)
        case 'awgn'
            w_x = sigma_m * randn(size(t_vec));
        otherwise
            error('Unsupported noise type in current stage: %s', ntype);
    end
end

function X0 = get_initial_state(cname, x_init, v_init, i_init, p, cfg)
    d_filt0 = x_init - p.x0;
    switch cname
        case 'PIDF+PI'
            X0 = [x_init; v_init; i_init; 0.0; 0.0; d_filt0];           % 6 
        case 'LQI+PI'
            X0 = [x_init; v_init; i_init; 0.0; 0.0; 0.0; d_filt0];      % 7 
        case 'SMC+PI'
            X0 = [x_init; v_init; i_init; 0.0; d_filt0];                 % 5 
        case 'AFSMC+PI'
            X0 = [x_init; v_init; i_init; 0.0; cfg.af.theta_initial(:); d_filt0]; % 14 
        otherwise
            error('Unknown controller: %s', cname);
    end
end

function [dX, x_ref_t, ir_sat, v_sat, delta_hat] = noisy_cascade_ode(t, st, cname, ...
    p, cfg, x_ref_fn, dt_noise, w_x_grid, kpe, kie, Kbi)

    x_true = st(1);
    v_true = st(2);
    i_coil = st(3);
    int_pi = st(4);

    pos_true = max(x_true, 1e-5);
    x_ref_t  = x_ref_fn(t);

    % Noisy position measurement fed to outer loop (standardized filtered derivative for all controllers)
    idx_n = min(max(floor(t / dt_noise) + 1, 1), numel(w_x_grid));
    w_x_t = w_x_grid(idx_n);
    x_fb  = max(x_true + w_x_t, 1e-5);

    d_filt     = st(end);
    dx_meas    = x_fb - p.x0;
    d_filt_dot = cfg.N_pid * (dx_meas - d_filt);
    v_fb       = d_filt_dot;   % Standardized filtered velocity estimate for ALL controllers

    e_fb      = x_fb - x_ref_t;
    delta_hat = 0.0;
    extra_dX  = [];

    switch cname
        case 'PIDF+PI'
            int_pid   = st(5);
            e_pos     = x_ref_t - x_fb;
            % Note: for constant x_ref_t, d/dt(x_ref - x_fb) = -v_fb
            d_term    = -cfg.Kd * v_fb;
            ir_unsat  = p.i0 + cfg.Kp * e_pos + int_pid + d_term;
            ir_sat    = min(max(ir_unsat, p.current_min), p.current_max);
            d_int_pid = cfg.Ki * e_pos + cfg.Kb_pid * (ir_sat - ir_unsat);
            extra_dX  = d_int_pid;

        case 'LQI+PI'
            z_pos     = st(5);
            int_lqi   = st(6);
            dx_pos    = x_fb - p.x0;
            delta_i   = -cfg.K_aug * [dx_pos; v_fb; z_pos];
            ir_unsat  = p.i0 + delta_i + int_lqi;
            ir_sat    = min(max(ir_unsat, p.current_min), p.current_max);
            dz_pos    = e_fb;
            d_int_lqi = cfg.Kb_lqi * (ir_sat - ir_unsat);
            extra_dX  = [dz_pos; d_int_lqi];

        case 'SMC+PI'
            s_var    = v_fb + cfg.smc.lambda * e_fb;
            sat_s    = min(max(s_var / cfg.smc.phi, -1.0), 1.0);
            radicand = (2.0 * p.m * x_fb^2 / p.k) * ...
                       (p.g + cfg.smc.lambda * v_fb + cfg.smc.eta * sat_s);
            i_cmd    = sqrt(max(radicand, 0.0));
            ir_sat   = min(max(i_cmd, p.current_min), p.current_max);

        case 'AFSMC+PI'
            theta_hat = st(5:13);
            s_var     = v_fb + cfg.af.lambda * e_fb;
            sat_s     = min(max(s_var / cfg.af.phi, -1.0), 1.0);
            xi        = afsmc_fuzzy_basis(e_fb, s_var, cfg.af);
            delta_hat = theta_hat.' * xi;
            accel_cmd = p.g + cfg.af.lambda * v_fb + delta_hat + cfg.af.k_s * sat_s;
            radicand  = (2.0 * p.m * x_fb^2 / p.k) * accel_cmd;
            i_cmd     = sqrt(max(radicand, 0.0));
            ir_sat    = min(max(i_cmd, p.current_min), p.current_max);

            th_dot_raw = cfg.af.gamma * xi * s_var;
            th_dot     = th_dot_raw;
            low_b      = (theta_hat <= cfg.af.theta_min) & (th_dot_raw < 0.0);
            high_b     = (theta_hat >= cfg.af.theta_max) & (th_dot_raw > 0.0);
            th_dot(low_b | high_b) = 0.0;
            extra_dX   = th_dot;
    end

    % Inner current-loop PI
    e_cur    = ir_sat - i_coil;
    v_unsat  = p.v0 + kpe * e_cur + int_pi;
    v_sat    = min(max(v_unsat, p.voltage_min), p.voltage_max);
    d_int_pi = kie * e_cur + Kbi * (v_sat - v_unsat);

    % True 3rd-order Quanser Maglev plant
    L_eff = p.L + p.k / pos_true;
    dx    = v_true;
    dv    = p.g - (p.k / (2.0 * p.m)) * (i_coil^2 / pos_true^2);
    di    = (-(p.R + p.Rs) * i_coil + (p.k) * (v_true / pos_true^2) * i_coil + v_sat) / L_eff;

    dX = [dx; dv; di; d_int_pi; extra_dX(:); d_filt_dot];
end

function root_dir = find_project_root(start_dir)
    curr_dir = start_dir;
    for k = 1:8
        has_model = isfile(fullfile(curr_dir, 'Model', 'init_params.m'));
        has_ctrl  = isfolder(fullfile(curr_dir, 'Controllers'));
        if has_model && has_ctrl
            root_dir = curr_dir;
            return;
        end
        parent_dir = fileparts(curr_dir);
        if strcmp(parent_dir, curr_dir)
            break;
        end
        curr_dir = parent_dir;
    end
    error('Could not locate project root containing Model/init_params.m from:\n%s', start_dir);
end