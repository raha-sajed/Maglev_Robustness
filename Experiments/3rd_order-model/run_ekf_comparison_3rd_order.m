%% run_ekf_comparison_3rd_order.m
% Self-contained closed-loop comparison of Without-EKF vs. With-EKF across
% all four cascaded controllers (PIDF+PI, LQI+PI, SMC+PI, AFSMC+PI) on the
% 3rd-order nonlinear Quanser MAGLEV plant under reproducible position AWGN.
% Uses interval-wise ode45 (step Ts = 1 ms) and embeds the RK4 + analytic
% Jacobian + Van Loan Qd + Joseph covariance update logic internally.

clear; clc; close all;

%% 1. Configuration (Noise Level, Sampling & Plug-and-Play Controller List)
noise_level = 'gentle';     % 'gentle' (10 um) | 'aggressive' (60 um)
rng_seed    = 42;
T_final     = 6.0;          % [s] Simulation duration
Ts          = 1e-3;         % [s] Discrete sampling & EKF update interval (1 kHz)

ctrl_list = {'PIDF+PI', 'LQI+PI', 'SMC+PI', 'AFSMC+PI'};

%% 2. Resolve Project Root, Output Folder & Load Parameters
this_file  = mfilename('fullpath');
script_dir = fileparts(this_file);
proj_root  = find_project_root(script_dir);

results_dir = fullfile(proj_root, 'Results', '3rd_Order_Quanser', 'Estimator_EKF');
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

% Outer-loop controller parameter bundle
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

%% 3. Generate Reproducible Position Sensor Noise & Internal EKF Settings
N_steps = round(T_final / Ts);
t_grid  = (0:N_steps)' * Ts;
[w_x_grid, sigma_x_m] = generate_position_noise(t_grid, 'awgn', noise_level, rng_seed);

ekf_cfg = struct();
ekf_cfg.Ts           = Ts;
ekf_cfg.m            = p.m;
ekf_cfg.k            = p.k;
ekf_cfg.g            = p.g;
ekf_cfg.sigma_meas_m = sigma_x_m;
ekf_cfg.q_acc        = 1e-6;                 % Continuous acceleration diffusion [m^2/s^3]
ekf_cfg.x_floor_m    = 1e-4;
ekf_cfg.i_bounds     = [p.current_min, p.current_max];
ekf_cfg.P0           = diag([(0.1e-3)^2, (0.01)^2]);

x_init    = 7.0e-3;
v_init    = 0.0;
i_init    = p.i0;
x_ref_val = 6.0e-3;

%% 4. Run Interval-Wise ode45 for 'No_EKF' and 'With_EKF'
tic;
ode_opts = odeset('RelTol', 1e-6, 'AbsTol', 1e-8);
modes    = {'No_EKF', 'With_EKF'};
sim_res  = struct();

for m_idx = 1:numel(modes)
    mode_name = modes{m_idx};
    use_ekf   = strcmp(mode_name, 'With_EKF');

    for c_idx = 1:numel(ctrl_list)
        cname = ctrl_list{c_idx};
        key   = matlab.lang.makeValidName(cname);

        sim_res.(mode_name).(key) = simulate_interval_ode45( ...
            cname, use_ekf, N_steps, Ts, w_x_grid, ode_opts, ...
            x_init, v_init, i_init, x_ref_val, p, cfg, ekf_cfg, kpe, kie, Kbi);
    end
end
elapsed_s = toc;
fprintf('Completed all 8 interval-wise ode45 runs (4 controllers x 2 modes) in %.2f s.\n', elapsed_s);

%% 5. Build Numerical Comparison & Improvement Table
comp_tbl = table();

for c_idx = 1:numel(ctrl_list)
    cname = ctrl_list{c_idx};
    key   = matlab.lang.makeValidName(cname);

    d_no  = sim_res.No_EKF.(key);
    d_ekf = sim_res.With_EKF.(key);

    tv_red_pct   = (1.0 - d_ekf.CurrentTV_A / d_no.CurrentTV_A) * 100.0;
    dv_red_pct   = (1.0 - d_ekf.RMS_dV_V    / d_no.RMS_dV_V)    * 100.0;
    rmse_red_pct = (1.0 - d_ekf.RMSE_mm     / d_no.RMSE_mm)     * 100.0;

    comp_tbl = [comp_tbl; ...
        table(string(cname), ...
              d_no.RMSE_mm, d_ekf.RMSE_mm, rmse_red_pct, ...
              d_no.CurrentTV_A, d_ekf.CurrentTV_A, tv_red_pct, ...
              d_no.RMS_dV_V, d_ekf.RMS_dV_V, dv_red_pct, ...
              d_no.VolSatDur_s, d_ekf.VolSatDur_s, ...
              d_ekf.EstPosRMSE_um, d_ekf.EstVelRMSE_mms, ...
              'VariableNames', {'Controller', ...
                                'RMSE_NoEKF_mm', 'RMSE_EKF_mm', 'RMSE_Imp_pct', ...
                                'TV_NoEKF_A', 'TV_EKF_A', 'TV_Red_pct', ...
                                'RMSdV_NoEKF_V', 'RMSdV_EKF_V', 'RMSdV_Red_pct', ...
                                'SatDur_NoEKF_s', 'SatDur_EKF_s', ...
                                'EKF_PosRMSE_um', 'EKF_VelRMSE_mms'})]; %#ok<AGROW>
end

fprintf('\n===== WITH-EKF VS WITHOUT-EKF COMPARISON (%s AWGN: sigma_x = %.1f um) =====\n', ...
    upper(noise_level), 1e6 * sigma_x_m);
disp(comp_tbl);

%% 6. Figure 1: Overview of All 4 Controllers WITH EKF
colors_ctrl = [ ...
    0.10 0.45 0.85;  % PIDF+PI
    0.05 0.65 0.35;  % LQI+PI
    0.85 0.25 0.20;  % SMC+PI
    0.55 0.15 0.75]; % AFSMC+PI

figure('Name', sprintf('All 4 Controllers WITH EKF (%s, %.1f um)', noise_level, 1e6*sigma_x_m), ...
    'Color', 'w', 'Position', [60 60 1160 780]);
tl_all = tiledlayout(4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

ax1 = nexttile(tl_all); hold(ax1, 'on');
for c_idx = 1:numel(ctrl_list)
    d = sim_res.With_EKF.(matlab.lang.makeValidName(ctrl_list{c_idx}));
    plot(ax1, d.t, 1e3*d.x_true, 'Color', colors_ctrl(c_idx,:), 'LineWidth', 1.4, ...
        'DisplayName', [ctrl_list{c_idx} ' (EKF)']);
end
plot(ax1, [0 T_final], [6.0 6.0], '--k', 'LineWidth', 1.25, 'DisplayName', 'Setpoint');
ylabel(ax1, 'True Pos (mm)');
title(ax1, sprintf('All 4 Cascaded Controllers WITH EKF Under %s AWGN (\\sigma_x = %.1f \\mum)', ...
    noise_level, 1e6*sigma_x_m));
lgd = legend(ax1, 'Orientation', 'horizontal', 'NumColumns', 5);
lgd.Layout.Tile = 'north';
grid(ax1, 'on');

ax2 = nexttile(tl_all); hold(ax2, 'on');
for c_idx = 1:numel(ctrl_list)
    d = sim_res.With_EKF.(matlab.lang.makeValidName(ctrl_list{c_idx}));
    plot(ax2, d.t, 1e3*d.e_true, 'Color', colors_ctrl(c_idx,:), 'LineWidth', 1.2);
end
yline(ax2, 0, ':k', 'HandleVisibility', 'off');
ylabel(ax2, 'True Err (mm)'); grid(ax2, 'on');

ax3 = nexttile(tl_all); hold(ax3, 'on');
for c_idx = 1:numel(ctrl_list)
    d = sim_res.With_EKF.(matlab.lang.makeValidName(ctrl_list{c_idx}));
    plot(ax3, d.t, d.i, 'Color', colors_ctrl(c_idx,:), 'LineWidth', 1.15);
end
ylabel(ax3, 'Current (A)'); grid(ax3, 'on');

ax4 = nexttile(tl_all); hold(ax4, 'on');
for c_idx = 1:numel(ctrl_list)
    d = sim_res.With_EKF.(matlab.lang.makeValidName(ctrl_list{c_idx}));
    plot(ax4, d.t, d.v_cmd, 'Color', colors_ctrl(c_idx,:), 'LineWidth', 1.1);
end
yline(ax4, p.voltage_max, '--r', '+24V', 'HandleVisibility', 'off');
yline(ax4, p.voltage_min, '--k', '-24V', 'HandleVisibility', 'off');
ylabel(ax4, 'Voltage (V)'); xlabel(ax4, 'Time (s)'); grid(ax4, 'on');

%% 7. Figures 2..5: Per-Controller Comparison (No EKF vs With EKF + Zoom)
for c_idx = 1:numel(ctrl_list)
    cname = ctrl_list{c_idx};
    key   = matlab.lang.makeValidName(cname);
    d_no  = sim_res.No_EKF.(key);
    d_ekf = sim_res.With_EKF.(key);
    col_c = colors_ctrl(c_idx, :);

    figure('Name', sprintf('%s: No EKF vs With EKF (%s)', cname, noise_level), ...
        'Color', 'w', 'Position', [90 + 25*c_idx, 70 + 20*c_idx, 1180, 760]);
    tl_c = tiledlayout(3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

    % Position (0..0.35s & 1.0..1.5s)
    ax_p1 = nexttile(tl_c, 1); hold(ax_p1, 'on');
    plot(ax_p1, d_no.t, 1e3*d_no.x_true, '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.2, 'DisplayName', 'No EKF');
    plot(ax_p1, d_ekf.t, 1e3*d_ekf.x_true, '-', 'Color', col_c, 'LineWidth', 1.5, 'DisplayName', 'With EKF');
    plot(ax_p1, [0 0.35], [6.0 6.0], ':k', 'LineWidth', 1.2, 'DisplayName', 'Setpoint');
    xlim(ax_p1, [0 0.35]); ylabel(ax_p1, 'Pos (mm)');
    title(ax_p1, sprintf('%s — Transient Pos (0 - 0.35s)', cname));
    legend(ax_p1, 'Location', 'northeast'); grid(ax_p1, 'on');

    ax_p2 = nexttile(tl_c, 2); hold(ax_p2, 'on');
    plot(ax_p2, d_no.t, 1e3*d_no.x_true, '--', 'Color', [0.5 0.5 0.5], 'LineWidth', 1.2);
    plot(ax_p2, d_ekf.t, 1e3*d_ekf.x_true, '-', 'Color', col_c, 'LineWidth', 1.5);
    yline(ax_p2, 6.0, ':k', 'HandleVisibility', 'off');
    xlim(ax_p2, [1.0 1.5]); ylabel(ax_p2, 'Pos (mm)');
    title(ax_p2, sprintf('%s — Steady-State Pos (1.0 - 1.5s)', cname));
    grid(ax_p2, 'on');

    % Current (0..0.35s & 1.0..1.5s)
    ax_i1 = nexttile(tl_c, 3); hold(ax_i1, 'on');
    plot(ax_i1, d_no.t, d_no.i, '--', 'Color', [0.55 0.55 0.55], 'LineWidth', 1.1);
    plot(ax_i1, d_ekf.t, d_ekf.i, '-', 'Color', col_c, 'LineWidth', 1.4);
    xlim(ax_i1, [0 0.35]); ylabel(ax_i1, 'Current (A)');
    title(ax_i1, 'Coil Current Transient (0 - 0.35s)'); grid(ax_i1, 'on');

    ax_i2 = nexttile(tl_c, 4); hold(ax_i2, 'on');
    plot(ax_i2, d_no.t, d_no.i, '--', 'Color', [0.55 0.55 0.55], 'LineWidth', 1.1);
    plot(ax_i2, d_ekf.t, d_ekf.i, '-', 'Color', col_c, 'LineWidth', 1.4);
    xlim(ax_i2, [1.0 1.5]); ylabel(ax_i2, 'Current (A)');
    title(ax_i2, 'Coil Current Steady-State (1.0 - 1.5s)'); grid(ax_i2, 'on');

    % Voltage (0..0.35s & 1.0..1.5s)
    ax_v1 = nexttile(tl_c, 5); hold(ax_v1, 'on');
    plot(ax_v1, d_no.t, d_no.v_cmd, '-', 'Color', [0.75 0.75 0.75], 'LineWidth', 1.0);
    plot(ax_v1, d_ekf.t, d_ekf.v_cmd, '-', 'Color', col_c, 'LineWidth', 1.35);
    yline(ax_v1, p.voltage_max, '--r', 'HandleVisibility', 'off');
    yline(ax_v1, p.voltage_min, '--k', 'HandleVisibility', 'off');
    xlim(ax_v1, [0 0.35]); ylabel(ax_v1, 'Voltage (V)'); xlabel(ax_v1, 'Time (s)');
    title(ax_v1, 'Control Voltage Transient (0 - 0.35s)'); grid(ax_v1, 'on');

    ax_v2 = nexttile(tl_c, 6); hold(ax_v2, 'on');
    plot(ax_v2, d_no.t, d_no.v_cmd, '-', 'Color', [0.75 0.75 0.75], 'LineWidth', 1.0);
    plot(ax_v2, d_ekf.t, d_ekf.v_cmd, '-', 'Color', col_c, 'LineWidth', 1.35);
    yline(ax_v2, p.voltage_max, '--r', 'HandleVisibility', 'off');
    yline(ax_v2, p.voltage_min, '--k', 'HandleVisibility', 'off');
    xlim(ax_v2, [1.0 1.5]); ylabel(ax_v2, 'Voltage (V)'); xlabel(ax_v2, 'Time (s)');
    title(ax_v2, 'Control Voltage Steady-State (1.0 - 1.5s)'); grid(ax_v2, 'on');
end

%% 8. Figure 6: Quantitative Comparison Bar Chart (No EKF vs With EKF)
figure('Name', sprintf('Quantitative EKF Comparison (%s)', noise_level), ...
    'Color', 'w', 'Position', [140 110 1140 460]);
tiledlayout(1, 4, 'TileSpacing', 'loose', 'Padding', 'loose');

cats = categorical(ctrl_list);
cats = reordercats(cats, ctrl_list);

nexttile;
bar(cats, [comp_tbl.TV_NoEKF_A, comp_tbl.TV_EKF_A]);
title('Current TV (A)'); ylabel('TV (A)');
legend({'No EKF', 'With EKF'}, 'Location', 'northwest'); grid on;

nexttile;
bar(cats, [comp_tbl.RMSdV_NoEKF_V, comp_tbl.RMSdV_EKF_V]);
title('Voltage Ripple RMS \DeltaV (V)'); ylabel('RMS \DeltaV (V)'); grid on;

nexttile;
bar(cats, [comp_tbl.SatDur_NoEKF_s, comp_tbl.SatDur_EKF_s]);
title('Voltage Sat. Duration (s)'); ylabel('Duration (s)'); grid on;

nexttile;
bar(cats, [comp_tbl.RMSE_NoEKF_mm, comp_tbl.RMSE_EKF_mm]);
title('Tracking RMSE (mm)'); ylabel('RMSE (mm)'); grid on;

save(fullfile(results_dir, sprintf('ekf_comparison_%s_4ctrl_selfcontained.mat', noise_level)), ...
    'sim_res', 'comp_tbl', 'sigma_x_m', 'rng_seed', 'ekf_cfg');
writetable(comp_tbl, fullfile(results_dir, sprintf('ekf_comparison_%s_4ctrl_summary.csv', noise_level)));

%% ========================================================================
%  SELF-CONTAINED SIMULATION & EMBEDDED 2-STATE EKF LOGIC
%  ========================================================================
function res = simulate_interval_ode45(cname, use_ekf, N_steps, Ts, w_x_grid, ...
    ode_opts, x_init, v_init, i_init, x_ref_val, p, cfg, ekf_cfg, kpe, kie, Kbi)

    st_curr = get_init_state(cname, x_init, v_init, i_init, cfg);
    y0_meas = max(x_init + w_x_grid(1), ekf_cfg.x_floor_m + 1e-6);

    ekf_st = ekf_init_local(y0_meas, v_init, ekf_cfg);

    t_all     = 0.0;
    X_all     = st_curr.';
    x_hat_all = ekf_st.x(1);
    v_hat_all = ekf_st.x(2);
    ir_all    = i_init;
    v_all     = p.v0;
    dhat_all  = 0.0;

    i_prev_applied = min(max(i_init, ekf_cfg.i_bounds(1)), ekf_cfg.i_bounds(2));

    N_diff    = cfg.N_pid;
    alpha_d   = exp(-N_diff * Ts);
    z_diff_st = y0_meas;
    v_diff_fb = 0.0;
    for k = 1:N_steps
        t_a     = (k - 1) * Ts;
        t_b     = k * Ts;
        i_start = st_curr(3);

        if use_ekf
            x_fb = ekf_st.x(1);
            v_fb = ekf_st.x(2);
        else
            x_fb = max(st_curr(1) + w_x_grid(k), 1.5e-3);
            v_fb = v_diff_fb;   % Shared filtered derivative for all controllers in No_EKF mode
        end

        [~, ir_k, v_k, d_k] = cascade_rhs_fixed_fb(st_curr, cname, x_fb, v_fb, ...
            p, cfg, x_ref_val, kpe, kie, Kbi);

        [t_seg, X_seg] = ode45(@(~, s) cascade_rhs_fixed_fb(s, cname, x_fb, v_fb, ...
            p, cfg, x_ref_val, kpe, kie, Kbi), [t_a, t_b], st_curr, ode_opts);

        st_curr = X_seg(end, :).';
        i_end   = st_curr(3);

        % Sample measurement at t_b and advance EKF using applied current over [t_a, t_b)
        yk = max(st_curr(1) + w_x_grid(k + 1), ekf_cfg.x_floor_m + 1e-6);
        if use_ekf
            ekf_st = ekf_step_local(ekf_st, yk, i_prev_applied, ekf_cfg);
        else
            v_diff_fb = ((1.0 - alpha_d) / Ts) * (yk - z_diff_st);
            z_diff_st = alpha_d * z_diff_st + (1.0 - alpha_d) * yk;
        end
        i_avg          = 0.5 * (i_start + i_end);
        i_prev_applied = min(max(i_avg, ekf_cfg.i_bounds(1)), ekf_cfg.i_bounds(2));

        n_s = numel(t_seg);
        t_all     = [t_all; t_seg(2:end)]; %#ok<AGROW>
        X_all     = [X_all; X_seg(2:end, :)]; %#ok<AGROW>
        x_hat_all = [x_hat_all; repmat(ekf_st.x(1), n_s - 1, 1)]; %#ok<AGROW>
        v_hat_all = [v_hat_all; repmat(ekf_st.x(2), n_s - 1, 1)]; %#ok<AGROW>
        ir_all    = [ir_all; repmat(ir_k, n_s - 1, 1)]; %#ok<AGROW>
        v_all     = [v_all; repmat(v_k, n_s - 1, 1)]; %#ok<AGROW>
        dhat_all  = [dhat_all; repmat(d_k, n_s - 1, 1)]; %#ok<AGROW>
    end

    x_true = X_all(:, 1);
    v_true = X_all(:, 2);
    i_act  = X_all(:, 3);
    e_true = x_true - x_ref_val;
    T_span = t_all(end) - t_all(1);

    if ~use_ekf
        % In No_EKF mode, controllers use raw noisy position measurements directly (no position filter)
        w_x_all   = interp1(t_grid_local(N_steps, Ts), w_x_grid, t_all, 'linear', 'extrap');
        x_hat_all = max(x_true + w_x_all, 1.5e-3);
    end

    res = struct();
    res.t              = t_all;
    res.x_true         = x_true;
    res.v_true         = v_true;
    res.e_true         = e_true;
    res.x_hat          = x_hat_all;
    res.v_hat          = v_hat_all;
    res.i_ref          = ir_all;
    res.i              = i_act;
    res.v_cmd          = v_all;
    res.delta_hat      = dhat_all;
    res.RMSE_mm        = 1e3 * sqrt(trapz(t_all, e_true.^2) / T_span);
    res.IAE_ms         = trapz(t_all, abs(e_true));
    res.CurrentTV_A    = sum(abs(diff(i_act)));
    res.RMS_dV_V       = sqrt(trapz(t_all, (v_all - p.v0).^2) / T_span);
    res.VolSatDur_s    = trapz(t_all, double(abs(v_all) >= p.voltage_max - 1e-4));
    res.EstPosRMSE_um  = 1e6 * sqrt(mean((x_hat_all - x_true).^2));
    res.EstVelRMSE_mms = 1e3 * sqrt(mean((v_hat_all - v_true).^2));
end

function tg = t_grid_local(N_steps, Ts)
    tg = (0:N_steps)' * Ts;
end

function ekf_s = ekf_init_local(y0, v0, cfg)
    [x_c, P_c] = ekf_correct_local(cfg.P0 * 0 + [max(y0, cfg.x_floor_m + 1e-4); v0], ...
        cfg.P0, y0, cfg);
    ekf_s = struct('x', x_c, 'P', P_c, 'step_idx', 0);
end

function ekf_s = ekf_step_local(prev_s, yk, i_prev, cfg)
    i_clamped = min(max(i_prev, cfg.i_bounds(1)), cfg.i_bounds(2));
    [x_pred, F] = ekf_rk4_transition_local(prev_s.x, i_clamped, cfg);
    [~, A_lin]  = ekf_mech_dynamics_local(prev_s.x, i_clamped, cfg);
    Qd          = ekf_van_loan_qd_local(A_lin, cfg.Ts, cfg.q_acc);
    P_pred      = F * prev_s.P * F.' + Qd;
    P_pred      = 0.5 * (P_pred + P_pred.');

    [x_upd, P_upd] = ekf_correct_local(x_pred, P_pred, yk, cfg);
    ekf_s = struct('x', x_upd, 'P', P_upd, 'step_idx', prev_s.step_idx + 1);
end

function [x_next, F] = ekf_rk4_transition_local(x, curr, cfg)
    dt = cfg.Ts;
    I2 = eye(2);
    [k1, A1] = ekf_mech_dynamics_local(x, curr, cfg);                 D1 = A1;
    [k2, A2] = ekf_mech_dynamics_local(x + 0.5*dt*k1, curr, cfg);     D2 = A2 * (I2 + 0.5*dt*D1);
    [k3, A3] = ekf_mech_dynamics_local(x + 0.5*dt*k2, curr, cfg);     D3 = A3 * (I2 + 0.5*dt*D2);
    [k4, A4] = ekf_mech_dynamics_local(x + dt*k3, curr, cfg);         D4 = A4 * (I2 + dt*D3);

    x_next = x + (dt / 6.0) * (k1 + 2*k2 + 2*k3 + k4);
    F      = I2 + (dt / 6.0) * (D1 + 2*D2 + 2*D3 + D4);
    x_next(1) = max(x_next(1), cfg.x_floor_m + 1e-5);
end

function [deriv, A] = ekf_mech_dynamics_local(x, curr, cfg)
    gap   = max(x(1), cfg.x_floor_m + 1e-5);
    vel   = x(2);
    coeff = cfg.k / (2.0 * cfg.m);
    deriv = [vel; cfg.g - coeff * (curr^2) / (gap^2)];
    A     = [0.0, 1.0; 2.0 * coeff * (curr^2) / (gap^3), 0.0];
end

function Qd = ekf_van_loan_qd_local(A, dt, q_acc)
    G_diff = [0.0, 0.0; 0.0, q_acc];
    % Using standard forward/backward Van Loan block partition
    E_pos  = expm([A, G_diff; zeros(2), -A.'] * dt);
    Qd     = E_pos(1:2, 3:4) * E_pos(1:2, 1:2).';
    Qd     = 0.5 * (Qd + Qd.');
end

function [x_out, P_out] = ekf_correct_local(x_pr, P_pr, y_meas, cfg)
    H     = [1.0, 0.0];
    R     = cfg.sigma_meas_m^2;
    innov = y_meas - x_pr(1);
    S     = P_pr(1, 1) + R;
    K     = P_pr(:, 1) / S;

    x_out    = x_pr + K * innov;
    x_out(1) = max(x_out(1), cfg.x_floor_m + 1e-5);

    B     = eye(2) - K * H;
    P_out = B * P_pr * B.' + K * R * K.';
    P_out = 0.5 * (P_out + P_out.');
end

function X0 = get_init_state(cname, x_init, v_init, i_init, cfg)
    switch cname
        case {'PIDF+PI', 'LQI+PI'}
            X0 = [x_init; v_init; i_init; 0.0; 0.0; 0.0];
        case 'SMC+PI'
            X0 = [x_init; v_init; i_init; 0.0];
        case 'AFSMC+PI'
            X0 = [x_init; v_init; i_init; 0.0; cfg.af.theta_initial(:)];
        otherwise
            error('Unknown controller: %s', cname);
    end
end

function [dX, ir_sat, v_sat, delta_hat] = cascade_rhs_fixed_fb(st, cname, ...
    x_fb, v_fb, p, cfg, x_ref_val, kpe, kie, Kbi)

    x_true = st(1);
    v_true = st(2);
    i_coil = st(3);
    int_pi = st(4);

    pos_true = max(x_true, 1e-5);
    x_fb_s   = max(x_fb, 1.5e-3);
    e_fb     = x_fb_s - x_ref_val;

    delta_hat = 0.0;
    extra_dX  = [];

    switch cname
        case 'PIDF+PI'
            int_pid   = st(5);
            e_pos     = x_ref_val - x_fb_s;
            d_term    = -cfg.Kd * v_fb;
            ir_unsat  = p.i0 + cfg.Kp * e_pos + int_pid + d_term;
            ir_sat    = min(max(ir_unsat, p.current_min), p.current_max);
            d_int_pid = cfg.Ki * e_pos + cfg.Kb_pid * (ir_sat - ir_unsat);
            extra_dX  = [d_int_pid; 0.0];

        case 'LQI+PI'
            z_pos     = st(5);
            int_lqi   = st(6);
            dx_pos    = x_fb_s - p.x0;
            delta_i   = -cfg.K_aug * [dx_pos; v_fb; z_pos];
            ir_unsat  = p.i0 + delta_i + int_lqi;
            ir_sat    = min(max(ir_unsat, p.current_min), p.current_max);
            dz_pos    = e_fb;
            d_int_lqi = cfg.Kb_lqi * (ir_sat - ir_unsat);
            extra_dX  = [dz_pos; d_int_lqi];

        case 'SMC+PI'
            s_var    = v_fb + cfg.smc.lambda * e_fb;
            sat_s    = min(max(s_var / cfg.smc.phi, -1.0), 1.0);
            radicand = (2.0 * p.m * x_fb_s^2 / p.k) * ...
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
            radicand  = (2.0 * p.m * x_fb_s^2 / p.k) * accel_cmd;
            i_cmd     = sqrt(max(radicand, 0.0));
            ir_sat    = min(max(i_cmd, p.current_min), p.current_max);

            th_dot_raw = cfg.af.gamma * xi * s_var;
            th_dot     = th_dot_raw;
            low_b      = (theta_hat <= cfg.af.theta_min) & (th_dot_raw < 0.0);
            high_b     = (theta_hat >= cfg.af.theta_max) & (th_dot_raw > 0.0);
            th_dot(low_b | high_b) = 0.0;
            extra_dX   = th_dot;
    end

    e_cur    = ir_sat - i_coil;
    v_unsat  = p.v0 + kpe * e_cur + int_pi;
    v_sat    = min(max(v_unsat, p.voltage_min), p.voltage_max);
    d_int_pi = kie * e_cur + Kbi * (v_sat - v_unsat);

    L_eff = p.L + p.k / pos_true;
    dx    = v_true;
    dv    = p.g - (p.k / (2.0 * p.m)) * (i_coil^2 / pos_true^2);
    di    = (-(p.R + p.Rs) * i_coil + (p.k) * (v_true / pos_true^2) * i_coil + v_sat) / L_eff;

    dX = [dx; dv; di; d_int_pi; extra_dX(:)];
end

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
            error('Unsupported noise type: %s', ntype);
    end
end

function root_dir = find_project_root(start_dir)
    curr_dir = start_dir;
    for k = 1:8
        if isfile(fullfile(curr_dir, 'Model', 'init_params.m')) && isfolder(fullfile(curr_dir, 'Controllers'))
            root_dir = curr_dir;
            return;
        end
        parent_dir = fileparts(curr_dir);
        if strcmp(parent_dir, curr_dir)
            break;
        end
        curr_dir = parent_dir;
    end
    error('Could not locate project root from: %s', start_dir);
end