%% compare_phased_ideal_vs_ekf_q001.m
% Full phased comparison (Initial, Setpoint Step, Force Pulse, Sine Disturbance)
% across all 4 cascaded controllers on the 3rd-order Quanser MAGLEV plant:
%   1) Ideal (Noiseless, true-state feedback) — baseline from compare_4controllers_3rd_order.m
%   2) Noisy AWGN + 2-State EKF with q_acc = 0.01 m^2/s^3
%
% Generates phased time-domain plots, an 8-panel side-by-side metrics bar chart
% (Ideal vs. EKF q_acc=0.01), a numerical summary table, and saves results to .mat.

clear; clc; close all;

%% 1. Configuration
noise_sigma_um = 10.0;      % [um] AWGN position noise std (10 = gentle, 60 = aggressive)
rng_seed       = 42;
q_acc_ekf      = 1e-4;      % [m^2/s^3] Tuned EKF process noise for disturbance tracking
Ts             = 1e-3;      % [s] 1 kHz sampling & EKF update rate

ctrl_names = {'PIDF+PI', 'LQI+PI', 'SMC+PI', 'AFSMC+PI'};

%% 2. Resolve Project Root, Output Folder & Load Parameters
this_file  = mfilename('fullpath');
script_dir = fileparts(this_file);
proj_root  = find_project_root(script_dir);

results_dir = fullfile(proj_root, 'Results', '3rd_Order_Quanser', 'Combined_EKF_Phased');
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

cfg.smc = S_smc.smc; cfg.smc.phi = 1e-2;
cfg.af  = S_afsmc.af; cfg.af.phi = 1e-2;

%% 3. Phased Scenario Definition (Identical to compare_4controllers_3rd_order.m)
t_p1    = 1.5;
t_p2    = 4.5;
t_p3    = 7.5;
T_final = 10.5;

x_init = 7.0e-3;
v_init = 0.0;
i_init = p.i0;

phases = struct( ...
    'name',  {'1. Initial', '2. Setpoint Step', '3. Force Pulse', '4. Sine Disturbance'}, ...
    't0',    {0.0,    t_p1,   t_p2,   t_p3}, ...
    't1',    {t_p1,   t_p2,   t_p3,   T_final}, ...
    'color', {[0.82 0.91 1.00], [0.84 0.96 0.86], [1.00 0.94 0.78], [0.95 0.85 0.98]} ...
);

ref_fn = @(t) 6.0e-3 + (-0.8e-3) * double(t >= t_p1 & t < (t_p1 + 1.5));
dist_fn = @(t) 0.8 * double(t >= (t_p2 + 0.5) & t < (t_p2 + 1.0)) ...
             + 0.4 * sin(2 * pi * 2.0 * (t - t_p3)) * double(t >= t_p3);

% Reproducible AWGN grid
N_steps   = round(T_final / Ts);
sigma_x_m = noise_sigma_um * 1e-6;
rng(rng_seed);
w_x_grid  = sigma_x_m * randn(N_steps + 1, 1);

ekf_cfg = struct( ...
    'Ts',           Ts, ...
    'm',            p.m, ...
    'k',            p.k, ...
    'g',            p.g, ...
    'sigma_meas_m', max(sigma_x_m, 1e-9), ...
    'q_acc',        q_acc_ekf, ...
    'x_floor_m',    1e-4, ...
    'i_bounds',     [p.current_min, p.current_max], ...
    'P0',           diag([(0.1e-3)^2, (0.01)^2]));

%% 4. Run Simulations: Ideal Baseline vs. AWGN + EKF (q_acc = 0.01)
tic;
ode_opts_ideal = odeset('RelTol', 1e-7, 'AbsTol', 1e-9, 'MaxStep', 2e-3);
ode_opts_ekf   = odeset('RelTol', 1e-5, 'AbsTol', 1e-7);

sim_ideal = struct();
sim_ekf   = struct();
tbl_ideal = table();
tbl_ekf   = table();

for c_idx = 1:numel(ctrl_names)
    cname = ctrl_names{c_idx};
    key   = matlab.lang.makeValidName(cname);

    % --- A) Ideal (Noiseless) ---
    d_id = simulate_phased_ideal(cname, T_final, ode_opts_ideal, ...
        x_init, v_init, i_init, ref_fn, dist_fn, p, cfg, kpe, kie, Kbi);
    m_id = compute_phased_metrics(d_id, cname, 'Ideal', t_p1, t_p2, t_p3, x_init, p);
    sim_ideal.(key) = d_id;
    tbl_ideal = [tbl_ideal; m_id]; %#ok<AGROW>

    % --- B) AWGN + 2-State EKF (q_acc = 0.01) ---
    d_ek = simulate_phased_ekf(cname, N_steps, Ts, w_x_grid, ode_opts_ekf, ...
        x_init, v_init, i_init, ref_fn, dist_fn, p, cfg, ekf_cfg, kpe, kie, Kbi);
    m_ek = compute_phased_metrics(d_ek, cname, sprintf('EKF_q%.2g', q_acc_ekf), ...
        t_p1, t_p2, t_p3, x_init, p);
    sim_ekf.(key) = d_ek;
    tbl_ekf = [tbl_ekf; m_ek]; %#ok<AGROW>
end
fprintf('Completed all 8 phased runs (4 Ideal + 4 EKF q_acc=%.3g) in %.2f s.\n', q_acc_ekf, toc);

fprintf('\n===== 1) IDEAL (NOISELESS) BASELINE =====\n');
disp(tbl_ideal);
fprintf('\n===== 2) AWGN (%.1f um) + EKF (q_acc = %.3g) =====\n', noise_sigma_um, q_acc_ekf);
disp(tbl_ekf);

%% 5. Figure 1: Phased Full-Horizon Plot for AWGN + EKF (q_acc = 0.01)
colors_ctrl = [ ...
    0.10 0.45 0.85;  % PIDF+PI
    0.05 0.65 0.35;  % LQI+PI
    0.85 0.25 0.20;  % SMC+PI
    0.55 0.15 0.75]; % AFSMC+PI

figure('Name', sprintf('Phased Comparison WITH EKF (sigma=%.0fum, q_acc=%.3g)', noise_sigma_um, q_acc_ekf), ...
    'Color', 'w', 'Position', [70 50 1180 820]);
tl = tiledlayout(4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

ax1 = nexttile(tl); hold(ax1, 'on');
draw_phase_backgrounds(ax1, phases, [3.8 7.8], true);
for c_idx = 1:numel(ctrl_names)
    d = sim_ekf.(matlab.lang.makeValidName(ctrl_names{c_idx}));
    plot(ax1, d.t, 1e3*d.x, 'Color', colors_ctrl(c_idx,:), 'LineWidth', 1.45, ...
        'DisplayName', [ctrl_names{c_idx} ' (EKF)']);
end
d0 = sim_ekf.PIDF_PI;
plot(ax1, d0.t, 1e3*d0.x_ref, '--k', 'LineWidth', 1.25, 'DisplayName', 'x_{ref}(t)');
ylim(ax1, [3.8 7.8]); xlim(ax1, [0 T_final]); ylabel(ax1, 'Position (mm)');
title(ax1, sprintf('Phased Response WITH EKF (\\sigma_x = %.1f \\mum, q_{acc} = %.3g)', noise_sigma_um, q_acc_ekf));
legend(ax1, 'Location', 'northoutside', 'NumColumns', 5); grid(ax1, 'on');

ax2 = nexttile(tl); hold(ax2, 'on');
draw_phase_backgrounds(ax2, phases, [-1.6 1.6], false);
for c_idx = 1:numel(ctrl_names)
    d = sim_ekf.(matlab.lang.makeValidName(ctrl_names{c_idx}));
    plot(ax2, d.t, 1e3*d.e, 'Color', colors_ctrl(c_idx,:), 'LineWidth', 1.3);
end
yline(ax2, 0, ':k'); ylim(ax2, [-1.6 1.6]); xlim(ax2, [0 T_final]);
ylabel(ax2, 'Error e (mm)'); grid(ax2, 'on');

ax3 = nexttile(tl); hold(ax3, 'on');
draw_phase_backgrounds(ax3, phases, [0 3.1], false);
for c_idx = 1:numel(ctrl_names)
    d = sim_ekf.(matlab.lang.makeValidName(ctrl_names{c_idx}));
    plot(ax3, d.t, d.i, 'Color', colors_ctrl(c_idx,:), 'LineWidth', 1.3);
end
yline(ax3, p.current_max, '--r', '3A Max'); yline(ax3, p.current_min, '--k', '0A Min');
ylim(ax3, [0 3.1]); xlim(ax3, [0 T_final]); ylabel(ax3, 'Current (A)'); grid(ax3, 'on');

ax4 = nexttile(tl); hold(ax4, 'on');
draw_phase_backgrounds(ax4, phases, [-26 26], false);
for c_idx = 1:numel(ctrl_names)
    d = sim_ekf.(matlab.lang.makeValidName(ctrl_names{c_idx}));
    plot(ax4, d.t, d.v_cmd, 'Color', colors_ctrl(c_idx,:), 'LineWidth', 1.2);
end
yline(ax4, p.voltage_max, '--r', '+24V'); yline(ax4, p.voltage_min, '--k', '-24V');
ylim(ax4, [-26 26]); xlim(ax4, [0 T_final]);
ylabel(ax4, 'Voltage (V)'); xlabel(ax4, 'Time (s)'); grid(ax4, 'on');

%% 6. Figure 2: 8-Panel Side-by-Side Metrics Bar Chart (Ideal vs. EKF q_acc=0.01)
figure('Name', sprintf('Metrics Comparison: Ideal vs. EKF (q_acc=%.3g, %.0fum)', q_acc_ekf, noise_sigma_um), ...
    'Color', 'w', 'Position', [110 70 1220 700]);
tiledlayout(2, 4, 'TileSpacing', 'loose', 'Padding', 'loose');

cats = categorical(ctrl_names);
cats = reordercats(cats, ctrl_names);

plot_grouped_bar(cats, tbl_ideal.IAE_ms,          tbl_ekf.IAE_ms,          'Total IAE (m\cdots)',      'IAE (m\cdots)', true);
plot_grouped_bar(cats, tbl_ideal.PulsePeakErr_mm, tbl_ekf.PulsePeakErr_mm, 'Pulse Peak Error (mm)',    'Error (mm)',    false);
plot_grouped_bar(cats, tbl_ideal.Energy_A2s,      tbl_ekf.Energy_A2s,      'Control Energy (A^2\cdots)','Energy',       false);
plot_grouped_bar(cats, tbl_ideal.CurrentTV_A,     tbl_ekf.CurrentTV_A,     'Current TV (A)',           'TV (A)',        false);

plot_grouped_bar(cats, tbl_ideal.Init_OS_pct,     tbl_ekf.Init_OS_pct,     'Initial Overshoot (%)',    'OS (%)',        false);
plot_grouped_bar(cats, tbl_ideal.Init_Ts_s,       tbl_ekf.Init_Ts_s,       'Initial Settling (s)',     'Ts (s)',        false);
plot_grouped_bar(cats, tbl_ideal.Step_OS_pct,     tbl_ekf.Step_OS_pct,     'Step Overshoot (%)',       'OS (%)',        false);
plot_grouped_bar(cats, tbl_ideal.Step_Ts_s,       tbl_ekf.Step_Ts_s,       'Step Settling (s)',        'Ts (s)',        false);

%% 7. Save Results
out_mat = fullfile(results_dir, sprintf('phased_ideal_vs_ekf_q%.3g_%dum.mat', q_acc_ekf, round(noise_sigma_um)));
save(out_mat, 'sim_ideal', 'sim_ekf', 'tbl_ideal', 'tbl_ekf', 'noise_sigma_um', 'q_acc_ekf', 'rng_seed');
fprintf('\nSaved comparison results to:\n  %s\n', out_mat);

writetable(tbl_ideal, fullfile(results_dir, 'phased_ideal_baseline_summary.csv'));
writetable(tbl_ekf,   fullfile(results_dir, sprintf('phased_ekf_q%.3g_%dum_summary.csv', q_acc_ekf, round(noise_sigma_um))));

%% ========================================================================
%  LOCAL FUNCTIONS
%  ========================================================================
function plot_grouped_bar(cats, y_ideal, y_ekf, ttl, ylab, show_leg)
    nexttile;
    bar(cats, [y_ideal, y_ekf]);
    title(ttl); ylabel(ylab); grid on;
    if show_leg
        legend({'Ideal (Noiseless)', 'AWGN + EKF (q=0.01)'}, 'Location', 'northwest');
    end
end

function draw_phase_backgrounds(ax, phases, y_lim, show_labels)
    for k_p = 1:numel(phases)
        x_patch = [phases(k_p).t0, phases(k_p).t1, phases(k_p).t1, phases(k_p).t0];
        y_patch = [y_lim(1), y_lim(1), y_lim(2), y_lim(2)];
        patch(ax, x_patch, y_patch, phases(k_p).color, ...
            'FaceAlpha', 0.45, 'EdgeColor', [0.7 0.7 0.7], ...
            'LineStyle', ':', 'HandleVisibility', 'off');
        if k_p < numel(phases)
            xline(ax, phases(k_p).t1, '--', 'Color', [0.45 0.45 0.45], ...
                'LineWidth', 1.0, 'HandleVisibility', 'off');
        end
        if show_labels
            x_mid = 0.5 * (phases(k_p).t0 + phases(k_p).t1);
            y_top = y_lim(2) - 0.08 * (y_lim(2) - y_lim(1));
            text(ax, x_mid, y_top, phases(k_p).name, ...
                'HorizontalAlignment', 'center', 'VerticalAlignment', 'top', ...
                'FontWeight', 'bold', 'FontSize', 8.5, 'Color', [0.15 0.15 0.15]);
        end
    end
end

function res = simulate_phased_ideal(cname, T_final, opts, x0, v0, i0, ref_fn, dist_fn, p, cfg, kpe, kie, Kbi)
    X0 = get_init_state(cname, x0, v0, i0, cfg);
    [t_out, X_out] = ode45(@(tt, st) cascade_rhs_general(st, cname, st(1), st(2), ...
        ref_fn(tt), dist_fn(tt), p, cfg, kpe, kie, Kbi), [0, T_final], X0, opts);

    n_pts = numel(t_out);
    xref_v = zeros(n_pts, 1); vcmd_v = zeros(n_pts, 1);
    for k = 1:n_pts
        xr_k = ref_fn(t_out(k));
        [~, ~, v_k] = cascade_rhs_general(X_out(k,:).', cname, X_out(k,1), X_out(k,2), ...
            xr_k, dist_fn(t_out(k)), p, cfg, kpe, kie, Kbi);
        xref_v(k) = xr_k; vcmd_v(k) = v_k;
    end

    res = struct('t', t_out, 'x', X_out(:,1), 'v', X_out(:,2), 'i', X_out(:,3), ...
        'x_ref', xref_v, 'e', X_out(:,1) - xref_v, 'v_cmd', vcmd_v, ...
        'x_hat', X_out(:,1), 'v_hat', X_out(:,2));
end

function res = simulate_phased_ekf(cname, N_steps, Ts, w_x_grid, opts, x0, v0, i0, ref_fn, dist_fn, p, cfg, ekf_cfg, kpe, kie, Kbi)
    st_curr = get_init_state(cname, x0, v0, i0, cfg);
    y0 = max(x0 + w_x_grid(1), ekf_cfg.x_floor_m + 1e-6);
    ekf_st = ekf_init_local(y0, v0, ekf_cfg);

    t_all = zeros(N_steps + 1, 1);
    x_all = zeros(N_steps + 1, 1); v_all = zeros(N_steps + 1, 1); i_all = zeros(N_steps + 1, 1);
    xr_all = zeros(N_steps + 1, 1); vc_all = zeros(N_steps + 1, 1);
    xh_all = zeros(N_steps + 1, 1); vh_all = zeros(N_steps + 1, 1);

    x_all(1) = x0; v_all(1) = v0; i_all(1) = i0; xr_all(1) = ref_fn(0); vc_all(1) = p.v0;
    xh_all(1) = ekf_st.x(1); vh_all(1) = ekf_st.x(2);

    i_prev = min(max(i0, ekf_cfg.i_bounds(1)), ekf_cfg.i_bounds(2));

    for k = 1:N_steps
        t_a = (k - 1) * Ts; t_b = k * Ts;
        xr_k = ref_fn(t_a); de_k = dist_fn(t_a);
        x_fb = ekf_st.x(1); v_fb = ekf_st.x(2);

        [~, ~, v_k] = cascade_rhs_general(st_curr, cname, x_fb, v_fb, xr_k, de_k, p, cfg, kpe, kie, Kbi);
        [~, X_seg] = ode45(@(~, s) cascade_rhs_general(s, cname, x_fb, v_fb, xr_k, de_k, p, cfg, kpe, kie, Kbi), ...
            [t_a, t_b], st_curr, opts);

        i_start = st_curr(3);
        st_curr = X_seg(end, :).';
        yk = max(st_curr(1) + w_x_grid(k + 1), ekf_cfg.x_floor_m + 1e-6);
        ekf_st = ekf_step_local(ekf_st, yk, i_prev, ekf_cfg);
        i_prev = min(max(0.5 * (i_start + st_curr(3)), ekf_cfg.i_bounds(1)), ekf_cfg.i_bounds(2));

        t_all(k+1) = t_b; x_all(k+1) = st_curr(1); v_all(k+1) = st_curr(2); i_all(k+1) = st_curr(3);
        xr_all(k+1) = ref_fn(t_b); vc_all(k+1) = v_k;
        xh_all(k+1) = ekf_st.x(1); vh_all(k+1) = ekf_st.x(2);
    end

    res = struct('t', t_all, 'x', x_all, 'v', v_all, 'i', i_all, ...
        'x_ref', xr_all, 'e', x_all - xr_all, 'v_cmd', vc_all, ...
        'x_hat', xh_all, 'v_hat', vh_all);
end

function row = compute_phased_metrics(d, cname, mode_label, t_p1, t_p2, t_p3, x_init, p)
    t = d.t; x = d.x; xr = d.x_ref; e = d.e; i_v = d.i; v_c = d.v_cmd;
    T_span = t(end) - t(1);

    m1 = t <= t_p1;
    [init_os, init_ts] = phase_step_metrics(t(m1), x(m1), xr(m1), x_init, 6.0e-3);

    m2 = (t >= t_p1) & (t < (t_p1 + 1.5));
    [step_os, step_ts] = phase_step_metrics(t(m2), x(m2), xr(m2), 6.0e-3, 5.2e-3);

    iae  = trapz(t, abs(e));
    rmse = 1e3 * sqrt(trapz(t, e.^2) / T_span);
    pulse_peak = 1e3 * max(abs(e(t >= (t_p2 + 0.5))));

    energy  = trapz(t, (i_v - p.i0).^2);
    rms_dv  = sqrt(trapz(t, (v_c - p.v0).^2) / T_span);
    curr_tv = sum(abs(diff(i_v)));
    sat_dur = trapz(t, double(abs(v_c) >= p.voltage_max - 1e-4));
    epos_um = 1e6 * sqrt(mean((d.x_hat - d.x).^2));
    evel_ms = 1e3 * sqrt(mean((d.v_hat - d.v).^2));

    row = table(string(cname), string(mode_label), init_os, init_ts, step_os, step_ts, ...
        rmse, pulse_peak, iae, energy, rms_dv, curr_tv, sat_dur, epos_um, evel_ms, ...
        'VariableNames', {'Controller','Mode','Init_OS_pct','Init_Ts_s','Step_OS_pct','Step_Ts_s', ...
        'RMSE_mm','PulsePeakErr_mm','IAE_ms','Energy_A2s','RMS_dV_V','CurrentTV_A','SatDur_s', ...
        'EstPosRMSE_um','EstVelRMSE_mms'});
end

function [os_pct, ts_s] = phase_step_metrics(t_vec, x_vec, xref_vec, x_start, x_target)
    amp = abs(x_target - x_start);
    if amp < eps, os_pct = 0; ts_s = 0; return; end
    err_vec = x_vec - xref_vec;
    if x_target < x_start
        os_pct = max(0, (x_target - min(x_vec)) / amp * 100);
    else
        os_pct = max(0, (max(x_vec) - x_target) / amp * 100);
    end
    outside = find(abs(err_vec) > 0.02 * amp, 1, 'last');
    if isempty(outside), ts_s = 0;
    elseif outside == numel(t_vec), ts_s = NaN;
    else, ts_s = t_vec(outside + 1) - t_vec(1);
    end
end

function X0 = get_init_state(cname, x0, v0, i0, cfg)
    switch cname
        case {'PIDF+PI', 'LQI+PI'}, X0 = [x0; v0; i0; 0; 0; 0];
        case 'SMC+PI',              X0 = [x0; v0; i0; 0];
        case 'AFSMC+PI',            X0 = [x0; v0; i0; 0; cfg.af.theta_initial(:)];
    end
end

function [dX, ir_sat, v_sat] = cascade_rhs_general(st, cname, x_fb, v_fb, x_ref, d_ext, p, cfg, kpe, kie, Kbi)
    x_true = st(1); v_true = st(2); i_coil = st(3); int_pi = st(4);
    pos_true = max(x_true, 1e-5);
    x_fb_s   = max(x_fb, 1.5e-3);
    e_fb     = x_fb_s - x_ref;
    extra    = [];

    switch cname
        case 'PIDF+PI'
            e_pos = x_ref - x_fb_s;
            d_dot = cfg.N_pid * (e_pos - st(6));
            ir_u  = p.i0 + cfg.Kp * e_pos + st(5) + cfg.Kd * d_dot;
            ir_sat = min(max(ir_u, p.current_min), p.current_max);
            extra = [cfg.Ki * e_pos + cfg.Kb_pid * (ir_sat - ir_u); d_dot];
        case 'LQI+PI'
            ir_u = p.i0 - cfg.K_aug * [x_fb_s - p.x0; v_fb; st(5)] + st(6);
            ir_sat = min(max(ir_u, p.current_min), p.current_max);
            extra = [e_fb; cfg.Kb_lqi * (ir_sat - ir_u)];
        case 'SMC+PI'
            s_var = v_fb + cfg.smc.lambda * e_fb;
            sat_s = min(max(s_var / cfg.smc.phi, -1), 1);
            rad   = (2*p.m*x_fb_s^2/p.k) * (p.g + cfg.smc.lambda*v_fb + cfg.smc.eta*sat_s);
            ir_sat = min(max(sqrt(max(rad, 0)), p.current_min), p.current_max);
        case 'AFSMC+PI'
            th = st(5:13);
            s_var = v_fb + cfg.af.lambda * e_fb;
            sat_s = min(max(s_var / cfg.af.phi, -1), 1);
            xi = afsmc_fuzzy_basis(e_fb, s_var, cfg.af);
            dhat = th.' * xi;
            rad = (2*p.m*x_fb_s^2/p.k) * (p.g + cfg.af.lambda*v_fb + dhat + cfg.af.k_s*sat_s);
            ir_sat = min(max(sqrt(max(rad, 0)), p.current_min), p.current_max);
            td = cfg.af.gamma * xi * s_var;
            td((th <= cfg.af.theta_min & td < 0) | (th >= cfg.af.theta_max & td > 0)) = 0;
            extra = td;
    end

    e_cur = ir_sat - i_coil;
    v_u   = p.v0 + kpe * e_cur + int_pi;
    v_sat = min(max(v_u, p.voltage_min), p.voltage_max);
    d_int = kie * e_cur + Kbi * (v_sat - v_u);

    L_eff = p.L + p.k / pos_true;
    dX = [v_true; ...
          p.g - (p.k/(2*p.m))*(i_coil^2/pos_true^2) + d_ext; ...
          (-(p.R + p.Rs)*i_coil + (p.k)*(v_true/pos_true^2)*i_coil + v_sat) / L_eff; ...
          d_int; extra(:)];
end

function ekf_s = ekf_init_local(y0, v0, cfg)
    [x_c, P_c] = ekf_correct_local([max(y0, cfg.x_floor_m + 1e-4); v0], cfg.P0, y0, cfg);
    ekf_s = struct('x', x_c, 'P', P_c);
end

function ekf_s = ekf_step_local(prev_s, yk, i_prev, cfg)
    dt = cfg.Ts; I2 = eye(2);
    [k1, A1] = ekf_mech_local(prev_s.x, i_prev, cfg);             D1 = A1;
    [k2, A2] = ekf_mech_local(prev_s.x + 0.5*dt*k1, i_prev, cfg); D2 = A2*(I2 + 0.5*dt*D1);
    [k3, A3] = ekf_mech_local(prev_s.x + 0.5*dt*k2, i_prev, cfg); D3 = A3*(I2 + 0.5*dt*D2);
    [k4, A4] = ekf_mech_local(prev_s.x + dt*k3, i_prev, cfg);     D4 = A4*(I2 + dt*D3);
    x_pr = prev_s.x + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
    x_pr(1) = max(x_pr(1), cfg.x_floor_m + 1e-5);
    F = I2 + (dt/6)*(D1 + 2*D2 + 2*D3 + D4);

    [~, Al] = ekf_mech_local(prev_s.x, i_prev, cfg);
    G = [0 0; 0 cfg.q_acc];
    E = expm([Al, G; zeros(2), -Al.'] * dt);
    Qd = 0.5 * (E(1:2,3:4)*E(1:2,1:2).' + (E(1:2,3:4)*E(1:2,1:2).').');

    P_pr = 0.5 * (F*prev_s.P*F.' + Qd + (F*prev_s.P*F.' + Qd).');
    [x_u, P_u] = ekf_correct_local(x_pr, P_pr, yk, cfg);
    ekf_s = struct('x', x_u, 'P', P_u);
end

function [d, A] = ekf_mech_local(x, curr, cfg)
    gap = max(x(1), cfg.x_floor_m + 1e-5);
    c = cfg.k / (2*cfg.m);
    d = [x(2); cfg.g - c*(curr^2)/(gap^2)];
    A = [0 1; 2*c*(curr^2)/(gap^3) 0];
end

function [x_out, P_out] = ekf_correct_local(x_pr, P_pr, y_meas, cfg)
    H = [1 0]; R = cfg.sigma_meas_m^2;
    K = P_pr(:,1) / (P_pr(1,1) + R);
    x_out = x_pr + K * (y_meas - x_pr(1));
    x_out(1) = max(x_out(1), cfg.x_floor_m + 1e-5);
    B = eye(2) - K*H;
    P_out = 0.5 * (B*P_pr*B.' + K*R*K.' + (B*P_pr*B.' + K*R*K.').');
end

function root_dir = find_project_root(start_dir)
    curr_dir = start_dir;
    for k = 1:8
        if isfile(fullfile(curr_dir, 'Model', 'init_params.m')) && isfolder(fullfile(curr_dir, 'Controllers'))
            root_dir = curr_dir;
            return;
        end
        parent_dir = fileparts(curr_dir);
        if strcmp(parent_dir, curr_dir), break; end
        curr_dir = parent_dir;
    end
    error('Could not locate project root from: %s', start_dir);
end