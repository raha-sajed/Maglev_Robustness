%% compare_4controllers_3rd_order.m
% Unified comparative simulation and visualization of the four cascaded
% controllers (PIDF+PI, LQI+PI, SMC+PI, AFSMC+PI) on the 3rd-order
% nonlinear Quanser MAGLEV plant with compact Phase 1 and color-coded
% phase backgrounds.

clear; clc; close all;

%% 1. Paths & Nominal Parameters
this_file = mfilename('fullpath');
exp_folder = fileparts(this_file);
proj_root = fileparts(exp_folder);

addpath(fullfile(proj_root, 'Controllers', 'Adaptive_Fuzzy_SMC'));
run(fullfile(proj_root, 'Model', 'init_params.m'));
p = params;

S_pid   = load(fullfile(proj_root, 'Controllers', 'PID', 'pid_final.mat'));
S_lqi   = load(fullfile(proj_root, 'Controllers', 'LQI/', 'lqi_final.mat'));
S_smc   = load(fullfile(proj_root, 'Controllers', 'SMC', 'smc_final.mat'));
S_afsmc = load(fullfile(proj_root, 'Controllers', 'Adaptive_Fuzzy_SMC', 'afsmc_final.mat'));

% Standardized inner-loop PI gains (identical across all 4 controllers)
zeta_e = 0.8;
w_ne   = 350;
kpe = (2 * zeta_e * w_ne * p.tau_e - 1) / p.Ke;
kie = (w_ne^2 * p.tau_e) / p.Ke;
Kbi = kie / kpe;

% Standardized outer-loop PIDF gains
if isfield(S_pid, 'pid_final') && isfield(S_pid.pid_final, 'Kp')
    Kp = S_pid.pid_final.Kp; Ki = S_pid.pid_final.Ki; Kd = S_pid.pid_final.Kd;
    N_pid = S_pid.pid_final.N; Kb_pid = S_pid.pid_final.Kb;
else
    Kp = -205.7890; Ki = -651.2897; Kd = -2.9127; N_pid = 500.0; Kb_pid = 50.0;
end

% Standardized outer-loop LQI gains
if isfield(S_lqi, 'K_aug')
    K_aug = reshape(S_lqi.K_aug, 1, 3);
else
    K_aug = [S_lqi.K1, S_lqi.K2, S_lqi.K3];
end
Kb_lqi = 50.0;

% Standardized outer-loop SMC & AFSMC configs
smc_cfg = S_smc.smc;
smc_cfg.phi = 1e-2;
af_cfg  = S_afsmc.af;
af_cfg.phi = 1e-2;

%% 2. Phased Scenario Definition (Compact Phase 1)
% Phase 1 [0, 1.5] s:    Initial regulation from x(0) = 7.0 mm to x_ref = 6.0 mm
% Phase 2 [1.5, 4.5] s:  Setpoint step to 5.2 mm at t = 1.5 s, back to 6.0 mm at t = 3.0 s
% Phase 3 [4.5, 7.5] s:  External force pulse disturbance on ball acceleration (t in [5.0, 5.5] s)
% Phase 4 [7.5, 10.5] s: Sinusoidal external disturbance (t >= 7.5 s)
t_p1 = 1.5;
t_p2 = 4.5;
t_p3 = 7.5;
T_final = 10.5;

x_init  = 7.0e-3;
v_init  = 0.0;
i_init  = p.i0;

phases = struct( ...
    'name',  {'1. Initial', '2. Setpoint Step', '3. Force Pulse', '4. Sine Disturbance'}, ...
    't0',    {0.0,    t_p1,   t_p2,   t_p3}, ...
    't1',    {t_p1,   t_p2,   t_p3,   T_final}, ...
    'color', {[0.82 0.91 1.00], [0.84 0.96 0.86], [1.00 0.94 0.78], [0.95 0.85 0.98]} ...
);

ref_fn = @(t) 6.0e-3 ...
    + (-0.8e-3) * double(t >= t_p1 & t < (t_p1 + 1.5));

dist_fn = @(t) ...
    0.8 * double(t >= (t_p2 + 0.5) & t < (t_p2 + 1.0)) ...
    + 0.4 * sin(2 * pi * 2.0 * (t - t_p3)) * double(t >= t_p3);

%% 3. Simulate All Four Controllers on Identical 3rd-Order Plant
ctrl_names = {'PIDF+PI', 'LQI+PI', 'SMC+PI', 'AFSMC+PI'};
opts = odeset('RelTol', 1e-7, 'AbsTol', 1e-9, 'MaxStep', 2e-3);

sim_data = struct();
summary_rows = [];

for c_idx = 1:numel(ctrl_names)
    cname = ctrl_names{c_idx};

    switch cname
        case 'PIDF+PI'
            X0 = [x_init; v_init; i_init; 0.0; 0.0; 0.0];
        case 'LQI+PI'
            X0 = [x_init; v_init; i_init; 0.0; 0.0; 0.0];
        case 'SMC+PI'
            X0 = [x_init; v_init; i_init; 0.0];
        case 'AFSMC+PI'
            X0 = [x_init; v_init; i_init; 0.0; af_cfg.theta_initial(:)];
    end

    [t_out, X_out] = ode45(@(tt, st) four_ctrl_ode(tt, st, cname, p, ...
        ref_fn, dist_fn, kpe, kie, Kbi, ...
        Kp, Ki, Kd, N_pid, Kb_pid, ...
        K_aug, Kb_lqi, smc_cfg, af_cfg), [0, T_final], X0, opts);

    n_pts     = numel(t_out);
    x_vec     = X_out(:, 1);
    v_vec     = X_out(:, 2);
    i_vec     = X_out(:, 3);
    xref_vec  = zeros(n_pts, 1);
    ir_vec    = zeros(n_pts, 1);
    v_vec_cmd = zeros(n_pts, 1);
    delta_vec = zeros(n_pts, 1);

    for k_i = 1:n_pts
        [~, xr_k, ir_k, v_k, dhat_k] = four_ctrl_ode(t_out(k_i), X_out(k_i, :)', cname, p, ...
            ref_fn, dist_fn, kpe, kie, Kbi, ...
            Kp, Ki, Kd, N_pid, Kb_pid, ...
            K_aug, Kb_lqi, smc_cfg, af_cfg);
        xref_vec(k_i)  = xr_k;
        ir_vec(k_i)    = ir_k;
        v_vec_cmd(k_i) = v_k;
        delta_vec(k_i) = dhat_k;
    end

    e_vec  = x_vec - xref_vec;
    T_span = t_out(end) - t_out(1);

    % Phase 1 metrics [0, t_p1] s: x_init (7.0 mm) -> 6.0 mm
    m1_mask = t_out <= t_p1;
    [init_os_pct, init_ts_s] = phase_step_metrics( ...
        t_out(m1_mask), x_vec(m1_mask), xref_vec(m1_mask), x_init, 6.0e-3);

    % Phase 2 step-down metrics [t_p1, t_p1+1.5] s: 6.0 mm -> 5.2 mm
    m2_mask = (t_out >= t_p1) & (t_out < (t_p1 + 1.5));
    [step_os_pct, step_ts_s] = phase_step_metrics( ...
        t_out(m2_mask), x_vec(m2_mask), xref_vec(m2_mask), 6.0e-3, 5.2e-3);

    % Overall & disturbance metrics
    iae         = trapz(t_out, abs(e_vec));
    rmse        = sqrt(trapz(t_out, e_vec.^2) / T_span);
    max_abs_err = max(abs(e_vec));

    pulse_start = t_p2 + 0.5;
    pulse_end   = t_p2 + 1.0;
    pulse_mask  = t_out >= pulse_start;
    max_pulse_err = max(abs(e_vec(pulse_mask)));

    % Recovery time after pulse ends within [pulse_end, t_p3] s
    post_mask = (t_out >= pulse_end) & (t_out < t_p3);
    t_post    = t_out(post_mask);
    e_post    = abs(e_vec(post_mask));
    unsettled = find(e_post > 5e-5, 1, 'last');
    if isempty(unsettled)
        rec_time = 0.0;
    elseif unsettled == numel(t_post)
        rec_time = NaN;
    else
        rec_time = t_post(unsettled + 1) - pulse_end;
    end

    ctrl_energy = trapz(t_out, (i_vec - p.i0).^2);
    rms_dv      = sqrt(trapz(t_out, (v_vec_cmd - p.v0).^2) / T_span);
    curr_tv     = sum(abs(diff(i_vec)));
    v_sat_dur   = trapz(t_out, double(abs(v_vec_cmd) >= p.voltage_max - 1e-4));

    sim_data.(matlab.lang.makeValidName(cname)) = struct( ...
        't', t_out, 'x', x_vec, 'v', v_vec, 'i', i_vec, ...
        'x_ref', xref_vec, 'e', e_vec, 'i_ref', ir_vec, ...
        'v_cmd', v_vec_cmd, 'delta_hat', delta_vec);

    summary_rows = [summary_rows; ...
        table(string(cname), init_os_pct, init_ts_s, step_os_pct, step_ts_s, ...
              1e3*rmse, 1e3*max_pulse_err, rec_time, iae, ctrl_energy, rms_dv, curr_tv, ...
              'VariableNames', {'Controller', 'Init_OS_pct', 'Init_Ts_s', ...
                                'Step_OS_pct', 'Step_Ts_s', 'RMSE_mm', 'PulsePeakErr_mm', ...
                                'RecoveryAfterPulse_s', 'IAE_ms', 'Energy_A2s', ...
                                'RMS_dV_V', 'CurrentTV_A'})]; %#ok<AGROW>
end

disp(' ');
disp('===== PHASED COMPARISON (3RD-ORDER QUANSER MAGLEV) =====');
disp(summary_rows);
phased_dir = fullfile(proj_root, 'Results', '3rd_Order_Quanser', 'Phased_10p5s');
if ~isfolder(phased_dir), mkdir(phased_dir); end
writetable(summary_rows, fullfile(phased_dir, 'compare_4controllers_3rd_order_summary.csv'));

%% 4. Phased Full-Horizon Plot with Colored Backgrounds
colors_ctrl = [ ...
    0.10 0.45 0.85;  % PIDF+PI (blue)
    0.05 0.65 0.35;  % LQI+PI  (green)
    0.85 0.25 0.20;  % SMC+PI  (red)
    0.55 0.15 0.75]; % AFSMC+PI (purple)

fig1 = figure('Name', 'Phased Comparison - 3rd-Order Quanser Maglev', ...
    'Color', 'w', 'Position', [80 60 1180 820]);
tl = tiledlayout(4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

% Panel 1: Position + Reference + Phase Backgrounds
ax1 = nexttile(tl); hold(ax1, 'on');
draw_phase_backgrounds(ax1, phases, [3.8 7.8], true);
for c_idx = 1:numel(ctrl_names)
    d = sim_data.(matlab.lang.makeValidName(ctrl_names{c_idx}));
    plot(ax1, d.t, 1e3*d.x, 'Color', colors_ctrl(c_idx,:), 'LineWidth', 1.5, ...
        'DisplayName', ctrl_names{c_idx});
end
d0 = sim_data.PIDF_PI;
plot(ax1, d0.t, 1e3*d0.x_ref, '--k', 'LineWidth', 1.3, 'DisplayName', 'x_{ref}(t)');
ylim(ax1, [3.8 7.8]);
xlim(ax1, [0 T_final]);
ylabel(ax1, 'Position (mm)');
title(ax1, 'Phased Response on 3rd-Order Quanser Maglev (Tracking, Step & Disturbances)');
legend(ax1, 'Location', 'northoutside', 'NumColumns', 5);
grid(ax1, 'on');

% Panel 2: Tracking Error
ax2 = nexttile(tl); hold(ax2, 'on');
draw_phase_backgrounds(ax2, phases, [-1.6 1.6], false);
for c_idx = 1:numel(ctrl_names)
    d = sim_data.(matlab.lang.makeValidName(ctrl_names{c_idx}));
    plot(ax2, d.t, 1e3*d.e, 'Color', colors_ctrl(c_idx,:), 'LineWidth', 1.35, ...
        'DisplayName', ctrl_names{c_idx});
end
yline(ax2, 0, ':k');
ylim(ax2, [-1.6 1.6]); xlim(ax2, [0 T_final]);
ylabel(ax2, 'Error e (mm)');
grid(ax2, 'on');

% Panel 3: Coil Current
ax3 = nexttile(tl); hold(ax3, 'on');
draw_phase_backgrounds(ax3, phases, [0 3.1], false);
for c_idx = 1:numel(ctrl_names)
    d = sim_data.(matlab.lang.makeValidName(ctrl_names{c_idx}));
    plot(ax3, d.t, d.i, 'Color', colors_ctrl(c_idx,:), 'LineWidth', 1.35, ...
        'DisplayName', ctrl_names{c_idx});
end
yline(ax3, p.current_max, '--r', '3A Max');
yline(ax3, p.current_min, '--k', '0A Min');
ylim(ax3, [0 3.1]); xlim(ax3, [0 T_final]);
ylabel(ax3, 'Current (A)');
grid(ax3, 'on');

% Panel 4: Terminal Voltage
ax4 = nexttile(tl); hold(ax4, 'on');
draw_phase_backgrounds(ax4, phases, [-26 26], false);
for c_idx = 1:numel(ctrl_names)
    d = sim_data.(matlab.lang.makeValidName(ctrl_names{c_idx}));
    plot(ax4, d.t, d.v_cmd, 'Color', colors_ctrl(c_idx,:), 'LineWidth', 1.25, ...
        'DisplayName', ctrl_names{c_idx});
end
yline(ax4, p.voltage_max, '--r', '+24V');
yline(ax4, p.voltage_min, '--k', '-24V');
ylim(ax4, [-26 26]); xlim(ax4, [0 T_final]);
ylabel(ax4, 'Voltage (V)');
xlabel(ax4, 'Time (s)');
grid(ax4, 'on');

%% 5. Side-by-Side Numerical Comparison Bar Chart (8 Panels)
fig2 = figure('Name', 'Numerical Metrics Comparison - 4 Controllers', ...
    'Color', 'w', 'Position', [120 80 1160 680]);
tiledlayout(2, 4, 'TileSpacing', 'loose', 'Padding', 'loose');

cats = categorical(ctrl_names);
cats = reordercats(cats, ctrl_names);

nexttile; bar(cats, summary_rows.IAE_ms);         title('Total IAE (m·s)');      ylabel('IAE (m·s)');    grid on;
nexttile; bar(cats, summary_rows.PulsePeakErr_mm); title('Pulse Peak Error (mm)'); ylabel('Error (mm)');     grid on;
nexttile; bar(cats, summary_rows.Energy_A2s);     title('Control Energy');        ylabel('Energy (A^2·s)'); grid on;
nexttile; bar(cats, summary_rows.CurrentTV_A);    title('Current TV (A)');        ylabel('TV (A)');         grid on;

nexttile; bar(cats, summary_rows.Init_OS_pct);    title('Initial Overshoot (%)'); ylabel('OS (%)');         grid on;
nexttile; bar(cats, summary_rows.Init_Ts_s);      title('Initial Settling (s)');    ylabel('Ts (s)');         grid on;
nexttile; bar(cats, summary_rows.Step_OS_pct);    title('Step Overshoot (%)');    ylabel('OS (%)');         grid on;
nexttile; bar(cats, summary_rows.Step_Ts_s);      title('Step Settling (s)');      ylabel('Ts (s)');         grid on;

%% ========================================================================
%  LOCAL FUNCTIONS
%  ========================================================================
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

function [dX, x_ref_t, ir_sat, v_sat, delta_hat] = four_ctrl_ode(t, st, cname, p, ...
    ref_fn, dist_fn, kpe, kie, Kbi, ...
    Kp, Ki, Kd, N_pid, Kb_pid, ...
    K_aug, Kb_lqi, smc_cfg, af_cfg)

    x      = st(1);
    v      = st(2);
    i_coil = st(3);
    int_pi = st(4);

    pos     = max(x, 1e-5);
    x_ref_t = ref_fn(t);
    d_ext   = dist_fn(t);
    e_track = x - x_ref_t;
    delta_hat = 0.0;
    extra_dX  = [];

    switch cname
        case 'PIDF+PI'
            int_pid = st(5);
            d_filt  = st(6);
            e_pos   = x_ref_t - x;
            d_filt_dot = N_pid * (e_pos - d_filt);
            d_term     = Kd * N_pid * (e_pos - d_filt);
            ir_unsat   = p.i0 + Kp * e_pos + int_pid + d_term;
            ir_sat     = min(max(ir_unsat, p.current_min), p.current_max);
            d_int_pid  = Ki * e_pos + Kb_pid * (ir_sat - ir_unsat);
            extra_dX   = [d_int_pid; d_filt_dot];

        case 'LQI+PI'
            z_pos     = st(5);
            int_lqi   = st(6);
            dx_pos    = x - p.x0;
            delta_i   = -K_aug * [dx_pos; v; z_pos];
            ir_unsat  = p.i0 + delta_i + int_lqi;
            ir_sat    = min(max(ir_unsat, p.current_min), p.current_max);
            dz_pos    = e_track;
            d_int_lqi = Kb_lqi * (ir_sat - ir_unsat);
            extra_dX  = [dz_pos; d_int_lqi];

        case 'SMC+PI'
            s_var    = v + smc_cfg.lambda * e_track;
            sat_s    = min(max(s_var / smc_cfg.phi, -1.0), 1.0);
            radicand = (2.0 * p.m * pos^2 / p.k) * (p.g + smc_cfg.lambda * v + smc_cfg.eta * sat_s);
            i_cmd    = sqrt(max(radicand, 0.0));
            ir_sat   = min(max(i_cmd, p.current_min), p.current_max);

        case 'AFSMC+PI'
            theta_hat = st(5:13);
            s_var     = v + af_cfg.lambda * e_track;
            sat_s     = min(max(s_var / af_cfg.phi, -1.0), 1.0);
            xi        = afsmc_fuzzy_basis(e_track, s_var, af_cfg);
            delta_hat = theta_hat.' * xi;
            accel_cmd = p.g + af_cfg.lambda * v + delta_hat + af_cfg.k_s * sat_s;
            radicand  = (2.0 * p.m * pos^2 / p.k) * accel_cmd;
            i_cmd     = sqrt(max(radicand, 0.0));
            ir_sat    = min(max(i_cmd, p.current_min), p.current_max);

            th_dot_raw = af_cfg.gamma * xi * s_var;
            th_dot     = th_dot_raw;
            low_b      = (theta_hat <= af_cfg.theta_min) & (th_dot_raw < 0.0);
            high_b     = (theta_hat >= af_cfg.theta_max) & (th_dot_raw > 0.0);
            th_dot(low_b | high_b) = 0.0;
            extra_dX   = th_dot;
    end

    e_cur    = ir_sat - i_coil;
    v_unsat  = p.v0 + kpe * e_cur + int_pi;
    v_sat    = min(max(v_unsat, p.voltage_min), p.voltage_max);
    d_int_pi = kie * e_cur + Kbi * (v_sat - v_unsat);

    L_eff = p.L + p.k / pos;
    dx    = v;
    dv    = p.g - (p.k / (2.0 * p.m)) * (i_coil^2 / pos^2) + d_ext;
    di    = (-(p.R + p.Rs) * i_coil + (p.k) * (v / pos^2) * i_coil + v_sat) / L_eff;

    dX = [dx; dv; di; d_int_pi; extra_dX(:)];
end

function [os_pct, ts_s] = phase_step_metrics(t_vec, x_vec, xref_vec, x_start, x_target)
    amp = abs(x_target - x_start);
    if amp < eps
        os_pct = 0.0;
        ts_s   = 0.0;
        return;
    end
    err_vec = x_vec - xref_vec;
    if x_target < x_start
        os_pct = max(0.0, (x_target - min(x_vec)) / amp * 100.0);
    else
        os_pct = max(0.0, (max(x_vec) - x_target) / amp * 100.0);
    end
    tol_band = 0.02 * amp;
    outside  = find(abs(err_vec) > tol_band, 1, 'last');
    if isempty(outside)
        ts_s = 0.0;
    elseif outside == numel(t_vec)
        ts_s = NaN;
    else
        ts_s = t_vec(outside + 1) - t_vec(1);
    end
end