%% run_mismatch_ablation_3rd_order.m
% Parameter mismatch (m, k, R, L) and AFSMC adaptation ablation (Gamma=1000 vs Gamma=0)
% benchmark on the 3rd-order nonlinear Quanser MAGLEV plant.
% Saves lightweight CSV tables directly for thesis Chapter 4 and Git reproducibility.

clear; clc; close all;

T_final   = 3.0;          % [s] Regulation horizon (7 mm -> 6 mm)
Ts        = 1e-3;         % [s] Sampling interval
ctrl_list = {'PIDF+PI', 'LQI+PI', 'SMC+PI', 'AFSMC+PI'};

this_file  = mfilename('fullpath');
script_dir = fileparts(this_file);
proj_root  = find_project_root_ma(script_dir);

results_dir = fullfile(proj_root, 'Results', '3rd_Order_Quanser', 'Mismatch_Ablation');
if ~isfolder(results_dir), mkdir(results_dir); end

addpath(fullfile(proj_root, 'Controllers', 'Adaptive_Fuzzy_SMC'));
run(fullfile(proj_root, 'Model', 'init_params.m'));
p_nom = params;

S_pid   = load(fullfile(proj_root, 'Controllers', 'PID', 'pid_final.mat'));
S_lqi   = load(fullfile(proj_root, 'Controllers', 'LQI', 'lqi_final.mat'));
S_smc   = load(fullfile(proj_root, 'Controllers', 'SMC', 'smc_final.mat'));
S_afsmc = load(fullfile(proj_root, 'Controllers', 'Adaptive_Fuzzy_SMC', 'afsmc_final.mat'));

% Nominal inner-loop PI gains (designed on nominal plant parameters)
zeta_e = 0.8; w_ne = 350;
kpe = (2 * zeta_e * w_ne * p_nom.tau_e - 1) / p_nom.Ke;
kie = (w_ne^2 * p_nom.tau_e) / p_nom.Ke;
Kbi = kie / kpe;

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
cfg.Kb_lqi  = 50.0;
cfg.smc     = S_smc.smc;   cfg.smc.phi = 1e-2;
cfg.af      = S_afsmc.af;  cfg.af.phi  = 1e-2;

ode_opts = odeset('RelTol', 1e-7, 'AbsTol', 1e-9);

%% ========================================================================
%  PART A: PARAMETER MISMATCH BENCHMARK (Single & Worst-Case Coupled)
%  ========================================================================
% Columns: {ScenarioName, m_scale, k_scale, R_scale, L_scale}
scenarios = {
    'Nominal (0%)',             1.00, 1.00, 1.00, 1.00;
    'Mass +20% (m=1.2m0)',      1.20, 1.00, 1.00, 1.00;
    'Mass -20% (m=0.8m0)',      0.80, 1.00, 1.00, 1.00;
    'Force k +20% (k=1.2k0)',   1.00, 1.20, 1.00, 1.00;
    'Force k -20% (k=0.8k0)',   1.00, 0.80, 1.00, 1.00;
    'Coil R +25% (R=1.25R0)',   1.00, 1.00, 1.25, 1.00;
    'Coil L +20% (L=1.2L0)',    1.00, 1.00, 1.00, 1.20;
    'Worst1: m+20%, k-20%',     1.20, 0.80, 1.00, 1.00;
    'Worst2: m-20%, k+20%',     0.80, 1.20, 1.00, 1.00;
    'Coupled: m+15%,k-15%,R+20%', 1.15, 0.85, 1.20, 1.10;
};

mismatch_tbl = table();

for s_idx = 1:size(scenarios, 1)
    sc_name = scenarios{s_idx, 1};
    p_act   = p_nom;
    p_act.m = p_nom.m * scenarios{s_idx, 2};
    p_act.k = p_nom.k * scenarios{s_idx, 3};
    p_act.R = p_nom.R * scenarios{s_idx, 4};
    p_act.L = p_nom.L * scenarios{s_idx, 5};

    % Input-gain mismatch ratio rho = (k_actual * m_nom) / (k_nom * m_actual)
    rho_val = (p_act.k * p_nom.m) / (p_nom.k * p_act.m);

    for c_idx = 1:numel(ctrl_list)
        cname = ctrl_list{c_idx};
        res   = run_single_plant_case(cname, p_nom, p_act, cfg, kpe, kie, Kbi, T_final, ode_opts);

        mismatch_tbl = [mismatch_tbl; table( ...
            string(sc_name), rho_val, string(cname), string(res.status), ...
            res.RMSE_mm, res.Overshoot_pct, res.Settling_s, res.SSE_mm, ...
            res.CurrentTV_A, res.SatDur_s, ...
            'VariableNames', {'Scenario', 'Rho', 'Controller', 'Status', ...
            'RMSE_mm', 'Overshoot_pct', 'Settling_s', 'SSE_mm', ...
            'CurrentTV_A', 'SatDur_s'})]; %#ok<AGROW>
    end
end

fprintf('\n===== PART A: 3RD-ORDER PARAMETER MISMATCH RESULTS =====\n');
disp(mismatch_tbl);
writetable(mismatch_tbl, fullfile(results_dir, 'mismatch_3rd_order_summary.csv'));

%% ========================================================================
%  PART B: AFSMC ADAPTATION ABLATION (Gamma = 1000 vs Gamma = 0)
%  ========================================================================
ablation_cases = {
    'Nominal (0%)',             1.00, 1.00, 1.00, 1.00, 0.0;
    'Worst1: m+20%, k-20%',     1.20, 0.80, 1.00, 1.00, 0.0;
    'Worst2: m-20%, k+20%',     0.80, 1.20, 1.00, 1.00, 0.0;
    'Nominal + Pulse 0.8 m/s2', 1.00, 1.00, 1.00, 1.00, 0.8;
    'Worst1 + Pulse 0.8 m/s2',  1.20, 0.80, 1.00, 1.00, 0.8;
};

gammas       = [1000, 0];
ablation_tbl = table();

for a_idx = 1:size(ablation_cases, 1)
    ac_name   = ablation_cases{a_idx, 1};
    p_act     = p_nom;
    p_act.m   = p_nom.m * ablation_cases{a_idx, 2};
    p_act.k   = p_nom.k * ablation_cases{a_idx, 3};
    p_act.R   = p_nom.R * ablation_cases{a_idx, 4};
    p_act.L   = p_nom.L * ablation_cases{a_idx, 5};
    pulse_amp = ablation_cases{a_idx, 6};

    for g_val = gammas
        cfg_ab          = cfg;
        cfg_ab.af.gamma = g_val;
        mode_lbl        = ternary_ma(g_val > 0, 'AFSMC (Gamma=1000)', 'Ablated (Gamma=0)');

        res = run_single_plant_case('AFSMC+PI', p_nom, p_act, cfg_ab, kpe, kie, Kbi, T_final, ode_opts, pulse_amp);

        ablation_tbl = [ablation_tbl; table( ...
            string(ac_name), string(mode_lbl), string(res.status), ...
            res.RMSE_mm, res.SSE_mm, res.PeakErr_mm, res.CurrentTV_A, res.MaxDeltaHat, ...
            'VariableNames', {'Scenario', 'Variant', 'Status', ...
            'RMSE_mm', 'SSE_mm', 'PeakErr_mm', 'CurrentTV_A', 'MaxDeltaHat_ms2'})]; %#ok<AGROW>
    end
end

fprintf('\n===== PART B: AFSMC ADAPTATION ABLATION (GAMMA=1000 VS GAMMA=0) =====\n');
disp(ablation_tbl);
writetable(ablation_tbl, fullfile(results_dir, 'afsmc_ablation_3rd_order_summary.csv'));

%% ========================================================================
%  LOCAL SIMULATION ENGINE
%  ========================================================================
function res = run_single_plant_case(cname, p_ctrl, p_plant, cfg, kpe, kie, Kbi, T_final, ode_opts, pulse_amp)
    if nargin < 10, pulse_amp = 0.0; end

    x_init = 7.0e-3; v_init = 0.0; i_init = p_ctrl.i0; x_ref = 6.0e-3;

    switch cname
        case {'PIDF+PI', 'LQI+PI'}, X0 = [x_init; v_init; i_init; 0; 0; 0];
        case 'SMC+PI',              X0 = [x_init; v_init; i_init; 0];
        case 'AFSMC+PI',            X0 = [x_init; v_init; i_init; 0; cfg.af.theta_initial(:)];
    end

    % Stop event if ball hits magnet (0.2 mm) or pedestal (12.2 mm)
    opts = odeset(ode_opts, 'Events', @(~, s) guard_event(s));

    [t_all, X_all] = ode45(@(t, s) rhs_mismatch(t, s, cname, p_ctrl, p_plant, cfg, x_ref, kpe, kie, Kbi, pulse_amp), ...
        [0, T_final], X0, opts);

    x_vec = X_all(:, 1);
    v_vec = X_all(:, 2);
    i_vec = X_all(:, 3);

    hit_guard = (t_all(end) < T_final - 1e-3) || any(x_vec <= 0.25e-3) || any(x_vec >= 12.15e-3) || any(~isfinite(x_vec));

    res = struct('status', 'PASS', 'RMSE_mm', NaN, 'Overshoot_pct', NaN, ...
        'Settling_s', NaN, 'SSE_mm', NaN, 'PeakErr_mm', NaN, ...
        'CurrentTV_A', NaN, 'SatDur_s', NaN, 'MaxDeltaHat', 0.0);

    if hit_guard
        if x_vec(end) <= 1.0e-3
            res.status = 'FAIL (Magnet Contact)';
        else
            res.status = 'FAIL (Drop)';
        end
        return;
    end

    % Reconstruct control voltage & delta_hat along trajectory
    nT    = numel(t_all);
    v_cmd = zeros(nT, 1);
    d_hat = zeros(nT, 1);
    for idx = 1:nT
        [~, ~, v_cmd(idx), d_hat(idx)] = rhs_mismatch(t_all(idx), X_all(idx,:).', ...
            cname, p_ctrl, p_plant, cfg, x_ref, kpe, kie, Kbi, pulse_amp);
    end

    e_vec  = x_vec - x_ref;
    T_span = t_all(end) - t_all(1);

    res.RMSE_mm     = 1e3 * sqrt(trapz(t_all, e_vec.^2) / T_span);
    res.SSE_mm      = 1e3 * abs(e_vec(end));
    res.PeakErr_mm  = 1e3 * max(abs(e_vec));
    res.CurrentTV_A = sum(abs(diff(i_vec)));
    res.SatDur_s    = trapz(t_all, double(abs(v_cmd) >= p_ctrl.voltage_max - 1e-4));
    res.MaxDeltaHat = max(abs(d_hat));

    % Overshoot & 2% settling time for initial step (7 mm -> 6 mm)
    min_x = min(x_vec);
    res.Overshoot_pct = max(0.0, (x_ref - min_x) / abs(x_init - x_ref) * 100.0);

    band = 0.02 * abs(x_init - x_ref); % 0.02 mm
    out_idx = find(abs(e_vec) > band, 1, 'last');
    if isempty(out_idx)
        res.Settling_s = 0.0;
    elseif out_idx < nT
        res.Settling_s = t_all(out_idx + 1);
    else
        res.Settling_s = NaN;
    end
end

function [dX, ir_sat, v_sat, delta_hat] = rhs_mismatch(t, st, cname, p_c, p_p, cfg, x_ref, kpe, kie, Kbi, pulse_amp)
    xt = st(1); vt = st(2); ic = st(3); ipi = st(4);
    pos = max(xt, 1e-5);
    e_fb = pos - x_ref;
    delta_hat = 0.0;
    extra = [];

    % Controllers use NOMINAL parameters (p_c)
    switch cname
        case 'PIDF+PI'
            ep = x_ref - pos;
            iru = p_c.i0 + cfg.Kp*ep + st(5) - cfg.Kd*vt;
            ir_sat = min(max(iru, p_c.current_min), p_c.current_max);
            extra = [cfg.Ki*ep + cfg.Kb_pid*(ir_sat - iru); 0];
        case 'LQI+PI'
            iru = p_c.i0 - cfg.K_aug*[pos - p_c.x0; vt; st(5)] + st(6);
            ir_sat = min(max(iru, p_c.current_min), p_c.current_max);
            extra = [e_fb; cfg.Kb_lqi*(ir_sat - iru)];
        case 'SMC+PI'
            s = vt + cfg.smc.lambda*e_fb;
            sat = min(max(s/cfg.smc.phi, -1), 1);
            rad = (2*p_c.m*pos^2/p_c.k)*(p_c.g + cfg.smc.lambda*vt + cfg.smc.eta*sat);
            ir_sat = min(max(sqrt(max(rad, 0)), p_c.current_min), p_c.current_max);
        case 'AFSMC+PI'
            th = st(5:13);
            s = vt + cfg.af.lambda*e_fb;
            sat = min(max(s/cfg.af.phi, -1), 1);
            xi = afsmc_fuzzy_basis(e_fb, s, cfg.af);
            delta_hat = th.' * xi;
            rad = (2*p_c.m*pos^2/p_c.k)*(p_c.g + cfg.af.lambda*vt + delta_hat + cfg.af.k_s*sat);
            ir_sat = min(max(sqrt(max(rad, 0)), p_c.current_min), p_c.current_max);
            td = cfg.af.gamma*xi*s;
            td((th <= cfg.af.theta_min & td < 0) | (th >= cfg.af.theta_max & td > 0)) = 0;
            extra = td;
    end

    ec = ir_sat - ic;
    vu = p_c.v0 + kpe*ec + ipi;
    v_sat = min(max(vu, p_c.voltage_min), p_c.voltage_max);

    % External disturbance pulse in [1.2, 1.7] s if enabled
    d_ext = pulse_amp * double(t >= 1.2 && t <= 1.7);

    % Plant evolves with ACTUAL (mismatched) parameters (p_p)
    Leff = p_p.L + p_p.k/pos;
    dX = [vt; ...
          p_p.g - (p_p.k/(2*p_p.m))*(ic^2/pos^2) + d_ext; ...
          (-(p_p.R + p_p.Rs)*ic + p_p.k*(vt/pos^2)*ic + v_sat)/Leff; ...
          kie*ec + Kbi*(v_sat - vu); ...
          extra(:)];
end

function [val, isterm, dir] = guard_event(s)
    val    = [s(1) - 0.2e-3; 12.2e-3 - s(1)];
    isterm = [1; 1];
    dir    = [-1; -1];
end

function out = ternary_ma(c, a, b), if c, out = a; else, out = b; end, end

function root_dir = find_project_root_ma(start_dir)
    curr = start_dir;
    for k = 1:8
        if isfile(fullfile(curr, 'Model', 'init_params.m')), root_dir = curr; return; end
        pdir = fileparts(curr); if strcmp(pdir, curr), break; end; curr = pdir;
    end
    error('Project root not found.');
end