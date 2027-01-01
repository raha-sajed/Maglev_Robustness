%% run_multiseed_noise_ekf_3rd_order.m
% Multi-seed AWGN + EKF robustness benchmark across 5 random seeds
% for all four cascaded controllers on the 3rd-order Quanser MAGLEV plant.

clear; clc; close all;

seeds        = [1, 7, 10, 21, 42];
noise_levels = {'gentle', 'aggressive'};   % 10 um and 60 um
T_final      = 6.0;
Ts           = 1e-3;
ctrl_list    = {'PIDF+PI', 'LQI+PI', 'SMC+PI', 'AFSMC+PI'};

this_file  = mfilename('fullpath');
script_dir = fileparts(this_file);
proj_root  = find_project_root_ms(script_dir);

results_dir = fullfile(proj_root, 'Results', '3rd_Order_Quanser', 'Estimator_EKF');
if ~isfolder(results_dir), mkdir(results_dir); end

addpath(fullfile(proj_root, 'Controllers', 'Adaptive_Fuzzy_SMC'));
run(fullfile(proj_root, 'Model', 'init_params.m'));
p = params;

S_pid   = load(fullfile(proj_root, 'Controllers', 'PID', 'pid_final.mat'));
S_lqi   = load(fullfile(proj_root, 'Controllers', 'LQI', 'lqi_final.mat'));
S_smc   = load(fullfile(proj_root, 'Controllers', 'SMC', 'smc_final.mat'));
S_afsmc = load(fullfile(proj_root, 'Controllers', 'Adaptive_Fuzzy_SMC', 'afsmc_final.mat'));

zeta_e = 0.8; w_ne = 350;
kpe = (2 * zeta_e * w_ne * p.tau_e - 1) / p.Ke;
kie = (w_ne^2 * p.tau_e) / p.Ke;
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

N_steps  = round(T_final / Ts);
t_grid   = (0:N_steps)' * Ts;
ode_opts = odeset('RelTol', 1e-6, 'AbsTol', 1e-8);

all_summary = struct();

for nl_idx = 1:numel(noise_levels)
    level = noise_levels{nl_idx};
    sigma_m = ternary_ms(strcmp(level, 'gentle'), 10e-6, 60e-6);

    ekf_cfg = struct('Ts', Ts, 'm', p.m, 'k', p.k, 'g', p.g, ...
        'sigma_meas_m', sigma_m, 'q_acc', 1e-6, 'x_floor_m', 1e-4, ...
        'i_bounds', [p.current_min, p.current_max], ...
        'P0', diag([(0.1e-3)^2, (0.01)^2]));

    % Metrics storage: [n_seeds x 4 controllers]
    nS = numel(seeds);
    rmse_no = nan(nS, 4); rmse_ekf = nan(nS, 4);
    tv_no   = nan(nS, 4); tv_ekf   = nan(nS, 4);
    dv_no   = nan(nS, 4); dv_ekf   = nan(nS, 4);
    sat_no  = nan(nS, 4); sat_ekf  = nan(nS, 4);
    pass_no = false(nS, 4); pass_ekf = false(nS, 4);

    for s_idx = 1:nS
        rng(seeds(s_idx));
        w_x_grid = sigma_m * randn(size(t_grid));

        for c_idx = 1:4
            cname = ctrl_list{c_idx};
            r_no  = sim_one_run_ms(cname, false, N_steps, Ts, w_x_grid, ode_opts, p, cfg, ekf_cfg, kpe, kie, Kbi);
            r_ekf = sim_one_run_ms(cname, true,  N_steps, Ts, w_x_grid, ode_opts, p, cfg, ekf_cfg, kpe, kie, Kbi);

            pass_no(s_idx, c_idx)  = r_no.passed;
            pass_ekf(s_idx, c_idx) = r_ekf.passed;

            if r_no.passed
                rmse_no(s_idx, c_idx) = r_no.RMSE_mm;
                tv_no(s_idx, c_idx)   = r_no.CurrentTV_A;
                dv_no(s_idx, c_idx)   = r_no.RMS_dV_V;
                sat_no(s_idx, c_idx)  = r_no.VolSatDur_s;
            end
            if r_ekf.passed
                rmse_ekf(s_idx, c_idx) = r_ekf.RMSE_mm;
                tv_ekf(s_idx, c_idx)   = r_ekf.CurrentTV_A;
                dv_ekf(s_idx, c_idx)   = r_ekf.RMS_dV_V;
                sat_ekf(s_idx, c_idx)  = r_ekf.VolSatDur_s;
            end
        end
    end

    tbl = table();
    for c_idx = 1:4
        tbl = [tbl; table(string(ctrl_list{c_idx}), ...
            string(sprintf('%d/%d', sum(pass_no(:,c_idx)), nS)), ...
            mean(rmse_no(:,c_idx), 'omitnan'), std(rmse_no(:,c_idx), 'omitnan'), ...
            mean(tv_no(:,c_idx), 'omitnan'),   mean(sat_no(:,c_idx), 'omitnan'), ...
            string(sprintf('%d/%d', sum(pass_ekf(:,c_idx)), nS)), ...
            mean(rmse_ekf(:,c_idx), 'omitnan'), std(rmse_ekf(:,c_idx), 'omitnan'), ...
            mean(tv_ekf(:,c_idx), 'omitnan'),   mean(sat_ekf(:,c_idx), 'omitnan'), ...
            'VariableNames', {'Controller', ...
            'Pass_NoEKF', 'RMSE_NoEKF_Mean', 'RMSE_NoEKF_Std', 'TV_NoEKF_Mean', 'Sat_NoEKF_Mean', ...
            'Pass_EKF',   'RMSE_EKF_Mean',   'RMSE_EKF_Std',   'TV_EKF_Mean',   'Sat_EKF_Mean'})]; %#ok<AGROW>
    end

    fprintf('\n===== MULTI-SEED SUMMARY (%s: sigma_x = %.1f um, %d seeds) =====\n', ...
        upper(level), 1e6*sigma_m, nS);
    disp(tbl);
    all_summary.(level) = tbl;
end

save(fullfile(results_dir, 'multiseed_5seeds_noise_ekf_summary.mat'), 'all_summary', 'seeds');
writetable(all_summary.gentle,     fullfile(results_dir, 'multiseed_5seeds_gentle_summary.csv'));
writetable(all_summary.aggressive, fullfile(results_dir, 'multiseed_5seeds_aggressive_summary.csv'));
%% Save CSV summaries (Git-friendly)
writetable(all_summary.gentle,     fullfile(results_dir, 'multiseed_5seeds_gentle_summary.csv'));
writetable(all_summary.aggressive, fullfile(results_dir, 'multiseed_5seeds_aggressive_summary.csv'));

%% Multi-seed Visual Summary (2x2)
fig_ms = figure('Name', 'Multi-Seed AWGN + EKF Summary (5 Seeds)', ...
    'Color', 'w', 'Position', [100 80 1180 700]);
tl_ms = tiledlayout(2, 2, 'TileSpacing', 'loose', 'Padding', 'loose');

cats_ms = categorical(ctrl_list);
cats_ms = reordercats(cats_ms, ctrl_list);

% 1) Gentle RMSE (mean +/- std)
ax1 = nexttile(tl_ms);
tg = all_summary.gentle;
b1 = bar(ax1, cats_ms, [tg.RMSE_NoEKF_Mean, tg.RMSE_EKF_Mean], 'grouped');
hold(ax1, 'on');
add_err_bars(ax1, b1, [tg.RMSE_NoEKF_Std, tg.RMSE_EKF_Std]);
title(ax1, 'Gentle (10 \mum): Tracking RMSE (Mean \pm Std)');
ylabel(ax1, 'RMSE (mm)'); legend(ax1, {'No-EKF', 'With-EKF'}, 'Location', 'northwest'); grid(ax1, 'on');

% 2) Aggressive RMSE (mean +/- std)
ax2 = nexttile(tl_ms);
ta = all_summary.aggressive;
b2 = bar(ax2, cats_ms, [ta.RMSE_NoEKF_Mean, ta.RMSE_EKF_Mean], 'grouped');
hold(ax2, 'on');
add_err_bars(ax2, b2, [ta.RMSE_NoEKF_Std, ta.RMSE_EKF_Std]);
title(ax2, 'Aggressive (60 \mum): Tracking RMSE (Mean \pm Std)');
ylabel(ax2, 'RMSE (mm)'); grid(ax2, 'on');

% 3) Aggressive Current TV
ax3 = nexttile(tl_ms);
bar(ax3, cats_ms, [ta.TV_NoEKF_Mean, ta.TV_EKF_Mean], 'grouped');
title(ax3, 'Aggressive (60 \mum): Current TV (Mean)');
ylabel(ax3, 'Current TV (A)'); grid(ax3, 'on');

% 4) Pass Rate out of 5 seeds (Aggressive)
ax4 = nexttile(tl_ms);
pass_no_num  = cellfun(@(s) str2double(extractBefore(string(s), '/')), ta.Pass_NoEKF);
pass_ekf_num = cellfun(@(s) str2double(extractBefore(string(s), '/')), ta.Pass_EKF);
bar(ax4, cats_ms, [pass_no_num, pass_ekf_num], 'grouped');
ylim(ax4, [0 5.6]); yticks(ax4, 0:5);
title(ax4, 'Aggressive (60 \mum): Pass Rate (out of 5 Seeds)');
ylabel(ax4, 'Passed Seeds'); grid(ax4, 'on');

exportgraphics(fig_ms, fullfile(results_dir, 'multiseed_5seeds_summary.png'), 'Resolution', 200);

function add_err_bars(ax, b_handles, err_mat)
    for j = 1:numel(b_handles)
        x_pos = b_handles(j).XEndPoints;
        y_pos = b_handles(j).YEndPoints;
        e_vec = err_mat(:, j).';
        valid = isfinite(y_pos) & isfinite(e_vec);
        errorbar(ax, x_pos(valid), y_pos(valid), e_vec(valid), ...
            'k.', 'LineWidth', 1.1, 'CapSize', 5, 'HandleVisibility', 'off');
    end
end

%% --- Local Simulation Helper (with physical contact guard) ---
function res = sim_one_run_ms(cname, use_ekf, N_steps, Ts, w_x_grid, ode_opts, p, cfg, ekf_cfg, kpe, kie, Kbi)
    x_init = 7.0e-3; v_init = 0.0; i_init = p.i0; x_ref = 6.0e-3;
    switch cname
        case {'PIDF+PI', 'LQI+PI'}, st = [x_init; v_init; i_init; 0; 0; 0];
        case 'SMC+PI',              st = [x_init; v_init; i_init; 0];
        case 'AFSMC+PI',            st = [x_init; v_init; i_init; 0; cfg.af.theta_initial(:)];
    end

    y0 = max(x_init + w_x_grid(1), ekf_cfg.x_floor_m + 1e-6);
    ekf_st = ekf_init_ms(y0, v_init, ekf_cfg);
    i_prev = min(max(i_init, ekf_cfg.i_bounds(1)), ekf_cfg.i_bounds(2));

    N_diff    = cfg.N_pid;
    alpha_d   = exp(-N_diff * Ts);
    z_diff    = y0;
    v_diff_fb = 0.0;

    t_all = 0.0; X_all = st.'; v_all = p.v0;
    passed = true;

    for k = 1:N_steps
        ta = (k - 1)*Ts; tb = k*Ts; i_start = st(3);
        if use_ekf
            xfb = ekf_st.x(1); vfb = ekf_st.x(2);
        else
            xfb = max(st(1) + w_x_grid(k), 1.5e-3);
            vfb = v_diff_fb;
        end

        [~, ~, vk] = rhs_ms(st, cname, xfb, vfb, p, cfg, x_ref, kpe, kie, Kbi);
        [ts, Xs] = ode45(@(~,s) rhs_ms(s, cname, xfb, vfb, p, cfg, x_ref, kpe, kie, Kbi), [ta tb], st, ode_opts);
        st = Xs(end,:).';

        if st(1) <= 0.2e-3 || st(1) >= 12.2e-3 || any(~isfinite(st))
            passed = false;
            break;
        end

        yk = max(st(1) + w_x_grid(k+1), ekf_cfg.x_floor_m + 1e-6);
        if use_ekf
            ekf_st = ekf_step_ms(ekf_st, yk, i_prev, ekf_cfg);
        else
            v_diff_fb = ((1.0 - alpha_d) / Ts) * (yk - z_diff);
            z_diff    = alpha_d * z_diff + (1.0 - alpha_d) * yk;
        end
        i_prev = min(max(0.5*(i_start + st(3)), ekf_cfg.i_bounds(1)), ekf_cfg.i_bounds(2));

        ns = numel(ts);
        t_all = [t_all; ts(2:end)]; %#ok<AGROW>
        X_all = [X_all; Xs(2:end,:)]; %#ok<AGROW>
        v_all = [v_all; repmat(vk, ns-1, 1)]; %#ok<AGROW>
    end

    res = struct('passed', passed, 'RMSE_mm', NaN, 'CurrentTV_A', NaN, 'RMS_dV_V', NaN, 'VolSatDur_s', NaN);
    if passed
        T_span = t_all(end) - t_all(1);
        e = X_all(:,1) - x_ref;
        res.RMSE_mm     = 1e3 * sqrt(trapz(t_all, e.^2) / T_span);
        res.CurrentTV_A = sum(abs(diff(X_all(:,3))));
        res.RMS_dV_V    = sqrt(trapz(t_all, (v_all - p.v0).^2) / T_span);
        res.VolSatDur_s = trapz(t_all, double(abs(v_all) >= p.voltage_max - 1e-4));
    end
end

function [dX, ir_sat, v_sat] = rhs_ms(st, cname, x_fb, v_fb, p, cfg, x_ref, kpe, kie, Kbi)
    xt = st(1); vt = st(2); ic = st(3); ipi = st(4);
    pos = max(xt, 1e-5); xfbs = max(x_fb, 1.5e-3); efb = xfbs - x_ref;
    extra = [];
    switch cname
        case 'PIDF+PI'
            ep = x_ref - xfbs;
            iru = p.i0 + cfg.Kp*ep + st(5) - cfg.Kd*v_fb;
            ir_sat = min(max(iru, p.current_min), p.current_max);
            extra = [cfg.Ki*ep + cfg.Kb_pid*(ir_sat - iru); 0];
        case 'LQI+PI'
            iru = p.i0 - cfg.K_aug*[xfbs - p.x0; v_fb; st(5)] + st(6);
            ir_sat = min(max(iru, p.current_min), p.current_max);
            extra = [efb; cfg.Kb_lqi*(ir_sat - iru)];
        case 'SMC+PI'
            s = v_fb + cfg.smc.lambda*efb;
            sat = min(max(s/cfg.smc.phi, -1), 1);
            rad = (2*p.m*xfbs^2/p.k)*(p.g + cfg.smc.lambda*v_fb + cfg.smc.eta*sat);
            ir_sat = min(max(sqrt(max(rad, 0)), p.current_min), p.current_max);
        case 'AFSMC+PI'
            th = st(5:13);
            s = v_fb + cfg.af.lambda*efb;
            sat = min(max(s/cfg.af.phi, -1), 1);
            xi = afsmc_fuzzy_basis(efb, s, cfg.af);
            dhat = th.' * xi;
            rad = (2*p.m*xfbs^2/p.k)*(p.g + cfg.af.lambda*v_fb + dhat + cfg.af.k_s*sat);
            ir_sat = min(max(sqrt(max(rad, 0)), p.current_min), p.current_max);
            td = cfg.af.gamma*xi*s;
            td((th <= cfg.af.theta_min & td < 0) | (th >= cfg.af.theta_max & td > 0)) = 0;
            extra = td;
    end
    ec = ir_sat - ic;
    vu = p.v0 + kpe*ec + ipi;
    v_sat = min(max(vu, p.voltage_min), p.voltage_max);
    Leff = p.L + p.k/pos;
    dX = [vt; p.g - (p.k/(2*p.m))*(ic^2/pos^2); (-(p.R+p.Rs)*ic + p.k*(vt/pos^2)*ic + v_sat)/Leff; kie*ec + Kbi*(v_sat - vu); extra(:)];
end

function s = ekf_init_ms(y0, v0, cfg)
    [xc, Pc] = ekf_corr_ms([max(y0, cfg.x_floor_m + 1e-4); v0], cfg.P0, y0, cfg);
    s = struct('x', xc, 'P', Pc);
end

function s = ekf_step_ms(prev, yk, iprev, cfg)
    dt = cfg.Ts; I2 = eye(2);
    [k1, A1] = ekf_mech_ms(prev.x, iprev, cfg);             D1 = A1;
    [k2, A2] = ekf_mech_ms(prev.x + 0.5*dt*k1, iprev, cfg); D2 = A2*(I2 + 0.5*dt*D1);
    [k3, A3] = ekf_mech_ms(prev.x + 0.5*dt*k2, iprev, cfg); D3 = A3*(I2 + 0.5*dt*D2);
    [k4, A4] = ekf_mech_ms(prev.x + dt*k3, iprev, cfg);     D4 = A4*(I2 + dt*D3);
    xp = prev.x + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
    xp(1) = max(xp(1), cfg.x_floor_m + 1e-5);
    F = I2 + (dt/6)*(D1 + 2*D2 + 2*D3 + D4);
    [~, Al] = ekf_mech_ms(prev.x, iprev, cfg);
    G = [0 0; 0 cfg.q_acc];
    E = expm([Al, G; zeros(2), -Al.'] * dt);
    Qd = 0.5*(E(1:2,3:4)*E(1:2,1:2).' + (E(1:2,3:4)*E(1:2,1:2).').');
    Pp = 0.5*(F*prev.P*F.' + Qd + (F*prev.P*F.' + Qd).');
    [xu, Pu] = ekf_corr_ms(xp, Pp, yk, cfg);
    s = struct('x', xu, 'P', Pu);
end

function [d, A] = ekf_mech_ms(x, curr, cfg)
    g = max(x(1), cfg.x_floor_m + 1e-5);
    c = cfg.k/(2*cfg.m);
    d = [x(2); cfg.g - c*(curr^2)/(g^2)];
    A = [0 1; 2*c*(curr^2)/(g^3) 0];
end

function [xo, Po] = ekf_corr_ms(xp, Pp, ym, cfg)
    H = [1 0]; R = cfg.sigma_meas_m^2;
    K = Pp(:,1)/(Pp(1,1) + R);
    xo = xp + K*(ym - xp(1));
    xo(1) = max(xo(1), cfg.x_floor_m + 1e-5);
    B = eye(2) - K*H;
    Po = 0.5*(B*Pp*B.' + K*R*K.' + (B*Pp*B.' + K*R*K.').');
end

function out = ternary_ms(c, a, b), if c, out = a; else, out = b; end, end

function root_dir = find_project_root_ms(start_dir)
    curr = start_dir;
    for k = 1:8
        if isfile(fullfile(curr, 'Model', 'init_params.m')), root_dir = curr; return; end
        pdir = fileparts(curr); if strcmp(pdir, curr), break; end; curr = pdir;
    end
    error('Project root not found.');
end