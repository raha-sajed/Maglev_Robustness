function app = maglev_dashboard_gui()
%MAGLEV_DASHBOARD_GUI Lab-style MATLAB uifigure console for 3rd-order Quanser
%MAGLEV with 4 cascaded controllers, custom AWGN noise (um), optional
%2-state EKF, manual step/pulse/sine injection, live gauge, and 4-ctrl
%benchmarking.

    root = resolve_maglev_root();
    addpath(genpath(fullfile(root, 'Controllers', 'Adaptive_Fuzzy_SMC')));
    addpath(fullfile(root, 'Model'));

    p = load_model_params(fullfile(root, 'Model', 'init_params.m'));
    assets = load_controller_assets(root, p);

    colors = [
        0.12 0.38 0.75;  % PIDF+PI
        0.08 0.58 0.47;  % LQI+PI
        0.84 0.25 0.20;  % SMC+PI
        0.53 0.32 0.72   % AFSMC+PI
    ];

    fig = uifigure('Name', 'Quanser 3rd-Order Maglev — Control & EKF Console', ...
        'Position', [40 40 1440 860], 'Color', [0.91 0.93 0.96], ...
        'CloseRequestFcn', @on_close);

    root_gl = uigridlayout(fig, [3, 1]);
    root_gl.RowHeight = {48, '1x', 26};
    root_gl.Padding = [8 8 8 8];
    root_gl.RowSpacing = 6;

    % --- Top Command Bar ---
    top_pnl = uipanel(root_gl, 'BackgroundColor', [0.96 0.97 0.99], 'BorderType', 'line');
    top_gl = uigridlayout(top_pnl, [1, 9]);
    top_gl.ColumnWidth = {125, 195, 135, 145, 120, 115, 80, 115, '1x'};
    top_gl.Padding = [8 6 8 6];
    top_gl.ColumnSpacing = 6;

    uilabel(top_gl, 'Text', '● REAL-TIME ODE', 'FontWeight', 'bold', ...
        'FontColor', [0.08 0.55 0.26]);

    mode_row = uigridlayout(top_gl, [1, 2]);
    mode_row.ColumnWidth = {46, '1x'}; mode_row.Padding = [0 0 0 0];
    uilabel(mode_row, 'Text', 'Mode:', 'FontWeight', 'bold');
    dd_mode = uidropdown(mode_row, ...
        'Items', {'Manual (Live)', 'Phased (Compact P1)', 'Regulation (6 mm)'}, ...
        'Value', 'Manual (Live)', 'ValueChangedFcn', @(~,~)refresh_and_plot());

    uilabel(top_gl, 'Text', 'Plant: 3rd-Order (6 mm)', 'FontColor', [0.25 0.30 0.38]);
    uilabel(top_gl, 'Text', 'Limits: ±24 V | 0-3 A', 'FontColor', [0.25 0.30 0.38]);

    uibutton(top_gl, 'Text', '▶ Run / Pause', ...
        'BackgroundColor', [0.11 0.52 0.28], 'FontColor', 'w', 'FontWeight', 'bold', ...
        'ButtonPushedFcn', @toggle_run);
    uibutton(top_gl, 'Text', 'Compare 4', ...
        'BackgroundColor', [0.12 0.38 0.75], 'FontColor', 'w', 'FontWeight', 'bold', ...
        'ButtonPushedFcn', @run_benchmark);
    uibutton(top_gl, 'Text', 'Reset', 'ButtonPushedFcn', @(~,~)refresh_and_plot());
    uibutton(top_gl, 'Text', '■ E-STOP', ...
        'BackgroundColor', [0.78 0.16 0.16], 'FontColor', 'w', 'FontWeight', 'bold', ...
        'ButtonPushedFcn', @on_estop);
    lbl_top_status = uilabel(top_gl, 'Text', 'READY', 'HorizontalAlignment', 'right', ...
        'FontWeight', 'bold', 'FontColor', [0.15 0.22 0.34]);

    % --- Main 3-Column Workspace ---
    main_gl = uigridlayout(root_gl, [1, 3]);
    main_gl.ColumnWidth = {295, '1x', 275};
    main_gl.ColumnSpacing = 8;

    % Left Panel: Configuration & Manual Injections
    left_pnl = uipanel(main_gl, 'Title', 'BENCHMARK CONFIGURATION', ...
        'FontWeight', 'bold', 'BackgroundColor', [0.97 0.98 0.99]);
    l_gl = uigridlayout(left_pnl, [6, 1]);
    l_gl.RowHeight = {128, 124, 134, 154, 108, '1x'};
    l_gl.RowSpacing = 6; l_gl.Padding = [8 8 8 8];

    % 1. Controller Selection
    p_ctrl = uipanel(l_gl, 'Title', 'Controller Selection', 'BackgroundColor', 'w');
    pc_gl = uigridlayout(p_ctrl, [2, 2]); pc_gl.Padding = [6 6 6 6];
    ctrl_names = {'PIDF+PI', 'LQI+PI', 'SMC+PI', 'AFSMC+PI'};
    ctrl_btns = gobjects(1, 4);
    for k = 1:4
        ctrl_btns(k) = uibutton(pc_gl, 'Text', ctrl_names{k}, ...
            'ButtonPushedFcn', @(~,~)select_controller(k));
    end

    % 2. Key Parameters Readout
    p_prm = uipanel(l_gl, 'Title', 'Controller & Bias Parameters', 'BackgroundColor', 'w');
    pp_gl = uigridlayout(p_prm, [4, 2]); pp_gl.Padding = [6 4 6 4]; pp_gl.RowSpacing = 2;
    uilabel(pp_gl, 'Text', 'Sliding lambda');    lbl_lam = uilabel(pp_gl, 'Text', '', 'HorizontalAlignment', 'right');
    uilabel(pp_gl, 'Text', 'Boundary phi');      lbl_phi = uilabel(pp_gl, 'Text', '', 'HorizontalAlignment', 'right');
    uilabel(pp_gl, 'Text', 'Adapt gain gamma');  lbl_gam = uilabel(pp_gl, 'Text', '', 'HorizontalAlignment', 'right');
    uilabel(pp_gl, 'Text', 'i0 / v0 bias');      uilabel(pp_gl, 'Text', ...
        sprintf('%.3f A / %.2f V', p.i0, p.v0), 'HorizontalAlignment', 'right');

    % 3. Estimator & Noise
    p_est = uipanel(l_gl, 'Title', 'EKF & AWGN Sensor Noise', 'BackgroundColor', 'w');
    pe_gl = uigridlayout(p_est, [3, 2]);
    pe_gl.ColumnWidth = {96, '1x'};
    pe_gl.Padding = [6 4 6 4]; pe_gl.RowSpacing = 5;

    btn_noekf = uibutton(pe_gl, 'Text', 'No-EKF (Raw)', 'ButtonPushedFcn', @(~,~)set_ekf(false));
    btn_ekf   = uibutton(pe_gl, 'Text', '2-State EKF',  'ButtonPushedFcn', @(~,~)set_ekf(true));

    uilabel(pe_gl, 'Text', 'Noise std (um)');
    nrow = uigridlayout(pe_gl, [1, 4]);
    nrow.ColumnWidth = {'1x', 28, 30, 30}; nrow.Padding = [0 0 0 0]; nrow.ColumnSpacing = 3;
    ef_noise = uieditfield(nrow, 'numeric', 'Value', 10, 'Limits', [0 500], ...
        'ValueChangedFcn', @(~,~)refresh_and_plot());
    uibutton(nrow, 'Text', '0',  'ButtonPushedFcn', @(~,~)quick_noise(0));
    uibutton(nrow, 'Text', '10', 'ButtonPushedFcn', @(~,~)quick_noise(10));
    uibutton(nrow, 'Text', '60', 'ButtonPushedFcn', @(~,~)quick_noise(60));

    srow = uigridlayout(pe_gl, [1, 4]);
    srow.Layout.Row = 3; srow.Layout.Column = [1 2];
    srow.ColumnWidth = {36, 62, 38, '1x'}; srow.Padding = [0 0 0 0]; srow.ColumnSpacing = 4;
    uilabel(srow, 'Text', 'Seed');
    ef_seed = uieditfield(srow, 'numeric', 'Value', 42, 'Limits', [0 999999], ...
        'RoundFractionalValues', true, 'ValueChangedFcn', @(~,~)refresh_and_plot());
    uilabel(srow, 'Text', 'q_acc');
    ef_qacc = uieditfield(srow, 'numeric', 'Value', 1e-6, 'Limits', [1e-12 1e-1], ...
        'ValueChangedFcn', @(~,~)refresh_and_plot());

    % 4. Manual Step & Disturbance Controls
    p_man = uipanel(l_gl, 'Title', 'Manual Step & Disturbances', 'BackgroundColor', 'w');
    pm_gl = uigridlayout(p_man, [4, 2]); pm_gl.Padding = [6 4 6 4]; pm_gl.RowSpacing = 4;
    uibutton(pm_gl, 'Text', 'Step -0.8 mm', 'ButtonPushedFcn', @(~,~)inject_step(-0.8e-3));
    uibutton(pm_gl, 'Text', 'Step +0.8 mm', 'ButtonPushedFcn', @(~,~)inject_step(+0.8e-3));
    uibutton(pm_gl, 'Text', 'Pulse +0.8',   'ButtonPushedFcn', @(~,~)inject_pulse(+0.8));
    uibutton(pm_gl, 'Text', 'Pulse -0.8',   'ButtonPushedFcn', @(~,~)inject_pulse(-0.8));
    btn_sine = uibutton(pm_gl, 'Text', 'Sine 2Hz: OFF', 'ButtonPushedFcn', @toggle_sine);
    uibutton(pm_gl, 'Text', 'Clear Manual', 'ButtonPushedFcn', @clear_manual);
    lbl_man = uilabel(pm_gl, 'Text', 'Ref: 6.00 mm', 'FontSize', 10.5);
    lbl_man.Layout.Column = [1 2];

    % 5. Horizon & Export
    p_exp = uipanel(l_gl, 'Title', 'Simulation & Export', 'BackgroundColor', 'w');
    px_gl = uigridlayout(p_exp, [2, 2]); px_gl.Padding = [6 4 6 4]; px_gl.RowSpacing = 4;
    uilabel(px_gl, 'Text', 'Duration (s)');
    ef_dur = uieditfield(px_gl, 'numeric', 'Value', 10.5, 'Limits', [2.0 16.0], ...
        'ValueChangedFcn', @(~,~)refresh_and_plot());
    uibutton(px_gl, 'Text', 'Save PNG', 'ButtonPushedFcn', @(~,~)exportapp(fig, 'maglev_console.png'));
    uibutton(px_gl, 'Text', 'Save CSV', 'ButtonPushedFcn', @export_csv);

    lbl_risk = uilabel(l_gl, 'Text', 'Risk: Gentle (10 um)', 'FontWeight', 'bold', ...
        'FontColor', [0.08 0.55 0.26]);

    % Center Panel: Tabs + KPI Strip + Event Log
    c_gl = uigridlayout(main_gl, [3, 1]);
    c_gl.RowHeight = {'1x', 74, 118};
    c_gl.RowSpacing = 6; c_gl.Padding = [0 0 0 0];

    tabs = uitabgroup(c_gl);

    % Tab 1: Live Tracking
    t1 = uitab(tabs, 'Title', 'Live Tracking');
    t1g = uigridlayout(t1, [2, 1]); t1g.Padding = [6 6 6 6]; t1g.RowSpacing = 6;
    ax_pos = uiaxes(t1g, 'BackgroundColor', 'w');
    grid(ax_pos, 'on'); ylabel(ax_pos, 'Air-Gap (mm)'); title(ax_pos, 'Air-Gap Position Response');
    ax_pos.Toolbar.Visible = 'off';

    ax_iv = uiaxes(t1g, 'BackgroundColor', 'w');
    grid(ax_iv, 'on'); ylabel(ax_iv, 'Current (A)'); xlabel(ax_iv, 'Time (s)');
    title(ax_iv, 'Inner/Outer Loop Telemetry (Current & Voltage)');
    ax_iv.Toolbar.Visible = 'off';

    % Tab 2: 4-Controller Overlay
    t2 = uitab(tabs, 'Title', '4-Controller Overlay');
    t2g = uigridlayout(t2, [2, 2]); t2g.Padding = [6 6 6 6];
    ax_ov_x = uiaxes(t2g); title(ax_ov_x, 'Position (mm)'); grid(ax_ov_x, 'on'); ax_ov_x.Toolbar.Visible = 'off';
    ax_ov_e = uiaxes(t2g); title(ax_ov_e, 'Tracking Error (mm)'); grid(ax_ov_e, 'on'); ax_ov_e.Toolbar.Visible = 'off';
    ax_ov_i = uiaxes(t2g); title(ax_ov_i, 'Coil Current (A)'); grid(ax_ov_i, 'on'); ax_ov_i.Toolbar.Visible = 'off';
    ax_ov_v = uiaxes(t2g); title(ax_ov_v, 'Terminal Voltage (V)'); grid(ax_ov_v, 'on'); ax_ov_v.Toolbar.Visible = 'off';

    % Tab 3: EKF Comparison
    t3 = uitab(tabs, 'Title', 'EKF Comparison');
    t3g = uigridlayout(t3, [2, 2]); t3g.Padding = [6 6 6 6];
    ax_ek_x = uiaxes(t3g); title(ax_ek_x, 'Pos Error: x_hat - x_true (um)','Interpreter', 'none'); grid(ax_ek_x, 'on'); ax_ek_x.Toolbar.Visible = 'off';
    ax_ek_v = uiaxes(t3g); title(ax_ek_v, 'Vel Error: v_hat - v_true (mm/s)','Interpreter', 'none'); grid(ax_ek_v, 'on'); ax_ek_v.Toolbar.Visible = 'off';
    ax_ek_t = uiaxes(t3g); title(ax_ek_t, 'Position: True vs EKF (mm)'); grid(ax_ek_t, 'on'); ax_ek_t.Toolbar.Visible = 'off';
    tbl_cmp = uitable(t3g, 'Data', table()); tbl_cmp.Layout.Row = 2; tbl_cmp.Layout.Column = 2;

    % Tab 4: AFSMC Fuzzy
    t4 = uitab(tabs, 'Title', 'AFSMC Fuzzy');
    t4g = uigridlayout(t4, [2, 1]); t4g.Padding = [6 6 6 6];
    ax_fz_s = uiaxes(t4g); title(ax_fz_s, 'Sliding Surface s(t)'); grid(ax_fz_s, 'on'); ax_fz_s.Toolbar.Visible = 'off';
    ax_fz_d = uiaxes(t4g); title(ax_fz_d, 'Fuzzy Uncertainty Estimate delta_hat (m/s^2)'); grid(ax_fz_d, 'on'); ax_fz_d.Toolbar.Visible = 'off';

    % KPI Strip
    kpi_pnl = uipanel(c_gl, 'BackgroundColor', 'w', 'BorderType', 'line');
    k_gl = uigridlayout(kpi_pnl, [1, 6]); k_gl.Padding = [6 4 6 4];
    kpi_rmse = make_kpi_box(k_gl, 'RMSE (mm)');
    kpi_tv   = make_kpi_box(k_gl, 'Current TV (A)');
    kpi_dv   = make_kpi_box(k_gl, 'RMS dV (V)');
    kpi_sat  = make_kpi_box(k_gl, 'Sat Dur (s)');
    kpi_epos = make_kpi_box(k_gl, 'EKF Pos (um)');
    kpi_evel = make_kpi_box(k_gl, 'EKF Vel (mm/s)');

    % Event Log
    log_pnl = uipanel(c_gl, 'Title', 'Event Log', 'FontWeight', 'bold', 'BackgroundColor', 'w');
    lg_gl = uigridlayout(log_pnl, [1, 1]); lg_gl.Padding = [4 2 4 2];
    txt_log = uitextarea(lg_gl, 'Editable', 'off', 'Value', {'[init] Ready.'});

    % Right Panel: Vertical Gap Gauge & Scrubbing
    r_pnl = uipanel(main_gl, 'Title', 'MAGLEV GAP GAUGE', ...
        'FontWeight', 'bold', 'BackgroundColor', [0.97 0.98 0.99]);
    r_gl = uigridlayout(r_pnl, [4, 1]);
    r_gl.RowHeight = {'1x', 82, 46, 24};
    r_gl.Padding = [8 8 8 8]; r_gl.RowSpacing = 6;

    ax_gauge = uiaxes(r_gl, 'BackgroundColor', [0.99 0.99 1.0]);
    axis(ax_gauge, [-2.4 2.6 -3.2 13.5]);
    ax_gauge.YDir = 'reverse';
    ax_gauge.DataAspectRatio = [1 1 1];
    ax_gauge.XColor = 'none'; ax_gauge.Box = 'off';
    ylabel(ax_gauge, 'Gap from Magnet (mm)'); ax_gauge.Toolbar.Visible = 'off';

    st_pnl = uipanel(r_gl, 'BackgroundColor', 'w', 'BorderType', 'line');
    sg_gl = uigridlayout(st_pnl, [3, 1]); sg_gl.Padding = [6 4 6 4]; sg_gl.RowSpacing = 1;
    lbl_gap_big = uilabel(sg_gl, 'Text', 'GAP: 7.00 mm', 'FontSize', 14, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
    lbl_state   = uilabel(sg_gl, 'Text', 'STATUS: TRACKING', 'FontSize', 11, 'FontWeight', 'bold', 'HorizontalAlignment', 'center', 'FontColor', [0.08 0.55 0.26]);
    lbl_err_big = uilabel(sg_gl, 'Text', 'Error: +1.000 mm', 'FontSize', 11, 'HorizontalAlignment', 'center');

    sld_scrub = uislider(r_gl, 'Limits', [0 10.5], 'Value', 0, 'MinorTicks', [], 'ValueChangingFcn', @on_scrub);
    lbl_t_read = uilabel(r_gl, 'Text', 't = 0.000 s', 'HorizontalAlignment', 'center', 'FontWeight', 'bold');

    % Bottom Status Bar
    bot_pnl = uipanel(root_gl, 'BackgroundColor', [0.95 0.96 0.98], 'BorderType', 'line');
    b_gl = uigridlayout(bot_pnl, [1, 2]); b_gl.Padding = [10 2 10 2];
    lbl_bot = uilabel(b_gl, 'Text', 'System State: READY | EKF: ON | Ts = 1 ms', 'FontSize', 11);
    uilabel(b_gl, 'Text', 'MATLAB uifigure Console', 'HorizontalAlignment', 'right', 'FontSize', 11, 'FontColor', [0.4 0.45 0.52]);

    % State
    cur_ctrl = 'AFSMC+PI';
    use_ekf  = true;
    running  = false;
    tmr      = timer('ExecutionMode', 'fixedSpacing', 'Period', 0.04, 'TimerFcn', @(~,~)rt_tick());
    sim      = struct();
    bench_cache = struct();
    last_bench_tbl = table();

    app = struct('Figure', fig, 'Root', root);
    sync_param_labels();
    sync_toggle_styles();
    refresh_and_plot();

    % --- Callbacks ---
    function refresh_and_plot()
        reset_sim();
        run_to_end_silent();
        redraw_all(numel(sim.t));
    end

    function select_controller(idx)
        cur_ctrl = ctrl_names{idx};
        sync_toggle_styles();
        append_log(sprintf('Controller selected: %s', cur_ctrl));
        refresh_and_plot();
    end

    function set_ekf(flag)
        use_ekf = flag;
        sync_toggle_styles();
        append_log(sprintf('Estimator mode: %s', ternary(flag, '2-State EKF', 'No-EKF')));
        refresh_and_plot();
    end

    function quick_noise(v)
        ef_noise.Value = v;
        refresh_and_plot();
    end

    function inject_step(delta_m)
        sim.ref_offset = min(max(sim.ref_offset + delta_m, -2.5e-3), 3.0e-3);
        append_log(sprintf('Manual step %+.2f mm (offset=%.2f mm)', 1e3*delta_m, 1e3*sim.ref_offset));
        if ~running
            step_n(40); redraw_all(numel(sim.t));
        end
    end

    function inject_pulse(amp)
        sim.pulse_amp = amp;
        sim.pulse_rem = 0.5;
        append_log(sprintf('Manual force pulse %+.2f (0.5 s)', amp));
        if ~running
            step_n(40); redraw_all(numel(sim.t));
        end
    end

    function toggle_sine(~,~)
        sim.sine_on = ~sim.sine_on;
        btn_sine.Text = sprintf('Sine 2Hz: %s', ternary(sim.sine_on, 'ON', 'OFF'));
        append_log(sprintf('Manual sine disturbance %s', ternary(sim.sine_on, 'ON', 'OFF')));
    end

    function clear_manual(~,~)
        sim.ref_offset = 0; sim.pulse_rem = 0; sim.sine_on = false;
        btn_sine.Text = 'Sine 2Hz: OFF';
        append_log('Manual offsets cleared.');
    end

    function toggle_run(~,~)
        if running
            stop_timer();
            lbl_top_status.Text = 'PAUSED';
        else
            if sim.k >= sim.N, reset_sim(); end
            running = true;
            lbl_top_status.Text = 'RUNNING';
            start(tmr);
        end
    end

    function on_estop(~,~)
        stop_timer();
        sim.ref_offset = 0; sim.pulse_rem = 0; sim.sine_on = false;
        btn_sine.Text = 'Sine 2Hz: OFF';
        lbl_top_status.Text = 'E-STOP';
        lbl_state.Text = 'STATUS: E-STOP';
        lbl_state.FontColor = [0.78 0.16 0.16];
        append_log('EMERGENCY STOP triggered.');
    end

    function rt_tick()
        if ~isvalid(fig) || ~running, return; end
        step_n(25);
        redraw_all(numel(sim.t));
        if sim.k >= sim.N
            stop_timer();
            if ~sim.contact
                lbl_top_status.Text = 'DONE';
            end
        end
        drawnow limitrate;
    end

    function run_to_end_silent()
        while sim.k < sim.N
            step_n(200);
        end
    end

    function step_n(n_steps)
        opts = odeset('RelTol', 1e-5, 'AbsTol', 1e-7);
        for m = 1:n_steps
            if sim.k >= sim.N, break; end
            k = sim.k + 1;
            ta = sim.t_grid(k); tb = sim.t_grid(k+1);
            [xr, de] = eval_inputs(ta);
            if use_ekf
                xfb = sim.ekf_st.x(1); vfb = sim.ekf_st.x(2);
            else
                xfb = max(sim.st(1) + sim.w_x(k), 1.5e-3);
                vfb = sim.v_diff_fb;   % Shared filtered derivative (no access to true velocity)
            end
            [~, vk, sk, dk] = step_rhs(sim.st, cur_ctrl, xfb, vfb, xr, de, p, assets);
            [~, Xs] = ode45(@(~,s)step_rhs(s, cur_ctrl, xfb, vfb, xr, de, p, assets), [ta tb], sim.st, opts);
            ist = sim.st(3); sim.st = Xs(end,:).';
            % Physical contact guard (magnet at 0.2 mm, pedestal at 12.2 mm)
            if sim.st(1) <= 0.2e-3 || sim.st(1) >= 12.2e-3
                sim.st(1) = min(max(sim.st(1), 0.2e-3), 12.2e-3);
                sim.st(2) = 0;
                sim.k = sim.N;
                sim.contact = true;
                stop_timer();
                lbl_top_status.Text = 'CONTACT!';
                lbl_state.Text = 'STATUS: CONTACT / DROP';
                lbl_state.FontColor = [0.82 0.16 0.16];
                append_log(sprintf('Physical limit hit at t=%.3f s (gap=%.2f mm).', tb, 1e3*sim.st(1)));
                break;
            end
            yk = max(sim.st(1) + sim.w_x(k+1), 1.5e-3);
            if use_ekf
                sim.ekf_st = ekf_step(sim.ekf_st, yk, sim.i_prev, sim.ekf_cfg);
            else
                N_diff        = assets.cfg.N_pid;
                alpha_d       = exp(-N_diff * sim.Ts);
                sim.v_diff_fb = ((1.0 - alpha_d) / sim.Ts) * (yk - sim.z_diff);
                sim.z_diff    = alpha_d * sim.z_diff + (1.0 - alpha_d) * yk;
            end
            sim.i_prev = min(max(0.5*(ist+sim.st(3)), p.current_min), p.current_max);
            sim.k = k;
            sim.t(end+1,1) = tb; sim.x(end+1,1) = sim.st(1); sim.v(end+1,1) = sim.st(2);
            sim.i(end+1,1) = sim.st(3); sim.xref(end+1,1) = eval_ref_only(tb);
            sim.vcmd(end+1,1) = vk; sim.s(end+1,1) = sk; sim.dhat(end+1,1) = dk;
            if use_ekf
                sim.xh(end+1,1) = sim.ekf_st.x(1); sim.vh(end+1,1) = sim.ekf_st.x(2);
            else
                sim.xh(end+1,1) = yk; sim.vh(end+1,1) = sim.v_diff_fb;
            end
        end
    end

    function [xr, de] = eval_inputs(t_now)
        switch dd_mode.Value
            case 'Phased (Compact P1)'
                t1 = min(1.5, 0.25*sim.T_end); t2 = min(4.5, 0.65*sim.T_end); t3 = min(7.5, 0.85*sim.T_end);
                base_r = 6e-3 - 0.8e-3*double(t_now >= t1 & t_now < t1 + 1.5);
                base_d = 0.8*double(t_now >= t2 + 0.5 & t_now < t2 + 1.0) ...
                       + 0.4*sin(2*pi*2*(t_now - t3))*double(t_now >= t3);
            otherwise
                base_r = 6e-3; base_d = 0;
        end
        xr = min(max(base_r + sim.ref_offset, 2.5e-3), 10.5e-3);
        pulse_d = 0;
        if sim.pulse_rem > 0
            pulse_d = sim.pulse_amp;
            sim.pulse_rem = max(0, sim.pulse_rem - sim.Ts);
        end
        sine_d = 0;
        if sim.sine_on
            sine_d = 0.4*sin(2*pi*2*t_now);
        end
        de = base_d + pulse_d + sine_d;
    end

    function xr = eval_ref_only(t_now)
        switch dd_mode.Value
            case 'Phased (Compact P1)'
                t1 = min(1.5, 0.25*sim.T_end);
                base_r = 6e-3 - 0.8e-3*double(t_now >= t1 & t_now < t1 + 1.5);
            otherwise
                base_r = 6e-3;
        end
        xr = min(max(base_r + sim.ref_offset, 2.5e-3), 10.5e-3);
    end

    function run_benchmark(~,~)
        stop_timer();
        lbl_top_status.Text = 'BENCHMARKING'; drawnow;
        saved_ctrl = cur_ctrl;
        rows = [];
        bench_cache = struct();
        for k = 1:4
            cur_ctrl = ctrl_names{k};
            reset_sim();
            run_to_end_silent();
            key = matlab.lang.makeValidName(cur_ctrl);
            bench_cache.(key) = sim;
            T_span = max(sim.t(end), eps);
            e = sim.x - sim.xref;
            rows = [rows; table(string(cur_ctrl), ...
                1e3*sqrt(trapz(sim.t, e.^2)/T_span), sum(abs(diff(sim.i))), ...
                sqrt(trapz(sim.t, (sim.vcmd - p.v0).^2)/T_span), ...
                trapz(sim.t, double(abs(sim.vcmd) >= p.voltage_max - 1e-4)), ...
                1e6*sqrt(mean((sim.xh - sim.x).^2)), 1e3*sqrt(mean((sim.vh - sim.v).^2)), ...
                'VariableNames', {'Controller','RMSE_mm','TV_A','RMS_dV_V','Sat_s','EKF_Pos_um','EKF_Vel_mms'})]; %#ok<AGROW>
        end
        last_bench_tbl = rows;
        tbl_cmp.Data = rows;
        render_overlay_tabs();
        cur_ctrl = saved_ctrl;
        sync_toggle_styles();
        if isvalid(fig) && isvalid(tabs) && isvalid(t2)
            tabs.SelectedTab = t2;
        end
        lbl_top_status.Text = 'DONE';
        append_log('4-controller benchmark completed.');
    end

    function render_overlay_tabs()
        fields = fieldnames(bench_cache);
        axes_set = {ax_ov_x, ax_ov_e, ax_ov_i, ax_ov_v};
        for a = 1:4, cla(axes_set{a}); hold(axes_set{a}, 'on'); end
        for k = 1:numel(fields)
            s = bench_cache.(fields{k});
            c = colors(k,:);
            plot(ax_ov_x, s.t, 1e3*s.x, 'Color', c, 'LineWidth', 1.4, 'DisplayName', ctrl_names{k});
            plot(ax_ov_e, s.t, 1e3*(s.x - s.xref), 'Color', c, 'LineWidth', 1.2);
            plot(ax_ov_i, s.t, s.i, 'Color', c, 'LineWidth', 1.2);
            plot(ax_ov_v, s.t, s.vcmd, 'Color', c, 'LineWidth', 1.1);
        end
        legend(ax_ov_x, 'Location', 'northeast');
        yline(ax_ov_v, p.voltage_max, '--r'); yline(ax_ov_v, p.voltage_min, '--k');
    end

    function redraw_all(idx)
        idx = min(max(idx, 1), numel(sim.t));
        c_idx = find(strcmp(cur_ctrl, ctrl_names), 1);
        col = colors(max(c_idx, 1), :);

        % Tab 1: Position
        cla(ax_pos); hold(ax_pos, 'on');
        plot(ax_pos, sim.t, 1e3*sim.x, 'Color', col, 'LineWidth', 1.6, 'DisplayName', 'True x');
        plot(ax_pos, sim.t, 1e3*sim.xref, '--k', 'LineWidth', 1.2, 'DisplayName', 'Reference');
        if use_ekf
            plot(ax_pos, sim.t, 1e3*sim.xh, ':', 'Color', [0.15 0.15 0.15], 'LineWidth', 1.3, 'DisplayName', 'EKF x_hat');
        end
        yline(ax_pos, 11.5, '--r', 'Upper Guard', ...
        'LabelHorizontalAlignment', 'left', 'LabelVerticalAlignment', 'bottom', ...
        'HandleVisibility', 'off');
        yline(ax_pos, 1.5, '--r', 'Lower Guard', 'HandleVisibility', 'off', 'LabelHorizontalAlignment', 'left');
        xlim(ax_pos, [0 sim.T_end]); legend(ax_pos, 'Location', 'northeast');

        % Tab 1: Current & Voltage (dual axis)
        cla(ax_iv); yyaxis(ax_iv, 'left'); cla(ax_iv);
        h_i = plot(ax_iv, sim.t, sim.i, 'Color', col, 'LineWidth', 1.4, ...
            'DisplayName', 'Current (left)');
        ylabel(ax_iv, 'Current (A)'); ylim(ax_iv, [0 3.2]);

        yyaxis(ax_iv, 'right'); cla(ax_iv); hold(ax_iv, 'on');
        h_v = plot(ax_iv, sim.t, sim.vcmd, '--', 'Color', [0.35 0.40 0.48], 'LineWidth', 1.1, ...
            'DisplayName', 'Voltage (right)');
        yline(ax_iv,  p.voltage_max, ':', 'Color', [0.82 0.20 0.18], 'HandleVisibility', 'off');
        yline(ax_iv,  p.voltage_min, ':', 'Color', [0.25 0.28 0.34], 'HandleVisibility', 'off');
        ylabel(ax_iv, 'Voltage (V)'); ylim(ax_iv, [-27 27]);
        xlim(ax_iv, [0 sim.T_end]);
        legend(ax_iv, [h_i, h_v], {'Current (left)', 'Voltage (right)'}, ...
            'Location', 'northeast', 'Orientation', 'horizontal');

        % Tab 3: EKF
        cla(ax_ek_x); plot(ax_ek_x, sim.t, 1e6*(sim.xh - sim.x), 'Color', col);
        cla(ax_ek_v); plot(ax_ek_v, sim.t, 1e3*(sim.vh - sim.v), 'Color', colors(2,:));
        cla(ax_ek_t); hold(ax_ek_t, 'on');
        plot(ax_ek_t, sim.t, 1e3*sim.x, 'Color', col, 'DisplayName', 'True');
        plot(ax_ek_t, sim.t, 1e3*sim.xh, '--k', 'DisplayName', 'EKF');
        legend(ax_ek_t, 'Location', 'best');

        % Tab 4: AFSMC Fuzzy (controller-aware display)
        cla(ax_fz_s); cla(ax_fz_d);
        if strcmp(cur_ctrl, 'AFSMC+PI')
            plot(ax_fz_s, sim.t, sim.s, 'Color', colors(3,:), 'LineWidth', 1.2);
            plot(ax_fz_d, sim.t, sim.dhat, 'Color', colors(4,:), 'LineWidth', 1.2);
        elseif strcmp(cur_ctrl, 'SMC+PI')
            plot(ax_fz_s, sim.t, sim.s, 'Color', colors(3,:), 'LineWidth', 1.2);
            text(ax_fz_d, 0.5, 0.5, 'Fuzzy estimator \delta_{hat} is only active in AFSMC+PI', ...
                'Units', 'normalized', 'HorizontalAlignment', 'center', 'Color', [0.45 0.5 0.56]);
        else
            text(ax_fz_s, 0.5, 0.5, sprintf('Not applicable for %s (select SMC+PI or AFSMC+PI)', cur_ctrl), ...
                'Units', 'normalized', 'HorizontalAlignment', 'center', 'Color', [0.45 0.5 0.56]);
            text(ax_fz_d, 0.5, 0.5, sprintf('Not applicable for %s (select AFSMC+PI)', cur_ctrl), ...
                'Units', 'normalized', 'HorizontalAlignment', 'center', 'Color', [0.45 0.5 0.56]);
        end

        % KPIs
        T_span = max(sim.t(end), eps);
        e = sim.x - sim.xref;
        rmse = 1e3*sqrt(trapz(sim.t, e.^2)/T_span);
        tv   = sum(abs(diff(sim.i)));
        dv   = sqrt(trapz(sim.t, (sim.vcmd - p.v0).^2)/T_span);
        sat  = trapz(sim.t, double(abs(sim.vcmd) >= p.voltage_max - 1e-4));
        epos = 1e6*sqrt(mean((sim.xh - sim.x).^2));
        evel = 1e3*sqrt(mean((sim.vh - sim.v).^2));
        kpi_rmse.Text = sprintf('%.3f', rmse); kpi_tv.Text = sprintf('%.2f', tv);
        kpi_dv.Text   = sprintf('%.2f', dv);   kpi_sat.Text = sprintf('%.3f', sat);
        kpi_epos.Text = sprintf('%.1f', epos); kpi_evel.Text = sprintf('%.2f', evel);

        % Vertical Gauge (0 mm = electromagnet face, positive downward)
        gap = 1e3*sim.x(idx); ref = 1e3*sim.xref(idx);
        r = 0.72;
        cla(ax_gauge); hold(ax_gauge, 'on');
        axis(ax_gauge, [-2.4 2.6 -3.2 15.2]);
        ax_gauge.YDir = 'reverse';
        ax_gauge.DataAspectRatio = [1 1 1];
        ax_gauge.XColor = 'none'; ax_gauge.Box = 'off';

        % Electromagnet core + copper coil windings (above y = 0)
        rectangle(ax_gauge, 'Position', [-1.35 -2.8 2.7 2.8], ...
            'FaceColor', [0.16 0.22 0.32], 'EdgeColor', [0.08 0.12 0.18], 'Curvature', 0.08);
        for yc = linspace(-2.5, -0.45, 5)
            rectangle(ax_gauge, 'Position', [-1.22 yc 2.44 0.24], ...
                'FaceColor', [0.84 0.49 0.16], 'EdgeColor', 'none');
        end
        plot(ax_gauge, [-1.5 1.5], [0 0], '-', 'Color', [0.08 0.12 0.18], 'LineWidth', 2.5);

        % Reference gap line & lower pedestal
        yline(ax_gauge, ref, '--', 'Color', [0.08 0.58 0.47], 'LineWidth', 1.4);
        rectangle(ax_gauge, 'Position', [-1.6 (12.2 + 2*r) 3.2 1.2], ...
            'FaceColor', [0.78 0.81 0.86], 'EdgeColor', [0.55 0.58 0.64]);

        % Steel ball (top surface at y = gap)
        th = linspace(0, 2*pi, 48);
        fill(ax_gauge, r*cos(th), (gap + r) + r*sin(th), col, ...
            'EdgeColor', [0.1 0.14 0.2], 'LineWidth', 1.2);

        % Gap measurement indicator from magnet (0) to ball top (gap)
        plot(ax_gauge, [1.75 1.75], [0 gap], '-', 'Color', [0.22 0.30 0.42], 'LineWidth', 1.5);
        plot(ax_gauge, [1.55 1.95], [0 0], '-', 'Color', [0.22 0.30 0.42], 'LineWidth', 1.2);
        plot(ax_gauge, [1.55 1.95], [gap gap], '-', 'Color', [0.22 0.30 0.42], 'LineWidth', 1.2);

        % Gauge readouts & slider
        is_sat = abs(sim.vcmd(idx)) >= p.voltage_max - 1e-3;
        lbl_gap_big.Text = sprintf('GAP: %.2f mm', gap);
        if sim.contact
            lbl_state.Text = 'STATUS: CONTACT / DROP';
            lbl_state.FontColor = [0.82 0.16 0.16];
        else
            lbl_state.Text = ternary(is_sat, 'STATUS: SATURATED', 'STATUS: STABLE');
            lbl_state.FontColor = ternary(is_sat, [0.82 0.20 0.18], [0.08 0.55 0.26]);
        end
        lbl_err_big.Text = sprintf('Error: %+.3f mm', gap - ref);
        lbl_man.Text     = sprintf('Ref: %.2f mm (offset %+.2f)', ref, 1e3*sim.ref_offset);

        ticks = linspace(0, sim.T_end, 6);
        sld_scrub.Limits = [0 sim.T_end];
        sld_scrub.MajorTicks = ticks;
        sld_scrub.MajorTickLabels = compose('%.1f', ticks);
        sld_scrub.Value = sim.t(idx);

        lbl_t_read.Text = sprintf('t = %.3f s  |  I = %.2f A  |  V = %.1f V', ...
            sim.t(idx), sim.i(idx), sim.vcmd(idx));
        lbl_bot.Text = sprintf('System State: %s | EKF: %s | Noise: %.0f um', ...
            lbl_top_status.Text, ternary(use_ekf, 'ON', 'OFF'), ef_noise.Value);
    end

    function on_scrub(~, ev)
        stop_timer();
        if isempty(sim.t), return; end
        [~, idx] = min(abs(sim.t - ev.Value));
        redraw_all(idx);
    end

    function reset_sim()
        stop_timer();
        Ts = 1e-3; T_end = ef_dur.Value; N = max(20, round(T_end/Ts));
        t_grid = (0:N)'*Ts;
        sigma_m = ef_noise.Value * 1e-6;
        rng(ef_seed.Value);
        w_x = sigma_m * randn(size(t_grid)) * double(sigma_m > 0);
        x0 = 7e-3; v0 = 0; i0 = p.i0;
        st = init_ctrl_state(cur_ctrl, x0, v0, i0, assets.cfg);
        ekf_cfg = struct('Ts',Ts,'m',p.m,'k',p.k,'g',p.g,'sigma',max(sigma_m,1e-9), ...
            'q_acc',ef_qacc.Value,'floor',1e-4,'ib',[p.current_min p.current_max],'P0',diag([(1e-4)^2,0.01^2]));
        y0_meas = max(x0 + w_x(1), 1.5e-3);
        ekf_st = ekf_init(y0_meas, v0, ekf_cfg);
        sim = struct('Ts',Ts,'T_end',T_end,'N',N,'k',0,'t_grid',t_grid,'w_x',w_x, ...
            'ref_offset',0,'pulse_amp',0,'pulse_rem',0,'sine_on',false, ...
            'ekf_cfg',ekf_cfg,'ekf_st',ekf_st,'st',st,'i_prev',i0, ...
            'z_diff',y0_meas,'v_diff_fb',0.0, ...
            't',0,'x',x0,'v',v0,'i',i0,'xref',6e-3,'vcmd',p.v0, ...
            'xh',ekf_st.x(1),'vh',ekf_st.x(2),'s',0,'dhat',0,'contact',false);
        btn_sine.Text = 'Sine 2Hz: OFF';
        update_risk_label();
        lbl_top_status.Text = 'READY';
    end

    function update_risk_label()
        v = ef_noise.Value;
        if v == 0
            lbl_risk.Text = 'Risk: Zero (Noiseless)'; lbl_risk.FontColor = [0.12 0.45 0.78];
        elseif v <= 25
            lbl_risk.Text = sprintf('Risk: Gentle (%.0f um)', v); lbl_risk.FontColor = [0.08 0.55 0.26];
        elseif v <= 80
            lbl_risk.Text = sprintf('Risk: High (%.0f um)', v); lbl_risk.FontColor = [0.80 0.45 0.05];
        else
            lbl_risk.Text = sprintf('Risk: Severe (%.0f um)', v); lbl_risk.FontColor = [0.82 0.16 0.16];
        end
    end

    function sync_param_labels()
        lbl_lam.Text = sprintf('%.1f', assets.cfg.smc.lambda);
        lbl_phi.Text = sprintf('%.2e', assets.cfg.smc.phi);
        lbl_gam.Text = sprintf('%.1f', assets.cfg.af.gamma);
    end

    function sync_toggle_styles()
        for k = 1:4
            if strcmp(ctrl_names{k}, cur_ctrl)
                ctrl_btns(k).BackgroundColor = [0.12 0.38 0.75]; ctrl_btns(k).FontColor = 'w';
            else
                ctrl_btns(k).BackgroundColor = [0.93 0.94 0.96]; ctrl_btns(k).FontColor = [0.1 0.12 0.16];
            end
        end
        btn_ekf.BackgroundColor   = ternary(use_ekf,  [0.08 0.58 0.47], [0.93 0.94 0.96]);
        btn_ekf.FontColor         = ternary(use_ekf,  'w', [0.1 0.12 0.16]);
        btn_noekf.BackgroundColor = ternary(~use_ekf, [0.45 0.48 0.55], [0.93 0.94 0.96]);
        btn_noekf.FontColor       = ternary(~use_ekf, 'w', [0.1 0.12 0.16]);
    end

    function append_log(msg)
        ts = datestr(now, 'HH:MM:SS'); %#ok<TNOW1,DATST>
        cur = txt_log.Value;
        cur{end+1} = sprintf('[%s] %s', ts, msg);
        if numel(cur) > 40, cur = cur(end-39:end); end
        txt_log.Value = cur;
    end

    function export_csv(~,~)
        if isempty(last_bench_tbl)
            uialert(fig, 'Run "Compare 4" first to generate benchmark metrics.', 'Save CSV');
            return;
        end
        [fn, fp] = uiputfile('maglev_benchmark.csv');
        if ~isequal(fn, 0), writetable(last_bench_tbl, fullfile(fp, fn)); end
    end

    function stop_timer()
        running = false;
        if strcmp(tmr.Running, 'on'), stop(tmr); end
    end

    function on_close(~,~)
        stop_timer(); delete(tmr); delete(fig);
    end
end

%% ========================================================================
%  HELPERS & SIMULATION KERNEL
%  ========================================================================
function lbl = make_kpi_box(parent, title_str)
    p = uipanel(parent, 'BackgroundColor', [0.97 0.98 0.99], 'BorderType', 'line');
    g = uigridlayout(p, [2, 1]); g.Padding = [4 2 4 2]; g.RowSpacing = 0;
    uilabel(g, 'Text', title_str, 'FontSize', 9.5, 'HorizontalAlignment', 'center', 'FontColor', [0.4 0.45 0.52]);
    lbl = uilabel(g, 'Text', '-', 'FontSize', 13, 'FontWeight', 'bold', 'HorizontalAlignment', 'center');
end

function root = resolve_maglev_root()
    hint = '/Users/raha/Documents/learning skills/uni things/project/Maglev_Robustness';
    if isfolder(fullfile(hint, 'Model')) && isfolder(fullfile(hint, 'Controllers')), root = hint; return; end
    curr = fileparts(mfilename('fullpath'));
    for k = 1:8
        if isfile(fullfile(curr, 'Model', 'init_params.m')), root = curr; return; end
        parent = fileparts(curr); if strcmp(parent, curr), break; end; curr = parent;
    end
    error('Project root not found.');
end

function p = load_model_params(init_script)
    evalin('base', sprintf('run(''%s'')', strrep(init_script, '''', '''''')));
    p = evalin('base', 'params');
end

function assets = load_controller_assets(root, p)
    croot = fullfile(root, 'Controllers');
    S_pid = load(fullfile(croot, 'PID', 'pid_final.mat'));
    S_lqi = load(fullfile(croot, 'LQI', 'lqi_final.mat'));
    S_smc = load(fullfile(croot, 'SMC', 'smc_final.mat'));
    S_af  = load(fullfile(croot, 'Adaptive_Fuzzy_SMC', 'afsmc_final.mat'));

    zeta_e = 0.8; w_ne = 350;
    assets.kpe = (2*zeta_e*w_ne*p.tau_e - 1)/p.Ke;
    assets.kie = (w_ne^2*p.tau_e)/p.Ke;
    assets.Kbi = assets.kie/assets.kpe;

    cfg = struct();
    if isfield(S_pid, 'pid_final') && isfield(S_pid.pid_final, 'Kp')
        cfg.Kp = S_pid.pid_final.Kp; cfg.Ki = S_pid.pid_final.Ki; cfg.Kd = S_pid.pid_final.Kd;
        cfg.N_pid = S_pid.pid_final.N; cfg.Kb_pid = S_pid.pid_final.Kb;
    else
        cfg.Kp = -205.7890; cfg.Ki = -651.2897; cfg.Kd = -2.9127; cfg.N_pid = 500; cfg.Kb_pid = 50;
    end
    if isfield(S_lqi, 'K_aug')
        cfg.K_aug = reshape(S_lqi.K_aug, 1, 3);
    else
        cfg.K_aug = [S_lqi.K1, S_lqi.K2, S_lqi.K3];
    end
    cfg.Kb_lqi = 50;
    cfg.smc = S_smc.smc; cfg.smc.phi = 1e-2;
    cfg.af  = S_af.af;   cfg.af.phi  = 1e-2;
    if ~isfield(cfg.af, 'theta_initial')
        cfg.af.theta_initial = zeros(9, 1);
    end
    assets.cfg = cfg;
end

function X0 = init_ctrl_state(cname, x0, v0, i0, cfg)
    switch cname
        case {'PIDF+PI', 'LQI+PI'}, X0 = [x0; v0; i0; 0; 0; 0];
        case 'SMC+PI',              X0 = [x0; v0; i0; 0];
        case 'AFSMC+PI',            X0 = [x0; v0; i0; 0; cfg.af.theta_initial(:)];
    end
end

function [dX, v_sat, s_var, dhat] = step_rhs(st, cname, xfb, vfb, xref, dext, p, assets)
    cfg = assets.cfg;
    xt = st(1); vt = st(2); ic = st(3); ipi = st(4);
    pos = max(xt, 1e-5); xfbs = max(xfb, 1.5e-3); efb = xfbs - xref;
    s_var = 0; dhat = 0; extra = [];

    switch cname
        case 'PIDF+PI'
            ep = xref - xfbs;
            dterm = -cfg.Kd * vfb;
            iru = p.i0 + cfg.Kp*ep + st(5) + dterm;
            irs = min(max(iru, p.current_min), p.current_max);
            extra = [cfg.Ki*ep + cfg.Kb_pid*(irs - iru); 0];
        case 'LQI+PI'
            iru = p.i0 - cfg.K_aug*[xfbs - p.x0; vfb; st(5)] + st(6);
            irs = min(max(iru, p.current_min), p.current_max);
            extra = [efb; cfg.Kb_lqi*(irs - iru)];
        case 'SMC+PI'
            s_var = vfb + cfg.smc.lambda*efb;
            sat = min(max(s_var/cfg.smc.phi, -1), 1);
            rad = (2*p.m*xfbs^2/p.k)*(p.g + cfg.smc.lambda*vfb + cfg.smc.eta*sat);
            irs = min(max(sqrt(max(rad, 0)), p.current_min), p.current_max);
        case 'AFSMC+PI'
            th = st(5:13);
            s_var = vfb + cfg.af.lambda*efb;
            sat = min(max(s_var/cfg.af.phi, -1), 1);
            xi = afsmc_fuzzy_basis(efb, s_var, cfg.af);
            dhat = th.' * xi;
            rad = (2*p.m*xfbs^2/p.k)*(p.g + cfg.af.lambda*vfb + dhat + cfg.af.k_s*sat);
            irs = min(max(sqrt(max(rad, 0)), p.current_min), p.current_max);
            td = cfg.af.gamma*xi*s_var;
            td((th <= cfg.af.theta_min & td < 0) | (th >= cfg.af.theta_max & td > 0)) = 0;
            extra = td;
    end

    ec = irs - ic;
    vu = p.v0 + assets.kpe*ec + ipi;
    v_sat = min(max(vu, p.voltage_min), p.voltage_max);
    di_pi = assets.kie*ec + assets.Kbi*(v_sat - vu);
    Leff = p.L + p.k/pos;
    dX = [vt; ...
          p.g - (p.k/(2*p.m))*(ic^2/pos^2) + dext; ...
          (-(p.R + p.Rs)*ic + (p.k)*(vt/pos^2)*ic + v_sat)/Leff; ...
          di_pi; ...
          extra(:)];
end

function s = ekf_init(y0, v0, cfg)
    [xc, Pc] = ekf_corr([max(y0, cfg.floor + 1e-4); v0], cfg.P0, y0, cfg);
    s = struct('x', xc, 'P', Pc);
end

function s = ekf_step(prev, yk, iprev, cfg)
    dt = cfg.Ts; I2 = eye(2);
    [k1, A1] = ekf_mech(prev.x, iprev, cfg);             D1 = A1;
    [k2, A2] = ekf_mech(prev.x + 0.5*dt*k1, iprev, cfg); D2 = A2*(I2 + 0.5*dt*D1);
    [k3, A3] = ekf_mech(prev.x + 0.5*dt*k2, iprev, cfg); D3 = A3*(I2 + 0.5*dt*D2);
    [k4, A4] = ekf_mech(prev.x + dt*k3, iprev, cfg);     D4 = A4*(I2 + dt*D3);
    xp = prev.x + (dt/6)*(k1 + 2*k2 + 2*k3 + k4);
    xp(1) = max(xp(1), cfg.floor + 1e-5);
    F = I2 + (dt/6)*(D1 + 2*D2 + 2*D3 + D4);

    [~, Al] = ekf_mech(prev.x, iprev, cfg);
    G = [0 0; 0 cfg.q_acc];
    E = expm([Al, G; zeros(2), -Al.'] * dt);
    Qd = 0.5*(E(1:2, 3:4)*E(1:2, 1:2).' + (E(1:2, 3:4)*E(1:2, 1:2).').');

    Pp = F*prev.P*F.' + Qd;
    Pp = 0.5*(Pp + Pp.');
    [xu, Pu] = ekf_corr(xp, Pp, yk, cfg);
    s = struct('x', xu, 'P', Pu);
end

function [d, A] = ekf_mech(x, curr, cfg)
    g = max(x(1), cfg.floor + 1e-5);
    c = cfg.k/(2*cfg.m);
    d = [x(2); cfg.g - c*(curr^2)/(g^2)];
    A = [0 1; 2*c*(curr^2)/(g^3) 0];
end

function [xo, Po] = ekf_corr(xp, Pp, ym, cfg)
    H = [1 0]; R = cfg.sigma^2;
    K = Pp(:, 1)/(Pp(1, 1) + R);
    xo = xp + K*(ym - xp(1));
    xo(1) = max(xo(1), cfg.floor + 1e-5);
    B = eye(2) - K*H;
    Po = B*Pp*B.' + K*R*K.';
    Po = 0.5*(Po + Po.');
end

function out = ternary(c, a, b)
    if c, out = a; else, out = b; end
end