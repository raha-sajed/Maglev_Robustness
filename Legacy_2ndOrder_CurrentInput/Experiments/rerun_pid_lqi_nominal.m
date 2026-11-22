%% rerun_pid_lqi_nominal.m
% Re-run the final PID and LQI nonlinear Simulink models using identical
% solver settings and calculate common nominal-performance metrics.
%
% Place this file in:
%   Maglev_Robustness/Experiments/
%
% Run from any folder with:
%   run('Experiments/rerun_pid_lqi_nominal.m')

clear;
clc;
close all;

%% 1. Resolve project paths
this_file = mfilename('fullpath');
experiments_folder = fileparts(this_file);
project_root = fileparts(experiments_folder);

init_file = fullfile(project_root, 'Model', 'init_params.m');

pid_folder = fullfile(project_root, 'Controllers', 'PID');
pid_model_file = fullfile(pid_folder, 'pid_simulink_nonlinear.slx');
pid_data_file = fullfile(pid_folder, 'pid_final.mat');

lqi_folder = fullfile(project_root, 'Controllers', 'LQI/');
lqi_model_file = fullfile(lqi_folder, 'lqi_simulink_nonlinear.slx');
lqi_data_file = fullfile(lqi_folder, 'lqi_final.mat');

required_files = {init_file, pid_model_file, pid_data_file, ...
                  lqi_model_file, lqi_data_file};
for n = 1:numel(required_files)
    if ~isfile(required_files{n})
        error('Required file not found:\n%s', required_files{n});
    end
end

%% 2. Common nominal experiment and solver settings
run(init_file);

x_reference = params.x0;
initial_state = [0.009; 0];
current_min_common = 0;
current_max_common = 1;

solver_settings = struct();
solver_settings.StartTime = '0';
solver_settings.StopTime = '2';
solver_settings.SolverType = 'Variable-step';
solver_settings.Solver = 'ode45';
solver_settings.MaxStep = '1e-3';
solver_settings.MinStep = 'auto';
solver_settings.InitialStep = 'auto';
solver_settings.RelTol = '1e-8';
solver_settings.AbsTol = '1e-10';

fprintf('\n===== COMMON NOMINAL TEST =====\n');
fprintf('Initial position: %.6f mm\n', initial_state(1)*1000);
fprintf('Initial velocity: %.6f m/s\n', initial_state(2));
fprintf('Reference:        %.6f mm\n', x_reference*1000);
fprintf('Current limits:   [%.3f, %.3f] A\n', ...
        current_min_common, current_max_common);
fprintf('Solver:           %s\n', solver_settings.Solver);
fprintf('MaxStep:          %s\n', solver_settings.MaxStep);
fprintf('RelTol:           %s\n', solver_settings.RelTol);
fprintf('AbsTol:           %s\n', solver_settings.AbsTol);

%% 3. Run PID model
fprintf('\n===== RUNNING PID =====\n');
load(pid_data_file);

[~, pid_model] = fileparts(pid_model_file);
load_system(pid_model_file);
apply_solver(pid_model, solver_settings);
print_solver(pid_model);

out_pid = sim(pid_model, 'ReturnWorkspaceOutputs', 'on');
pid_metrics = calculate_common_metrics( ...
    out_pid, params.x0, params.i0, ...
    current_min_common, current_max_common, 'PID');

close_system(pid_model, 0);

%% 4. Reload common parameters, then run LQI model
% Loading controller MAT files may introduce controller-specific variables;
% re-running init_params guarantees the same nominal plant parameters.
run(init_file);
x_reference = params.x0;
initial_state = [0.009; 0];
load(lqi_data_file);

fprintf('\n===== RUNNING LQI =====\n');
[~, lqi_model] = fileparts(lqi_model_file);
load_system(lqi_model_file);
apply_solver(lqi_model, solver_settings);
print_solver(lqi_model);

out_lqi = sim(lqi_model, 'ReturnWorkspaceOutputs', 'on');
lqi_metrics = calculate_common_metrics( ...
    out_lqi, params.x0, params.i0, ...
    current_min_common, current_max_common, 'LQI');

close_system(lqi_model, 0);

%% 5. Print detailed results
print_metrics(pid_metrics);
print_metrics(lqi_metrics);

%% 6. Common comparison table
Controller = ["PID"; "LQI"];
RiseTime_s = [pid_metrics.rise_time; lqi_metrics.rise_time];
SettlingTime_s = [pid_metrics.settling_time; lqi_metrics.settling_time];
Overshoot_pct = [pid_metrics.overshoot; lqi_metrics.overshoot];
SteadyError_mm = 1000*[pid_metrics.e_ss_abs; lqi_metrics.e_ss_abs];
RMSE_mm = 1000*[pid_metrics.RMSE; lqi_metrics.RMSE];
MAE_mm = 1000*[pid_metrics.MAE; lqi_metrics.MAE];
IAE_m_s = [pid_metrics.IAE; lqi_metrics.IAE];
ISE_m2_s = [pid_metrics.ISE; lqi_metrics.ISE];
ITAE_m_s2 = [pid_metrics.ITAE; lqi_metrics.ITAE];
MaxPosition_mm = 1000*[pid_metrics.x_max; lqi_metrics.x_max];
MinPosition_mm = 1000*[pid_metrics.x_min; lqi_metrics.x_min];
MaxCurrent_A = [pid_metrics.i_max; lqi_metrics.i_max];
MinCurrent_A = [pid_metrics.i_min; lqi_metrics.i_min];
RMSDeltaCurrent_A = [pid_metrics.rms_delta_i; lqi_metrics.rms_delta_i];
ControlEnergy_A2s = [pid_metrics.control_energy; lqi_metrics.control_energy];
AbsoluteEffort_As = [pid_metrics.absolute_effort; lqi_metrics.absolute_effort];
SaturationDuration_s = [pid_metrics.saturation_duration; ...
                        lqi_metrics.saturation_duration];

comparison = table(Controller, RiseTime_s, SettlingTime_s, ...
    Overshoot_pct, SteadyError_mm, RMSE_mm, MAE_mm, ...
    IAE_m_s, ISE_m2_s, ITAE_m_s2, ...
    MaxPosition_mm, MinPosition_mm, ...
    MaxCurrent_A, MinCurrent_A, RMSDeltaCurrent_A, ...
    ControlEnergy_A2s, AbsoluteEffort_As, SaturationDuration_s);

fprintf('\n=================================================\n');
fprintf('PID AND LQI - STANDARDIZED SOLVER COMPARISON\n');
fprintf('=================================================\n');
disp(comparison);

%% 7. Compare with previously recorded values
previous = table( ...
    ["PID"; "LQI"], ...
    [0.010724; 0.0763820009], ...
    [0.731806; 0.525424901], ...
    [9.85; 16.2349736], ...
    [1.0; 0.539288368], ...
    [0.087763; 0.312904473], ...
    'VariableNames', {'Controller','RiseTime_s','SettlingTime_s', ...
                      'Overshoot_pct','MaxCurrent_A','MinCurrent_A'});

change_summary = table();
change_summary.Controller = Controller;
change_summary.DeltaRiseTime_s = ...
    RiseTime_s - previous.RiseTime_s;
change_summary.DeltaSettlingTime_s = ...
    SettlingTime_s - previous.SettlingTime_s;
change_summary.DeltaOvershoot_pct_point = ...
    Overshoot_pct - previous.Overshoot_pct;
change_summary.DeltaMaxCurrent_A = ...
    MaxCurrent_A - previous.MaxCurrent_A;
change_summary.DeltaMinCurrent_A = ...
    MinCurrent_A - previous.MinCurrent_A;

fprintf('\nCHANGE FROM PREVIOUSLY RECORDED RESULTS\n');
disp(change_summary);

%% 8. Save output files
results_file = fullfile(experiments_folder, ...
    'pid_lqi_nominal_standardized_results.mat');
csv_file = fullfile(experiments_folder, ...
    'pid_lqi_nominal_standardized_comparison.csv');

save(results_file, 'pid_metrics', 'lqi_metrics', ...
     'comparison', 'change_summary', 'solver_settings', ...
     'out_pid', 'out_lqi');
writetable(comparison, csv_file);

fprintf('\nSaved MAT results to:\n%s\n', results_file);
fprintf('Saved CSV comparison to:\n%s\n', csv_file);

%% Local functions
function apply_solver(model, cfg)
    set_param(model, ...
        'StartTime', cfg.StartTime, ...
        'StopTime', cfg.StopTime, ...
        'SolverType', cfg.SolverType, ...
        'Solver', cfg.Solver, ...
        'MaxStep', cfg.MaxStep, ...
        'MinStep', cfg.MinStep, ...
        'InitialStep', cfg.InitialStep, ...
        'RelTol', cfg.RelTol, ...
        'AbsTol', cfg.AbsTol);
end

function print_solver(model)
    fprintf('Model:   %s\n', model);
    fprintf('Solver:  %s\n', get_param(model, 'Solver'));
    fprintf('Stop:    %s\n', get_param(model, 'StopTime'));
    fprintf('MaxStep: %s\n', get_param(model, 'MaxStep'));
    fprintf('RelTol:  %s\n', get_param(model, 'RelTol'));
    fprintf('AbsTol:  %s\n', get_param(model, 'AbsTol'));
end

function metrics = calculate_common_metrics( ...
        sim_out, x_ref, i0, current_min, current_max, controller_name)

    required = {'x_out','i_out'};
    available = sim_out.who;
    for n = 1:numel(required)
        if ~any(strcmp(available, required{n}))
            error('%s output is missing required signal %s.', ...
                  controller_name, required{n});
        end
    end

    x_ts = sim_out.get('x_out');
    i_ts = sim_out.get('i_out');

    if ~isa(x_ts, 'timeseries') || ~isa(i_ts, 'timeseries')
        error('%s x_out and i_out must be Timeseries.', controller_name);
    end

    t = x_ts.Time(:);
    x = x_ts.Data(:);
    i = interp1(i_ts.Time(:), i_ts.Data(:), ...
                t, 'linear', 'extrap');

    e = x - x_ref;
    T = t(end) - t(1);
    x_initial = x(1);

    info = stepinfo(x, t, x_ref, x_initial, ...
                    'SettlingTimeThreshold', 0.02);

    steady_mask = t >= t(1) + 0.90*T;

    upper_sat = i >= current_max - 1e-4;
    lower_sat = i <= current_min + 1e-4;

    delta_i = i - i0;

    metrics = struct();
    metrics.controller = controller_name;
    metrics.rise_time = info.RiseTime;
    metrics.settling_time = info.SettlingTime;
    metrics.overshoot = info.Overshoot;
    metrics.x_ss = mean(x(steady_mask));
    metrics.e_ss_abs = mean(abs(e(steady_mask)));
    metrics.x_max = max(x);
    metrics.x_min = min(x);
    metrics.i_ss = mean(i(steady_mask));
    metrics.i_max = max(i);
    metrics.i_min = min(i);
    metrics.upper_sat_duration = trapz(t, double(upper_sat));
    metrics.lower_sat_duration = trapz(t, double(lower_sat));
    metrics.saturation_duration = ...
        metrics.upper_sat_duration + metrics.lower_sat_duration;
    metrics.rms_delta_i = sqrt(trapz(t, delta_i.^2)/T);
    metrics.control_energy = trapz(t, delta_i.^2);
    metrics.absolute_effort = trapz(t, abs(delta_i));
    metrics.RMSE = sqrt(trapz(t, e.^2)/T);
    metrics.MAE = trapz(t, abs(e))/T;
    metrics.IAE = trapz(t, abs(e));
    metrics.ISE = trapz(t, e.^2);
    metrics.ITAE = trapz(t, t.*abs(e));
    metrics.t = t;
    metrics.x = x;
    metrics.i = i;
    metrics.e = e;
end

function print_metrics(m)
    fprintf('\n=================================================\n');
    fprintf('%s - STANDARDIZED NOMINAL NONLINEAR RESULTS\n', m.controller);
    fprintf('=================================================\n');
    fprintf('Rise time:              %.9g s\n', m.rise_time);
    fprintf('Settling time:          %.9g s\n', m.settling_time);
    fprintf('Overshoot:              %.9g %%\n', m.overshoot);
    fprintf('Steady-state position:  %.9f mm\n', 1000*m.x_ss);
    fprintf('Absolute steady error:  %.9e mm\n', 1000*m.e_ss_abs);
    fprintf('Maximum position:       %.9f mm\n', 1000*m.x_max);
    fprintf('Minimum position:       %.9f mm\n', 1000*m.x_min);
    fprintf('Steady-state current:   %.9f A\n', m.i_ss);
    fprintf('Maximum current:        %.9f A\n', m.i_max);
    fprintf('Minimum current:        %.9f A\n', m.i_min);
    fprintf('Saturation duration:    %.9g s\n', m.saturation_duration);
    fprintf('RMS delta-current:      %.9g A\n', m.rms_delta_i);
    fprintf('Control energy:         %.9e A^2*s\n', m.control_energy);
    fprintf('Absolute effort:        %.9e A*s\n', m.absolute_effort);
    fprintf('RMSE:                   %.9e mm\n', 1000*m.RMSE);
    fprintf('MAE:                    %.9e mm\n', 1000*m.MAE);
    fprintf('IAE:                    %.9e m*s\n', m.IAE);
    fprintf('ISE:                    %.9e m^2*s\n', m.ISE);
    fprintf('ITAE:                   %.9e m*s^2\n', m.ITAE);
end
