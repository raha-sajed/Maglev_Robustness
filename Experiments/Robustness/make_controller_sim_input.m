function [simIn, model_name] = make_controller_sim_input( ...
    controller, scenario, project_root, robustness_folder, cfg)
%MAKE_CONTROLLER_SIM_INPUT Prepare one reproducible simulation.

controller = upper(string(controller));

model_map = struct( ...
    'PID', "pid_robustness", ...
    'LQI', "lqi_robustness", ...
    'SMC', "smc_robustness", ...
    'AFSMC', "afsmc_robustness");

model_name = char(model_map.(char(controller)));
model_file = fullfile(robustness_folder, [model_name, '.slx']);

load_system(model_file);

% Minimal nominal parameter structure required by the frozen controllers.
% Actual uncertain parameters are supplied only to the robust plant through
% plant_cfg; the controller must continue using these nominal values.
params = struct();
params.m = cfg.nominal.m;
params.g = cfg.nominal.g;
params.k = cfg.nominal.k;
params.x0 = cfg.nominal.x0;
params.i0 = cfg.nominal.i0;
params.current_min = cfg.test.current_min;
params.current_max = cfg.test.current_max;

initial_state = [cfg.test.x_initial; cfg.test.v_initial];
x_reference = cfg.test.x_reference;
plant_cfg = scenario_to_plant_cfg(scenario, cfg);
plant_cfg = plant_cfg(:);
current_min = cfg.test.current_min;
current_max = cfg.test.current_max;

simIn = Simulink.SimulationInput(model_name);
simIn = simIn.setVariable('params', params);
simIn = simIn.setVariable('initial_state', initial_state);
simIn = simIn.setVariable('x_reference', x_reference);
simIn = simIn.setVariable('plant_cfg', plant_cfg);
simIn = simIn.setVariable('current_min', current_min);
simIn = simIn.setVariable('current_max', current_max);

switch controller
    case "PID"
        parameter_file = fullfile( ...
            project_root, 'Controllers', 'PID', 'pid_final.mat');
        D = load(parameter_file);
        names = { ...
            'Kp','Ki','Kd','N_pid','Kb', ...
            'delta_i_min','delta_i_max','Tf_final'};
        simIn = set_available_variables(simIn, D, names);

    case "LQI"
        parameter_file = fullfile( ...
            project_root, 'Controllers', 'LQR', 'lqi_final.mat');
        D = load(parameter_file);
        names = {'K_aug','K1','K2','K3','Q','R'};
        simIn = set_available_variables(simIn, D, names);
        simIn = simIn.setVariable('z_initial', 0);

    case "SMC"
        parameter_file = fullfile( ...
            project_root, 'Controllers', 'SMC', 'smc_final.mat');
        D = load(parameter_file);
        names = {'p','smc','smc_final','lambda','eta','phi'};
        simIn = set_available_variables(simIn, D, names);

    case "AFSMC"
        parameter_file = fullfile( ...
            project_root, 'Controllers', ...
            'Adaptive_Fuzzy_SMC', 'afsmc_final.mat');
        D = load(parameter_file, 'p', 'af', 'afsmc_final');

        theta_initial = D.af.theta_initial;
        afsmc_cfg = [ ...
            D.p.m;
            D.p.g;
            D.p.k;
            D.af.lambda;
            D.af.k_s;
            D.af.phi;
            D.af.gamma;
            D.af.e_scale;
            D.af.s_scale;
            D.af.centers(:);
            D.af.mf_sigma;
            D.af.theta_min;
            D.af.theta_max];

        assert(numel(afsmc_cfg) == 15, ...
            'AFSMC configuration must contain 15 elements.');

        simIn = simIn.setVariable('p', D.p);
        simIn = simIn.setVariable('af', D.af);
        simIn = simIn.setVariable( ...
            'afsmc_final', D.afsmc_final);
        simIn = simIn.setVariable( ...
            'theta_initial', theta_initial);
        simIn = simIn.setVariable( ...
            'afsmc_cfg', afsmc_cfg);

    otherwise
        error('Unknown controller: %s', controller);
end

simIn = simIn.setModelParameter( ...
    'SolverType', cfg.solver.type, ...
    'Solver', cfg.solver.name, ...
    'StartTime', num2str(cfg.test.start_time), ...
    'StopTime', num2str(cfg.test.stop_time), ...
    'MaxStep', cfg.solver.max_step, ...
    'RelTol', cfg.solver.rel_tol, ...
    'AbsTol', cfg.solver.abs_tol, ...
    'ReturnWorkspaceOutputs', 'on');

end

function simIn = set_available_variables(simIn, data, names)
for index = 1:numel(names)
    name = names{index};
    if isfield(data, name)
        simIn = simIn.setVariable(name, data.(name));
    end
end
end
