%% configure_all_solvers.m

clear;
clc;

project_root = pwd;

model_files = {
    fullfile(project_root, ...
        'Controllers', 'PID', ...
        'pid_simulink_nonlinear.slx')

    fullfile(project_root, ...
        'Controllers', 'LQI', ...
        'lqi_simulink_nonlinear.slx')

    fullfile(project_root, ...
        'Controllers', 'SMC', ...
        'SMC_simulink_nonlinear.slx')
};

for n = 1:numel(model_files)

    model_file = model_files{n};

    if ~isfile(model_file)
        warning('Model not found: %s', model_file);
        continue;
    end

    [~, model_name] = fileparts(model_file);

    load_system(model_file);

    set_param(model_name, ...
        'StartTime', '0', ...
        'StopTime', '2', ...
        'SolverType', 'Variable-step', ...
        'Solver', 'ode45', ...
        'MaxStep', '1e-3', ...
        'MinStep', 'auto', ...
        'InitialStep', 'auto', ...
        'RelTol', '1e-8', ...
        'AbsTol', '1e-10');

    save_system(model_name, model_file);
    close_system(model_name);

    fprintf('Solver configured: %s\n', model_file);
end

fprintf('\nAll available models were configured.\n');