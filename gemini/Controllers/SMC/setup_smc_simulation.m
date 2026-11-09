%% setup_smc_simulation.m

clear;
clc;

this_file = mfilename('fullpath');
smc_folder = fileparts(this_file);
controllers_folder = fileparts(smc_folder);
project_root = fileparts(controllers_folder);

init_file = fullfile(project_root, 'Model', 'init_params.m');
smc_file = fullfile(smc_folder, 'smc_final.mat');

run(init_file);
load(smc_file);

initial_state = [p.x_init; p.v_init];
x_reference = p.x_ref;

fprintf('\n===== SMC Simulink Setup =====\n');
fprintf('Initial position: %.6f mm\n', initial_state(1)*1000);
fprintf('Initial velocity: %.6f m/s\n', initial_state(2));
fprintf('Reference:        %.6f mm\n', x_reference*1000);
fprintf('lambda:           %.6f\n', smc.lambda);
fprintf('eta:              %.6f\n', smc.eta);
fprintf('phi:              %.6e\n', smc.phi);