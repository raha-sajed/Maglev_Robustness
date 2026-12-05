%% setup_smc_simulation.m
% Load frozen cascaded SMC+PI and nominal 3rd-order Quanser Maglev plant.
smc_folder = fileparts(mfilename('fullpath'));
project_root = fileparts(fileparts(smc_folder));
run(fullfile(project_root, 'Model', 'init_params.m'));
load(fullfile(smc_folder, 'smc_final.mat'));

assert(all(isfinite([lambda, eta, phi, kpe, kie, Kbi])), ...
    'Invalid cascaded SMC+PI parameters.');
fprintf('Frozen cascaded SMC+PI loaded; ready for Simulink or nonlinear validation.\n');