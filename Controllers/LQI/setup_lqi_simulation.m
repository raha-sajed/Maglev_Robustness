%% setup_lqi_simulation.m
% Load frozen cascaded LQI+PI and nominal 3rd-order Quanser Maglev plant.
lqi_folder = fileparts(mfilename('fullpath'));
project_root = fileparts(fileparts(lqi_folder));
run(fullfile(project_root, 'Model', 'init_params.m'));
load(fullfile(lqi_folder, 'lqi_final.mat'));

Kb_lqi = 50.0; % Outer-loop back-calculation anti-windup gain

assert(all(isfinite([K1, K2, K3, Kb_lqi, kpe, kie, Kbi])), ...
    'Invalid cascaded LQI+PI parameters.');
fprintf('Frozen cascaded LQI+PI loaded; ready for Simulink or nonlinear validation.\n');