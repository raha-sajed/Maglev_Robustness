%% setup_pid_simulation.m
% Load frozen cascaded PID+PI and nominal Quanser Maglev plant.
pid_folder = fileparts(mfilename('fullpath'));
project_root = fileparts(fileparts(pid_folder));
run(fullfile(project_root, 'Model', 'init_params.m'));
load(fullfile(pid_folder, 'pid_final.mat'));
assert(all(isfinite([Kp, Ki, Kd, N_pid, Kb, kpe, kie, Kbi])), ...
    'Invalid cascaded PID+PI parameters.');
fprintf('Frozen cascaded PID+PI loaded; use run_pid_nominal to simulate.\n');