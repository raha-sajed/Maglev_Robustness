%% Load frozen PID and nominal plant; do not run simulation or redesign gains.
pid_folder = fileparts(mfilename('fullpath'));
project_root = fileparts(fileparts(pid_folder));
run(fullfile(project_root, 'Model', 'init_params.m'));
load(fullfile(pid_folder, 'pid_final.mat'));
assert(all(isfinite([Kp Ki Kd N_pid Kb])), 'Invalid PID parameters.');
fprintf('Frozen PID loaded; use run_pid_nominal to simulate.\n');
