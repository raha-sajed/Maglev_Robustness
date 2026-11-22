function out = run_pid_nominal()
%RUN_PID_NOMINAL Run frozen PID with standardized solver settings (R2022a).
pid_folder = fileparts(mfilename('fullpath'));
project_root = fileparts(fileparts(pid_folder));
robustness_folder = fullfile(project_root, 'Experiments', 'Robustness');
addpath(pid_folder, robustness_folder);
% Run setup in the base workspace for compatibility with the original model.
setup_file = fullfile(pid_folder, 'setup_pid_simulation.m');
quoted_file = strrep(setup_file, '''', '''''');
evalin('base', ['run(''' quoted_file ''');']);
model_file = fullfile(pid_folder, 'pid_simulink_nonlinear.slx');
load_system(model_file);
model_name = 'pid_simulink_nonlinear';
cleanup = onCleanup(@() close_system(model_name, 0));
simIn = Simulink.SimulationInput(model_name);
simIn = simIn.setModelParameter('SolverType', 'Variable-step', ...
    'Solver', 'ode45', 'StartTime', '0', 'StopTime', '2', ...
    'MaxStep', '1e-3', 'RelTol', '1e-8', 'AbsTol', '1e-10', ...
    'ReturnWorkspaceOutputs', 'on');
out = sim(simIn);
assert(abs(out.x_out.Time(end)-2) <= 1e-8, ...
    'Simulation did not reach the requested final time.');
assignin('base', 'out', out);
figure('Name', 'Frozen PID nominal validation');
subplot(2,1,1);
plot(out.x_out.Time, 1e3*squeeze(out.x_out.Data));
yline(8, '--'); grid on; ylabel('Gap (mm)');
subplot(2,1,2);
plot(out.i_out.Time, squeeze(out.i_out.Data));
grid on; ylabel('Current (A)'); xlabel('Time (s)');
end
