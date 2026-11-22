function out = run_pid_nominal()
%RUN_PID_NOMINAL Run frozen cascaded PID+PI with standardized solver settings (R2022a).
pid_folder = fileparts(mfilename('fullpath'));
project_root = fileparts(fileparts(pid_folder));
robustness_folder = fullfile(project_root, 'Experiments', 'Robustness');
if isfolder(robustness_folder)
    addpath(pid_folder, robustness_folder);
else
    addpath(pid_folder);
end

% Run setup in the base workspace for compatibility with the original model.
setup_file = fullfile(pid_folder, 'setup_pid_simulation.m');
quoted_file = strrep(setup_file, '''', '''''');
evalin('base', ['run(''' quoted_file ''');']);

params      = evalin('base', 'params');
Kp          = evalin('base', 'Kp');
Ki          = evalin('base', 'Ki');
Kd          = evalin('base', 'Kd');
N_pid       = evalin('base', 'N_pid');
Kb          = evalin('base', 'Kb');
kpe         = evalin('base', 'kpe');
kie         = evalin('base', 'kie');
Kbi         = evalin('base', 'Kbi');
current_min = evalin('base', 'current_min');
current_max = evalin('base', 'current_max');
voltage_min = evalin('base', 'voltage_min');
voltage_max = evalin('base', 'voltage_max');
x_pos_init  = evalin('base', 'x_pos_init');
v_init      = evalin('base', 'v_init');
i_init      = evalin('base', 'i_init');

% Standardized ODE45 solver settings matching Simulink specification
opts = odeset('MaxStep', 1e-3, 'RelTol', 1e-8, 'AbsTol', 1e-10);
X0 = [x_pos_init; v_init; i_init; 0; 0; 0]; % [x, v, i, x_df, int_pid, int_pi]

ode_fun = @(t, st) cascaded_pid_ode(st, params, ...
    Kp, Ki, Kd, N_pid, Kb, kpe, kie, Kbi, ...
    current_min, current_max, voltage_min, voltage_max);

[t, X] = ode45(ode_fun, [0, 2], X0, opts);

% Reconstruct algebraic control signals along trajectory
n_steps = numel(t);
ir_vec  = zeros(n_steps, 1);
vol_vec = zeros(n_steps, 1);
e_vec   = zeros(n_steps, 1);

for k = 1:n_steps
    [~, ir_vec(k), vol_vec(k), e_vec(k)] = cascaded_pid_ode(X(k, :)', params, ...
        Kp, Ki, Kd, N_pid, Kb, kpe, kie, Kbi, ...
        current_min, current_max, voltage_min, voltage_max);
end

% Package outputs identically to Simulink.SimulationOutput format
out = struct();
out.x_out     = timeseries(X(:, 1), t);
out.v_out     = timeseries(X(:, 2), t);
out.i_out     = timeseries(X(:, 3), t);
out.ir_out    = timeseries(ir_vec, t);
out.v_vol_out = timeseries(vol_vec, t);
out.e_out     = timeseries(e_vec, t);

assert(abs(out.x_out.Time(end) - 2) <= 1e-8, ...
    'Simulation did not reach the requested final time.');
assignin('base', 'out', out);

figure('Name', 'Frozen Cascaded PID+PI Nominal Validation');
subplot(3,1,1);
plot(out.x_out.Time, 1e3*squeeze(out.x_out.Data), 'b-', 'LineWidth', 1.5); hold on;
yline(1e3*params.x0, '--r', 'Reference (6 mm)', 'LineWidth', 1.2);
grid on; ylabel('Gap (mm)');
title('Cascaded PID + PI Response (Quanser MAGLEV)');

subplot(3,1,2);
plot(out.ir_out.Time, squeeze(out.ir_out.Data), '--r', 'LineWidth', 1.2, 'DisplayName', 'I_{ref}'); hold on;
plot(out.i_out.Time, squeeze(out.i_out.Data), 'b-', 'LineWidth', 1.5, 'DisplayName', 'I_{actual}');
grid on; ylabel('Current (A)'); legend('Location', 'best');

subplot(3,1,3);
plot(out.v_vol_out.Time, squeeze(out.v_vol_out.Data), 'm-', 'LineWidth', 1.5); hold on;
yline(voltage_max, '--r'); yline(voltage_min, '--k');
grid on; ylabel('Coil Voltage (V)');
xlabel('Time (s)');
end

function [dX, ir_sat, v_sat, e_pos] = cascaded_pid_ode(st, params, ...
    Kp, Ki, Kd, N_pid, Kb, kpe, kie, Kbi, ...
    current_min, current_max, voltage_min, voltage_max)

x       = st(1);
v       = st(2);
i_coil  = st(3);
x_df    = st(4);
int_pid = st(5);
int_pi  = st(6);

% 1. Outer-Loop Position PIDF Controller
e_pos = params.x0 - x;
d_df  = N_pid * (e_pos - x_df);
u_p   = Kp * e_pos;
u_d   = Kd * d_df;

ir_unsat = params.i0 + u_p + int_pid + u_d;
ir_sat   = min(max(ir_unsat, current_min), current_max);
d_int_pid = Ki * e_pos + Kb * (ir_sat - ir_unsat);

% 2. Inner-Loop Current PI Controller
e_cur   = ir_sat - i_coil;
v_unsat = params.v0 + kpe * e_cur + int_pi;
v_sat   = min(max(v_unsat, voltage_min), voltage_max);
d_int_pi = kie * e_cur + Kbi * (v_sat - v_unsat);

% 3. Nonlinear Electromechanical Plant (with variable inductance L(x))
pos   = max(x, 1e-5);
L_eff = params.L + params.k / pos;
dx    = v;
dv    = params.g - (params.k / (2 * params.m)) * (i_coil^2 / pos^2);
di    = (-(params.R + params.Rs) * i_coil + ...
         (params.k / params.L) * (v / pos^2) * i_coil + v_sat) / L_eff;

dX = [dx; dv; di; d_df; d_int_pid; d_int_pi];
end