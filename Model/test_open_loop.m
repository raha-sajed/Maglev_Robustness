% test_open_loop.m: Open-loop simulation of the Quanser Maglev system
% Demonstrates inherent open-loop instability around the equilibrium point.

clear; clc; close all;

% --- Load system parameters ---
run('init_params.m');

% --- Simulation settings ---
v_const = params.v0;         % Constant equilibrium voltage V0 (V)
tspan = [0, 0.5];            % Simulation time (seconds)

% --- Initial conditions (slightly perturbed from equilibrium) ---
x_init    = 0.007;           % Initial position = 7 mm (1 mm off from x0 = 6 mm)
xdot_init = 0;               % Initial velocity = 0 m/s
i_init    = params.i0;       % Initial current = I0
X0 = [x_init; xdot_init; i_init];

% --- Simulate nonlinear system using ode45 ---
ode_fun = @(t, x) maglev_ode(t, x, v_const, params, true);
[t, X] = ode45(ode_fun, tspan, X0);

% --- Extract states ---
x_pos = X(:, 1) * 1000;      % Position in mm
x_vel = X(:, 2);             % Velocity (m/s)
i_cur = X(:, 3);             % Coil current (A)

% --- Plot results ---
figure('Name', 'Open-Loop Maglev Response', 'NumberTitle', 'off');

subplot(3, 1, 1);
plot(t, x_pos, 'b-', 'LineWidth', 1.8, 'DisplayName', 'Ball Position x(t)');
hold on;
yline(params.x0 * 1000, 'r--', 'LineWidth', 1.5, 'DisplayName', 'Equilibrium x_0 = 6 mm');
xlabel('Time (s)');
ylabel('Position x (mm)');
title('Open-Loop Position Response: Ball Falls Due to Instability');
legend('Location', 'northwest');
grid on;

subplot(3, 1, 2);
plot(t, x_vel, 'r-', 'LineWidth', 1.8, 'DisplayName', 'Ball Velocity dx/dt');
xlabel('Time (s)');
ylabel('Velocity (m/s)');
title('Open-Loop Velocity Response: Free-Fall Behavior');
legend('Location', 'northwest');
grid on;

subplot(3, 1, 3);
plot(t, i_cur, 'm-', 'LineWidth', 1.8, 'DisplayName', 'Coil Current I(t)');
hold on;
yline(params.i0, 'k--', 'LineWidth', 1.2, 'DisplayName', 'Equilibrium I_0');
xlabel('Time (s)');
ylabel('Current I (A)');
title('Open-Loop Coil Current Response');
legend('Location', 'southwest');
grid on;

% --- Display final state ---
fprintf('\n--- Open-Loop Simulation Results ---\n');
fprintf('Initial position:     %.4f m  (%.1f mm)\n', x_init, x_init * 1000);
fprintf('Equilibrium position: %.4f m  (%.1f mm)\n', params.x0, params.x0 * 1000);
fprintf('Final position:       %.4f m  (%.1f mm)\n', x_pos(end) / 1000, x_pos(end));
fprintf('Final velocity:       %.4f m/s\n', x_vel(end));
fprintf('Final current:        %.4f A\n', i_cur(end));
fprintf('\nConclusion: The ball falls away from equilibrium => system is OPEN-LOOP UNSTABLE.\n');