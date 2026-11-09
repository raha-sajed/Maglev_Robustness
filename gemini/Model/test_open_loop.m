% test_open_loop.m: Open-loop simulation of Maglev system (showing instability)
%
% This script demonstrates the inherent instability of the Maglev system
% when a constant current is applied.

clear; clc; close all;

% --- Load system parameters ---
run('init_params.m');

% --- Simulation settings ---
i_const = params.i0;         % Constant current at equilibrium value (A)
tspan = [0, 3];              % Simulation time (seconds)

% --- Initial conditions (slightly perturbed from equilibrium) ---
x_init = 0.009;              % Initial position = 9 mm (1 mm off from x0 = 8 mm)
xdot_init = 0;               % Initial velocity
X0 = [x_init; xdot_init];

% --- Simulate nonlinear system using ode45 ---
ode_fun = @(t, x) maglev_ode(t, x, i_const, params);
[t, X] = ode45(ode_fun, tspan, X0);

% --- Extract states ---
x_pos = X(:, 1) * 1000;      % Position in mm
x_vel = X(:, 2);             % Velocity (m/s)

% --- Plot results ---
figure('Name', 'Open-Loop Maglev Response', 'NumberTitle', 'off');

subplot(2, 1, 1);
plot(t, x_pos, 'b-', 'LineWidth', 1.8, 'DisplayName', 'Ball Position x(t)');
hold on;
yline(params.x0 * 1000, 'r--', 'LineWidth', 1.5, 'DisplayName', 'Equilibrium x_0 = 8 mm');
xlabel('Time (s)');
ylabel('Position x (mm)');
title('Open-Loop Position Response: Ball Falls Due to Instability');
legend('Location', 'northwest');
grid on;

subplot(2, 1, 2);
plot(t, x_vel, 'r-', 'LineWidth', 1.8, 'DisplayName', 'Ball Velocity dx/dt');
xlabel('Time (s)');
ylabel('Velocity (m/s)');
title('Open-Loop Velocity Response: Free-Fall Behavior');
legend('Location', 'northwest');
grid on;

% --- Display final state ---
fprintf('\n--- Open-Loop Simulation Results ---\n');
fprintf('Initial position:     %.4f m  (%.1f mm)\n', x_init, x_init*1000);
fprintf('Equilibrium position: %.4f m  (%.1f mm)\n', params.x0, params.x0*1000);
fprintf('Final position:       %.4f m  (%.1f mm)\n', x_pos(end)/1000, x_pos(end));
fprintf('Final velocity:       %.4f m/s\n', x_vel(end));
fprintf('\nConclusion: The ball falls away from equilibrium => system is OPEN-LOOP UNSTABLE.\n');