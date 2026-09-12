% init_params.m: Physical parameters of the magnetic levitation system
%
% Reference: Based on a typical laboratory Maglev setup (e.g., GML1001)
% These values are used for simulation and controller design.

% Clear workspace
clear; clc;

% --- Physical Parameters ---
params.m = 0.1;        % Mass of the levitated ball (kg)
params.g = 9.81;       % Gravitational acceleration (m/s^2)
params.k = 6.146e-4;   % Electromagnetic force constant (N*m^2/A^2)

% --- Nominal Operating Point ---
% Desired air gap (equilibrium position)
x0 = 0.008;            % 8 mm
i0 = sqrt(params.m * params.g * x0^2 / params.k);  % Equilibrium current (A)

% Store in params structure for convenience
params.x0 = x0;
params.i0 = i0;

% Display values
fprintf('System Parameters:\n');
fprintf('  m  = %.4f kg\n', params.m);
fprintf('  g  = %.2f m/s^2\n', params.g);
fprintf('  k  = %.4e N*m^2/A^2\n', params.k);
fprintf('  x0 = %.4f m (%.1f mm)\n', x0, x0*1000);
fprintf('  i0 = %.4f A\n', i0);