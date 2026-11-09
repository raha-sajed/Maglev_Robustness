%% init_params.m
% Nominal physical parameters and simulation conditions
% for the nonlinear Maglev system.
%
% This file contains plant and simulation parameters only.
% Controller gains are loaded separately.

%% Physical parameters
m = 0.1;              % Ball mass [kg]
g = 9.81;             % Gravitational acceleration [m/s^2]
k = 6.146e-4;         % Electromagnetic constant [N.m^2/A^2]

%% Nominal operating point
x0 = 0.008;           % Equilibrium air gap [m]

i0 = sqrt(m * g * x0^2 / k);  % Equilibrium current [A]

%% Parameter structure
params = struct();

params.m = m;
params.g = g;
params.k = k;
params.x0 = x0;
params.i0 = i0;

%% Reference and initial conditions
x_reference = x0;     % Reference position [m]

x_pos_init = 0.009;   % Initial position [m]
v_init = 0;           % Initial velocity [m/s]

initial_state = [x_pos_init; v_init];

%% Actuator limits
current_min = 0;      % Minimum physical current [A]
current_max = 1;      % Maximum physical current [A]

%% Simulation settings
t_end = 2;            % Simulation duration [s]

fprintf('All nominal plant parameters loaded.\n');
fprintf('Equilibrium position: %.3f mm\n', x0*1000);
fprintf('Equilibrium current:  %.6f A\n', i0);