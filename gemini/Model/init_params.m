%% init_params.m
% Nominal physical parameters and simulation conditions
% for the nonlinear Maglev system.
%
% This file contains plant and simulation parameters only.
% Controller gains are loaded separately.

%% Physical parameters
% Eroglu & Ablay (2016), DOI 10.1177/0959651816656749, Table 1.
% Paper Eq. (4): F=(k_paper/2)*(i/x)^2; this code uses F=k*(i/x)^2.
% Therefore k=6.53e-5/2=3.265e-5. Reference/initial gap stay unchanged.
m = 0.068;              % Ball mass [kg]
g = 9.81;             % Gravitational acceleration [m/s^2]
k = 3.265e-5;         % Electromagnetic constant [N.m^2/A^2]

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
current_max = 3;      % Coil current limit [A], paper p. 2

%% Simulation settings
t_end = 2;            % Simulation duration [s]

fprintf('All nominal plant parameters loaded.\n');
fprintf('Equilibrium position: %.3f mm\n', x0*1000);
fprintf('Equilibrium current:  %.6f A\n', i0);