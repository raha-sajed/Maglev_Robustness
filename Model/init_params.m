% init_params.m: Physical parameters of the magnetic levitation system
%
% Reference: Based on a typical laboratory Maglev setup (e.g., GML1001)
% These values are used for simulation and controller design.
%
% Defines all Maglev parameters as individual workspace variables
% so that Simulink blocks can reference them directly by name.

clear; clc;

% --- Physical Parameters ---
m = 0.1;                % kg
g = 9.81;               % m/s^2
k = 6.146e-4;           % N*m^2/A^2

% --- Nominal Operating Point ---
x0 = 0.008;             % m
i0 = sqrt(m * g * x0^2 / k);   % A

% --- PID Gains (Method 1: pidtune) ---
Kp = -178.9900;
Ki = -2356.4477;
Kd = -3.3989;

% --- Simulation Settings ---
x_ref = 0.008;          % reference position (m)
x_init = 0.009;         % initial position (m)
i_max = 2;              % saturation upper limit (A)
i_min = 0;              % saturation lower limit (A)
t_end = 2;              % simulation stop time (s)

% --- Also keep params struct for backward compatibility with scripts ---
params.m = m;
params.g = g;
params.k = k;
params.x0 = x0;
params.i0 = i0;

fprintf('All parameters loaded into workspace.\n');