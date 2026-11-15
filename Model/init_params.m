%% init_params.m
% Nominal physical parameters and simulation conditions
% for the Quanser Magnetic Levitation (MAGLEV) system.

%% Physical parameters (Quanser MAGLEV Specifications)
m  = 0.068;           % Steel ball mass [kg]
rb = 0.0127;          % Steel ball radius (1.27 cm) [m]
Tb = 0.014;           % Total ball travel distance (1.4 cm = 14 mm) [m]
g  = 9.81;            % Gravitational acceleration [m/s^2]

k  = 6.53e-5;         % Electromagnet force constant [N.m^2/A^2]
L  = 0.4125;          % Coil inductance (412.5 mH) [H]
R  = 10;              % Coil resistance [Ohm]
Rs = 1;               % Current sense resistance [Ohm]
Nc = 2450;            % Number of turns in the coil wire
lc = 0.0825;          % Coil length (8.25 cm) [m]
rc = 0.008;           % Coil steel core radius (0.8 cm) [m]
Kb_sens = 2.8e-3;     % Ball position sensor sensitivity (0.28 cm/V) [m/V]

%% Nominal operating point
x0 = 0.006;                          % Equilibrium air gap (6 mm) [m]
i0 = x0 * sqrt(2 * m * g / k);       % Equilibrium coil current [A]
v0 = (R + Rs) * i0;                  % Equilibrium coil voltage [V]

% Subsystem gains and constants
Kb = x0 / i0;                        % Mechanical gain [m/A]
wb = sqrt(2 * g / x0);               % Mechanical natural frequency [rad/s]
Ke = 1 / (R + Rs);                   % Electrical DC gain [A/V]
tau_e = L / (R + Rs);                % Electrical time constant [s]

%% Parameter structure
params = struct();
params.m  = m;
params.rb = rb;
params.Tb = Tb;
params.g  = g;
params.k  = k;
params.L  = L;
params.R  = R;
params.Rs = Rs;
params.x0 = x0;
params.i0 = i0;
params.v0 = v0;
params.Kb = Kb;
params.wb = wb;
params.Ke = Ke;
params.tau_e = tau_e;


%% Reference and initial conditions
x_reference = x0;     % Reference position [m]

x_pos_init = 0.007;   % Initial position [m]
v_init     = 0;       % Initial velocity [m/s]
i_init     = i0;      % Initial coil current [A]

initial_state_2nd = [x_pos_init; v_init];
initial_state_3rd = [x_pos_init; v_init; i_init];

%% Actuator limits
current_min = 0;      % Minimum physical current [A]
current_max = 3;      % Maximum physical current [A]
voltage_min = -24;    % Minimum amplifier voltage [V]
voltage_max = 24;     % Maximum amplifier voltage [V]

params.current_min = current_min;
params.current_max = current_max;
params.voltage_min = voltage_min;
params.voltage_max = voltage_max;

%% Simulation settings
t_end = 2;            % Simulation duration [s]

fprintf('All nominal plant parameters loaded.\n');
fprintf('Equilibrium position: %.3f mm\n', x0 * 1000);
fprintf('Equilibrium current:  %.4f A\n', i0);
fprintf('Equilibrium voltage:  %.4f V\n', v0);