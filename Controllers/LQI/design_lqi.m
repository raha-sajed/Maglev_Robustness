%% design_lqi.m
% Final Cascaded LQI (Outer Position Loop) + PI (Inner Current Loop)
% Design and nominal linear validation for the 3rd-order Quanser Maglev model.
%
% Outer-loop perturbation model (assuming fast inner current tracking):
%   delta_x_dot = A_mech * delta_x + B_mech * delta_i
%
% Augmented state:
%   x_aug = [delta_x1; delta_x2; z]
%   delta_x1 = x - x0
%   delta_x2 = velocity
%   z_dot    = x - x_ref
%
% Control law:
%   delta_i = -K_aug * x_aug
%   I_ref   = sat(I0 + delta_i, current_min, current_max)

clear;
clc;
close all;

%% 1. Resolve project paths and load nominal Quanser parameters
this_file = mfilename('fullpath');
lqi_folder = fileparts(this_file);
controllers_folder = fileparts(lqi_folder);
project_root = fileparts(controllers_folder);
model_folder = fullfile(project_root, 'Model');
init_file = fullfile(model_folder, 'init_params.m');

if ~isfile(init_file)
    error('init_params.m not found at:\n%s', init_file);
end

run(init_file);

current_min = params.current_min;
current_max = params.current_max;
voltage_min = params.voltage_min;
voltage_max = params.voltage_max;

fprintf('\n===== NOMINAL QUANSER OPERATING POINT =====\n');
fprintf('Equilibrium gap x0:      %.3f mm\n', params.x0 * 1000);
fprintf('Equilibrium current I0:  %.6f A\n', params.i0);
fprintf('Equilibrium voltage V0:  %.6f V\n', params.v0);
fprintf('Current limits:          [%.2f, %.2f] A\n', current_min, current_max);
fprintf('Voltage limits:          [%.2f, %.2f] V\n', voltage_min, voltage_max);

%% 2. Inner Current-Loop PI Controller (Identical to PIDF+PI Baseline)
zeta_e = 0.8;
w_ne   = 350;          % [rad/s]

kpe = (2 * zeta_e * w_ne * params.tau_e - 1) / params.Ke;
kie = (w_ne^2 * params.tau_e) / params.Ke;
Kbi = kie / kpe;

%% 3. Linearized Mechanical Subsystem & Augmented Model for LQI
A_mech = [0, 1;
          2*params.g/params.x0, 0];

B_mech = [0;
         -2*params.g/params.i0];

C_mech = [1, 0];
D_mech = 0;

% Augmented system: x_aug = [delta_x; delta_v; z], z_dot = x - x_ref
A_aug = [A_mech, zeros(2,1);
         C_mech, 0];

B_aug = [B_mech;
         0];

Co_aug = ctrb(A_aug, B_aug);
rank_Co_aug = rank(Co_aug);
fprintf('\nAugmented controllability rank: %d of %d\n', rank_Co_aug, size(A_aug, 1));
if rank_Co_aug ~= size(A_aug, 1)
    error('The augmented mechanical system is not fully controllable.');
end

%% 4. LQI Weighting Matrices & Gain Calculation
% Tuned for fast settling (~0.25-0.30 s) without exceeding actuator limits
Q = diag([1e5, 50, 2e7]);
R = 1;

[K_aug, S, mech_cl_poles] = lqr(A_aug, B_aug, Q, R);
K1 = K_aug(1);
K2 = K_aug(2);
K3 = K_aug(3);

fprintf('\n===== OUTER-LOOP LQI GAINS =====\n');
fprintf('K1 (pos) = %.10f A/m\n', K1);
fprintf('K2 (vel) = %.10f A.s/m\n', K2);
fprintf('K3 (int) = %.10f A/(m.s)\n', K3);

%% 5. Verify Complete 5th-Order Cascaded Closed-Loop Stability
% Full linearized 3rd-order plant: [dx; dv; di]
A_plant3 = [0, 1, 0;
            2*params.g/params.x0, 0, -2*params.g/params.i0;
            0, (params.k * params.i0)/(params.L * params.x0^2), -(params.R + params.Rs)/params.L];
B_plant3 = [0; 0; 1/params.L];

% Complete 5-state closed-loop matrix: [dx; dv; di; z_pos; int_pi]
% where I_ref = I0 - K1*dx - K2*dv - K3*z_pos
% and   V     = V0 + kpe*(I_ref - I0 - di) + int_pi
A_cl_full = [
    A_plant3(1,1), A_plant3(1,2), A_plant3(1,3), 0, 0;
    A_plant3(2,1), A_plant3(2,2), A_plant3(2,3), 0, 0;
    A_plant3(3,1) - B_plant3(3)*kpe*K1, A_plant3(3,2) - B_plant3(3)*kpe*K2, A_plant3(3,3) - B_plant3(3)*kpe, -B_plant3(3)*kpe*K3, B_plant3(3);
    1, 0, 0, 0, 0;
    -kie*K1, -kie*K2, -kie, -kie*K3, 0
];

full_cl_poles = eig(A_cl_full);
stable_full = all(real(full_cl_poles) < 0);

fprintf('\nComplete 5th-order cascaded closed-loop poles:\n');
disp(full_cl_poles);

if ~stable_full
    error('Complete 5th-order cascaded LQI+PI system is linearly unstable.');
else
    fprintf('RESULT: Complete cascaded LQI+PI system is linearly stable.\n');
end

%% 6. Save Final Cascaded LQI Controller
lqi_final = struct();
lqi_final.controller_type = 'Cascaded_LQI_PI';
lqi_final.integral_sign_convention = 'z_dot = x - x_ref';
lqi_final.x0 = params.x0;
lqi_final.i0 = params.i0;
lqi_final.v0 = params.v0;

lqi_final.A_mech = A_mech;
lqi_final.B_mech = B_mech;
lqi_final.A_aug  = A_aug;
lqi_final.B_aug  = B_aug;

lqi_final.Q = Q;
lqi_final.R = R;
lqi_final.K_aug = K_aug;
lqi_final.K1 = K1;
lqi_final.K2 = K2;
lqi_final.K3 = K3;
lqi_final.S  = S;

lqi_final.kpe    = kpe;
lqi_final.kie    = kie;
lqi_final.Kbi    = Kbi;
lqi_final.zeta_e = zeta_e;
lqi_final.w_ne   = w_ne;

lqi_final.current_min = current_min;
lqi_final.current_max = current_max;
lqi_final.voltage_min = voltage_min;
lqi_final.voltage_max = voltage_max;
lqi_final.full_closed_loop_poles = full_cl_poles;

lqi_file = fullfile(lqi_folder, 'lqi_final.mat');
save(lqi_file, ...
    'lqi_final', ...
    'K_aug', 'K1', 'K2', 'K3', 'Q', 'R', ...
    'kpe', 'kie', 'Kbi', ...
    'current_min', 'current_max', 'voltage_min', 'voltage_max');

fprintf('Final cascaded LQI+PI saved to:\n%s\n', lqi_file);