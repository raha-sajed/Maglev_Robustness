% linearize_system.m: Linearization of Quanser Maglev system around equilibrium

clear; clc;

% --- Load system parameters ---
run('init_params.m');

% --- 1. Mechanical Subsystem (2nd-order: Input = I, Output = x) ---
A_mech = [0, 1;
          2 * params.g / params.x0, 0];

B_mech = [0;
         -2 * params.g / params.i0];

disp('--- Mechanical Linearized A Matrix ---');
disp(A_mech);

disp('--- Mechanical Linearized B Matrix ---');
disp(B_mech);

eig_mech = eig(A_mech);
disp('--- Eigenvalues of Mechanical Subsystem ---');
disp(eig_mech);

% --- 2. Full Electromechanical System (3rd-order: Input = V, States = [x; x_dot; I]) ---
L_eff0 = params.L + params.k / params.x0;
A32    = (params.k * params.i0) / (params.x0^2 * L_eff0);
A33    = -(params.R + params.Rs) / L_eff0;
B31    = 1 / L_eff0;

A_full = [0,                        1,     0;
          2 * params.g / params.x0, 0,    -2 * params.g / params.i0;
          0,                        A32,   A33];

B_full = [0;
          0;
          B31];

disp('--- Full 3rd-Order Linearized A Matrix (with L_eff0 & back-EMF coupling) ---');
disp(A_full);

disp('--- Full 3rd-Order Linearized B Matrix ---');
disp(B_full);

disp('--- Eigenvalues of Full 3rd-Order System ---');
eig_full = eig(A_full);
disp(eig_full);

% --- Check stability ---
if any(real(eig_full) > 0)
    disp('System is UNSTABLE (at least one eigenvalue has positive real part).');
else
    disp('System is stable.');
end