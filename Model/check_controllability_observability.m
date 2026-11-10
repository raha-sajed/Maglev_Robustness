% check_controllability_observability.m
% Verifies controllability and observability of the linearized Quanser Maglev system.

clear; clc;

% --- Load system parameters ---
run('init_params.m');

%% Part 1: 2nd-Order Mechanical Subsystem (Input: I, Output: x)
A_mech = [0, 1;
          2 * params.g / params.x0, 0];
B_mech = [0;
         -2 * params.g / params.i0];
C_mech = [1, 0];

Co_mech = ctrb(A_mech, B_mech);
Ob_mech = obsv(A_mech, C_mech);

fprintf('\n=== 1. MECHANICAL SUBSYSTEM (2nd-Order) ===\n');
fprintf('Rank of Controllability Matrix: %d\n', rank(Co_mech));
fprintf('Rank of Observability Matrix:   %d\n', rank(Ob_mech));

%% Part 2: 3rd-Order Full Electromechanical System (Input: V, Output: x)
A_full = [0,                        1,  0;
          2 * params.g / params.x0, 0, -2 * params.g / params.i0;
          0,                        0, -(params.R + params.Rs) / params.L];
B_full = [0; 0; 1 / params.L];
C_full = [1, 0, 0];

Co_full = ctrb(A_full, B_full);
Ob_full = obsv(A_full, C_full);

fprintf('\n=== 2. FULL ELECTROMECHANICAL SYSTEM (3rd-Order) ===\n');
disp('--- Controllability Matrix (Co) ---');
disp(Co_full);
fprintf('Rank of Co = %d\n', rank(Co_full));

if rank(Co_full) == size(A_full, 1)
    disp('>> System is CONTROLLABLE.');
else
    disp('>> System is NOT controllable.');
end

disp('--- Observability Matrix (Ob) ---');
disp(Ob_full);
fprintf('Rank of Ob = %d\n', rank(Ob_full));

if rank(Ob_full) == size(A_full, 1)
    disp('>> System is OBSERVABLE.');
else
    disp('>> System is NOT observable.');
end