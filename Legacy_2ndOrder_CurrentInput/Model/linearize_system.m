% linearize_system.m: Linearization of Maglev system around equilibrium
%
% Computes the linearized state-space matrices A and B around the
% equilibrium point (x0, i0) obtained from init_params.m.

clear; clc;

% --- Load system parameters ---
run('init_params.m');

% --- Compute linearized matrices ---
% Analytical expressions:
%   A = [0, 1; 2*g/x0, 0]
%   B = [0; -2*g/i0]

A = [0, 1;
     2 * params.g / params.x0, 0];

B = [0;
     -2 * params.g / params.i0];

% --- Display matrices ---
disp('--- Linearized A Matrix ---');
disp(A);

disp('--- Linearized B Matrix ---');
disp(B);

% --- Check open-loop eigenvalues ---
eig_A = eig(A);
disp('--- Eigenvalues of A ---');
disp(eig_A);

% --- Check stability ---
if any(real(eig_A) > 0)
    disp('System is UNSTABLE (at least one eigenvalue has positive real part).');
else
    disp('System is stable.');
end