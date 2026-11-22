% check_controllability_observability.m
%
% Verifies controllability and observability of the linearized Maglev system.
%
% Controllability: Can we drive the system to any state using the input?
% Observability:   Can we estimate all states from the measured output?

clear; clc;

% --- Load system parameters and linearized matrices ---
run('init_params.m');

A = [0, 1;
     2 * params.g / params.x0, 0];

B = [0;
     -2 * params.g / params.i0];

% --- Output matrix C ---
% In practice, only position (x1) is measurable via a gap sensor.
C = [1, 0];
D = 0;

% --- Controllability Check ---
% Controllability matrix: Co = [B, AB]
Co = ctrb(A, B);
rank_Co = rank(Co);

disp('--- Controllability Matrix (Co = [B, AB]) ---');
disp(Co);
fprintf('Rank of Co = %d\n', rank_Co);

if rank_Co == size(A, 1)
    disp('>> System is CONTROLLABLE.');
else
    disp('>> System is NOT controllable.');
end

% --- Observability Check ---
% Observability matrix: Ob = [C; CA]
Ob = obsv(A, C);
rank_Ob = rank(Ob);

disp('--- Observability Matrix (Ob = [C; CA]) ---');
disp(Ob);
fprintf('Rank of Ob = %d\n', rank_Ob);

if rank_Ob == size(A, 1)
    disp('>> System is OBSERVABLE.');
else
    disp('>> System is NOT observable.');
end

% --- Pole Placement Feasibility (Sanity Check) ---
% If controllable, we can place poles anywhere using state feedback.
desired_poles = [-10, -20];   % Example desired closed-loop poles
K_test = place(A, B, desired_poles);

disp('--- State-Feedback Gain for Test Poles [-10, -20] ---');
disp(K_test);

% Verify closed-loop eigenvalues
A_cl = A - B * K_test;
disp('--- Closed-Loop Eigenvalues (Should be -10, -20) ---');
disp(eig(A_cl));