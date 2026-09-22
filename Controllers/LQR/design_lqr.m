%% design_lqr.m (CORRECTED)
% LQR with integral action - using perturbation states
clear; clc; close all;

%% --- Paths ---
this_file = mfilename('fullpath');
lqr_folder = fileparts(this_file);
controllers_folder = fileparts(lqr_folder);
project_root = fileparts(controllers_folder);
model_folder = fullfile(project_root, 'Model');
run(fullfile(model_folder, 'init_params.m'));

%% --- Linearized plant (perturbation form) ---
A = [0, 1;
     2*params.g/params.x0, 0];
B = [0;
     -2*params.g/params.i0];
C = [1, 0];

%% --- Augmented system: [delta_x1; delta_x2; integral_of_delta_x1] ---
A_aug = [A, zeros(2,1);
         C, 0];
B_aug = [B; 0];

fprintf('\n--- Augmented system ---\n');
disp(eig(A_aug));

%% --- LQR weights ---
Q = diag([1e4, 100, 1e6]);
R = 1;
[K_aug, ~, e_cl] = lqr(A_aug, B_aug, Q, R);
K1 = K_aug(1); K2 = K_aug(2); K3 = K_aug(3);

fprintf('\nK1 = %.4f | K2 = %.4f | K3 = %.4f\n', K1, K2, K3);
fprintf('Closed-loop poles:\n'); disp(e_cl);

%% --- Simulation with perturbation states ---
x0 = params.x0;
x_init = 0.009;
delta_x_init = x_init - x0;   % = 0.001 m

% Perturbation state: [delta_x1; delta_x2; z]
% Reference is 0 (since we want delta_x -> 0)
% Dynamics: d(delta_x_aug)/dt = (A_aug - B_aug*K_aug)*delta_x_aug

A_cl = A_aug - B_aug*K_aug;
sys_cl = ss(A_cl, zeros(3,1), [1 0 0], 0);

t_sim = 0:1e-4:2;
x0_aug = [delta_x_init; 0; 0];
[y_delta, t_sim, x_aug] = initial(sys_cl, x0_aug, t_sim);

% Physical position (add x0 back)
y_physical = y_delta + x0;

% Control input (delta_i)
delta_i = -x_aug * K_aug';

% Physical current
i_physical = params.i0 + delta_i;

%% --- Metrics ---
info = stepinfo(y_physical, t_sim, x0, x_init, 'SettlingTimeThreshold', 0.02);

fprintf('\n===== LQR Performance (Linear Model) =====\n');
fprintf('Rise time:       %.6f s\n', info.RiseTime);
fprintf('Settling time:   %.6f s\n', info.SettlingTime);
fprintf('Overshoot:       %.4f %%\n', info.Overshoot);
fprintf('Steady state:    %.6f m (%.4f mm)\n', y_physical(end), y_physical(end)*1000);
fprintf('SS error:        %.6e m\n', x0 - y_physical(end));

fprintf('\nPosition limits:\n');
fprintf('  Max: %.4f mm\n', max(y_physical)*1000);
fprintf('  Min: %.4f mm\n', min(y_physical)*1000);

fprintf('\nControl current:\n');
fprintf('  Max: %.6f A\n', max(i_physical));
fprintf('  Min: %.6f A\n', min(i_physical));
fprintf('  SS:  %.6f A\n', i_physical(end));

%% --- Plot ---
figure('Name','LQR+LQI (Corrected)','NumberTitle','off');

subplot(2,1,1);
plot(t_sim, y_physical*1000, 'b-', 'LineWidth', 1.8); hold on;
yline(x0*1000, 'r--', 'Reference', 'LineWidth', 1.2);
ylabel('Position (mm)'); title('LQR+LQI Step Response');
grid on;

subplot(2,1,2);
plot(t_sim, i_physical, 'b-', 'LineWidth', 1.8); hold on;
yline(current_max, 'r--', 'Upper', 'LineWidth', 1.2);
yline(current_min, 'k--', 'Lower', 'LineWidth', 1.2);
ylabel('Current (A)'); xlabel('Time (s)');
title('Physical Current');
grid on;

%% --- Save ---
lqr_final = struct('K1',K1,'K2',K2,'K3',K3,'K_aug',K_aug, ...
                   'Q',Q,'R',R,'closed_loop_poles',e_cl);
save(fullfile(lqr_folder,'lqr_final.mat'), 'lqr_final', 'K1','K2','K3');
fprintf('\nLQR saved to lqr_final.mat\n');