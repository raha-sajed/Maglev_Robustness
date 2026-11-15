%% design_pid_final.m
% Final Cascaded PID (Outer Position Loop) + PI (Inner Current Loop)
% Analytical pole-placement design and verification for Quanser Maglev.

clear;
clc;

%% Resolve project paths
this_file = mfilename('fullpath');
pid_folder = fileparts(this_file);
controllers_folder = fileparts(pid_folder);
project_root = fileparts(controllers_folder);

model_folder = fullfile(project_root, 'Model');
init_file = fullfile(model_folder, 'init_params.m');

if ~isfile(init_file)
    error('init_params.m not found at:\n%s', init_file);
end

%% Load plant parameters
run(init_file);

%% 1. Inner Loop (Electrical Subsystem) & PI Current Controller Design
% Ge(s) = I(s)/V(s) = Ke / (tau_e * s + 1)
s = tf('s');
Ge = params.Ke / (params.tau_e * s + 1);

% Inner-loop design specs: Overshoot <= 1.5%, Peak time tp = 0.015 s
zeta_e = 0.8;
w_ne   = 350;          % [rad/s]

% Exact pole-placement gains for inner PI controller:
kpe = (2 * zeta_e * w_ne * params.tau_e - 1) / params.Ke;
kie = (w_ne^2 * params.tau_e) / params.Ke;
Kbi = kie / kpe;       % Inner-loop back-calculation anti-windup gain

C_inner = pid(kpe, kie);
Ti_cl   = feedback(C_inner * Ge, 1);

%% 2. Outer Loop (Mechanical Subsystem) Linearized Plant
% x_ddot = (2*g/x0)*x - (2*g/i0)*I
A_mech = [0, 1;
          2*params.g/params.x0, 0];

B_mech = [0;
         -2*params.g/params.i0];

C_mech = [1, 0];
D_mech = 0;

sys_mech = ss(A_mech, B_mech, C_mech, D_mech);
sys_effective = sys_mech * Ti_cl;

%% 3. Analytical Pole-Placement Design for Outer PID Controller
% Desired performance requirements:
%   - Percentage overshoot <= 5%   --> zeta_b = 0.69
%   - Settling time        <= 0.3s --> w_nb   = 19.3 rad/s
%   - Third closed-loop pole       --> p0     = 40 rad/s
zeta_b = 0.69;
w_nb   = 19.3;
p0     = 40.0;

% Analytical pole-placement equations matching (s^2 + 2*zeta_b*w_nb*s + w_nb^2)*(s + p0) = 0:
Kp = -((w_nb^2 + 2 * zeta_b * w_nb * p0 + 2 * params.g / params.x0) * params.i0) / (2 * params.g);
Ki = -(p0 * w_nb^2 * params.i0) / (2 * params.g);
Kd = -((p0 + 2 * zeta_b * w_nb) * params.i0) / (2 * params.g);

% Derivative filter coefficient (high-frequency noise roll-off)
N_pid = 500;
Tf_final = 1 / N_pid;

C_final = pid(Kp, Ki, Kd, Tf_final);

%% 4. Anti-windup and Physical Actuator Settings
Kb = 50;

if isfield(params, 'current_min')
    current_min = params.current_min;
    current_max = params.current_max;
    voltage_min = params.voltage_min;
    voltage_max = params.voltage_max;
end

delta_i_min = current_min - params.i0;
delta_i_max = current_max - params.i0;

delta_v_min = voltage_min - params.v0;
delta_v_max = voltage_max - params.v0;

%% 5. Verify Complete Cascaded Closed-Loop Stability (5th-Order System)
L_outer = C_final * sys_effective;
sys_cl_final = feedback(L_outer, 1);

closed_loop_poles = pole(sys_cl_final);
stable_linear = isstable(sys_cl_final);

% Compute stability margins at the high-frequency crossover
[GM, PM, Wcg, Wcp] = margin(L_outer);

%% Display results
fprintf('\n===== Inner-Loop PI Current Controller =====\n');
fprintf('zeta_e = %.2f, w_ne = %.1f rad/s\n', zeta_e, w_ne);
fprintf('kpe = %.6f V/A\n', kpe);
fprintf('kie = %.6f V/(A.s)\n', kie);
fprintf('Kbi = %.6f 1/s\n', Kbi);

fprintf('\n===== Outer-Loop Final PID Controller (Analytical Pole Placement) =====\n');
fprintf('zeta_b = %.2f, w_nb = %.1f rad/s, p0 = %.1f rad/s\n', zeta_b, w_nb, p0);
fprintf('Kp = %.10f A/m  (Stability threshold |Kp| > %.2f A/m)\n', Kp, params.i0/params.x0);
fprintf('Ki = %.10f A/(m.s)\n', Ki);
fprintf('Kd = %.10f A.s/m\n', Kd);
fprintf('N  = %.4f 1/s\n', N_pid);
fprintf('Tf = %.8e s\n', Tf_final);
fprintf('Kb = %.4f 1/s\n', Kb);

fprintf('\nActual cascaded closed-loop poles:\n');
disp(closed_loop_poles);

fprintf('Actual phase margin: %.4f deg (at %.2f rad/s)\n', PM, Wcp);
fprintf('Actual gain margin:  %.4f (%.2f dB at %.2f rad/s)\n', GM, 20*log10(GM), Wcg);

if stable_linear
    fprintf('RESULT: Complete cascaded PID+PI system is linearly stable.\n');
else
    error('Complete cascaded PID+PI system is linearly unstable.');
end

%% Save final controller structure
pid_final = struct();
pid_final.Kp = Kp;
pid_final.Ki = Ki;
pid_final.Kd = Kd;
pid_final.N  = N_pid;
pid_final.Tf = Tf_final;
pid_final.Kb = Kb;

pid_final.zeta_b = zeta_b;
pid_final.w_nb   = w_nb;
pid_final.p0     = p0;

pid_final.kpe    = kpe;
pid_final.kie    = kie;
pid_final.Kbi    = Kbi;
pid_final.zeta_e = zeta_e;
pid_final.w_ne   = w_ne;

pid_final.current_min = current_min;
pid_final.current_max = current_max;
pid_final.delta_i_min = delta_i_min;
pid_final.delta_i_max = delta_i_max;
pid_final.voltage_min = voltage_min;
pid_final.voltage_max = voltage_max;
pid_final.delta_v_min = delta_v_min;
pid_final.delta_v_max = delta_v_max;

pid_final.closed_loop_poles = closed_loop_poles;
pid_final.actual_phase_margin = PM;
pid_final.actual_gain_margin = GM;

pid_final_file = fullfile(pid_folder, 'pid_final.mat');

save(pid_final_file, ...
    'pid_final', ...
    'Kp', 'Ki', 'Kd', 'N_pid', 'Kb', 'Tf_final', ...
    'kpe', 'kie', 'Kbi', ...
    'current_min', 'current_max', 'delta_i_min', 'delta_i_max', ...
    'voltage_min', 'voltage_max', 'delta_v_min', 'delta_v_max');

fprintf('Final cascaded PID+PI saved to:\n%s\n', pid_final_file);