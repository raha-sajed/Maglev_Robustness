function cfg = common_experiment_config()
%COMMON_EXPERIMENT_CONFIG Shared configuration for robustness experiments.
%
% Usage:
%   cfg = common_experiment_config();
%
% Controller parameters are intentionally absent from this configuration.
% PID, LQI, SMC, and AFSMC must load their own frozen nominal files.

%% Version and nominal plant
cfg.version = 'quanser-cascade-2016-parameters-v1';

% Paper Table 1 and Eq. (4): k here is half the published k.
cfg.nominal.m = 0.068;
cfg.nominal.g = 9.81;
cfg.nominal.k = 3.265e-5;
cfg.nominal.x0 = 8e-3;
cfg.nominal.i0 = sqrt( ...
    cfg.nominal.m*cfg.nominal.g*cfg.nominal.x0^2/ ...
    cfg.nominal.k);

%% Common experiment
cfg.test.x_initial = 9e-3;
cfg.test.v_initial = 0;
cfg.test.x_reference = 8e-3;
cfg.test.start_time = 0;
cfg.test.stop_time = 2;
cfg.test.current_min = 0;
cfg.test.current_max = 3;

%% Shared solver
cfg.solver.type = 'Variable-step';
cfg.solver.name = 'ode45';
cfg.solver.max_step = '1e-3';
cfg.solver.rel_tol = '1e-8';
cfg.solver.abs_tol = '1e-10';

%% Parameter-uncertainty tiers
cfg.uncertainty.fractions = [0.05, 0.10, 0.20];
cfg.uncertainty.names = ["mild", "moderate", "severe"];

%% Declared safety and validity envelope
cfg.limits.position_min = 6e-3;
cfg.limits.position_max = 10e-3;
cfg.limits.position_floor = 1e-6;
cfg.limits.steady_error_max = 0.05e-3;   % 0.05 mm
cfg.limits.current_min = 0;
cfg.limits.current_max = 3;

%% Disturbance definitions reserved for later stages
% Positive external force acts in the positive-x direction in:
%   m*x_ddot = m*g - k*i^2/x^2 + F_disturbance
cfg.disturbance.none = 0;
cfg.disturbance.pulse = 1;
cfg.disturbance.step = 2;
cfg.disturbance.sine = 3;

cfg.disturbance.default_start = 0.5;
cfg.disturbance.default_end = 0.7;
cfg.disturbance.default_frequency_hz = 5;
cfg.disturbance.weight_fractions = [0.02, 0.05, 0.10];

%% Measurement-noise definitions reserved for later stages
cfg.noise.position_std_m = [1e-6, 5e-6, 1e-5];
cfg.noise.monte_carlo_seeds = (1:30).';

%% Frozen controllers and robustness-model names
cfg.controllers = ["PID"; "LQI"; "SMC"; "AFSMC"];
cfg.models = [ ...
    "pid_robustness";
    "lqi_robustness";
    "smc_robustness";
    "afsmc_robustness"];

%% Fixed layout of plant_cfg supplied to the robust plant block
cfg.plant_vector.length = 9;
cfg.plant_vector.m_actual = 1;
cfg.plant_vector.g_actual = 2;
cfg.plant_vector.k_actual = 3;
cfg.plant_vector.disturbance_mode = 4;
cfg.plant_vector.disturbance_amplitude_N = 5;
cfg.plant_vector.disturbance_start_s = 6;
cfg.plant_vector.disturbance_end_s = 7;
cfg.plant_vector.disturbance_frequency_hz = 8;
cfg.plant_vector.position_floor_m = 9;

end
