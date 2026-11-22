function plant_cfg = scenario_to_plant_cfg(scenario, cfg)
%SCENARIO_TO_PLANT_CFG Convert one scenario-table row to a 9x1 vector.
%
% Usage:
%   plant_cfg = scenario_to_plant_cfg(scenarios(1,:), cfg);

if nargin < 2
    cfg = common_experiment_config();
end

if ~istable(scenario) || height(scenario) ~= 1
    error('scenario must be a one-row table.');
end

plant_cfg = zeros(cfg.plant_vector.length,1);

plant_cfg(cfg.plant_vector.m_actual) = ...
    scenario.MassActual_kg;
plant_cfg(cfg.plant_vector.g_actual) = ...
    scenario.GravityActual_m_s2;
plant_cfg(cfg.plant_vector.k_actual) = ...
    scenario.KActual;
plant_cfg(cfg.plant_vector.disturbance_mode) = ...
    scenario.DisturbanceMode;
plant_cfg(cfg.plant_vector.disturbance_amplitude_N) = ...
    scenario.DisturbanceAmplitude_N;
plant_cfg(cfg.plant_vector.disturbance_start_s) = ...
    scenario.DisturbanceStart_s;
plant_cfg(cfg.plant_vector.disturbance_end_s) = ...
    scenario.DisturbanceEnd_s;
plant_cfg(cfg.plant_vector.disturbance_frequency_hz) = ...
    scenario.DisturbanceFrequency_Hz;
plant_cfg(cfg.plant_vector.position_floor_m) = ...
    cfg.limits.position_floor;

if plant_cfg(1) <= 0 || plant_cfg(3) <= 0
    error('Actual mass and magnetic constant must be positive.');
end

end
