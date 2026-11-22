function [scenarios,cfg] = build_combined_scenarios()
%BUILD_COMBINED_SCENARIOS Define a small ideal-feedback robustness pilot.
% [scenarios,cfg] = build_combined_scenarios();
% Definition only: no model loading, simulation or result-file writes.
% Seven matched scenarios, four frozen controllers: 28 planned cases.
% Use the returned cfg for all cases, including the five-second controls.
% This table requires a dedicated guarded runner; do not pass it to the
% legacy run_robustness_batch, which dispatches force metrics by Stage.

cfg=common_experiment_config();
cfg.version='combined-pilot-v1';
cfg.test.stop_time=5;
cfg.disturbance_test.tail_duration_s=.5;
cfg.disturbance_test.hold_duration_s=.2;
cfg.combined.feedback_mode='ideal_state';
cfg.combined.parameter_fraction=.05;
cfg.combined.force_weight_fraction=.05;
cfg.combined.force_weight_basis='nominal_mass';
cfg.combined.max_new_cases_per_call=1;
cfg.combined.max_run_time_s=60;
cfg.combined.max_log_points=100000;
cfg.combined.stop_on_position_exit=true;
% Resource fields are a runner contract, not active enforcement here.
% The simulator timeout excludes model loading and compilation.

assert(any(abs(cfg.uncertainty.fractions-.05)<1e-12), ...
    'The pilot requires the previously tested five-percent parameter tier.');
assert(any(abs(cfg.disturbance.weight_fractions-.05)<1e-12), ...
    'The pilot requires the previously tested five-percent force tier.');

% Reuse the existing pulse definition, including timing and force convention.
force=build_disturbance_scenarios(cfg);
negative=force(force.ScenarioID=="D_PULSE_05_-1",:);
positive=force(force.ScenarioID=="D_PULSE_05_1",:);
assert(height(negative)==1 && height(positive)==1,'Pulse controls unavailable.');
scenarios=repmat(negative,7,1);
scenarios.ScenarioNumber=(1:7).';
scenarios.ScenarioID=["C000_NOMINAL";"C005_PARAM_M_LOW_K_HIGH"; ...
    "C005_PARAM_M_HIGH_K_LOW";"C005_FORCE_NEG";"C005_FORCE_POS"; ...
    "C005_COMBINED_M_LOW_K_HIGH_NEG";"C005_COMBINED_M_HIGH_K_LOW_POS"];
scenarios.Stage=repmat("combined_pilot",7,1);
scenarios.Severity=["nominal";repmat("mild",6,1)];
scenarios.ScenarioRole=["nominal_control";"parameter_control"; ...
    "parameter_control";"force_control";"force_control";"combined";"combined"];
scenarios.Description=["Nominal plant without force"; ...
    "Mass -5%, magnetic coefficient +5%, without force"; ...
    "Mass +5%, magnetic coefficient -5%, without force"; ...
    "Nominal plant with negative five-percent-weight pulse"; ...
    "Nominal plant with positive five-percent-weight pulse"; ...
    "Mass -5%, coefficient +5%, negative five-percent-weight pulse"; ...
    "Mass +5%, coefficient -5%, positive five-percent-weight pulse"];
scenarios.MassScale=[1;.95;1.05;1;1;.95;1.05];
scenarios.KScale=[1;1.05;.95;1;1;1.05;.95];
scenarios.MassActual_kg=cfg.nominal.m*scenarios.MassScale;
scenarios.KActual=cfg.nominal.k*scenarios.KScale;
scenarios.DisturbanceMode(1:3)=cfg.disturbance.none;
scenarios.DisturbanceAmplitude_N(1:3)=0;
scenarios.DisturbanceAmplitude_N([5 7])=positive.DisturbanceAmplitude_N;
scenarios.NominalControlID=repmat(scenarios.ScenarioID(1),7,1);
scenarios.ParameterControlID=repmat("",7,1);
scenarios.ForceControlID=repmat("",7,1);
scenarios.ParameterControlID(6:7)=scenarios.ScenarioID(2:3);
scenarios.ForceControlID(6:7)=scenarios.ScenarioID(4:5);

% Pulse magnitude is held constant across actual masses for matched comparisons.
% Positive force acts along increasing gap; negative force acts toward the pole.
% These directions reinforce the nominal inverse-model mismatch at equilibrium.
assert(all(scenarios.PositionNoiseStd_m==0) && all(scenarios.RandomSeed==0), ...
    'Measurement noise is outside this pilot.');
assert(numel(unique(scenarios.ScenarioID))==height(scenarios), ...
    'Scenario identifiers must be unique.');
force_rows=scenarios.DisturbanceMode==cfg.disturbance.pulse;
assert(all(abs(abs(scenarios.DisturbanceAmplitude_N(force_rows))- ...
    .05*cfg.nominal.m*cfg.nominal.g)<1e-12), ...
    'Force magnitude must be five percent of nominal weight.');
assert(all(scenarios.DisturbanceStart_s(force_rows)==1) && ...
    all(scenarios.DisturbanceEnd_s(force_rows)==1.2), ...
    'Pulse timing must match the previous disturbance campaign.');
for n=6:7
    parameter=scenarios(scenarios.ScenarioID==scenarios.ParameterControlID(n),:);
    disturbance=scenarios(scenarios.ScenarioID==scenarios.ForceControlID(n),:);
    combined_vector=scenario_to_plant_cfg(scenarios(n,:),cfg);
    parameter_vector=scenario_to_plant_cfg(parameter,cfg);
    force_vector=scenario_to_plant_cfg(disturbance,cfg);
    assert(isequal(combined_vector(1:3),parameter_vector(1:3)), ...
        'Combined and parameter-only plant parameters must match.');
    assert(isequal(combined_vector(4:8),force_vector(4:8)), ...
        'Combined and force-only disturbance definitions must match.');
end
end
