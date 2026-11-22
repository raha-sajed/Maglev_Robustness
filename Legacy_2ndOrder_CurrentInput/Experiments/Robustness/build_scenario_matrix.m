function scenarios = build_scenario_matrix(cfg)
%BUILD_SCENARIO_MATRIX Create the Stage-1 parameter-uncertainty scenarios.
%
% Usage:
%   cfg = common_experiment_config();
%   scenarios = build_scenario_matrix(cfg);
%
% Generated cases:
%   1 nominal case
%   8 cases at each of 5%, 10%, and 20%
%   total = 25 scenarios

if nargin < 1
    cfg = common_experiment_config();
end

scenarios = make_row( ...
    "P000_NOMINAL", "nominal", "Nominal plant", ...
    1.0, 1.0, cfg);

for level_index = 1:numel(cfg.uncertainty.fractions)
    fraction = cfg.uncertainty.fractions(level_index);
    severity = cfg.uncertainty.names(level_index);
    percentage = round(100*fraction);

    low = 1-fraction;
    high = 1+fraction;
    prefix = "P"+compose("%03d", percentage);

    % Single-parameter cases
    scenarios = [scenarios; make_row( ... %#ok<AGROW>
        prefix+"_M_LOW", severity, ...
        "Mass low; k nominal", low, 1.0, cfg)];

    scenarios = [scenarios; make_row( ... %#ok<AGROW>
        prefix+"_M_HIGH", severity, ...
        "Mass high; k nominal", high, 1.0, cfg)];

    scenarios = [scenarios; make_row( ... %#ok<AGROW>
        prefix+"_K_LOW", severity, ...
        "Mass nominal; k low", 1.0, low, cfg)];

    scenarios = [scenarios; make_row( ... %#ok<AGROW>
        prefix+"_K_HIGH", severity, ...
        "Mass nominal; k high", 1.0, high, cfg)];

    % Combined corners
    scenarios = [scenarios; make_row( ... %#ok<AGROW>
        prefix+"_M_LOW_K_LOW", severity, ...
        "Mass low; k low", low, low, cfg)];

    scenarios = [scenarios; make_row( ... %#ok<AGROW>
        prefix+"_M_LOW_K_HIGH", severity, ...
        "Mass low; k high", low, high, cfg)];

    scenarios = [scenarios; make_row( ... %#ok<AGROW>
        prefix+"_M_HIGH_K_LOW", severity, ...
        "Mass high; k low", high, low, cfg)];

    scenarios = [scenarios; make_row( ... %#ok<AGROW>
        prefix+"_M_HIGH_K_HIGH", severity, ...
        "Mass high; k high", high, high, cfg)];
end

scenarios.ScenarioNumber = (1:height(scenarios)).';
scenarios = movevars( ...
    scenarios, 'ScenarioNumber', 'Before', 'ScenarioID');

writetable(scenarios, 'parameter_uncertainty_scenarios.csv');
save('parameter_uncertainty_scenarios.mat', 'scenarios', 'cfg');

fprintf('\n===== PARAMETER-UNCERTAINTY SCENARIO MATRIX =====\n');
fprintf('Total scenarios: %d\n', height(scenarios));
fprintf('Nominal cases:   %d\n', sum(scenarios.Stage == "nominal"));
fprintf('Mild cases:      %d\n', sum(scenarios.Severity == "mild"));
fprintf('Moderate cases:  %d\n', ...
        sum(scenarios.Severity == "moderate"));
fprintf('Severe cases:    %d\n', sum(scenarios.Severity == "severe"));
fprintf('Saved CSV:       %s\n', ...
        fullfile(pwd, 'parameter_uncertainty_scenarios.csv'));
fprintf('Saved MAT:       %s\n', ...
        fullfile(pwd, 'parameter_uncertainty_scenarios.mat'));

end

function row = make_row( ...
    scenario_id, severity, description, ...
    mass_scale, k_scale, cfg)

ScenarioID = string(scenario_id);
Stage = "parameter";
if ScenarioID == "P000_NOMINAL"
    Stage = "nominal";
end
Severity = string(severity);
Description = string(description);

MassScale = mass_scale;
KScale = k_scale;
MassActual_kg = cfg.nominal.m*mass_scale;
KActual = cfg.nominal.k*k_scale;
GravityActual_m_s2 = cfg.nominal.g;

DisturbanceMode = cfg.disturbance.none;
DisturbanceAmplitude_N = 0;
DisturbanceStart_s = 0;
DisturbanceEnd_s = 0;
DisturbanceFrequency_Hz = 0;

PositionNoiseStd_m = 0;
RandomSeed = 0;

row = table( ...
    ScenarioID, Stage, Severity, Description, ...
    MassScale, KScale, MassActual_kg, KActual, ...
    GravityActual_m_s2, ...
    DisturbanceMode, DisturbanceAmplitude_N, ...
    DisturbanceStart_s, DisturbanceEnd_s, ...
    DisturbanceFrequency_Hz, ...
    PositionNoiseStd_m, RandomSeed);

end
