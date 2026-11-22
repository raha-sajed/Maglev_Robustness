function campaign = run_all_robustness_tests(run_full_campaign)
%RUN_ALL_ROBUSTNESS_TESTS Automated nominal sanity and uncertainty campaign.
%
%   campaign = run_all_robustness_tests(true)
%
% Required robustness models in Experiments/Robustness:
%   pid_robustness.slx
%   lqi_robustness.slx
%   smc_robustness.slx
%   afsmc_robustness.slx
%
% The nominal controller parameters are frozen. Only plant_cfg changes.

if nargin < 1
    run_full_campaign = true;
end

clc;

this_file = mfilename('fullpath');
robustness_folder = fileparts(this_file);
experiments_folder = fileparts(robustness_folder);
project_root = fileparts(experiments_folder);

addpath(genpath(project_root));

cfg = common_experiment_config();
scenarios = build_scenario_matrix(cfg);
controllers = ["PID"; "LQI"; "SMC"; "AFSMC"];

validate_required_files(project_root, robustness_folder, controllers);

fprintf('\n=================================================\n');
fprintf('STEP 1: NOMINAL SANITY CHECK FOR ALL CONTROLLERS\n');
fprintf('=================================================\n');

nominal_results = run_robustness_batch( ...
    project_root, robustness_folder, cfg, ...
    scenarios(1,:), controllers, ...
    'nominal_sanity_incremental.csv');

nominal_comparison = compare_nominal_baselines(nominal_results);

writetable(nominal_results, fullfile( ...
    robustness_folder, 'nominal_sanity_all_controllers.csv'));

writetable(nominal_comparison, fullfile( ...
    robustness_folder, 'nominal_sanity_comparison.csv'));

disp(nominal_comparison(:, { ...
    'Controller', 'SimulationPass', ...
    'CommonGatePass', 'NominalMatchPass'}));

all_nominal_pass = all( ...
    nominal_comparison.SimulationPass & ...
    nominal_comparison.CommonGatePass & ...
    nominal_comparison.NominalMatchPass);

campaign = struct();
campaign.generated_at = datetime('now');
campaign.cfg = cfg;
campaign.scenarios = scenarios;
campaign.nominal_results = nominal_results;
campaign.nominal_comparison = nominal_comparison;
campaign.nominal_gate_pass = all_nominal_pass;

save(fullfile(robustness_folder, ...
    'nominal_sanity_all_controllers.mat'), ...
    'campaign');

if ~all_nominal_pass
    fprintf('\nNOMINAL SANITY GATE: FAIL\n');
    fprintf(['The full campaign was not started. Read ', ...
        'nominal_sanity_comparison.csv and repair the failed model.\n']);
    return;
end

fprintf('\nNOMINAL SANITY GATE: PASS\n');

if ~run_full_campaign
    fprintf('Full parameter campaign was intentionally skipped.\n');
    return;
end

fprintf('\n=================================================\n');
fprintf('STEP 2: 25-SCENARIO PARAMETER CAMPAIGN\n');
fprintf('Expected simulations: %d\n', ...
    height(scenarios)*numel(controllers));
fprintf('=================================================\n');

all_results = run_robustness_batch( ...
    project_root, robustness_folder, cfg, ...
    scenarios, controllers, ...
    'parameter_uncertainty_incremental.csv');

summary = summarize_campaign(all_results);

writetable(all_results, fullfile( ...
    robustness_folder, ...
    'parameter_uncertainty_all_results.csv'));

writetable(summary, fullfile( ...
    robustness_folder, ...
    'parameter_uncertainty_summary.csv'));

campaign.all_results = all_results;
campaign.summary = summary;
campaign.completed = true;

save(fullfile(robustness_folder, ...
    'parameter_uncertainty_campaign_results.mat'), ...
    'campaign', '-v7.3');

fprintf('\n=================================================\n');
fprintf('PARAMETER-UNCERTAINTY CAMPAIGN COMPLETE\n');
fprintf('=================================================\n');
disp(summary);

end
