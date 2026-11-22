function campaign = run_disturbance_campaign(run_full_campaign)
%RUN_DISTURBANCE_CAMPAIGN Validate frozen baselines, then run 72 force tests.
% Use false to run the four nominal checks only. Existing results are kept.
if nargin<1, run_full_campaign=true; end
folder = fileparts(mfilename('fullpath'));
root = fileparts(fileparts(folder));
addpath(genpath(root));
cfg = common_experiment_config();
output = create_disturbance_run_folder(root);
validate_required_files(root,folder,cfg.controllers);
% Construct the nominal row without writing parameter campaign artifacts.
nominal_cfg = cfg;
nominal_cfg.test.stop_time = 5;
nominal = build_disturbance_scenarios(nominal_cfg);
nominal = nominal(1,:);
nominal.ScenarioID = "P000_NOMINAL";
nominal.Stage = "nominal"; nominal.Severity = "nominal";
nominal.DisturbanceMode = 0; nominal.DisturbanceAmplitude_N = 0;
nominal_results = run_robustness_batch(root,folder,cfg,nominal, ...
    cfg.controllers,fullfile(output,'diagnostics','nominal_checkpoint.csv'));
comparison = compare_nominal_baselines(nominal_results);
writetable(comparison,fullfile(output,'nominal_validation.csv'));
campaign = struct('cfg',cfg,'nominal_comparison',comparison, ...
    'output_folder',output,'completed',false);
campaign.matlab_version = version;
campaign.toolbox_versions = ver;
campaign.generated_at = datetime('now');
campaign.nominal_gate_pass = all(comparison.CommonGatePass & ...
    comparison.SimulationPass & comparison.NominalMatchPass);
save(fullfile(output,'campaign.mat'),'campaign');
assert(campaign.nominal_gate_pass,'Nominal validation failed; campaign stopped.');
if ~run_full_campaign, return; end
cfg.version = 'disturbance-v1';
cfg.output.trace_folder = fullfile(output,'traces');
cfg.test.stop_time = 5;
cfg.disturbance_test.tail_duration_s = 0.5;
cfg.disturbance_test.hold_duration_s = 0.2;
scenarios = build_disturbance_scenarios(cfg);
writetable(scenarios,fullfile(output,'scenarios.csv'));
campaign.cfg = cfg; campaign.scenarios = scenarios;
save(fullfile(output,'campaign.mat'),'campaign');
results = run_robustness_batch(root,folder,cfg,scenarios, ...
    cfg.controllers,fullfile(output,'diagnostics','checkpoint.csv'));
summary = summarize_disturbance_campaign(results);
writetable(results,fullfile(output,'all_results.csv'));
writetable(summary,fullfile(output,'summary.csv'));
campaign.results = results; campaign.summary = summary;
campaign.completed = true;
save(fullfile(output,'campaign.mat'),'campaign','-v7.3');
fprintf('Disturbance campaign saved to: %s\n',output);
disp(summary);
end
