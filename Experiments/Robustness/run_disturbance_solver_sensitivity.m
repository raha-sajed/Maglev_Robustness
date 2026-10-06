function campaign = run_disturbance_solver_sensitivity(run_simulations, baseline_folder)
%RUN_DISTURBANCE_SOLVER_SENSITIVITY Check numerical refinement of force tests.
%   plan = run_disturbance_solver_sensitivity(false) validates inputs and
%   comparison logic without simulations or writing result files.
%   campaign = run_disturbance_solver_sensitivity(true) runs 72 refinements:
%   six 10%-weight force scenarios, four controllers, three solver settings.
%   An optional baseline_folder selects another completed disturbance run.
%   Frozen gains, plant parameters, references and force profiles are reused.
%   Acceptance requires gate preservation and agreement with the finest run.

if nargin < 1, run_simulations = false; end
validateattributes(run_simulations, {'logical','numeric'}, {'scalar','binary'});
folder = fileparts(mfilename('fullpath'));
root = fileparts(fileparts(folder));
addpath(folder,fullfile(root,'Model'), ...
    fullfile(root,'Controllers','PID'),fullfile(root,'Controllers','LQI'), ...
    fullfile(root,'Controllers','SMC'),fullfile(root,'Controllers','Adaptive_Fuzzy_SMC'));
if nargin < 2
    baseline_folder = fullfile(root,'Results','Disturbance', ...
        'nominal_force_v1','run_001');
end
baseline_folder = char(baseline_folder);
required = {'campaign.mat','all_results.csv','scenarios.csv','nominal_validation.csv'};
for k = 1:numel(required)
    assert(isfile(fullfile(baseline_folder,required{k})), ...
        'Missing baseline artifact: %s', required{k});
end
D = load(fullfile(baseline_folder,'campaign.mat'),'campaign');
assert(D.campaign.completed && D.campaign.nominal_gate_pass, ...
    'The baseline campaign must be completed with a passing nominal gate.');
cfg = D.campaign.cfg;
assert(strcmp(cfg.solver.name,'ode45') && ...
    str2double(cfg.solver.max_step)==1e-3 && ...
    str2double(cfg.solver.rel_tol)==1e-8 && ...
    str2double(cfg.solver.abs_tol)==1e-10, ...
    'The baseline must use the declared original solver settings.');
assert(cfg.test.stop_time==5, 'Expected a five-second baseline.');
controllers = string(cfg.controllers(:));
assert(isequal(sort(controllers),sort(["PID";"LQI";"SMC";"AFSMC"])), ...
    'Expected the four frozen controllers.');
validate_required_files(root,folder,controllers);
scenarios = readtable(fullfile(baseline_folder,'scenarios.csv'),'TextType','string');
force_fraction = abs(scenarios.DisturbanceAmplitude_N)/(cfg.nominal.m*cfg.nominal.g);
scenarios = scenarios(abs(force_fraction-0.10)<1e-12,:);
assert(height(scenarios)==6 && numel(unique(scenarios.ScenarioID))==6, ...
    'Expected six distinct 10%%-weight force scenarios.');
for mode = 1:3
    amplitudes = scenarios.DisturbanceAmplitude_N(scenarios.DisturbanceMode==mode);
    assert(numel(amplitudes)==2 && any(amplitudes<0) && any(amplitudes>0), ...
        'Each force profile must include both directions.');
end
baseline = readtable(fullfile(baseline_folder,'all_results.csv'),'TextType','string');
baseline = baseline(ismember(baseline.ScenarioID,scenarios.ScenarioID),:);
assert(height(baseline)==24, 'Expected 24 selected baseline results.');
assert(height(unique(baseline(:,{'Controller','ScenarioID'})))==24, ...
    'Baseline controller/scenario pairs must be unique.');
assert(all(ismember(baseline.Controller,controllers)), 'Unexpected baseline controller.');
assert(all(baseline.CommonGatePass & baseline.SimulationPass), ...
    'All selected baseline cases must pass before refinement.');

Setting = ["original";"step_half";"step_quarter";"tight"];
MaxStep_s = [1e-3;5e-4;2.5e-4;2.5e-4];
RelTol = [1e-8;1e-8;1e-8;1e-9];
AbsTol = [1e-10;1e-10;1e-10;1e-11];
settings = table(Setting,MaxStep_s,RelTol,AbsTol);
thresholds = struct('relative_error',0.01, ...
    'absolute_error_mm',1e-6,'recovery_time_s',2e-3);
self_test_comparison(thresholds);
projected_baseline = project_results(baseline,"original");
identity_check = compare_settings(projected_baseline,projected_baseline,thresholds);
assert(all(identity_check.ComparisonPass), 'Baseline comparison inputs must be finite and passing.');

campaign = struct('completed',false,'acceptance_pass',false, ...
    'baseline_folder',baseline_folder,'cfg',cfg,'settings',settings, ...
    'scenarios',scenarios,'thresholds',thresholds, ...
    'planned_new_simulations',72,'matlab_version',version, ...
    'toolbox_versions',ver,'generated_at',datetime('now'));
campaign.input_sha256 = fingerprint_inputs(root,folder,baseline_folder);
fprintf('Sensitivity plan: 6 force scenarios x 4 controllers x 3 refinements = 72 new runs.\n');
disp(settings);
if ~run_simulations
    fprintf('Plan validation and comparison self-tests passed. No results written.\n');
    return;
end

output = allocate_run_folder(root);
campaign.output_folder = output;
writetable(settings,fullfile(output,'solver_settings.csv'));
writetable(scenarios,fullfile(output,'selected_scenarios.csv'));
writetable(campaign.input_sha256,fullfile(output,'input_sha256.csv'));
save(fullfile(output,'campaign.mat'),'campaign');
results_by_setting = cell(4,1);
results_by_setting{1} = project_results(baseline,Setting(1));
for level = 2:4
    refined_cfg = cfg;
    refined_cfg.solver.max_step = sprintf('%.15g',MaxStep_s(level));
    refined_cfg.solver.rel_tol = sprintf('%.15g',RelTol(level));
    refined_cfg.solver.abs_tol = sprintf('%.15g',AbsTol(level));
    level_folder = fullfile(output,char(Setting(level)));
    mkdir(level_folder); mkdir(fullfile(level_folder,'diagnostics'));
    mkdir(fullfile(level_folder,'traces'));
    refined_cfg.output.trace_folder = fullfile(level_folder,'traces');
    fprintf('\nRefinement setting: %s\n',Setting(level));
    results = run_robustness_batch(root,folder,refined_cfg,scenarios, ...
        controllers,fullfile(level_folder,'diagnostics','checkpoint.csv'));
    writetable(results,fullfile(level_folder,'all_results.csv'));
    results_by_setting{level} = project_results(results,Setting(level));
    campaign.results = vertcat(results_by_setting{1:level});
    save(fullfile(output,'campaign.mat'),'campaign','-v7.3');
end

% Baseline-to-half is diagnostic; acceptance also tests the original result
% against the finest setting so a converged but shifted result cannot pass.
pairs = [1 2;2 3;3 4;1 4];
comparisons = cell(4,1);
for k = 1:4
    comparisons{k} = compare_settings(results_by_setting{pairs(k,1)}, ...
        results_by_setting{pairs(k,2)},thresholds);
end
comparison = vertcat(comparisons{:});
summary = results_by_setting{1}(:,{'Controller','ScenarioID'});
summary.HalfToQuarterPass = comparisons{2}.ComparisonPass;
summary.QuarterToTightPass = comparisons{3}.ComparisonPass;
summary.OriginalToTightPass = comparisons{4}.ComparisonPass;
summary.AcceptancePass = summary.HalfToQuarterPass & ...
    summary.QuarterToTightPass & summary.OriginalToTightPass;
campaign.comparison = comparison;
campaign.summary = summary;
campaign.completed = true;
campaign.acceptance_pass = all(summary.AcceptancePass);
writetable(campaign.results,fullfile(output,'all_results.csv'));
writetable(comparison,fullfile(output,'comparisons.csv'));
writetable(summary,fullfile(output,'summary.csv'));
save(fullfile(output,'campaign.mat'),'campaign','-v7.3');
fprintf('Numerical sensitivity acceptance: %d/24 cases.\n',sum(summary.AcceptancePass));
fprintf('Saved to: %s\n',output);
end

function result = project_results(input, setting)
% Normalize CSV and freshly generated tables to one comparison schema.
names = {'PostDisturbancePeakError_mm','PostDisturbanceRMSE_mm', ...
    'TailMaxError_mm','RecoveryTime_s','CommonGatePass','SimulationPass', ...
    'ForceProfilePass','TailTrackingPass','RecoveryPass', ...
    'PreDisturbanceTrackingPass','RunCompletionPass','FiniteSignalsPass', ...
    'PositiveGapPass','PositionEnvelopePass','CurrentLimitsPass','TrackingPass'};
assert(all(ismember(names,input.Properties.VariableNames)), 'Result schema is incomplete.');
Controller = string(input.Controller); ScenarioID = string(input.ScenarioID);
Setting = repmat(string(setting),height(input),1);
result = table(Controller,ScenarioID,Setting);
for k = 1:numel(names)
    result.(names{k}) = double(input.(names{k}));
end
result = sortrows(result,{'Controller','ScenarioID'});
end

function result = compare_settings(left, right, limits)
assert(isequal(left.Controller,right.Controller) && ...
    isequal(left.ScenarioID,right.ScenarioID), 'Comparison keys do not match.');
result = left(:,{'Controller','ScenarioID'});
result.FromSetting = left.Setting; result.ToSetting = right.Setting;
result.PeakDifference_mm = abs(left.PostDisturbancePeakError_mm-right.PostDisturbancePeakError_mm);
result.RMSDifference_mm = abs(left.PostDisturbanceRMSE_mm-right.PostDisturbanceRMSE_mm);
result.TailDifference_mm = abs(left.TailMaxError_mm-right.TailMaxError_mm);
result.RecoveryDifference_s = abs(left.RecoveryTime_s-right.RecoveryTime_s);
result.PeakTolerance_mm = max(limits.absolute_error_mm, ...
    limits.relative_error*abs(right.PostDisturbancePeakError_mm));
result.RMSTolerance_mm = max(limits.absolute_error_mm, ...
    limits.relative_error*abs(right.PostDisturbanceRMSE_mm));
result.PeakPass = isfinite(result.PeakDifference_mm) & ...
    result.PeakDifference_mm<=result.PeakTolerance_mm;
result.RMSPass = isfinite(result.RMSDifference_mm) & ...
    result.RMSDifference_mm<=result.RMSTolerance_mm;
result.RecoveryPass = isfinite(result.RecoveryDifference_s) & ...
    result.RecoveryDifference_s<=limits.recovery_time_s;
flags = {'CommonGatePass','SimulationPass','ForceProfilePass','TailTrackingPass', ...
    'RecoveryPass','PreDisturbanceTrackingPass','RunCompletionPass', ...
    'FiniteSignalsPass','PositiveGapPass','PositionEnvelopePass', ...
    'CurrentLimitsPass','TrackingPass'};
result.GatesPass = true(height(left),1);
for k = 1:numel(flags)
    result.GatesPass = result.GatesPass & left.(flags{k})==1 & right.(flags{k})==1;
end
result.ComparisonPass = result.PeakPass & result.RMSPass & ...
    result.RecoveryPass & result.GatesPass;
end

function self_test_comparison(limits)
% Check false-pass traps without Simulink execution or result artifacts.
input = empty_result_row(); input.Controller="PID"; input.ScenarioID="TEST";
input.PostDisturbancePeakError_mm=0.1; input.PostDisturbanceRMSE_mm=0.01;
input.TailMaxError_mm=0; input.RecoveryTime_s=0.1;
names=fieldnames(input);
for k=1:numel(names)
    if endsWith(names{k},'Pass'), input.(names{k})=true; end
end
left=project_results(struct2table(input),"left"); right=left; right.Setting="right";
result=compare_settings(left,right,limits); assert(result.ComparisonPass);
right.PostDisturbancePeakError_mm=0.2;
result=compare_settings(left,right,limits); assert(~result.ComparisonPass);
right=left; right.RecoveryTime_s=left.RecoveryTime_s+2*limits.recovery_time_s;
result=compare_settings(left,right,limits); assert(~result.ComparisonPass);
right=left; right.RecoveryTime_s=NaN;
result=compare_settings(left,right,limits); assert(~result.ComparisonPass);
right=left; right.ForceProfilePass=0;
result=compare_settings(left,right,limits); assert(~result.ComparisonPass);
left.PostDisturbancePeakError_mm=0; right=left;
right.PostDisturbancePeakError_mm=limits.absolute_error_mm/2;
result=compare_settings(left,right,limits); assert(result.ComparisonPass);
end

function output = allocate_run_folder(root)
parent=fullfile(root,'Results','Disturbance','solver_sensitivity_v1');
if ~isfolder(parent), mkdir(parent); end
index=1;
while isfolder(fullfile(parent,sprintf('run_%03d',index))), index=index+1; end
output=fullfile(parent,sprintf('run_%03d',index)); mkdir(output);
end

function manifest = fingerprint_inputs(root, folder, baseline_folder)
% Record the current frozen inputs; old CSVs alone do not prove gain identity.
files = {fullfile(baseline_folder,'campaign.mat'), ...
    fullfile(baseline_folder,'all_results.csv'),fullfile(baseline_folder,'scenarios.csv')};
parameters = {'pid_final.mat','lqi_final.mat','smc_final.mat','afsmc_final.mat'};
models = {'pid_robustness.slx','lqi_robustness.slx','smc_robustness.slx','afsmc_robustness.slx'};
for k=1:4
    files{end+1}=resolve_controller_file(root,parameters{k}); %#ok<AGROW>
    files{end+1}=fullfile(folder,models{k}); %#ok<AGROW>
end
source=dir(fullfile(folder,'*.m'));
for k=1:numel(source), files{end+1}=fullfile(folder,source(k).name); end %#ok<AGROW>
File=string(files(:)); SHA256=strings(numel(files),1);
for k=1:numel(files)
    fid=fopen(files{k},'rb'); assert(fid>=0,'Cannot read input: %s',files{k});
    cleanup=onCleanup(@() fclose(fid));
    bytes=fread(fid,Inf,'*uint8'); clear cleanup;
    digest=java.security.MessageDigest.getInstance('SHA-256');
    digest.update(typecast(bytes,'int8'));
    value=typecast(digest.digest(),'uint8');
    SHA256(k)=string(lower(reshape(dec2hex(value,2).',1,[])));
end
manifest=table(File,SHA256);
end
