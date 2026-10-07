function campaign = run_measurement_path_sensitivity(run_simulations)
%RUN_MEASUREMENT_PATH_SENSITIVITY Zero-noise sensor/estimator setting sweep.
%   campaign = run_measurement_path_sensitivity(false) validates and lists
%   the plan only; no models are loaded or output folders created.
%   campaign = run_measurement_path_sensitivity(true) runs 4 fresh ideal
%   baseline checks and 14 measurement cases. Frozen gains stay unchanged.
%   PID participates only in sensor-period checks, retaining its filter.
%   This tests sensor settings, not solver convergence or noise robustness.
if nargin < 1, run_simulations = false; end
validateattributes(run_simulations,{'logical'},{'scalar'});
folder = fileparts(mfilename('fullpath')); root = fileparts(fileparts(folder));
cfg = common_experiment_config();
scenarios = readtable(fullfile(folder,'parameter_uncertainty_scenarios.csv'), ...
    'TextType','string'); scenario = scenarios(1,:);
assert(string(scenario.ScenarioID)=="P000_NOMINAL");
SettingID = ["reference";"tau_half";"tau_double";"sensor_half"];
SensorPeriod_s = [0.001;0.001;0.001;0.0005];
EstimatorTau_s = [0.01;0.005;0.02;0.01];
settings_table = table(SettingID,SensorPeriod_s,EstimatorTau_s);
plan = table();
for controller = cfg.controllers.'
    for k = 1:4
        if controller=="PID" && ismember(k,[2,3]), continue; end
        tau = EstimatorTau_s(k); if controller=="PID", tau = NaN; end
        plan = [plan;table(controller,SettingID(k),SensorPeriod_s(k),tau, ...
            'VariableNames',{'Controller','SettingID','SensorPeriod_s','EstimatorTau_s'})]; %#ok<AGROW>
    end
end
assert(height(plan)==14);
campaign = struct('plan',plan,'simulated',false);
disp(plan);
if ~run_simulations, return; end
output = allocate_run(root); campaign.output_folder = output;
writetable(plan,fullfile(output,'plan.csv'));
save(fullfile(output,'inputs.mat'),'cfg','scenario','settings_table');
scratch = tempname; mkdir(scratch);
models = "measurement_sweep_"+lower(cfg.controllers);
assert(~any(arrayfun(@(m) bdIsLoaded(char(m)),models)), ...
    'Close existing measurement_sweep models before running.');
cleanup = onCleanup(@() remove_scratch(models,scratch));
results = table(); comparisons = table();
for c = 1:numel(cfg.controllers)
    controller = cfg.controllers(c); model = char(models(c));
    source = char(lower(controller)+"_robustness");
    was_loaded = bdIsLoaded(source);
    if was_loaded
        assert(strcmp(get_param(source,'Dirty'),'off'), ...
            'Save or close unsaved source-model changes before running.');
    end
    source_cleanup = onCleanup(@() close_if_owned(source,was_loaded));
    [original,~] = make_controller_sim_input(controller,scenario,root,folder,cfg);
    copyfile(fullfile(folder,[source,'.slx']),fullfile(scratch,[model,'.slx']));
    load_system(fullfile(scratch,[model,'.slx']));
    input = Simulink.SimulationInput(model);
    for j = 1:numel(original.Variables)
        variable = original.Variables(j);
        input = input.setVariable(variable.Name,variable.Value);
    end
    input = input.setModelParameter('SolverType',cfg.solver.type, ...
        'Solver',cfg.solver.name,'StartTime',num2str(cfg.test.start_time), ...
        'StopTime',num2str(cfg.test.stop_time),'MaxStep',cfg.solver.max_step, ...
        'RelTol',cfg.solver.rel_tol,'AbsTol',cfg.solver.abs_tol, ...
        'ReturnWorkspaceOutputs','on','SimulationMode','normal');
    fprintf('Ideal baseline check: %s\n',controller);
    ideal_out = sim(input);
    save(fullfile(output,char(lower(controller)+"_ideal.mat")),'ideal_out');
    ideal = calculate_common_metrics(ideal_out,controller,scenario,cfg);
    comparison = compare_nominal_baselines(struct2table(ideal));
    comparisons = [comparisons;comparison]; %#ok<AGROW>
    writetable(comparisons,fullfile(output,'ideal_nominal_match.csv'));
    assert(comparison.NominalMatchPass, ...
        'Ideal baseline mismatch: stop sweep before measured cases.');
    build_measurement_path(model,controller);
    selected = plan(plan.Controller==controller,:);
    for k = 1:height(selected)
        settings = struct('sensor_period_s',selected.SensorPeriod_s(k), ...
            'estimator_tau_s',selected.EstimatorTau_s(k),'noise_std_m',0, ...
            'seed',1,'start_time_s',cfg.test.start_time,'stop_time_s',cfg.test.stop_time);
        % Required preparation field is unused by PID; plan records NaN.
        if controller=="PID", settings.estimator_tau_s=0.01; end
        path = measurement_velocity_path('prepare',settings);
        first = measurement_velocity_path('sample',cfg.test.x_initial,1,path);
        initial = measurement_velocity_path('initialize',first.x_meas_m);
        case_input = input.setVariable('sensor_period_s',settings.sensor_period_s);
        if controller~="PID"
            case_input = case_input.setVariable('estimator_tau_s',settings.estimator_tau_s);
            case_input = case_input.setVariable('q_initial_m',initial.q_initial_m);
        end
        id = char(lower(controller)+"_"+selected.SettingID(k));
        row = empty_result_row(); row.Controller=controller;
        diagnostic_pass = false; runtime = tic;
        fprintf('Measurement case: %s\n',id);
        try
            out = sim(case_input);
            save(fullfile(output,[id,'.mat']),'out','settings','path');
            row = calculate_common_metrics(out,controller,scenario,cfg);
            row.SimulationPass = row.RunCompletionPass && row.FiniteSignalsPass;
            checks = verify_sensor_trace(out,path,settings,initial,controller,cfg);
            writetable(checks,fullfile(output,[id,'_checks.csv']));
            diagnostic_pass = all(checks.Pass);
            row.Status = "completed";
        catch exception
            % Preserve a case failure and continue without tuning gains.
            row.Status = "failed"; row.ErrorMessage=string(exception.message);
            save(fullfile(output,[id,'_failure.mat']),'exception','settings','path');
        end
        row.Runtime_s = toc(runtime);
        entry = struct2table(row);
        entry.SettingID = selected.SettingID(k);
        entry.SensorPeriod_s = selected.SensorPeriod_s(k);
        entry.EstimatorTau_s = selected.EstimatorTau_s(k);
        entry.DiagnosticPass = diagnostic_pass;
        entry.Accepted = row.CommonGatePass && diagnostic_pass;
        results = [results;entry]; %#ok<AGROW>
        writetable(results,fullfile(output,'all_results.csv'));
    end
    close_system(model,0); clear source_cleanup;
end
assert(height(results)==14);
summary = table();
for k = 1:4
    subset = results(results.SettingID==SettingID(k),:);
    entry = table(SettingID(k),height(subset),sum(subset.Accepted), ...
        all(subset.Accepted),'VariableNames', ...
        {'SettingID','CaseCount','PassCount','AllPass'});
    summary = [summary;entry]; %#ok<AGROW>
end
writetable(summary,fullfile(output,'summary.csv'));
campaign.simulated=true; campaign.results=results; campaign.summary=summary;
campaign.ideal_nominal_match=comparisons;
% A passing zero-noise setting is eligible for later checks, not noise-certified.
campaign.reference_pass=all(results.Accepted(results.SettingID=="reference"));
save(fullfile(output,'campaign.mat'),'campaign');
disp(results(:,{'Controller','SettingID','Accepted','RMSE_mm', ...
    'SteadyError_mm','SaturationDuration_s'}));
disp(summary); fprintf('Saved: %s\n',output);
end

function build_measurement_path(model,controller)
% Replace only controller branches; true plant feedback and logs remain.
switch controller
    case "PID", position_destinations = {'Sum/2'}; velocity_destination = '';
    case "LQI", position_destinations = {'Sum/2','Sum2/1'}; velocity_destination = 'Gain_K2/1';
    otherwise, position_destinations = {'MATLAB Function1/1'}; velocity_destination = 'MATLAB Function1/2';
end
for k = 1:numel(position_destinations)
    delete_line(model,'Demux/1',position_destinations{k});
end
if controller ~= "PID", delete_line(model,'Demux/2',velocity_destination); end
add_block('simulink/Discrete/Zero-Order Hold',[model,'/Position Sensor'], ...
    'SampleTime','sensor_period_s','Position',[1050,350,1150,390]);
if controller ~= "PID"
add_block('simulink/Math Operations/Sum',[model,'/Estimator Residual'], ...
    'Inputs','+-','Position',[1220,350,1250,390]);
add_block('simulink/Math Operations/Gain',[model,'/Estimator Rate'], ...
    'Gain','1/estimator_tau_s','Position',[1300,350,1400,390]);
add_block('simulink/Continuous/Integrator',[model,'/Estimator State'], ...
    'InitialCondition','q_initial_m','Position',[1300,450,1400,490]);
end
add_line(model,'Demux/1','Position Sensor/1','autorouting','on');
for k = 1:numel(position_destinations)
    add_line(model,'Position Sensor/1',position_destinations{k},'autorouting','on');
end
if controller ~= "PID"
add_line(model,'Position Sensor/1','Estimator Residual/1','autorouting','on');
add_line(model,'Estimator State/1','Estimator Residual/2','autorouting','on');
add_line(model,'Estimator Residual/1','Estimator Rate/1','autorouting','on');
add_line(model,'Estimator Rate/1','Estimator State/1','autorouting','on');
add_line(model,'Estimator Rate/1',velocity_destination,'autorouting','on');
end
add_log(model,'Measured Position','x_meas_out','Position Sensor/1', ...
    [1450,300,1570,330],'-1');
if controller ~= "PID"
add_log(model,'Estimated Velocity','v_hat_out','Estimator Rate/1', ...
    [1450,350,1570,380],'-1');
add_log(model,'Estimator State Log','q_out','Estimator State/1', ...
    [1450,450,1570,480],'-1');
end
add_log(model,'Sensor Samples','sensor_samples_out','Position Sensor/1', ...
    [1450,250,1570,280],'sensor_period_s');
% This stage has exactly zero noise. Later stages must add stored noise at
% sensor events; no random generation is embedded in these blocks.
end

function add_log(model,name,variable,source,position,sample_time)
add_block('simulink/Sinks/To Workspace',[model,'/',name], ...
    'VariableName',variable,'SaveFormat','Timeseries', ...
    'MaxDataPoints','inf','Decimation','1','SampleTime',sample_time, ...
    'Position',position);
add_line(model,source,[name,'/1'],'autorouting','on');
end

function checks = verify_sensor_trace(out,path,settings,initial,controller,cfg)
samples = out.sensor_samples_out;
time = samples.Time(:); values = samples.Data(:);
expected_times = path.sample_times_s;
time_pass = numel(time)==numel(expected_times);
if time_pass
    time_pass = max(abs(time-expected_times)) <= 1e-10;
end
true_position = out.x_out;
% Check solver output actually includes each scheduled sensor event.
[distance,indices] = match_times(true_position.Time(:),time);
hits_pass = all(distance<=1e-10);
value_pass = hits_pass && ...
    max(abs(values-reshape(true_position.Data(indices),[],1))) <= 1e-10;
if controller == "PID"
    x = out.x_meas_out; e = out.e_out;
    held = held_position(x.Time(:),x.Data(:),e.Time(:),settings);
    error_pass = max(abs(e.Data(:)-(cfg.test.x_reference-held)))<=1e-10;
    agreement_pass = max(abs(x.Data(:)- ...
        held_position(time,values,x.Time(:),settings)))<=1e-10;
    initial_pass = abs(values(1)-cfg.test.x_initial)<=1e-12;
    checks = table(["Sensor schedule";"Solver sensor hits";"Zero-noise samples"; ...
        "Position sample agreement";"Sensor initialization";"PID measured-error identity"], ...
        [time_pass;hits_pass;value_pass;agreement_pass;initial_pass;error_pass], ...
        'VariableNames',{'Check','Pass'});
    return;
end
q = out.q_out; v = out.v_hat_out; x = out.x_meas_out;
% Discrete position logs contain sensor hits only; continuous estimator
% logs contain additional solver hits. Reconstruct held position with a
% previous-sample lookup, never linear interpolation across sensor jumps.
[distance,q_indices] = match_times(q.Time(:),v.Time(:));
estimator_grid_pass = all(distance<=1e-10);
position_at_v = held_position(x.Time(:),x.Data(:),v.Time(:),settings);
q_at_v = reshape(q.Data(q_indices),[],1);
identity_pass = estimator_grid_pass && max(abs(v.Data(:)- ...
    (position_at_v-q_at_v)/settings.estimator_tau_s)) <= 1e-9;
initial_pass = abs(q.Data(1)-initial.q_initial_m)<=1e-12 && ...
    abs(v.Data(1))<=1e-12;
% Between sample hits the measured position must retain the previous sample.
held = held_position(time,values,x.Time(:),settings);
hold_pass = max(abs(x.Data(:)-held)) <= 1e-10;
Check = ["Sensor schedule";"Solver sensor hits";"Zero-noise samples"; ...
    "Estimator log alignment";"Estimator identity"; ...
    "Estimator initialization";"Position sample agreement"];
Pass = [time_pass;hits_pass;value_pass;estimator_grid_pass; ...
    identity_pass;initial_pass;hold_pass];
checks = table(Check,Pass);
end

function [distance,indices] = match_times(reference,query)
% Find nearest solver hits using linear storage; ties select the first hit.
reference = reference(:); query = query(:);
assert(~isempty(reference) && all(isfinite(reference)) && ...
    all(isfinite(query)) && all(diff(reference)>0), ...
    'Timestamp matching requires finite, strictly increasing reference times.');
if isequal(reference,query)
    indices = (1:numel(reference)).';
    distance = zeros(size(query));
    return;
end
if numel(reference)==1
    indices = ones(size(query));
    distance = abs(reference-query);
    return;
end
% Previous-hit indices bracket each query without an all-pairs distance array.
bounded_query = min(max(query,reference(1)),reference(end));
left = interp1(reference,(1:numel(reference)).',bounded_query,'previous');
right = min(left+1,numel(reference));
left_distance = abs(reference(left)-query);
right_distance = abs(reference(right)-query);
indices = left;
use_right = right_distance<left_distance;
indices(use_right) = right(use_right);
distance = abs(reference(indices)-query);
end

function held = held_position(time,values,query,settings)
% Snap only roundoff-scale differences near scheduled sensor events.
relative = (query-settings.start_time_s)/settings.sensor_period_s;
nearest = round(relative);
on_grid = abs(relative-nearest)<=1e-9;
query(on_grid) = settings.start_time_s+ ...
    nearest(on_grid)*settings.sensor_period_s;
assert(all(query>=time(1)-1e-10 & query<=time(end)+1e-10), ...
    'Measurement logs do not cover the estimator time interval.');
query = min(max(query,time(1)),time(end));
held = interp1(time,values,query,'previous');
assert(all(isfinite(held)), 'Held measurement reconstruction is invalid.');
end

function output = allocate_run(root)
parent = fullfile(root,'Results','Measurement','path_sensitivity_v1');
if ~isfolder(parent), mkdir(parent); end
index = 1;
while isfolder(fullfile(parent,sprintf('run_%03d',index)))
    index = index+1;
end
output = fullfile(parent,sprintf('run_%03d',index));
mkdir(output);
end

function close_if_owned(model,was_loaded)
if ~was_loaded && bdIsLoaded(model), close_system(model,0); end
end

function remove_scratch(models,scratch)
for model = models.'
    if bdIsLoaded(char(model)), close_system(char(model),0); end
end
if isfolder(scratch), rmdir(scratch,'s'); end
end
