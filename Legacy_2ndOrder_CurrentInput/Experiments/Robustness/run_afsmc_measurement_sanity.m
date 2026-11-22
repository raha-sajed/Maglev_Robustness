function report = run_afsmc_measurement_sanity(run_simulations, saved_run_folder)
%RUN_AFSMC_MEASUREMENT_SANITY Isolated zero-noise sensor-path check for AFSMC.
%   report = run_afsmc_measurement_sanity(false) prepares a temporary model.
%   report = run_afsmc_measurement_sanity(true) also runs ideal and measured
%   feedback, saving separate traces and metrics under Results/Measurement.
%   report = run_afsmc_measurement_sanity(false, saved_run_folder) rechecks
%   existing traces without rerunning simulations or allocating a new run.
% The original SLX and frozen gains are never saved or modified. The sensor
% is sampled, while the estimator and controller remain continuous-time.
% Candidate settings are not accepted until measured common gates pass.
% The sampled sensor and estimator are implemented with native Simulink
% blocks using the helper's equations; code generation of the helper itself
% is not required. No noisy campaign is run by this function.
if nargin < 1
    run_simulations = false;
end
validateattributes(run_simulations, {'logical'}, {'scalar'});
folder = fileparts(mfilename('fullpath'));
root = fileparts(fileparts(folder));
if nargin >= 2
    assert(~run_simulations, 'Saved-trace verification requires false.');
    report = verify_saved_run(saved_run_folder);
    return;
end
cfg = common_experiment_config();
scenarios = readtable(fullfile(folder,'parameter_uncertainty_scenarios.csv'), ...
    'TextType','string');
scenario = scenarios(1,:);
assert(string(scenario.ScenarioID) == "P000_NOMINAL");
settings = struct('sensor_period_s',1e-3,'estimator_tau_s',1e-2, ...
    'noise_std_m',0,'seed',1,'start_time_s',cfg.test.start_time, ...
    'stop_time_s',cfg.test.stop_time);
path = measurement_velocity_path('prepare',settings);
first = measurement_velocity_path('sample',cfg.test.x_initial,1,path);
initial = measurement_velocity_path('initialize',first.x_meas_m);

% Obtain the established nominal simulation inputs without editing source.
source = 'afsmc_robustness';
was_loaded = bdIsLoaded(source);
if was_loaded
    assert(strcmp(get_param(source,'Dirty'),'off'), ...
        'Save or close existing unsaved AFSMC model changes before running.');
end
fprintf('Loading AFSMC source model and frozen parameters...\n');
[original_input,~] = make_controller_sim_input( ...
    'AFSMC',scenario,root,folder,cfg);
source_cleanup = onCleanup(@() close_if_owned(source,was_loaded));
scratch = tempname; mkdir(scratch);
model = 'afsmc_measurement_sanity';
assert(~bdIsLoaded(model), 'Close the existing afsmc_measurement_sanity model.');
cleanup = onCleanup(@() remove_scratch(model,scratch));
copyfile(fullfile(folder,[source,'.slx']),fullfile(scratch,[model,'.slx']));
fprintf('Loading temporary AFSMC copy...\n');
load_system(fullfile(scratch,[model,'.slx']));
input = Simulink.SimulationInput(model);
for k = 1:numel(original_input.Variables)
    variable = original_input.Variables(k);
    input = input.setVariable(variable.Name,variable.Value);
end
input = input.setVariable('sensor_period_s',settings.sensor_period_s);
input = input.setVariable('estimator_tau_s',settings.estimator_tau_s);
input = input.setVariable('q_initial_m',initial.q_initial_m);
input = input.setModelParameter('SolverType',cfg.solver.type, ...
    'Solver',cfg.solver.name,'StartTime',num2str(cfg.test.start_time), ...
    'StopTime',num2str(cfg.test.stop_time),'MaxStep',cfg.solver.max_step, ...
    'RelTol',cfg.solver.rel_tol,'AbsTol',cfg.solver.abs_tol, ...
    'ReturnWorkspaceOutputs','on','SimulationMode','normal');
report = struct('settings',settings,'prepared',false,'simulated',false);
if run_simulations
    output = allocate_run(root);
    report.output_folder = output;
    save(fullfile(output,'inputs.mat'),'cfg','settings','path','scenario');
    fprintf('Running unchanged ideal-feedback AFSMC copy...\n');
    ideal_out = sim(input);
    save(fullfile(output,'ideal_trace.mat'),'ideal_out');
    ideal = calculate_common_metrics(ideal_out,'AFSMC',scenario,cfg);
    ideal_table = struct2table(ideal);
    writetable(ideal_table,fullfile(output,'ideal_metrics.csv'));
    comparison = compare_nominal_baselines(ideal_table);
    writetable(comparison,fullfile(output,'ideal_nominal_match.csv'));
    assert(comparison.NominalMatchPass, ...
        'Ideal copy did not match the retained baseline; measured run blocked.');
end

build_measurement_path(model);
report.prepared = true;
if ~run_simulations
    fprintf('AFSMC zero-noise measurement wiring prepared; no simulation run.\n');
    return;
end
fprintf('Running sampled-position AFSMC with shared velocity estimator...\n');
measured_out = sim(input);
save(fullfile(output,'measurement_trace.mat'),'measured_out');
measured = calculate_common_metrics(measured_out,'AFSMC',scenario,cfg);
measured_table = struct2table(measured);
writetable(measured_table,fullfile(output,'measurement_metrics.csv'));
checks = verify_sensor_trace(measured_out,path,settings,initial);
writetable(checks,fullfile(output,'measurement_checks.csv'));
report.simulated = true;
report.ideal_nominal_match = comparison;
report.ideal_metrics = ideal_table;
report.measurement_metrics = measured_table;
report.measurement_checks = checks;
report.accepted = comparison.NominalMatchPass && ...
    measured.CommonGatePass && all(checks.Pass);
save(fullfile(output,'report.mat'),'report');
disp(measured_table(:,{'Controller','CommonGatePass','RMSE_mm', ...
    'SteadyError_mm','MaxCurrent_A','MinCurrent_A'}));
disp(checks);
fprintf('Saved: %s\n',output);
if ~report.accepted
    warning('MeasurementSanity:CandidateFailed', ...
        'Candidate measurement path failed; do not start noise tests.');
end
end

function build_measurement_path(model)
% Replace only controller branches; true plant feedback and logs remain.
position_destinations = {'MATLAB Function1/1'};
for k = 1:numel(position_destinations)
    delete_line(model,'Demux/1',position_destinations{k});
end
delete_line(model,'Demux/2','MATLAB Function1/2');
add_block('simulink/Discrete/Zero-Order Hold',[model,'/Position Sensor'], ...
    'SampleTime','sensor_period_s','Position',[1050,350,1150,390]);
add_block('simulink/Math Operations/Sum',[model,'/Estimator Residual'], ...
    'Inputs','+-','Position',[1220,350,1250,390]);
add_block('simulink/Math Operations/Gain',[model,'/Estimator Rate'], ...
    'Gain','1/estimator_tau_s','Position',[1300,350,1400,390]);
add_block('simulink/Continuous/Integrator',[model,'/Estimator State'], ...
    'InitialCondition','q_initial_m','Position',[1300,450,1400,490]);
add_line(model,'Demux/1','Position Sensor/1','autorouting','on');
for k = 1:numel(position_destinations)
    add_line(model,'Position Sensor/1',position_destinations{k},'autorouting','on');
end
add_line(model,'Position Sensor/1','Estimator Residual/1','autorouting','on');
add_line(model,'Estimator State/1','Estimator Residual/2','autorouting','on');
add_line(model,'Estimator Residual/1','Estimator Rate/1','autorouting','on');
add_line(model,'Estimator Rate/1','Estimator State/1','autorouting','on');
add_line(model,'Estimator Rate/1','MATLAB Function1/2','autorouting','on');
add_log(model,'Measured Position','x_meas_out','Position Sensor/1', ...
    [1450,300,1570,330],'-1');
add_log(model,'Estimated Velocity','v_hat_out','Estimator Rate/1', ...
    [1450,350,1570,380],'-1');
add_log(model,'Estimator State Log','q_out','Estimator State/1', ...
    [1450,450,1570,480],'-1');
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

function checks = verify_sensor_trace(out,path,settings,initial)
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

function report = verify_saved_run(output)
validateattributes(output,{'char','string'},{'nonempty'});
data = load(fullfile(output,'inputs.mat'),'cfg','settings','path','scenario');
ideal_data = load(fullfile(output,'ideal_trace.mat'),'ideal_out');
measured_data = load(fullfile(output,'measurement_trace.mat'),'measured_out');
first = measurement_velocity_path('sample',data.cfg.test.x_initial,1,data.path);
initial = measurement_velocity_path('initialize',first.x_meas_m);
ideal = calculate_common_metrics(ideal_data.ideal_out,'AFSMC', ...
    data.scenario,data.cfg);
measured = calculate_common_metrics(measured_data.measured_out,'AFSMC', ...
    data.scenario,data.cfg);
comparison = compare_nominal_baselines(struct2table(ideal));
checks = verify_sensor_trace(measured_data.measured_out,data.path, ...
    data.settings,initial);
report = struct('settings',data.settings,'prepared',true,'simulated',true, ...
    'reverified_saved_traces',true,'output_folder',output, ...
    'ideal_nominal_match',comparison,'ideal_metrics',struct2table(ideal), ...
    'measurement_metrics',struct2table(measured),'measurement_checks',checks, ...
    'accepted',comparison.NominalMatchPass && ...
    measured.CommonGatePass && all(checks.Pass));
writetable(checks,fullfile(output,'measurement_checks.csv'));
save(fullfile(output,'report.mat'),'report');
disp(checks);
fprintf('Saved-trace acceptance: %d\n',report.accepted);
end

function output = allocate_run(root)
parent = fullfile(root,'Results','Measurement','afsmc_zero_noise_v1');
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

function remove_scratch(model,scratch)
if bdIsLoaded(model), close_system(model,0); end
if isfolder(scratch), rmdir(scratch,'s'); end
end
