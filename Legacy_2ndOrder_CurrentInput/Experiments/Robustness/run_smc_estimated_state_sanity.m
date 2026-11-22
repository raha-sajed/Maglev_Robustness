function report = run_smc_estimated_state_sanity(run_simulations, resume_folder, omega)
%RUN_SMC_ESTIMATED_STATE_SANITY One nominal zero-noise estimated-state case.
% Controller position and velocity use the continuous estimator state pair.
% Frozen controller/plant settings are unchanged. Default omega = 400 rad/s.
% false prepares only; true reuses a matching saved ideal baseline and runs
% at most one new measurement case. No controller improvement is certified.
if nargin<1, run_simulations=false; end
validateattributes(run_simulations,{'logical'},{'scalar'});
if nargin<3, omega=400; end
validateattributes(omega,{'double'},{'real','finite','scalar','positive'});
assert(omega==400,'This bounded interface experiment uses omega = 400 rad/s.');
folder=fileparts(mfilename('fullpath')); root=fileparts(fileparts(folder));
cfg=common_experiment_config();
scenarios=readtable(fullfile(folder,'parameter_uncertainty_scenarios.csv'),'TextType','string');
scenario=scenarios(1,:); assert(string(scenario.ScenarioID)=="P000_NOMINAL");
settings=struct('sensor_period_s',0.001,'estimator_tau_s',0.01, ...
    'noise_std_m',0,'seed',1,'start_time_s',cfg.test.start_time, ...
    'stop_time_s',cfg.test.stop_time);
% tau exists only for the noise-preparation schema; the new filter uses omega.
solver=struct('max_step','2.5e-4','rel_tol','1e-9','abs_tol','1e-11');
path=measurement_velocity_path('prepare',settings);
first=measurement_velocity_path('sample',cfg.test.x_initial,1,path);
initial=continuous_velocity_estimator('initialize',first.x_meas_m);
A=[-2*omega,1;-omega^2,0]; B=[2*omega;omega^2];
for state={[0.009;0],[0.008;0.01]}
    z=state{1}; result=continuous_velocity_estimator('evaluate',0.009,z,omega);
    assert(max(abs(result.state_derivative-(A*z+B*0.009)))<1e-9);
end
resource=struct('max_run_time_s',60,'max_log_points',100000, ...
    'stop_on_position_exit',true);
provenance=input_fingerprints(root,folder);
input_mode='estimated_state';
report=struct('resource',resource,'input_mode',input_mode, ...
    'settings',settings,'omega_rad_s',omega,'solver',solver, ...
    'simulated',false,'accepted',false);
if ~run_simulations
    fprintf('Estimated-state candidate prepared: SMC, Ts=1 ms, omega=%g rad/s; no simulation.\n',omega);
    return;
end
if nargin>=2 && ~isempty(resume_folder)
    output=char(resume_folder);
    stored=load(fullfile(output,'inputs.mat'));
    assert(isequaln(stored.cfg,cfg) && isequaln(stored.settings,settings) && ...
        stored.omega==omega && isequaln(stored.solver,solver) && ...
        isfield(stored,'resource') && isequaln(stored.resource,resource) && ...
        isfield(stored,'provenance') && isequaln(stored.provenance,provenance) && ...
        isfield(stored,'input_mode') && strcmp(stored.input_mode,input_mode), ...
        'Resume configuration must match candidate inputs.');
    clear stored;
else
    parent=fullfile(root,'Results','Measurement','smc_estimated_state_v1');
    index=1;
    while isfolder(fullfile(parent,sprintf('run_%03d',index))), index=index+1; end
    output=fullfile(parent,sprintf('run_%03d',index)); mkdir(output);
end
report.output_folder=output;
save(fullfile(output,'inputs.mat'),'cfg','scenario','settings','omega','solver','path','resource','provenance','input_mode');
reference=fullfile(root,'Results','Measurement','smc_continuous_estimator_v1', ...
    'omega_400','run_001');
reference_inputs=load(fullfile(reference,'inputs.mat'),'cfg','settings','omega','solver');
assert(isequaln(reference_inputs.cfg,cfg) && isequaln(reference_inputs.settings,settings) && ...
    reference_inputs.omega==omega && isequaln(reference_inputs.solver,solver), ...
    'Retained held-position reference must match the experiment settings.');
clear reference_inputs;
source='smc_robustness'; model='smc_estimated_state_check';
assert(~bdIsLoaded(model),'Close existing candidate model before running.');
was_loaded=bdIsLoaded(source);
if was_loaded, assert(strcmp(get_param(source,'Dirty'),'off'),'Save unsaved source changes first.'); end
source_cleanup=onCleanup(@() close_source(source,was_loaded));
[original,~]=make_controller_sim_input('SMC',scenario,root,folder,cfg);
scratch=tempname; mkdir(scratch);
cleanup=onCleanup(@() remove_scratch(model,scratch));
copyfile(fullfile(folder,[source,'.slx']),fullfile(scratch,[model,'.slx']));
load_system(fullfile(scratch,[model,'.slx']));
input=Simulink.SimulationInput(model);
for k=1:numel(original.Variables)
    variable=original.Variables(k); input=input.setVariable(variable.Name,variable.Value);
end
input=input.setModelParameter('SolverType',cfg.solver.type,'Solver',cfg.solver.name, ...
    'StartTime',num2str(cfg.test.start_time),'StopTime',num2str(cfg.test.stop_time), ...
    'MaxStep',cfg.solver.max_step,'RelTol',cfg.solver.rel_tol, ...
    'AbsTol',cfg.solver.abs_tol,'ReturnWorkspaceOutputs','on','SimulationMode','normal', ...
    'TimeOut',resource.max_run_time_s,'SaveTime','off','SaveState','off', ...
    'SaveOutput','off','SignalLogging','off');
logs=find_system(model,'SearchDepth',1,'BlockType','ToWorkspace');
for k=1:numel(logs)
    set_param(logs{k},'MaxDataPoints',num2str(resource.max_log_points),'Decimation','1');
end
ideal_file=fullfile(output,'ideal_trace.mat');
fprintf('Checking ideal SMC baseline...\n');
if isfile(ideal_file)
    stored=load(ideal_file,'ideal_out'); ideal_out=stored.ideal_out; clear stored;
else
    stored=load(fullfile(reference,'ideal_trace.mat'),'ideal_out');
    ideal_out=stored.ideal_out; clear stored;
    save(ideal_file,'ideal_out');
end
ideal=calculate_common_metrics(ideal_out,'SMC',scenario,cfg); clear ideal_out;
comparison=compare_nominal_baselines(struct2table(ideal));
writetable(comparison,fullfile(output,'ideal_nominal_match.csv'));
assert(comparison.NominalMatchPass,'Ideal baseline mismatch; candidate blocked.');
build_candidate(model);
install_position_guard(model,cfg);
verify_connections(model);
input=input.setVariable('sensor_period_s',settings.sensor_period_s);
input=input.setVariable('omega',omega);
input=input.setVariable('estimator_initial',initial.state_initial);
input=input.setModelParameter('MaxStep',solver.max_step, ...
    'RelTol',solver.rel_tol,'AbsTol',solver.abs_tol);
trace_file=fullfile(output,'measurement_trace.mat'); runtime=tic;
fprintf('Checking SMC with continuous-output estimator...\n');
if isfile(trace_file)
    stored=load(trace_file,'out'); out=stored.out; clear stored;
else
    assert(~isfile(fullfile(output,'simulation_failure.mat')), ...
        'A retained simulation failure requires review; start a new run after fixing it.');
    try
        out=sim(input); save(trace_file,'out');
    catch exception
        save(fullfile(output,'simulation_failure.mat'),'exception');
        rethrow(exception);
    end
end
row=calculate_common_metrics(out,'SMC',scenario,cfg);
row.SimulationPass=row.RunCompletionPass && row.FiniteSignalsPass;
row.Runtime_s=toc(runtime); row.Status="incomplete";
if row.SimulationPass, row.Status="completed"; end
checks=verify_trace(out,path,initial,cfg);
metrics=struct2table(row);
raw=out.i_cmd_out.Data(:);
metrics.RawCurrentMin_A=min(raw); metrics.RawCurrentMax_A=max(raw);
metrics.RawCurrentFeasible=all(isfinite(raw)) && ...
    min(raw)>=cfg.test.current_min-1e-10 && max(raw)<=cfg.test.current_max+1e-10;
metrics.InputMode="estimated_state";
x=out.x_out; t=x.Time(:); e=x.Data(:)-cfg.test.x_reference;
start=cfg.test.start_time+0.9*(cfg.test.stop_time-cfg.test.start_time);
metrics.TailRMSE_mm=NaN; metrics.TailPeakAbsError_mm=NaN;
if row.RunCompletionPass && t(1)<=start && t(end)>start
    tt=unique([start;t(t>=start)]); ee=interp1(t,e,tt);
    metrics.TailRMSE_mm=1e3*sqrt(trapz(tt,ee.^2)/(tt(end)-tt(1)));
    metrics.TailPeakAbsError_mm=1e3*max(abs(ee));
end
writetable(metrics,fullfile(output,'measurement_metrics.csv'));
writetable(checks,fullfile(output,'measurement_checks.csv'));
report.simulated=true; report.accepted=row.CommonGatePass && all(checks.Pass);
report.metrics=metrics; report.checks=checks;
% Matched held-position candidate comparison is descriptive, not acceptance.
previous_metrics=readtable(fullfile(reference,'measurement_metrics.csv'));
assert(height(previous_metrics)==1,'Expected one matched reference row.');
estimator_comparison=table(["held_position_400";"estimated_state_400"], ...
    [previous_metrics.TailRMSE_mm;metrics.TailRMSE_mm], ...
    [previous_metrics.TailPeakAbsError_mm;metrics.TailPeakAbsError_mm], ...
    'VariableNames',{'InputMode','TailRMSE_mm','TailPeakAbsError_mm'});
writetable(estimator_comparison,fullfile(output,'estimator_comparison.csv'));
report.estimator_comparison=estimator_comparison; disp(estimator_comparison);
clear out;
save(fullfile(output,'report.mat'),'report');
disp(checks); fprintf('Common gates and wiring pass: %d (not an improvement certificate)\nSaved: %s\n',report.accepted,output);
end

function build_candidate(model)
delete_line(model,'Demux/1','MATLAB Function1/1');
delete_line(model,'Demux/2','MATLAB Function1/2');
add_block('simulink/Discrete/Zero-Order Hold',[model,'/Position Sensor'], ...
    'SampleTime','sensor_period_s','Position',[1050,350,1150,390]);
add_block('simulink/Continuous/State-Space',[model,'/Continuous Estimator'], ...
    'A','[-2*omega,1;-omega^2,0]','B','[2*omega;omega^2]', ...
    'C','eye(2)','D','zeros(2,1)','X0','estimator_initial', ...
    'Position',[1220,350,1360,400]);
add_block('simulink/Signal Routing/Demux',[model,'/Estimator Outputs'], ...
    'Outputs','2','Position',[1400,345,1405,415]);
add_line(model,'Demux/1','Position Sensor/1','autorouting','on');
add_line(model,'Estimator Outputs/1','MATLAB Function1/1','autorouting','on');
add_line(model,'Position Sensor/1','Continuous Estimator/1','autorouting','on');
add_line(model,'Continuous Estimator/1','Estimator Outputs/1','autorouting','on');
add_line(model,'Estimator Outputs/2','MATLAB Function1/2','autorouting','on');
add_log(model,'Measured Position','x_meas_out','Position Sensor/1','-1',300);
add_log(model,'Sensor Samples','sensor_samples_out','Position Sensor/1','sensor_period_s',250);
add_log(model,'Estimated Position','p_hat_out','Estimator Outputs/1','-1',400);
add_log(model,'Estimated Velocity','v_hat_out','Estimator Outputs/2','-1',450);
end

function add_log(model,name,variable,source,period,y)
add_block('simulink/Sinks/To Workspace',[model,'/',name], ...
    'VariableName',variable,'SaveFormat','Timeseries','MaxDataPoints','100000', ...
    'Decimation','1','SampleTime',period,'Position',[1450,y,1590,y+30]);
add_line(model,source,[name,'/1'],'autorouting','on');
end

function checks=verify_trace(out,path,initial,cfg)
samples=out.sensor_samples_out; st=samples.Time(:); sx=samples.Data(:);
schedule_pass=~isempty(st) && numel(st)<=numel(path.sample_times_s);
if schedule_pass
    schedule_pass=max(abs(st-path.sample_times_s(1:numel(st))))<=1e-10;
end
if out.x_out.Time(end)>=cfg.test.stop_time-1e-10
    schedule_pass=schedule_pass && numel(st)==numel(path.sample_times_s);
end
x=out.x_out; [distance,indices]=match_times(x.Time(:),st);
samples_pass=all(distance<=1e-10) && max(abs(sx-reshape(x.Data(indices),[],1)))<=1e-10;
p=out.p_hat_out; v=out.v_hat_out;
initial_pass=abs(p.Data(1)-initial.state_initial(1))<=1e-12 && abs(v.Data(1))<=1e-12;
s=out.s_out; t=s.Time(:);
[pdistance,pindices]=match_times(p.Time(:),t);
xm=reshape(p.Data(pindices),[],1);
[distance,indices]=match_times(v.Time(:),t);
surface_pass=all(pdistance<=1e-10) && all(distance<=1e-10) && max(abs(s.Data(:)- ...
    (reshape(v.Data(indices),[],1)+50*(xm-cfg.test.x_reference))))<=1e-9;
finite_pass=all(isfinite(p.Data(:))) && all(isfinite(v.Data(:)));
Check=["Sensor schedule";"Zero-noise samples at solver hits"; ...
    "Estimator initialization";"Controller estimated-state identity"; ...
    "Finite estimator states"];
Pass=[schedule_pass;samples_pass;initial_pass;surface_pass;finite_pass];
checks=table(Check,Pass);
end

function close_source(source,was_loaded)
if ~was_loaded && bdIsLoaded(source), close_system(source,0); end
end

function remove_scratch(model,scratch)
if bdIsLoaded(model), close_system(model,0); end
if isfolder(scratch), rmdir(scratch,'s'); end
end

function [distance,indices] = match_times(reference,query)
% Linear-storage nearest timestamp lookup. Exact grids need no search.
reference = reference(:); query = query(:);
assert(~isempty(reference) && all(isfinite(reference)) && ...
    all(diff(reference)>0) && all(isfinite(query)), ...
    'Timestamp grids must be finite; reference must increase strictly.');
if isequal(reference,query)
    indices = (1:numel(reference)).'; distance = zeros(size(query));
elseif numel(reference)==1
    indices = ones(size(query)); distance = abs(reference-query);
else
    indices = interp1(reference,(1:numel(reference)).',query,'nearest','extrap');
    distance = abs(reference(indices)-query);
end
end

function install_position_guard(model,cfg)
% Monitor true gap in the temporary model; preserve all controller connections.
% Stop after the first solver step outside the declared operating envelope.
assert(cfg.limits.position_min>0 && ...
    cfg.limits.position_min<cfg.test.x_initial && ...
    cfg.test.x_initial<cfg.limits.position_max);
names={'GapLowerLimit','GapUpperLimit'};
operators={'<','>'};
limits=[cfg.limits.position_min,cfg.limits.position_max];
for k=1:2
    constant=[model,'/',names{k}];
    comparison=[model,'/',names{k},'Exceeded'];
    add_block('simulink/Sources/Constant',constant, ...
        'Value',num2str(limits(k),17));
    add_block('simulink/Logic and Bit Operations/Relational Operator', ...
        comparison,'Operator',operators{k});
    add_line(model,'Demux/1',[names{k},'Exceeded/1'],'autorouting','on');
    add_line(model,[names{k},'/1'],[names{k},'Exceeded/2'],'autorouting','on');
end
add_block('simulink/Logic and Bit Operations/Logical Operator', ...
    [model,'/GapEnvelopeExit'],'Operator','OR','Inputs','2');
add_block('simulink/Sinks/Stop Simulation',[model,'/StopOnGapExit']);
add_line(model,'GapLowerLimitExceeded/1','GapEnvelopeExit/1','autorouting','on');
add_line(model,'GapUpperLimitExceeded/1','GapEnvelopeExit/2','autorouting','on');
add_line(model,'GapEnvelopeExit/1','StopOnGapExit/1','autorouting','on');
end

function require_connection(model,source,port,destination,input_port)
src=get_param([model,'/',source],'PortHandles');
dst=get_param([model,'/',destination],'PortHandles');
line=get_param(dst.Inport(input_port),'Line');
while line~=-1 && get_param(line,'SrcPortHandle')==-1
    line=get_param(line,'LineParent');
end
assert(line~=-1 && get_param(line,'SrcPortHandle')==src.Outport(port), ...
    'Required ideal-feedback connection changed: %s to %s.',source,destination);
end


function verify_connections(model)
require_connection(model,'Demux',1,'Position Sensor',1);
require_connection(model,'Position Sensor',1,'Continuous Estimator',1);
require_connection(model,'Continuous Estimator',1,'Estimator Outputs',1);
require_connection(model,'Estimator Outputs',1,'MATLAB Function1',1);
require_connection(model,'Estimator Outputs',2,'MATLAB Function1',2);
end

function hashes=input_fingerprints(root,folder)
files={[mfilename('fullpath'),'.m'],fullfile(folder,'smc_robustness.slx'), ...
    fullfile(root,'Controllers','SMC','smc_final.mat'), ...
    fullfile(folder,'common_experiment_config.m'), ...
    fullfile(folder,'make_controller_sim_input.m'), ...
    fullfile(folder,'continuous_velocity_estimator.m'), ...
    fullfile(folder,'measurement_velocity_path.m'), ...
    fullfile(folder,'scenario_to_plant_cfg.m'), ...
    fullfile(folder,'calculate_common_metrics.m'), ...
    fullfile(folder,'compare_nominal_baselines.m'), ...
    fullfile(folder,'parameter_uncertainty_scenarios.csv')};
hashes=cell(size(files));
for k=1:numel(files)
    file=files{k};
    fid=fopen(file,'rb'); assert(fid~=-1,'Missing input file: %s',file);
    cleanup=onCleanup(@() fclose(fid)); bytes=fread(fid,inf,'*uint8');
    digest=java.security.MessageDigest.getInstance('SHA-256');
    digest.update(bytes); raw=typecast(digest.digest(),'uint8');
    hashes{k}=lower(reshape(dec2hex(raw,2).',1,[])); clear cleanup;
end
end
