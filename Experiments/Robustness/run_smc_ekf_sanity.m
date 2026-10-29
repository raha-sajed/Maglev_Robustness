function report=run_smc_ekf_sanity(run_simulation,measurement_case)
%RUN_SMC_EKF_SANITY One bounded nominal closed-loop SMC/EKF pilot.
% (false,'noise_5um') prepares a fixed 5-um, seed-1 measurement case.
% (true,'noise_5um') requires the verified zero-noise run_002 reference and
% executes ONE noisy case. Default remains 'zero_noise'. Q/R/P0 stay fixed.
% false: deterministic timing checks only, no models/MAT loads/result folders.
% true: reuse a verified ideal baseline and run ONE new 2-s simulation.
% Both SMC state inputs are EKF posteriors, held between 1-ms sensor hits.
% Bounded APPLIED current is held on the same grid; a Unit Delay supplies
% the previous interval current to EKF. No true velocity reaches the observer.
% Original EKF Q/R/P0, plant and SMC gains remain unchanged. Zero measurement
% noise does NOT set R to zero. No performance improvement is certified.
% This file also implements its Level-2 MATLAB S-function adapter, with
% per-block discrete state (DWork), no persistent state and no code generation.
% Reference: MathWorks, Write Level-2 MATLAB S-Functions (Outputs/Update).
if nargin==1 && isa(run_simulation,'Simulink.MSFcnRunTimeBlock')
    setup_observer(run_simulation);report=[];return;
end
if nargin<1,run_simulation=false;end
validateattributes(run_simulation,{'logical'},{'scalar'});
if nargin<2,measurement_case='zero_noise';end
measurement_case=validatestring(measurement_case,{'zero_noise','noise_5um'});
noise_std=0;if strcmp(measurement_case,'noise_5um'),noise_std=5e-6;end
folder=fileparts(mfilename('fullpath'));root=fileparts(fileparts(folder));
cfg=common_experiment_config();observer=maglev_ekf('settings');
assert(observer.sample_period_s==.001 && observer.acceleration_diffusion_m2_s3==1e-4);
assert(cfg.test.start_time==0 && cfg.test.stop_time==2);
checks=check_timing(observer);
settings=struct('sensor_period_s',.001,'noise_std_m',noise_std,'seed',1, ...
    'feedback_mode','ekf_estimated_state','current_hold',true);
noise_settings=struct('sensor_period_s',.001,'estimator_tau_s',.01, ...
    'noise_std_m',noise_std,'seed',1,'start_time_s',0,'stop_time_s',2);
random_before=rng;
path=measurement_velocity_path('prepare',noise_settings);
repeat=measurement_velocity_path('prepare',noise_settings);
assert(isequaln(path,repeat) && numel(path.noise_samples_m)==2001 && ...
    isequaln(random_before,rng));
checks=[checks;table(["Reproducible saved noise sequence";"Global random stream unchanged"], ...
    true(2,1),'VariableNames',{'Check','Pass'})];
solver=struct('max_step','2.5e-4','rel_tol','1e-9','abs_tol','1e-11');
resource=struct('max_run_time_s',60,'max_log_points',100000,'stop_on_position_exit',true);
report=struct('schema','smc-ekf-sanity-v1','simulated',false,'accepted',false, ...
    'observer_settings',observer,'settings',settings,'solver',solver, ...
    'resource',resource,'adapter_checks',checks,'simulations_run',0,'measurement_case',measurement_case);
if ~run_simulation
    disp(checks);
    fprintf('Prepared SMC + EKF: nominal plant, noise=%g um, seed=1, Ts=1 ms, 2 s. No model/MAT loads or simulation.\n',1e6*noise_std);return;
end
scenarios=readtable(fullfile(folder,'parameter_uncertainty_scenarios.csv'),'TextType','string');
scenario=scenarios(1,:);assert(scenario.ScenarioID=="P000_NOMINAL");
reference=fullfile(root,'Results','Measurement','smc_continuous_estimator_v1','omega_400','run_001');
previous=bounded_load(fullfile(reference,'inputs.mat'),{'cfg'});
assert(isequaln(previous.cfg,cfg),'Retained ideal baseline configuration differs.');
previous=bounded_load(fullfile(reference,'ideal_trace.mat'),{'ideal_out'});
ideal=struct2table(calculate_common_metrics(previous.ideal_out,'SMC',scenario,cfg));clear previous;
match=compare_nominal_baselines(ideal);assert(match.NominalMatchPass && ideal.CommonGatePass, ...
    'Retained ideal baseline failed its checks.');
zero_reference=fullfile(root,'Results','Measurement','smc_ekf_sanity_v1','run_002');
zero_report=[];
if noise_std>0
    stored=bounded_load(fullfile(zero_reference,'inputs.mat'), ...
        {'cfg','observer','settings','solver','resource','provenance'});
    assert(isequaln(stored.cfg,cfg) && isequaln(stored.observer,observer) && ...
        isequaln(stored.solver,solver) && isequaln(stored.resource,resource));
    expected=settings;expected.noise_std_m=0;assert(isequaln(stored.settings,expected));
    % The runner now supports noise; all other retained dependencies must match.
    for n=2:numel(stored.provenance.files)
        assert(strcmp(hash_file(stored.provenance.files{n}),stored.provenance.sha256{n}), ...
            'A zero-noise reference dependency changed.');
    end
    stored=bounded_load(fullfile(zero_reference,'report.mat'),{'report'});
    zero_report=stored.report;assert(zero_report.simulated && zero_report.accepted && ...
        zero_report.simulations_run==1 && all(zero_report.checks.Pass));
end
files={[mfilename('fullpath'),'.m'],fullfile(folder,'maglev_ekf.m'), ...
    fullfile(folder,'smc_robustness.slx'),fullfile(root,'Controllers','SMC','smc_final.mat'), ...
    fullfile(folder,'common_experiment_config.m'),fullfile(folder,'make_controller_sim_input.m'), ...
    fullfile(folder,'scenario_to_plant_cfg.m'),fullfile(folder,'calculate_common_metrics.m'), ...
    fullfile(folder,'compare_nominal_baselines.m'),fullfile(folder,'parameter_uncertainty_scenarios.csv'), ...
    fullfile(reference,'inputs.mat'),fullfile(reference,'ideal_trace.mat'), ...
    fullfile(folder,'measurement_velocity_path.m')};
if noise_std>0
    files=[files,{fullfile(zero_reference,'inputs.mat'),fullfile(zero_reference,'report.mat')}];
end
hashes=cell(size(files));for n=1:numel(files),hashes{n}=hash_file(files{n});end
provenance=struct('files',{files},'sha256',{hashes},'matlab_version',version);
family='smc_ekf_sanity_v1';if noise_std>0,family='smc_ekf_noise_pilot_v1';end
parent=fullfile(root,'Results','Measurement',family);index=1;
while isfolder(fullfile(parent,sprintf('run_%03d',index))),index=index+1;end
output=fullfile(parent,sprintf('run_%03d',index));mkdir(output);report.output_folder=output;
save(fullfile(output,'inputs.mat'),'cfg','scenario','observer','settings','solver','resource','provenance','path');
writetable(ideal,fullfile(output,'ideal_baseline_metrics.csv'));
writetable(match,fullfile(output,'ideal_nominal_match.csv'));
source='smc_robustness';model='smc_ekf_check';
assert(~bdIsLoaded(model),'Close the existing pilot model first.');
was_loaded=bdIsLoaded(source);
if was_loaded,assert(strcmp(get_param(source,'Dirty'),'off'),'Save source changes first.');end
source_cleanup=onCleanup(@()close_source(source,was_loaded));
[original,~]=make_controller_sim_input('SMC',scenario,root,folder,cfg);
scratch=tempname;mkdir(scratch);cleanup=onCleanup(@()remove_scratch(model,scratch));
copyfile(fullfile(folder,[source,'.slx']),fullfile(scratch,[model,'.slx']));
load_system(fullfile(scratch,[model,'.slx']));
% add_block may evaluate dialog parameters immediately, before SimulationInput
% variables are applied. Populate the temporary MODEL workspace first; do not
% depend on or mutate the user's base workspace.
workspace=get_param(model,'ModelWorkspace');
for n=1:numel(original.Variables)
    variable=original.Variables(n);assignin(workspace,variable.Name,variable.Value);
end
assignin(workspace,'ekf_settings',observer);
assignin(workspace,'sensor_period_s',observer.sample_period_s);
assignin(workspace,'current_initial_A',cfg.nominal.i0);
if noise_std>0
    noise_signal=timeseries(path.noise_samples_m,path.sample_times_s);
    assignin(workspace,'sensor_noise_signal',noise_signal);
end
build_candidate(model,cfg,noise_std>0);verify_connections(model,noise_std>0);
assert(isequaln(getVariable(workspace,'ekf_settings'),observer) && ...
    getVariable(workspace,'sensor_period_s')==observer.sample_period_s && ...
    getVariable(workspace,'current_initial_A')==cfg.nominal.i0, ...
    'Temporary model settings differ from the declared pilot inputs.');
input=Simulink.SimulationInput(model);
for n=1:numel(original.Variables)
    variable=original.Variables(n);input=input.setVariable(variable.Name,variable.Value,'Workspace',model);
end
input=input.setVariable('ekf_settings',observer,'Workspace',model);
input=input.setVariable('sensor_period_s',observer.sample_period_s,'Workspace',model);
input=input.setVariable('current_initial_A',cfg.nominal.i0,'Workspace',model);
if noise_std>0,input=input.setVariable('sensor_noise_signal',noise_signal,'Workspace',model);end
input=input.setModelParameter('SolverType',cfg.solver.type,'Solver',cfg.solver.name, ...
    'StartTime','0','StopTime','2','MaxStep',solver.max_step, ...
    'RelTol',solver.rel_tol,'AbsTol',solver.abs_tol,'SimulationMode','normal', ...
    'ReturnWorkspaceOutputs','on','TimeOut',resource.max_run_time_s, ...
    'SaveTime','off','SaveState','off','SaveOutput','off','SignalLogging','off');
logs=find_system(model,'SearchDepth',1,'BlockType','ToWorkspace');
for n=1:numel(logs),set_param(logs{n},'MaxDataPoints','100000','Decimation','1');end
fprintf('Running one nominal SMC/EKF case: noise=%g um, seed=1...\n',1e6*noise_std);timer=tic;
try
    out=sim(input);runtime=toc(timer);
catch exception
    save(fullfile(output,'simulation_failure.mat'),'exception');rethrow(exception);
end
save(fullfile(output,'measurement_trace.mat'),'out');
row=calculate_common_metrics(out,'SMC',scenario,cfg);metrics=struct2table(row);
metrics.Status="incomplete";if row.RunCompletionPass && row.FiniteSignalsPass,metrics.Status="completed";end
metrics.FeedbackMode="ekf_estimated_state";metrics.PositionNoiseStd_m=noise_std;metrics.RandomSeed=1;metrics.Runtime_s=runtime;
raw=out.i_cmd_out.Data(:);
metrics.RawCurrentFeasible=all(isfinite(raw)) && min(raw)>=-1e-10 && max(raw)<=1+1e-10;
metrics.TailRMSE_mm=NaN;metrics.TailPeakAbsError_mm=NaN;
if row.RunCompletionPass
    t=out.x_out.Time(:);error=out.x_out.Data(:)-cfg.test.x_reference;
    tt=unique([1.8;t(t>=1.8)]);ee=interp1(t,error,tt);
    metrics.TailRMSE_mm=1e3*sqrt(trapz(tt,ee.^2)/(tt(end)-tt(1)));
    metrics.TailPeakAbsError_mm=1e3*max(abs(ee));
end
writetable(metrics,fullfile(output,'measurement_metrics.csv'));
% Retain the simulation even if a later diagnostic fails.
try
    [checks,estimation]=verify_trace(out,observer,cfg,path);
catch exception
    save(fullfile(output,'verification_failure.mat'),'exception');rethrow(exception);
end
metrics.DiagnosticPass=all(checks.Pass);metrics.Accepted=row.CommonGatePass && metrics.DiagnosticPass;
writetable(metrics,fullfile(output,'measurement_metrics.csv'));
writetable(checks,fullfile(output,'measurement_checks.csv'));
writetable(estimation,fullfile(output,'estimation_metrics.csv'));
report.simulated=true;report.simulations_run=1;report.accepted=metrics.Accepted;
report.metrics=metrics;report.checks=checks;report.estimation=estimation;report.provenance=provenance;
for n=1:numel(files),assert(strcmp(hash_file(files{n}),hashes{n}),'An input file changed during the pilot.');end
if noise_std>0
    report.zero_noise_comparison=table(["zero_noise";"noise_5um_seed_001"], ...
        [zero_report.metrics.RMSE_mm;metrics.RMSE_mm], ...
        [zero_report.metrics.TailRMSE_mm;metrics.TailRMSE_mm], ...
        [zero_report.metrics.CommonGatePass;metrics.CommonGatePass], ...
        [zero_report.estimation.VelocityRMSE_mm_s;estimation.VelocityRMSE_mm_s], ...
        'VariableNames',{'CaseID','TrackingRMSE_mm','TailTrackingRMSE_mm', ...
        'CommonGatePass','VelocityEstimationRMSE_mm_s'});
    writetable(report.zero_noise_comparison,fullfile(output,'zero_noise_comparison.csv'));
    disp(report.zero_noise_comparison);
end
report.notes={'One nominal case at the declared noise/seed; no mismatch or solver-refinement validation.', ...
    'Sampled state feedback and applied-current hold differ from continuous ideal feedback.', ...
    'Common gates and wiring checks are not an improvement or stability certificate.'};
save(fullfile(output,'report.mat'),'report');disp(metrics(:, ...
    {'Status','CommonGatePass','DiagnosticPass','Accepted','RMSE_mm','TailRMSE_mm','RawCurrentFeasible'}));
disp(checks);disp(estimation);
fprintf('One simulation recorded; no improvement certificate. Saved: %s\n',output);
end

function setup_observer(block)
% Outputs computes the current posterior; Update commits it once per hit.
block.NumDialogPrms=1;block.DialogPrmsTunable={'Nontunable'};
block.NumInputPorts=2;block.NumOutputPorts=1;
block.SetPreCompInpPortInfoToDynamic;block.SetPreCompOutPortInfoToDynamic;
for n=1:2
    block.InputPort(n).Dimensions=1;block.InputPort(n).DatatypeID=0;
    block.InputPort(n).Complexity='Real';block.InputPort(n).DirectFeedthrough=true;
end
block.OutputPort(1).Dimensions=2;block.OutputPort(1).DatatypeID=0;
block.OutputPort(1).Complexity='Real';
block.SampleTimes=[block.DialogPrm(1).Data.sample_period_s 0];
block.SimStateCompliance='DefaultSimState';
block.RegBlockMethod('PostPropagationSetup',@allocate_state);
block.RegBlockMethod('InitializeConditions',@initialize_state);
block.RegBlockMethod('Outputs',@observer_outputs);
block.RegBlockMethod('Update',@observer_update);
end

function allocate_state(block)
block.NumDworks=1;block.Dwork(1).Name='posterior';block.Dwork(1).Dimensions=7;
block.Dwork(1).DatatypeID=0;block.Dwork(1).Complexity='Real';
block.Dwork(1).UsedAsDiscState=true;
end

function initialize_state(block)
block.Dwork(1).Data=[zeros(6,1);-1];
end

function observer_outputs(block)
state=posterior(block);block.OutputPort(1).Data=state.x;
end

function observer_update(block)
state=posterior(block);block.Dwork(1).Data=[state.x;state.P(:);state.sample_index];
end

function state=posterior(block)
cfg=block.DialogPrm(1).Data;
state=advance_packed(block.Dwork(1).Data,block.CurrentTime, ...
    block.InputPort(1).Data,block.InputPort(2).Data,cfg);
end

function state=advance_packed(packed,time,measurement,current,cfg)
index=round(time/cfg.sample_period_s);
assert(abs(time-index*cfg.sample_period_s)<1e-10,'Observer called outside a sensor hit.');
if packed(7)<0
    assert(index==0,'Observer must initialize at t=0.');
    state=maglev_ekf('initialize',measurement,cfg);return;
end
previous=struct('schema','maglev-ekf-v1','settings',cfg,'x',packed(1:2), ...
    'P',reshape(packed(3:6),2,2),'sample_index',packed(7), ...
    'time_s',packed(7)*cfg.sample_period_s);
if index==packed(7)
    state=previous;return; % Repeated output calls do not advance the EKF.
end
assert(index==packed(7)+1,'Observer skipped or reversed a sample.');
state=maglev_ekf('step',previous,measurement,current);
end

function checks=check_timing(cfg)
y=.009;i=.32;packed=[zeros(6,1);-1];
a=advance_packed(packed,0,y,i,cfg);b=maglev_ekf('initialize',y,cfg);
assert(isequaln(a,b));packed=[a.x;a.P(:);a.sample_index];
a=advance_packed(packed,.001,.008999,i,cfg);b=maglev_ekf('step',b,.008999,i);
assert(isequaln(a,b));packed=[a.x;a.P(:);a.sample_index];
repeat=advance_packed(packed,.001,.008999,i,cfg);
assert(isequal(a.x,repeat.x) && isequal(a.P,repeat.P) && repeat.sample_index==1);
rejected=false;
try
    advance_packed(packed,.003,.008999,i,cfg);
catch
    rejected=true;
end
assert(rejected);
checks=table(["Initial correction";"Previous-current prediction";"Repeated hit does not advance"; ...
    "Skipped hit rejected"],true(4,1),'VariableNames',{'Check','Pass'});
end

function build_candidate(model,cfg,noisy)
delete_line(model,'Demux/1','MATLAB Function1/1');
delete_line(model,'Demux/2','MATLAB Function1/2');
delete_line(model,'Saturation/1','MATLAB Function/2');
% Route the original applied-current log to the current actually held at plant.
port=get_param([model,'/To Workspace2'],'PortHandles');delete_line(get_param(port.Inport,'Line'));
add_block('simulink/Discrete/Zero-Order Hold',[model,'/Position Sensor'],'SampleTime','sensor_period_s');
add_block('simulink/Discrete/Zero-Order Hold',[model,'/Applied Current Hold'],'SampleTime','sensor_period_s');
add_block('simulink/Discrete/Unit Delay',[model,'/Previous Current'], ...
    'SampleTime','sensor_period_s','InitialCondition','current_initial_A');
add_block('simulink/User-Defined Functions/Level-2 MATLAB S-Function',[model,'/EKF'], ...
    'FunctionName','run_smc_ekf_sanity','Parameters','ekf_settings');
add_block('simulink/Signal Routing/Demux',[model,'/EKF States'],'Outputs','2');
add_line(model,'Demux/1','Position Sensor/1','autorouting','on');
measurement='Position Sensor/1';
if noisy
    add_block('simulink/Sources/From Workspace',[model,'/Noise Samples'], ...
        'VariableName','sensor_noise_signal','Interpolate','off', ...
        'OutputAfterFinalValue','Holding final value','SampleTime','sensor_period_s');
    assert(strcmp(get_param([model,'/Noise Samples'],'Interpolate'),'off') && ...
        strcmp(get_param([model,'/Noise Samples'],'OutputAfterFinalValue'),'Holding final value'), ...
        'Noise must remain held, including after the final workspace sample.');
    add_block('simulink/Math Operations/Sum',[model,'/Noisy Position'],'Inputs','++');
    add_line(model,'Position Sensor/1','Noisy Position/1','autorouting','on');
    add_line(model,'Noise Samples/1','Noisy Position/2','autorouting','on');
    measurement='Noisy Position/1';
    add_log(model,'Logged Noise','noise_out','Noise Samples/1');
end
add_line(model,measurement,'EKF/1','autorouting','on');
add_line(model,'Saturation/1','Applied Current Hold/1','autorouting','on');
add_line(model,'Applied Current Hold/1','MATLAB Function/2','autorouting','on');
add_line(model,'Applied Current Hold/1','To Workspace2/1','autorouting','on');
add_line(model,'Applied Current Hold/1','Previous Current/1','autorouting','on');
add_line(model,'Previous Current/1','EKF/2','autorouting','on');
add_line(model,'EKF/1','EKF States/1','autorouting','on');
add_line(model,'EKF States/1','MATLAB Function1/1','autorouting','on');
add_line(model,'EKF States/2','MATLAB Function1/2','autorouting','on');
add_log(model,'Sensor Samples','sensor_samples_out',measurement);
add_log(model,'Measured Position','x_meas_out',measurement);
add_log(model,'Estimated Position','p_hat_out','EKF States/1');
add_log(model,'Estimated Velocity','v_hat_out','EKF States/2');
add_log(model,'Prediction Current','i_previous_out','Previous Current/1');
for n=1:2
    name=sprintf('GapLimit%d',n);operator='<';limit=cfg.limits.position_min;
    if n==2,operator='>';limit=cfg.limits.position_max;end
    add_block('simulink/Sources/Constant',[model,'/',name],'Value',num2str(limit,17));
    add_block('simulink/Logic and Bit Operations/Relational Operator',[model,'/',name,'Exceeded'],'Operator',operator);
    add_line(model,'Demux/1',[name,'Exceeded/1'],'autorouting','on');
    add_line(model,[name,'/1'],[name,'Exceeded/2'],'autorouting','on');
end
add_block('simulink/Logic and Bit Operations/Logical Operator',[model,'/GapExit'],'Operator','OR','Inputs','2');
add_block('simulink/Sinks/Stop Simulation',[model,'/StopOnGapExit']);
add_line(model,'GapLimit1Exceeded/1','GapExit/1','autorouting','on');
add_line(model,'GapLimit2Exceeded/1','GapExit/2','autorouting','on');
add_line(model,'GapExit/1','StopOnGapExit/1','autorouting','on');
end

function add_log(model,name,variable,source)
add_block('simulink/Sinks/To Workspace',[model,'/',name],'VariableName',variable, ...
    'SaveFormat','Timeseries','MaxDataPoints','100000','Decimation','1','SampleTime','sensor_period_s');
add_line(model,source,[name,'/1'],'autorouting','on');
end

function verify_connections(model,noisy)
connections={'Demux',1,'Position Sensor',1;'Position Sensor',1,'EKF',1; ...
    'Previous Current',1,'EKF',2;'Applied Current Hold',1,'Previous Current',1; ...
    'Saturation',1,'Applied Current Hold',1;'Applied Current Hold',1,'MATLAB Function',2; ...
    'EKF',1,'EKF States',1;'EKF States',1,'MATLAB Function1',1; ...
    'EKF States',2,'MATLAB Function1',2;'Applied Current Hold',1,'To Workspace2',1};
if noisy
    connections{2,1}='Noisy Position';
    connections=[connections;{'Position Sensor',1,'Noisy Position',1; ...
        'Noise Samples',1,'Noisy Position',2}];
end
for n=1:size(connections,1)
    src=get_param([model,'/',connections{n,1}],'PortHandles');
    dst=get_param([model,'/',connections{n,3}],'PortHandles');
    line=get_param(dst.Inport(connections{n,4}),'Line');
    assert(line~=-1 && get_param(line,'SrcPortHandle')==src.Outport(connections{n,2}), ...
        'Candidate wiring differs from its declared timing contract.');
end
end

function [checks,estimation]=verify_trace(out,observer,cfg,path)
sensor=out.sensor_samples_out;t=sensor.Time(:);y=sensor.Data(:);N=numel(t);
assert(N>=2 && N<=2001 && all(abs(t-(0:N-1)'*.001)<1e-10));
position=at_samples(out.p_hat_out,t);velocity=at_samples(out.v_hat_out,t);
current=at_samples(out.i_out,t);previous=at_samples(out.i_previous_out,t);
true_position=at_samples(out.x_out,t);true_velocity=at_samples(out.v_out,t);
current_pass=abs(previous(1)-cfg.nominal.i0)<1e-12 && max(abs(previous(2:end)-current(1:end-1)))<1e-10;
noise=path.noise_samples_m(1:N);
sensor_pass=max(abs(y-true_position-noise))<1e-10;
noise_pass=true;
if path.settings.noise_std_m>0
    logged_noise=at_samples(out.noise_out,t);
    noise_pass=max(abs(logged_noise-noise))<1e-15;
end
state=maglev_ekf('initialize',y(1),observer);estimate=zeros(N,2);estimate(1,:)=state.x.';
positive=true;
for n=2:N
    state=maglev_ekf('step',state,y(n),previous(n));estimate(n,:)=state.x.';
    [~,flag]=chol(state.P);positive=positive && flag==0;
end
identity_pass=max(abs(estimate(:,1)-position))<1e-10 && max(abs(estimate(:,2)-velocity))<1e-9;
st=out.s_out.Time(:);p=at_samples(out.p_hat_out,st,true);v=at_samples(out.v_hat_out,st,true);
surface_pass=max(abs(out.s_out.Data(:)-(v+50*(p-cfg.test.x_reference))))<1e-9;
finite_pass=all(isfinite([position;velocity;previous])) && positive;
complete=numel(t)==2001 && abs(out.x_out.Time(end)-2)<1e-8;
checks=table(["Sensor schedule and completion";"Measured position equals true position plus declared noise";"Saved noise sequence identity"; ...
    "Previous applied current identity";"EKF replay identity"; ...
    "Controller estimated-state identity";"Finite estimates and positive covariance"], ...
    [complete;sensor_pass;noise_pass;current_pass;identity_pass;surface_pass;finite_pass], ...
    'VariableNames',{'Check','Pass'});
keep=t>=.001;ep=position-true_position;ev=velocity-true_velocity;
estimation=table(1e3*sqrt(trapz(t(keep),ep(keep).^2)/(t(end)-t(find(keep,1)))), ...
    1e3*sqrt(trapz(t(keep),ev(keep).^2)/(t(end)-t(find(keep,1)))), ...
    1e3*max(abs(ev(keep))), ...
    'VariableNames',{'PositionRMSE_mm','VelocityRMSE_mm_s','VelocityPeakError_mm_s'});
end

function values=at_samples(signal,t,held)
if nargin<3,held=false;end
st=signal.Time(:);data=signal.Data(:);
assert(numel(st)<=100000 && all(diff(st)>0) && all(isfinite(st)) && all(isfinite(data)));
if held
    values=interp1(st,data,t,'previous','extrap');return;
end
indices=interp1(st,(1:numel(st))',t,'nearest','extrap');
assert(all(abs(st(indices)-t)<1e-10),'Required sensor hit missing from log.');
values=data(indices);
end

function data=bounded_load(file,names)
info=dir(file);assert(~isempty(info) && info.bytes<=16*1024^2,'Missing or oversized reference.');
meta=whos('-file',file);assert(sum([meta.bytes])<=128*1024^2,'Oversized reference payload.');
data=load(file,names{:});
end

function hash=hash_file(file)
fid=fopen(file,'rb');assert(fid~=-1,'Missing input: %s',file);
cleanup=onCleanup(@()fclose(fid));
bytes=fread(fid,inf,'*uint8');digest=java.security.MessageDigest.getInstance('SHA-256');
digest.update(bytes);hash=lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[]));
end

function close_source(source,was_loaded)
if ~was_loaded && bdIsLoaded(source),close_system(source,0);end
end

function remove_scratch(model,scratch)
if bdIsLoaded(model),close_system(model,0);end
if isfolder(scratch),rmdir(scratch,'s');end
end
