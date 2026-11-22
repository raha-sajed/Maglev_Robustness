function report = run_smc_continuous_estimator_sanity(run_simulations, resume_folder, omega)
%RUN_SMC_CONTINUOUS_ESTIMATOR_SANITY One zero-noise candidate case, default omega=200.
% false validates estimator matrices and inputs only, with no model loading.
% true runs one ideal baseline check and one measured SMC case. Optional
% resume_folder reuses matching saved traces. Original models/gains stay fixed.
% Working timestamp arrays use linear storage. No all-pairs matrices are made.
% This is an initial candidate check, not solver/noise validation.
% Use (true, [], 400) for one faster candidate; results are kept separately.
% Supported screening frequencies: 100, 200 and 400 rad/s.
if nargin<1, run_simulations=false; end
validateattributes(run_simulations,{'logical'},{'scalar'});
if nargin<3, omega=200; end
validateattributes(omega,{'double'},{'real','finite','scalar','positive'});
assert(ismember(omega,[100,200,400]),'Use a declared candidate frequency.');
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
report=struct('settings',settings,'omega_rad_s',omega,'solver',solver, ...
    'simulated',false,'accepted',false);
if ~run_simulations
    fprintf('Candidate prepared: SMC, Ts=1 ms, omega=%g rad/s; no simulation.\n',omega);
    return;
end
if nargin>=2 && ~isempty(resume_folder)
    output=char(resume_folder);
    stored=load(fullfile(output,'inputs.mat'));
    assert(isequaln(stored.cfg,cfg) && isequaln(stored.settings,settings) && ...
        stored.omega==omega && isequaln(stored.solver,solver), ...
        'Resume configuration must match candidate inputs.');
    clear stored;
else
    parent=fullfile(root,'Results','Measurement','smc_continuous_estimator_v1');
    if omega~=200, parent=fullfile(parent,sprintf('omega_%g',omega)); end
    index=1;
    while isfolder(fullfile(parent,sprintf('run_%03d',index))), index=index+1; end
    output=fullfile(parent,sprintf('run_%03d',index)); mkdir(output);
end
report.output_folder=output;
save(fullfile(output,'inputs.mat'),'cfg','scenario','settings','omega','solver','path');
source='smc_robustness'; model='smc_continuous_estimator_check';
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
    'AbsTol',cfg.solver.abs_tol,'ReturnWorkspaceOutputs','on','SimulationMode','normal');
ideal_file=fullfile(output,'ideal_trace.mat');
fprintf('Checking ideal SMC baseline...\n');
if isfile(ideal_file)
    stored=load(ideal_file,'ideal_out'); ideal_out=stored.ideal_out; clear stored;
else
    ideal_out=sim(input); save(ideal_file,'ideal_out');
end
ideal=calculate_common_metrics(ideal_out,'SMC',scenario,cfg); clear ideal_out;
comparison=compare_nominal_baselines(struct2table(ideal));
writetable(comparison,fullfile(output,'ideal_nominal_match.csv'));
assert(comparison.NominalMatchPass,'Ideal baseline mismatch; candidate blocked.');
build_candidate(model);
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
    out=sim(input); save(trace_file,'out');
end
row=calculate_common_metrics(out,'SMC',scenario,cfg);
row.SimulationPass=row.RunCompletionPass && row.FiniteSignalsPass;
row.Runtime_s=toc(runtime); row.Status="completed";
checks=verify_trace(out,path,settings,initial,cfg);
metrics=struct2table(row);
x=out.x_out; t=x.Time(:); e=x.Data(:)-cfg.test.x_reference;
start=cfg.test.start_time+0.9*(cfg.test.stop_time-cfg.test.start_time);
tt=unique([start;t(t>=start)]); ee=interp1(t,e,tt);
metrics.TailRMSE_mm=1e3*sqrt(trapz(tt,ee.^2)/(tt(end)-tt(1)));
metrics.TailPeakAbsError_mm=1e3*max(abs(ee));
writetable(metrics,fullfile(output,'measurement_metrics.csv'));
writetable(checks,fullfile(output,'measurement_checks.csv'));
report.simulated=true; report.accepted=row.CommonGatePass && all(checks.Pass);
report.metrics=metrics; report.checks=checks;
% Show existing first-order reference descriptively; no automatic selection.
baseline_file=fullfile(root,'Results','Measurement','velocity_isolation_v1', ...
    'run_001','all_results.csv');
if isfile(baseline_file)
    baseline=readtable(baseline_file,'TextType','string');
    baseline=baseline(baseline.Controller=="SMC" & ...
        baseline.FeedbackMode=="estimated_velocity",:);
    assert(height(baseline)==1,'Expected one first-order SMC reference.');
    estimator_comparison=table(["first_order";"continuous_output_"+string(omega)], ...
        [baseline.TailRMSE_mm;metrics.TailRMSE_mm], ...
        [baseline.TailPeakAbsError_mm;metrics.TailPeakAbsError_mm], ...
        'VariableNames',{'Estimator','TailRMSE_mm','TailPeakAbsError_mm'});
    if omega~=200
        previous=fullfile(root,'Results','Measurement', ...
            'smc_continuous_estimator_v1','run_001');
        if isfile(fullfile(previous,'measurement_metrics.csv')) && ...
                isfile(fullfile(previous,'inputs.mat'))
            previous_inputs=load(fullfile(previous,'inputs.mat'),'cfg','settings','solver','omega');
            assert(previous_inputs.omega==200 && isequaln(previous_inputs.cfg,cfg) && ...
                isequaln(previous_inputs.settings,settings) && isequaln(previous_inputs.solver,solver), ...
                'The 200 rad/s reference must have matching experiment inputs.');
            previous_metrics=readtable(fullfile(previous,'measurement_metrics.csv'));
            assert(height(previous_metrics)==1,'Expected one 200 rad/s reference row.');
            middle=table("continuous_output_200",previous_metrics.TailRMSE_mm, ...
                previous_metrics.TailPeakAbsError_mm, ...
                'VariableNames',{'Estimator','TailRMSE_mm','TailPeakAbsError_mm'});
            estimator_comparison=[estimator_comparison(1,:);middle;estimator_comparison(2,:)];
        end
    end
    writetable(estimator_comparison,fullfile(output,'estimator_comparison.csv'));
    report.estimator_comparison=estimator_comparison; disp(estimator_comparison);
end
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
add_line(model,'Position Sensor/1','MATLAB Function1/1','autorouting','on');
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
    'VariableName',variable,'SaveFormat','Timeseries','MaxDataPoints','inf', ...
    'Decimation','1','SampleTime',period,'Position',[1450,y,1590,y+30]);
add_line(model,source,[name,'/1'],'autorouting','on');
end

function checks=verify_trace(out,path,settings,initial,cfg)
samples=out.sensor_samples_out; st=samples.Time(:); sx=samples.Data(:);
schedule_pass=numel(st)==numel(path.sample_times_s);
if schedule_pass, schedule_pass=max(abs(st-path.sample_times_s))<=1e-10; end
x=out.x_out; [distance,indices]=match_times(x.Time(:),st);
samples_pass=all(distance<=1e-10) && max(abs(sx-reshape(x.Data(indices),[],1)))<=1e-10;
p=out.p_hat_out; v=out.v_hat_out;
initial_pass=abs(p.Data(1)-initial.state_initial(1))<=1e-12 && abs(v.Data(1))<=1e-12;
s=out.s_out; t=s.Time(:);
xm=held_position(st,sx,t,settings);
[distance,indices]=match_times(v.Time(:),t);
surface_pass=all(distance<=1e-10) && max(abs(s.Data(:)- ...
    (reshape(v.Data(indices),[],1)+50*(xm-cfg.test.x_reference))))<=1e-9;
finite_pass=all(isfinite(p.Data(:))) && all(isfinite(v.Data(:)));
Check=["Sensor schedule";"Zero-noise samples at solver hits"; ...
    "Estimator initialization";"Controller estimated-velocity identity"; ...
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
