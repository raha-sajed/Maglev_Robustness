function campaign=run_ekf_model_mismatch(run_evaluation,resume_folder)
%RUN_EKF_MODEL_MISMATCH Offline screening with fixed nominal EKF parameters.
% false prepares only. true reuses the original noisy nominal LQI pilot and
% evaluates at most ONE retained parameter-only trajectory. Resume with
% (true,campaign.output_folder). No models or simulations are run.
% Actual plant: nominal, m -5% / k +5%, m +5% / k -5%; observer stays nominal.
% Fixed Ts=1 ms, noise=5 um, seed=1, original Q/R/P0, tau=10 ms, 0-2 s.
% The same noise sequence is used in all cases and all three methods.
% Real velocity and actual parameters are scoring/metadata only, never EKF inputs.
% Applied current is causally sampled and held over each prediction interval.
% Different plants have different recorded ideal-feedback trajectories: changes
% versus nominal are descriptive, not a pure decomposition of model error.
% This pilot does not establish closed-loop or broad noise robustness.
if nargin<1,run_evaluation=false;end
if nargin<2,resume_folder='';end
validateattributes(run_evaluation,{'logical'},{'scalar'});
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
plan=table(["nominal";"mass_low_k_high";"mass_high_k_low"], ...
    ["C000_NOMINAL";"C005_PARAM_M_LOW_K_HIGH";"C005_PARAM_M_HIGH_K_LOW"], ...
    [1;.95;1.05],[1;1.05;.95],repmat(5e-6,3,1),ones(3,1), ...
    'VariableNames',{'CaseID','ScenarioID','MassScale','KScale','PositionNoiseStd_m','RandomSeed'});
campaign=struct('schema','ekf-model-mismatch-v1','plan',plan,'output_folder','', ...
    'completed',false,'simulations_run',0,'closed_loop_validated',false);
disp(plan);
if ~run_evaluation
    fprintf('Prepared three cases; nominal will be reused. No MAT load or simulation.\n');return;
end
pilot_folder=fullfile(root,'Results','Measurement','ekf_saved_trace_pilot_v1','run_001');
pilot_file=fullfile(pilot_folder,'ekf_pilot.mat');
pilot=bounded_load(pilot_file,{'report','samples'});report=pilot.report;
assert(strcmp(report.schema,'ekf-saved-trace-pilot-v1') && report.evaluated && ...
    report.computational_checks_pass && report.controller=="LQI" && ...
    isequaln(report.ekf_settings,maglev_ekf('settings')), ...
    'Require the original passing LQI pilot and unchanged settings.');
assert(report.ekf_settings.sample_period_s==.001 && report.first_order_tau_s==.01 && ...
    isequal(report.score_window_s,[.001 2]) && isequal(report.tail_window_s,[1.5 2]));
observer=report.ekf_settings;
assert(strcmp(report.provenance.ekf_sha256,file_hash(fullfile(root,'Experiments','Robustness','maglev_ekf.m'))) && ...
    strcmp(report.provenance.config_sha256,file_hash(fullfile(root,'Experiments','Robustness','common_experiment_config.m'))), ...
    'EKF or configuration changed since the pilot.');
selected=find(cellfun(@(s)string(s.case.CaseID)=="noise_5um",pilot.samples));
assert(isscalar(selected));nominal=pilot.samples{selected};
assert(nominal.case.RandomSeed==1 && nominal.case.PositionNoiseStd_m==5e-6);
N=numel(nominal.time_s);assert(N==2001);
stream=RandStream('mt19937ar','Seed',1);noise=5e-6*randn(stream,N,1);
assert(isequaln(noise,nominal.noise_m),'Pilot seed-1 noise realization differs.');
csv_file=fullfile(pilot_folder,'estimator_comparison.csv');
source_metrics=readtable(csv_file,'TextType','string');
nominal.case=plan(1,:);nominal_record=make_record(nominal,report,NaN,true);
verify_metrics(nominal_record.comparison,source_metrics(source_metrics.CaseID=="noise_5um",:));
source=fullfile(root,'Results','Combined','ideal_feedback_pilot_v1','run_001');
traces=fullfile(source,lower("lqi_"+plan.ScenarioID(2:3)+"_trace.mat"));
inputs=struct('schema','ekf-mismatch-inputs-v1','plan',plan,'observer',observer, ...
    'source_folder',source,'source_trace_files',traces, ...
    'provenance',struct('pilot_sha256',file_hash(pilot_file),'pilot_csv_sha256',file_hash(csv_file), ...
    'trace_sha256',[string(file_hash(traces(1)));string(file_hash(traces(2)))], ...
    'results_sha256',file_hash(fullfile(source,'all_results.csv')), ...
    'runner_sha256',file_hash([mfilename('fullpath'),'.m']), ...
    'ekf_sha256',report.provenance.ekf_sha256,'config_sha256',report.provenance.config_sha256, ...
    'matlab_version',version));
parent=fullfile(root,'Results','Measurement','ekf_model_mismatch_v1');
if isempty(resume_folder)
    n=1;while isfolder(fullfile(parent,sprintf('run_%03d',n))),n=n+1;end
    output=fullfile(parent,sprintf('run_%03d',n));mkdir(output);
    save(fullfile(output,'inputs.mat'),'inputs');save_record(output,1,nominal_record);
    fprintf('Verified and reused noisy nominal seed 1; no estimator rerun.\n');
else
    assert((ischar(resume_folder) && isrow(resume_folder)) || ...
        (isstring(resume_folder) && isscalar(resume_folder) && ~ismissing(resume_folder)));
    output=char(java.io.File(char(resume_folder)).getCanonicalPath());
    parent=char(java.io.File(parent).getCanonicalPath());
    assert(startsWith(output,[parent,filesep]),'Resume folder is outside this campaign.');
    saved=bounded_load(fullfile(output,'inputs.mat'),{'inputs'});
    assert(isequaln(saved.inputs,inputs),'Resume inputs or provenance differ.');
end
present=false(3,1);rows={};checks={};
for n=1:3
    file=record_file(output,n);present(n)=isfile(file);
    if ~present(n),continue;end
    saved=bounded_load(file,{'record'});r=saved.record;
    assert(strcmp(r.schema,'ekf-mismatch-record-v1') && isequaln(r.samples.case,plan(n,:)));
    assert(isequaln(r.samples.time_s,nominal.time_s) && isequaln(r.samples.noise_m,noise));
    expected=make_record(r.samples,report,r.checks.EKFRuntime_s,r.checks.ReusedFromPilot);
    verify_metrics(expected.comparison,r.comparison);
    assert(isequaln(r.checks,expected.checks),'Retained diagnostics mismatch.');
    rows{end+1}=r.comparison;checks{end+1}=r.checks; %#ok<AGROW>
end
assert(present(1),'Nominal checkpoint is missing.');next=find(~present,1);
if ~isempty(next)
    fprintf('Offline mismatch case: %s | observer m=%.3f kg, k=%.7g\n', ...
        plan.CaseID(next),observer.mass_kg,observer.magnetic_coefficient);
    truth=load_parameter_trace(traces(next-1),plan(next,:),source,nominal.time_s,observer);
    s=evaluate(truth,nominal.time_s,noise,plan(next,:),report);
    r=make_record(s,report,s.ekf_runtime_s,false);save_record(output,next,r);
    rows{end+1}=r.comparison;checks{end+1}=r.checks;present(next)=true;
end
campaign.output_folder=output;campaign.completed=all(present);campaign.observer_settings=observer;
campaign.comparison=vertcat(rows{:});campaign.checks=vertcat(checks{:});
campaign.computational_checks_pass=all(campaign.checks.FiniteEstimates & ...
    campaign.checks.PositiveCovarianceDiagonal & campaign.checks.FiniteInnovations);
campaign.provenance=inputs.provenance;
campaign.notes=["EKF keeps nominal mass/coefficient; actual values are metadata only."; ...
    "One seed and one noise level on three different recorded ideal-feedback paths."; ...
    "Previous applied current is sampled/held, as in the original pilot."; ...
    "Nominal checkpoint is reused; its runtime is unavailable (NaN)."; ...
    "Finite estimates and positive covariance do not certify closed-loop performance."];
write_table(campaign.comparison,fullfile(output,'estimator_comparison.csv'));
write_table(campaign.checks,fullfile(output,'mismatch_checks.csv'));
temporary=fullfile(output,'campaign.tmp.mat');save(temporary,'campaign');
movefile(temporary,fullfile(output,'campaign.mat'),'f');
disp(campaign.comparison(:,{'CaseID','Estimator','VelocityRMSE_mm_s', ...
    'TailVelocityRMSE_mm_s','TailPositionBias_um','TailVelocityBias_mm_s'}));
disp(campaign.checks);
fprintf('Recorded %d of 3 cases. Pending: %d. No simulations.\nResume folder: %s\n', ...
    sum(present),sum(~present),output);
end

function truth=load_parameter_trace(file,row,folder,times,observer)
data=bounded_load(file,{'out','case_plan','cfg'});p=data.case_plan;
assert(height(p)==1 && p.Controller=="LQI" && p.ScenarioID==row.ScenarioID && ...
    p.ScenarioRole=="parameter_control" && p.MassScale==row.MassScale && p.KScale==row.KScale && ...
    p.DisturbanceMode==0 && p.PositionNoiseStd_m==0 && strcmp(data.cfg.combined.feedback_mode,'ideal_state'));
assert(data.cfg.nominal.m==observer.mass_kg && data.cfg.nominal.k==observer.magnetic_coefficient && ...
    data.cfg.nominal.g==observer.gravity_m_s2 && ...
    isequal([data.cfg.test.x_initial;data.cfg.test.v_initial],observer.initial_state));
results=readtable(fullfile(folder,'all_results.csv'),'TextType','string');
source_row=results(results.CaseID==p.CaseID,:);
assert(height(source_row)==1 && source_row.Status=="completed" && source_row.Accepted==1, ...
    'Require a completed accepted recorded trajectory.');
out=data.out;assert(isa(out,'Simulink.SimulationOutput') && ~ismember('x_meas_out',out.who));
truth=struct('position_m',sample_signal(out,'x_out',times,'linear'), ...
    'velocity_m_s',sample_signal(out,'v_out',times,'linear'), ...
    'applied_current_A',sample_signal(out,'i_out',times,'previous'));
assert(all(sample_signal(out,'disturbance_force_out',times,'previous')==0));
assert(all(truth.position_m>=observer.operating_gap_m(1) & truth.position_m<=observer.operating_gap_m(2)) && ...
    all(truth.applied_current_A>=observer.applied_current_A(1) & truth.applied_current_A<=observer.applied_current_A(2)));
end

function s=evaluate(truth,times,noise,row,report)
cfg=report.ekf_settings;measured=truth.position_m+noise;N=numel(times);
x=zeros(N,2);Pdiag=x;innovation=zeros(N,1);variance=innovation;nis=innovation;
state=maglev_ekf('initialize',measured(1),cfg);timer=tic;
for n=1:N
    if n>1,state=maglev_ekf('step',state,measured(n),truth.applied_current_A(n-1));end
    assert(abs(state.time_s-times(n))<1e-12);
    x(n,:)=state.x.';Pdiag(n,:)=diag(state.P).';
    innovation(n)=state.diagnostics.innovation_m;variance(n)=state.diagnostics.innovation_variance_m2;
    nis(n)=state.diagnostics.normalized_innovation_squared;
end
runtime=toc(timer);tau=report.first_order_tau_s;decay=exp(-cfg.sample_period_s/tau);
v=zeros(N,1);q=measured(1);
for n=2:N,q=decay*q+(1-decay)*measured(n-1);v(n)=(measured(n)-q)/tau;end
s=struct('case',row,'time_s',times,'truth',truth,'measured_position_m',measured, ...
    'noise_m',noise,'ekf_estimate',x,'covariance_diagonal',Pdiag, ...
    'innovation_m',innovation,'innovation_variance_m2',variance,'NIS',nis, ...
    'first_order_velocity_m_s',v, ...
    'backward_difference_velocity_m_s',[NaN;diff(measured)/cfg.sample_period_s], ...
    'ekf_runtime_s',runtime);
end

function record=make_record(s,report,runtime,reused)
t=s.time_s;N=numel(t);
assert(N==2001 && isequal(size(t),[N 1]) && all(isfinite(t)) && ...
    abs(t(1))<1e-12 && abs(t(end)-2)<1e-12 && all(abs(diff(t)-.001)<1e-12));
assert(isequal(size(s.ekf_estimate),[N 2]) && isequal(size(s.covariance_diagonal),[N 2]) && ...
    all(isfinite(s.ekf_estimate(:))) && all(isfinite(s.covariance_diagonal(:))));
vectors={s.truth.position_m,s.truth.velocity_m_s,s.truth.applied_current_A, ...
    s.measured_position_m,s.noise_m,s.first_order_velocity_m_s, ...
    s.innovation_m,s.innovation_variance_m2,s.NIS};
for n=1:numel(vectors),assert(isequal(size(vectors{n}),[N 1]) && all(isfinite(vectors{n})));end
assert(max(abs(s.measured_position_m-s.truth.position_m-s.noise_m))<1e-15);
assert(isequal(size(s.backward_difference_velocity_m_s),[N 1]) && ...
    isnan(s.backward_difference_velocity_m_s(1)) && all(isfinite(s.backward_difference_velocity_m_s(2:end))));
whole=t>=report.score_window_s(1);tail=t>=report.tail_window_s(1);
position=[s.ekf_estimate(:,1),s.measured_position_m,s.measured_position_m];
velocity=[s.ekf_estimate(:,2),s.first_order_velocity_m_s,s.backward_difference_velocity_m_s];
methods=["EKF";"first_order";"backward_difference"];rows=cell(3,1);
for m=1:3
    ep=position(:,m)-s.truth.position_m;ev=velocity(:,m)-s.truth.velocity_m_s;
    row=struct('CaseID',string(s.case.CaseID),'Estimator',methods(m),'Controller',"LQI", ...
        'RandomSeed',1,'PositionNoiseStd_um',5,'MassScale',s.case.MassScale,'KScale',s.case.KScale, ...
        'PositionRMSE_mm',1000*rms_time(t(whole),ep(whole)), ...
        'VelocityRMSE_mm_s',1000*rms_time(t(whole),ev(whole)), ...
        'VelocityPeakError_mm_s',1000*max(abs(ev(whole))), ...
        'TailPositionRMSE_mm',1000*rms_time(t(tail),ep(tail)), ...
        'TailVelocityRMSE_mm_s',1000*rms_time(t(tail),ev(tail)), ...
        'TailPositionBias_um',1e6*mean_time(t(tail),ep(tail)), ...
        'TailVelocityBias_mm_s',1000*mean_time(t(tail),ev(tail)));
    rows{m}=struct2table(row);
end
limits=report.ekf_settings.operating_gap_m;
check=struct('CaseID',string(s.case.CaseID),'FiniteEstimates',all(isfinite(s.ekf_estimate(:))), ...
    'PositiveCovarianceDiagonal',all(s.covariance_diagonal(:)>0), ...
    'FiniteInnovations',all(isfinite([s.innovation_m;s.innovation_variance_m2;s.NIS])), ...
    'AllEstimatesInsideOperatingGap',all(s.ekf_estimate(:,1)>=limits(1) & s.ekf_estimate(:,1)<=limits(2)), ...
    'MeanNIS_after50ms',mean(s.NIS(t>=.05)),'EKFRuntime_s',runtime,'ReusedFromPilot',reused);
record=struct('schema','ekf-mismatch-record-v1','samples',s, ...
    'comparison',vertcat(rows{:}),'checks',struct2table(check));
end

function verify_metrics(calculated,saved)
fields={'PositionRMSE_mm','VelocityRMSE_mm_s','VelocityPeakError_mm_s', ...
    'TailPositionRMSE_mm','TailVelocityRMSE_mm_s'};
assert(height(saved)==3);
for n=1:3
    row=saved(string(saved.Estimator)==calculated.Estimator(n),:);
    assert(height(row)==1 && string(row.Controller)=="LQI" && row.RandomSeed==1 && row.PositionNoiseStd_um==5);
    a=calculated{n,fields};b=row{1,fields};
    assert(all(isfinite(b)) && all(abs(a-b)<=1e-10*max(1,abs(b))), ...
        'Retained metrics do not reproduce from saved samples.');
    if ismember('TailPositionBias_um',row.Properties.VariableNames)
        assert(abs(row.TailPositionBias_um-calculated.TailPositionBias_um(n))<1e-10 && ...
            abs(row.TailVelocityBias_mm_s-calculated.TailVelocityBias_mm_s(n))<1e-10);
    end
end
end

function values=sample_signal(out,name,times,method)
signal=out.get(name);assert(isa(signal,'timeseries'));t=signal.Time(:);y=signal.Data(:);
assert(numel(t)==numel(y) && numel(t)>=2 && numel(t)<=100000 && ...
    all(isfinite([t;y])) && all(diff(t)>0) && t(1)<=times(1) && t(end)>=times(end));
values=interp1(t,y,times,method);assert(all(isfinite(values)));
end

function value=rms_time(t,error)
value=sqrt(mean_time(t,error.^2));
end

function value=mean_time(t,value)
value=trapz(t,value)/(t(end)-t(1));
end

function data=bounded_load(file,names)
file=char(file);assert(isfile(file),'Retained file not found: %s.',file);
info=dir(file);assert(info.bytes<=8*1024^2,'MAT file exceeds 8 MiB.');
meta=whos('-file',file);assert(sum([meta.bytes])<=32*1024^2,'Decoded payload exceeds 32 MiB.');
assert(all(ismember(names,{meta.name})));data=load(file,names{:});
end

function file=record_file(folder,index)
file=fullfile(folder,sprintf('case_%03d.mat',index));
end

function save_record(folder,index,record)
file=record_file(folder,index);assert(~isfile(file),'Refusing to overwrite a retained case.');
temporary=[file,'.tmp.mat'];save(temporary,'record');movefile(temporary,file);
end

function write_table(value,file)
temporary=[file,'.tmp.csv'];writetable(value,temporary);movefile(temporary,file,'f');
end

function result=file_hash(file)
fid=fopen(char(file),'rb');assert(fid~=-1,'Cannot read provenance file.');
cleanup=onCleanup(@() fclose(fid));bytes=fread(fid,inf,'*uint8');
digest=java.security.MessageDigest.getInstance('SHA-256');digest.update(bytes);
result=lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[]));
end
