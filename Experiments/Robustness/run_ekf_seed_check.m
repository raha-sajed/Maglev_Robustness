function campaign=run_ekf_seed_check(run_evaluation,resume_folder)
%RUN_EKF_SEED_CHECK Five fixed seeds on the retained nominal EKF replay path.
% campaign=run_ekf_seed_check(false) prepares only; no MAT loads or writes.
% campaign=run_ekf_seed_check(true) imports verified seed 1 from the pilot and
% evaluates at most ONE new seed. Resume with (true,campaign.output_folder).
% ('recheck',folder) verifies and summarizes saved seeds without new estimates.
% Fixed 5-um Gaussian noise, Ts=1 ms, original Q/R/P0 and tau=10 ms.
% All methods share each seed's measurements and the same truth/current path.
% True velocity is scoring data only. No simulations or controller changes.
% One trajectory and five seeds provide descriptive repeatability evidence,
% not broad noise robustness, statistical significance or closed-loop proof.
if nargin<1,run_evaluation=false;end
if nargin<2,resume_folder='';end
recheck=(ischar(run_evaluation) || isstring(run_evaluation)) && ...
    isscalar(string(run_evaluation)) && strcmp(run_evaluation,'recheck');
if recheck
    assert(~isempty(resume_folder),'Recheck requires an existing campaign folder.');
    run_evaluation=true;
end
validateattributes(run_evaluation,{'logical'},{'scalar'});
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
plan=table(compose("noise_5um_seed_%03d",(1:5).'),(1:5).',repmat(5e-6,5,1), ...
    'VariableNames',{'CaseID','RandomSeed','PositionNoiseStd_m'});
campaign=struct('schema','ekf-seed-check-v1','plan',plan,'output_folder','', ...
    'completed',false,'simulations_run',0,'closed_loop_validated',false);
disp(plan);
if ~run_evaluation
    fprintf('Prepared five seeds; seed 1 will be reused. No MAT loaded or simulation run.\n');return;
end
source=fullfile(root,'Results','Measurement','ekf_saved_trace_pilot_v1','run_001');
pilot_file=fullfile(source,'ekf_pilot.mat');
pilot=bounded_load(pilot_file,{'report','samples'});report=pilot.report;
assert(strcmp(report.schema,'ekf-saved-trace-pilot-v1') && report.evaluated && ...
    report.computational_checks_pass && ~report.closed_loop_validated && ...
    isequaln(report.ekf_settings,maglev_ekf('settings')) && numel(pilot.samples)==2, ...
    'Expected the passing original pilot with unchanged EKF settings.');
assert(report.ekf_settings.sample_period_s==.001 && ...
    report.first_order_tau_s==.01 && isequal(report.score_window_s,[.001 2]) && ...
    isequal(report.tail_window_s,[1.5 2]),'Pilot scoring/timing differs from this protocol.');
assert(strcmp(report.provenance.ekf_sha256, ...
    file_hash(fullfile(root,'Experiments','Robustness','maglev_ekf.m'))) && ...
    strcmp(report.provenance.config_sha256, ...
    file_hash(fullfile(root,'Experiments','Robustness','common_experiment_config.m'))), ...
    'EKF/configuration changed since the pilot; do not mix versions.');
source_rows=readtable(fullfile(source,'estimator_comparison.csv'),'TextType','string');
selected=find(cellfun(@(s)string(s.case.CaseID)=="noise_5um",pilot.samples));
assert(isscalar(selected),'Expected exactly one saved noisy seed-1 sample set.');
first=pilot.samples{selected};validate_samples(first,report);
assert(first.case.RandomSeed==1 && first.case.PositionNoiseStd_m==5e-6);
assert(max(abs(first.measured_position_m-first.truth.position_m-first.noise_m))<1e-15);
assert(isequaln(first.noise_m,draw_noise(1,numel(first.time_s))), ...
    'Seed-1 measurement realization differs from this protocol.');
verified=score_samples(first,report);
verify_rows(verified,source_rows(source_rows.CaseID=="noise_5um",:));
inputs=struct('schema','ekf-seed-inputs-v1','plan',plan,'settings',report.ekf_settings, ...
    'controller',report.controller,'score_window_s',report.score_window_s, ...
    'tail_window_s',report.tail_window_s,'first_order_tau_s',report.first_order_tau_s, ...
    'provenance',struct('pilot_sha256',file_hash(pilot_file), ...
    'pilot_csv_sha256',file_hash(fullfile(source,'estimator_comparison.csv')), ...
    'runner_sha256',file_hash([mfilename('fullpath'),'.m']), ...
    'ekf_sha256',report.provenance.ekf_sha256,'config_sha256',report.provenance.config_sha256, ...
    'matlab_version',version));
parent=fullfile(root,'Results','Measurement','ekf_seed_check_v1');
if isempty(resume_folder)
    n=1;while isfolder(fullfile(parent,sprintf('run_%03d',n))),n=n+1;end
    output=fullfile(parent,sprintf('run_%03d',n));mkdir(output);
    save(fullfile(output,'inputs.mat'),'inputs');
    execution_provenance=inputs.provenance;
    first.case=plan(1,:);record=make_record(first,report,NaN,true);
    save_record(output,1,record);
    fprintf('Reused and verified seed 1 from the original pilot; no estimator rerun.\n');
else
    assert((ischar(resume_folder) && isrow(resume_folder)) || ...
        (isstring(resume_folder) && isscalar(resume_folder) && ~ismissing(resume_folder)));
    output=char(java.io.File(char(resume_folder)).getCanonicalPath());
    parent=char(java.io.File(parent).getCanonicalPath());
    assert(startsWith(output,[parent,filesep]),'Resume folder is outside this campaign.');
    previous=bounded_load(fullfile(output,'inputs.mat'),{'inputs'});
    execution_provenance=previous.inputs.provenance;
    validate_resume_inputs(previous.inputs,inputs);
end
% Importing seed 1 is not new computation. Each call evaluates at most one seed.
present=false(5,1);for n=1:5,present(n)=isfile(record_file(output,n));end
assert(present(1),'Verified seed-1 checkpoint is missing; use a new campaign folder.');
comparisons=cell(sum(present),1);checks=comparisons;index=0;
for n=find(present).'
    saved=bounded_load(record_file(output,n),{'record'});record=saved.record;
    record.samples.case=normalize_text_columns(record.samples.case);
    record.comparison=normalize_text_columns(record.comparison);
    record.checks=normalize_text_columns(record.checks);
    assert(strcmp(record.schema,'ekf-seed-record-v1') && isequaln(record.samples.case,plan(n,:)));
    validate_samples(record.samples,report);
    assert(isequaln(record.samples.time_s,first.time_s) && ...
        isequaln(record.samples.truth,first.truth),'Saved seed has a different trajectory.');
    assert(isequaln(record.samples.noise_m,draw_noise(plan.RandomSeed(n),numel(first.time_s))) && ...
        max(abs(record.samples.measured_position_m-first.truth.position_m-record.samples.noise_m))<1e-15);
    verify_rows(score_samples(record.samples,report),record.comparison);
    expected_record=make_record(record.samples,report,record.checks.EKFRuntime_s, ...
        record.checks.ReusedFromPilot);
    assert(isequaln(record.checks,expected_record.checks),'Saved computational diagnostics differ.');
    index=index+1;comparisons{index}=record.comparison;checks{index}=record.checks;
end
% Verify every retained checkpoint BEFORE any new estimator computation.
next=find(~present,1);
if ~recheck && ~isempty(next)
    seed=plan.RandomSeed(next);fprintf('Offline seed check: seed %d of 5\n',seed);
    s=evaluate_seed(seed,first,report);s.case=plan(next,:);
    record=make_record(s,report,s.ekf_runtime_s,false);
    save_record(output,next,record);present(next)=true;
    comparisons{end+1}=record.comparison;checks{end+1}=record.checks;
end
campaign.output_folder=output;campaign.completed=all(present);
campaign.execution_provenance=execution_provenance;
campaign.analysis_runner_sha256=inputs.provenance.runner_sha256;
campaign.inputs_sha256=file_hash(fullfile(output,'inputs.mat'));
campaign.comparison=vertcat(comparisons{:});campaign.checks=vertcat(checks{:});
[campaign.paired,campaign.summary]=summarize(campaign.comparison);
campaign.computational_checks_pass=all(campaign.checks.FiniteEstimates & ...
    campaign.checks.PositiveCovarianceDiagonal & campaign.checks.FiniteInnovations);
campaign.notes=["Five seeds, one nominal trajectory and one synthetic noise level."; ...
    "EKF and first-order settings remain frozen at original pilot values."; ...
    "Previous sampled applied current is held for each EKF interval."; ...
    "Seed 1 is reused, not an additional independent observation."; ...
    "Zero runtime is not inferred for reused seed 1; runtime is recorded as NaN."; ...
    "Paired gains and descriptive summaries do not certify closed-loop robustness."];
write_table(campaign.comparison,fullfile(output,'estimator_comparison.csv'));
write_table(campaign.checks,fullfile(output,'seed_checks.csv'));
write_table(campaign.paired,fullfile(output,'paired_comparison.csv'));
write_table(campaign.summary,fullfile(output,'seed_summary.csv'));
temporary=fullfile(output,'campaign.tmp.mat');save(temporary,'campaign');
movefile(temporary,fullfile(output,'campaign.mat'),'f');
disp(campaign.paired);
if recheck
    fprintf('Rechecked %d saved seeds; no estimator rerun. Pending: %d\n',sum(present),sum(~present));
elseif campaign.completed
    disp(campaign.summary);fprintf('Five seeds recorded; descriptive evidence only.\n');
else
    fprintf('Paused after at most one new seed. Pending: %d\n',sum(~present));
end
fprintf('No simulation. Resume folder: %s\n',output);
end

function s=evaluate_seed(seed,first,report)
cfg=report.ekf_settings;t=first.time_s;N=numel(t);
noise=draw_noise(seed,N);measured=first.truth.position_m+noise;
x=zeros(N,2);Pdiag=x;nis=zeros(N,1);innovations=nis;variances=nis;inside=false(N,1);
state=maglev_ekf('initialize',measured(1),cfg);timer=tic;
for n=1:N
    if n>1,state=maglev_ekf('step',state,measured(n),first.truth.applied_current_A(n-1));end
    assert(abs(state.time_s-t(n))<1e-12,'EKF time grid mismatch.');
    x(n,:)=state.x.';Pdiag(n,:)=diag(state.P).';
    nis(n)=state.diagnostics.normalized_innovation_squared;
    innovations(n)=state.diagnostics.innovation_m;variances(n)=state.diagnostics.innovation_variance_m2;
    inside(n)=state.diagnostics.inside_operating_gap;
end
runtime=toc(timer);tau=report.first_order_tau_s;decay=exp(-cfg.sample_period_s/tau);
velocity=zeros(N,1);q=measured(1);
for n=2:N
    q=decay*q+(1-decay)*measured(n-1);velocity(n)=(measured(n)-q)/tau;
end
s=struct('case',table(),'time_s',t,'truth',first.truth,'measured_position_m',measured, ...
    'noise_m',noise,'ekf_estimate',x,'covariance_diagonal',Pdiag,'NIS',nis, ...
    'innovation_m',innovations,'innovation_variance_m2',variances, ...
    'first_order_velocity_m_s',velocity, ...
    'backward_difference_velocity_m_s',[NaN;diff(measured)/cfg.sample_period_s], ...
    'inside_operating_gap',inside,'ekf_runtime_s',runtime);
end

function record=make_record(s,report,runtime,reused)
validate_samples(s,report);estimate=s.ekf_estimate;P=s.covariance_diagonal;
limits=report.ekf_settings.operating_gap_m;
check=struct('CaseID',string(s.case.CaseID),'RandomSeed',s.case.RandomSeed, ...
    'FiniteEstimates',all(isfinite(estimate(:))),'PositiveCovarianceDiagonal',all(P(:)>0), ...
    'FiniteInnovations',all(isfinite([s.innovation_m;s.innovation_variance_m2;s.NIS])), ...
    'AllEstimatesInsideOperatingGap',all(estimate(:,1)>=limits(1) & estimate(:,1)<=limits(2)), ...
    'MeanNIS_after50ms',mean(s.NIS(s.time_s>=.05)),'EKFRuntime_s',runtime, ...
    'ReusedFromPilot',reused);
record=struct('schema','ekf-seed-record-v1','samples',s, ...
    'comparison',score_samples(s,report),'checks',struct2table(check));
end

function rows=score_samples(s,report)
t=s.time_s;whole=t>=report.score_window_s(1);tail=t>=report.tail_window_s(1);
position=[s.ekf_estimate(:,1),s.measured_position_m,s.measured_position_m];
velocity=[s.ekf_estimate(:,2),s.first_order_velocity_m_s,s.backward_difference_velocity_m_s];
methods=["EKF";"first_order";"backward_difference"];rows=cell(3,1);
for m=1:3
    ep=position(:,m)-s.truth.position_m;ev=velocity(:,m)-s.truth.velocity_m_s;
    row=struct('CaseID',string(s.case.CaseID),'Controller',report.controller,'Estimator',methods(m), ...
        'RandomSeed',s.case.RandomSeed,'PositionNoiseStd_um',1e6*s.case.PositionNoiseStd_m, ...
        'PositionRMSE_mm',1000*rms_time(t(whole),ep(whole)), ...
        'VelocityRMSE_mm_s',1000*rms_time(t(whole),ev(whole)), ...
        'VelocityPeakError_mm_s',1000*max(abs(ev(whole))), ...
        'TailPositionRMSE_mm',1000*rms_time(t(tail),ep(tail)), ...
        'TailVelocityRMSE_mm_s',1000*rms_time(t(tail),ev(tail)));
    rows{m}=struct2table(row);
end
rows=vertcat(rows{:});
end

function [paired,summary]=summarize(rows)
seeds=unique(rows.RandomSeed);parts=cell(numel(seeds),1);
for n=1:numel(seeds)
    r=rows(rows.RandomSeed==seeds(n),:);
    ekf=r(r.Estimator=="EKF",:);first=r(r.Estimator=="first_order",:);
    raw=r(r.Estimator=="backward_difference",:);
    assert(height(ekf)==1 && height(first)==1 && height(raw)==1);
    row=struct('RandomSeed',seeds(n),'EKFVelocityRMSE_mm_s',ekf.VelocityRMSE_mm_s, ...
        'FirstOrderVelocityRMSE_mm_s',first.VelocityRMSE_mm_s, ...
        'RawVelocityRMSE_mm_s',raw.VelocityRMSE_mm_s, ...
        'VelocityReductionVsFirstOrder_pct',100*(1-ekf.VelocityRMSE_mm_s/first.VelocityRMSE_mm_s), ...
        'EKFTailVelocityRMSE_mm_s',ekf.TailVelocityRMSE_mm_s, ...
        'FirstOrderTailVelocityRMSE_mm_s',first.TailVelocityRMSE_mm_s, ...
        'EKFWholeVelocityBetter',ekf.VelocityRMSE_mm_s<first.VelocityRMSE_mm_s, ...
        'EKFTailVelocityBetter',ekf.TailVelocityRMSE_mm_s<first.TailVelocityRMSE_mm_s);
    parts{n}=struct2table(row);
end
paired=vertcat(parts{:});methods=["EKF";"first_order";"backward_difference"];
parts=cell(3,1);
for m=1:3
    r=rows(rows.Estimator==methods(m),:);
    row=struct('Estimator',methods(m),'SeedCount',height(r), ...
        'MeanPositionRMSE_mm',mean(r.PositionRMSE_mm), ...
        'MeanVelocityRMSE_mm_s',mean(r.VelocityRMSE_mm_s), ...
        'MinVelocityRMSE_mm_s',min(r.VelocityRMSE_mm_s), ...
        'MaxVelocityRMSE_mm_s',max(r.VelocityRMSE_mm_s), ...
        'MeanTailVelocityRMSE_mm_s',mean(r.TailVelocityRMSE_mm_s));
    parts{m}=struct2table(row);
end
summary=vertcat(parts{:});
end

function validate_samples(s,report)
N=numel(s.time_s);assert(N==report.sample_count && N<=10001 && ...
    isequal(size(s.time_s),[N 1]) && all(isfinite(s.time_s)) && ...
    all(diff(s.time_s)>0) && abs(s.time_s(1))<1e-12 && abs(s.time_s(end)-2)<1e-12 && ...
    all(abs(diff(s.time_s)-report.ekf_settings.sample_period_s)<1e-12));
assert(isequal(size(s.ekf_estimate),[N 2]) && isequal(size(s.covariance_diagonal),[N 2]) && ...
    all(isfinite(s.ekf_estimate(:))) && all(isfinite(s.covariance_diagonal(:))));
vectors={s.truth.position_m,s.truth.velocity_m_s,s.truth.applied_current_A, ...
    s.measured_position_m,s.noise_m,s.first_order_velocity_m_s, ...
    s.innovation_m,s.innovation_variance_m2,s.NIS};
for n=1:numel(vectors),assert(isequal(size(vectors{n}),[N 1]) && all(isfinite(vectors{n})));end
assert(isequal(size(s.backward_difference_velocity_m_s),[N 1]) && ...
    isnan(s.backward_difference_velocity_m_s(1)) && all(isfinite(s.backward_difference_velocity_m_s(2:end))));
end

function verify_rows(calculated,saved)
calculated=normalize_text_columns(calculated);saved=normalize_text_columns(saved);
fields={'PositionRMSE_mm','VelocityRMSE_mm_s','VelocityPeakError_mm_s', ...
    'TailPositionRMSE_mm','TailVelocityRMSE_mm_s'};
assert(height(saved)==3,'Expected three method rows.');
for n=1:3
    expected=saved(saved.Estimator==calculated.Estimator(n),:);
    assert(height(expected)==1 && expected.RandomSeed==calculated.RandomSeed(n) && ...
        expected.CaseID==calculated.CaseID(n) && expected.Controller==calculated.Controller(n) && ...
        expected.PositionNoiseStd_um==calculated.PositionNoiseStd_um(n));
    a=calculated{n,fields};b=expected{1,fields};
    assert(all(isfinite(b)) && all(abs(a-b)<=1e-10*max(1,abs(b))), ...
        'Saved method metrics do not match retained samples.');
end
end

function value=normalize_text_columns(value)
% MATLAB compose with a char format returns cellstr; legacy struct2table may
% store one identifier as a character row. Normalize display/comparison only.
for field={'CaseID','Controller','Estimator'}
    name=field{1};
    if ismember(name,value.Properties.VariableNames),value.(name)=string(value.(name));end
end
end

function validate_resume_inputs(previous,current)
% Permit ONLY the known identifier-type bug fix; all numerical inputs, EKF,
% source data, MATLAB version and other hashes must remain identical.
legacy_hash='5baa41436f2b1dd2a08dbd3e114385e4a4d55515762adf78fbffcbb656dfb006';
compatible=strcmp(previous.provenance.runner_sha256,current.provenance.runner_sha256) || ...
    strcmp(previous.provenance.runner_sha256,legacy_hash);
assert(compatible,'Unrecognized runner change; use a separate campaign.');
previous.plan=normalize_text_columns(previous.plan);
previous.provenance.runner_sha256=current.provenance.runner_sha256;
assert(isequaln(previous,current),'Resume inputs/provenance differ; do not mix runs.');
% The caller retains original inputs.mat and execution hashes unchanged.
end

function noise=draw_noise(seed,N)
stream=RandStream('mt19937ar','Seed',seed);noise=5e-6*randn(stream,N,1);
end

function value=rms_time(t,error)
value=sqrt(trapz(t,error.^2)/(t(end)-t(1)));
end

function data=bounded_load(file,names)
assert(isfile(file),'Required retained file not found: %s.',file);
info=dir(file);assert(info.bytes<=8*1024^2,'MAT file exceeds 8 MiB.');
meta=whos('-file',file);assert(sum([meta.bytes])<=32*1024^2,'Decoded payload exceeds 32 MiB.');
assert(all(ismember(names,{meta.name})),'Required retained variables are missing.');
data=load(file,names{:});
end

function file=record_file(folder,seed)
file=fullfile(folder,sprintf('seed_%03d.mat',seed));
end

function save_record(folder,seed,record)
file=record_file(folder,seed);assert(~isfile(file),'Refusing to overwrite a retained seed.');
temporary=[file,'.tmp.mat'];save(temporary,'record');movefile(temporary,file);
end

function write_table(value,file)
temporary=[file,'.tmp.csv'];writetable(value,temporary);movefile(temporary,file,'f');
end

function result=file_hash(file)
fid=fopen(file,'rb');assert(fid~=-1,'Cannot read provenance file.');
cleanup=onCleanup(@() fclose(fid));bytes=fread(fid,inf,'*uint8');
digest=java.security.MessageDigest.getInstance('SHA-256');digest.update(bytes);
result=lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[]));
end
