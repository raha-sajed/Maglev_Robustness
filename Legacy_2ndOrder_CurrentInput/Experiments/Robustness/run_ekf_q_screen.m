function campaign=run_ekf_q_screen(run_evaluation,resume_folder)
%RUN_EKF_Q_SCREEN Bounded, descriptive process-noise screening on saved data.
% false prepares nine comparisons without loading/writing MAT files.
% true reuses the three original EKF mismatch results and evaluates at most
% ONE new setting/trajectory pair. Resume with (true,campaign.output_folder).
% Continuous acceleration diffusion q: original, 10x, 100x. This scales Qd;
% it is not measurement R or a per-sample acceleration variance.
% Model, R, initial prior, Ts, measurements, current timing and scoring stay
% fixed. No random draws, simulations, automatic selection or core edits.
% This finite screen investigates the noise/model-error tradeoff. Results on
% one seed and three paths do not establish closed-loop or robust performance.
if nargin<1,run_evaluation=false;end
if nargin<2,resume_folder='';end
validateattributes(run_evaluation,{'logical'},{'scalar'});
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
cfg=maglev_ekf('settings');assert(cfg.acceleration_diffusion_m2_s3==1e-4, ...
    'This protocol requires the original provisional q=1e-4.');
settings=["q_original";"q_x10";"q_x100"];conditions=["nominal";"mass_low_k_high";"mass_high_k_low"];
ids=repelem(settings,3);cases=repmat(conditions,3,1);multiplier=repelem([1;10;100],3);
plan=table(ids+"_"+cases,ids,cases,repmat((1:3).',3,1),multiplier, ...
    cfg.acceleration_diffusion_m2_s3*multiplier, ...
    'VariableNames',{'EvaluationID','SettingID','CaseID','SourceIndex','QMultiplier','AccelerationDiffusion_m2_s3'});
campaign=struct('schema','ekf-q-screen-v1','plan',plan,'output_folder','', ...
    'completed',false,'simulations_run',0,'closed_loop_validated',false);
disp(plan);
if ~run_evaluation
    fprintf('Prepared 3 fixed q values on 3 paths; original results reused. No MAT loads or simulation.\n');return;
end
source=fullfile(root,'Results','Measurement','ekf_model_mismatch_v1','run_001');
saved=bounded_load(fullfile(source,'campaign.mat'),{'campaign'});original=saved.campaign;
assert(strcmp(original.schema,'ekf-model-mismatch-v1') && original.completed && ...
    original.computational_checks_pass && isequaln(original.observer_settings,cfg), ...
    'Require the completed mismatch screen and unchanged EKF settings.');
assert(strcmp(original.provenance.ekf_sha256,file_hash(fullfile(root,'Experiments','Robustness','maglev_ekf.m'))) && ...
    strcmp(original.provenance.config_sha256,file_hash(fullfile(root,'Experiments','Robustness','common_experiment_config.m'))), ...
    'EKF/configuration differs from the mismatch screen.');
references=cell(3,1);hashes=strings(3,1);
for n=1:3
    file=fullfile(source,sprintf('case_%03d.mat',n));data=bounded_load(file,{'record'});
    r=data.record;assert(strcmp(r.schema,'ekf-mismatch-record-v1') && r.samples.case.CaseID==conditions(n));
    assert(r.samples.case.RandomSeed==1 && r.samples.case.PositionNoiseStd_m==cfg.measurement_std_m);
    validate_samples(r.samples);references{n}=r;hashes(n)=string(file_hash(file));
    original_ekf=r.comparison(r.comparison.Estimator=="EKF",:);
    computed=score(r.samples);verify_original(computed,original_ekf);
end
for n=2:3
    assert(isequaln(references{n}.samples.time_s,references{1}.samples.time_s) && ...
        isequaln(references{n}.samples.noise_m,references{1}.samples.noise_m), ...
        'All recorded paths must share the original time/noise realization.');
end
inputs=struct('schema','ekf-q-inputs-v1','plan',plan,'base_settings',cfg, ...
    'source_folder',source,'score_window_s',[.001 2],'tail_window_s',[1.5 2], ...
    'provenance',struct('source_campaign_sha256',file_hash(fullfile(source,'campaign.mat')), ...
    'source_record_sha256',hashes,'runner_sha256',file_hash([mfilename('fullpath'),'.m']), ...
    'ekf_sha256',original.provenance.ekf_sha256,'config_sha256',original.provenance.config_sha256, ...
    'matlab_version',version));
parent=fullfile(root,'Results','Measurement','ekf_q_screen_v1');
if isempty(resume_folder)
    n=1;while isfolder(fullfile(parent,sprintf('run_%03d',n))),n=n+1;end
    output=fullfile(parent,sprintf('run_%03d',n));mkdir(output);save(fullfile(output,'inputs.mat'),'inputs');
    for n=1:3
        record=make_record(references{n}.samples,plan(n,:),cfg,references{n},NaN,true);
        save_record(output,n,record);
    end
    fprintf('Verified and reused three original-q results; no estimator rerun.\n');
else
    assert((ischar(resume_folder) && isrow(resume_folder)) || ...
        (isstring(resume_folder) && isscalar(resume_folder) && ~ismissing(resume_folder)));
    output=char(java.io.File(char(resume_folder)).getCanonicalPath());
    parent=char(java.io.File(parent).getCanonicalPath());
    assert(startsWith(output,[parent,filesep]),'Resume folder is outside this screen.');
    data=bounded_load(fullfile(output,'inputs.mat'),{'inputs'});
    assert(isequaln(data.inputs,inputs),'Resume inputs/provenance differ; do not mix settings.');
end
present=false(9,1);metrics={};checks={};
for n=1:9
    file=record_file(output,n);present(n)=isfile(file);if ~present(n),continue;end
    data=bounded_load(file,{'record'});r=data.record;ref=references{plan.SourceIndex(n)};
    expected_cfg=cfg;expected_cfg.acceleration_diffusion_m2_s3=plan.AccelerationDiffusion_m2_s3(n);
    assert(strcmp(r.schema,'ekf-q-record-v1') && isequaln(r.evaluation,plan(n,:)) && ...
        isequaln(r.settings,expected_cfg),'Retained setting identity mismatch.');
    assert(isequaln(r.samples.truth,ref.samples.truth) && ...
        isequaln(r.samples.measured_position_m,ref.samples.measured_position_m) && ...
        isequaln(r.samples.noise_m,ref.samples.noise_m) && isequaln(r.samples.time_s,ref.samples.time_s), ...
        'Retained input data changed.');
    expected=make_record(r.samples,plan(n,:),expected_cfg,ref,r.checks.EKFRuntime_s,r.checks.ReusedFromMismatch);
    assert(isequaln(r.metrics,expected.metrics) && isequaln(r.checks,expected.checks), ...
        'Retained metrics/diagnostics differ from saved arrays.');
    metrics{end+1}=r.metrics;checks{end+1}=r.checks; %#ok<AGROW>
end
assert(all(present(1:3)),'Original-q checkpoints are missing.');
next=find(~present,1);
if ~isempty(next)
    row=plan(next,:);candidate=cfg;
    candidate.acceleration_diffusion_m2_s3=row.AccelerationDiffusion_m2_s3;
    fprintf('Offline q candidate: %s | q=%.6g | R unchanged\n',row.EvaluationID,row.AccelerationDiffusion_m2_s3);
    ref=references{row.SourceIndex};[s,runtime]=evaluate(ref.samples,candidate);
    record=make_record(s,row,candidate,ref,runtime,false);save_record(output,next,record);
    metrics{end+1}=record.metrics;checks{end+1}=record.checks;present(next)=true;
end
campaign.output_folder=output;campaign.completed=all(present);campaign.base_settings=cfg;
campaign.metrics=vertcat(metrics{:});campaign.checks=vertcat(checks{:});
campaign.summary=summarize(campaign.metrics,settings);
campaign.computational_checks_pass=all(campaign.checks.FiniteEstimates & ...
    campaign.checks.PositiveCovarianceDiagonal & campaign.checks.FiniteInnovations);
campaign.provenance=inputs.provenance;
campaign.notes=["Only acceleration diffusion changes; model, R, P0 and input samples stay fixed."; ...
    "True velocity is scoring data only; current uses the previous sampled value."; ...
    "Original EKF, first-order and raw-difference results are retained unchanged."; ...
    "Ratios versus the original EKF are descriptive, not acceptance thresholds."; ...
    "No q value is selected automatically; the core default is unchanged."; ...
    "Any chosen candidate needs held-out noise/mismatch and closed-loop evaluation."];
write_table(campaign.metrics,fullfile(output,'q_comparison.csv'));
write_table(campaign.checks,fullfile(output,'q_checks.csv'));
write_table(campaign.summary,fullfile(output,'q_summary.csv'));
temporary=fullfile(output,'campaign.tmp.mat');save(temporary,'campaign');
movefile(temporary,fullfile(output,'campaign.mat'),'f');
disp(campaign.metrics(:,{'SettingID','CaseID','VelocityRMSE_mm_s','TailVelocityRMSE_mm_s', ...
    'TailVelocityBias_mm_s','FirstOrderVelocityRMSE_mm_s','VelocityRatioVsOriginalEKF'}));
disp(campaign.summary);
fprintf('Recorded %d of 9 comparisons. Pending: %d. No simulation.\nResume folder: %s\n', ...
    sum(present),sum(~present),output);
end

function [s,runtime]=evaluate(source,cfg)
% Copy bounded input arrays; overwrite estimates/diagnostics only.
s=source;N=numel(s.time_s);x=zeros(N,2);Pdiag=x;
innovation=zeros(N,1);variance=innovation;nis=innovation;
state=maglev_ekf('initialize',s.measured_position_m(1),cfg);timer=tic;
for n=1:N
    if n>1,state=maglev_ekf('step',state,s.measured_position_m(n),s.truth.applied_current_A(n-1));end
    assert(abs(state.time_s-s.time_s(n))<1e-12);
    x(n,:)=state.x.';Pdiag(n,:)=diag(state.P).';
    innovation(n)=state.diagnostics.innovation_m;variance(n)=state.diagnostics.innovation_variance_m2;
    nis(n)=state.diagnostics.normalized_innovation_squared;
end
runtime=toc(timer);s.ekf_estimate=x;s.covariance_diagonal=Pdiag;
s.innovation_m=innovation;s.innovation_variance_m2=variance;s.NIS=nis;
% Other fields in the source describe the unchanged reference replay only.
if isfield(s,'ekf_runtime_s'),s=rmfield(s,'ekf_runtime_s');end
end

function record=make_record(s,row,cfg,reference,runtime,reused)
validate_samples(s);values=score(s);
baseline=reference.comparison(reference.comparison.Estimator=="EKF",:);
first=reference.comparison(reference.comparison.Estimator=="first_order",:);
assert(height(baseline)==1 && height(first)==1 && baseline.VelocityRMSE_mm_s>0);
values.EvaluationID=row.EvaluationID;values.SettingID=row.SettingID;values.CaseID=row.CaseID;
values.QMultiplier=row.QMultiplier;values.AccelerationDiffusion_m2_s3=row.AccelerationDiffusion_m2_s3;
values.MassScale=s.case.MassScale;values.KScale=s.case.KScale;
values.PositionNoiseStd_um=5;values.RandomSeed=1;
values.OriginalEKFVelocityRMSE_mm_s=baseline.VelocityRMSE_mm_s;
values.FirstOrderVelocityRMSE_mm_s=first.VelocityRMSE_mm_s;
values.FirstOrderTailVelocityRMSE_mm_s=first.TailVelocityRMSE_mm_s;
values.VelocityRatioVsOriginalEKF=values.VelocityRMSE_mm_s/baseline.VelocityRMSE_mm_s;
limits=cfg.operating_gap_m;
check=struct('EvaluationID',row.EvaluationID,'FiniteEstimates',all(isfinite(s.ekf_estimate(:))), ...
    'PositiveCovarianceDiagonal',all(s.covariance_diagonal(:)>0), ...
    'FiniteInnovations',all(isfinite([s.innovation_m;s.innovation_variance_m2;s.NIS])), ...
    'AllEstimatesInsideOperatingGap',all(s.ekf_estimate(:,1)>=limits(1) & s.ekf_estimate(:,1)<=limits(2)), ...
    'MeanNIS_after50ms',mean(s.NIS(s.time_s>=.05)), ...
    'EKFRuntime_s',runtime,'ReusedFromMismatch',reused);
record=struct('schema','ekf-q-record-v1','evaluation',row,'settings',cfg, ...
    'samples',s,'metrics',struct2table(values),'checks',struct2table(check));
end

function row=score(s)
t=s.time_s;whole=t>=.001;tail=t>=1.5;
ep=s.ekf_estimate(:,1)-s.truth.position_m;ev=s.ekf_estimate(:,2)-s.truth.velocity_m_s;
row=struct('PositionRMSE_mm',1000*rms_time(t(whole),ep(whole)), ...
    'VelocityRMSE_mm_s',1000*rms_time(t(whole),ev(whole)), ...
    'VelocityPeakError_mm_s',1000*max(abs(ev(whole))), ...
    'TailPositionRMSE_mm',1000*rms_time(t(tail),ep(tail)), ...
    'TailVelocityRMSE_mm_s',1000*rms_time(t(tail),ev(tail)), ...
    'TailPositionBias_um',1e6*mean_time(t(tail),ep(tail)), ...
    'TailVelocityBias_mm_s',1000*mean_time(t(tail),ev(tail)));
end

function summary=summarize(metrics,settings)
parts={};
for k=1:numel(settings)
    r=metrics(metrics.SettingID==settings(k),:);if isempty(r),continue;end
    nominal=r(r.CaseID=="nominal",:);mismatch=r(r.CaseID~="nominal",:);
    assert(height(nominal)==1 && numel(unique(r.CaseID))==height(r));
    worst=NaN;bias=NaN;
    if height(mismatch)==2
        worst=max(mismatch.VelocityRMSE_mm_s);bias=max(abs(mismatch.TailVelocityBias_mm_s));
    end
    row=struct('SettingID',settings(k),'CaseCount',height(r),'CompleteSetting',height(r)==3, ...
        'NominalVelocityRMSE_mm_s',nominal.VelocityRMSE_mm_s, ...
        'NominalVelocityRatioVsOriginal',nominal.VelocityRatioVsOriginalEKF, ...
        'WorstMismatchVelocityRMSE_mm_s',worst,'WorstMismatchAbsTailBias_mm_s',bias);
    parts{end+1}=struct2table(row); %#ok<AGROW>
end
summary=vertcat(parts{:});
end

function validate_samples(s)
N=numel(s.time_s);assert(N==2001 && isequal(size(s.time_s),[N 1]) && ...
    all(isfinite(s.time_s)) && abs(s.time_s(1))<1e-12 && abs(s.time_s(end)-2)<1e-12 && ...
    all(abs(diff(s.time_s)-.001)<1e-12));
assert(isequal(size(s.ekf_estimate),[N 2]) && isequal(size(s.covariance_diagonal),[N 2]) && ...
    all(isfinite(s.ekf_estimate(:))) && all(isfinite(s.covariance_diagonal(:))));
for value={s.truth.position_m,s.truth.velocity_m_s,s.truth.applied_current_A, ...
        s.measured_position_m,s.noise_m,s.innovation_m,s.innovation_variance_m2,s.NIS}
    assert(isequal(size(value{1}),[N 1]) && all(isfinite(value{1})));
end
assert(max(abs(s.measured_position_m-s.truth.position_m-s.noise_m))<1e-15);
end

function verify_original(calculated,saved)
names=fieldnames(calculated);assert(height(saved)==1);
for n=1:numel(names)
    a=calculated.(names{n});b=saved.(names{n});
    assert(isfinite(b) && abs(a-b)<=1e-10*max(1,abs(b)), ...
        'Original metric does not match saved samples.');
end
end

function value=rms_time(t,error)
value=sqrt(mean_time(t,error.^2));
end

function value=mean_time(t,value)
value=trapz(t,value)/(t(end)-t(1));
end

function data=bounded_load(file,names)
assert(isfile(file),'Retained file not found: %s.',file);
info=dir(file);assert(info.bytes<=8*1024^2,'MAT file exceeds 8 MiB.');
meta=whos('-file',file);assert(sum([meta.bytes])<=32*1024^2,'Decoded payload exceeds 32 MiB.');
assert(all(ismember(names,{meta.name})));data=load(file,names{:});
end

function file=record_file(folder,index)
file=fullfile(folder,sprintf('evaluation_%03d.mat',index));
end

function save_record(folder,index,record)
file=record_file(folder,index);assert(~isfile(file),'Refusing to overwrite a retained evaluation.');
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
