function campaign=run_estimator_comparison(run_evaluation,resume_folder)
%RUN_ESTIMATOR_COMPARISON Add the existing second-order estimator to shared replay.
% false checks the held-input adapter and prepares eight cases without MAT loads.
% true evaluates at most ONE case. Resume with (true,campaign.output_folder).
% Sources: nominal zero noise; nominal 5-um seeds 1-5; two +/-5% uncertain
% plant paths with 5-um seed 1. Existing EKF/first-order/difference estimates
% are reused and their scores reverified. No simulation or EKF rerun occurs.
% Second-order omega is frozen at 400 rad/s; initialization is [y0;0].
% Continuous states evolve exactly under the PREVIOUS held position sample.
% Outputs are scored after sensor events at the same times as other methods;
% this estimator has no direct state-output jump at a new measurement.
% Whole scores: 0.001-2 s; tail: 1.5-2 s. True velocity is scoring data only.
% PositionOutputKind distinguishes measured position from estimated position.
% This is standalone estimator evaluation, not closed-loop control validation.
if nargin<1,run_evaluation=false;end
if nargin<2,resume_folder='';end
validateattributes(run_evaluation,{'logical'},{'scalar'});
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
omega=400;Ts=.001;adapter=check_adapter(omega,Ts);
ids=["nominal_zero_noise";compose("nominal_noise_5um_seed_%03d",(1:5).'); ...
    "mass_low_k_high_noise_5um";"mass_high_k_low_noise_5um"];
family=["pilot";repmat("seed",5,1);"mismatch";"mismatch"];
source_id=["zero_noise";compose("noise_5um_seed_%03d",(1:5).');"mass_low_k_high";"mass_high_k_low"];
plan=table(ids,family,[1;(1:5).';2;3],source_id,[0;repmat(5e-6,7,1)], ...
    [1;(1:5).';1;1],[ones(6,1);.95;1.05],[ones(6,1);1.05;.95], ...
    'VariableNames',{'CaseID','SourceFamily','SourceIndex','SourceCaseID', ...
    'PositionNoiseStd_m','RandomSeed','MassScale','KScale'});
campaign=struct('schema','shared-estimator-comparison-v1','plan',plan, ...
    'omega_rad_s',omega,'sample_period_s',Ts,'output_folder','', ...
    'completed',false,'simulations_run',0,'ekf_runs',0,'closed_loop_validated',false, ...
    'adapter_checks',adapter);
disp(plan);
if ~run_evaluation
    fprintf('Held-input adapter checks passed. Prepared eight shared cases; no MAT loads or simulation.\n');return;
end
cfg=maglev_ekf('settings');assert(cfg.sample_period_s==Ts && cfg.acceleration_diffusion_m2_s3==1e-4);
pilot_folder=fullfile(root,'Results','Measurement','ekf_saved_trace_pilot_v1','run_001');
seed_folder=fullfile(root,'Results','Measurement','ekf_seed_check_v1','run_001');
mismatch_folder=fullfile(root,'Results','Measurement','ekf_model_mismatch_v1','run_001');
pilot=bounded_load(fullfile(pilot_folder,'ekf_pilot.mat'),{'report'});
seed=bounded_load(fullfile(seed_folder,'inputs.mat'),{'inputs'});
mismatch=bounded_load(fullfile(mismatch_folder,'inputs.mat'),{'inputs'});
assert(pilot.report.evaluated && pilot.report.computational_checks_pass && ...
    pilot.report.controller=="LQI" && isequaln(pilot.report.ekf_settings,cfg) && ...
    isequaln(seed.inputs.settings,cfg) && isequaln(mismatch.inputs.observer,cfg), ...
    'Reference datasets must use the unchanged original EKF configuration.');
assert(pilot.report.first_order_tau_s==.01 && isequal(pilot.report.score_window_s,[.001 2]) && ...
    isequal(pilot.report.tail_window_s,[1.5 2]));
assert(strcmp(pilot.report.provenance.ekf_sha256,file_hash(fullfile(root,'Experiments','Robustness','maglev_ekf.m'))) && ...
    strcmp(pilot.report.provenance.config_sha256,file_hash(fullfile(root,'Experiments','Robustness','common_experiment_config.m'))));
source_files=strings(8,1);source_files(1)=string(fullfile(pilot_folder,'ekf_pilot.mat'));
for n=2:6,source_files(n)=string(fullfile(seed_folder,sprintf('seed_%03d.mat',n-1)));end
for n=7:8,source_files(n)=string(fullfile(mismatch_folder,sprintf('case_%03d.mat',n-5)));end
hashes=strings(8,1);for n=1:8,hashes(n)=string(file_hash(source_files(n)));end
inputs=struct('schema','shared-estimator-inputs-v1','plan',plan,'source_files',source_files, ...
    'omega_rad_s',omega,'sample_period_s',Ts,'reference_ekf_settings',cfg, ...
    'score_window_s',[.001 2],'tail_window_s',[1.5 2], ...
    'provenance',struct('source_sha256',hashes, ...
    'runner_sha256',file_hash([mfilename('fullpath'),'.m']), ...
    'second_order_sha256',file_hash(fullfile(root,'Experiments','Robustness','continuous_velocity_estimator.m')), ...
    'ekf_sha256',pilot.report.provenance.ekf_sha256, ...
    'seed_inputs_sha256',file_hash(fullfile(seed_folder,'inputs.mat')), ...
    'mismatch_inputs_sha256',file_hash(fullfile(mismatch_folder,'inputs.mat')), ...
    'matlab_version',version));
parent=fullfile(root,'Results','Measurement','estimator_comparison_v1');
if isempty(resume_folder)
    n=1;while isfolder(fullfile(parent,sprintf('run_%03d',n))),n=n+1;end
    output=fullfile(parent,sprintf('run_%03d',n));mkdir(output);save(fullfile(output,'inputs.mat'),'inputs');
else
    assert((ischar(resume_folder) && isrow(resume_folder)) || ...
        (isstring(resume_folder) && isscalar(resume_folder) && ~ismissing(resume_folder)));
    output=char(java.io.File(char(resume_folder)).getCanonicalPath());
    parent=char(java.io.File(parent).getCanonicalPath());
    assert(startsWith(output,[parent,filesep]),'Resume folder is outside this campaign.');
    saved=bounded_load(fullfile(output,'inputs.mat'),{'inputs'});
    assert(isequaln(saved.inputs,inputs),'Resume inputs/provenance differ.');
end
present=false(8,1);comparisons={};checks={};
for n=1:8
    file=record_file(output,n);present(n)=isfile(file);if ~present(n),continue;end
    saved=bounded_load(file,{'record'});r=saved.record;
    assert(strcmp(r.schema,'shared-estimator-record-v1') && isequaln(r.case,plan(n,:)));
    [source,reference]=read_source(source_files(n),plan(n,:));
    assert(isequaln(r.source,source),'Retained source measurements changed.');
    expected=make_record(source,r.second_order_estimate,reference,plan(n,:),r.checks.SecondOrderRuntime_s);
    assert(isequaln(r.comparison,expected.comparison) && isequaln(r.checks,expected.checks));
    comparisons{end+1}=r.comparison;checks{end+1}=r.checks; %#ok<AGROW>
end
next=find(~present,1);
if ~isempty(next)
    fprintf('Shared replay: %s | second-order omega=%g rad/s\n',plan.CaseID(next),omega);
    [source,reference]=read_source(source_files(next),plan(next,:));
    measured=source.measured_position_m;N=numel(measured);
    initial=continuous_velocity_estimator('initialize',measured(1));z=initial.state_initial;
    A=[-2*omega 1;-omega^2 0];Phi=expm(A*Ts);estimate=zeros(N,2);estimate(1,:)=z.';
    timer=tic;
    for n=2:N
        equilibrium=[measured(n-1);0];z=equilibrium+Phi*(z-equilibrium);
        estimate(n,:)=z.';
    end
    runtime=toc(timer);
    record=make_record(source,estimate,reference,plan(next,:),runtime);
    save_record(output,next,record);present(next)=true;
    comparisons{end+1}=record.comparison;checks{end+1}=record.checks;
end
campaign.output_folder=output;campaign.completed=all(present);
campaign.comparison=vertcat(comparisons{:});campaign.checks=vertcat(checks{:});
campaign.computational_checks_pass=all(campaign.checks.FiniteSecondOrderStates & ...
    campaign.checks.ReferenceMetricsMatch);
campaign.provenance=inputs.provenance;
campaign.notes=["Identical saved measurement samples, noise, times and true states for all methods."; ...
    "Second-order omega=400 rad/s is the existing candidate; no bandwidth tuning."; ...
    "EKF uses model and previous applied current; tracking filters use position only."; ...
    "EKF has an independent prior; the second-order filter starts at [first measurement;0]."; ...
    "Measured-position outputs are labeled separately from state position estimates."; ...
    "Exact held-input state propagation; no future samples or delay-compensating time shifts."; ...
    "Comparisons score velocity at sensor events, not intersample ripple or closed-loop behavior."];
write_table(campaign.comparison,fullfile(output,'estimator_comparison.csv'));
write_table(campaign.checks,fullfile(output,'comparison_checks.csv'));
temporary=fullfile(output,'campaign.tmp.mat');save(temporary,'campaign');
movefile(temporary,fullfile(output,'campaign.mat'),'f');
disp(campaign.comparison(:,{'CaseID','Estimator','PositionOutputKind', ...
    'VelocityRMSE_mm_s','TailVelocityRMSE_mm_s'}));
fprintf('Recorded %d of 8 cases. Pending: %d. No simulation or EKF rerun.\nResume folder: %s\n', ...
    sum(present),sum(~present),output);
end

function [s,reference]=read_source(file,row)
if row.SourceFamily=="pilot"
    data=bounded_load(file,{'report','samples'});
    selected=find(cellfun(@(a)string(a.case.CaseID)==row.SourceCaseID,data.samples));
    assert(isscalar(selected));s=data.samples{selected};
    reference=data.report.comparison(string(data.report.comparison.CaseID)==row.SourceCaseID,:);
else
    data=bounded_load(file,{'record'});s=data.record.samples;reference=data.record.comparison;
    expected_schema="ekf-seed-record-v1";
    if row.SourceFamily=="mismatch",expected_schema="ekf-mismatch-record-v1";end
    assert(string(data.record.schema)==expected_schema);
    assert(string(s.case.CaseID)==row.SourceCaseID);
end
reference.Estimator=string(reference.Estimator);reference.Controller=string(reference.Controller);
assert(height(reference)==3 && all(reference.Controller=="LQI") && ...
    all(reference.RandomSeed==row.RandomSeed) && all(reference.PositionNoiseStd_um==1e6*row.PositionNoiseStd_m));
assert(s.case.RandomSeed==row.RandomSeed && s.case.PositionNoiseStd_m==row.PositionNoiseStd_m);
if row.SourceFamily=="mismatch"
    assert(s.case.MassScale==row.MassScale && s.case.KScale==row.KScale);
end
validate_source(s);
% Explicit measurements are reused, not resampled or regenerated.
end

function record=make_record(s,estimate,reference,row,runtime)
validate_source(s);N=numel(s.time_s);
assert(isequal(size(estimate),[N 2]) && all(isfinite(estimate(:))) && ...
    isequal(estimate(1,:),[s.measured_position_m(1) 0]),'Invalid second-order state log.');
methods=["EKF";"first_order";"backward_difference";"second_order_400"];
position={s.ekf_estimate(:,1),s.measured_position_m,s.measured_position_m,estimate(:,1)};
velocity={s.ekf_estimate(:,2),s.first_order_velocity_m_s,s.backward_difference_velocity_m_s,estimate(:,2)};
kinds=["state_estimate";"measurement";"measurement";"state_estimate"];
rows=cell(4,1);max_difference=0;
fields={'PositionRMSE_mm','VelocityRMSE_mm_s','VelocityPeakError_mm_s','TailPositionRMSE_mm','TailVelocityRMSE_mm_s'};
for m=1:4
    values=score(s.time_s,position{m},velocity{m},s.truth);
    if m<=3
        saved=reference(reference.Estimator==methods(m),:);assert(height(saved)==1);
        for k=1:numel(fields)
            a=values.(fields{k});b=saved.(fields{k});difference=abs(a-b);
            assert(isfinite(b) && difference<=1e-10*max(1,abs(b)), ...
                'Saved reference metric differs from common-grid scoring.');
            max_difference=max(max_difference,difference);
        end
    end
    values.CaseID=row.CaseID;values.Estimator=methods(m);values.PositionOutputKind=kinds(m);
    values.Controller="LQI";values.RandomSeed=row.RandomSeed;
    values.PositionNoiseStd_um=1e6*row.PositionNoiseStd_m;
    values.MassScale=row.MassScale;values.KScale=row.KScale;
    values.Omega_rad_s=NaN;if m==4,values.Omega_rad_s=400;end
    rows{m}=struct2table(values);
end
check=struct('CaseID',row.CaseID,'FiniteSecondOrderStates',all(isfinite(estimate(:))), ...
    'ReferenceMetricsMatch',true,'MaxReferenceMetricDifference',max_difference, ...
    'SecondOrderRuntime_s',runtime);
record=struct('schema','shared-estimator-record-v1','case',row,'source',s, ...
    'second_order_estimate',estimate,'comparison',vertcat(rows{:}),'checks',struct2table(check));
end

function row=score(t,position,velocity,truth)
whole=t>=.001;tail=t>=1.5;
assert(all(isfinite(position(whole))) && all(isfinite(velocity(whole))));
ep=position-truth.position_m;ev=velocity-truth.velocity_m_s;
row=struct('PositionRMSE_mm',1000*rms_time(t(whole),ep(whole)), ...
    'VelocityRMSE_mm_s',1000*rms_time(t(whole),ev(whole)), ...
    'VelocityPeakError_mm_s',1000*max(abs(ev(whole))), ...
    'TailPositionRMSE_mm',1000*rms_time(t(tail),ep(tail)), ...
    'TailVelocityRMSE_mm_s',1000*rms_time(t(tail),ev(tail)), ...
    'TailPositionBias_um',1e6*mean_time(t(tail),ep(tail)), ...
    'TailVelocityBias_mm_s',1000*mean_time(t(tail),ev(tail)));
end

function validate_source(s)
N=numel(s.time_s);assert(N==2001 && isequal(size(s.time_s),[N 1]) && ...
    all(isfinite(s.time_s)) && abs(s.time_s(1))<1e-12 && abs(s.time_s(end)-2)<1e-12 && ...
    all(abs(diff(s.time_s)-.001)<1e-12));
assert(isequal(size(s.ekf_estimate),[N 2]) && all(isfinite(s.ekf_estimate(:))));
for value={s.truth.position_m,s.truth.velocity_m_s,s.truth.applied_current_A, ...
        s.measured_position_m,s.noise_m,s.first_order_velocity_m_s}
    assert(isequal(size(value{1}),[N 1]) && all(isfinite(value{1})));
end
assert(isequal(size(s.backward_difference_velocity_m_s),[N 1]) && ...
    isnan(s.backward_difference_velocity_m_s(1)) && all(isfinite(s.backward_difference_velocity_m_s(2:end))));
assert(max(abs(s.measured_position_m-s.truth.position_m-s.noise_m))<1e-15);
end

function report=check_adapter(omega,Ts)
% Closed-form critically damped transition is independent of matrix expm.
A=[-2*omega 1;-omega^2 0];B=[2*omega;omega^2];Phi=expm(A*Ts);
closed=exp(-omega*Ts)*(eye(2)+Ts*(A+omega*eye(2)));
assert(norm(Phi-closed,'fro')<1e-10);
z=[.009;.004];y=.0088;
helper=continuous_velocity_estimator('evaluate',y,z,omega);
assert(norm(helper.state_derivative-(A*z+B*y),inf)<1e-10);
augmented=expm([A B;zeros(1,3)]*Ts);
exact=[y;0]+Phi*(z-[y;0]);
assert(norm(exact-(augmented(1:2,1:2)*z+augmented(1:2,3)*y),inf)<1e-10);
initial=continuous_velocity_estimator('initialize',y);
assert(isequal(initial.state_initial,[y;0]));
left=continuous_velocity_estimator('evaluate',y,z,omega);
right=continuous_velocity_estimator('evaluate',y+5e-6,z,omega);
assert(left.v_hat_mps==right.v_hat_mps && left.p_hat_m==right.p_hat_m);
report=struct('pass',true,'checks',{{'Closed-form transition','Helper dynamics', ...
    'Augmented held-input transition','Measured initialization','No direct state feedthrough'}});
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
