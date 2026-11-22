function report=run_ekf_saved_trace_pilot(run_evaluation,trace_file)
%RUN_EKF_SAVED_TRACE_PILOT Offline estimator screening on one nominal trace.
% report=run_ekf_saved_trace_pilot(false) prepares settings, without MAT loads.
% report=run_ekf_saved_trace_pilot(true) evaluates zero/5-um noise, seed 1,
% over 0-2 s of the retained ideal-feedback LQI combined-campaign baseline.
% Optional trace_file must be a compatible combined-campaign nominal trace.
% No simulations, controller changes or feedback modifications are performed.
% True velocity is used ONLY for scoring. Noise is added to interpolated true
% position with a private random stream. This is synthetic sensor replay.
% Applied current is sampled causally at the previous sensor event and held
% for each EKF prediction interval; the original control current is continuous.
% This replay approximation is not a sensor/solver or closed-loop certificate.
% Baselines: raw backward difference and the original continuous first-order
% differentiator with tau=10 ms, integrated exactly under held measurements.
% All velocity estimates are scored just AFTER each measurement event.
% Whole-window scores exclude t=0 for every method (raw difference unavailable).
% EKF R stays at (5 um)^2 even for the zero-noise diagnostic; no tuning sweep.
if nargin<1,run_evaluation=false;end
validateattributes(run_evaluation,{'logical'},{'scalar'});
root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
if nargin<2 || isempty(trace_file)
    trace_file=fullfile(root,'Results','Combined','ideal_feedback_pilot_v1', ...
        'run_001','lqi_c000_nominal_trace.mat');
end
assert((ischar(trace_file) && isrow(trace_file)) || ...
    (isstring(trace_file) && isscalar(trace_file) && ~ismissing(trace_file)), ...
    'Trace path must be scalar text.');
trace_file=char(trace_file);cfg=maglev_ekf('settings');
times=(0:round(2/cfg.sample_period_s)).'*cfg.sample_period_s;
assert(numel(times)<=10001 && abs(times(end)-2)<1e-12, ...
    'Pilot requires at most 10001 samples and a two-second endpoint.');
plan=table(["zero_noise";"noise_5um"],[0;5e-6],[1;1], ...
    'VariableNames',{'CaseID','PositionNoiseStd_m','RandomSeed'});
report=struct('schema','ekf-saved-trace-pilot-v1','plan',plan,'ekf_settings',cfg, ...
    'trace_file',trace_file,'output_folder','','evaluated',false, ...
    'simulations_run',0,'closed_loop_validated',false,'sample_count',numel(times), ...
    'score_window_s',[cfg.sample_period_s 2],'tail_window_s',[1.5 2], ...
    'first_order_tau_s',.01);
disp(plan);
if ~run_evaluation
    fprintf('Prepared one trace, two noise cases; no MAT loaded or simulation run.\n');return;
end
[truth,controller]=load_nominal_trace(trace_file,times,cfg);
report.controller=controller;
report.provenance=struct('trace_sha256',file_hash(trace_file), ...
    'runner_sha256',file_hash([mfilename('fullpath'),'.m']), ...
    'ekf_sha256',file_hash(fullfile(root,'Experiments','Robustness','maglev_ekf.m')), ...
    'config_sha256',file_hash(fullfile(root,'Experiments','Robustness','common_experiment_config.m')), ...
    'matlab_version',version);
rows=cell(6,1);checks=cell(2,1);samples=cell(2,1);row_index=0;
for c=1:height(plan)
    fprintf('Offline estimation: %s | %d samples\n',plan.CaseID(c),numel(times));
    stream=RandStream('mt19937ar','Seed',plan.RandomSeed(c));
    noise=plan.PositionNoiseStd_m(c)*randn(stream,numel(times),1);
    measured=truth.position_m+noise;
    estimate=zeros(numel(times),2);covariance_diagonal=estimate;
    innovation=zeros(numel(times),1);innovation_variance=innovation;
    nis=innovation;inside=false(numel(times),1);
    state=maglev_ekf('initialize',measured(1),cfg);
    timer=tic;
    for n=1:numel(times)
        if n>1
            state=maglev_ekf('step',state,measured(n),truth.applied_current_A(n-1));
        end
        assert(abs(state.time_s-times(n))<1e-12,'EKF sample timing mismatch.');
        estimate(n,:)=state.x.';covariance_diagonal(n,:)=diag(state.P).';
        innovation(n)=state.diagnostics.innovation_m;
        innovation_variance(n)=state.diagnostics.innovation_variance_m2;
        nis(n)=state.diagnostics.normalized_innovation_squared;
        inside(n)=state.diagnostics.inside_operating_gap;
    end
    elapsed=toc(timer);
    tau=report.first_order_tau_s;decay=exp(-cfg.sample_period_s/tau);
    filtered_velocity=zeros(numel(times),1);filter_position=measured(1);
    for n=2:numel(times)
        filter_position=decay*filter_position+(1-decay)*measured(n-1);
        filtered_velocity(n)=(measured(n)-filter_position)/tau;
    end
    raw_velocity=[NaN;diff(measured)/cfg.sample_period_s];
    methods=["EKF";"first_order";"backward_difference"];
    positions={estimate(:,1),measured,measured};
    velocities={estimate(:,2),filtered_velocity,raw_velocity};
    for m=1:numel(methods)
        row_index=row_index+1;
        row=score(times,positions{m},velocities{m},truth,report);
        row.CaseID=plan.CaseID(c);row.Controller=controller;row.Estimator=methods(m);
        row.PositionNoiseStd_um=1e6*plan.PositionNoiseStd_m(c);
        row.RandomSeed=plan.RandomSeed(c);
        rows{row_index}=struct2table(row);
    end
    check=struct('CaseID',plan.CaseID(c),'FiniteEstimates',all(isfinite(estimate(:))), ...
        'PositiveCovarianceDiagonal',all(covariance_diagonal(:)>0), ...
        'FiniteInnovations',all(isfinite([innovation;innovation_variance;nis])), ...
        'AllEstimatesInsideOperatingGap',all(inside), ...
        'EKFRuntime_s',elapsed,'MaxSampledCurrentChange_A', ...
        max(abs(diff(truth.applied_current_A))), ...
        'MeanNIS_after50ms',mean(nis(times>=.05)));
    % NIS is descriptive here: one seed and replay mismatch cannot certify consistency.
    checks{c}=struct2table(check);
    samples{c}=struct('case',plan(c,:),'time_s',times,'truth',truth, ...
        'measured_position_m',measured,'noise_m',noise,'ekf_estimate',estimate, ...
        'covariance_diagonal',covariance_diagonal,'innovation_m',innovation, ...
        'innovation_variance_m2',innovation_variance,'NIS',nis, ...
        'first_order_velocity_m_s',filtered_velocity, ...
        'backward_difference_velocity_m_s',raw_velocity);
end
report.comparison=vertcat(rows{:});report.checks=vertcat(checks{:});
report.evaluated=true;
report.computational_checks_pass=all(report.checks.FiniteEstimates & ...
    report.checks.PositiveCovarianceDiagonal & report.checks.FiniteInnovations);
report.notes=["Open-loop replay of one recorded nominal trajectory, not a controller test."; ...
    "Recorded position/velocity are interpolated onto the sensor grid for synthetic replay."; ...
    "EKF input uses previous sampled applied current held across the interval."; ...
    "First-order and raw-difference position feedback is the measured position, not a position estimate."; ...
    "Zero-noise run retains the same positive EKF R as the noisy run."; ...
    "One noise level and one seed do not establish broad noise robustness."; ...
    "Positive covariance and finite states are computational checks, not performance acceptance."];
parent=fullfile(root,'Results','Measurement','ekf_saved_trace_pilot_v1');index=1;
while isfolder(fullfile(parent,sprintf('run_%03d',index))),index=index+1;end
output=fullfile(parent,sprintf('run_%03d',index));mkdir(output);report.output_folder=output;
writetable(report.comparison,fullfile(output,'estimator_comparison.csv'));
writetable(report.checks,fullfile(output,'pilot_checks.csv'));
save(fullfile(output,'ekf_pilot.mat'),'report','samples');
disp(report.comparison);disp(report.checks);
fprintf('Saved offline pilot: %s\nNo simulations; closed-loop performance remains unverified.\n',output);
end

function row=score(times,position,velocity,truth,report)
whole=times>=report.score_window_s(1);tail=times>=report.tail_window_s(1);
assert(all(isfinite(position(whole))) && all(isfinite(velocity(whole))), ...
    'Nonfinite estimates in scoring window.');
ep=position-truth.position_m;ev=velocity-truth.velocity_m_s;
row=struct('PositionRMSE_mm',1000*rms_time(times(whole),ep(whole)), ...
    'VelocityRMSE_mm_s',1000*rms_time(times(whole),ev(whole)), ...
    'VelocityPeakError_mm_s',1000*max(abs(ev(whole))), ...
    'TailPositionRMSE_mm',1000*rms_time(times(tail),ep(tail)), ...
    'TailVelocityRMSE_mm_s',1000*rms_time(times(tail),ev(tail)));
end

function value=rms_time(t,error)
value=sqrt(trapz(t,error.^2)/(t(end)-t(1)));
end

function [truth,controller]=load_nominal_trace(file,times,cfg)
assert(isfile(file),'Retained nominal trace not found.');
info=dir(file);assert(info.bytes<=8*1024^2,'Pilot trace file exceeds 8 MiB.');
meta=whos('-file',file);names={meta.name};
assert(all(ismember({'out','case_plan','cfg'},names)), ...
    'Expected a combined-campaign trace with nominal metadata.');
assert(sum([meta.bytes])<=32*1024^2,'Pilot decoded payload exceeds 32 MiB.');
data=load(file,'out','case_plan','cfg');plan=data.case_plan;
assert(height(plan)==1 && plan.ScenarioRole=="nominal_control" && ...
    plan.ScenarioID=="C000_NOMINAL" && ...
    strcmp(data.cfg.combined.feedback_mode,'ideal_state') && ...
    plan.DisturbanceMode==0 && plan.PositionNoiseStd_m==0, ...
    'This pilot requires a nominal ideal-feedback combined-campaign trace.');
assert(data.cfg.nominal.m==cfg.mass_kg && data.cfg.nominal.k==cfg.magnetic_coefficient && ...
    data.cfg.nominal.g==cfg.gravity_m_s2 && plan.MassScale==1 && plan.KScale==1);
assert(isequal([data.cfg.test.x_initial;data.cfg.test.v_initial],cfg.initial_state), ...
    'Declared initial prior differs from the recorded experiment configuration.');
controller=string(plan.Controller);out=data.out;
assert(isa(out,'Simulink.SimulationOutput'),'Expected a retained SimulationOutput.');
assert(~ismember('x_meas_out',out.who),'Expected ideal feedback, not a measured trace.');
truth=struct('position_m',sample_signal(out,'x_out',times,'linear'), ...
    'velocity_m_s',sample_signal(out,'v_out',times,'linear'), ...
    'applied_current_A',sample_signal(out,'i_out',times,'previous'));
force=sample_signal(out,'disturbance_force_out',times,'previous');
assert(all(force==0),'Unexpected force in nominal replay window.');
assert(all(truth.position_m>=cfg.operating_gap_m(1) & ...
    truth.position_m<=cfg.operating_gap_m(2)), 'Recorded nominal gap leaves the operating range.');
assert(all(truth.applied_current_A>=cfg.applied_current_A(1) & ...
    truth.applied_current_A<=cfg.applied_current_A(2)), 'Applied current is outside declared bounds.');
end

function values=sample_signal(out,name,times,method)
signal=out.get(name);assert(isa(signal,'timeseries'),'Expected scalar timeseries: %s.',name);
t=signal.Time(:);y=signal.Data(:);
assert(numel(t)==numel(y) && numel(t)>=2 && numel(t)<=100000 && ...
    all(isfinite([t;y])) && all(diff(t)>0),'Invalid or oversized trace: %s.',name);
assert(t(1)<=times(1) && t(end)>=times(end),'Trace does not cover the replay window.');
values=interp1(t,y,times,method);
assert(all(isfinite(values)),'Interpolation returned invalid samples.');
end

function result=file_hash(file)
fid=fopen(file,'rb');assert(fid~=-1,'Cannot read provenance file.');
cleanup=onCleanup(@() fclose(fid));bytes=fread(fid,inf,'*uint8');
digest=java.security.MessageDigest.getInstance('SHA-256');digest.update(bytes);
result=lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[]));
end
