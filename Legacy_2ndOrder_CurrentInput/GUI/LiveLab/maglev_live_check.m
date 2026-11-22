function report=maglev_live_check(case_id,root,output_parent)
% One small case per invocation. Never runs a batch or changes source files.
% baseline_smc / baseline_pid / baseline_lqi / noise_force / reference7 /
% reference9 / stop / reset / pacing / refine / ui
if nargin<2,root=fileparts(fileparts(fileparts(mfilename('fullpath'))));end
if nargin<3,output_parent=fullfile(root,'Results','GUI_LiveLab','verification');end
addpath(fullfile(root,'Experiments','Robustness'));
settings=struct('pace',false,'output_parent',output_parent);
controller='SMC';noise=0;reference=.008;duration=2;
switch case_id
    case 'baseline_smc'
    case 'baseline_pid',controller='PID';
    case 'baseline_lqi',controller='LQI';
    case 'noise_force',noise=5e-6;
    case 'reference7',reference=.007;
    case 'reference9',reference=.009;
    case {'stop','reset'},duration=2;
    case 'pacing',settings.pace=true;duration=5;
    case 'refine',settings.max_step='1.25e-4';settings.rel_tol='1e-10';settings.abs_tol='1e-12';
    case 'ui_lifecycle'
        report=maglev_live_ui_check(root,output_parent);return;
    case 'ui'
        app=maglev_live_lab('preview',root);cleanup=onCleanup(@()delete(app.Figure));
        drawnow;report=struct('case_id',case_id,'constructed',true);
        if ~isfolder(output_parent),mkdir(output_parent);end
        exportapp(app.Figure,fullfile(output_parent,'live_lab.png'));
        addpath(fullfile(root,'GUI'));
        report.old_gui_adapters=maglev_gui('check');
        oldapp=maglev_gui('preview');oldcleanup=onCleanup(@()delete(oldapp.Figure));
        drawnow;exportapp(oldapp.Figure,fullfile(output_parent,'old_gui.png'));
        report.old_gui_constructed=true;report.pass=true;return;
    otherwise,error('Unknown single test.');
end
settings.controller=controller;settings.noise_std_m=noise;settings.reference_m=reference;settings.duration_s=duration;
s=MaglevLiveSession(root,settings);s.OnSample=@actions;s.OnFrame=@progress;s.run();
assert(~strcmp(s.Status,'failed'),s.Reason);
saved=load(fullfile(s.OutputFolder,'result.mat'));out=saved.out;
t=out.live_measured.Time(:);y=out.live_measured.Data(:);
x=interp1(out.x_out.Time(:),out.x_out.Data(:),t);n=s.Noise.noise_samples_m(1:numel(t));
assert(max(abs(y-x-n))<1e-10,'Noise is not confined to measured position.');
assert(all(abs(t-(0:numel(t)-1)'*.001)<1e-10),'Sensor schedule differs.');
assert(all(out.i_out.Data(:)>=0 & out.i_out.Data(:)<=1),'Current limits violated.');
assert(all(isfinite([out.x_out.Data(:);out.v_out.Data(:);out.i_out.Data(:)])));
report=struct('case_id',case_id,'status',s.Status,'output',s.OutputFolder, ...
    'setup_s',s.SetupSeconds,'run_wall_s',s.RunSeconds,'max_callback_gap_s',s.MaxCallbackGap, ...
    'simulation_end_s',out.x_out.Time(end),'sample_count',numel(t), ...
    'min_gap_mm',min(out.x_out.Data(:))*1000,'max_gap_mm',max(out.x_out.Data(:))*1000, ...
    'noise_identity_error_m',max(abs(y-x-n)));
if contains(case_id,'baseline') || ismember(case_id,{'refine','pacing'})
    if strcmp(controller,'SMC')
        folder=fullfile(root,'Results','Measurement','smc_ekf_sanity_v1','run_002');
        old=load(fullfile(folder,'measurement_trace.mat'),'out');baseline=old.out;
        tolerance_m=2e-7;
    else
        folder=fullfile(root,'Results','Measurement',[lower(controller),'_zero_noise_v1'],'run_001');
        old=load(fullfile(folder,'measurement_trace.mat'),'measured_out');baseline=old.measured_out;
        tolerance_m=2e-6;
    end
    matched=t<=baseline.x_out.Time(end)+1e-12;
    delta=x(matched)-interp1(baseline.x_out.Time(:),baseline.x_out.Data(:),t(matched));
    report.baseline_max_gap_difference_m=max(abs(delta));report.baseline_tolerance_m=tolerance_m;
    assert(report.baseline_max_gap_difference_m<tolerance_m,'Mismatch with retained measurement baseline.');
end
if strcmp(controller,'SMC')
    estimate=maglev_ekf('initialize',y(1),s.Observer);est=zeros(numel(t),2);est(1,:)=estimate.x.';
    current=interp1(out.i_out.Time(:),out.i_out.Data(:),t,'previous');
    for k=2:numel(t),estimate=maglev_ekf('step',estimate,y(k),current(k-1));est(k,:)=estimate.x.';end
    report.ekf_position_identity=max(abs(est(:,1)-out.live_estimated_position.Data(:)));
    report.ekf_velocity_identity=max(abs(est(:,2)-out.live_estimated_velocity.Data(:)));
    assert(report.ekf_position_identity<1e-10 && report.ekf_velocity_identity<1e-9);
    st=out.s_out.Time(:);p=interp1(t,est(:,1),st,'previous','extrap');v=interp1(t,est(:,2),st,'previous','extrap');
    assert(max(abs(out.s_out.Data(:)-(v+50*(p-reference))))<1e-9,'Controller used a different state.');
end
if strcmp(case_id,'noise_force')
    assert(height(saved.events)==1 && saved.events.full_pulse_delivered);
    force=out.live_force.Data(:);tf=out.live_force.Time(:);first=find(force>0,1);
    report.first_force_s=tf(first);report.force_N=max(force);
    assert(abs(tf(first)-saved.events.first_applied_s)<1e-10);
    assert(abs(.001*sum(force)-.2*.01962)<1e-12,'Incorrect force impulse.');
    % Integral mechanics on each 1-ms interval: v(b)-v(a)=integral(g-k*i^2/(m*x^2)+F/m).
    tt=out.x_out.Time(:);xx=out.x_out.Data(:);vv=interp1(out.v_out.Time(:),out.v_out.Data(:),tt);
    ii=interp1(out.i_out.Time(:),out.i_out.Data(:),tt,'previous');
    ff=interp1(tf,force,tt,'previous');
    accel=9.81-(.0006146/.1)*ii.^2./xx.^2+ff/.1;
    report.velocity_integral_residual_m_s=max(abs(vv-vv(1)-cumtrapz(tt,accel)));
    assert(report.velocity_integral_residual_m_s<.003,'Force/mechanics residual too large.');
end
if ismember(case_id,{'stop','reset'})
    assert(out.x_out.Time(end)<duration && ~strcmp(s.Status,'completed'));
    if strcmp(case_id,'reset'),assert(strcmp(s.Status,'reset_stopped'));end
else
    assert(strcmp(s.Status,'completed') && abs(t(end)-duration)<1e-8);
    tail=x(t>=duration-.2)-reference;
    report.tail_max_error_mm=max(abs(tail))*1000;
    assert(report.min_gap_mm>=6 && report.max_gap_mm<=10 && report.tail_max_error_mm<.05);
end
report.pass=true;save(fullfile(s.OutputFolder,'verification.mat'),'report');disp(report);
    function progress(run)
        if ~isempty(run.Data) && mod(round(run.Data(end,1)/.001),500)==0
            fprintf('Live model t = %.3f s | %s\n',run.Data(end,1),run.Status);
        end
    end
    function actions(run)
        time=run.Data(end,1);
        if strcmp(case_id,'noise_force') && isempty(run.Events) && time>=.5
            assert(run.requestPulse());
        elseif ismember(case_id,{'stop','reset'}) && time>=.3 && ~run.StopRequested
            if strcmp(case_id,'reset'),run.ResetRequested=true;run.requestStop('reset');else,run.requestStop();end
            assert(~run.requestPulse(),'Stopped run accepted a force pulse.');
        end
    end
end
