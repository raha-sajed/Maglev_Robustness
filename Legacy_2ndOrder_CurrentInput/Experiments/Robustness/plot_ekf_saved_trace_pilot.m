function review=plot_ekf_saved_trace_pilot(run_folder)
%PLOT_EKF_SAVED_TRACE_PILOT Plot retained offline estimates, without rerunning.
% review=plot_ekf_saved_trace_pilot(folder) reads ekf_pilot.mat and its CSV.
% Exports two time-response figures and one RMS comparison as PNG/PDF pairs.
% Scores are rechecked against retained arrays; original files are unchanged.
% This is estimator replay, not a noisy closed-loop control demonstration.
if nargin<1 || isempty(run_folder)
    root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
    run_folder=fullfile(root,'Results','Measurement','ekf_saved_trace_pilot_v1','run_001');
end
assert((ischar(run_folder) && isrow(run_folder)) || ...
    (isstring(run_folder) && isscalar(run_folder) && ~ismissing(run_folder)), ...
    'Run folder must be scalar text.');
run_folder=char(run_folder);file=fullfile(run_folder,'ekf_pilot.mat');
assert(isfile(file),'Saved EKF pilot not found.');
info=dir(file);assert(info.bytes<=8*1024^2,'Pilot MAT file exceeds 8 MiB.');
meta=whos('-file',file);assert(sum([meta.bytes])<=32*1024^2,'Decoded pilot exceeds 32 MiB.');
stored=load(file,'report','samples');report=stored.report;samples=stored.samples;clear stored;
assert(strcmp(report.schema,'ekf-saved-trace-pilot-v1') && report.evaluated && ...
    report.simulations_run==0 && ~report.closed_loop_validated && numel(samples)==2, ...
    'Expected the completed two-case offline pilot.');
recorded=readtable(fullfile(run_folder,'estimator_comparison.csv'),'TextType','string');
assert(height(recorded)==6,'Expected six estimator comparison rows.');
checks=verify_metrics(samples,report,recorded);
colors=struct('truth',[.1 .1 .1],'measured',[.7 .7 .7], ...
    'ekf',[.12 .38 .75],'first_order',[.85 .325 .098],'raw',[.65 .65 .65]);
position_error_limit=0;velocity_error_limit=0;velocity_limit=0;tail_limit=0;
for c=1:2
    s=samples{c};t=s.time_s;tail=t>=report.tail_window_s(1);
    position_error_limit=max(position_error_limit,max(abs(1e6* ...
        [s.measured_position_m-s.truth.position_m,s.ekf_estimate(:,1)-s.truth.position_m]),[],'all'));
    errors=velocity_errors(s);
    velocity_error_limit=max(velocity_error_limit,max(abs(errors(2:end,:)),[],'all'));
    speeds=1000*[s.truth.velocity_m_s,s.ekf_estimate(:,2), ...
        s.first_order_velocity_m_s,s.backward_difference_velocity_m_s];
    velocity_limit=max(velocity_limit,max(abs(speeds(2:end,:)),[],'all'));
    tail_limit=max(tail_limit,max(abs(errors(tail,1:2)),[],'all'));
end
position_error_limit=max(1e-3,1.15*position_error_limit);
velocity_error_limit=max(1e-6,1.15*velocity_error_limit);
velocity_limit=max(1e-6,1.15*velocity_limit);tail_limit=max(1e-6,1.15*tail_limit);
parent=fullfile(run_folder,'figures');if ~isfolder(parent),mkdir(parent);end
index=1;
while isfolder(fullfile(parent,sprintf('review_%03d',index))),index=index+1;end
output=fullfile(parent,sprintf('review_%03d',index));mkdir(output);files=strings(0,1);
for c=1:2
    s=samples{c};t=s.time_s;ev=velocity_errors(s);
    fig=figure('Visible','off','Color','w','Position',[100 100 1250 880]);
    cleanup=onCleanup(@() close(fig));
    layout=tiledlayout(fig,3,2,'TileSpacing','compact','Padding','compact');
    title(layout,{sprintf('%s | %s nominal replay | noise %.0f um, seed %d', ...
        char(s.case.CaseID),char(report.controller), ...
        s.case.PositionNoiseStd_m*1e6,s.case.RandomSeed), ...
        'Saved offline estimates | controller did not receive estimated feedback'},'Interpreter','none');
    ax=nexttile(layout);hold(ax,'on');
    curve(ax,t,1000*s.measured_position_m,colors.measured,'Measured');
    curve(ax,t,1000*s.truth.position_m,colors.truth,'True');
    curve(ax,t,1000*s.ekf_estimate(:,1),colors.ekf,'EKF');
    decorate(ax,[0 2],'Gap (mm)','Position');
    ax=nexttile(layout);hold(ax,'on');
    curve(ax,t,1000*s.backward_difference_velocity_m_s,colors.raw,'Backward difference');
    curve(ax,t,1000*s.first_order_velocity_m_s,colors.first_order,'First order');
    curve(ax,t,1000*s.truth.velocity_m_s,colors.truth,'True');
    curve(ax,t,1000*s.ekf_estimate(:,2),colors.ekf,'EKF');
    decorate(ax,[0 2],'Velocity (mm/s)','Velocity | all methods');ylim(ax,[-velocity_limit velocity_limit]);
    ax=nexttile(layout);hold(ax,'on');
    curve(ax,t,1e6*(s.measured_position_m-s.truth.position_m),colors.measured,'Measured');
    curve(ax,t,1e6*(s.ekf_estimate(:,1)-s.truth.position_m),colors.ekf,'EKF');
    decorate(ax,[0 2],'Position estimation error (um)','Position error | estimate minus true');
    ylim(ax,[-position_error_limit position_error_limit]);
    ax=nexttile(layout);hold(ax,'on');
    plot_velocity_errors(ax,t,ev,colors,true);
    decorate(ax,[0 2],'Velocity estimation error (mm/s)','Velocity error | all methods');
    ylim(ax,[-velocity_error_limit velocity_error_limit]);
    ax=nexttile(layout);hold(ax,'on');
    curve(ax,t,1000*s.first_order_velocity_m_s,colors.first_order,'First order');
    curve(ax,t,1000*s.truth.velocity_m_s,colors.truth,'True');
    curve(ax,t,1000*s.ekf_estimate(:,2),colors.ekf,'EKF');
    decorate(ax,[0 .25],'Velocity (mm/s)','Initial transient | raw difference shown above');
    ylim(ax,[-velocity_limit velocity_limit]);
    ax=nexttile(layout);hold(ax,'on');
    plot_velocity_errors(ax,t,ev,colors,false);
    decorate(ax,report.tail_window_s,'Velocity estimation error (mm/s)', ...
        'Tail detail | raw difference shown above');ylim(ax,[-tail_limit tail_limit]);
    files=[files;export_pair(layout,output,char(s.case.CaseID))]; %#ok<AGROW>
    clear cleanup;
end
fig=figure('Visible','off','Color','w','Position',[100 100 1100 650]);
cleanup=onCleanup(@() close(fig));
layout=tiledlayout(fig,2,2,'TileSpacing','compact','Padding','compact');
title(layout,{'Time-weighted RMS estimation errors | one recorded nominal trajectory', ...
    'Whole window: 0.001-2 s | tail: 1.5-2 s | no closed-loop performance claim'});
methods=["EKF";"first_order";"backward_difference"];
fields={'PositionRMSE_mm','VelocityRMSE_mm_s','TailPositionRMSE_mm','TailVelocityRMSE_mm_s'};
labels={'Position RMS (mm)','Velocity RMS (mm/s)','Tail position RMS (mm)','Tail velocity RMS (mm/s)'};
for k=1:4
    values=zeros(3,2);
    for c=1:2
        for m=1:3
            row=recorded(recorded.CaseID==samples{c}.case.CaseID & recorded.Estimator==methods(m),:);
            values(m,c)=row.(fields{k});
        end
    end
    ax=nexttile(layout);b=bar(ax,values,'grouped');
    b(1).FaceColor=[.65 .65 .65];b(2).FaceColor=colors.ekf;
    for c=1:2
        text(ax,b(c).XEndPoints,b(c).YEndPoints,compose('%.3g',values(:,c)), ...
            'HorizontalAlignment','center','VerticalAlignment','bottom','FontSize',9);
    end
    set(ax,'XTick',1:3,'XTickLabel',{'EKF','First order','Backward difference'});
    ylabel(ax,labels{k});grid(ax,'on');ax.XGrid='off';
    ylim(ax,[0 max(1e-12,1.2*max(values,[],'all'))]);
    legend(ax,{'Zero noise','5 um noise'},'Location','northoutside','Orientation','horizontal');
end
files=[files;export_pair(layout,output,'rms_comparison')];clear cleanup;
writetable(checks,fullfile(output,'plot_checks.csv'));
review=struct('schema','ekf-pilot-plot-v1','output_folder',output,'files',files, ...
    'metric_checks_pass',all(checks.Pass),'simulations_run',0,'estimator_runs',0);
disp(checks);
fprintf('Saved three PNG/PDF pairs: %s\nNo estimator rerun or simulation.\n',output);
end

function checks=verify_metrics(samples,report,recorded)
rows=cell(6,1);index=0;
fields={'PositionRMSE_mm','VelocityRMSE_mm_s','VelocityPeakError_mm_s', ...
    'TailPositionRMSE_mm','TailVelocityRMSE_mm_s'};
methods=["EKF";"first_order";"backward_difference"];
for c=1:2
    s=samples{c};t=s.time_s(:);N=numel(t);
    assert(N==report.sample_count && N<=10001 && all(isfinite(t)) && ...
        all(diff(t)>0) && abs(t(1))<1e-12 && abs(t(end)-2)<1e-12);
    assert(isequal(size(s.ekf_estimate),[N 2]));
    vectors={s.measured_position_m,s.truth.position_m,s.truth.velocity_m_s, ...
        s.first_order_velocity_m_s};
    for n=1:numel(vectors)
        assert(isequal(size(vectors{n}),[N 1]) && all(isfinite(vectors{n})));
    end
    assert(isequal(size(s.backward_difference_velocity_m_s),[N 1]) && ...
        isnan(s.backward_difference_velocity_m_s(1)) && ...
        all(isfinite(s.backward_difference_velocity_m_s(2:end))) && ...
        all(isfinite(s.ekf_estimate(:))));
    whole=t>=report.score_window_s(1);tail=t>=report.tail_window_s(1);
    ep=[s.ekf_estimate(:,1)-s.truth.position_m, ...
        s.measured_position_m-s.truth.position_m,s.measured_position_m-s.truth.position_m];
    ev=velocity_errors(s)/1000;
    for m=1:3
        saved=recorded(recorded.CaseID==s.case.CaseID & recorded.Estimator==methods(m),:);
        assert(height(saved)==1 && saved.Controller==report.controller && ...
            saved.RandomSeed==s.case.RandomSeed && ...
            abs(saved.PositionNoiseStd_um-1e6*s.case.PositionNoiseStd_m)<1e-12);
        calculated=[1000*rms_time(t(whole),ep(whole,m)), ...
            1000*rms_time(t(whole),ev(whole,m)),1000*max(abs(ev(whole,m))), ...
            1000*rms_time(t(tail),ep(tail,m)),1000*rms_time(t(tail),ev(tail,m))];
        expected=saved{1,fields};difference=abs(calculated-expected);
        assert(all(isfinite(expected)) && all(difference<=1e-10*max(1,abs(expected))), ...
            'Retained arrays do not reproduce the saved metrics.');
        index=index+1;CaseID=s.case.CaseID;Estimator=methods(m);Pass=true;
        MaxMetricDifference=max(difference);
        rows{index}=table(CaseID,Estimator,Pass,MaxMetricDifference);
    end
end
checks=vertcat(rows{:});
end

function ev=velocity_errors(s)
ev=1000*[s.ekf_estimate(:,2)-s.truth.velocity_m_s, ...
    s.first_order_velocity_m_s-s.truth.velocity_m_s, ...
    s.backward_difference_velocity_m_s-s.truth.velocity_m_s];
end

function value=rms_time(t,error)
value=sqrt(trapz(t,error.^2)/(t(end)-t(1)));
end

function plot_velocity_errors(ax,t,ev,colors,include_raw)
if include_raw,curve(ax,t,ev(:,3),colors.raw,'Backward difference');end
curve(ax,t,ev(:,2),colors.first_order,'First order');
curve(ax,t,ev(:,1),colors.ekf,'EKF');
end

function curve(ax,t,y,color,label)
plot(ax,t,y,'Color',color,'LineWidth',1.1,'DisplayName',label);
end

function decorate(ax,limits,units,heading)
xlim(ax,limits);xlabel(ax,'Time (s)');ylabel(ax,units);title(ax,heading);
grid(ax,'on');legend(ax,'show','Location','best');ax.FontSize=10;
end

function files=export_pair(layout,folder,name)
png=fullfile(folder,[name,'.png']);pdf=fullfile(folder,[name,'.pdf']);
exportgraphics(layout,png,'Resolution',180);
exportgraphics(layout,pdf,'ContentType','vector');
assert(isfile(png) && isfile(pdf),'Figure export failed.');
files=[string(png);string(pdf)];
end
