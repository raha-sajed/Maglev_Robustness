function app = maglev_gui(action)
%MAGLEV_GUI Defense viewer and one-case nominal simulation interface.
% app = maglev_gui() opens the app. Saved-result browsing never runs Simulink.
% maglev_gui('check') validates data adapters without creating a window.
% app = maglev_gui('preview') creates a hidden window for screenshot checks.
% MATLAB R2022a. All controller parameters remain frozen.
if nargin<1, action='open'; end
action=validatestring(action,{'open','preview','check'});
root=fileparts(fileparts(mfilename('fullpath')));
registry=discover_results(root);
if strcmp(action,'check')
    app=check_adapters(root,registry); return;
end
state=struct('busy',false,'records',table(),'folder','','file','', ...
    'registry',registry,'selected',1,'plotted',false);
colors=[0.12 0.38 0.75;0.08 0.58 0.47;0.87 0.43 0.12;0.53 0.32 0.72];
replay=struct('traces',{{}},'time',0,'origin',0,'clock',[], ...
    'timer',[],'playing',false);
fig=uifigure('Name','MagLev | Controller Evaluation','Position',[70 60 1280 810], ...
    'Color',[0.96 0.97 0.99],'Visible','off','CloseRequestFcn',@close_app);
g=uigridlayout(fig,[4 2]); g.RowHeight={62,'1x',225,38};
g.ColumnWidth={285,'1x'}; g.Padding=[18 14 18 12];g.RowSpacing=12;g.ColumnSpacing=16;
header=uipanel(g,'BorderType','none','BackgroundColor',[0.08 0.14 0.25]);
header.Layout.Row=1;header.Layout.Column=[1 2];
hg=uigridlayout(header,[1 2]);hg.ColumnWidth={'1x',260};hg.Padding=[18 8 18 8];
hg.BackgroundColor=header.BackgroundColor;
uilabel(hg,'Text','MAGLEV  /  Controller Evaluation','FontSize',23, ...
    'FontWeight','bold','FontColor',[1 1 1]);
uilabel(hg,'Text','Defense workspace  |  v1','HorizontalAlignment','right', ...
    'FontColor',[0.75 0.82 0.92],'FontSize',13);
side=uipanel(g,'Title','Experiment controls','FontWeight','bold', ...
    'BackgroundColor',[1 1 1]);side.Layout.Row=[2 3];side.Layout.Column=1;
sg=uigridlayout(side,[16 1]);sg.Padding=[14 12 14 12];
sg.RowSpacing=5;
sg.RowHeight={22,32,22,32,22,32,22,32,34,34,22,32,34,34,'1x',60};
uilabel(sg,'Text','Mode','FontWeight','bold');
mode=uidropdown(sg,'Items',{'Saved results','Single nominal run'},'ValueChangedFcn',@mode_changed);
uilabel(sg,'Text','Saved experiment','FontWeight','bold');
dataset=uidropdown(sg,'Items',{'No results'},'ValueChangedFcn',@dataset_changed);
uilabel(sg,'Text','Controller','FontWeight','bold');
controller=uidropdown(sg,'Items',{'All','PID','LQI','SMC','AFSMC'},'ValueChangedFcn',@filter_changed);
uilabel(sg,'Text','Scenario / setting','FontWeight','bold');
scenario=uidropdown(sg,'Items',{'No cases'},'ValueChangedFcn',@filter_changed);
refresh=uibutton(sg,'Text','Refresh saved experiments','ButtonPushedFcn',@refresh_results);
loadtrace=uibutton(sg,'Text','Open selected trace','ButtonPushedFcn',@open_trace);
uilabel(sg,'Text','New run controller','FontWeight','bold');
runcontroller=uidropdown(sg,'Items',{'PID','LQI','SMC','AFSMC'},'Enable','off');
runbutton=uibutton(sg,'Text','Run one nominal case','Enable','off', ...
    'BackgroundColor',[0.12 0.38 0.75],'FontColor',[1 1 1], ...
    'ButtonPushedFcn',@run_case);
exportbutton=uibutton(sg,'Text','Save dashboard image','ButtonPushedFcn',@export_view);
uilabel(sg,'Text',{'Run mode: ideal-state feedback';'9 mm initial gap -> 8 mm reference'; ...
    '0-2 s | frozen controller parameters'},'WordWrap','on','FontColor',[0.3 0.35 0.42]);
uilabel(sg,'Text',{'Measurement results are diagnostic.'; ...
    'Passing common gates does not certify';'numerical convergence or noise robustness.'}, ...
    'WordWrap','on','FontSize',11,'FontColor',[0.48 0.32 0.12]);
plotpanel=uipanel(g,'BorderType','none','BackgroundColor',[1 1 1]);
plotpanel.Layout.Row=2;plotpanel.Layout.Column=2;
panelgrid=uigridlayout(plotpanel,[1 1]);panelgrid.Padding=[0 0 0 0];
tabs=uitabgroup(panelgrid);
response=uitab(tabs,'Title','Response plots');
planttab=uitab(tabs,'Title','Plant animation');
estimatortab=uitab(tabs,'Title','Estimator comparison');
eg=uigridlayout(estimatortab,[6 2]);
eg.RowHeight={40,54,24,'1x','1x',140};eg.ColumnWidth={'1x','1x'};
etools=uigridlayout(eg,[1 4]);etools.Layout.Column=[1 2];
etools.Padding=[0 0 0 0];etools.ColumnWidth={145,'1x',150,90};
showraw=uicheckbox(etools,'Text','Show raw derivative','Value',false, ...
    'ValueChangedFcn',@show_estimator);
estimatorcase=uidropdown(etools,'Items',{'No saved cases'},'Enable','off', ...
    'ValueChangedFcn',@show_estimator);
estimatorwindow=uidropdown(etools,'Items',{'Whole: 0-2 s','Start: 0-0.1 s','Tail: 1.5-2 s'}, ...
    'ItemsData',[0 1 2],'Value',0,'ValueChangedFcn',@show_estimator);
uibutton(etools,'Text','Refresh','ButtonPushedFcn',@refresh_estimators);
estimatorinfo=uilabel(eg,'Text','Open this tab to browse saved estimator comparisons.', ...
    'WordWrap','on');estimatorinfo.Layout.Row=2;estimatorinfo.Layout.Column=[1 2];
ekey=uigridlayout(eg,[1 6]);ekey.Layout.Row=3;ekey.Layout.Column=[1 2];
ekey.Padding=[0 0 0 0];ekey.ColumnWidth={65,85,65,135,160,'1x'};
uilabel(ekey,'Text','-- True','FontColor',[0 0 0],'FontSize',10);
uilabel(ekey,'Text','Measured','FontColor',[.45 .45 .45],'FontSize',10);
uilabel(ekey,'Text','EKF','FontColor',colors(1,:),'FontSize',10);
uilabel(ekey,'Text','Filtered derivative','FontColor',colors(2,:),'FontSize',10);
rawkey=uilabel(ekey,'Text','Raw derivative: hidden','FontColor',colors(3,:),'FontSize',10);
uilabel(ekey,'Text','Second-order (400 rad/s)','FontColor',colors(4,:),'FontSize',10);
eaxes=gobjects(1,4);
for en=1:4
    eaxes(en)=uiaxes(eg);eaxes(en).Layout.Row=4+floor((en-1)/2);
    eaxes(en).Toolbar.Visible='off';
    eaxes(en).Layout.Column=1+mod(en-1,2);
end
estimatormetrics=uitable(eg,'Data',table(),'ColumnEditable',false);
estimatormetrics.Layout.Row=6;estimatormetrics.Layout.Column=[1 2];
estimatorfiles={};estimatorlabels={};estimatorloaded='';
tabs.SelectionChangedFcn=@tab_changed;
pg=uigridlayout(response,[3 2]);pg.RowHeight={56,'1x','1x'};pg.ColumnWidth={'1x','1x'};
info=uilabel(pg,'Text','Select a saved experiment.','WordWrap','on','FontSize',12);
info.Layout.Row=1;info.Layout.Column=[1 2];
position=uiaxes(pg);position.Layout.Row=2;position.Layout.Column=1;
erroraxes=uiaxes(pg);erroraxes.Layout.Row=2;erroraxes.Layout.Column=2;
current=uiaxes(pg);current.Layout.Row=3;current.Layout.Column=1;
velocity=uiaxes(pg);velocity.Layout.Row=3;velocity.Layout.Column=2;
axeslist=[position,erroraxes,current,velocity];
for axisindex=1:numel(axeslist)
    grid(axeslist(axisindex),'on');axeslist(axisindex).FontSize=11;
    xlabel(axeslist(axisindex),'Time (s)');
end
ag=uigridlayout(planttab,[3 2]);ag.RowHeight={'1x',40,46};
ag.ColumnWidth={'1x',260};ag.Padding=[12 8 12 8];
scene=uiaxes(ag);scene.Layout.Row=1;scene.Layout.Column=1;
scene.XLim=[-7 8];scene.YLim=[-5 17];scene.YDir='reverse';
scene.DataAspectRatio=[1 1 1];scene.Visible='off';hold(scene,'on');
title(scene,'Electromagnet and levitated ball');
rectangle(scene,'Position',[-3 -4 6 4],'FaceColor',[.16 .22 .32], ...
    'EdgeColor',[.08 .14 .25],'Curvature',.12);
for coilindex=1:6
    rectangle(scene,'Position',[-2.8 -3.7+(coilindex-1)*.55 5.6 .22], ...
        'FaceColor',[.84 .49 .16],'EdgeColor','none');
end
text(scene,0,-4.5,'Electromagnet','HorizontalAlignment','center','FontWeight','bold');
plot(scene,[-3 3],[0 0],'-','Color',[.08 .14 .25],'LineWidth',3);
referenceguide=plot(scene,[-3.6 3.6],[8 8],'--','Color',[.08 .58 .47]);
text(scene,-6,6,'6 mm limit','Color',[.55 .34 .12],'FontSize',9);
text(scene,-6,10,'10 mm limit','Color',[.55 .34 .12],'FontSize',9);
plot(scene,[-3.6 3.6],[6 6],':','Color',[.7 .55 .35]);
plot(scene,[-3.6 3.6],[10 10],':','Color',[.7 .55 .35]);
ball=rectangle(scene,'Position',[-1.4 8 2.8 2.8],'Curvature',[1 1], ...
    'FaceColor',colors(1,:),'EdgeColor',[.08 .14 .25],'LineWidth',1.5);
gapline=plot(scene,[4.5 4.5],[0 8],'-','Color',[.2 .3 .45],'LineWidth',1.5);
gaptop=plot(scene,[4.1 4.9],[0 0],'-','Color',[.2 .3 .45]);
gapbottom=plot(scene,[4.1 4.9],[8 8],'-','Color',[.2 .3 .45]);
gaptext=text(scene,4.9,4,'8.000 mm','FontWeight','bold','FontSize',11);
text(scene,0,15,'Schematic geometry | gap to ball surface', ...
    'HorizontalAlignment','center','FontSize',10,'Color',[.35 .4 .48]);
readout=uilabel(ag,'Text','Select a saved trace.','WordWrap','on', ...
    'FontSize',12,'FontColor',[.15 .22 .32]);readout.Layout.Row=1;readout.Layout.Column=2;
transport=uigridlayout(ag,[1 5]);transport.Layout.Row=2;transport.Layout.Column=[1 2];
transport.Padding=[0 0 0 0];transport.ColumnWidth={'1x',90,90,60,85};
replaycontroller=uidropdown(transport,'Items',{'No trace'},'Enable','off', ...
    'ValueChangedFcn',@replay_selected);
playbutton=uibutton(transport,'Text','Play','Enable','off','ButtonPushedFcn',@play_pause);
resetbutton=uibutton(transport,'Text','Reset','Enable','off','ButtonPushedFcn',@replay_reset);
uilabel(transport,'Text','Speed');
speed=uidropdown(transport,'Items',{'0.25x','1x','2x'},'ItemsData',[.25 1 2], ...
    'Value',1,'ValueChangedFcn',@speed_changed);
timeline=uislider(ag,'Limits',[0 1],'Enable','off', ...
    'ValueChangingFcn',@seek_replay,'ValueChangedFcn',@seek_replay);
timeline.Layout.Row=3;timeline.Layout.Column=[1 2];
fig.DeleteFcn=@(~,~)stop_replay();
reset_axes();
tablepanel=uipanel(g,'Title','Recorded metrics | select a row to inspect its trace', ...
    'BackgroundColor',[1 1 1]);tablepanel.Layout.Row=3;tablepanel.Layout.Column=2;
tg=uigridlayout(tablepanel,[1 1]);tg.Padding=[6 6 6 6];
metrics=uitable(tg,'Data',table(),'ColumnEditable',false, ...
    'CellSelectionCallback',@row_selected);
if isprop(metrics,'ColumnSortable'),metrics.ColumnSortable=false;end
status=uilabel(g,'Text','Ready | saved results only','FontColor',[0.28 0.34 0.42]);
status.Layout.Row=4;status.Layout.Column=[1 2];
app=struct('Figure',fig,'LoadDataset',@load_dataset,'ExportImage',@export_image, ...
    'Refresh',@refresh_results,'Root',root,'RefreshEstimators',@refresh_estimators);
refresh_results();
if strcmp(action,'open'),fig.Visible='on';end


    function tab_changed(~,~)
        stop_replay();
        offline=tabs.SelectedTab==estimatortab;
        tablepanel.Visible=onoff(~offline);
        if offline,plotpanel.Layout.Row=[2 3];else,plotpanel.Layout.Row=2;end
        if offline && isempty(estimatorfiles),refresh_estimators();end
    end
    function refresh_estimators(varargin)
        if state.busy,return;end
        previous=estimatorloaded;
        [estimatorfiles,estimatorlabels]=estimator_catalog(root);
        if isempty(estimatorfiles)
            estimatorcase.Items={'No saved cases'};estimatorcase.ItemsData=1;
            estimatorcase.Value=1;estimatorcase.Enable='off';
            estimatorinfo.Text='No shared estimator records found. Run run_estimator_comparison first.';
            estimatormetrics.Data=table();for n=1:4,cla(eaxes(n));end
            return;
        end
        estimatorcase.Items=estimatorlabels;estimatorcase.ItemsData=1:numel(estimatorfiles);
        chosen=find(strcmp(estimatorfiles,previous),1);if isempty(chosen),chosen=1;end
        estimatorcase.Value=chosen;estimatorcase.Enable='on';show_estimator();
    end
    function show_estimator(varargin)
        if state.busy || isempty(estimatorfiles),return;end
        try
            file=estimatorfiles{estimatorcase.Value};r=read_estimator_record(file);
            estimatorloaded=file;s=r.source;t=s.time_s;
            names={'EKF','Filtered derivative','Backward difference','Second-order (400 rad/s)'};
            positions=[s.ekf_estimate(:,1),s.measured_position_m, ...
                s.measured_position_m,r.second_order_estimate(:,1)];
            velocities=[s.ekf_estimate(:,2),s.first_order_velocity_m_s, ...
                s.backward_difference_velocity_m_s,r.second_order_estimate(:,2)];
            limits=[0 2];if estimatorwindow.Value==1,limits=[0 .1];
            elseif estimatorwindow.Value==2,limits=[1.5 2];end
            titles={'Velocity estimates','Velocity estimation error', ...
                'Position','Position error'};
            units={'Velocity (mm/s)','Error (mm/s)','Gap (mm)','Error (um)'};
            for n=1:4
                cla(eaxes(n));hold(eaxes(n),'on');grid(eaxes(n),'on');
                title(eaxes(n),titles{n});ylabel(eaxes(n),units{n});
                xlabel(eaxes(n),'Time (s)');xlim(eaxes(n),limits);
            end
            plot(eaxes(1),t,1000*s.truth.velocity_m_s,'k--','DisplayName','True velocity');
            plot(eaxes(3),t,1000*s.truth.position_m,'k--','DisplayName','True position');
            plot(eaxes(3),t,1000*s.measured_position_m,'Color',[.65 .65 .65], ...
                'DisplayName','Measured position');
            active=[1 2 4];
            rawkey.Text='Raw derivative: hidden';
            if showraw.Value,active=1:4;rawkey.Text='Raw derivative: shown';end
            for n=active
                plot(eaxes(1),t,1000*velocities(:,n),'Color',colors(n,:),'DisplayName',names{n});
                plot(eaxes(2),t,1000*(velocities(:,n)-s.truth.velocity_m_s), ...
                    'Color',colors(n,:),'DisplayName',names{n});
                if n==1 || n==4
                    plot(eaxes(3),t,1000*positions(:,n),'Color',colors(n,:),'DisplayName',names{n});
                end
                if n==1 || n==4
                    plot(eaxes(4),t,1e6*(positions(:,n)-s.truth.position_m), ...
                        'Color',colors(n,:),'DisplayName',names{n});
                end
            end
            % Both differentiators output the same measured position.
            plot(eaxes(4),t,1e6*(s.measured_position_m-s.truth.position_m), ...
                'Color',[.65 .65 .65],'DisplayName','Measured position');
            for n=1:4
                legend(eaxes(n),'off');hold(eaxes(n),'off');eaxes(n).Toolbar.Visible='off';
                % Fit the vertical range to the visible time window only.
                curves=findobj(eaxes(n),'Type','line');low=Inf;high=-Inf;
                for curve=curves.'
                    keep=curve.XData>=limits(1) & curve.XData<=limits(2) & isfinite(curve.YData);
                    values=curve.YData(keep);if isempty(values),continue;end
                    low=min(low,min(values));high=max(high,max(values));
                end
                if isfinite(low) && isfinite(high)
                    margin=max(.08*(high-low),1e-6);ylim(eaxes(n),[low-margin high+margin]);
                end
            end
            status.Text='Estimator comparison | offline saved data | all four methods remain in the table.';
            fields={'Estimator','PositionOutputKind','VelocityRMSE_mm_s', ...
                'TailVelocityRMSE_mm_s','VelocityPeakError_mm_s','PositionRMSE_mm', ...
                'TailVelocityBias_mm_s'};
            shown=r.comparison(:,fields);shown.Estimator=string(names(:));
            estimatormetrics.Data=shown;
            estimatormetrics.ColumnName={'Method','Position output','Velocity RMS (mm/s)', ...
                'Tail velocity RMS (mm/s)','Peak velocity error (mm/s)', ...
                'Position RMS (mm)','Tail velocity bias (mm/s)'};
            estimatorinfo.Text=sprintf(['Offline saved-data comparison | LQI path | noise %.0f um | seed %d | m x%.2f, k x%.2f\n', ...
                'Same measurements and times; EKF also uses nominal model and applied current. RMS: 0.001-2 s; tail: 1.5-2 s.\n', ...
                'No closed-loop validation. Raw derivative is optional in plots; all metrics remain in the table.'], ...
                1e6*r.case.PositionNoiseStd_m,r.case.RandomSeed,r.case.MassScale,r.case.KScale);
            estimatorinfo.Tooltip=relative_path(file,root);
        catch exception
            estimatormetrics.Data=table();for n=1:4,cla(eaxes(n));end
            estimatorinfo.Text=['Unavailable estimator record: ',exception.message];fail(exception);
        end
    end

    function reset_axes()
        clear_replay();
        titles={'Position','True tracking error','Applied current','Velocity'};
        units={'Gap (mm)','Error (mm)','Current (A)','Velocity (mm/s)'};
        for n=1:4
            cla(axeslist(n));title(axeslist(n),titles{n});ylabel(axeslist(n),units{n});
            grid(axeslist(n),'on');xlabel(axeslist(n),'Time (s)');
        end
        state.plotted=false;
    end
    function close_app(~,~)
        if state.busy
            status.Text='A case is running. Close after it finishes or use MATLAB Stop.';
            return;
        end
        stop_replay();
        delete(fig);
    end
    function mode_changed(~,~)
        live=strcmp(mode.Value,'Single nominal run');
        runcontroller.Enable=onoff(live);runbutton.Enable=onoff(live);
        if live
            status.Text='One ideal-feedback nominal case; no gain tuning or batch execution.';
        else
            status.Text='Saved-results mode | browsing does not run a simulation.';
        end
    end
    function refresh_results(varargin)
        if state.busy,return;end
        previous=state.file;
        state.registry=discover_results(root);
        if isempty(state.registry)
            dataset.Items={'No results'};dataset.ItemsData=1;dataset.Value=1;
            state.records=table();metrics.Data=table();reset_axes();return;
        end
        dataset.Items={state.registry.label};dataset.ItemsData=1:numel(state.registry);
        preferred=find(strcmp({state.registry.file},previous),1);
        if isempty(preferred)
            preferred=find(contains(string({state.registry.file}), ...
                fullfile('Combined','ideal_feedback_pilot_v1','run_001')),1);
        end
        if isempty(preferred)
            preferred=find(contains(string({state.registry.file}), ...
                fullfile('Disturbance','nominal_force_v1','run_001')),1);
        end
        if isempty(preferred),preferred=1;end
        dataset.Value=preferred;dataset_changed();
    end
    function load_dataset(file)
        assert(~state.busy,'Wait for the active case.');
        data=read_records(file);
        state.records=data;state.file=file;state.folder=fileparts(file);
        dataset.Tooltip=relative_path(file,root);
        controller.Value='All';
        values=unique(case_keys(data),'stable');
        scenario.Items=cellstr(values);scenario.Value=char(values(1));
        filter_changed();
    end
    function dataset_changed(varargin)
        if isempty(state.registry) || state.busy,return;end
        try
            load_dataset(state.registry(dataset.Value).file);
        catch exception
            fail(exception);
        end
    end
    function filter_changed(varargin)
        if state.busy || isempty(state.records),return;end
        keys=case_keys(state.records);keep=keys==string(scenario.Value);
        scenario.Tooltip=scenario.Value;
        if ~strcmp(controller.Value,'All')
            keep=keep & upper(string(state.records.Controller))==string(controller.Value);
        end
        state.selected=find(keep);metrics.Data=display_records(state.records(keep,:));
        metrics.ColumnName=metric_labels(metrics.Data.Properties.VariableNames);
        metrics.Tooltip=['Original recorded values; scroll horizontally for additional metrics. ', ...
            'NaN means unavailable or not applicable. Recovery is measured after pulse end.'];
        plot_records();
    end
    function row_selected(~,event)
        if state.busy || isempty(event.Indices),return;end
        row=event.Indices(1,1);
        if row>numel(state.selected),return;end
        plot_records(state.selected(row));
    end
    function plot_records(indices)
        if nargin<1,indices=state.selected;end
        reset_axes();loaded=0;missing=0;notes=strings(0,1);
        for n=reshape(indices,1,[])
            row=state.records(n,:);
            file=find_trace(state.folder,row,state.file);
            if isempty(file),missing=missing+1;continue;end
            try
                trace=read_trace(file);
                ctrl=char(string(row.Controller));cidx=find(strcmp(ctrl,{'PID','LQI','SMC','AFSMC'}),1);
                if isempty(cidx),cidx=1;end
                label=ctrl;
                if isfield(trace,'ekf_position'),label=[ctrl,' true state'];
                elseif numel(indices)==1,label=[ctrl,' | ',char(case_keys(row))];end
                add_curve(position,trace.x.t,1000*trace.x.y,label,colors(cidx,:));
                add_curve(erroraxes,trace.x.t,1000*(trace.x.y-trace.reference),label,colors(cidx,:));
                add_curve(current,trace.i.t,trace.i.y,label,colors(cidx,:));
                add_curve(velocity,trace.v.t,1000*trace.v.y,label,colors(cidx,:));
                if isfield(trace,'ekf_position')
                    hold(position,'on');hold(velocity,'on');
                    stairs(position,trace.ekf_position.t,1000*trace.ekf_position.y,'--', ...
                        'Color',colors(1,:),'DisplayName','EKF estimate','LineWidth',1);
                    stairs(velocity,trace.ekf_velocity.t,1000*trace.ekf_velocity.y,'--', ...
                        'Color',colors(1,:),'DisplayName','EKF estimate','LineWidth',1);
                end
                loaded=loaded+1;notes(end+1)=string(trace.feedback); %#ok<AGROW>
                trace.label=label;trace.color=colors(cidx,:);
                replay.traces{end+1}=trace;
                clear trace;
            catch exception
                missing=missing+1;notes(end+1)="Trace unavailable: "+string(exception.message); %#ok<AGROW>
            end
        end
        if loaded>0
            reference=recorded_reference(state.folder);
            yline(position,reference*1000,'--','Reference','HandleVisibility','off');
            yline(position,6,':','Lower limit','HandleVisibility','off');
            yline(position,10,':','Upper limit','HandleVisibility','off');
            yline(current,0,':','HandleVisibility','off');yline(current,1,':','HandleVisibility','off');
            for ax=axeslist,legend(ax,'show','Location','best','Interpreter','none');end
        end
        state.plotted=loaded>0;
        prepare_replay();
        relative=relative_path(state.file,root);
        info.Tooltip=relative;
        info.Text=sprintf('%s\nCase: %s | Feedback: %s\nRecorded metrics; display curves may be reduced.', ...
            experiment_label(relative),char(scenario.Value),strjoin(cellstr(unique(notes,'stable')),'; '));
        status.Text=sprintf('Saved results | %d trace(s) displayed | %d unavailable | %s', ...
            loaded,missing,char(scenario.Value));
    end
    function open_trace(~,~)
        if state.busy,return;end
        [name,folder]=uigetfile('*.mat','Open one saved simulation trace',fullfile(root,'Results'));
        if isequal(name,0),return;end
        try
            trace=read_trace(fullfile(folder,name));reset_axes();
            add_curve(position,trace.x.t,trace.x.y*1000,'Saved trace',colors(1,:));
            add_curve(erroraxes,trace.x.t,(trace.x.y-trace.reference)*1000,'Saved trace',colors(1,:));
            add_curve(current,trace.i.t,trace.i.y,'Saved trace',colors(1,:));
            add_curve(velocity,trace.v.t,trace.v.y*1000,'Saved trace',colors(1,:));
            yline(position,trace.reference*1000,'--','Reference','HandleVisibility','off');
            metrics.Data=table();state.plotted=true;
            trace.label='Saved trace';trace.color=colors(1,:);
            replay.traces={trace};prepare_replay();
            info.Text=sprintf('%s\nFeedback: %s | Metrics not inferred from a standalone trace.',name,trace.feedback);
            status.Text='Standalone saved trace | no simulation executed';
        catch exception
            fail(exception);
        end
    end
    function run_case(~,~)
        if state.busy || ~strcmp(mode.Value,'Single nominal run'),return;end
        stop_replay();state.busy=true;set_controls('off');
        done=onCleanup(@() finish_run(fig));
        status.Text='Preparing one nominal case... Runtime limit excludes model loading/compilation.';
        drawnow;
        try
            output=simulate_nominal(root,runcontroller.Value,@update_status);
            state.registry=discover_results(root);
            dataset.Items={state.registry.label};dataset.ItemsData=1:numel(state.registry);
            index=find(strcmp({state.registry.file},fullfile(output,'measurement_metrics.csv')),1);
            dataset.Value=index;
            state.busy=false;load_dataset(fullfile(output,'measurement_metrics.csv'));
            status.Text=['Run saved: ',relative_path(output,root)];
        catch exception
            fail(exception);
        end
        clear done;
    end
    function update_status(text)
        status.Text=text;drawnow limitrate;
    end
    function finish_run(window)
        if ~isvalid(window),return;end
        state.busy=false;set_controls('on');
        live=strcmp(mode.Value,'Single nominal run');
        runcontroller.Enable=onoff(live);runbutton.Enable=onoff(live);
        enable_replay();
    end
    function set_controls(value)
        components={mode,dataset,controller,scenario,refresh,loadtrace,exportbutton, ...
            runcontroller,runbutton,replaycontroller,playbutton,resetbutton,timeline,speed};
        for n=1:numel(components),components{n}.Enable=value;end
    end
    function export_view(~,~)
        [name,folder]=uiputfile('*.png','Save dashboard image','maglev_dashboard.png');
        if isequal(name,0),return;end
        try
            export_image(fullfile(folder,name));
        catch exception
            fail(exception);
        end
    end
    function export_image(file)
        stop_replay();
        drawnow;exportapp(fig,file);
    end
    function fail(exception)
        status.Text=['Error: ',exception.message];
        if strcmp(action,'open'),uialert(fig,exception.message,'Operation unavailable');end
    end
    function stop_replay()
        replay.playing=false;
        if ~isempty(replay.timer) && isvalid(replay.timer)
            stop(replay.timer);delete(replay.timer);
        end
        replay.timer=[];
        if isvalid(playbutton),playbutton.Text='Play';end
    end
    function clear_replay()
        stop_replay();replay.traces={};
        replaycontroller.Items={'No trace'};replaycontroller.ItemsData=1;
        replaycontroller.Value=1;enable_replay();
        ball.Visible='off';gapline.Visible='off';gapbottom.Visible='off';
        gaptop.Visible='off';gaptext.Visible='off';referenceguide.Visible='off';
        readout.Text='No saved trace available for playback.';
    end
    function enable_replay()
        available=~state.busy && ~isempty(replay.traces);
        components={replaycontroller,playbutton,resetbutton,timeline,speed};
        for n=1:numel(components),components{n}.Enable=onoff(available);end
    end
    function prepare_replay()
        if isempty(replay.traces),return;end
        labels=cellfun(@(trace)trace.label,replay.traces,'UniformOutput',false);
        replaycontroller.Items=labels;replaycontroller.ItemsData=1:numel(labels);
        replaycontroller.Value=1;enable_replay();replay_selected();
    end
    function replay_selected(varargin)
        stop_replay();
        if isempty(replay.traces),return;end
        trace=replay.traces{replaycontroller.Value};
        timeline.Limits=[trace.x.t(1) trace.x.t(end)];
        timeline.MajorTicks=linspace(trace.x.t(1),trace.x.t(end),6);
        show_frame(trace.x.t(1));
    end
    function show_frame(time)
        trace=replay.traces{replaycontroller.Value};frame=replay_frame(trace,time);
        replay.time=frame.time;timeline.Value=frame.time;
        gap=frame.gap_mm;shown=min(12,max(0,gap));
        ball.Position=[-1.4 shown 2.8 2.8];ball.FaceColor=trace.color;ball.Visible='on';
        gapline.YData=[0 shown];gapbottom.YData=[shown shown];
        gaptext.Position=[4.9 shown/2 0];gaptext.String=sprintf('%.3f mm',gap);
        referenceguide.YData=1000*trace.reference*[1 1];
        gapline.Visible='on';gapbottom.Visible='on';gaptop.Visible='on';
        gaptext.Visible='on';referenceguide.Visible='on';
        envelope='Inside 6-10 mm gap range';
        if gap<6 || gap>10,envelope='Outside 6-10 mm gap range';end
        if gap<0 || gap>12,envelope=[envelope,' | drawing clipped'];end
        readout.Text=sprintf(['%s\nTime: %.3f / %.3f s\nGap: %.4f mm\n' ...
            'Reference: %.3f mm\nError: %.4f mm\nCurrent: %.4f A\n' ...
            'Velocity: %.3f mm/s\n%s\n\nSaved-data replay\n%s'], ...
            trace.label,frame.time,trace.x.t(end),gap,1000*trace.reference, ...
            gap-1000*trace.reference,frame.current_A,frame.velocity_mm_s,envelope,trace.feedback);
    end
    function play_pause(~,~)
        if state.busy || isempty(replay.traces),return;end
        if replay.playing,stop_replay();return;end
        if replay.time>=timeline.Limits(2),show_frame(timeline.Limits(1));end
        replay.origin=replay.time;replay.clock=tic;replay.playing=true;
        playbutton.Text='Pause';
        replay.timer=timer('ExecutionMode','fixedSpacing','Period',.05, ...
            'TimerFcn',@replay_tick,'ErrorFcn',@replay_error);
        start(replay.timer);
    end
    function replay_tick(~,~)
        if ~isvalid(fig) || state.busy || ~replay.playing,stop_replay();return;end
        time=min(timeline.Limits(2),replay.origin+toc(replay.clock)*speed.Value);
        show_frame(time);
        if time>=timeline.Limits(2),stop_replay();end
    end
    function replay_error(~,~)
        stop_replay();
        if isvalid(fig),status.Text='Playback stopped; the saved results remain available.';end
    end
    function seek_replay(~,event)
        stop_replay();
        if ~state.busy && ~isempty(replay.traces),show_frame(event.Value);end
    end
    function replay_reset(~,~)
        stop_replay();
        if ~isempty(replay.traces),show_frame(timeline.Limits(1));end
    end
    function speed_changed(~,~)
        replay.origin=replay.time;replay.clock=tic;
    end
end

function frame=replay_frame(trace,time)
% Interpolate bounded display arrays only; never create a time-by-time matrix.
time=min(trace.x.t(end),max(trace.x.t(1),time));
frame=struct('time',time,'gap_mm',1000*interp1(trace.x.t,trace.x.y,time,'linear'), ...
    'current_A',sample_replay_signal(trace.i,time), ...
    'velocity_mm_s',1000*sample_replay_signal(trace.v,time));
end

function value=sample_replay_signal(signal,time)
% Keep auxiliary channels within their own logged time ranges.
time=min(signal.t(end),max(signal.t(1),time));
value=interp1(signal.t,signal.y,time,'linear');
end

function value=onoff(condition)
if condition,value='on';else,value='off';end
end


function [files,labels]=estimator_catalog(root)
% Catalog only: read a small CSV; load a single bounded record on selection.
files={};labels={};parent=fullfile(root,'Results','Measurement','estimator_comparison_v1');
runs=dir(fullfile(parent,'run_*'));runs=runs([runs.isdir]);
for n=numel(runs):-1:1
    folder=fullfile(parent,runs(n).name);csv=fullfile(folder,'estimator_comparison.csv');
    if ~isfile(csv),continue;end
    info=dir(csv);assert(info.bytes<=1024^2,'Estimator catalog exceeds 1 MiB.');
    rows=readtable(csv,'TextType','string');ids=unique(rows.CaseID,'stable');
    for k=1:numel(ids)
        candidates=dir(fullfile(folder,'case_*.mat'));
        % Case order matches the frozen eight-case plan, including partial runs.
        planids=["nominal_zero_noise";compose("nominal_noise_5um_seed_%03d",(1:5).'); ...
            "mass_low_k_high_noise_5um";"mass_high_k_low_noise_5um"];
        index=find(planids==ids(k));assert(isscalar(index),'Unknown shared estimator case.');
        file=fullfile(folder,sprintf('case_%03d.mat',index));
        if isempty(candidates) || ~isfile(file),continue;end
        row=rows(find(rows.CaseID==ids(k),1),:);
        if index==1,label='Nominal | no noise';
        elseif index<=6,label=sprintf('Nominal | 5 um noise | seed %d',row.RandomSeed);
        elseif index==7,label='Mass -5%, coefficient +5% | 5 um noise | seed 1';
        else,label='Mass +5%, coefficient -5% | 5 um noise | seed 1';
        end
        files{end+1}=file;labels{end+1}=[label,' | ',runs(n).name]; %#ok<AGROW>
    end
end
end

function r=read_estimator_record(file)
info=dir(file);assert(~isempty(info) && info.bytes<=8*1024^2,'Missing or oversized estimator record.');
meta=whos('-file',file);assert(sum([meta.bytes])<=32*1024^2 && ismember('record',{meta.name}), ...
    'Invalid estimator payload.');
data=load(file,'record');r=data.record;
assert(strcmp(r.schema,'shared-estimator-record-v1') && ...
    r.checks.FiniteSecondOrderStates && r.checks.ReferenceMetricsMatch);
s=r.source;t=s.time_s;assert(isequal(size(t),[2001 1]) && all(isfinite(t)) && ...
    all(abs(diff(t)-.001)<1e-12) && abs(t(1))<1e-12 && abs(t(end)-2)<1e-12);
for value={s.measured_position_m,s.truth.position_m,s.truth.velocity_m_s,s.first_order_velocity_m_s}
    assert(isequal(size(value{1}),size(t)) && all(isfinite(value{1})));
end
assert(isequal(size(s.ekf_estimate),[2001 2]) && all(isfinite(s.ekf_estimate(:))) && ...
    isequal(size(r.second_order_estimate),[2001 2]) && all(isfinite(r.second_order_estimate(:))));
assert(isequal(size(s.backward_difference_velocity_m_s),size(t)) && ...
    all(isfinite(s.backward_difference_velocity_m_s(2:end))));
assert(height(r.comparison)==4 && isequal(string(r.comparison.Estimator), ...
    ["EKF";"first_order";"backward_difference";"second_order_400"]));
assert(all(string(r.comparison.CaseID)==string(r.case.CaseID)));
assert(isequal(string(r.comparison.PositionOutputKind), ...
    ["state_estimate";"measurement";"measurement";"state_estimate"]));
velocities=[s.ekf_estimate(:,2),s.first_order_velocity_m_s, ...
    s.backward_difference_velocity_m_s,r.second_order_estimate(:,2)];
for n=1:4
    error=velocities(:,n)-s.truth.velocity_m_s;
    masks={t>=.001,t>=1.5};fields={'VelocityRMSE_mm_s','TailVelocityRMSE_mm_s'};
    for k=1:2
        keep=masks{k};value=1000*sqrt(trapz(t(keep),error(keep).^2)/(t(find(keep,1,'last'))-t(find(keep,1))));
        saved=r.comparison.(fields{k})(n);
        assert(isfinite(saved) && abs(value-saved)<=1e-10*max(1,abs(saved)), ...
            'Estimator curve and recorded velocity metric differ.');
    end
end
end

function registry=discover_results(root)
% Catalog tables only; never scan/load MAT payloads or archived attempts.
registry=struct('file',{},'label',{});
allowed={'all_results.csv','measurement_metrics.csv','ideal_metrics.csv'};
files=dir(fullfile(root,'Results','**','*.csv'));
extra=fullfile(root,'Experiments','Robustness','parameter_uncertainty_all_results.csv');
for k=1:numel(files)
    if ~ismember(files(k).name,allowed),continue;end
    file=fullfile(files(k).folder,files(k).name);relative=relative_path(file,root);
    if contains(['/',relative,'/'],'/archive/'),continue;end
    registry(end+1)=struct('file',file,'label',experiment_label(relative)); %#ok<AGROW>
end
if isfile(extra)
    registry(end+1)=struct('file',extra,'label','Parameter uncertainty | retained results');
end
if ~isempty(registry)
    [~,order]=sort(string({registry.label}));registry=registry(order);
end
end

function label=experiment_label(relative)
% Labels describe experiments; routing continues to use the actual CSV path.
parts=strsplit(strrep(char(relative),'\','/'),'/');
if numel(parts)<4 || ~strcmp(parts{1},'Results')
    label='Parameter uncertainty | retained results';return;
end
category=parts{2};campaign=parts{3};tablefile=parts{end};
switch campaign
    case 'ideal_feedback_pilot_v1'
        label='Combined robustness | ideal feedback';
    case 'nominal_force_v1'
        label='Force disturbance tests | ideal feedback';
    case 'solver_sensitivity_v1'
        if strcmp(category,'Disturbance')
            label='Force tests | solver sensitivity';
        else
            label='Measurement solver sensitivity';
        end
    case 'path_sensitivity_v1'
        label='Measurement path sensitivity';
    case 'solver_diagnosis_v1'
        label='Measurement solver diagnosis';
    case 'velocity_isolation_v1'
        label='Velocity feedback isolation';
    case 'smc_continuous_estimator_v1'
        label='SMC | continuous-output estimator';
    case 'smc_ekf_sanity_v1'
        label='SMC + EKF | closed loop | zero noise';
    case 'smc_ekf_noise_pilot_v1'
        label='SMC + EKF | closed loop | 5 um noise, seed 1';
    case 'smc_estimated_state_v1'
        label='SMC | estimated position and velocity';
    case 'afsmc_adaptation_ablation_v1'
        label='AFSMC | adaptation on/off';
    case 'nominal_v1'
        label='Nominal controller test | ideal feedback';
    otherwise
        token=regexp(campaign,'^(pid|lqi|smc|afsmc)_zero_noise_v\d+$','tokens','once');
        if ~isempty(token)
            if strcmp(tablefile,'ideal_metrics.csv')
                label=[upper(token{1}),' | ideal feedback baseline'];
            else
                label=[upper(token{1}),' | sampled feedback, zero noise'];
            end
        else
            label=[category,' | ',strrep(campaign,'_',' ')];
        end
end
% Preserve version, run and nested settings so distinct datasets stay distinct.
version=regexp(campaign,'_v(\d+)$','tokens','once');
if ~isempty(version),label=[label,' | v',version{1}];end
for n=4:numel(parts)-1
    part=parts{n};run=regexp(part,'^run_(\d+)$','tokens','once');
    omega=regexp(part,'^omega_(\d+)$','tokens','once');
    if ~isempty(run)
        detail=['Run ',run{1}];
    elseif ~isempty(omega)
        detail=['Bandwidth ',omega{1},' rad/s'];
    else
        switch part
            case 'step_half',detail='Half solver step';
            case 'step_quarter',detail='Quarter solver step';
            case 'tight',detail='Tighter solver tolerances';
            otherwise,detail=strrep(part,'_',' ');
        end
    end
    label=[label,' | ',detail]; %#ok<AGROW>
end
end

function records=read_records(file)
records=readtable(file,'TextType','string');
assert(~isempty(records) && ismember('Controller',records.Properties.VariableNames), ...
    'This table has no recorded controller cases.');
records.Controller=upper(string(records.Controller));
if ismember('FeedbackMode',records.Properties.VariableNames) && ...
        all(string(records.FeedbackMode)=="ekf_estimated_state")
    file=fullfile(fileparts(file),'estimation_metrics.csv');
    if isfile(file)
        meta=dir(file);assert(meta.bytes<=1024^2,'Estimator metric table exceeds 1 MiB.');
        saved=readtable(file);assert(height(saved)==height(records));
        records.PositionEstimationRMSE_mm=saved.PositionRMSE_mm;
        records.VelocityEstimationRMSE_mm_s=saved.VelocityRMSE_mm_s;
        records.VelocityEstimationPeakError_mm_s=saved.VelocityPeakError_mm_s;
    end
end
end

function keys=case_keys(records)
% Explicit adapters preserve setting/scenario distinctions across campaigns.
names=records.Properties.VariableNames;keys=repmat("nominal",height(records),1);
if ismember('ScenarioID',names),keys=string(records.ScenarioID);end
for field={'SettingID','SolverSetting','FeedbackMode','AdaptationMode','InputMode'}
    name=field{1};
    if ismember(name,names),values=string(records.(name));values(values=="ekf_estimated_state")="EKF state feedback";
        keys=keys+" | "+values;end
end
if ismember('FeedbackMode',names) && ismember('PositionNoiseStd_m',names)
    for n=1:height(records)
        if string(records.FeedbackMode(n))~="ekf_estimated_state",continue;end
        if records.PositionNoiseStd_m(n)==0
            keys(n)=keys(n)+" | zero noise";
        else
            keys(n)=keys(n)+compose(" | %.0f um noise",1e6*records.PositionNoiseStd_m(n));
            if ismember('RandomSeed',names),keys(n)=keys(n)+compose(" | seed %d",records.RandomSeed(n));end
        end
    end
end
end

function display=display_records(records)
% Present equivalent saved metric names consistently, without recomputation.
aliases={'TailRMSError_mm','TailRMSE_mm';'TailMaxError_mm','TailPeakAbsError_mm'};
for k=1:size(aliases,1)
    source=aliases{k,1};target=aliases{k,2};
    if ismember(source,records.Properties.VariableNames) && ...
            ~ismember(target,records.Properties.VariableNames)
        records.(target)=records.(source);
    end
end
% The selected scenario/setting is shown above the plots, not repeated per row.
fields={'Controller','Status','Accepted','CommonGatePass','DiagnosticPass', ...
    'RMSE_mm','PostDisturbancePeakError_mm','RecoveryTime_s', ...
    'TailRMSE_mm','TailPeakAbsError_mm','SteadyError_mm','PostDisturbanceRMSE_mm', ...
    'MaxCurrent_A','MinCurrent_A','SaturationDuration_s','RawCurrentFeasible', ...
    'PositionEstimationRMSE_mm','VelocityEstimationRMSE_mm_s', ...
    'VelocityEstimationPeakError_mm_s','FailureReason'};
keep=fields(ismember(fields,records.Properties.VariableNames));display=records(:,keep);
end

function file=find_trace(folder,row,tablefile)
file='';candidates={};names=row.Properties.VariableNames;
controller=char(lower(string(row.Controller)));
if ismember('CaseID',names)
    id=char(string(row.CaseID));candidates={[id,'_trace.mat'],[id,'.mat']};
end
for field={'SolverSetting','SettingID','FeedbackMode'}
    name=field{1};
    if ismember(name,names)
        id=[controller,'_',char(string(row.(name)))];
        candidates=[candidates,{[id,'.mat'],[id,'_trace.mat']}]; %#ok<AGROW>
    end
end
if ismember('ScenarioID',names)
    id=[upper(controller),'_',char(string(row.ScenarioID))];
    candidates=[candidates,{fullfile('traces',[id,'.mat']),[id,'.mat']}];
end
[~,name]=fileparts(tablefile);
if strcmp(name,'ideal_metrics'),candidates=[candidates,{'ideal_trace.mat'}];
elseif strcmp(name,'measurement_metrics'),candidates=[candidates,{'measurement_trace.mat'}];end
for k=1:numel(candidates)
    candidate=fullfile(folder,candidates{k});
    if isfile(candidate),file=candidate;return;end
end
end

function trace=read_trace(file)
% Load one recognized SimulationOutput only; avoid loading campaigns/inputs.
meta=whos('-file',file);names={meta.name};variable='';
for candidate={'out','measured_out','ideal_out','sim_out','simulation_output'}
    if ismember(candidate{1},names),variable=candidate{1};break;end
end
assert(~isempty(variable),'No recognized simulation trace variable in this MAT file.');
info=dir(file);assert(info.bytes<=128*1024^2,'MAT file exceeds the viewer size limit.');
item=meta(strcmp(names,variable));
assert(item.bytes<=128*1024^2,'Trace exceeds the 128 MiB viewer payload limit.');
loaded=load(file,variable);out=loaded.(variable);
trace=struct('x',read_signal(out,'x_out'),'v',read_signal(out,'v_out'), ...
    'i',read_signal(out,'i_out'),'reference',0.008,'feedback','Ideal-state feedback');
settings=[];
inputfile=fullfile(fileparts(file),'inputs.mat');
if isfile(inputfile)
    inputmeta=whos('-file',inputfile);inputnames={inputmeta.name};
    if ismember('settings',inputnames)
        item=inputmeta(strcmp(inputnames,'settings'));assert(item.bytes<=1024^2);
        saved=load(inputfile,'settings');settings=saved.settings;
    end
    if ismember('cfg',inputnames)
        data=load(inputfile,'cfg');trace.reference=data.cfg.test.x_reference;
    elseif ismember('metadata',inputnames)
        data=load(inputfile,'metadata');trace.reference=data.metadata.cfg.test.x_reference;
    elseif ismember('inputs',inputnames)
        data=load(inputfile,'inputs');trace.reference=data.inputs.cfg.test.x_reference;
    end
end
assert(isscalar(trace.reference) && isfinite(trace.reference),'Invalid recorded reference.');
if isa(out,'Simulink.SimulationOutput')
    variables=out.who;
elseif isstruct(out)
    variables=fieldnames(out);
else
    error('Unsupported saved trace container.');
end
if ismember('x_meas_out',variables)
    trace.feedback='Sampled measurement diagnostic; convergence/noise robustness not certified';
end
if isstruct(settings) && isfield(settings,'feedback_mode') && ...
        strcmp(settings.feedback_mode,'ekf_estimated_state')
    assert(all(ismember({'p_hat_out','v_hat_out'},variables)));
    trace.ekf_position=read_signal(out,'p_hat_out');
    trace.ekf_velocity=read_signal(out,'v_hat_out');
    trace.feedback=sprintf(['Closed-loop EKF state feedback | noise %.0f um, seed %d | ', ...
        '1 ms sensor/current hold; nominal pilot'],1e6*settings.noise_std_m,settings.seed);
end
end

function signal=read_signal(out,name)
if isa(out,'Simulink.SimulationOutput'),value=out.get(name);else,value=out.(name);end
assert(isa(value,'timeseries'),'Expected timeseries log: %s',name);
t=value.Time(:);y=value.Data(:);
assert(numel(t)==numel(y) && numel(t)>=2 && all(isfinite([t;y])) && all(diff(t)>0), ...
    'Invalid scalar trace: %s',name);
% Display reduction only; recorded metrics are never recalculated from this.
if numel(t)>6000
    indices=unique(round(linspace(1,numel(t),6000)));t=t(indices);y=y(indices);
end
signal=struct('t',t,'y',y);
end

function add_curve(ax,t,y,label,color)
hold(ax,'on');plot(ax,t,y,'LineWidth',1.3,'DisplayName',label,'Color',color);
end

function relative=relative_path(file,root)
relative=strrep(file,[root,filesep],'');relative=strrep(relative,filesep,'/');
end

function output=simulate_nominal(root,controller,status)
% A single ideal-feedback run in an unsaved temporary copy of the source SLX.
folder=fullfile(root,'Experiments','Robustness');oldpath=path;
path_cleanup=onCleanup(@() path(oldpath));addpath(folder);
cfg=common_experiment_config();scenarios=readtable(fullfile(folder, ...
    'parameter_uncertainty_scenarios.csv'),'TextType','string');
scenario=scenarios(string(scenarios.ScenarioID)=="P000_NOMINAL",:);
assert(height(scenario)==1,'Expected one nominal scenario.');
model='maglev_gui_nominal';assert(~bdIsLoaded(model),'Close the previous temporary GUI model.');
source=char(cfg.models(cfg.controllers==string(controller)));was_loaded=bdIsLoaded(source);
if was_loaded,assert(strcmp(get_param(source,'Dirty'),'off'),'Save unsaved source-model changes first.');end
source_cleanup=onCleanup(@() close_source(source,was_loaded));
parent=fullfile(root,'Results','GUI','nominal_v1');index=1;
while isfolder(fullfile(parent,sprintf('run_%03d',index))),index=index+1;end
output=fullfile(parent,sprintf('run_%03d',index));mkdir(output);
resource=struct('max_run_time_s',60,'max_log_points',100000,'stop_on_position_exit',true);
metadata=struct('schema','maglev-gui-nominal-v1','controller',controller, ...
    'feedback_mode','ideal_state','matlab_version',version,'cfg',cfg,'resource',resource, ...
    'controller_sha256',hash_file(resolve_parameter(root,controller)), ...
    'model_sha256',hash_file(fullfile(folder,[source,'.slx'])), ...
    'gui_sha256',hash_file(mfilename('fullpath')));
save(fullfile(output,'inputs.mat'),'metadata','scenario');
try
    [original,~]=make_controller_sim_input(controller,scenario,root,folder,cfg);
    scratch=tempname;mkdir(scratch);
    cleanup=onCleanup(@() remove_model(model,scratch));
    copyfile(fullfile(folder,[source,'.slx']),fullfile(scratch,[model,'.slx']));
    load_system(fullfile(scratch,[model,'.slx']));install_guard(model,cfg);
    input=Simulink.SimulationInput(model);
    for k=1:numel(original.Variables)
        variable=original.Variables(k);input=input.setVariable(variable.Name,variable.Value);
    end
    input=input.setModelParameter('SolverType',cfg.solver.type,'Solver',cfg.solver.name, ...
        'StartTime',num2str(cfg.test.start_time),'StopTime',num2str(cfg.test.stop_time), ...
        'MaxStep',cfg.solver.max_step,'RelTol',cfg.solver.rel_tol,'AbsTol',cfg.solver.abs_tol, ...
        'ReturnWorkspaceOutputs','on','SimulationMode','normal','TimeOut',resource.max_run_time_s, ...
        'SaveTime','off','SaveState','off','SaveOutput','off','SignalLogging','off');
    logs=find_system(model,'SearchDepth',1,'BlockType','ToWorkspace');
    for k=1:numel(logs),set_param(logs{k},'MaxDataPoints','100000','Decimation','1');end
    status(['Running ',controller,' | one nominal case | simulator timeout: 60 s']);
    start=tic;out=sim(input);runtime=toc(start);
    save(fullfile(output,'measurement_trace.mat'),'out','metadata','-v7.3');
    row=calculate_common_metrics(out,controller,scenario,cfg);
    row.Status="incomplete";if row.RunCompletionPass,row.Status="completed";end
    row.Runtime_s=runtime;row.FeedbackMode="ideal_state";
    metrics=struct2table(row);writetable(metrics,fullfile(output,'measurement_metrics.csv'));
    if ismember('i_cmd_out',out.who)
        raw=out.i_cmd_out.Data(:);
        metrics.RawCurrentFeasible=all(isfinite(raw)) && ...
            min(raw)>=cfg.test.current_min-1e-10 && max(raw)<=cfg.test.current_max+1e-10;
        writetable(metrics,fullfile(output,'measurement_metrics.csv'));
    end
    nominal_match=compare_nominal_baselines(metrics);
    writetable(nominal_match,fullfile(output,'ideal_nominal_match.csv'));
    clear out cleanup;
catch exception
    save(fullfile(output,'failure.mat'),'exception','metadata');rethrow(exception);
end
end

function file=resolve_parameter(root,controller)
folders=struct('PID','PID','LQI','LQI','SMC','SMC','AFSMC','Adaptive_Fuzzy_SMC');
file=fullfile(root,'Controllers',folders.(controller),[lower(controller),'_final.mat']);
end

function result=hash_file(file)
if ~isfile(file) && isfile([file,'.m']),file=[file,'.m'];end
fid=fopen(file,'rb');assert(fid~=-1,'Missing provenance file: %s',file);
cleanup=onCleanup(@() fclose(fid));bytes=fread(fid,inf,'*uint8');
digest=java.security.MessageDigest.getInstance('SHA-256');digest.update(bytes);
result=lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[]));
end

function install_guard(model,cfg)
limits=[cfg.limits.position_min,cfg.limits.position_max];ops={'<','>'};
for k=1:2
    prefix=sprintf('GUI_Gap%d',k);
    add_block('simulink/Sources/Constant',[model,'/',prefix],'Value',num2str(limits(k),17));
    add_block('simulink/Logic and Bit Operations/Relational Operator', ...
        [model,'/',prefix,'Exit'],'Operator',ops{k});
    add_line(model,'Demux/1',[prefix,'Exit/1'],'autorouting','on');
    add_line(model,[prefix,'/1'],[prefix,'Exit/2'],'autorouting','on');
end
add_block('simulink/Logic and Bit Operations/Logical Operator', ...
    [model,'/GUI_EnvelopeExit'],'Operator','OR','Inputs','2');
add_block('simulink/Sinks/Stop Simulation',[model,'/GUI_Stop']);
add_line(model,'GUI_Gap1Exit/1','GUI_EnvelopeExit/1','autorouting','on');
add_line(model,'GUI_Gap2Exit/1','GUI_EnvelopeExit/2','autorouting','on');
add_line(model,'GUI_EnvelopeExit/1','GUI_Stop/1','autorouting','on');
end

function close_source(source,was_loaded)
if ~was_loaded && bdIsLoaded(source),close_system(source,0);end
end

function remove_model(model,scratch)
if bdIsLoaded(model),close_system(model,0);end
if isfolder(scratch),rmdir(scratch,'s');end
end

function report=check_adapters(root,registry)
% Read-only checks: saved datasets, trace routing, units and catalog exclusions.
assert(~isempty(registry),'No saved experiments discovered.');
assert(numel(unique(string({registry.label})))==numel(registry), ...
    'Experiment labels must identify datasets uniquely.');
for k=1:numel(registry)
    assert(~contains(relative_path(registry(k).file,root),'/archive/'));
    assert(~contains(registry(k).label,'.csv'),'Experiment labels must hide CSV filenames.');
    data=read_records(registry(k).file);keys=case_keys(data);
    assert(numel(keys)==height(data));display_records(data);
end
% Combined pilot must expose acceptance, pulse response and original tail values.
combined=fullfile(root,'Results','Combined','ideal_feedback_pilot_v1','run_001','all_results.csv');
if isfile(combined)
    original=read_records(combined);shown=display_records(original);
    required={'Accepted','PostDisturbancePeakError_mm','RecoveryTime_s', ...
        'TailRMSE_mm','TailPeakAbsError_mm','SaturationDuration_s'};
    assert(all(ismember(required,shown.Properties.VariableNames)), ...
        'Combined pilot display is missing required recorded metrics.');
    assert(isequaln(shown.TailRMSE_mm,original.TailRMSError_mm) && ...
        isequaln(shown.TailPeakAbsError_mm,original.TailMaxError_mm), ...
        'Displayed tail metrics must equal their recorded values.');
    assert(isequaln(shown.Accepted,original.Accepted) && ...
        isequaln(shown.RecoveryTime_s,original.RecoveryTime_s) && ...
        isequaln(shown.PostDisturbancePeakError_mm,original.PostDisturbancePeakError_mm));
end
file=fullfile(root,'Results','Disturbance','nominal_force_v1','run_001','all_results.csv');
data=read_records(file);
for controller={'PID','LQI','SMC','AFSMC'}
    row=data(find(data.Controller==string(controller{1}),1),:);
    tracefile=find_trace(fileparts(file),row,file);assert(isfile(tracefile));
    trace=read_trace(tracefile);assert(trace.reference==.008 && numel(trace.x.t)<=6000);
    assert(trace.x.t(1)==0 && abs(trace.x.t(end)-5)<1e-8);
    frame=replay_frame(trace,trace.x.t(end));
    assert(abs(frame.gap_mm-1000*trace.x.y(end))<1e-10);clear trace;
end
file=fullfile(root,'Results','Measurement','smc_estimated_state_v1','run_001','measurement_metrics.csv');
data=read_records(file);trace=read_trace(find_trace(fileparts(file),data(1,:),file));
assert(contains(trace.feedback,'diagnostic'));
% Nonuniform and unequal channel grids, duration, clamping and unit conversion.
synthetic=struct('x',struct('t',[0;1;5],'y',[.009;.008;.007]), ...
    'i',struct('t',[.2;2;4],'y',[.1;.3;.5]), ...
    'v',struct('t',[0;3;5],'y',[.003;0;-.002]));
frame=replay_frame(synthetic,3);
assert(frame.time==3 && abs(frame.gap_mm-7.5)<1e-12);
assert(abs(frame.current_A-.4)<1e-12 && abs(frame.velocity_mm_s)<1e-12);
frame=replay_frame(synthetic,-1);
assert(frame.time==0 && frame.gap_mm==9 && frame.current_A==.1);
frame=replay_frame(synthetic,10);
assert(frame.time==5 && frame.gap_mm==7 && frame.current_A==.5);
% Closed-loop EKF records must retain feedback identity and estimator scores.
closed_loop_cases=0;
for family={'smc_ekf_sanity_v1','smc_ekf_noise_pilot_v1'}
    file=fullfile(root,'Results','Measurement',family{1},'run_002','measurement_metrics.csv');
    if ~isfile(file),continue;end
    data=read_records(file);shown=display_records(data);
    assert(height(data)==1 && data.Accepted && data.DiagnosticPass && data.CommonGatePass);
    assert(ismember('VelocityEstimationRMSE_mm_s',shown.Properties.VariableNames) && ...
        shown.VelocityEstimationRMSE_mm_s==data.VelocityEstimationRMSE_mm_s);
    trace=read_trace(find_trace(fileparts(file),data(1,:),file));
    assert(contains(trace.feedback,'Closed-loop EKF') && isfield(trace,'ekf_position') && ...
        numel(trace.ekf_velocity.t)<=6000 && abs(trace.x.t(end)-2)<1e-8);
    assert(contains(experiment_label(relative_path(file,root)),'SMC + EKF'));
    assert(contains(case_keys(data),'EKF state feedback'));
    closed_loop_cases=closed_loop_cases+1;
end
[estimatorfiles,~]=estimator_catalog(root);
for k=1:numel(estimatorfiles),read_estimator_record(estimatorfiles{k});end
report=struct('pass',true,'dataset_count',numel(registry), ...
    'estimator_case_count',numel(estimatorfiles),'ekf_closed_loop_case_count',closed_loop_cases, ...
    'simulations_run',0,'estimator_runs',0);
disp(report);
end

function value=recorded_reference(folder)
value=.008;file=fullfile(folder,'inputs.mat');
if ~isfile(file),return;end
meta=whos('-file',file);names={meta.name};
if ismember('cfg',names)
    data=load(file,'cfg');value=data.cfg.test.x_reference;
elseif ismember('metadata',names)
    data=load(file,'metadata');value=data.metadata.cfg.test.x_reference;
elseif ismember('inputs',names)
    data=load(file,'inputs');value=data.inputs.cfg.test.x_reference;
end
end

function labels=metric_labels(names)
labels=names;
map=struct('Controller','Controller','ScenarioID','Scenario', ...
    'SettingID','Measurement setting','SolverSetting','Solver setting', ...
    'FeedbackMode','Feedback mode','AdaptationMode','Adaptation', ...
    'Status','Run status','CommonGatePass','Operating gates', ...
    'Accepted','Recorded acceptance', ...
    'DiagnosticPass','Diagnostics','RMSE_mm','Tracking RMS (mm)', ...
    'SteadyError_mm','Final mean error (mm)','TailRMSE_mm','Tail RMS (mm)', ...
    'TailPeakAbsError_mm','Tail peak error (mm)','MaxCurrent_A','Max current (A)', ...
    'PostDisturbancePeakError_mm','Post-start peak error (mm)', ...
    'PostDisturbanceRMSE_mm','Post-start RMS (mm)','RecoveryTime_s','Recovery delay (s)', ...
    'SaturationDuration_s','Saturation duration (s)', ...
    'MinCurrent_A','Min current (A)','RawCurrentFeasible','Raw command feasible', ...
    'PositionEstimationRMSE_mm','Position estimation RMS (mm)', ...
    'VelocityEstimationRMSE_mm_s','Velocity estimation RMS (mm/s)', ...
    'VelocityEstimationPeakError_mm_s','Peak velocity estimation error (mm/s)', ...
    'FailureReason','Recorded failure');
for k=1:numel(names)
    if isfield(map,names{k}),labels{k}=map.(names{k});end
end
end
