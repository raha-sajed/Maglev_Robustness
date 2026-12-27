function app=maglev_live_lab(action,root)
%MAGLEV_LIVE_LAB Independent live Simulink laboratory; old GUI is untouched.
% addpath(fullfile(projectRoot,'GUI','LiveLab')); maglev_live_lab
% 'preview' constructs the same interface hidden, for bounded verification.
if nargin<1,action='open';end
if nargin<2,root=fileparts(fileparts(fileparts(mfilename('fullpath'))));end
validatestring(action,{'open','preview'});
addpath(fullfile(root,'Experiments','Robustness'));
% Availability remains conservative until stored integration checks exist.
session=[];busy=false;close_after=false;last_folder='';last_plot_time=-Inf;
fig=uifigure('Name','MagLev | Live Virtual Lab','Position',[60 50 1240 800], ...
    'Color',[.95 .97 .99],'Visible','off','CloseRequestFcn',@close_app);
g=uigridlayout(fig,[3 2]);g.RowHeight={58,'1x',58};g.ColumnWidth={300,'1x'};
header=uilabel(g,'Text','MAGLEV  |  LIVE VIRTUAL LAB','FontSize',23,'FontWeight','bold');
header.Layout.Column=[1 2];header.FontColor=[.08 .17 .27];
side=uipanel(g,'Title','Before the run');side.Layout.Row=2;
a=uigridlayout(side,[18 1]);a.RowHeight={18,28,18,28,18,28,18,28,36,30,30,30,30,30,58,64,16,26};a.RowSpacing=3;
uilabel(a,'Text','Controller / measurement path');
control=uidropdown(a,'Items',{'SMC + EKF (limited pilot)','PID + built-in filter','LQI + filtered derivative'}, ...
    'ItemsData',{'SMC','PID','LQI'},'Value','SMC','ValueChangedFcn',@settings_changed);
uilabel(a,'Text','Target gap (mm) | discrete nominal checks');
reference=uidropdown(a,'Items',{'8.0'},'ItemsData',.008,'Value',.008,'ValueChangedFcn',@preview_settings);
uilabel(a,'Text','Sensor noise standard deviation (um)');
noise=uidropdown(a,'Items',{'0','5 (experimental)'},'ItemsData',[0 5e-6],'Value',0);
uilabel(a,'Text','Experiment duration (s)');
duration=uidropdown(a,'Items',{'2','5 (defense demo)'},'ItemsData',[2 5],'Value',5,'ValueChangedFcn',@preview_settings);
uilabel(a,'Text',{'Initial gap: 9.000 mm | velocity: 0 m/s';'Seed: 1 | sensor sample interval: 1 ms'},'WordWrap','on');
start=uibutton(a,'Text','Start live experiment','ButtonPushedFcn',@start_run,'BackgroundColor',[.1 .38 .7],'FontColor','white');
pulse=uibutton(a,'Text','Apply force: +0.01962 N / 0.2 s','Enable','off','ButtonPushedFcn',@push_pulse);
pausebutton=uibutton(a,'Text','Pause','Enable','off','ButtonPushedFcn',@pause_run);
stop=uibutton(a,'Text','Stop and save partial run','Enable','off','ButtonPushedFcn',@stop_run);
reset=uibutton(a,'Text','Reset (saves active run first)','ButtonPushedFcn',@reset_run);
scope=uilabel(a,'Text','New live integration: verification pending. Retained SMC + EKF pilot is limited to 8 mm.', 'WordWrap','on','FontColor',[.5 .3 .05]);
uilabel(a,'Text',{'AFSMC: unavailable in v1.';'Its measurement path needs further numerical validation.'; ...
    '6-10 mm: simulation stop envelope.';'0-1 A: applied-current limits.'},'WordWrap','on','FontSize',11);
uilabel(a,'Text','Results are saved automatically.','FontSize',11);
uibutton(a,'Text','Open last saved folder','ButtonPushedFcn',@open_results);
main=uigridlayout(g,[2 2]);main.Layout.Row=2;main.Layout.Column=2;
main.RowHeight={'1x','1x'};main.ColumnWidth={270,'1x'};
scene=uiaxes(main);scene.Layout.Row=[1 2];scene.Layout.Column=1;
scene.XLim=[-5 6];scene.YLim=[-4 16];scene.YDir='reverse';scene.DataAspectRatio=[1 1 1];
scene.Visible='off';hold(scene,'on');title(scene,'Model ball | true gap');
rectangle(scene,'Position',[-2.5 -3 5 3],'FaceColor',[.15 .22 .33]);
for n=1:5,rectangle(scene,'Position',[-2.4 -2.8+.5*n 4.8 .2],'FaceColor',[.85 .5 .17],'EdgeColor','none');end
ball=rectangle(scene,'Position',[-1.2 9 2.4 2.4],'Curvature',[1 1],'FaceColor',[.12 .4 .75]);
guide=plot(scene,[-3.2 3.2],[8 8],'--','Color',[.1 .6 .4],'LineWidth',1.5);
plot(scene,[-3.2 3.2],[6 6],':','Color',[.65 .4 .2]);plot(scene,[-3.2 3.2],[10 10],':','Color',[.65 .4 .2]);
label=text(scene,-4,13,'Initial gap: 9.000 mm','FontSize',11);
text(scene,-4,14,'Dashed line: target','FontSize',10);
gap=uiaxes(main);gap.Layout.Row=1;gap.Layout.Column=2;hold(gap,'on');grid(gap,'on');
title(gap,'Gap signals');xlabel(gap,'Simulation time (s)');ylabel(gap,'Gap (mm)');ylim(gap,[6 10]);xlim(gap,[0 duration.Value]);
truth=plot(gap,nan,nan,'Color',[.1 .35 .7],'LineWidth',1.4,'DisplayName','True model gap (evaluation)');
measured=plot(gap,nan,nan,'Color',[.65 .65 .68],'DisplayName','Measured sensor gap');
target=plot(gap,nan,nan,'--','Color',[.1 .6 .4],'DisplayName','Target gap');legend(gap,'Location','southwest');
effort=uiaxes(main);effort.Layout.Row=2;effort.Layout.Column=2;grid(effort,'on');
yyaxis(effort,'left');applied=plot(effort,nan,nan,'Color',[.55 .25 .7],'LineWidth',1.3);ylabel(effort,'Applied current (A)');ylim(effort,[0 1]);
yyaxis(effort,'right');force=stairs(effort,nan,nan,'Color',[.85 .35 .1]);ylabel(effort,'External force (N)');ylim(effort,[0 .025]);
xlabel(effort,'Simulation time (s)');title(effort,'Applied current and external force');xlim(effort,[0 duration.Value]);
status=uilabel(g,'Text','Ready | live calculation, no prerecorded replay','WordWrap','on');status.Layout.Column=[1 2];status.Layout.Row=3;
app=struct('Figure',fig,'Start',@start_run,'Stop',@stop_run,'Reset',@reset_run, ...
    'Pulse',@push_pulse,'Pause',@pause_run,'Session',@current_session, ...
    'Controller',control,'Reference',reference,'Noise',noise,'Duration',duration, ...
    'StartButton',start,'PulseButton',pulse,'ResetButton',reset,'Status',status);
settings_changed();if strcmp(action,'open'),fig.Visible='on';end
    function value=current_session()
        value=session;
    end
    function settings_changed(varargin)
        if busy,return;end
        reference.Items={'8.0'};reference.ItemsData=.008;reference.Value=.008;
        switch control.Value
            case 'SMC'
                reference.Items={'7.0 (nominal only)','8.0','9.0 (nominal only)'};
                reference.ItemsData=[.007 .008 .009];reference.Value=.008;
                scope.Text='SMC + EKF: 7/8/9 mm nominal checks. Noise + force tested at 8 mm, seed 1 only; other combinations experimental.';
            case 'PID',scope.Text='PID: zero-noise measurement baseline matched at 8 mm. Built-in derivative filter; noisy/forced cases experimental.';
            case 'LQI',scope.Text='LQI: zero-noise measurement baseline matched at 8 mm. Velocity estimated with tau = 10 ms; noisy/forced cases experimental.';
        end
        preview_settings();
    end
    function preview_settings(varargin)
        if busy,return;end
        guide.YData=1000*reference.Value*[1 1];
        target.XData=[0 duration.Value];target.YData=guide.YData;
        xlim(gap,[0 duration.Value]);xlim(effort,[0 duration.Value]);
    end
    function start_run(varargin)
        if busy,return;end
        busy=true;last_plot_time=-Inf;lock(true);status.Text='Preparing a temporary Simulink model...';drawnow;
        settings=struct('controller',control.Value,'reference_m',reference.Value, ...
            'noise_std_m',noise.Value,'duration_s',duration.Value,'seed',1,'pace',true);
        try
            session=MaglevLiveSession(root,settings);session.OnFrame=@render;
            session.run();last_folder=session.OutputFolder;
        catch e
            status.Text=['Run/save failed: ',e.message];
        end
        busy=false;lock(false);
        if ~isempty(session) && session.ResetRequested,clear_display();end
        if close_after,delete(fig);end
    end
    function render(s)
        if ~isvalid(fig),return;end
        data=s.Data;
        % Keep the 20-ms callback pump, but redraw at 10 simulated frames/s.
        if strcmp(s.Status,'running') && ~s.StopRequested && ~isempty(data) && ...
                data(end,1)-last_plot_time<.1-1e-10
            return;
        end
        if ~isempty(data)
            last_plot_time=data(end,1);
            % Display decimation only: all samples are retained on disk.
            ix=unique([1:5:size(data,1),size(data,1)]);t=data(ix,1);
            xlim(gap,[0 s.Settings.duration_s]);xlim(effort,[0 s.Settings.duration_s]);
            truth.XData=t;truth.YData=data(ix,2)*1000;
            measured.XData=t;measured.YData=data(ix,4)*1000;
            target.XData=[0 s.Settings.duration_s];target.YData=1000*s.Settings.reference_m*[1 1];
            applied.XData=t;applied.YData=data(ix,7);force.XData=data(:,1);force.YData=data(:,8);
            ball.Position=[-1.2 data(end,2)*1000 2.4 2.4];guide.YData=1000*s.Settings.reference_m*[1 1];
            label.String=sprintf('True: %.3f mm\nMeasured: %.3f mm',1000*data(end,2),1000*data(end,4));
            elapsed=toc(s.Clock)-s.PauseSeconds;lag=max(0,elapsed-data(end,1));
            status.Text=sprintf('%s | simulation %.3f / %.1f s | active wall %.2f s | lag %.2f s | setup+compile %.2f s\n%s', ...
                s.Status,data(end,1),s.Settings.duration_s,elapsed,lag,s.SetupSeconds+s.CompileSeconds,s.OutputFolder);
        end
        reset.Enable='on';
        running=strcmp(s.Status,'running') && ~s.StopRequested;
        pulse.Enable=onoff(running && ~isempty(data) && data(end,1)+.201<=s.Settings.duration_s && ...
            (isempty(s.Events) || data(end,1)>=s.Events(end,3)));
        pausebutton.Enable=onoff(ismember(s.Status,{'running','paused'}) && ~s.StopRequested);
        stop.Enable=pausebutton.Enable;
        if s.Paused,pausebutton.Text='Resume';else,pausebutton.Text='Pause';end
    end
    function push_pulse(varargin)
        if isempty(session),return;end
        if session.requestPulse(),render(session);else,status.Text='Pulse unavailable: paused/stopped, active pulse, or less than 0.201 s remaining.';end
    end
    function pause_run(varargin)
        if isempty(session),return;end
        session.togglePause();render(session);
        if session.Paused,status.Text='Paused | simulation time is frozen; force button disabled. Resume or Stop.';end
    end
    function stop_run(varargin)
        if ~isempty(session),session.requestStop('user_stop');render(session);end
    end
    function reset_run(varargin)
        if busy
            if ~isempty(session),session.ResetRequested=true;session.requestStop('reset');end
        else
            session=[];clear_display();
        end
    end
    function clear_display()
        for item={truth,measured,target,applied,force}
            item{1}.XData=nan;item{1}.YData=nan;
        end
        ball.Position=[-1.2 9 2.4 2.4];guide.YData=1000*reference.Value*[1 1];label.String='Initial gap: 9.000 mm';
        preview_settings();
        status.Text='Reset | previous results retained | next run starts at t = 0';
    end
    function lock(value)
        for item={control,reference,noise,duration,start,reset},item{1}.Enable=onoff(~value);end
        if ~value,pulse.Enable='off';pausebutton.Enable='off';stop.Enable='off';end
    end
    function close_app(varargin)
        if busy
            close_after=true;
            if ~isempty(session),session.requestStop('window_closed');end
        else
            delete(fig);
        end
    end
    function open_results(varargin)
        if ~isempty(last_folder),open(last_folder);end
    end
end
function text=onoff(value)
if value,text='on';else,text='off';end
end
