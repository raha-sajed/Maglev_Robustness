function report=maglev_live_ui_check(root,output_parent)
% One real GUI run, driven through the SAME callback entry points as buttons.
% Tests cooperative pause/resume, pulse and reset while sim() is still active.
app=maglev_live_lab('preview',root);phase=0;paused_time=NaN;pause_clock=[];
callback_error='';gaps=[];last=tic;has_sample=false;
monitor=timer('ExecutionMode','fixedSpacing','Period',.02,'BusyMode','drop','TimerFcn',@tick);
cleanup=onCleanup(@()clean(monitor,app.Figure));
app.Noise.Value=5e-6;
start(monitor);app.Start();stop(monitor);
s=app.Session();
fprintf('UI phase=%d, timer tasks=%d, active samples seen=%d, state=%s\n', ...
    phase,monitor.TasksExecuted,has_sample,s.Status);
assert(isempty(callback_error),callback_error);
assert(phase==4 && strcmp(s.Status,'reset_stopped'),'UI lifecycle did not complete.');
assert(size(s.Events,1)==1 && s.Data(end,1)<2);
assert(contains(app.Status.Text,'Reset'),'Display did not reset.');
assert(strcmp(app.StartButton.Enable,'on') && strcmp(app.PulseButton.Enable,'off'));
if ~isfolder(output_parent),mkdir(output_parent);end
exportapp(app.Figure,fullfile(output_parent,'live_lab_reset.png'));
report=struct('case_id','ui_lifecycle','pass',true,'status',s.Status, ...
    'run_folder',s.OutputFolder,'pause_at_sim_s',paused_time,'max_timer_gap_s',max(gaps));
save(fullfile(s.OutputFolder,'ui_verification.mat'),'report');disp(report);
    function tick(~,~)
        try
            interval=toc(last);last=tic;
            current=app.Session();if isempty(current) || isempty(current.Data),return;end
            if has_sample,gaps(end+1)=interval;else,has_sample=true;end
            time=current.Data(end,1);
            switch phase
                case 0
                    if time>=.2
                        app.Pause();assert(current.Paused);paused_time=time;pause_clock=tic;phase=1;
                    end
                case 1
                    if toc(pause_clock)>.12
                        assert(current.Data(end,1)==paused_time,'Simulation moved during pause.');
                        count=size(current.Events,1);app.Pulse();assert(size(current.Events,1)==count);
                        app.Pause();assert(~current.Paused);phase=2;
                    end
                case 2
                    if time>=.4
                        app.Pulse();assert(size(current.Events,1)==1);phase=3;
                    end
                case 3
                    if time>=1
                        phase=4;
                        if ~isfolder(output_parent),mkdir(output_parent);end
                        exportapp(app.Figure,fullfile(output_parent,'live_lab_running.png'));
                        last=tic;app.Reset();
                    end
            end
        catch exception
            callback_error=exception.message;
            app.Stop();
        end
    end
end
function clean(t,fig)
if isvalid(t),stop(t);delete(t);end
if isvalid(fig),delete(fig);end
end
