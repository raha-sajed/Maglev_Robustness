classdef MaglevLiveSession < handle
    % One live run. The bridge samples/logs; only Simulink integrates the plant.
    properties
        Root; Settings; Config; Observer; Noise; OutputFolder=''; Model='';
        Data=zeros(0,9); Events=zeros(0,5); Status='ready'; Reason='';
        StopRequested=false; Paused=false; ResetRequested=false;
        OnFrame=[]; OnSample=[]; Clock=[]; PauseSeconds=0;
        SetupSeconds=NaN; CompileSeconds=NaN; InvocationClock=[]; RunSeconds=NaN; MaxCallbackGap=0;
        LastCallbackWall=0; ComputeWatchdogSeconds=120; PacingSeconds=0;
    end
    methods
        function s=MaglevLiveSession(root,settings)
            s.Root=root;s.Config=common_experiment_config();s.Observer=maglev_ekf('settings');
            defaults=struct('controller','SMC','reference_m',.008,'noise_std_m',0, ...
                'duration_s',2,'seed',1,'pace',true,'output_parent','', ...
                'max_step','2.5e-4','rel_tol','1e-9','abs_tol','1e-11');
            if nargin<2,settings=struct();end
            fields=fieldnames(settings);
            for k=1:numel(fields)
                assert(isfield(defaults,fields{k}),'Unknown setting: %s',fields{k});
                defaults.(fields{k})=settings.(fields{k});
            end
            s.Settings=defaults;
            assert(ismember(defaults.controller,{'PID','LQI','SMC'}),'Unavailable controller path.');
            validateattributes(defaults.reference_m,{'double'},{'scalar','finite','>=',.006,'<=',.010});
            validateattributes(defaults.duration_s,{'double'},{'scalar','finite','>=',.2,'<=',5});
            assert(abs(defaults.duration_s/.001-round(defaults.duration_s/.001))<1e-9);
            assert(ismember(defaults.noise_std_m,[0 1e-6 5e-6 1e-5]));
            noise_settings=struct('sensor_period_s',.001,'estimator_tau_s',.01, ...
                'noise_std_m',defaults.noise_std_m,'seed',defaults.seed, ...
                'start_time_s',0,'stop_time_s',defaults.duration_s);
            s.Noise=measurement_velocity_path('prepare',noise_settings);
        end
        function accepted=requestPulse(s)
            accepted=false;
            if ~strcmp(s.Status,'running') || s.Paused || s.StopRequested || isempty(s.Data),return;end
            t=s.Data(end,1);start=round(t/.001)*.001+.001;finish=start+.2;
            if finish>s.Settings.duration_s+1e-12,return;end
            if ~isempty(s.Events) && start<s.Events(end,3)-1e-12,return;end
            % [request_sim_s, scheduled_start_s, scheduled_end_s, N, request_wall_s]
            s.Events(end+1,:)=[t start finish .02*s.Config.nominal.m*s.Config.nominal.g toc(s.Clock)];
            accepted=true;
        end
        function f=forceAt(s,t)
            f=0;
            for n=1:size(s.Events,1)
                % Half-open interval, exact integer sensor ticks.
                tick=round(t/.001);first=round(s.Events(n,2)/.001);last=round(s.Events(n,3)/.001);
                if tick>=first && tick<last,f=f+s.Events(n,4);end
            end
        end
        function requestStop(s,reason)
            if nargin<2,reason='user_stop';end
            if ismember(s.Status,{'running','paused'})
                s.StopRequested=true;s.Paused=false;s.Reason=reason;
            end
        end
        function togglePause(s)
            if ~ismember(s.Status,{'running','paused'}) || s.StopRequested,return;end
            s.Paused=~s.Paused;
            if s.Paused,s.Status='paused';else,s.Status='running';end
        end
        function acceptSample(s,t,values)
            if isempty(s.Clock),s.CompileSeconds=toc(s.InvocationClock);s.Clock=tic;end
            if ~isempty(s.Data) && t<=s.Data(end,1)+1e-12,return;end
            s.Data(end+1,:)=[t values s.forceAt(t) toc(s.Clock)-s.PauseSeconds];
            if ~isempty(s.OnSample),s.OnSample(s);end
            if mod(round(t/.001),20)~=0 && ~s.StopRequested,return;end
            wall=toc(s.Clock);s.MaxCallbackGap=max(s.MaxCallbackGap,wall-s.LastCallbackWall);
            s.LastCallbackWall=wall;
            if ~isempty(s.OnFrame),s.OnFrame(s);end
            drawnow;
            pause_clock=tic;
            while s.Paused && ~s.StopRequested
                pause(.02);drawnow;
            end
            s.PauseSeconds=s.PauseSeconds+toc(pause_clock);
            pace_clock=tic;
            while s.Settings.pace && toc(s.Clock)-s.PauseSeconds<t && ~s.StopRequested
                pause(min(.01,max(.001,t-(toc(s.Clock)-s.PauseSeconds))));drawnow;
                if s.Paused
                    paused=tic;
                    while s.Paused && ~s.StopRequested,pause(.02);drawnow;end
                    s.PauseSeconds=s.PauseSeconds+toc(paused);
                end
            end
            s.PacingSeconds=s.PacingSeconds+toc(pace_clock);
            if toc(s.Clock)-s.PauseSeconds> s.ComputeWatchdogSeconds
                s.requestStop('active_wall_timeout');
            end
        end
        function run(s)
            assert(strcmp(s.Status,'ready'),'Each session runs only once.');
            parent=s.Settings.output_parent;
            if isempty(parent),parent=fullfile(s.Root,'Results','GUI_LiveLab','v1');end
            if ~isfolder(parent),mkdir(parent);end
            [~,unique]=fileparts(tempname(parent));s.OutputFolder=fullfile(parent,['run_',unique]);mkdir(s.OutputFolder);
            s.Status='preparing';metadata=s.metadata();save(fullfile(s.OutputFolder,'inputs.mat'),'metadata');
            setup=tic;out=[];failure=[];scratch=tempname;mkdir(scratch);
            cleanup=onCleanup(@()s.cleanup(scratch));
            try
                previous=Simulink.fileGenControl('getConfig');
                cache_cleanup=onCleanup(@()Simulink.fileGenControl('setConfig','config',previous));
                Simulink.fileGenControl('set','CacheFolder',scratch,'CodeGenFolder',scratch,'createDir',true);
                [~,tag]=fileparts(scratch);s.Model=['mlive_',tag];
                input=maglev_live_build(s,scratch);
                s.SetupSeconds=toc(setup);s.Status='running';
                run_clock=tic;s.InvocationClock=run_clock;out=sim(input);s.RunSeconds=toc(run_clock);
                s.captureEndpoint(out);
                if s.StopRequested
                    s.Status='stopped';
                    if strcmp(s.Reason,'reset'),s.Status='reset_stopped';end
                elseif ~isempty(out.x_out.Time) && abs(out.x_out.Time(end)-s.Settings.duration_s)<1e-8
                    s.Status='completed';s.Reason='duration_reached';
                else
                    s.Status='safety_stopped';s.Reason='position_envelope_exit';
                end
            catch exception
                failure=struct('identifier',exception.identifier,'message',exception.message, ...
                    'report',getReport(exception,'extended','hyperlinks','off'));
                s.Status='failed';s.Reason=exception.message;
                if exist('run_clock','var'),s.RunSeconds=toc(run_clock);end
            end
            metadata=s.metadata();data=s.Data;events=s.eventTable();
            save(fullfile(s.OutputFolder,'result.mat'),'metadata','data','events','out','failure','-v7.3');
            writetable(array2table(data,'VariableNames', ...
                {'time_s','true_gap_m','true_velocity_m_s','measured_gap_m','estimated_gap_m', ...
                'estimated_velocity_m_s','applied_current_A','force_N','active_wall_s'}), ...
                fullfile(s.OutputFolder,'samples.csv'));
            writetable(events,fullfile(s.OutputFolder,'events.csv'));
            status=struct('status',s.Status,'reason',s.Reason,'completed',strcmp(s.Status,'completed'), ...
                'setup_s',s.SetupSeconds,'run_wall_s',s.RunSeconds,'sample_count',size(data,1));
            fid=fopen(fullfile(s.OutputFolder,'status.json'),'w');assert(fid~=-1);file_cleanup=onCleanup(@()fclose(fid));
            fprintf(fid,'%s',jsonencode(status));clear file_cleanup;
            if ~isempty(s.OnFrame),s.OnFrame(s);end
            clear cache_cleanup;
            clear cleanup;
        end
        function captureEndpoint(s,out)
            % Some solvers omit Update at the terminal hit. Preserve its logs
            % without servicing UI actions after the simulation has ended.
            t=out.live_measured.Time(end);
            if ~isempty(s.Data) && t<=s.Data(end,1)+1e-12,return;end
            x=interp1(out.x_out.Time(:),out.x_out.Data(:),t);
            v=interp1(out.v_out.Time(:),out.v_out.Data(:),t);
            i=interp1(out.i_out.Time(:),out.i_out.Data(:),t,'previous');
            s.Data(end+1,:)=[t x v out.live_measured.Data(end) ...
                out.live_estimated_position.Data(end) out.live_estimated_velocity.Data(end) ...
                i out.live_force.Data(end) toc(s.Clock)-s.PauseSeconds];
        end
        function table_out=eventTable(s)
            table_out=array2table(s.Events,'VariableNames',{'request_sim_s','scheduled_start_s', ...
                'scheduled_end_s','amplitude_N','request_wall_s'});
            table_out.first_applied_s=nan(height(table_out),1);
            table_out.full_pulse_delivered=false(height(table_out),1);
            for n=1:height(table_out)
                rows=s.Data(:,1)>=s.Events(n,2)-1e-10 & s.Data(:,1)<s.Events(n,3)-1e-10 & s.Data(:,8)>0;
                if any(rows),table_out.first_applied_s(n)=s.Data(find(rows,1),1);end
                table_out.full_pulse_delivered(n)=~isempty(s.Data) && s.Data(end,1)>=s.Events(n,3)-1e-10;
            end
        end
        function m=metadata(s)
            m=struct('schema','maglev-live-lab-v1','matlab',version,'settings',s.Settings, ...
                'config',s.Config,'observer',s.Observer,'noise',s.Noise,'status',s.Status, ...
                'reason',s.Reason,'setup_seconds',s.SetupSeconds,'run_seconds',s.RunSeconds, ...
                'compile_to_first_sample_seconds',s.CompileSeconds,'pause_seconds',s.PauseSeconds,'pacing_seconds',s.PacingSeconds, ...
                'max_callback_gap_s',s.MaxCallbackGap,'initial_state',[.009;0], ...
                'pulse_N',.02*s.Config.nominal.m*s.Config.nominal.g,'pulse_duration_s',.2, ...
                'scientific_scope','Limited nominal demo; completion is not validation.', ...
                'sample_period_s',.001,'display_period_s',.02,'output_folder',s.OutputFolder);
            m.provenance=maglev_live_provenance(s.Root);
        end
        function cleanup(s,scratch)
            if ~isempty(s.Model)
                maglev_live_bridge('unbind',s.Model);
                if bdIsLoaded(s.Model),close_system(s.Model,0);end
            end
            if isfolder(scratch)
                if contains([path,pathsep],[scratch,pathsep]),rmpath(scratch);end
                rmdir(scratch,'s');
            end
        end
    end
end
