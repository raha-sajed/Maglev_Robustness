function campaign=run_combined_campaign(run_simulations,resume_folder)
%RUN_COMBINED_CAMPAIGN One guarded ideal-feedback pilot case per invocation.
% run_combined_campaign(false) prepares the plan without loading models.
% campaign=run_combined_campaign(true) creates a new run and executes one case.
% Resume with run_combined_campaign(true,campaign.output_folder).
% run_combined_campaign('repair',folder) repairs saved scenario metadata only.
% Recorded failures are retained, not automatically retried. All four nominal
% controls must pass before the remaining parameter/force/combined cases.
if nargin<1,run_simulations=false;end
if nargin<2,resume_folder='';end
assert((ischar(resume_folder) && (isrow(resume_folder) || isempty(resume_folder))) || ...
    (isstring(resume_folder) && isscalar(resume_folder) && ~ismissing(resume_folder)), ...
    'Resume folder must be a text scalar.');
folder=fileparts(mfilename('fullpath'));root=fileparts(fileparts(folder));
if ischar(run_simulations) || isstring(run_simulations)
    validatestring(run_simulations,{'repair'});
    campaign=repair_metadata(root,char(resume_folder));return;
end
validateattributes(run_simulations,{'logical'},{'scalar'});
oldpath=path;path_cleanup=onCleanup(@()path(oldpath));
addpath(folder,fullfile(root,'Controllers','Adaptive_Fuzzy_SMC'));
[scenarios,cfg]=build_combined_scenarios();
assert(cfg.test.stop_time==5 && cfg.combined.max_new_cases_per_call==1 && ...
    cfg.combined.stop_on_position_exit && all(scenarios.PositionNoiseStd_m==0));
plan=scenarios(repelem((1:height(scenarios)).',numel(cfg.controllers)),:);
plan.Controller=repmat(cfg.controllers,height(scenarios),1);
plan.CaseID=lower(plan.Controller+"_"+plan.ScenarioID);
assert(height(plan)==28 && numel(unique(plan.CaseID))==28);
provenance=input_hashes(root,folder,cfg);
inputs=struct('schema','combined-campaign-v1','cfg',cfg,'plan',plan, ...
    'provenance',provenance,'matlab_version',version,'toolbox_versions',ver);
campaign=struct('prepared',true,'simulated',false,'completed',false, ...
    'blocked',false,'plan',plan,'cfg',cfg);
disp(plan(:,{'CaseID','Controller','ScenarioRole','MassScale','KScale', ...
    'DisturbanceAmplitude_N'}));
if ~run_simulations
    fprintf('Prepared 28 cases; no model loaded, result folder created or simulation run.\n');
    return;
end
parent=fullfile(root,'Results','Combined','ideal_feedback_pilot_v1');
if strlength(string(resume_folder))==0
    index=1;
    while exist(fullfile(parent,sprintf('run_%03d',index)),'file'),index=index+1;end
    output=fullfile(parent,sprintf('run_%03d',index));mkdir(output);
    save(fullfile(output,'inputs.mat'),'inputs');
    writetable(plan,fullfile(output,'plan.csv'));
    writetable(provenance,fullfile(output,'input_sha256.csv'));
else
    output=char(resume_folder);
    canonical=char(java.io.File(output).getCanonicalPath());
    expected=char(java.io.File(parent).getCanonicalPath());
    assert(startsWith(canonical,[expected,filesep]),'Resume folder is outside this campaign.');
    output=canonical;
    stored=load(fullfile(output,'inputs.mat'),'inputs');
    assert(isequaln(inputs,stored.inputs), ...
        'Resume blocked: inputs, source hashes or MATLAB/toolbox versions changed.');
    clear stored;
end
campaign.output_folder=output;
results=read_records(output,plan);
campaign.blocked=baseline_blocked(results);
if ~campaign.blocked
    next=find(results.Status=="pending",1);
    if ~isempty(next)
        case_plan=plan(next,:);scenario=scenarios(case_plan.ScenarioNumber,:);
        controller=case_plan.Controller;entry=blank_entry(case_plan);
        baseline=table();runtime=tic;
        tracefile=fullfile(output,char(case_plan.CaseID+"_trace.mat"));
        fprintf('Running at most one new case: %s\n',case_plan.CaseID);
        try
            if isfile(tracefile)
                stored=load(tracefile,'out','case_plan','cfg');
                assert(isequaln(stored.case_plan,case_plan) && isequaln(stored.cfg,cfg), ...
                    'Saved trace inputs differ from the declared case.');
                out=stored.out;clear stored;
                entry.ReusedTrace=true;
                fprintf('Rechecking retained trace; no new simulation.\n');
            else
                campaign.simulated=true;
                out=simulate_case(root,folder,scenario,controller,cfg);
                % Preserve evidence before computing metrics or nominal checks.
                save(tracefile,'out','case_plan','scenario','cfg','-v7.3');
            end
            reused=entry.ReusedTrace;
            entry=evaluate_case(out,case_plan,scenario,cfg);
            entry.ReusedTrace=reused;
            if case_plan.ScenarioRole=="nominal_control" && entry.RunCompletionPass
                % Frozen baselines describe 0-2 s; evaluate the same interval.
                baseline_cfg=cfg;baseline_cfg.test.stop_time=2;
                prefix=nominal_prefix(out,2);
                prefix_row=calculate_common_metrics(prefix,controller,scenario,baseline_cfg);
                baseline=compare_nominal_baselines(struct2table(prefix_row));
                entry.NominalMatchPass=double(baseline.NominalMatchPass);
                clear prefix;
            end
            clear out;
        catch exception
            clear out;
            entry.Status="error";entry.CommonGatePass=false;entry.Accepted=false;
            entry.FailureReason="ExecutionOrEvaluationError";
            entry.ErrorMessage=string(exception.message);
            save(fullfile(output,char(case_plan.CaseID+"_failure.mat")), ...
                'exception','case_plan','cfg');
            fprintf('Case error: %s\n',exception.message);
        end
        if case_plan.ScenarioRole=="nominal_control"
            entry.Accepted=entry.Accepted && entry.NominalMatchPass==1;
        end
        entry.Runtime_s=toc(runtime);
        recordfile=fullfile(output,char(case_plan.CaseID+"_record.mat"));
        temporary=[recordfile,'.tmp.mat'];
        save(temporary,'entry','baseline');movefile(temporary,recordfile);
        results=read_records(output,plan);
        disp(entry(:,{'CaseID','Status','CommonGatePass','Accepted','RMSE_mm', ...
            'TailRMSError_mm','NominalMatchPass'}));
    end
end
campaign.results=results;
campaign.completed=all(results.Status~="pending");
campaign.blocked=baseline_blocked(results);
campaign.nominal_baseline_pass=all(results.Accepted(1:4));
writetable(results,fullfile(output,'all_results.csv'));
save(fullfile(output,'campaign.mat'),'campaign');
if campaign.blocked
    fprintf('Blocked by a nominal control; inspect its retained record and trace.\n');
elseif campaign.completed
    fprintf('28 cases recorded; acceptance is not a general stability certificate.\n');
else
    fprintf('Paused after at most one new case. Pending: %d\n',sum(results.Status=="pending"));
end
fprintf('Resume folder: %s\n',output);
end

function entry=blank_entry(plan)
row=empty_result_row();names=fieldnames(row);
for n=1:numel(names)
    if ismember(names{n},plan.Properties.VariableNames),row.(names{n})=plan.(names{n});end
end
row.CaseID=plan.CaseID;row.ScenarioRole=plan.ScenarioRole;
row.FeedbackMode="ideal_state";row.NominalControlID=plan.NominalControlID;
row.ParameterControlID=plan.ParameterControlID;row.ForceControlID=plan.ForceControlID;
row.NominalMatchPass=NaN;row.Accepted=false;row.ReusedTrace=false;
row.RawCurrentMin_A=NaN;row.RawCurrentMax_A=NaN;row.RawCurrentFeasible=NaN;
row.StopTime_s=NaN;row.Status="pending";
entry=struct2table(row);
end

function results=read_records(output,plan)
entries=cell(height(plan),1);
for n=1:height(plan)
    file=fullfile(output,char(plan.CaseID(n)+"_record.mat"));
    entries{n}=blank_entry(plan(n,:));
    if isfile(file)
        stored=load(file,'entry');
        assert(height(stored.entry)==1 && stored.entry.CaseID==plan.CaseID(n) && ...
            stored.entry.Controller==plan.Controller(n) && stored.entry.Status~="pending", ...
            'Saved record does not match the declared plan.');
        entries{n}=stored.entry;
    end
end
results=vertcat(entries{:});
end

function blocked=baseline_blocked(results)
blocked=any(results.Status(1:4)~="pending" & ~results.Accepted(1:4));
end

function entry=evaluate_case(out,plan,scenario,cfg)
row=calculate_common_metrics(out,plan.Controller,scenario,cfg);
if row.RunCompletionPass && scenario.DisturbanceMode~=cfg.disturbance.none
    row=calculate_disturbance_metrics(row,out,scenario,cfg);
else
    force=out.get('disturbance_force_out');
    ft=force.Time(:);values=force.Data(:);expected=zeros(size(ft));
    active=ft>=scenario.DisturbanceStart_s & ft<=scenario.DisturbanceEnd_s;
    expected(active)=scenario.DisturbanceAmplitude_N;
    away=abs(ft-scenario.DisturbanceStart_s)>1e-8 & abs(ft-scenario.DisturbanceEnd_s)>1e-8;
    row.ForceProfilePass=all(isfinite(values)) && all(abs(values(away)-expected(away))<=1e-8);
    row.CommonGatePass=row.CommonGatePass && row.ForceProfilePass;
    if ~row.ForceProfilePass
        row.FailureReason=row.FailureReason+";ForceProfileMismatch";
    end
end
entry=blank_entry(plan);names=fieldnames(row);
for n=1:numel(names),entry.(names{n})=row.(names{n});end
% Metric helpers leave scenario force descriptors NaN; restore the plan values.
entry=apply_scenario_metadata(entry,plan);
x=out.get('x_out');entry.StopTime_s=x.Time(end);
if entry.RunCompletionPass && scenario.DisturbanceMode==cfg.disturbance.none
    t=x.Time(:);error=x.Data(:)-cfg.test.x_reference;
    start=cfg.test.stop_time-cfg.disturbance_test.tail_duration_s;
    tail=unique([start;t(t>=start)]);
    values=interp1(t,error,tail,'linear');
    entry.TailRMSError_mm=1000*sqrt(trapz(tail,values.^2)/(tail(end)-start));
    entry.TailMaxError_mm=1000*max(abs(values));
    entry.TailTrackingPass=entry.TailMaxError_mm<=1000*cfg.limits.steady_error_max;
    entry.CommonGatePass=entry.CommonGatePass && entry.TailTrackingPass;
    if ~entry.TailTrackingPass,entry.FailureReason=entry.FailureReason+";TailTracking";end
end
entry.SimulationPass=true;entry.Status="completed";
if ~entry.RunCompletionPass
    entry.Status="incomplete";
    % Common metrics use a relative tail; it is not the specified final window.
    entry.SteadyPosition_mm=NaN;entry.SteadyError_mm=NaN;entry.SteadyCurrent_A=NaN;
    entry.TrackingPass=false;
end
entry.Accepted=entry.CommonGatePass;
if ismember('i_cmd_out',out.who)
    raw=out.get('i_cmd_out');raw=raw.Data(:);
    entry.RawCurrentMin_A=min(raw);entry.RawCurrentMax_A=max(raw);
    entry.RawCurrentFeasible=double(all(isfinite(raw)) && ...
        min(raw)>=cfg.test.current_min-1e-10 && max(raw)<=cfg.test.current_max+1e-10);
end
% Raw-command feasibility is descriptive; PID saturation is not a blanket failure.
end

function fields=scenario_metadata_fields()
fields={'DisturbanceMode','DisturbanceAmplitude_N','DisturbanceStart_s', ...
    'DisturbanceEnd_s','DisturbanceFrequency_Hz'};
end

function entry=apply_scenario_metadata(entry,plan)
fields=scenario_metadata_fields();
assert(height(entry)==1 && height(plan)==1 && entry.CaseID==plan.CaseID && ...
    entry.Controller==plan.Controller && entry.ScenarioID==plan.ScenarioID, ...
    'Metadata repair requires matching case identities.');
for n=1:numel(fields)
    value=plan.(fields{n});
    assert(isscalar(value) && isnumeric(value) && isfinite(value), ...
        'Saved plan has an invalid disturbance descriptor.');
    previous=entry.(fields{n});
    assert(isnan(previous) || previous==value, ...
        'A nonmissing descriptor conflicts with the original plan; repair stopped.');
    entry.(fields{n})=value;
end
end

function campaign=repair_metadata(root,output)
% Never load traces, start Simulink or replace original simulation provenance.
assert(~isempty(output),'Supply the existing completed campaign folder.');
parent=fullfile(root,'Results','Combined','ideal_feedback_pilot_v1');
output=char(java.io.File(output).getCanonicalPath());
parent=char(java.io.File(parent).getCanonicalPath());
assert(startsWith(output,[parent,filesep]),'Repair folder is outside this campaign.');
saved=load(fullfile(output,'inputs.mat'),'inputs');plan=saved.inputs.plan;
assert(strcmp(saved.inputs.schema,'combined-campaign-v1') && height(plan)==28 && ...
    numel(unique(plan.CaseID))==28,'Unexpected saved campaign schema or plan.');
saved_campaign=load(fullfile(output,'campaign.mat'),'campaign');
assert(saved_campaign.campaign.completed,'Repair is limited to completed campaigns.');
before=read_records(output,plan);
assert(all(before.Status~="pending"),'Missing case records; repair stopped.');
fields=scenario_metadata_fields();others=setdiff(before.Properties.VariableNames,fields,'stable');
after=before;changed_values=0;
% Preflight every case before writing anything; retain all record variables.
records=cell(height(plan),1);
for n=1:height(plan)
    file=fullfile(output,char(plan.CaseID(n)+"_record.mat"));
    records{n}=load(file);
    patched=apply_scenario_metadata(records{n}.entry,plan(n,:));
    changed_values=changed_values+sum(isnan(records{n}.entry{1,fields}));
    assert(isequaln(records{n}.entry(:,others),patched(:,others)), ...
        'Repair attempted to change metrics or acceptance fields.');
    records{n}.entry=patched;after(n,:)=patched;
end
assert(isequaln(before(:,others),after(:,others)), ...
    'Nonmetadata case fields must remain identical.');
assert(isequaln(saved_campaign.campaign.results(:,others),before(:,others)), ...
    'Campaign summary differs from retained records; investigate before repair.');
csvfile=fullfile(output,'all_results.csv');
csv_before=readtable(csvfile,'TextType','string');
assert(isequal(csv_before.Properties.VariableNames,before.Properties.VariableNames) && ...
    isequal(csv_before.CaseID,before.CaseID),'Result CSV case schema or order differs.');
% Count the union so a retry after repaired MAT records still reports CSV fixes.
changed_values=sum(isnan(before{:,fields}) | isnan(csv_before{:,fields}),'all');
for n=1:numel(fields)
    expected=plan.(fields{n});observed=csv_before.(fields{n});
    tolerance=8*eps(max(1,abs(expected)));
    if strcmp(fields{n},'DisturbanceMode'),tolerance=zeros(size(expected));end
    assert(all(isnan(observed) | (isfinite(observed) & ...
        abs(observed-expected)<=tolerance)), ...
        'A saved CSV descriptor conflicts with the original plan: %s.',fields{n});
end
for n=1:numel(others)
    name=others{n};left=csv_before.(name);right=before.(name);
    if isnumeric(right) || islogical(right)
        delta=abs(double(left)-double(right));
        assert(all((isnan(double(left)) & isnan(double(right))) | ...
            delta<=1e-12*max(1,abs(double(right)))), ...
            'Result CSV disagrees with retained metrics in %s.',name);
    else
        if isnumeric(left) && all(isnan(left))
            left=repmat("",size(left));
        else
            left=string(left);
        end
        right=string(right);
        left(ismissing(left))="";right(ismissing(right))="";
        assert(isequal(left,right),'Result CSV disagrees with retained case labels.');
    end
end
backup=fullfile(output,'metadata_repair_backup.mat');
if ~isfile(backup)
    original_records=cell(height(plan),1);
    for n=1:height(plan)
        original_records{n}=load(fullfile(output,char(plan.CaseID(n)+"_record.mat")));
    end
    original_csv=fileread(csvfile);original_campaign=saved_campaign.campaign;
    save(backup,'original_records','original_csv','original_campaign');
end
for n=1:height(plan)
    file=fullfile(output,char(plan.CaseID(n)+"_record.mat"));
    stored=records{n};temporary=[file,'.repair.tmp.mat'];
    save(temporary,'-struct','stored');movefile(temporary,file,'f');
end
verified=read_records(output,plan);
assert(isequaln(verified,after),'Repaired records failed verification.');
% Preserve parsed CSV values for every other field, verified after writing.
csv_after=csv_before;
for n=1:numel(fields),csv_after.(fields{n})=plan.(fields{n});end
temporary=[csvfile,'.repair.tmp.csv'];writetable(csv_after,temporary);
check=readtable(temporary,'TextType','string');
assert(isequaln(check(:,others),csv_before(:,others)), ...
    'CSV round trip changed fields outside the repair.');
for n=1:numel(fields)
    expected=plan.(fields{n});observed=check.(fields{n});
    tolerance=8*eps(max(1,abs(expected)));
    if strcmp(fields{n},'DisturbanceMode'),tolerance=zeros(size(expected));end
    assert(all(isfinite(observed) & abs(observed-expected)<=tolerance), ...
        'CSV descriptor differs from saved plan: %s.',fields{n});
end
movefile(temporary,csvfile,'f');
campaign=saved_campaign.campaign;campaign.results=verified;
campaign.simulated=false;
campaign.metadata_repair=struct('schema','combined-metadata-repair-v1', ...
    'fields',{fields},'changed_values_this_call',changed_values, ...
    'metrics_unchanged',true,'source_provenance_unchanged',true, ...
    'repaired_at',datetime('now'));
temporary=fullfile(output,'campaign.repair.tmp.mat');save(temporary,'campaign');
movefile(temporary,fullfile(output,'campaign.mat'),'f');
fprintf('Metadata repair verified: %d missing values restored.\n',changed_values);
fprintf('Metrics, acceptance and original input hashes unchanged; no simulation run.\n');
disp(verified(:,[{'CaseID'},fields]));
end

function prefix=nominal_prefix(out,stop_time)
prefix=out;
for name={'x_out','v_out','i_out','e_out','disturbance_force_out'}
    signal=out.get(name{1});t=signal.Time(:);y=signal.Data(:);
    assert(t(1)==0 && t(end)>=stop_time && numel(t)==numel(y), ...
        'Nominal trace does not cover the frozen-baseline interval.');
    query=[t(t<stop_time);stop_time];
    prefix.(name{1})=timeseries(interp1(t,y,query,'linear'),query);
end
end

function out=simulate_case(root,folder,scenario,controller,cfg)
source=char(cfg.models(cfg.controllers==controller));model='combined_pilot_case';
assert(~bdIsLoaded(model),'Close the previous temporary combined-pilot model.');
was_loaded=bdIsLoaded(source);
if was_loaded,assert(strcmp(get_param(source,'Dirty'),'off'),'Save source-model edits first.');end
source_cleanup=onCleanup(@()close_source(source,was_loaded));
[original,~]=make_controller_sim_input(controller,scenario,root,folder,cfg);
scratch=tempname;mkdir(scratch);
cleanup=onCleanup(@()remove_model(model,scratch));
copyfile(fullfile(folder,[source,'.slx']),fullfile(scratch,[model,'.slx']));
load_system(fullfile(scratch,[model,'.slx']));install_guard(model,cfg);
input=Simulink.SimulationInput(model);
for n=1:numel(original.Variables)
    variable=original.Variables(n);input=input.setVariable(variable.Name,variable.Value);
end
input=input.setModelParameter('SolverType',cfg.solver.type,'Solver',cfg.solver.name, ...
    'StartTime',num2str(cfg.test.start_time),'StopTime',num2str(cfg.test.stop_time), ...
    'MaxStep',cfg.solver.max_step,'RelTol',cfg.solver.rel_tol,'AbsTol',cfg.solver.abs_tol, ...
    'ReturnWorkspaceOutputs','on','SimulationMode','normal', ...
    'TimeOut',cfg.combined.max_run_time_s,'SaveTime','off','SaveState','off', ...
    'SaveOutput','off','SignalLogging','off');
logs=find_system(model,'SearchDepth',1,'BlockType','ToWorkspace');
required=["x_out","v_out","i_out","e_out","disturbance_force_out"];
found=strings(numel(logs),1);
for n=1:numel(logs)
    found(n)=string(get_param(logs{n},'VariableName'));
    assert(strcmp(get_param(logs{n},'SaveFormat'),'Timeseries'),'Expected Timeseries logs.');
    set_param(logs{n},'MaxDataPoints',num2str(cfg.combined.max_log_points),'Decimation','1');
end
assert(all(ismember(required,found)) && numel(unique(found))==numel(found), ...
    'Missing or duplicate source-model logs.');
out=sim(input);
end

function install_guard(model,cfg)
limits=[cfg.limits.position_min,cfg.limits.position_max];ops={'<','>'};
for n=1:2
    prefix=sprintf('Combined_Gap%d',n);
    add_block('simulink/Sources/Constant',[model,'/',prefix],'Value',num2str(limits(n),17));
    add_block('simulink/Logic and Bit Operations/Relational Operator', ...
        [model,'/',prefix,'Exit'],'Operator',ops{n});
    add_line(model,'Demux/1',[prefix,'Exit/1'],'autorouting','on');
    add_line(model,[prefix,'/1'],[prefix,'Exit/2'],'autorouting','on');
end
add_block('simulink/Logic and Bit Operations/Logical Operator', ...
    [model,'/Combined_EnvelopeExit'],'Operator','OR','Inputs','2');
add_block('simulink/Sinks/Stop Simulation',[model,'/Combined_Stop']);
add_line(model,'Combined_Gap1Exit/1','Combined_EnvelopeExit/1','autorouting','on');
add_line(model,'Combined_Gap2Exit/1','Combined_EnvelopeExit/2','autorouting','on');
add_line(model,'Combined_EnvelopeExit/1','Combined_Stop/1','autorouting','on');
end

function provenance=input_hashes(root,folder,cfg)
files={mfilename('fullpath')};files{1}=[files{1},'.m'];
helpers={'build_combined_scenarios','common_experiment_config', ...
    'build_disturbance_scenarios','scenario_to_plant_cfg','make_controller_sim_input', ...
    'resolve_controller_file','calculate_common_metrics','calculate_disturbance_metrics', ...
    'empty_result_row','compare_nominal_baselines'};
for n=1:numel(helpers),files{end+1}=fullfile(folder,[helpers{n},'.m']);end %#ok<AGROW>
for n=1:numel(cfg.controllers)
    files{end+1}=fullfile(folder,char(cfg.models(n)+".slx")); %#ok<AGROW>
    files{end+1}=resolve_controller_file(root,char(lower(cfg.controllers(n))+"_final.mat")); %#ok<AGROW>
end
% Embedded controller code is covered by SLX hashes; retain external code too.
code=dir(fullfile(root,'Controllers','**','*.m'));
for n=1:numel(code)
    file=fullfile(code(n).folder,code(n).name);
    if ~contains(replace(lower(file),'\','/'),'/archive/'),files{end+1}=file;end %#ok<AGROW>
end
File=string(files(:));SHA256=strings(numel(files),1);
for n=1:numel(files)
    fid=fopen(files{n},'rb');assert(fid~=-1,'Missing provenance input: %s',files{n});
    cleanup=onCleanup(@()fclose(fid));bytes=fread(fid,inf,'*uint8');
    digest=java.security.MessageDigest.getInstance('SHA-256');digest.update(bytes);
    SHA256(n)=string(lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[])));
    clear cleanup;
end
provenance=table(File,SHA256);
end

function close_source(source,was_loaded)
if ~was_loaded && bdIsLoaded(source),close_system(source,0);end
end

function remove_model(model,scratch)
if bdIsLoaded(model),close_system(model,0);end
if isfolder(scratch),rmdir(scratch,'s');end
end
