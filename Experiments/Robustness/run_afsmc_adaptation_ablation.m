function campaign = run_afsmc_adaptation_ablation(run_simulations, resume_folder)
%RUN_AFSMC_ADAPTATION_ABLATION One ideal-feedback adaptation case per call.
% false (default) prepares six cases without loading or simulating a model.
% true runs at most one new case. Resume with (true,campaign.output_folder).
% Only afsmc_cfg(7) differs between on/off modes; frozen files are untouched.
% Completed and failed cases are retained and never silently rerun.
% A nominal-on baseline mismatch blocks the remaining cases.
if nargin<1, run_simulations=false; end
validateattributes(run_simulations,{'logical'},{'scalar'});
if nargin<2, resume_folder=''; end
assert((ischar(resume_folder) && (isrow(resume_folder) || isempty(resume_folder))) || ...
    (isstring(resume_folder) && isscalar(resume_folder) && ~ismissing(resume_folder)), ...
    'Resume folder must be a text scalar.');
folder=fileparts(mfilename('fullpath')); root=fileparts(fileparts(folder));
original_path=path;
path_cleanup=onCleanup(@() path(original_path));
addpath(fullfile(root,'Controllers','Adaptive_Fuzzy_SMC'));
cfg=common_experiment_config();
parameter_file=resolve_controller_file(root,'afsmc_final.mat');
frozen=load(parameter_file,'p','af');
validate_configuration(cfg,frozen);
on_vector=[frozen.p.m;frozen.p.g;frozen.p.k;frozen.af.lambda; ...
    frozen.af.k_s;frozen.af.phi;frozen.af.gamma;frozen.af.e_scale; ...
    frozen.af.s_scale;frozen.af.centers(:);frozen.af.mf_sigma; ...
    frozen.af.theta_min;frozen.af.theta_max];
off_vector=on_vector; off_vector(7)=0;
assert(numel(on_vector)==15 && all(isfinite(on_vector)) && ...
    isequal(find(on_vector~=off_vector),7),'Unexpected ablation intervention.');
ids=["P000_NOMINAL";"P010_M_LOW_K_HIGH";"P010_M_HIGH_K_LOW"];
all_scenarios=readtable(fullfile(folder,'parameter_uncertainty_scenarios.csv'), ...
    'TextType','string');
scenarios=all_scenarios([],:);
for k=1:numel(ids)
    selected=all_scenarios(string(all_scenarios.ScenarioID)==ids(k),:);
    assert(height(selected)==1,'Missing or duplicate declared scenario.');
    scenarios=[scenarios;selected]; %#ok<AGROW>
end
assert(isequal(scenarios.MassScale,[1;0.9;1.1]) && ...
    isequal(scenarios.KScale,[1;1.1;0.9]) && ...
    all(scenarios.DisturbanceMode==0 & scenarios.DisturbanceAmplitude_N==0 & ...
    scenarios.PositionNoiseStd_m==0),'Scenario inputs differ from the design.');
assert(all(abs(scenarios.MassActual_kg-cfg.nominal.m*scenarios.MassScale)<1e-14) && ...
    all(abs(scenarios.KActual-cfg.nominal.k*scenarios.KScale)<1e-14));
resource=struct('max_new_cases',1,'max_run_time_s',60,'max_log_points',100000, ...
    'stop_on_position_exit',true);
CaseID=strings(6,1); ScenarioID=CaseID; AdaptationMode=CaseID;
Gamma=zeros(6,1); MassScale=Gamma; KScale=Gamma;
for k=1:3
    for mode=1:2
        j=2*(k-1)+mode;
        modes=["adaptation_on","adaptation_off"];
        ScenarioID(j)=ids(k); AdaptationMode(j)=modes(mode);
        CaseID(j)=lower(ids(k))+"_"+modes(mode);
        Gamma(j)=frozen.af.gamma*(mode==1);
        MassScale(j)=scenarios.MassScale(k); KScale(j)=scenarios.KScale(k);
    end
end
plan=table(CaseID,ScenarioID,AdaptationMode,Gamma,MassScale,KScale);
model_file=fullfile(folder,'afsmc_robustness.slx');
inspect_source_logs(model_file);
provenance=fingerprints(root,folder,parameter_file,model_file);
inputs=struct('schema','afsmc-ablation-v1','cfg',cfg,'scenarios',scenarios, ...
    'plan',plan,'on_vector',on_vector,'off_vector',off_vector, ...
    'theta_initial',frozen.af.theta_initial(:),'resource',resource, ...
    'provenance',provenance,'matlab_version',version);
campaign=struct('prepared',true,'simulated',false,'completed',false, ...
    'blocked',false,'plan',plan,'resource',resource,'inputs',inputs);
disp(plan);
if ~run_simulations
    fprintf('Prepared six cases; no model loaded or simulation run.\n');
    return;
end
if isempty(resume_folder)
    output=allocate_run(root);
    save(fullfile(output,'inputs.mat'),'inputs');
    writetable(plan,fullfile(output,'plan.csv'));
    writetable(provenance,fullfile(output,'input_sha256.csv'));
else
    output=char(resume_folder);
    stored=load(fullfile(output,'inputs.mat'),'inputs');
    assert(isequaln(stored.inputs,inputs), ...
        'Resume blocked: configuration, source hashes or MATLAB version changed.');
    clear stored;
end
campaign.output_folder=output;
[results,baseline_pass]=read_records(output,plan);
if results.Status(1)~="pending" && ~baseline_pass
    campaign.blocked=true;
    campaign.block_reason="Nominal adaptation-on baseline or diagnostics failed";
else
    next=find(results.Status=="pending",1);
    if ~isempty(next)
        scenario=scenarios(ceil(next/2),:);
        vector=on_vector; vector(7)=plan.Gamma(next);
        entry=blank_entry(plan(next,:)); baseline=table(); checks=table();
        runtime=tic;
        fprintf('Running one case: %s\n',plan.CaseID(next));
        try
            trace_file=fullfile(output,char(plan.CaseID(next)+"_trace.mat"));
            reused_trace=isfile(trace_file);
            if reused_trace
                stored=load(trace_file,'out','scenario','vector','resource');
                assert(isequaln(stored.scenario,scenario) && ...
                    isequaln(stored.vector,vector) && isequaln(stored.resource,resource), ...
                    'Saved trace configuration differs from the declared case.');
                out=stored.out; clear stored;
                fprintf('Rechecking saved trace; no new simulation.\n');
            else
                out=simulate_case(folder,root,cfg,scenario,vector,resource);
                % Preserve raw evidence before metric/diagnostic evaluation.
                save(trace_file,'out','scenario','vector','resource','-v7.3');
            end
            [entry,checks]=evaluate_case(out,scenario,cfg,frozen,plan(next,:));
            entry.ReusedTrace=reused_trace;
            if next==1
                baseline=compare_nominal_baselines(entry);
                entry.NominalMatchPass=baseline.NominalMatchPass;
                writetable(baseline,fullfile(output,'ideal_nominal_match.csv'));
            end
            clear out;
        catch exception
            clear out;
            entry.Status="failed"; entry.ErrorMessage=string(exception.message);
            entry.Accepted=false;
            fprintf('Case failed: %s\n',exception.message);
            save(fullfile(output,char(plan.CaseID(next)+"_failure.mat")), ...
                'exception','scenario','vector');
        end
        entry.Runtime_s=toc(runtime);
        if ~isempty(checks)
            writetable(checks,fullfile(output,char(plan.CaseID(next)+"_checks.csv")));
        end
        % A case record is the completion checkpoint, including failures.
        save(fullfile(output,char(plan.CaseID(next)+"_record.mat")), ...
            'entry','checks','baseline');
        campaign.simulated=true;
        [results,baseline_pass]=read_records(output,plan);
        if results.Status(1)~="pending" && ~baseline_pass
            campaign.blocked=true;
            campaign.block_reason="Nominal adaptation-on baseline or diagnostics failed";
        end
        disp(entry(:,{'CaseID','Status','CommonGatePass','DiagnosticPass', ...
            'RMSE_mm','TailRMSE_mm','RawCurrentFeasible'}));
    end
end
campaign.results=results;
campaign.completed=all(results.Status~="pending");
campaign.nominal_baseline_pass=baseline_pass;
campaign.comparisons=paired_results(results);
writetable(results,fullfile(output,'all_results.csv'));
if ~isempty(campaign.comparisons)
    writetable(campaign.comparisons,fullfile(output,'comparisons.csv'));
end
save(fullfile(output,'campaign.mat'),'campaign');
if campaign.blocked
    fprintf('Campaign blocked by nominal baseline; inspect retained diagnostics.\n');
elseif campaign.completed
    fprintf('Six cases recorded. Comparisons are descriptive, not a stability certificate.\n');
else
    fprintf('Paused after at most one new case. Pending: %d\n',sum(results.Status=="pending"));
end
fprintf('Resume folder: %s\n',output);
end

function validate_configuration(cfg,frozen)
assert(frozen.af.lambda==50 && frozen.af.k_s==1 && frozen.af.phi==1e-4 && ...
    frozen.af.gamma==1000 && frozen.af.theta_min==-6 && frozen.af.theta_max==8 && ...
    numel(frozen.af.theta_initial)==9 && all(frozen.af.theta_initial(:)==0), ...
    'Frozen AFSMC differs from the declared ablation design.');
assert(frozen.p.m==cfg.nominal.m && frozen.p.g==cfg.nominal.g && ...
    frozen.p.k==cfg.nominal.k && cfg.test.x_initial==0.009 && ...
    cfg.test.v_initial==0 && cfg.test.x_reference==0.008 && ...
    cfg.test.start_time==0 && cfg.test.stop_time==2 && ...
    cfg.test.current_min==0 && cfg.test.current_max==1);
assert(strcmp(cfg.solver.name,'ode45') && strcmp(cfg.solver.type,'Variable-step') && ...
    str2double(cfg.solver.max_step)==1e-3 && str2double(cfg.solver.rel_tol)==1e-8 && ...
    str2double(cfg.solver.abs_tol)==1e-10,'Unexpected solver configuration.');
end

function inspect_source_logs(file)
% Inspect the SLX archive without loading or compiling a Simulink model.
scratch=tempname; mkdir(scratch);
cleanup=onCleanup(@() rmdir(scratch,'s'));
unzip(file,scratch);
document=xmlread(fullfile(scratch,'simulink','systems','system_root.xml'));
blocks=document.getElementsByTagName('Block');
required=["x_out","v_out","i_out","e_out","disturbance_force_out", ...
    "s_out","i_cmd_out","delta_hat_out","theta_hat_out","radicand_out","projection_out"];
found=strings(0,1);
for k=0:blocks.getLength-1
    block=blocks.item(k);
    if strcmp(char(block.getAttribute('BlockType')),'ToWorkspace')
        variable=xml_parameter(block,'VariableName');
        assert(strcmp(xml_parameter(block,'SaveFormat'),'Timeseries'), ...
            'Source logs must use Timeseries format.');
        found(end+1,1)=string(variable); %#ok<AGROW>
    end
end
assert(all(ismember(required,found)) && numel(unique(found))==numel(found), ...
    'Required AFSMC diagnostics missing or duplicate source log names.');
end

function value=xml_parameter(node,name)
value=''; children=node.getChildNodes;
for j=0:children.getLength-1
    child=children.item(j);
    if strcmp(char(child.getNodeName),'P') && strcmp(char(child.getAttribute('Name')),name)
        value=char(child.getTextContent); return;
    end
end
end

function out=simulate_case(folder,root,cfg,scenario,vector,resource)
source='afsmc_robustness'; model='afsmc_adaptation_ablation';
assert(~bdIsLoaded(model),'Close the existing temporary ablation model.');
was_loaded=bdIsLoaded(source);
if was_loaded
    assert(strcmp(get_param(source,'Dirty'),'off'),'Save unsaved source-model changes first.');
end
source_cleanup=onCleanup(@() close_source(source,was_loaded));
[original,~]=make_controller_sim_input('AFSMC',scenario,root,folder,cfg);
scratch=tempname; mkdir(scratch);
cleanup=onCleanup(@() remove_scratch(model,scratch));
copyfile(fullfile(folder,[source,'.slx']),fullfile(scratch,[model,'.slx']));
load_system(fullfile(scratch,[model,'.slx']));
% Require the original true-state and adaptive-state connections.
require_connection(model,'Demux',1,'MATLAB Function1',1);
require_connection(model,'Demux',2,'MATLAB Function1',2);
require_connection(model,'AFSMC_Config',1,'MATLAB Function1',5);
integrators=find_system(model,'SearchDepth',1,'BlockType','Integrator');
theta_block='';
for k=1:numel(integrators)
    if strcmp(get_param(integrators{k},'InitialCondition'),'theta_initial')
        assert(isempty(theta_block),'Multiple adaptive-state integrators.');
        theta_block=integrators{k};
    end
end
assert(~isempty(theta_block),'Missing adaptive-state integrator.');
require_connection(model,'MATLAB Function1',5,get_param(theta_block,'Name'),1);
require_connection(model,get_param(theta_block,'Name'),1,'MATLAB Function1',4);
install_position_guard(model,cfg);
input=Simulink.SimulationInput(model);
for k=1:numel(original.Variables)
    variable=original.Variables(k);
    input=input.setVariable(variable.Name,variable.Value);
    if strcmp(variable.Name,'afsmc_cfg')
        expected=variable.Value; expected(7)=vector(7);
        assert(isequal(expected,vector),'Unexpected change to frozen controller inputs.');
    end
end
input=input.setVariable('afsmc_cfg',vector);
% TimeOut is a simulation option requiring a numeric scalar in R2022a.
input=input.setModelParameter('SolverType',cfg.solver.type,'Solver',cfg.solver.name, ...
    'StartTime',num2str(cfg.test.start_time),'StopTime',num2str(cfg.test.stop_time), ...
    'MaxStep',cfg.solver.max_step,'RelTol',cfg.solver.rel_tol,'AbsTol',cfg.solver.abs_tol, ...
    'ReturnWorkspaceOutputs','on','SimulationMode','normal','TimeOut', ...
    resource.max_run_time_s,'SaveTime','off','SaveState','off', ...
    'SaveOutput','off','SignalLogging','off');
% Limit each diagnostic log. Truncated logs cannot pass completion checks.
logs=find_system(model,'SearchDepth',1,'BlockType','ToWorkspace');
for k=1:numel(logs)
    set_param(logs{k},'MaxDataPoints',num2str(resource.max_log_points),'Decimation','1');
end
out=sim(input);
end

function install_position_guard(model,cfg)
% Monitor true gap in the temporary model; preserve all controller connections.
% Stop after the first solver step outside the declared operating envelope.
assert(cfg.limits.position_min>0 && ...
    cfg.limits.position_min<cfg.test.x_initial && ...
    cfg.test.x_initial<cfg.limits.position_max);
names={'GapLowerLimit','GapUpperLimit'};
operators={'<','>'};
limits=[cfg.limits.position_min,cfg.limits.position_max];
for k=1:2
    constant=[model,'/',names{k}];
    comparison=[model,'/',names{k},'Exceeded'];
    add_block('simulink/Sources/Constant',constant, ...
        'Value',num2str(limits(k),17));
    add_block('simulink/Logic and Bit Operations/Relational Operator', ...
        comparison,'Operator',operators{k});
    add_line(model,'Demux/1',[names{k},'Exceeded/1'],'autorouting','on');
    add_line(model,[names{k},'/1'],[names{k},'Exceeded/2'],'autorouting','on');
end
add_block('simulink/Logic and Bit Operations/Logical Operator', ...
    [model,'/GapEnvelopeExit'],'Operator','OR','Inputs','2');
add_block('simulink/Sinks/Stop Simulation',[model,'/StopOnGapExit']);
add_line(model,'GapLowerLimitExceeded/1','GapEnvelopeExit/1','autorouting','on');
add_line(model,'GapUpperLimitExceeded/1','GapEnvelopeExit/2','autorouting','on');
add_line(model,'GapEnvelopeExit/1','StopOnGapExit/1','autorouting','on');
end

function require_connection(model,source,port,destination,input_port)
src=get_param([model,'/',source],'PortHandles');
dst=get_param([model,'/',destination],'PortHandles');
line=get_param(dst.Inport(input_port),'Line');
while line~=-1 && get_param(line,'SrcPortHandle')==-1
    line=get_param(line,'LineParent');
end
assert(line~=-1 && get_param(line,'SrcPortHandle')==src.Outport(port), ...
    'Required ideal-feedback connection changed: %s to %s.',source,destination);
end

function [entry,checks]=evaluate_case(out,scenario,cfg,frozen,plan_row)
entry=blank_entry(plan_row);
row=calculate_common_metrics(out,'AFSMC',scenario,cfg);
names=fieldnames(row);
for k=1:numel(names), entry.(names{k})=row.(names{k}); end
[t,s]=signal_values(out,'s_out',1);
[x,px]=aligned_values(out,'x_out',1,t); [v,pv]=aligned_values(out,'v_out',1,t);
[theta,pt]=aligned_values(out,'theta_hat_out',9,t);
[delta,pd]=aligned_values(out,'delta_hat_out',1,t);
[raw,pr]=aligned_values(out,'i_cmd_out',1,t);
[rad,pa]=aligned_values(out,'radicand_out',1,t);
[projection,pp]=aligned_values(out,'projection_out',1,t);
alignment=px && pv && pt && pd && pr && pa && pp;
finite=all(isfinite(theta(:))) && all(isfinite([s;delta;raw;rad;projection]));
surface_error=max(abs(s-(v+frozen.af.lambda*(x-cfg.test.x_reference))));
expected=zeros(size(delta));
for k=1:numel(t)
    xi=afsmc_fuzzy_basis(x(k)-cfg.test.x_reference,s(k),frozen.af);
    expected(k)=theta(k,:)*xi;
end
estimate_error=max(abs(delta-expected));
off_pass=plan_row.AdaptationMode~="adaptation_off" || ...
    (max(abs(theta(:)))<=1e-12 && max(abs(delta))<=1e-12);
entry.ThetaMin=min(theta(:)); entry.ThetaMax=max(theta(:));
entry.ThetaFinalNorm=norm(theta(end,:));
bound_pass=entry.ThetaMin>=frozen.af.theta_min-1e-3 && ...
    entry.ThetaMax<=frozen.af.theta_max+1e-3;
initial_pass=max(abs(theta(1,:).'-frozen.af.theta_initial(:)))<=1e-12 && ...
    abs(t(1)-cfg.test.start_time)<=1e-10;
Check=["Diagnostic log alignment";"Finite adaptive diagnostics"; ...
    "True-state sliding identity";"Fuzzy output identity"; ...
    "Off-mode zero compensation";"Adaptive parameter bounds";"Zero initial parameters"];
Pass=[alignment;finite;surface_error<=1e-10;estimate_error<=1e-8; ...
    off_pass;bound_pass;initial_pass];
checks=table(Check,Pass);
entry.DiagnosticPass=all(Pass);
entry.SurfaceIdentityMaxError_mps=surface_error;
entry.FuzzyIdentityMaxError_mps2=estimate_error;
entry.ThetaBoundExcursion=max([0,frozen.af.theta_min-entry.ThetaMin, ...
    entry.ThetaMax-frozen.af.theta_max]);
entry.ProjectionDuration_s=trapz(t,double(projection>0.5));
entry.RawCurrentMin_A=min(raw); entry.RawCurrentMax_A=max(raw);
entry.RawCurrentFeasible=min(raw)>=cfg.test.current_min-1e-10 && ...
    max(raw)<=cfg.test.current_max+1e-10;
entry.MinRadicand_A2=min(rad); entry.RadicandFeasible=min(rad)>=-1e-10;
[tx,xraw]=signal_values(out,'x_out',1);
[~,vraw]=signal_values(out,'v_out',1);
entry.PositionFloorActive=any(xraw<=cfg.limits.position_floor);
entry.VelocityEnvelopePass=all(abs(vraw)<=0.05);
entry.TailWindowComplete=tx(1)<=cfg.test.stop_time-0.2 && ...
    abs(tx(end)-cfg.test.stop_time)<=1e-8;
if entry.TailWindowComplete
    tail_start=cfg.test.stop_time-0.2;
    tail_t=[tail_start;tx(tx>tail_start)];
    error=interp1(tx,xraw,tail_t,'linear')-cfg.test.x_reference;
    entry.TailSignedMean_mm=1000*trapz(tail_t,error)/0.2;
    entry.TailRMSE_mm=1000*sqrt(trapz(tail_t,error.^2)/0.2);
    entry.TailPeakAbsError_mm=1000*max(abs(error));
end
rho=scenario.KActual*frozen.p.m/(scenario.MassActual_kg*frozen.p.k);
oracle=(scenario.GravityActual_m_s2+frozen.af.lambda*v)/rho- ...
    (frozen.p.g+frozen.af.lambda*v);
entry.CompensationErrorRMS_mps2=sqrt(trapz(t,(oracle-delta).^2)/(t(end)-t(1)));
entry.SimulationPass=row.RunCompletionPass && row.FiniteSignalsPass;
entry.Status="completed";
if ~row.RunCompletionPass, entry.Status="incomplete"; end
entry.Accepted=entry.SimulationPass && row.CommonGatePass && entry.DiagnosticPass;
end

function [time,data]=signal_values(out,name,width)
signal=out.get(name);
assert(isa(signal,'timeseries'),'Required Timeseries log missing: %s.',name);
time=signal.Time(:); data=squeeze(signal.Data);
assert(numel(time)>=2 && all(isfinite(time)) && all(diff(time)>0));
if width==1
    data=data(:);
elseif isequal(size(data),[width,numel(time)]) && numel(time)~=width
    data=data.';
end
assert(isequal(size(data),[numel(time),width]),'Unexpected log shape: %s.',name);
end

function [data,pass]=aligned_values(out,name,width,query)
[time,values]=signal_values(out,name,width);
if isequal(time,query)
    data=values; pass=true; return;
end
% Linear storage; do not create pairwise timestamp distance matrices.
bounded=min(max(query,time(1)),time(end));
left=interp1(time,(1:numel(time)).',bounded,'previous');
right=min(left+1,numel(time));
indices=left;
take=abs(time(right)-query)<abs(time(left)-query);
indices(take)=right(take);
pass=all(abs(time(indices)-query)<=1e-10);
data=values(indices,:);
end

function entry=blank_entry(plan_row)
row=empty_result_row(); row.Controller="AFSMC"; row.Status="pending";
row.ReusedTrace=false;
row.CaseID=plan_row.CaseID; row.ScenarioID=plan_row.ScenarioID;
row.AdaptationMode=plan_row.AdaptationMode; row.Gamma=plan_row.Gamma;
row.MassScale=plan_row.MassScale; row.KScale=plan_row.KScale;
names={'TailSignedMean_mm','TailRMSE_mm','TailPeakAbsError_mm','ThetaMin', ...
    'ThetaMax','ThetaFinalNorm','ThetaBoundExcursion','ProjectionDuration_s', ...
    'RawCurrentMin_A','RawCurrentMax_A','MinRadicand_A2', ...
    'CompensationErrorRMS_mps2','SurfaceIdentityMaxError_mps','FuzzyIdentityMaxError_mps2'};
for k=1:numel(names), row.(names{k})=NaN; end
names={'DiagnosticPass','Accepted','NominalMatchPass','RawCurrentFeasible', ...
    'RadicandFeasible','PositionFloorActive','VelocityEnvelopePass','TailWindowComplete'};
for k=1:numel(names), row.(names{k})=false; end
entry=struct2table(row);
end

function [results,baseline_pass]=read_records(folder,plan)
results=table();
for k=1:height(plan)
    file=fullfile(folder,char(plan.CaseID(k)+"_record.mat"));
    entry=blank_entry(plan(k,:));
    if isfile(file)
        stored=load(file,'entry'); entry=stored.entry;
        assert(height(entry)==1 && entry.CaseID==plan.CaseID(k) && ...
            entry.Gamma==plan.Gamma(k),'Case checkpoint mismatch.');
        assert(ismember(entry.Status,["completed","incomplete","failed"]));
    end
    results=[results;entry]; %#ok<AGROW>
end
baseline_pass=results.NominalMatchPass(1) && results.Accepted(1);
end

function comparisons=paired_results(results)
comparisons=table(); ids=unique(results.ScenarioID,'stable');
metrics={'RMSE_mm','IAE_m_s','TailSignedMean_mm','TailRMSE_mm', ...
    'TailPeakAbsError_mm','ControlEnergy_A2s','SaturationDuration_s', ...
    'MinPosition_mm','MaxPosition_mm','MinCurrent_A','MaxCurrent_A', ...
    'ThetaMin','ThetaMax','ThetaFinalNorm','ProjectionDuration_s','CompensationErrorRMS_mps2'};
for k=1:numel(ids)
    on=results(results.ScenarioID==ids(k) & results.AdaptationMode=="adaptation_on",:);
    off=results(results.ScenarioID==ids(k) & results.AdaptationMode=="adaptation_off",:);
    if on.Status=="pending" || off.Status=="pending", continue; end
    row=struct('ScenarioID',ids(k),'OnStatus',on.Status,'OffStatus',off.Status, ...
        'OnCommonGatePass',on.CommonGatePass,'OffCommonGatePass',off.CommonGatePass, ...
        'OnDiagnosticPass',on.DiagnosticPass,'OffDiagnosticPass',off.DiagnosticPass, ...
        'BothRunsComplete',on.SimulationPass && off.SimulationPass, ...
        'BothTailWindowsComplete',on.TailWindowComplete && off.TailWindowComplete);
    for j=1:numel(metrics)
        name=metrics{j}; row.(['On_',name])=on.(name);
        row.(['Off_',name])=off.(name); row.(['Delta_',name])=on.(name)-off.(name);
    end
    comparisons=[comparisons;struct2table(row)]; %#ok<AGROW>
end
end

function manifest=fingerprints(root,folder,parameter_file,model_file)
files={parameter_file,model_file,fullfile(folder,'run_afsmc_adaptation_ablation.m'), ...
    fullfile(folder,'AFSMC_ADAPTATION_ABLATION_DESIGN.md'), ...
    fullfile(folder,'common_experiment_config.m'), ...
    fullfile(folder,'parameter_uncertainty_scenarios.csv'), ...
    fullfile(folder,'make_controller_sim_input.m'),fullfile(folder,'scenario_to_plant_cfg.m'), ...
    fullfile(folder,'calculate_common_metrics.m'),fullfile(folder,'compare_nominal_baselines.m'), ...
    fullfile(folder,'empty_result_row.m'),fullfile(folder,'resolve_controller_file.m'), ...
    fullfile(root,'Controllers','Adaptive_Fuzzy_SMC','afsmc_fuzzy_basis.m')};
File=string(files(:)); SHA256=strings(numel(files),1);
for k=1:numel(files)
    fid=fopen(files{k},'rb'); assert(fid>=0,'Cannot read input: %s',files{k});
    cleanup=onCleanup(@() fclose(fid)); bytes=fread(fid,Inf,'*uint8'); clear cleanup;
    digest=java.security.MessageDigest.getInstance('SHA-256');
    digest.update(typecast(bytes,'int8')); value=typecast(digest.digest(),'uint8');
    SHA256(k)=string(lower(reshape(dec2hex(value,2).',1,[])));
end
manifest=table(File,SHA256);
end

function folder=allocate_run(root)
parent=fullfile(root,'Results','Robustness','afsmc_adaptation_ablation_v1');
index=1;
while isfolder(fullfile(parent,sprintf('run_%03d',index))), index=index+1; end
folder=fullfile(parent,sprintf('run_%03d',index)); mkdir(folder);
end

function close_source(model,was_loaded)
if ~was_loaded && bdIsLoaded(model), close_system(model,0); end
end

function remove_scratch(model,folder)
if bdIsLoaded(model), close_system(model,0); end
if isfolder(folder), rmdir(folder,'s'); end
end
