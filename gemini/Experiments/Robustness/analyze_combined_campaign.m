function analysis=analyze_combined_campaign(run_folder,save_tables)
%ANALYZE_COMBINED_CAMPAIGN Matched comparisons from saved pilot CSV tables.
% analysis=analyze_combined_campaign(folder) reads only; no files are changed.
% analysis=analyze_combined_campaign(folder,true) also saves comparison tables.
% No models, simulation outputs or MAT traces are loaded. No simulations run.
% Full-run and tail metrics compare all controls. Post-pulse metrics compare
% combined versus force-only cases; parameter-only post-pulse metrics are absent.
if nargin<1 || isempty(run_folder)
    root=fileparts(fileparts(fileparts(mfilename('fullpath'))));
    run_folder=fullfile(root,'Results','Combined','ideal_feedback_pilot_v1','run_001');
end
if nargin<2,save_tables=false;end
validateattributes(save_tables,{'logical'},{'scalar'});
assert((ischar(run_folder) && isrow(run_folder)) || ...
    (isstring(run_folder) && isscalar(run_folder) && ~ismissing(run_folder)), ...
    'Run folder must be a text scalar.');
run_folder=char(run_folder);
results_file=fullfile(run_folder,'all_results.csv');plan_file=fullfile(run_folder,'plan.csv');
results=readtable(results_file,'TextType','string');
plan=readtable(plan_file,'TextType','string');
validate_inputs(results,plan);
combined=results(results.ScenarioRole=="combined",:);
tracking_rows=cell(height(combined),1);effort_rows=tracking_rows;
for n=1:height(combined)
    current=combined(n,:);
    nominal=matched_row(results,current.Controller,current.NominalControlID);
    parameter=matched_row(results,current.Controller,current.ParameterControlID);
    force=matched_row(results,current.Controller,current.ForceControlID);
    assert(nominal.ScenarioRole=="nominal_control" && ...
        parameter.ScenarioRole=="parameter_control" && force.ScenarioRole=="force_control", ...
        'A matched reference has the wrong role.');
    assert(current.MassScale==parameter.MassScale && current.KScale==parameter.KScale && ...
        force.MassScale==1 && force.KScale==1 && nominal.MassScale==1 && nominal.KScale==1);
    descriptors={'DisturbanceMode','DisturbanceAmplitude_N','DisturbanceStart_s', ...
        'DisturbanceEnd_s','DisturbanceFrequency_Hz'};
    assert(all(abs(current{1,descriptors}-force{1,descriptors})<=1e-12), ...
        'Combined and force-only profiles must match.');
    assert(parameter.DisturbanceMode==0 && parameter.DisturbanceAmplitude_N==0 && ...
        nominal.DisturbanceMode==0 && nominal.DisturbanceAmplitude_N==0);

    track=identifiers(current,nominal,parameter,force);
    track.NominalRMSE_mm=nominal.RMSE_mm;
    track.ParameterRMSE_mm=parameter.RMSE_mm;
    track.ForceRMSE_mm=force.RMSE_mm;
    track.CombinedRMSE_mm=current.RMSE_mm;
    track.DeltaRMSE_vsParameter_mm=current.RMSE_mm-parameter.RMSE_mm;
    track.DeltaRMSE_vsForce_mm=current.RMSE_mm-force.RMSE_mm;
    track.ParameterTailRMSE_mm=parameter.TailRMSError_mm;
    track.ForceTailRMSE_mm=force.TailRMSError_mm;
    track.CombinedTailRMSE_mm=current.TailRMSError_mm;
    track.DeltaTailRMSE_vsParameter_mm=current.TailRMSError_mm-parameter.TailRMSError_mm;
    track.ForcePostPeak_mm=force.PostDisturbancePeakError_mm;
    track.CombinedPostPeak_mm=current.PostDisturbancePeakError_mm;
    track.DeltaPostPeak_vsForce_mm=current.PostDisturbancePeakError_mm-force.PostDisturbancePeakError_mm;
    track.ForcePostRMSE_mm=force.PostDisturbanceRMSE_mm;
    track.CombinedPostRMSE_mm=current.PostDisturbanceRMSE_mm;
    track.DeltaPostRMSE_vsForce_mm=current.PostDisturbanceRMSE_mm-force.PostDisturbanceRMSE_mm;
    track.ForceRecovery_s=force.RecoveryTime_s;
    track.CombinedRecovery_s=current.RecoveryTime_s;
    track.DeltaRecovery_vsForce_s=current.RecoveryTime_s-force.RecoveryTime_s;
    track.CombinedTailPeak_mm=current.TailMaxError_mm;
    track.AllMatchedAccepted=logical(current.Accepted && nominal.Accepted && ...
        parameter.Accepted && force.Accepted);
    tracking_rows{n}=struct2table(track);

    effort=identifiers(current,nominal,parameter,force);
    effort.CombinedMinCurrent_A=current.MinCurrent_A;
    effort.CombinedMaxCurrent_A=current.MaxCurrent_A;
    effort.ParameterMaxCurrent_A=parameter.MaxCurrent_A;
    effort.ForceMaxCurrent_A=force.MaxCurrent_A;
    effort.ParameterSaturation_s=parameter.SaturationDuration_s;
    effort.ForceSaturation_s=force.SaturationDuration_s;
    effort.CombinedSaturation_s=current.SaturationDuration_s;
    effort.DeltaSaturation_vsParameter_s=current.SaturationDuration_s-parameter.SaturationDuration_s;
    effort.DeltaSaturation_vsForce_s=current.SaturationDuration_s-force.SaturationDuration_s;
    % This is integral((i-i_nominal)^2 dt), not electrical energy in joules.
    effort.ParameterCurrentDeviationIntegral_A2s=parameter.ControlEnergy_A2s;
    effort.ForceCurrentDeviationIntegral_A2s=force.ControlEnergy_A2s;
    effort.CombinedCurrentDeviationIntegral_A2s=current.ControlEnergy_A2s;
    effort.DeltaCurrentDeviationIntegral_vsParameter_A2s=current.ControlEnergy_A2s-parameter.ControlEnergy_A2s;
    effort.CombinedAppliedCurrentPass=logical(current.CurrentLimitsPass);
    % NaN remains unavailable for controllers without a saved raw-command log.
    effort.CombinedRawCurrentFeasible=current.RawCurrentFeasible;
    effort_rows{n}=struct2table(effort);
end
tracking=vertcat(tracking_rows{:});effort=vertcat(effort_rows{:});
analysis=struct('schema','combined-analysis-v1','run_folder',run_folder, ...
    'case_count',height(results),'accepted_count',sum(results.Accepted), ...
    'combined_count',height(combined),'tracking',tracking,'effort',effort, ...
    'whole_run_window_s',[0 5],'post_pulse_window_s',[1 5], ...
    'tail_window_s',[4.5 5],'recovery_anchor_s',1.2, ...
    'recovery_error_band_mm',.05,'recovery_hold_s',.2, ...
    'simulations_run',0,'tables_saved',false);
analysis.notes=[ ...
    "Positive delta means a larger metric than the matched reference."; ...
    "Deltas are descriptive, not an additive decomposition of nonlinear effects."; ...
    "Post-pulse errors are relative to the reference, not to a pre-pulse offset."; ...
    "Zero recovery means the error remains in band from pulse end for the required hold."; ...
    "All current/effort metrics cover 0-5 s, including the initial transient."; ...
    "Current-deviation integral is not electrical energy; voltage is not modeled."; ...
    "Raw-current feasibility is unavailable when the source log is absent."; ...
    "Acceptance covers this ideal-feedback pilot, not noise or global stability."];
analysis.provenance=struct('results_sha256',file_hash(results_file), ...
    'plan_sha256',file_hash(plan_file),'analysis_sha256',file_hash([mfilename('fullpath'),'.m']));
if save_tables
    write_table(tracking,fullfile(run_folder,'tracking_comparison.csv'));
    write_table(effort,fullfile(run_folder,'effort_comparison.csv'));
    analysis.tables_saved=true;
    file=fullfile(run_folder,'combined_analysis.mat');temporary=[file,'.tmp.mat'];
    save(temporary,'analysis');movefile(temporary,file,'f');
end
fprintf('Reviewed %d completed cases: %d accepted; %d matched combined comparisons.\n', ...
    analysis.case_count,analysis.accepted_count,analysis.combined_count);
disp(tracking(:,{'Controller','ScenarioID','CombinedRMSE_mm', ...
    'CombinedPostPeak_mm','CombinedRecovery_s','DeltaRMSE_vsParameter_mm'}));
disp(effort(:,{'Controller','ScenarioID','CombinedMaxCurrent_A', ...
    'CombinedSaturation_s','CombinedRawCurrentFeasible'}));
fprintf('No simulations or trace loads. Comparison tables saved: %d\n',save_tables);
end

function validate_inputs(results,plan)
required={'CaseID','Controller','ScenarioID','ScenarioRole','FeedbackMode', ...
    'NominalControlID','ParameterControlID','ForceControlID','MassScale','KScale', ...
    'DisturbanceMode','DisturbanceAmplitude_N','DisturbanceStart_s','DisturbanceEnd_s', ...
    'DisturbanceFrequency_Hz','Status','Accepted','CommonGatePass','RunCompletionPass', ...
    'NominalMatchPass','StopTime_s','RMSE_mm','TailRMSError_mm','TailMaxError_mm', ...
    'PostDisturbancePeakError_mm','PostDisturbanceRMSE_mm','RecoveryTime_s', ...
    'MinCurrent_A','MaxCurrent_A','SaturationDuration_s','ControlEnergy_A2s', ...
    'CurrentLimitsPass','RawCurrentFeasible','ForceProfilePass','RecoveryPass', ...
    'PreDisturbanceTrackingPass'};
assert(all(ismember(required,results.Properties.VariableNames)),'Required result columns missing.');
assert(height(results)==28 && height(plan)==28 && ...
    numel(unique(results.CaseID))==28 && numel(unique(plan.CaseID))==28, ...
    'Expected 28 unique cases in both results and plan.');
assert(all(results.Status=="completed") && all(results.RunCompletionPass==1) && ...
    all(abs(results.StopTime_s-5)<1e-8), ...
    'Full-duration comparisons require completed five-second cases.');
assert(all(results.FeedbackMode=="ideal_state"),'This analysis requires ideal feedback.');
controllers=["PID";"LQI";"SMC";"AFSMC"];
assert(isequal(sort(unique(results.Controller)),sort(controllers)));
keys={'Controller','ScenarioID','ScenarioRole','NominalControlID','ParameterControlID','ForceControlID'};
numeric={'MassScale','KScale','DisturbanceMode','DisturbanceAmplitude_N', ...
    'DisturbanceStart_s','DisturbanceEnd_s','DisturbanceFrequency_Hz'};
metrics={'RMSE_mm','TailRMSError_mm','TailMaxError_mm','MinCurrent_A', ...
    'MaxCurrent_A','SaturationDuration_s','ControlEnergy_A2s'};
assert(all(all(isfinite(results{:,metrics}))), 'Full-run metrics are missing or nonfinite.');
for n=1:height(results)
    row=results(n,:);declared=plan(plan.CaseID==row.CaseID,:);
    assert(height(declared)==1,'Case missing from saved plan.');
    for k=1:numel(keys)
        assert(isequal(normalize_text(row.(keys{k})),normalize_text(declared.(keys{k}))), ...
            'Result identity/reference differs from plan: %s.',keys{k});
    end
    assert(all(isfinite(row{1,numeric})) && ...
        all(abs(row{1,numeric}-declared{1,numeric})<=1e-12), ...
        'Scenario metadata is missing or differs from plan; run metadata repair first.');
end
for n=1:numel(controllers)
    rows=results(results.Controller==controllers(n),:);
    assert(height(rows)==7 && sum(rows.ScenarioRole=="nominal_control")==1 && ...
        sum(rows.ScenarioRole=="parameter_control")==2 && ...
        sum(rows.ScenarioRole=="force_control")==2 && sum(rows.ScenarioRole=="combined")==2);
    nominal=rows(rows.ScenarioRole=="nominal_control",:);
    assert(nominal.Accepted==1 && nominal.NominalMatchPass==1,'Nominal control was not accepted.');
end
pulse=results.ScenarioRole=="force_control" | results.ScenarioRole=="combined";
assert(all(results.DisturbanceMode(pulse)==1) && ...
    all(abs(abs(results.DisturbanceAmplitude_N(pulse))-.04905)<1e-12) && ...
    all(results.DisturbanceStart_s(pulse)==1) && ...
    all(abs(results.DisturbanceEnd_s(pulse)-1.2)<1e-12), 'Unexpected pulse definition.');
post={'PostDisturbancePeakError_mm','PostDisturbanceRMSE_mm','RecoveryTime_s'};
assert(all(all(isfinite(results{pulse,post}))), 'Required post-pulse metrics are unavailable.');
end

function value=normalize_text(value)
value=string(value);value(ismissing(value))="";
end

function row=matched_row(results,controller,scenario)
row=results(results.Controller==controller & results.ScenarioID==scenario,:);
assert(height(row)==1,'Missing or duplicate matched controller/scenario reference.');
end

function row=identifiers(current,nominal,parameter,force)
row=struct('CaseID',current.CaseID,'Controller',current.Controller, ...
    'ScenarioID',current.ScenarioID,'NominalCaseID',nominal.CaseID, ...
    'ParameterCaseID',parameter.CaseID,'ForceCaseID',force.CaseID);
end

function write_table(data,file)
temporary=[file,'.tmp.csv'];writetable(data,temporary);
saved=readtable(temporary,'TextType','string');
assert(height(saved)==height(data) && ...
    isequal(saved.Properties.VariableNames,data.Properties.VariableNames), ...
    'Comparison table schema changed during CSV export.');
for n=1:width(data)
    expected=data{:,n};observed=saved{:,n};
    if isnumeric(expected) || islogical(expected)
        expected=double(expected);observed=double(observed);
        matches=(isnan(expected) & isnan(observed)) | ...
            (isfinite(expected) & isfinite(observed) & ...
            abs(expected-observed)<=8*eps(max(1,abs(expected))));
        assert(all(matches),'Comparison values changed during CSV export.');
    else
        assert(isequal(normalize_text(expected),normalize_text(observed)), ...
            'Comparison labels changed during CSV export.');
    end
end
movefile(temporary,file,'f');
end

function value=file_hash(file)
fid=fopen(file,'rb');assert(fid~=-1,'Missing provenance input: %s',file);
cleanup=onCleanup(@()fclose(fid));bytes=fread(fid,inf,'*uint8');
digest=java.security.MessageDigest.getInstance('SHA-256');digest.update(bytes);
value=lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2).',1,[]));
end
