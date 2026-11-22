function test_disturbance_infrastructure()
%TEST_DISTURBANCE_INFRASTRUCTURE Deterministic checks without full simulations.
cfg = common_experiment_config(); cfg.test.stop_time=5;
cfg.disturbance_test.tail_duration_s=0.5;
cfg.disturbance_test.hold_duration_s=0.2;
scenarios=build_disturbance_scenarios(cfg);
assert(height(scenarios)==18 && numel(unique(scenarios.ScenarioID))==18);
for j=1:height(scenarios)
    scenario=scenarios(j,:); pc=scenario_to_plant_cfg(scenario,cfg);
    a=scenario.DisturbanceAmplitude_N;
    [~,before]=maglev_dynamics_robust([0.008;0],cfg.nominal.i0,0.9,pc);
    assert(before==0);
    sample_time=1.1;
    if scenario.DisturbanceMode==3, sample_time=1.05; end
    [dx,force]=maglev_dynamics_robust([0.008;0],cfg.nominal.i0,sample_time,pc);
    assert(abs(force-a)<1e-12 && abs(dx(2)-a/cfg.nominal.m)<1e-10);
    [~,after]=maglev_dynamics_robust([0.008;0],cfg.nominal.i0,4,pc);
    if scenario.DisturbanceMode==2
        assert(after==a);
    else
        assert(after==0);
    end
end
% A persistent oscillation with zero mean must fail the tail tracking gate.
t=(0:0.001:5)'; x=cfg.test.x_reference+1e-4*sin(2*pi*10*t);
row=empty_result_row(); row.CommonGatePass=true;
out=Simulink.SimulationOutput;
force=zeros(size(t));
force(t>=1 & t<=1.2)=scenarios.DisturbanceAmplitude_N(1);
out.disturbance_force_out=timeseries(force,t);
out.x_out=timeseries(x,t);
row=calculate_disturbance_metrics(row,out,scenarios(1,:),cfg);
assert(~row.TailTrackingPass && ~row.CommonGatePass);
% A settled trajectory must recover immediately after pulse removal.
x=cfg.test.x_reference*ones(size(t));
x(t>1 & t<1.2)=x(t>1 & t<1.2)+1e-4;
out.x_out=timeseries(x,t);
row=empty_result_row(); row.CommonGatePass=true;
row=calculate_disturbance_metrics(row,out,scenarios(1,:),cfg);
assert(row.CommonGatePass && row.RecoveryTime_s<=0.001);
% Returning inside the band too late does not establish sustained recovery.
x=cfg.test.x_reference*ones(size(t)); x(t>1 & t<4.95)=x(t>1 & t<4.95)+1e-4;
out.x_out=timeseries(x,t);
row=empty_result_row(); row.CommonGatePass=true;
row=calculate_disturbance_metrics(row,out,scenarios(1,:),cfg);
assert(~row.RecoveryPass && ~row.CommonGatePass);
% A missing injected force must fail even if tracking is perfect.
x=cfg.test.x_reference*ones(size(t));
out.x_out=timeseries(x,t);
out.disturbance_force_out=timeseries(zeros(size(t)),t);
row=empty_result_row(); row.CommonGatePass=true;
row=calculate_disturbance_metrics(row,out,scenarios(1,:),cfg);
assert(~row.ForceProfilePass && ~row.CommonGatePass);
% Run folders must be unique and preserve files from earlier runs.
test_root = tempname; mkdir(test_root);
cleanup = onCleanup(@() rmdir(test_root,'s'));
first = create_disturbance_run_folder(test_root);
sentinel = fullfile(first,'sentinel.txt');
fid = fopen(sentinel,'w'); fprintf(fid,'preserve'); fclose(fid);
second = create_disturbance_run_folder(test_root);
assert(endsWith(first,'run_001') && endsWith(second,'run_002'));
assert(isfile(sentinel) && isfolder(fullfile(second,'traces')));
fprintf('Disturbance infrastructure tests passed.\n');
end
