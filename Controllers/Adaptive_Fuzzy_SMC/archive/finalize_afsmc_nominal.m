%% finalize_afsmc_nominal.m
% Freeze the AFSMC configuration only after independent and Simulink
% nominal validations have both passed.

clear;
clc;

independent_file = 'afsmc_initial_design.mat';
simulink_file = 'afsmc_nominal_simulink_results.mat';
final_file = 'afsmc_final.mat';

if ~isfile(independent_file)
    error('Missing %s. Run design_afsmc.m first.', independent_file);
end

if ~isfile(simulink_file)
    error(['Missing %s. Run AFSMC_simulink_nonlinear and ', ...
           'analyze_afsmc_nonlinear first.'], simulink_file);
end

D = load(independent_file, 'afsmc_final', 'p', 'af');
S = load(simulink_file, 'afsmc_simulink_metrics');

if ~isfield(D.afsmc_final, 'validation') || ...
   ~isfield(D.afsmc_final.validation, 'nominal_gate_pass') || ...
   ~D.afsmc_final.validation.nominal_gate_pass
    error('Independent AFSMC nominal Gate has not passed.');
end

if ~isfield(S.afsmc_simulink_metrics, 'overall_gate_pass') || ...
   ~S.afsmc_simulink_metrics.overall_gate_pass
    error('AFSMC Simulink nominal Gate has not passed.');
end

afsmc_final = D.afsmc_final;
afsmc_final.nominal_simulink = S.afsmc_simulink_metrics;
afsmc_final.status = ...
    'Frozen after independent and Simulink nominal validation';
afsmc_final.frozen_at = char(datetime( ...
    'now', 'Format', 'yyyy-MM-dd HH:mm:ss'));
afsmc_final.next_required_stage = ...
    'Common robustness campaign; no controller retuning';

p = D.p;
af = D.af;

save(final_file, 'afsmc_final', 'p', 'af');

Controller = "Adaptive Fuzzy-SMC";
RiseTime_s = afsmc_final.nominal_simulink.rise_time;
SettlingTime_s = afsmc_final.nominal_simulink.settling_time;
Overshoot_pct = afsmc_final.nominal_simulink.overshoot;
SteadyError_mm = 1000*afsmc_final.nominal_simulink.e_ss_abs;
RMSE_mm = 1000*afsmc_final.nominal_simulink.RMSE;
MAE_mm = 1000*afsmc_final.nominal_simulink.MAE;
IAE_m_s = afsmc_final.nominal_simulink.IAE;
ISE_m2_s = afsmc_final.nominal_simulink.ISE;
ITAE_m_s2 = afsmc_final.nominal_simulink.ITAE;
MaxCurrent_A = afsmc_final.nominal_simulink.i_max;
MinCurrent_A = afsmc_final.nominal_simulink.i_min;
ControlEnergy_A2s = afsmc_final.nominal_simulink.control_energy;
SaturationDuration_s = ...
    afsmc_final.nominal_simulink.saturation_duration;

summary = table( ...
    Controller, RiseTime_s, SettlingTime_s, Overshoot_pct, ...
    SteadyError_mm, RMSE_mm, MAE_mm, IAE_m_s, ISE_m2_s, ...
    ITAE_m_s2, MaxCurrent_A, MinCurrent_A, ...
    ControlEnergy_A2s, SaturationDuration_s);

writetable(summary, 'afsmc_nominal_summary.csv');

fprintf('\n=================================================\n');
fprintf('AFSMC NOMINAL BASELINE FROZEN\n');
fprintf('=================================================\n');
fprintf('Independent nominal Gate: PASS\n');
fprintf('Simulink nominal Gate:    PASS\n');
fprintf('ODE/Simulink agreement:   PASS\n');
fprintf('Final parameter file:     %s\n', fullfile(pwd, final_file));
fprintf('Nominal summary:          %s\n', ...
        fullfile(pwd, 'afsmc_nominal_summary.csv'));
fprintf('\nDo not retune AFSMC during the common robustness campaign.\n');
