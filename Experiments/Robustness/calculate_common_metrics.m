function row = calculate_common_metrics( ...
    out, controller, scenario, cfg)
%CALCULATE_COMMON_METRICS Common metrics for fair controller comparison.

required_signals = { ...
    'x_out', 'v_out', 'i_out', 'e_out', ...
    'disturbance_force_out'};

available = string(out.who);
for index = 1:numel(required_signals)
    assert(any(available == required_signals{index}), ...
        'Required signal "%s" is missing.', ...
        required_signals{index});
end

[t, x] = read_timeseries(out.get('x_out'));
[tv, v_raw] = read_timeseries(out.get('v_out'));
[ti, i_raw] = read_timeseries(out.get('i_out'));
[tf, force_raw] = read_timeseries( ...
    out.get('disturbance_force_out'));

v = safe_interpolate(tv, v_raw, t);
i = safe_interpolate(ti, i_raw, t);
disturbance_force = safe_interpolate(tf, force_raw, t);

x_ref = cfg.test.x_reference;
x_initial = cfg.test.x_initial;
i0 = cfg.nominal.i0;
error_common = x - x_ref;
duration = t(end) - t(1);

assert(duration > 0, ...
    'Simulation time vector must have positive duration.');

try
    info = stepinfo( ...
        x, t, x_ref, x_initial, ...
        'SettlingTimeThreshold', 0.02);
    rise_time = info.RiseTime;
    settling_time = info.SettlingTime;
    overshoot = info.Overshoot;
catch
    rise_time = NaN;
    settling_time = NaN;
    overshoot = NaN;
end

tail_mask = t >= t(1) + 0.9*duration;
tail_start = t(1) + 0.9*duration;
tail_t = unique([tail_start; t(tail_mask)]);
x_tail = interp1(t, x, tail_t, 'linear');
i_tail = interp1(t, i, tail_t, 'linear');
x_ss = trapz(tail_t, x_tail)/(t(end)-tail_start);
i_ss = trapz(tail_t, i_tail)/(t(end)-tail_start);
steady_error = abs(x_ss - x_ref);

upper_sat_mask = i >= cfg.test.current_max - 1e-4;
lower_sat_mask = i <= cfg.test.current_min + 1e-4;
saturation_duration = trapz( ...
    t, double(upper_sat_mask | lower_sat_mask));

delta_i = i - i0;

RMSE = sqrt(trapz(t, error_common.^2)/duration);
MAE = trapz(t, abs(error_common))/duration;
IAE = trapz(t, abs(error_common));
ISE = trapz(t, error_common.^2);
ITAE = trapz(t, (t - t(1)).*abs(error_common));

finite_pass = all(isfinite(t)) && ...
    all(isfinite(x)) && all(isfinite(v)) && ...
    all(isfinite(i)) && ...
    all(isfinite(disturbance_force));

positive_gap_pass = min(x) > cfg.limits.position_floor;
position_envelope_pass = ...
    min(x) >= cfg.limits.position_min && ...
    max(x) <= cfg.limits.position_max;
current_limits_pass = ...
    min(i) >= cfg.limits.current_min - 1e-9 && ...
    max(i) <= cfg.limits.current_max + 1e-9;
tracking_pass = ...
    steady_error <= cfg.limits.steady_error_max;

time_tolerance = 1e-8;
run_completion_pass = ...
    abs(t(1)-cfg.test.start_time) <= time_tolerance && ...
    abs(t(end)-cfg.test.stop_time) <= time_tolerance;

common_gate_pass = run_completion_pass && finite_pass && ...
    positive_gap_pass && position_envelope_pass && ...
    current_limits_pass && tracking_pass;

row = empty_result_row();
row.Controller = string(controller);
row.ScenarioNumber = scenario.ScenarioNumber;
row.ScenarioID = string(scenario.ScenarioID);
row.Stage = string(scenario.Stage);
row.Severity = string(scenario.Severity);
row.MassScale = scenario.MassScale;
row.KScale = scenario.KScale;
row.MassActual_kg = scenario.MassActual_kg;
row.KActual = scenario.KActual;
row.RiseTime_s = rise_time;
row.SettlingTime_s = settling_time;
row.Overshoot_pct = overshoot;
row.SteadyPosition_mm = 1e3*x_ss;
row.SteadyError_mm = 1e3*steady_error;
row.MaxPosition_mm = 1e3*max(x);
row.MinPosition_mm = 1e3*min(x);
row.MaxVelocity_m_s = max(abs(v));
row.SteadyCurrent_A = i_ss;
row.MaxCurrent_A = max(i);
row.MinCurrent_A = min(i);
row.SaturationDuration_s = saturation_duration;
row.RMSDeltaCurrent_A = sqrt( ...
    trapz(t, delta_i.^2)/duration);
row.ControlEnergy_A2s = trapz(t, delta_i.^2);
row.AbsoluteEffort_As = trapz(t, abs(delta_i));
row.RMSE_mm = 1e3*RMSE;
row.MAE_mm = 1e3*MAE;
row.IAE_m_s = IAE;
row.ISE_m2_s = ISE;
row.ITAE_m_s2 = ITAE;
row.MaxDisturbanceForce_N = max(abs(disturbance_force));
row.RunCompletionPass = run_completion_pass;
row.FiniteSignalsPass = finite_pass;
row.PositiveGapPass = positive_gap_pass;
row.PositionEnvelopePass = position_envelope_pass;
row.CurrentLimitsPass = current_limits_pass;
row.TrackingPass = tracking_pass;
row.CommonGatePass = common_gate_pass;
reasons = strings(0,1);
if ~run_completion_pass, reasons(end+1) = "IncompleteTimeInterval"; end
if ~finite_pass, reasons(end+1) = "NonfiniteSignals"; end
if ~positive_gap_pass, reasons(end+1) = "GapBelowFloor"; end
if ~position_envelope_pass, reasons(end+1) = "PositionEnvelope"; end
if ~current_limits_pass, reasons(end+1) = "CurrentLimits"; end
if ~tracking_pass, reasons(end+1) = "SteadyTracking"; end
row.FailureReason = strjoin(reasons, ";");

end

function [time, data] = read_timeseries(signal)
assert(isa(signal, 'timeseries'), ...
    'All To Workspace blocks must use Save format = Timeseries.');
time = signal.Time(:);
data = squeeze(signal.Data);
data = data(:);
assert(~isempty(time) && all(isfinite(time)) && all(diff(time)>0), ...
    'Signal timestamps must be finite and strictly increasing.');
assert(numel(time) == numel(data), ...
    'Signal time and data lengths do not match.');
end

function output = safe_interpolate(time, data, query_time)
assert(time(1) <= query_time(1)+1e-10 && ...
    time(end) >= query_time(end)-1e-10, ...
    'Logged signal does not cover the position time interval.');
[time_unique, unique_indices] = unique(time, 'stable');
data_unique = data(unique_indices);
if numel(time_unique) == 1
    output = repmat(data_unique, size(query_time));
else
    output = interp1( ...
        time_unique, data_unique, query_time, ...
        'linear');
end
end
