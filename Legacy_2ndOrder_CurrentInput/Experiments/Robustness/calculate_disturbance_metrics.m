function row = calculate_disturbance_metrics(row, out, scenario, cfg)
%CALCULATE_DISTURBANCE_METRICS True-state rejection and recovery metrics.
signal = out.get('x_out');
t = signal.Time(:); x = reshape(signal.Data,[],1);
e = x-cfg.test.x_reference;
force_signal = out.get('disturbance_force_out');
ft = force_signal.Time(:); force = reshape(force_signal.Data,[],1);
amplitude = scenario.DisturbanceAmplitude_N;
expected = zeros(size(ft));
active = ft>=scenario.DisturbanceStart_s;
if scenario.DisturbanceMode ~= cfg.disturbance.step
    active = active & ft<=scenario.DisturbanceEnd_s;
end
expected(active) = amplitude;
if scenario.DisturbanceMode == cfg.disturbance.sine
    expected(active) = amplitude*sin(2*pi*scenario.DisturbanceFrequency_Hz* ...
        (ft(active)-scenario.DisturbanceStart_s));
end
% Ignore left/right logging conventions exactly at discontinuities.
away = abs(ft-scenario.DisturbanceStart_s)>1e-8;
if scenario.DisturbanceMode ~= cfg.disturbance.step
    away = away & abs(ft-scenario.DisturbanceEnd_s)>1e-8;
end
row.ForceProfilePass = all(isfinite(force)) && ...
    all(abs(force(away)-expected(away))<=1e-8) && ...
    max(abs(force))>=0.999*abs(amplitude);
onset = scenario.DisturbanceStart_s;
post_t = unique([onset; t(t>=onset)]);
post_e = interp1(t,e,post_t,'linear');
row.PostDisturbancePeakError_mm = 1e3*max(abs(post_e));
row.PostDisturbanceRMSE_mm = 1e3*sqrt( ...
    trapz(post_t,post_e.^2)/(post_t(end)-onset));
row.PostDisturbanceIAE_m_s = trapz(post_t,abs(post_e));
tail_start = cfg.test.stop_time-cfg.disturbance_test.tail_duration_s;
tail_t = unique([tail_start; t(t>=tail_start)]);
tail_e = interp1(t,e,tail_t,'linear');
row.TailRMSError_mm = 1e3*sqrt( ...
    trapz(tail_t,tail_e.^2)/(tail_t(end)-tail_start));
row.TailMaxError_mm = 1e3*max(abs(tail_e));
row.TailTrackingPass = row.TailMaxError_mm <= ...
    1e3*cfg.limits.steady_error_max;
pre_start = onset-cfg.disturbance_test.hold_duration_s;
pre_t = unique([pre_start; t(t>=pre_start & t<=onset); onset]);
pre_e = interp1(t,e,pre_t,'linear');
row.PreDisturbanceTrackingPass = all(abs(pre_e)<=cfg.limits.steady_error_max);
anchor = onset;
if scenario.DisturbanceMode ~= cfg.disturbance.step
    anchor = scenario.DisturbanceEnd_s;
end
recovery_t = unique([anchor; t(t>=anchor)]);
recovery_e = interp1(t,e,recovery_t,'linear');
last_bad = find(abs(recovery_e)>cfg.limits.steady_error_max,1,'last');
if isempty(last_bad)
    recovery_start = anchor;
elseif last_bad < numel(recovery_t)
    recovery_start = recovery_t(last_bad+1);
else
    recovery_start = NaN;
end
row.RecoveryTime_s = recovery_start-anchor;
row.RecoveryPass = isfinite(recovery_start) && ...
    recovery_t(end)-recovery_start >= cfg.disturbance_test.hold_duration_s;
row.CommonGatePass = row.CommonGatePass && row.ForceProfilePass && row.TailTrackingPass && ...
    row.RecoveryPass && row.PreDisturbanceTrackingPass;
if ~row.ForceProfilePass
    row.FailureReason = append_reason(row.FailureReason,"ForceProfileMismatch");
end
if ~row.TailTrackingPass
    row.FailureReason = append_reason(row.FailureReason,"TailTracking");
end
if ~row.RecoveryPass
    row.FailureReason = append_reason(row.FailureReason,"NoSustainedRecovery");
end
if ~row.PreDisturbanceTrackingPass
    row.FailureReason = append_reason(row.FailureReason,"PreDisturbanceTracking");
end
end

function value = append_reason(value, reason)
if strlength(value)==0, value=reason; else, value=value+";"+reason; end
end
