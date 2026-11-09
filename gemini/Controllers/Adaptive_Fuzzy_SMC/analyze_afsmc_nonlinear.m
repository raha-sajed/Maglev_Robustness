%% analyze_afsmc_nonlinear.m
% Analyze AFSMC_simulink_nonlinear.slx and compare it with the independent
% ode45 validation from design_afsmc.m.
%
% Run first:
%   setup_afsmc_simulation
%   out = sim('AFSMC_simulink_nonlinear');
%   analyze_afsmc_nonlinear

clc;

%% 1. Check SimulationOutput
if ~exist('out', 'var') || ~isa(out, 'Simulink.SimulationOutput')
    error(['SimulationOutput variable "out" was not found. Run the ', ...
           'AFSMC Simulink model with ReturnWorkspaceOutputs enabled.']);
end

required = { ...
    'x_out', 'v_out', 'i_cmd_out', 'i_out', ...
    's_out', 'e_out', 'delta_hat_out', 'theta_hat_out', ...
    'radicand_out', 'projection_out'};

available = out.who;
for n = 1:numel(required)
    if ~any(strcmp(available, required{n}))
        error('Required signal "%s" is missing from SimulationOutput.', ...
              required{n});
    end
end

%% 2. Load timeseries
x_ts = out.get('x_out');
v_ts = out.get('v_out');
i_cmd_ts = out.get('i_cmd_out');
i_ts = out.get('i_out');
s_ts = out.get('s_out');
e_ts = out.get('e_out');
delta_ts = out.get('delta_hat_out');
theta_ts = out.get('theta_hat_out');
radicand_ts = out.get('radicand_out');
projection_ts = out.get('projection_out');

scalar_series = { ...
    x_ts, v_ts, i_cmd_ts, i_ts, s_ts, e_ts, ...
    delta_ts, radicand_ts, projection_ts};

for n = 1:numel(scalar_series)
    if ~isa(scalar_series{n}, 'timeseries')
        error('All logged signals must use Timeseries save format.');
    end
end

if ~isa(theta_ts, 'timeseries')
    error('theta_hat_out must use Timeseries save format.');
end

%% 3. Interpolate signals onto position time vector
t = x_ts.Time(:);
x = x_ts.Data(:);
v = interpolate_scalar(v_ts, t);
i_cmd = interpolate_scalar(i_cmd_ts, t);
i = interpolate_scalar(i_ts, t);
s = interpolate_scalar(s_ts, t);
e = interpolate_scalar(e_ts, t);
delta_hat = interpolate_scalar(delta_ts, t);
radicand = interpolate_scalar(radicand_ts, t);
projection_signal = interpolate_scalar(projection_ts, t);
theta_hat = interpolate_vector(theta_ts, t, 9);

T = t(end)-t(1);
if T <= 0
    error('Simulation duration must be positive.');
end

%% 4. Parameters
if ~exist('p', 'var') || ~exist('af', 'var')
    if isfile('afsmc_initial_design.mat')
        load('afsmc_initial_design.mat', 'p', 'af');
    else
        error('AFSMC parameters were not found. Run setup_afsmc_simulation.');
    end
end

x_ref = p.x_ref;
x_initial = x(1);

%% 5. Signal-consistency checks
expected_e = x-x_ref;
expected_s = v+af.lambda*expected_e;
expected_i = min(max(i_cmd, p.current_min), p.current_max);

expected_delta = zeros(size(t));
for n = 1:numel(t)
    xi = afsmc_fuzzy_basis(e(n), s(n), af);
    expected_delta(n) = theta_hat(n,:)*xi;
end

error_consistency = max(abs(e-expected_e));
surface_consistency = max(abs(s-expected_s));
current_consistency = max(abs(i-expected_i));
delta_consistency = max(abs(delta_hat-expected_delta));

%% 6. Time-domain metrics
info = stepinfo(x, t, x_ref, x_initial, ...
                'SettlingTimeThreshold', 0.02);

steady_mask = t >= t(1)+0.90*T;
x_ss = mean(x(steady_mask));
e_ss_abs = mean(abs(e(steady_mask)));
i_ss = mean(i(steady_mask));
s_ss_abs = mean(abs(s(steady_mask)));

x_max = max(x);
x_min = min(x);
i_max = max(i);
i_min = min(i);

outside_boundary = find(abs(s) > af.phi);
if isempty(outside_boundary)
    reaching_time = 0;
elseif outside_boundary(end) == numel(t)
    reaching_time = NaN;
else
    reaching_time = t(outside_boundary(end)+1)-t(1);
end

upper_sat = i >= p.current_max-1e-4;
lower_sat = i <= p.current_min+1e-4;
saturation_duration = trapz(t, double(upper_sat | lower_sat));
radicand_clip_duration = trapz(t, double(radicand < 0));
projection_duration = trapz(t, double(projection_signal > 0.5));

rms_current = sqrt(trapz(t, i.^2)/T);
rms_delta_i = sqrt(trapz(t, (i-p.i0).^2)/T);
control_energy = trapz(t, (i-p.i0).^2);
absolute_effort = trapz(t, abs(i-p.i0));
current_total_variation = sum(abs(diff(i)));

RMSE = sqrt(trapz(t, e.^2)/T);
MAE = trapz(t, abs(e))/T;
IAE = trapz(t, abs(e));
ISE = trapz(t, e.^2);
ITAE = trapz(t, t.*abs(e));

theta_min_measured = min(theta_hat(:));
theta_max_measured = max(theta_hat(:));
theta_final_norm = norm(theta_hat(end,:));

%% 7. Compare against independent ode45 result
independent_file = 'afsmc_initial_design.mat';
if ~isfile(independent_file)
    error('Independent validation file "%s" was not found.', ...
          independent_file);
end

independent = load(independent_file, ...
    't', 'x', 'i', 'theta_hat', 'afsmc_final');

x_independent = interp1( ...
    independent.t(:), independent.x(:), t, 'linear', 'extrap');
i_independent = interp1( ...
    independent.t(:), independent.i(:), t, 'linear', 'extrap');

theta_independent = zeros(numel(t),9);
for j = 1:9
    theta_independent(:,j) = interp1( ...
        independent.t(:), independent.theta_hat(:,j), ...
        t, 'linear', 'extrap');
end

max_position_difference = max(abs(x-x_independent));
max_current_difference = max(abs(i-i_independent));
theta_difference = abs(theta_hat-theta_independent);
max_theta_difference = max(theta_difference(:));

%% 8. Validation checks
finite_check = all(isfinite( ...
    [t; x; v; i_cmd; i; s; e; delta_hat; radicand])) && ...
    all(isfinite(theta_hat(:)));
positive_gap_check = all(x > 0);
tracking_check = e_ss_abs <= 1e-6;
sliding_check = abs(s(end)) <= af.phi;
current_limit_check = ...
    all(i >= p.current_min-1e-10) && ...
    all(i <= p.current_max+1e-10);
raw_current_check = ...
    all(i_cmd >= p.current_min-1e-10) && ...
    all(i_cmd <= p.current_max+1e-10);
radicand_check = min(radicand) >= -1e-10;
parameter_bound_check = ...
    theta_min_measured >= af.theta_min-1e-3 && ...
    theta_max_measured <= af.theta_max+1e-3;
connection_check = ...
    error_consistency <= 1e-10 && ...
    surface_consistency <= 1e-10 && ...
    current_consistency <= 1e-10 && ...
    delta_consistency <= 1e-8;
independent_agreement_check = ...
    max_position_difference <= 1e-6 && ...
    max_current_difference <= 1e-4 && ...
    max_theta_difference <= 1e-2;

overall_pass = ...
    finite_check && positive_gap_check && tracking_check && ...
    sliding_check && current_limit_check && raw_current_check && ...
    radicand_check && parameter_bound_check && ...
    connection_check && independent_agreement_check;

%% 9. Display
fprintf('\n=================================================\n');
fprintf('AFSMC PERFORMANCE - NONLINEAR SIMULINK MODEL\n');
fprintf('=================================================\n');
fprintf('Initial position:       %.9f mm\n', 1000*x_initial);
fprintf('Reference position:     %.9f mm\n', 1000*x_ref);
fprintf('Simulation duration:    %.9f s\n', T);
fprintf('lambda / k_s / phi:     %.6g / %.6g / %.6g\n', ...
        af.lambda, af.k_s, af.phi);
fprintf('Gamma / fuzzy rules:    %.6g / %d\n', ...
        af.gamma, af.n_rules);

fprintf('\nTime-domain metrics:\n');
fprintf('Rise time:              %.9g s\n', info.RiseTime);
fprintf('Settling time:          %.9g s\n', info.SettlingTime);
fprintf('Overshoot:              %.9g %%\n', info.Overshoot);
fprintf('Steady-state position:  %.9f mm\n', 1000*x_ss);
fprintf('Absolute steady error:  %.9e mm\n', 1000*e_ss_abs);
fprintf('Maximum position:       %.9f mm\n', 1000*x_max);
fprintf('Minimum position:       %.9f mm\n', 1000*x_min);

fprintf('\nSliding and adaptation:\n');
fprintf('Final |s|:              %.9e m/s\n', abs(s(end)));
fprintf('Steady mean |s|:        %.9e m/s\n', s_ss_abs);
fprintf('Reaching time:          %.9g s\n', reaching_time);
fprintf('Estimated Delta range:  [%.9f, %.9f] m/s^2\n', ...
        min(delta_hat), max(delta_hat));
fprintf('Theta measured range:   [%.9f, %.9f] m/s^2\n', ...
        theta_min_measured, theta_max_measured);
fprintf('Final theta norm:       %.9f\n', theta_final_norm);
fprintf('Projection duration:    %.9g s\n', projection_duration);

fprintf('\nCurrent and feasibility:\n');
fprintf('Raw-current range:      [%.9f, %.9f] A\n', ...
        min(i_cmd), max(i_cmd));
fprintf('Applied-current range:  [%.9f, %.9f] A\n', ...
        i_min, i_max);
fprintf('Steady-state current:   %.9f A\n', i_ss);
fprintf('Saturation duration:    %.9g s\n', saturation_duration);
fprintf('Minimum radicand:       %.9e A^2\n', min(radicand));
fprintf('Radicand-clip duration: %.9g s\n', radicand_clip_duration);

fprintf('\nControl effort:\n');
fprintf('RMS physical current:   %.9g A\n', rms_current);
fprintf('RMS delta-current:      %.9g A\n', rms_delta_i);
fprintf('Control energy:         %.9e A^2*s\n', control_energy);
fprintf('Absolute effort:        %.9e A*s\n', absolute_effort);
fprintf('Current total variation %.9e A\n', current_total_variation);

fprintf('\nError indices:\n');
fprintf('RMSE:                   %.9e mm\n', 1000*RMSE);
fprintf('MAE:                    %.9e mm\n', 1000*MAE);
fprintf('IAE:                    %.9e m*s\n', IAE);
fprintf('ISE:                    %.9e m^2*s\n', ISE);
fprintf('ITAE:                   %.9e m*s^2\n', ITAE);

fprintf('\nSignal consistency:\n');
fprintf('max|e-(x-x_ref)|:       %.9e\n', error_consistency);
fprintf('max|s-(v+lambda*e)|:    %.9e\n', surface_consistency);
fprintf('max|i-sat(i_cmd)|:      %.9e\n', current_consistency);
fprintf('max|DeltaHat-theta*xi|: %.9e\n', delta_consistency);

fprintf('\nIndependent/Simulink differences:\n');
fprintf('Maximum position diff:  %.9e m\n', max_position_difference);
fprintf('Maximum current diff:   %.9e A\n', max_current_difference);
fprintf('Maximum theta diff:     %.9e\n', max_theta_difference);

fprintf('\nValidation checks:\n');
fprintf('Finite signals:         %s\n', pass_fail(finite_check));
fprintf('Positive gap:           %s\n', pass_fail(positive_gap_check));
fprintf('Tracking:               %s\n', pass_fail(tracking_check));
fprintf('Sliding condition:      %s\n', pass_fail(sliding_check));
fprintf('Applied current limits: %s\n', pass_fail(current_limit_check));
fprintf('Raw current limits:     %s\n', pass_fail(raw_current_check));
fprintf('Radicand feasibility:   %s\n', pass_fail(radicand_check));
fprintf('Parameter bounds:       %s\n', pass_fail(parameter_bound_check));
fprintf('Signal connections:     %s\n', pass_fail(connection_check));
fprintf('ODE/Simulink agreement: %s\n', ...
        pass_fail(independent_agreement_check));
fprintf('Overall Simulink Gate:  %s\n', pass_fail(overall_pass));

%% 10. Save provisional Simulink result
afsmc_simulink_metrics = struct();
afsmc_simulink_metrics.rise_time = info.RiseTime;
afsmc_simulink_metrics.settling_time = info.SettlingTime;
afsmc_simulink_metrics.overshoot = info.Overshoot;
afsmc_simulink_metrics.e_ss_abs = e_ss_abs;
afsmc_simulink_metrics.RMSE = RMSE;
afsmc_simulink_metrics.MAE = MAE;
afsmc_simulink_metrics.IAE = IAE;
afsmc_simulink_metrics.ISE = ISE;
afsmc_simulink_metrics.ITAE = ITAE;
afsmc_simulink_metrics.i_max = i_max;
afsmc_simulink_metrics.i_min = i_min;
afsmc_simulink_metrics.saturation_duration = saturation_duration;
afsmc_simulink_metrics.control_energy = control_energy;
afsmc_simulink_metrics.current_total_variation = ...
    current_total_variation;
afsmc_simulink_metrics.max_position_difference = ...
    max_position_difference;
afsmc_simulink_metrics.max_current_difference = ...
    max_current_difference;
afsmc_simulink_metrics.max_theta_difference = ...
    max_theta_difference;
afsmc_simulink_metrics.overall_gate_pass = overall_pass;

save('afsmc_nominal_simulink_results.mat', ...
     'afsmc_simulink_metrics', ...
     't', 'x', 'v', 'e', 's', 'i_cmd', 'i', ...
     'delta_hat', 'theta_hat', 'radicand', ...
     'projection_signal');

fprintf('\nProvisional AFSMC Simulink result saved to:\n');
fprintf('%s\n', fullfile(pwd, ...
        'afsmc_nominal_simulink_results.mat'));

%% Local helper functions
function y = interpolate_scalar(ts, t)
    y = interp1(ts.Time(:), ts.Data(:), ...
                t, 'linear', 'extrap');
end

function Y = interpolate_vector(ts, t, expected_width)
    source_t = ts.Time(:);
    raw = squeeze(ts.Data);

    if isvector(raw)
        if expected_width ~= 1
            error('Vector signal has an unexpected scalar data layout.');
        end
        raw = raw(:);
    elseif size(raw,1) ~= numel(source_t) && ...
           size(raw,2) == numel(source_t)
        raw = raw.';
    end

    if size(raw,1) ~= numel(source_t) || ...
       size(raw,2) ~= expected_width
        error('theta_hat_out must contain an N-by-%d data array.', ...
              expected_width);
    end

    Y = zeros(numel(t), expected_width);
    for column = 1:expected_width
        Y(:,column) = interp1( ...
            source_t, raw(:,column), ...
            t, 'linear', 'extrap');
    end
end

function text = pass_fail(condition)
    if condition
        text = 'PASS';
    else
        text = 'FAIL';
    end
end
