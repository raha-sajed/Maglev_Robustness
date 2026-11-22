function out = measurement_velocity_path(action, varargin)
%MEASUREMENT_VELOCITY_PATH Pure helpers for a sampled position sensor.
% No controller gains, plant parameters or true velocity are used.
%
% path = measurement_velocity_path('prepare', settings)
%   Required settings fields (SI units): sensor_period_s, estimator_tau_s,
%   noise_std_m, seed, start_time_s and stop_time_s.
%   Precomputes Gaussian noise with a private mt19937ar stream. Store path
%   with the experiment and reuse it unchanged for all controllers.
%
% sample = measurement_velocity_path('sample', x_true, index, path)
%   Call ONLY at path.sample_times_s(index), using position at that event.
%   Hold sample.x_meas_m externally until the next sensor event. The index
%   must be an integer; this function never rounds time or interpolates.
%
% initial = measurement_velocity_path('initialize', first_x_meas)
%   Sets q_initial_m to the first noisy measurement and v_initial_mps to 0.
%
% estimate = measurement_velocity_path('evaluate', x_meas, q, tau)
%   Returns q_dot_mps and v_hat_mps for a CONTINUOUS filtered differentiator.
%   An external Integrator evolves q from q_initial_m; x_meas is held by
%   the external sensor. This call is pure and safe for repeated solver
%   evaluations, including rejected steps. It does not advance any state.
%
% Example preparation (candidate settings, not validated tuning):
%   settings = struct('sensor_period_s', 1e-3, 'estimator_tau_s', 1e-2, ...
%       'noise_std_m', 5e-6, 'seed', 1, ...
%       'start_time_s', 0, 'stop_time_s', 2);
%   path = measurement_velocity_path('prepare', settings);
%   first = measurement_velocity_path('sample', 9e-3, 1, path);
%   initial = measurement_velocity_path('initialize', first.x_meas_m);
%   estimate = measurement_velocity_path('evaluate', first.x_meas_m, ...
%       initial.q_initial_m, path.settings.estimator_tau_s);
%
% Integration contract:
%   Schedule sensor events explicitly; MaxStep alone is insufficient.
%   Keep true-state logs separate from measured feedback. No clipping,
%   random draws, persistent state or hidden initialization occurs during
%   sample/evaluate calls. This helper does not generate control current.
%   MATLAB orchestration helper; Simulink code-generation integration has
%   not been validated. See MEASUREMENT_PATH_DESIGN.md.

narginchk(1, 4);
validateattributes(action, {'char', 'string'}, {'nonempty'}, mfilename);
action = string(action);
if ~isscalar(action)
    error('MeasurementPath:InvalidAction', 'Action must be scalar text.');
end

switch lower(action)
    case "prepare"
        require_count(varargin, 1);
        settings = varargin{1};
        validateattributes(settings, {'struct'}, {'scalar'}, mfilename);
        required = {'sensor_period_s', 'estimator_tau_s', 'noise_std_m', ...
            'seed', 'start_time_s', 'stop_time_s'};
        for k = 1:numel(required)
            if ~isfield(settings, required{k})
                error('MeasurementPath:MissingSetting', ...
                    'Missing setting: %s.', required{k});
            end
        end
        positive_scalar(settings.sensor_period_s, 'sensor_period_s');
        positive_scalar(settings.estimator_tau_s, 'estimator_tau_s');
        validateattributes(settings.noise_std_m, {'double'}, ...
            {'real', 'finite', 'scalar', 'nonnegative'}, mfilename);
        validateattributes(settings.seed, {'double'}, ...
            {'real', 'finite', 'scalar', 'integer', '>=', 0, ...
            '<=', 2^32-1}, mfilename);
        finite_scalar(settings.start_time_s, 'start_time_s');
        finite_scalar(settings.stop_time_s, 'stop_time_s');
        if settings.stop_time_s <= settings.start_time_s
            error('MeasurementPath:InvalidInterval', ...
                'stop_time_s must be greater than start_time_s.');
        end

        % Samples at the endpoint are included only when on the grid.
        ratio = (settings.stop_time_s-settings.start_time_s) / ...
            settings.sensor_period_s;
        if ~isfinite(ratio) || ratio > 1e7
            error('MeasurementPath:TooManySamples', ...
                'Requested sensor schedule exceeds 10000001 samples.');
        end
        nearest = round(ratio);
        if abs(ratio-nearest) <= 8*eps(max(1, abs(ratio)))
            last_index = nearest;
        else
            last_index = floor(ratio);
        end
        times = settings.start_time_s + ...
            (0:last_index).'*settings.sensor_period_s;
        if last_index == nearest && ...
                abs(ratio-nearest) <= 8*eps(max(1, abs(ratio)))
            times(end) = settings.stop_time_s;
        end
        if any(diff(times) <= 0)
            error('MeasurementPath:UnresolvableSampleTimes', ...
                'Sensor sample times must be strictly increasing.');
        end

        stream = RandStream('mt19937ar', 'Seed', settings.seed);
        standard_noise = randn(stream, numel(times), 1);
        out = struct('version', 'measurement-path-v1', ...
            'settings', settings, 'generator', 'mt19937ar', ...
            'matlab_release', version('-release'), ...
            'sample_times_s', times, ...
            'standard_noise', standard_noise, ...
            'noise_samples_m', settings.noise_std_m*standard_noise);

    case "sample"
        require_count(varargin, 3);
        x_true = varargin{1};
        index = varargin{2};
        path = varargin{3};
        finite_scalar(x_true, 'x_true');
        validateattributes(path, {'struct'}, {'scalar'}, mfilename);
        if ~all(isfield(path, {'sample_times_s', 'noise_samples_m'}))
            error('MeasurementPath:InvalidPath', ...
                'Path must contain sample_times_s and noise_samples_m.');
        end
        validateattributes(index, {'double'}, ...
            {'real', 'finite', 'scalar', 'integer', '>=', 1, ...
            '<=', numel(path.sample_times_s)}, mfilename);
        if numel(path.noise_samples_m) ~= numel(path.sample_times_s)
            error('MeasurementPath:InvalidPath', ...
                'Noise and sensor schedule lengths must agree.');
        end
        noise = path.noise_samples_m(index);
        time = path.sample_times_s(index);
        finite_scalar(noise, 'noise_sample');
        finite_scalar(time, 'sample_time');
        measured = x_true + noise;
        finite_scalar(measured, 'x_meas');
        out = struct('sample_index', index, 'time_s', time, ...
            'noise_m', noise, 'x_meas_m', measured);

    case "initialize"
        require_count(varargin, 1);
        first_x_meas = varargin{1};
        finite_scalar(first_x_meas, 'first_x_meas');
        out = struct('q_initial_m', first_x_meas, 'v_initial_mps', 0);

    case "evaluate"
        require_count(varargin, 3);
        x_meas = varargin{1};
        q = varargin{2};
        tau = varargin{3};
        finite_scalar(x_meas, 'x_meas');
        finite_scalar(q, 'q');
        positive_scalar(tau, 'tau');
        velocity = (x_meas-q)/tau;
        finite_scalar(velocity, 'v_hat');
        out = struct('q_dot_mps', velocity, 'v_hat_mps', velocity);

    otherwise
        error('MeasurementPath:UnknownAction', ...
            'Unknown action: %s.', action);
end
end

function require_count(args, expected)
if numel(args) ~= expected
    error('MeasurementPath:ArgumentCount', ...
        'This action requires %d arguments after action.', expected);
end
end

function finite_scalar(value, name)
validateattributes(value, {'double'}, ...
    {'real', 'finite', 'scalar'}, mfilename, name);
end

function positive_scalar(value, name)
validateattributes(value, {'double'}, ...
    {'real', 'finite', 'scalar', 'positive'}, mfilename, name);
end
