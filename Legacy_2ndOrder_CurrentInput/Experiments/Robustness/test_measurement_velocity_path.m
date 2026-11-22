function tests = test_measurement_velocity_path
%TEST_MEASUREMENT_VELOCITY_PATH Isolated MATLAB unit tests; no plant simulation.
% From the project root:
%   addpath(fullfile(pwd,'Experiments','Robustness'));
%   results = runtests('test_measurement_velocity_path');
%   assertSuccess(results);
% Sensor-event scheduling and zero-order hold belong to later integration
% tests. These tests validate the helper, not Simulink wiring or stability.
tests = functiontests(localfunctions);
end

function testRepeatabilityAndGlobalRngIsolation(testCase)
settings = candidate_settings();
before = rng;
first = measurement_velocity_path('prepare', settings);
verifyEqual(testCase, rng, before);
second = measurement_velocity_path('prepare', settings);
verifyEqual(testCase, first, second);
settings.seed = settings.seed+1;
other = measurement_velocity_path('prepare', settings);
verifyNotEqual(testCase, first.standard_noise, other.standard_noise);
verifyEqual(testCase, rng, before);
end

function testNoiseScalingAndZeroNoise(testCase)
settings = candidate_settings();
first = measurement_velocity_path('prepare', settings);
settings.noise_std_m = 2*settings.noise_std_m;
second = measurement_velocity_path('prepare', settings);
verifyEqual(testCase, second.standard_noise, first.standard_noise);
verifyEqual(testCase, second.noise_samples_m, 2*first.noise_samples_m);
settings.noise_std_m = 0;
zero = measurement_velocity_path('prepare', settings);
verifyEqual(testCase, zero.noise_samples_m, zeros(21,1));
end

function testSampleSchedule(testCase)
settings = candidate_settings();
path = measurement_velocity_path('prepare', settings);
verifyEqual(testCase, path.sample_times_s, (0:20).'*1e-3);
settings.start_time_s = 0.5;
settings.stop_time_s = 0.5025;
path = measurement_velocity_path('prepare', settings);
verifyEqual(testCase, path.sample_times_s, [0.5;0.501;0.502], ...
    'AbsTol', 1e-15);
verifyLessThan(testCase, path.sample_times_s(end), settings.stop_time_s);
settings.stop_time_s = 0.5005;
path = measurement_velocity_path('prepare', settings);
verifyEqual(testCase, path.sample_times_s, 0.5);
end

function testSampleUsesOnlySelectedNoiseWithoutClipping(testCase)
path = measurement_velocity_path('prepare', candidate_settings());
path.noise_samples_m(2) = -0.02;
sample = measurement_velocity_path('sample', 0.008, 2, path);
verifyEqual(testCase, sample.x_meas_m, -0.012, 'AbsTol', 1e-16);
verifyEqual(testCase, sample.noise_m, -0.02);
verifyEqual(testCase, sample.time_s, 0.001);
verifyEqual(testCase, sample.sample_index, 2);
% Altering future samples must not affect the current sample.
path.noise_samples_m(3:end) = 1e6;
again = measurement_velocity_path('sample', 0.008, 2, path);
verifyEqual(testCase, again, sample);
end

function testInitializationUsesFirstNoisyMeasurement(testCase)
path = measurement_velocity_path('prepare', candidate_settings());
path.noise_samples_m(1) = 5e-6;
first = measurement_velocity_path('sample', 0.009, 1, path);
initial = measurement_velocity_path('initialize', first.x_meas_m);
verifyEqual(testCase, initial.q_initial_m, first.x_meas_m);
verifyEqual(testCase, initial.v_initial_mps, 0);
estimate = measurement_velocity_path('evaluate', first.x_meas_m, ...
    initial.q_initial_m, path.settings.estimator_tau_s);
verifyEqual(testCase, estimate.v_hat_mps, 0);
verifyEqual(testCase, estimate.q_dot_mps, 0);
end

function testEvaluateHasNoHiddenState(testCase)
before = rng;
first = measurement_velocity_path('evaluate', 0.009, 0.008, 0.01);
measurement_velocity_path('evaluate', -0.01, 0.02, 0.005);
again = measurement_velocity_path('evaluate', 0.009, 0.008, 0.01);
verifyEqual(testCase, again, first);
verifyEqual(testCase, rng, before);
verifyEqual(testCase, first.v_hat_mps, 0.1, 'AbsTol', 1e-14);
verifyEqual(testCase, first.q_dot_mps, first.v_hat_mps);
end

function testConstantInputAnalyticResponse(testCase)
x = 0.009; q0 = 0.008; tau = 0.01;
[t,q] = ode45(@(t,z) estimator_rate(x,z,tau), ...
    linspace(0,0.05,51), q0, solver_options());
expected = x+(q0-x)*exp(-t/tau);
verifyEqual(testCase, q, expected, 'AbsTol', 1e-10);
end

function testContinuousRampAnalyticResponse(testCase)
% This isolates the continuous estimator; the sensor ramp is tested below.
x0 = 0.009; slope = 0.02; tau = 0.01;
[t,q] = ode45(@(t,z) estimator_rate(x0+slope*t,z,tau), ...
    linspace(0,0.1,101), x0, solver_options());
velocity = (x0+slope*t-q)/tau;
expected = slope*(1-exp(-t/tau));
verifyEqual(testCase, velocity, expected, 'AbsTol', 1e-7);
end

function testHeldRampAnalyticResponseAndSampleJumps(testCase)
settings = candidate_settings(); settings.noise_std_m = 0;
path = measurement_velocity_path('prepare', settings);
x0 = 0.009; slope = 0.02; tau = settings.estimator_tau_s;
q = x0;
for k = 1:numel(path.sample_times_s)-1
    sample = measurement_velocity_path('sample', ...
        x0+slope*path.sample_times_s(k), k, path);
    dt = path.sample_times_s(k+1)-path.sample_times_s(k);
    expected = sample.x_meas_m+(q-sample.x_meas_m)*exp(-dt/tau);
    [~,states] = ode45(@(t,z) estimator_rate(sample.x_meas_m,z,tau), ...
        [0,dt], q, solver_options());
    q = states(end);
    verifyEqual(testCase, q, expected, 'AbsTol', 1e-10);
    left = measurement_velocity_path('evaluate', sample.x_meas_m,q,tau);
    next = measurement_velocity_path('sample', ...
        x0+slope*path.sample_times_s(k+1), k+1, path);
    right = measurement_velocity_path('evaluate', next.x_meas_m,q,tau);
    % q is continuous; the derivative jumps at the sensor event.
    verifyEqual(testCase, right.v_hat_mps-left.v_hat_mps, ...
        slope*dt/tau, 'AbsTol', 1e-14);
end
end

function testInvalidConfiguration(testCase)
settings = candidate_settings();
verifyError(testCase, @() measurement_velocity_path('prepare', ...
    rmfield(settings,'seed')), 'MeasurementPath:MissingSetting');
settings.stop_time_s = settings.start_time_s;
verifyError(testCase, @() measurement_velocity_path('prepare',settings), ...
    'MeasurementPath:InvalidInterval');
fields = {'sensor_period_s','estimator_tau_s','noise_std_m','seed'};
values = {0, -0.01, -1e-6, 1.5};
for k = 1:numel(fields)
    settings = candidate_settings(); settings.(fields{k}) = values{k};
    verify_rejected(testCase, @() measurement_velocity_path('prepare',settings));
end
end

function testInvalidSamplesAndEstimatorInputs(testCase)
path = measurement_velocity_path('prepare',candidate_settings());
for index = [0,1.5,22]
    verify_rejected(testCase, ...
        @() measurement_velocity_path('sample',0.008,index,path));
end
bad = path; bad.noise_samples_m = bad.noise_samples_m(1:end-1);
verifyError(testCase, @() measurement_velocity_path('sample',0.008,1,bad), ...
    'MeasurementPath:InvalidPath');
verify_rejected(testCase, @() measurement_velocity_path('initialize',NaN));
verify_rejected(testCase, @() measurement_velocity_path('evaluate',Inf,0,0.01));
verify_rejected(testCase, @() measurement_velocity_path('evaluate',0.008,0,0));
verifyError(testCase, @() measurement_velocity_path('unknown'), ...
    'MeasurementPath:UnknownAction');
verifyError(testCase, @() measurement_velocity_path('evaluate',0.008), ...
    'MeasurementPath:ArgumentCount');
end

function settings = candidate_settings()
settings = struct('sensor_period_s',1e-3,'estimator_tau_s',1e-2, ...
    'noise_std_m',5e-6,'seed',1,'start_time_s',0,'stop_time_s',0.02);
end

function options = solver_options()
options = odeset('RelTol',1e-10,'AbsTol',1e-12);
end

function rate = estimator_rate(x,q,tau)
estimate = measurement_velocity_path('evaluate',x,q,tau);
rate = estimate.q_dot_mps;
end

function verify_rejected(testCase, call)
% Catch only the call's exception, so the test cannot catch its own failure.
rejected = false;
try
    call();
catch
    rejected = true;
end
verifyTrue(testCase, rejected, 'Invalid input must be rejected.');
end
