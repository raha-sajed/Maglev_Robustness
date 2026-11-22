function tests = test_continuous_velocity_estimator
%TEST_CONTINUOUS_VELOCITY_ESTIMATOR Isolated tests; no Simulink or plant runs.
% From the project root:
%   addpath(fullfile(pwd,'Experiments','Robustness'));
%   results = runtests('test_continuous_velocity_estimator');
%   assertSuccess(results);
% Analytic checks use small vectors and declared absolute tolerances.
% Passing validates the helper, not closed-loop stability or noise robustness.
tests = functiontests(localfunctions);
end

function testInitializationUsesMeasuredPosition(testCase)
measured = 0.009+5e-6;
initial = continuous_velocity_estimator('initialize',measured);
verifyEqual(testCase,initial.state_initial,[measured;0]);
estimate = continuous_velocity_estimator('evaluate',measured, ...
    initial.state_initial,200);
verifyEqual(testCase,estimate.state_derivative,[0;0]);
verifyEqual(testCase,estimate.v_hat_mps,0);
end

function testNoDirectVelocityFeedthrough(testCase)
state = [0.008;0.012];
left = continuous_velocity_estimator('evaluate',0.008,state,200);
right = continuous_velocity_estimator('evaluate',0.009,state,200);
verifyEqual(testCase,left.v_hat_mps,right.v_hat_mps);
verifyEqual(testCase,left.p_hat_m,right.p_hat_m);
verifyNotEqual(testCase,left.state_derivative,right.state_derivative);
end

function testNoHiddenStateOrGlobalRandomEffect(testCase)
before = rng;
first = continuous_velocity_estimator('evaluate',0.009,[0.008;0.01],200);
continuous_velocity_estimator('evaluate',0.007,[0.01;-0.02],100);
again = continuous_velocity_estimator('evaluate',0.009,[0.008;0.01],200);
verifyEqual(testCase,again,first);
verifyEqual(testCase,rng,before);
end

function testConstantInputEquilibrium(testCase)
[t,state] = ode45(@(t,z) derivative(0.009,z,200), ...
    linspace(0,0.05,101),[0.009;0],solver_options());
verifyEqual(testCase,state(:,1),0.009*ones(size(t)),'AbsTol',1e-12);
verifyEqual(testCase,state(:,2),zeros(size(t)),'AbsTol',1e-12);
end

function testContinuousRampAnalyticVelocity(testCase)
x0 = 0.009; slope = 0.02;
for omega = [100,200,400]
    [t,state] = ode45(@(t,z) derivative(x0+slope*t,z,omega), ...
        linspace(0,0.08,161),[x0;0],solver_options());
    expected = slope*(1-(1+omega*t).*exp(-omega*t));
    verifyEqual(testCase,state(:,2),expected,'AbsTol',1e-7);
end
end

function testPositiveAndNegativeStepAnalyticVelocity(testCase)
x0 = 0.009; omega = 200;
for amplitude = [1e-4,-1e-4]
    [t,state] = ode45(@(t,z) derivative(x0+amplitude,z,omega), ...
        linspace(0,0.05,101),[x0;0],solver_options());
    expected = amplitude*omega^2*t.*exp(-omega*t);
    verifyEqual(testCase,state(:,2),expected,'AbsTol',1e-7);
    verifyEqual(testCase,state(1,:),[x0,0],'AbsTol',1e-12);
end
end

function testHeldInputAgainstExactStateTransitions(testCase)
% Independent matrix exponential, including arbitrary nonzero velocity.
omega = 200; state = [0.009;0.004]; exact = state;
A = [-2*omega,1;-omega^2,0]; B = [2*omega;omega^2];
intervals = [0.001,0.0005,0.002,0.001];
measurements = [0.0091,0.0088,0.0092,0.009];
for k = 1:numel(intervals)
    transition = expm([A,B;zeros(1,3)]*intervals(k));
    exact = transition(1:2,1:2)*exact+transition(1:2,3)*measurements(k);
    [~,states] = ode45(@(t,z) derivative(measurements(k),z,omega), ...
        [0,intervals(k)],state,solver_options());
    state = states(end,:).';
    verifyEqual(testCase,state,exact,'AbsTol',1e-9);
    if k<numel(intervals)
        left = continuous_velocity_estimator('evaluate',measurements(k),state,omega);
        right = continuous_velocity_estimator('evaluate',measurements(k+1),state,omega);
        verifyEqual(testCase,left.v_hat_mps,right.v_hat_mps);
    end
end
end

function testInvalidActionsAndArgumentCounts(testCase)
verifyError(testCase,@() continuous_velocity_estimator('unknown'), ...
    'ContinuousEstimator:UnknownAction');
verifyError(testCase,@() continuous_velocity_estimator(["initialize","evaluate"]), ...
    'ContinuousEstimator:InvalidAction');
verifyError(testCase,@() continuous_velocity_estimator('initialize'), ...
    'ContinuousEstimator:ArgumentCount');
verifyError(testCase,@() continuous_velocity_estimator('evaluate',0.009), ...
    'ContinuousEstimator:ArgumentCount');
end

function testInvalidStatesAndInputs(testCase)
bad_states = {[0.009,0],[0.009;NaN],[Inf;0],0.009,[0.009;0;0]};
for k = 1:numel(bad_states)
    verify_rejected(testCase,@() continuous_velocity_estimator( ...
        'evaluate',0.009,bad_states{k},200));
end
for value = [NaN,Inf]
    verify_rejected(testCase,@() continuous_velocity_estimator('initialize',value));
    verify_rejected(testCase,@() continuous_velocity_estimator('evaluate',value,[0.009;0],200));
end
end

function testInvalidFrequencyAndOverflow(testCase)
for omega = [0,-1,NaN,Inf]
    verify_rejected(testCase,@() continuous_velocity_estimator( ...
        'evaluate',0.009,[0.008;0],omega));
end
% Finite inputs can still overflow; invalid derivatives must be rejected.
verify_rejected(testCase,@() continuous_velocity_estimator( ...
    'evaluate',0.009,[0.008;0],1e200));
end

function dz = derivative(x,state,omega)
result = continuous_velocity_estimator('evaluate',x,state,omega);
dz = result.state_derivative;
end

function options = solver_options()
options = odeset('RelTol',1e-10,'AbsTol',1e-12);
end

function verify_rejected(testCase,call)
% Only catch the tested call's exception, never the verification failure.
rejected = false;
try
    call();
catch
    rejected = true;
end
verifyTrue(testCase,rejected,'Invalid input must be rejected.');
end
