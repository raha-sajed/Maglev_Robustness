function out = continuous_velocity_estimator(action, varargin)
%CONTINUOUS_VELOCITY_ESTIMATOR Pure second-order tracking-filter helper.
% No internal state, randomness, plant parameters or true velocity is used.
%
% initial = continuous_velocity_estimator('initialize', first_x_meas)
%   state_initial = [first_x_meas; 0], in [m; m/s]. Initialization assumes
%   the declared zero initial velocity. Include the first sensor noise sample.
%
% estimate = continuous_velocity_estimator('evaluate', x_meas, state, omega)
%   state is a finite double 2-by-1 column: [p_hat; v_hat].
%   x_meas is the externally held measured position, in metres.
%   omega is a positive frequency parameter, in rad/s (not Hz).
%   state_derivative = [v_hat+2*omega*(x_meas-p_hat);
%                       omega^2*(x_meas-p_hat)], in [m/s; m/s^2].
%   Integrate state externally. Do not reset it at sensor events. v_hat is
%   the velocity state itself, so input sample changes have no direct
%   feedthrough to the output; state derivatives can change instantaneously.
%
% Example candidate (not accepted controller tuning):
%   initial = continuous_velocity_estimator('initialize', 9e-3);
%   estimate = continuous_velocity_estimator('evaluate', 9e-3, ...
%       initial.state_initial, 200);
%
% Position feedback remains x_meas; p_hat is an estimator diagnostic.
% This MATLAB helper has not been validated for Simulink code generation.
% See VELOCITY_ESTIMATOR_V2_DESIGN.md for isolated and closed-loop checks.

narginchk(1,4);
validateattributes(action,{'char','string'},{'nonempty'},mfilename,'action');
action = string(action);
if ~isscalar(action)
    error('ContinuousEstimator:InvalidAction','Action must be scalar text.');
end
switch lower(action)
    case "initialize"
        require_count(varargin,1);
        first_x_meas = varargin{1};
        finite_scalar(first_x_meas,'first_x_meas');
        out = struct('state_initial',[first_x_meas;0]);

    case "evaluate"
        require_count(varargin,3);
        x_meas = varargin{1}; state = varargin{2}; omega = varargin{3};
        finite_scalar(x_meas,'x_meas');
        validateattributes(state,{'double'}, ...
            {'real','finite','size',[2,1]},mfilename,'state');
        validateattributes(omega,{'double'}, ...
            {'real','finite','scalar','positive'},mfilename,'omega');
        residual = x_meas-state(1);
        derivative = [state(2)+2*omega*residual; omega^2*residual];
        validateattributes(derivative,{'double'}, ...
            {'real','finite','size',[2,1]},mfilename,'state_derivative');
        out = struct('state_derivative',derivative, ...
            'p_hat_m',state(1),'v_hat_mps',state(2),'residual_m',residual);

    otherwise
        error('ContinuousEstimator:UnknownAction','Unknown action: %s.',action);
end
end

function require_count(args,expected)
if numel(args)~=expected
    error('ContinuousEstimator:ArgumentCount', ...
        'This action requires %d arguments after action.',expected);
end
end

function finite_scalar(value,name)
validateattributes(value,{'double'},{'real','finite','scalar'},mfilename,name);
end
