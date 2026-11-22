function out=maglev_ekf(action,varargin)
%MAGLEV_EKF Two-state, sampled nonlinear position/velocity estimator core.
% cfg=maglev_ekf('settings') returns provisional, explicit SI-unit settings.
% state=maglev_ekf('initialize',y0,cfg) corrects an independent prior at t=0.
% state=maglev_ekf('step',state,yk,i_previous) predicts, then corrects at t=k*Ts.
% i_previous is APPLIED current held over [(k-1)*Ts,k*Ts), not raw command
% or the current computed after observing yk. This timing is a caller contract.
% report=maglev_ekf('check') runs small deterministic core checks only.
%
% States: [gap_m; velocity_m_s]; measurement: noisy gap_m only.
% Dynamics: gap_dot=v; v_dot=g-(k/m)*i^2/gap^2. Unknown force and parameter
% mismatch are not supplied as oracle inputs. No true velocity is accepted.
% Mean prediction: RK4 with its analytic discrete state Jacobian.
% Qd: continuous white acceleration diffusion, discretized with a frozen
% Jacobian at the previous posterior (local approximation) using Van Loan.
% R: position noise variance. Correction uses Joseph covariance form.
% No persistent state, randomness, files, models or simulation calls.
% Core checks are not a noise-performance or closed-loop certificate.
% MATLAB R2022a helper; Simulink code generation is not validated.
% Algorithm reference: MathWorks, Extended and Unscented Kalman Filter
% Algorithms for Online State Estimation (predict/correct equations).
narginchk(1,4);
action=validatestring(action,{'settings','initialize','step','check'});
switch action
    case 'settings'
        require_count(varargin,0);out=default_settings();
    case 'initialize'
        require_count(varargin,2);out=initialize(varargin{1},varargin{2});
    case 'step'
        require_count(varargin,3);out=advance(varargin{1},varargin{2},varargin{3});
    case 'check'
        require_count(varargin,0);out=check_core();disp(out);
end
end

function cfg=default_settings()
project=common_experiment_config();
cfg=struct('schema','maglev-ekf-v1','sample_period_s',.001, ...
    'mass_kg',project.nominal.m,'magnetic_coefficient',project.nominal.k, ...
    'gravity_m_s2',project.nominal.g,'measurement_std_m',5e-6, ...
    'acceleration_diffusion_m2_s3',1e-4, ...
    'initial_state',[project.test.x_initial;project.test.v_initial], ...
    'initial_covariance',diag([(0.1e-3)^2,(0.01)^2]), ...
    'position_floor_m',project.limits.position_floor, ...
    'operating_gap_m',[project.limits.position_min project.limits.position_max], ...
    'applied_current_A',[project.test.current_min project.test.current_max]);
% R=(5 um)^2 is an assumed pilot noise variance, not a measured sensor value.
% q=1e-4 m^2/s^3 describes continuous acceleration diffusion, NOT acceleration
% variance per sample. Qd changes with Ts; q, R and P0 need later validation.
% P0 standard deviations: 0.1 mm gap and 0.01 m/s velocity, before y0 correction.
end

function state=initialize(measurement,cfg)
validate_settings(cfg);finite_scalar(measurement,'measurement');
assert(measurement>cfg.position_floor_m,'MaglevEKF:InvalidMeasurement', ...
    'Measured gap is below the estimator domain floor.');
% The initial prior is declared independently; y0 is used exactly once.
[x,P,diagnostics]=correct(cfg.initial_state,cfg.initial_covariance,measurement,cfg);
state=struct('schema','maglev-ekf-v1','settings',cfg,'x',x,'P',P, ...
    'sample_index',0,'time_s',0,'diagnostics',diagnostics);
state.diagnostics.initialization=true;
state.diagnostics.inside_operating_gap=in_envelope(x,cfg);
end

function state=advance(previous,measurement,current)
assert(isstruct(previous) && isscalar(previous) && ...
    all(isfield(previous,{'schema','settings','x','P','sample_index','time_s'})), ...
    'MaglevEKF:InvalidState','Expected the returned EKF state structure.');
assert(strcmp(previous.schema,'maglev-ekf-v1'),'Unsupported EKF state schema.');
cfg=previous.settings;validate_settings(cfg);validate_state(previous.x,previous.P,cfg);
validateattributes(previous.sample_index,{'double'}, ...
    {'real','finite','scalar','integer','nonnegative'});
finite_scalar(previous.time_s,'time_s');
assert(abs(previous.time_s-previous.sample_index*cfg.sample_period_s)<= ...
    16*eps(max(1,abs(previous.time_s))),'EKF state time and sample index disagree.');
finite_scalar(measurement,'measurement');finite_scalar(current,'current');
assert(measurement>cfg.position_floor_m,'MaglevEKF:InvalidMeasurement', ...
    'Measured gap is below the estimator domain floor.');
assert(current>=cfg.applied_current_A(1) && current<=cfg.applied_current_A(2), ...
    'MaglevEKF:InvalidCurrent','Supply bounded applied current, not a raw command.');
[predicted,F]=transition(previous.x,current,cfg);
[~,A]=dynamics(previous.x,current,cfg);
Qd=process_covariance(A,cfg);
predicted_P=F*previous.P*F.'+Qd;predicted_P=(predicted_P+predicted_P.')/2;
validate_state(predicted,predicted_P,cfg);
[x,P,diagnostics]=correct(predicted,predicted_P,measurement,cfg);
diagnostics.initialization=false;diagnostics.transition_jacobian=F;
diagnostics.process_covariance=Qd;diagnostics.applied_current_previous_A=current;
diagnostics.inside_operating_gap=in_envelope(x,cfg);
state=previous;state.x=x;state.P=P;
state.sample_index=previous.sample_index+1;
state.time_s=state.sample_index*cfg.sample_period_s;state.diagnostics=diagnostics;
end

function [next,F]=transition(x,current,cfg)
% Differentiate the actual RK4 map, rather than using I+Ts*A as its Jacobian.
dt=cfg.sample_period_s;I=eye(2);
[k1,A1]=dynamics(x,current,cfg);D1=A1;
[k2,A2]=dynamics(x+dt*k1/2,current,cfg);D2=A2*(I+dt*D1/2);
[k3,A3]=dynamics(x+dt*k2/2,current,cfg);D3=A3*(I+dt*D2/2);
[k4,A4]=dynamics(x+dt*k3,current,cfg);D4=A4*(I+dt*D3);
next=x+dt*(k1+2*k2+2*k3+k4)/6;
F=I+dt*(D1+2*D2+2*D3+D4)/6;
assert(all(isfinite([next(:);F(:)])) && next(1)>cfg.position_floor_m, ...
    'MaglevEKF:PredictionDomain','Prediction left the estimator domain; no clipping applied.');
end

function [derivative,A]=dynamics(x,current,cfg)
assert(all(isfinite(x)) && x(1)>cfg.position_floor_m, ...
    'MaglevEKF:PredictionDomain','Invalid RK4 stage gap; no clipping applied.');
coefficient=cfg.magnetic_coefficient/cfg.mass_kg;
derivative=[x(2);cfg.gravity_m_s2-coefficient*current^2/x(1)^2];
A=[0 1;2*coefficient*current^2/x(1)^3 0];
end

function Qd=process_covariance(A,cfg)
% Only a fixed 4-by-4 matrix exponential, independent of the trace length.
diffusion=[0 0;0 cfg.acceleration_diffusion_m2_s3];
E=expm([A diffusion;zeros(2) -A.']*cfg.sample_period_s);
Qd=E(1:2,3:4)*E(1:2,1:2).';Qd=(Qd+Qd.')/2;
validate_covariance(Qd);
end

function [x,P,diagnostics]=correct(predicted,predicted_P,measurement,cfg)
H=[1 0];R=cfg.measurement_std_m^2;
innovation=measurement-predicted(1);S=predicted_P(1,1)+R;
assert(isfinite(S) && S>0,'MaglevEKF:Innovation','Invalid innovation variance.');
K=predicted_P(:,1)/S;x=predicted+K*innovation;
B=eye(2)-K*H;P=B*predicted_P*B.'+K*R*K.';P=(P+P.')/2;
validate_state(x,P,cfg);
diagnostics=struct('predicted_state',predicted,'predicted_covariance',predicted_P, ...
    'innovation_m',innovation,'innovation_variance_m2',S, ...
    'normalized_innovation_squared',innovation^2/S,'gain',K);
end

function validate_settings(cfg)
assert(isstruct(cfg) && isscalar(cfg),'Settings must be a scalar structure.');
required={'schema','sample_period_s','mass_kg','magnetic_coefficient','gravity_m_s2', ...
    'measurement_std_m','acceleration_diffusion_m2_s3','initial_state', ...
    'initial_covariance','position_floor_m','operating_gap_m','applied_current_A'};
assert(all(isfield(cfg,required)) && strcmp(cfg.schema,'maglev-ekf-v1'), ...
    'Missing or incompatible EKF settings.');
for name={'sample_period_s','mass_kg','magnetic_coefficient','gravity_m_s2', ...
        'measurement_std_m','acceleration_diffusion_m2_s3','position_floor_m'}
    validateattributes(cfg.(name{1}),{'double'},{'real','finite','scalar','positive'});
end
assert(cfg.sample_period_s<=.005,'Initial EKF core supports sample periods up to 5 ms.');
validateattributes(cfg.operating_gap_m,{'double'},{'real','finite','size',[1 2]});
validateattributes(cfg.applied_current_A,{'double'},{'real','finite','size',[1 2]});
assert(cfg.position_floor_m<cfg.operating_gap_m(1) && diff(cfg.operating_gap_m)>0);
assert(cfg.applied_current_A(1)>=0 && diff(cfg.applied_current_A)>0);
validate_state(cfg.initial_state,cfg.initial_covariance,cfg);
end

function validate_state(x,P,cfg)
validateattributes(x,{'double'},{'real','finite','size',[2 1]});
assert(x(1)>cfg.position_floor_m,'MaglevEKF:StateDomain', ...
    'Estimated gap left the domain; no silent reset or clipping applied.');
validate_covariance(P);
end

function validate_covariance(P)
validateattributes(P,{'double'},{'real','finite','size',[2 2]});
assert(norm(P-P.','fro')<=1e-12*max(norm(P,'fro'),realmin), ...
    'MaglevEKF:Covariance','Covariance is not symmetric.');
[~,failure]=chol(P);
assert(failure==0,'MaglevEKF:Covariance', ...
    'Covariance is not positive definite; no automatic regularization applied.');
end

function value=in_envelope(x,cfg)
value=x(1)>=cfg.operating_gap_m(1) && x(1)<=cfg.operating_gap_m(2);
end

function finite_scalar(value,name)
validateattributes(value,{'double'},{'real','finite','scalar'},mfilename,name);
end

function require_count(args,count)
assert(numel(args)==count,'Incorrect number of arguments for EKF action.');
end

function report=check_core()
cfg=default_settings();cfg.initial_state=[.008;0];
current=sqrt(cfg.mass_kg*cfg.gravity_m_s2*.008^2/cfg.magnetic_coefficient);
state=initialize(.008,cfg);initial=state;
for n=1:100,state=advance(state,.008,current);end
assert(norm(state.x-[.008;0],inf)<1e-12 && abs(state.time_s-.1)<1e-14, ...
    'Equilibrium or sample timing check failed.');
probe=[.0087;-.006];[~,F]=transition(probe,.36,cfg);numeric=zeros(2);
for j=1:2
    delta=zeros(2,1);delta(j)=1e-8;
    plus=transition(probe+delta,.36,cfg);minus=transition(probe-delta,.36,cfg);
    numeric(:,j)=(plus-minus)/(2e-8);
end
assert(norm(F-numeric,'fro')/max(1,norm(F,'fro'))<1e-6, ...
    'Discrete RK4 Jacobian does not match finite differences.');
first=advance(initial,.008005,current);second=advance(initial,.008005,current);
assert(isequaln(first,second),'Core must be deterministic with explicit state.');
assert(first.x(1)>.008 && first.x(1)<.008005 && first.x(2)>0, ...
    'Position measurement must correct both position and correlated velocity.');
try
    advance(initial,.008,1.1);error('MaglevEKF:CheckFailed','Invalid current accepted.');
catch exception
    assert(strcmp(exception.identifier,'MaglevEKF:InvalidCurrent'));
end
try
    bad=cfg;bad.initial_covariance=[1 2;2 1];initialize(.008,bad);
    error('MaglevEKF:CheckFailed','Invalid covariance accepted.');
catch exception
    assert(strcmp(exception.identifier,'MaglevEKF:Covariance'));
end
report=struct('pass',true,'checks',{{'Equilibrium and timing', ...
    'Discrete Jacobian','Deterministic state','Measurement correction', ...
    'Covariance positivity','Invalid input rejection'}}, ...
    'simulations_run',0,'trace_loads',0,'performance_validated',false);
end
