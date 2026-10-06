# Continuous-output velocity estimator candidate

Date: 6 October 2026
Status: proposed design; not implemented or accepted for a noise campaign.
Scope: replace the velocity estimator only, preserving frozen controllers.

## Evidence and objective

The completed velocity isolation experiment retained the 1 ms sampled position,
controller gains and solver settings while changing controller velocity input.
SMC tail RMS error changed from 0.01759971 mm with the original estimator to
approximately numerical zero with true simulated velocity. AFSMC changed from
0.00852321 to 0.000217092 mm. These results implicate the velocity feedback path,
but do not establish that its instantaneous jumps are the only cause.

The original estimator uses v_hat = (x_meas-q)/tau. A sensor sample change
Delta x causes an immediate Delta x/tau velocity change because q is continuous.
The new candidate removes this direct input-to-output path. Its closed-loop
benefit remains to be tested; smoother feedback can still have harmful lag.

## Candidate equations and interface

Use a critically damped second-order tracking filter with two continuous states:

    residual = x_meas - p_hat
    dp_hat/dt = v_hat + 2*omega*residual
    dv_hat/dt = omega^2*residual

- x_meas and p_hat are position in metres.
- v_hat is estimated velocity in metres/second.
- omega is positive, in radians/second; do not interpret it as hertz.
- Initialize p_hat(0) = first x_meas, including that run's first noise sample.
- Initialize v_hat(0) = 0 for the declared zero-velocity experiment.
- Hold x_meas between explicitly scheduled sensor events as before.
- At sensor events both states remain continuous. Their derivatives may jump.
- LQI, SMC and AFSMC receive v_hat from the same equations and settings.
- Their position input remains the existing x_meas, not p_hat. This isolates
  the velocity-estimator change. Position-induced sliding-surface jumps remain.
- PID retains its existing derivative filter and receives no new estimator.
- Do not use true velocity, plant parameters, current, future samples or random
  draws in the estimator. It is a kinematic tracking filter, not a plant observer
  using the Maglev dynamics or a statistically calibrated Kalman filter.

For zero initial conditions, the equations give the transfer function:

    V_hat(s)/X_meas(s) = omega^2*s/(s+omega)^2

The output has no direct feedthrough and its high-frequency gain tends to zero.
The original differentiator's high-frequency gain tends to 1/tau. This algebraic
comparison does not establish noise robustness or hardware performance.

## Candidate settings and analytic checks

Keep the sensor period at 1 ms. Consider omega = 100, 200 and 400 rad/s, common
across controllers. Start isolated tests at 200 rad/s. These are screening values,
not accepted tuning. At low frequency, the new differentiator's phase lag has an
approximate time equivalent 2/omega; 200 rad/s matches the original 10 ms filter's
low-frequency lag to first order, but the two responses are not identical.

Before any controller integration, test:

1. Constant position with initialized states: v_hat remains zero.
2. A continuous ramp x(t)=x0+a*t, initialized p_hat=x0 and v_hat=0:

       v_hat(t) = a*[1-(1+omega*t)*exp(-omega*t)]

3. A position step of amplitude A applied to previously settled states:

       v_hat(t) = A*omega^2*t*exp(-omega*t)

   The velocity output starts continuously at zero. These analytic inputs are
   isolated estimator tests, not substituted for the sampled sensor experiment.
4. Held piecewise-constant inputs: compare interval solutions against an
   independent matrix-exponential solution and verify state continuity at events.
5. Invalid settings, nonfinite inputs and repeated solver calls: reject invalid
   inputs and demonstrate no hidden state or solver-call-dependent side effects.

No ordinary finite difference, output clipping or postprocessing smoothing is
added. Noise sequences and measured positions remain unchanged when comparing
estimators. The existing estimator is retained as a reproducible reference.

## Staged comparison and acceptance

Implement the derivative helper in one new file, then isolated MATLAB unit tests
in a separate step. Integrate one controller at a time into temporary model copies.
Start with SMC at zero noise. Run at most one new measurement case per invocation,
with saved inputs, traces, checkpoints and resumable execution.

Before simulation, validate dimensions and the sampled/continuous interfaces.
Timestamp matching must use vector storage, never all-pairs difference matrices.
Load one trace at a time. Release completed outputs before starting the next case.
A case limit bounds the number of runs, not wall time or total system memory;
log point counts and runtime, and reassess if resource usage grows unexpectedly.

Use the same initial/reference gap, current limits, duration, frozen gains and
solver settings as the previous measurement experiment. Require the existing
common gates and sensor diagnostics. Compare tail RMS and peak absolute tracking
error, velocity-estimation error, control effort and saturation with the original
estimator; report tradeoffs rather than only the mean final error. Verify the new
state equations and continuity separately from the controller's sliding surface.

Select one shared estimator setting only after checking SMC, AFSMC and LQI.
Preserve failed candidates. Do not select a different estimator per controller or
retune frozen gains within this experiment. Numerical refinement with fixed sensor
and estimator settings must then pass the previously declared measurement-solver
limits before a noise campaign is started. No thresholds are relaxed here.

If continuous-output estimation does not improve the measured-feedback behavior,
investigate estimator bandwidth, position sampling and controller compatibility
before proposing a separately versioned controller redesign. A redesign must
preserve the original controllers and be reported as a new comparison branch.

## Next single step

Implement a pure derivative/initialization helper for these equations, with
explicit states and omega. No controller integration or new plant simulation is
part of the present design step.
