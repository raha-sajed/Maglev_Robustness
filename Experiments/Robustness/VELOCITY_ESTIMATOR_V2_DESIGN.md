# Continuous-output velocity estimator candidate

Date: 6 October 2026
Status: implemented candidate; reviewed on SMC, not accepted for a noise campaign.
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

Review saved velocity-estimation errors before proposing any new simulation or
bandwidth setting. See the decision below; the helper and SMC integration have
already been implemented.

## Measurement configuration decision - 2026-10-08

This review uses retained results, not new simulations. The AFSMC adaptation
ablation used true-state feedback; its success does not resolve measured-feedback
compatibility or establish acceptance of either estimator.

| SMC estimator | Tail RMS tracking error (mm) | Tail peak absolute error (mm) |
| --- | ---: | ---: |
| First order, tau = 0.01 s | 0.01759971 | 0.02990603 |
| Continuous output, omega = 200 rad/s | 0.07093455 | 0.09975223 |
| Continuous output, omega = 400 rad/s | 0.02039384 | 0.03041913 |

Evidence: Results/Measurement/smc_continuous_estimator_v1/omega_400/run_001/
estimator_comparison.csv. The 400 rad/s setting improves on 200 rad/s but does
not improve either listed tracking metric over the first-order reference.
Passing wiring and common gates is not an improvement certificate. Neither
continuous-output setting is selected for deployment across controllers; AFSMC
and LQI have not been evaluated with this candidate.

The saved velocity-isolation summary reports SMC tail RMS changing from
0.01759971 mm to 4.86538e-13 mm when true velocity replaces estimated velocity,
while retaining sampled position. AFSMC changes from 0.00852321 mm to
0.000217092 mm. This implicates the velocity-feedback path in these particular
cases; true velocity is an oracle diagnostic, not an implementable sensor choice.
Evidence: Results/Measurement/velocity_isolation_v1/run_001/summary.csv.

The first-order measurement solver comparison passed 3/3 refinements for PID
and LQI, 1/3 for SMC and 0/3 for AFSMC. Consequently the first-order setting is
retained as a reproducible reference, not frozen as an accepted noise-campaign
configuration. Evidence: Results/Measurement/solver_sensitivity_v1/run_001/
summary.csv. Existing thresholds remain unchanged; this decision does not
reclassify failed comparisons or claim controller instability.

Decision: do not launch the 360-case noise campaign, replace the shared
estimator, or redesign AFSMC on the basis of these results alone. Keep the
current first-order reference (T_s = 0.001 s, tau = 0.01 s), the two candidate
records and the ideal-feedback baselines separately identifiable.

Next single step: inspect retained first-order and continuous-output SMC traces
one at a time. Check available diagnostic logs and initialization, then compare
v_hat against true velocity on an explicitly declared common evaluation grid.
Report signed bias, RMS and peak estimation error over the full run and final
0.2 s, alongside sliding-variable mismatch and the retained tracking metrics.
Use linear-size timestamp alignment; do not allocate all-pairs time matrices or
smooth away sensor jumps. Distinguish logged-grid diagnostics from continuous
time guarantees. If needed logs are absent, report that limitation before
proposing one bounded diagnostic case. This audit must precede any further
bandwidth search; it is not itself a proof of causality or stability.

## Saved SMC velocity-feedback audit - 2026-10-08

Completed the preceding offline step without running a plant simulation. Read
one measurement_trace.mat at a time from the first-order smc_zero_noise_v1 run,
the continuous-output run at omega = 200 and its omega_400 run (all run_001).
Required true position, true velocity, measured position and estimator logs were
available. Each scalar log had strictly increasing timestamps and covered the
evaluation interval; all reconstructed errors were finite. Estimated velocity
at t = 0 was zero for all three, consistent with the specified zero initial
velocity. This checks initial output, not every internal initialization equation.

Use a common uniform diagnostic grid from 0 to 2 s with spacing 5 microseconds.
Interpolate continuous true states and continuous estimator states linearly;
use previous-sample interpolation for held measured position. For the first-order
case reconstruct v_hat = (x_meas - q)/0.01 from held position and interpolated q
to avoid interpolating across velocity jumps. For the continuous-output cases,
interpolate the logged continuous v_hat. Do not extrapolate. These operations
are saved-log diagnostics and do not alter simulated controller inputs.

Define velocity error as v_hat - v, and sliding mismatch as
(v_hat - v) + 50*(x_meas - x). Signed bias is the time integral of error divided
by interval length; RMS is the square root of the time integral of squared error
divided by interval length. Peak is the maximum absolute grid error. Use the
full 0-2 s interval and the common final window 1.8-2 s. Values below are in
mm/s, including sliding mismatch; multiply SI velocity values by 1000.

| Estimator | Full bias | Full RMS | Full peak | Tail bias | Tail RMS | Tail peak | Tail sliding-mismatch RMS |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| First order | 0.007390 | 5.764339 | 21.681813 | -0.029889 | 5.436718 | 9.525863 | 5.565856 |
| Continuous output, 200 | -0.035022 | 13.969573 | 28.314718 | -0.820898 | 13.903636 | 20.646173 | 14.161390 |
| Continuous output, 400 | -0.001236 | 7.238752 | 15.875607 | -0.000010 | 7.222126 | 10.678604 | 7.347243 |

Full-run sliding-mismatch RMS values are respectively 5.901983, 14.230217 and
7.364530 mm/s. Repeating the diagnostic calculation at 10 microseconds preserved
the RMS ordering; full/tail velocity RMS and sliding-mismatch RMS changed by
less than 0.03% relative to the 5-microsecond results. This checks diagnostic
grid sensitivity only, not solver convergence or unlogged intersample peaks.

The 400 setting has almost zero signed tail bias but greater tail RMS and peak
velocity error than the first-order reference. Positive and negative errors can
cancel in the signed mean while remaining significant in RMS. The observed
ordering of tail velocity RMS agrees with the retained tail tracking-RMS
ordering. However these are different closed-loop trajectories, not identical
input signals fed into isolated filters; this is contextual evidence rather
than a universal estimator ranking or a causal proof. Lower full-run peak
velocity error at 400 does not override its higher full and tail RMS values.

Decision remains unchanged: retain the first-order reference and do not promote
either continuous-output candidate or start the full noise campaign. Next
single step: review which metrics and tolerances caused the retained SMC/AFSMC
solver-refinement failures, alongside tail RMS/peak measures, using saved
comparison tables. Distinguish phase-sensitive signed-mean differences from
meaningful trajectory differences before proposing an acceptance-policy change.
Do not relax thresholds solely to make a failed configuration pass.
