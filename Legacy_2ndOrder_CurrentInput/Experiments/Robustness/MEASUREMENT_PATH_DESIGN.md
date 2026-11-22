# Common measurement path design

Date: 6 October 2026
Status: design only; implementation and closed-loop validation pending.
Scope: nominal-plant measurement-noise experiments with frozen controllers.

## Purpose and existing interfaces

The retained uncertainty and force campaigns use ideal plant feedback. Their
results remain the reference for that feedback architecture. Inspection of the
four robustness models establishes these controller interfaces:

| Controller | Position input | Velocity input |
|---|---|---|
| PID | Position tracking error | No separate input; existing filtered derivative |
| LQI | Position deviation and integral tracking error | State-feedback velocity |
| SMC | Position in tracking error and nonlinear current law | Sliding surface and current law |
| AFSMC | Position in error, fuzzy basis and current law | Sliding surface, fuzzy basis, current law and adaptation |

The new path must replace every controller-side use of position with measured
position, and every controller-side use of velocity with the shared estimate.
True plant states remain inside the plant and in evaluation logs. PID retains
its frozen derivative filter: adding another velocity term would change its law.
The controllers share sensor information, not identical internal algorithms.

## Signal contract

```text
true position -> sampler -> add stored noise -> zero-order hold -> x_meas
                                                               |-> controller
                                                               |-> estimator -> v_hat
true position, true velocity --------------------------------------> metrics only
```

At sensor sample times t_k = k*T_s:

- x_meas[k] = x_true(t_k) + n[k], in metres.
- n[k] = sigma*z[k], where z[k] is a stored standard-normal sequence.
- Hold x_meas[k] until the next sample; do not interpolate the noise.
- The reference remains exact and is not corrupted by sensor noise.
- The plant receives saturated physical current and retains its true states.
- Do not clip noisy position to the safety band or silently alter samples.
  Existing controller guards on nonlinear calculations remain in place.

Generate noise before simulation using a private seeded random stream. Never
call a random generator from an ode45 derivative evaluation. A scenario/seed
uses the identical stored noise sequence for all four controllers, independent
of solver evaluation times. Save sample times, sequence and generation metadata.
This defines sampled Gaussian position noise; it is not a calibrated hardware
sensor model or continuous-time white-noise intensity.

## Shared causal velocity estimator

Use a first-order filtered differentiator driven only by held x_meas:

    dq/dt = (x_meas - q)/tau
    v_hat = (x_meas - q)/tau

Here q has units of metres, tau is in seconds, and v_hat is in metres/second.
For zero initial conditions its transfer function is s/(tau*s + 1).
It avoids raw finite differences while introducing a bandwidth/lag tradeoff.
Use the same tau and implementation for LQI, SMC and AFSMC. Do not use future
samples, true velocity, actual uncertain parameters or controller-specific
estimator tuning. Log q and v_hat as well as the input.

Initialize q(0) = x_meas[0], including that run's first noise sample, so that
v_hat(0) = 0. This matches the declared zero initial velocity without supplying
true position to the estimator. Noise is active from t=0; no undocumented warmup.
Held-input sample changes can produce jumps in v_hat. They are part of this
specified estimator and must not be removed from logs or hidden in metrics.

## Candidate settings and staged validation

These settings are candidates, not accepted tuning or measured sensor properties:

| Quantity | Candidate |
|---|---:|
| Sensor period T_s | 1e-3 s |
| Estimator time constant tau | 1e-2 s |
| Noise standard deviations | 1e-6, 5e-6, 1e-5 m (1, 5, 10 micrometres) |
| Monte Carlo seeds | 1 through 30 per nonzero noise level |
| Initial/reference gap | 9 mm / 8 mm |
| Initial velocity | 0 m/s |
| Current limits | 0 to 1 A |
| Standalone noise duration | 2 s, matching the common nominal experiment |

Noise levels and seeds come from common_experiment_config.m. Candidate T_s and
tau are newly proposed here and are not yet installed in that configuration.
Retain continuous controller dynamics and the existing ode45 tolerances;
schedule sensor sample events explicitly. MaxStep alone does not guarantee
sample hits. If a discrete estimator is substituted later, document and validate
its update equation instead of treating it as this continuous estimator.

Before any Monte Carlo claim, complete the following stages in order:

1. Test the isolated measurement/estimator implementation. Require exact seeded
   repeatability, correct sample/hold behavior, sigma=0 producing zero noise,
   no future-sample access, and correct initialization. Compare constant input
   and ramp input against analytic responses. For x(t)=x(0)+a*t, initialized
   q(0)=x(0), the continuous-input response is a*(1-exp(-t/tau)); use a separate
   piecewise-constant analytic recurrence for held inputs. Use declared numerical
   tolerances, not a test that repeats the implementation.
2. Verify an explicit ideal-feedback bypass against all four retained nominal
   baselines using the existing nominal-match checks. This catches wiring changes.
3. Run sigma=0 with the sampled sensor and estimator enabled for all controllers.
   Save these as new measurement-path baselines. Require finite complete runs,
   gap within 6 to 10 mm, current within 0 to 1 A, and the existing common final
   error criterion of 0.05 mm. Report metric differences from ideal feedback;
   equality is not expected because sampling and estimation alter feedback.
4. Check candidate tau values 0.005, 0.01 and 0.02 s at common T_s, and sample
   periods 0.0005 and 0.001 s at common tau. Report all controllers, including
   failures, before selecting one shared setting. If candidates fail, investigate
   the architecture; do not secretly retune frozen controller gains.
5. Check numerical refinement with stored noise held fixed. Keep sample period
   and estimator settings fixed while refining solver settings. Separate solver
   sensitivity from changes to sensor bandwidth or sample rate.
6. Freeze the accepted measurement configuration and its input hashes before
   the 3 levels x 30 seeds x 4 controllers = 360 noisy simulations. Add four
   separate sigma=0 measurement-path baselines; do not mix them with noisy counts.

## Logging, metrics and failure rules

Keep x_out and v_out as true states, and i_out as applied saturated current.
Add x_meas_out, v_hat_out, noise samples, estimator state and sensor sample times.
Keep measured controller error separate from true tracking error.

Compute safety, tracking error, RMS and IAE from x_true - x_reference, never
from x_meas alone. Report velocity estimation error against v_true as a diagnostic;
true velocity is not a controller input. Record whole-run current saturation and
current effort. Any current-variation metric must declare its sampling grid and
units. Preserve failed trajectories and reasons, and retain the full seed count
when reporting pass fractions. Do not discard difficult seeds or force finite
sample noise to have exactly zero mean/unit variance.

Compare noisy metrics primarily against the sigma=0 measurement-path baseline;
show ideal-feedback results separately to expose the cost of the sensor path.
Report seed distributions and failure counts rather than only the best run.
Combined parameter/force/noise conditions remain a later, separate campaign.

## Implementation boundary and next file

No controller MAT file, Simulink model, existing campaign or common configuration
is changed by this document. New measurement experiments must use separate model
copies or a validated explicit bypass and write to a separate versioned results
folder. Preserve the ideal-feedback experiments and their reproduction path.

Next single-file implementation: a reusable measurement/estimator helper under
Experiments/Robustness, with explicit settings and state. Then add its isolated
tests in a separate step before integrating one controller model at a time.
