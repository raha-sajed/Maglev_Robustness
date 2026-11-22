# AFSMC Adaptation Ablation Design

Recorded: 7 October 2026. Status: experiment specification; no new simulations
have been executed for this design. Implementation is a separate step.

## 1. Question and scope

Does enabling online adaptation improve the frozen AFSMC's behavior relative to
the same controller with adaptation disabled?

The first experiment uses true position and true velocity feedback. This isolates
adaptation from the unresolved velocity-estimator effects. It does not establish
sampled-feedback stability, noise robustness or a general residual bound.

This is not a new comparison against the frozen SMC. Fixed SMC uses robust gain
2; both ablation modes retain AFSMC robust gain 1. Differences in this experiment
can therefore be interpreted without changing that gain between modes.

## 2. Controlled intervention

Load the frozen configuration through make_controller_sim_input('AFSMC', ...).
Use a temporary copy of afsmc_robustness.slx. Do not edit or save the original
controller model or afsmc_final.mat.

| Mode | Adaptation gain | Initial consequent vector | Other configuration |
|---|---:|---|---|
| adaptation_on | Frozen gamma, currently 1000 | Frozen nine-element zero vector | Frozen AFSMC |
| adaptation_off | 0 | Same zero vector | Identical to adaptation_on |

Only element 7 of afsmc_cfg changes between modes. Preserve all other vector
elements, initial conditions, plant parameters, solver settings and model wiring.
Check the initial vector is zero before describing the off mode as zero fuzzy
compensation. If the frozen initial vector changes, stop and revise this design.

With gamma = 0, theta_dot is zero. Starting from zero, the fuzzy output stays
zero and the remaining control law is the AFSMC nominal inverse plus its fixed
robust term. Keep the fuzzy computation and adaptive-state blocks in place so
that model structure is otherwise identical. Do not substitute the SMC model.

## 3. Declared scenario set

Read these exact rows from Experiments/Robustness/parameter_uncertainty_scenarios.csv:

| ScenarioID | Mass scale | Magnetic-force coefficient scale | Purpose |
|---|---:|---:|---|
| P000_NOMINAL | 1.0 | 1.0 | Identify any cost or benefit when nominal compensation is exact |
| P010_M_LOW_K_HIGH | 0.9 | 1.1 | Test one direction of a nontrivial parameter-ratio mismatch |
| P010_M_HIGH_K_LOW | 1.1 | 0.9 | Test the opposite mismatch direction |

There are six cases: two modes for each scenario. Retain all outcomes, including
gate failures. The two uncertainty scenarios are selected symmetrically, not
because either mode is expected to win. Equal mass/coefficient scaling is not
used because it leaves k/m unchanged in the direct-current plant model.

Require disturbance mode/amplitude and position-noise level to be zero. Actual
uncertain parameters affect only plant_cfg; the controller uses nominal values.
Do not extend this first experiment to disturbances, measurement feedback or
the entire uncertainty matrix.

## 4. Shared settings and provenance

Use common_experiment_config: initial position 9 mm, initial velocity 0, constant
reference 8 mm, time interval 0 to 2 s, and applied-current limits 0 to 1 A.
Retain ode45, MaxStep = 1e-3 s, RelTol = 1e-8 and AbsTol = 1e-10. Expected frozen
AFSMC values are lambda = 50, k_s = 1 and phi = 1e-4 m/s. Check the loaded values;
do not silently retune or accept changed inputs.

Record the loaded configuration, scenario row, initial vector, solver settings,
MATLAB version and source-model/frozen-parameter hashes. Verify the on/off inputs
match except for the declared adaptation gain. Validate the adaptation_on nominal
trace against the retained nominal baseline before running uncertainty cases.
If that check fails, retain the diagnostic and stop the campaign.

Numerical refinement of this ideal-feedback experiment is a subsequent decision
if meaningful differences require it. Previous measured-feedback refinement
failures remain unresolved and are not overwritten by this experiment.

## 5. Required logs and checks

Retain true position and velocity, raw/applied current, sliding variable, fuzzy
estimate, nine consequent states, raw radicand and projection activity. Verify
the model's actual signal names and shapes during runner preparation. Missing
diagnostics block execution rather than produce a partial success report.

Use calculate_common_metrics for the existing common gates and whole-run metrics.
Keep separate fields for simulation completion, common-gate acceptance and
diagnostic validity. A valid experimental case can reveal poor controller
performance; a gate failure must not prevent retaining its evidence.

Diagnostic identities and tolerances:

- s = v + lambda*(x-reference): maximum absolute mismatch <= 1e-10 m/s.
- Delta_hat = theta'*xi, with the frozen fuzzy basis: mismatch <= 1e-8 m/s^2.
- Off-mode consequent states and fuzzy output: maximum absolute value <= 1e-12
  in their respective units.
- Finite adaptive states; parameter bounds [-6, 8] m/s^2 with the existing
  numerical tolerance of 1e-3 m/s^2. Report actual excursions separately.

Also report raw-current feasibility, minimum radicand, current saturation
duration, position-floor activation and whether the proposed |v| <= 0.05 m/s
envelope was respected. These describe compatibility with ideal proof assumptions;
do not replace the existing common-gate definitions with a blanket no-saturation
rule for every experiment. Current-limit tolerance is 1e-10 A and radicand
tolerance is 1e-10 A^2, matching nominal validation.

## 6. Paired comparisons

For each scenario report both modes, then on-minus-off differences:

- Common gates and position/current extrema.
- Whole-run RMSE and IAE, using the established common metric definitions.
- Time-weighted signed mean, RMS and peak absolute position error over the final
  0.2 s; do not rely only on the signed mean or its absolute value.
- Existing control-effort metric and saturation duration; label units explicitly.
- Consequent-state extrema, final norm and projection duration.

For these known simulated plants, an oracle diagnostic can compute
Delta = (g_actual + lambda*v)/rho - (g_nominal + lambda*v), with
rho = k_actual*m_nominal/(m_actual*k_nominal). Compare it to Delta_hat using
time-weighted compensation-error RMS. Never feed the oracle term into control.
Delta-Delta_hat includes adaptive parameter error and is not the theoretical
fixed-basis residual epsilon; it cannot certify k_s > epsilon_bar.

Compute metrics on each trace's own time grid with time weighting. For waveform
plots, any interpolation must be explicit and must not replace raw extrema or
metrics. Avoid all-pairs timestamp matrices.

No automatic improvement certificate is defined at this screening stage. Report
tradeoffs and failures. Lower signed mean alone is not improvement; lower error
with violated safety gates is not an acceptable improvement. A robustness or
superiority claim requires additional scenarios and adequate numerical evidence.

## 7. Execution and storage contract

The future runner prepares the plan without simulation by default. When enabled,
execute at most one new case per invocation, sequentially, and save it immediately.
Start with adaptation_on nominal, then adaptation_off nominal, followed by the
paired uncertainty cases. Reuse the nominal on case for the baseline check;
do not run an additional baseline simulation unnecessarily.

Save under Results/Robustness/afsmc_adaptation_ablation_v1/run_NNN, using separate
case MAT files and compact plan/results/diagnostic/comparison CSV files. Resume
only if saved provenance matches the current configuration and source hashes.
Retain failed cases and report the pause/resume path. Release each SimulationOutput
before the next invocation's new case; never accumulate raw outputs in a table or
run simulations in parallel. Keep original models and frozen gains untouched.

The implementation must distinguish completed, failed and pending cases. Do not
emit paired comparisons until both members are available. This contract reduces
resource exposure but does not guarantee an absolute memory or runtime bound.

## 8. Interpretation and next step

If adaptation_on helps in the uncertainty cases, that is evidence for adaptation
under those conditions. If it worsens nominal behavior, report the transient cost.
If the off mode fails, retain the failure as evidence rather than increasing its
gain. If both modes fail, examine feasibility and configuration before redesign.

Next: implement one resumable runner for this six-case specification, verify its
prepare-only path, and then execute the nominal adaptation_on case as the first
limited simulation. Extend to measured feedback only after this intervention is
verified and the results have been reviewed.
