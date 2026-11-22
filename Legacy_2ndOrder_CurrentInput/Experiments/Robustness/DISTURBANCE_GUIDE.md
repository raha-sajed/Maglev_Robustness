# External disturbance implementation guide

## Objective and model

Compare four frozen controllers on the same nominal direct-current Maglev mechanical plant under an additive vertical force:

`m*x_ddot = m*g - k*i^2/x^2 + F_d(t)`

Force is measured in newtons. Positive force increases the gap. Parameter uncertainty and measurement noise are intentionally absent from this campaign; their results answer different questions.

## Execution pipeline

1. `run_disturbance_campaign` loads the common configuration and validates required models and frozen parameter files.
2. `create_disturbance_run_folder` allocates the first available `nominal_force_v1/run_NNN` folder and creates `traces/` and `diagnostics/`.
3. Four two-second nominal simulations must match frozen baseline metrics before the force campaign starts. `false` performs only this gate; `true` continues to force cases.
4. `build_disturbance_scenarios` constructs 18 cases (three profiles, three magnitudes, two signs). There is no random seed variation in this deterministic experiment.
5. `run_robustness_batch` prepares and runs each controller/scenario combination, calculates metrics, preserves raw outputs and updates the recovery checkpoint.
6. `summarize_disturbance_campaign` groups the 72 result rows into 12 controller/profile rows. Final CSVs and campaign.mat are saved; completed indicates all combinations have been attempted, not that every gate passed.

## New or extended functions

| Function | Responsibility |
|---|---|
| run_disturbance_campaign | Entry point, nominal gate, campaign settings, output tables and metadata |
| build_disturbance_scenarios | Deterministic scenario table with actual plant parameters and force settings |
| calculate_disturbance_metrics | Actual-force validation, true-position rejection metrics, pre/tail tracking and sustained recovery |
| summarize_disturbance_campaign | Per-controller/profile gate counts and worst-case metrics |
| test_disturbance_infrastructure | Assertions covering force timing/sign, false-pass traps and unique output folders |
| create_disturbance_run_folder | Readable numbered folders without overwriting existing runs |
| run_robustness_batch (extended) | Dispatch disturbance metrics, retain per-case MAT outputs and force metadata, close models after errors |
| empty_result_row (extended) | Stable result schema including force, recovery and gate fields |

## Existing components reused

- `common_experiment_config`: nominal plant, controllers, solver settings, force magnitudes and safety limits.
- `validate_required_files` and `resolve_controller_file`: verify robustness models and a single active frozen parameter file per controller.
- `make_controller_sim_input`: loads nominal controller gains; actual plant parameters are supplied separately through plant_cfg.
- `scenario_to_plant_cfg`: encodes each scenario into the existing nine-element plant vector.
- `maglev_dynamics_robust`: implements nonlinear dynamics and the existing pulse, step and sine force modes.
- `calculate_common_metrics`: computes whole-run tracking, effort, safety, finiteness and time-completion checks.
- `compare_nominal_baselines`: checks the robustness-model copies against frozen controller baseline responses.

Controller gains and SLX model contents were not edited during this work.

## Frozen conditions

Initial gap 9 mm, velocity zero, reference 8 mm, current limit 0 to 1 A. Nominal checks last 2 seconds; force tests last 5 seconds. Solver is ode45, MaxStep 1e-3 s, RelTol 1e-8, AbsTol 1e-10.

Force starts at 1 second. Pulse ends at 1.2 seconds. Step remains active through the end. Sine is 5 Hz and ends at 3 seconds. Magnitudes are 2%, 5%, 10% of nominal weight: 0.01962, 0.04905, 0.0981 N, with both signs.

## Metrics and gate rules

Let `e = x - x_reference`, using the true logged plant position. Post-disturbance peak error is max(abs(e)); RMS is sqrt(integral(e^2)/duration); IAE is integral(abs(e)). These integrals use timestamps, avoiding bias from variable-step sample density. The post-disturbance interval is 1 to 5 seconds and includes recovery after pulse/sine removal.

Pre-disturbance error must remain within 0.05 mm over 0.8 to 1 second. Tail RMS and maximum error use 4.5 to 5 seconds; tail maximum must be at most 0.05 mm. The force log must match the requested waveform, excluding exact switching instants, and reach at least 99.9% of the requested peak.

Recovery is measured from pulse/sine removal or step onset. It begins at the first logged sample after the final band violation, followed by at least 0.2 seconds inside the 0.05 mm band through the end of the run. A zero value means the trajectory was already inside this band at the anchor; NaN means no recovery was observed. A finite recovery time can still fail if insufficient observation time remains.

The final gate additionally requires completion, finite signals, positive gap, position within 6 to 10 mm and applied current within 0 to 1 A. Every failed component is recorded in FailureReason. SimulationPass means execution and metric logging completed; it does not replace CommonGatePass.

## Verification and limits

Infrastructure tests check force timing and sign for all 18 scenarios, a valid settled response, rejection of persistent zero-mean oscillation, rejection of late recovery, rejection of missing force and preservation of earlier run folders.

The completed desktop campaign has 4/4 nominal baseline matches and 72/72 disturbance gates. SMC has the smallest peak and RMS errors in this specific nominal-plant force experiment. This does not establish superiority under parameter uncertainty, noise or combined conditions.

Whole-run rise/settling/overshoot fields describe the entire response and must not be interpreted as force recovery times. Whole-run current maxima and saturation include the initial transient. Current-squared effort is not electrical energy in joules. Near-zero numerical residuals are not sensor accuracy claims. Two opposite sine phases are deterministic cases, not independent statistical repetitions.

A named hardware testing standard, numerical solver-sensitivity certificate, noise robustness and combined-condition robustness have not been established. Numerical sensitivity should be assessed before making claims about very small errors or response-time precision.

## Data and version control

Final CSVs, the guide/protocol, Results/Disturbance/README.md and layout_migration.json are versioned. Raw MAT traces and campaign.mat are retained locally under the current ignore policy; frozen controller parameter MAT files are versioned through explicit exceptions. The local archive of incomplete attempts, checkpoints and the chat workspace are ignored.

The initial successful timestamped folder was reorganized into nominal_force_v1/run_001. CSV hashes were preserved; the old/new path mapping is in layout_migration.json. The next run uses run_002. Dates remain in campaign metadata instead of being the primary folder identity.
