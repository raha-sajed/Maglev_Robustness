# External disturbance campaign v1

This is a simulation comparison protocol for the current direct-current mechanical plant, not a claim of compliance with a named experimental standard. Controller gains, initial conditions and actuator limits are frozen.

## Conditions

- Nominal plant: m = 0.1 kg, k = 6.146e-4, g = 9.81 m/s^2.
- Initial gap 9 mm, initial velocity zero, fixed reference 8 mm.
- Applied current 0 to 1 A; same ode45 tolerances as the parameter campaign.
- Four 2-second nominal checks must pass against frozen reference results first.
- Disturbance runs last 5 seconds; force starts at 1 second.
- Pulse: 1 to 1.2 seconds. Step: remains applied to the end.
- Sine: 5 Hz, 1 to 3 seconds (ten complete cycles).
- Amplitudes: +/-2%, +/-5%, +/-10% of nominal weight (0.01962, 0.04905, 0.0981 N).
- Positive force increases the gap. Both sine phases are retained and must not be interpreted as statistically independent trials.
- 18 scenarios per controller, 72 disturbance simulations; no parameter uncertainty or measurement noise in this stage.

## Metrics and interpretation

The logged force waveform must match the requested profile, and its peak must reach at least 99.9% of the requested amplitude. Exact switching instants are excluded from waveform matching to accommodate left/right logging conventions. A missing or incorrect injection fails the gate.

Common safety limits remain 6 to 10 mm and 0 to 1 A. Report safety failures regardless of final recovery. The pre-disturbance interval 0.8 to 1 second must remain inside the +/-0.05 mm tracking band. Peak error, time-weighted RMS and IAE are calculated from disturbance onset onward using true position.

Tail RMS and maximum absolute error use the final 0.5 seconds. Maximum tail error must not exceed 0.05 mm; a small signed mean cannot conceal oscillation.

Recovery is measured from pulse/sine removal, or step onset for the persistent step. It is the first logged sample after the last band violation, with at least 0.2 seconds remaining in-band. NaN means recovery was not observed. Recovery values are limited by solver/logging resolution; do not report precision beyond that resolution. For sine cases, post-removal recovery and rejection during forcing are separate quantities.

The existing whole-run rise/settling/overshoot fields are retained for schema continuity, but must not be used as disturbance recovery metrics. Current squared integrals are effort proxies, not electrical energy in joules. A successful simulation alone is not a safety or tracking pass. Aggregate summaries include failed trajectories; interpret worst-case values together with gate counts.

## Execution in MATLAB R2022a

From the project root:

```matlab
addpath(fullfile(pwd,'Experiments','Robustness'));
test_disturbance_infrastructure();
campaign = run_disturbance_campaign(false); % Four nominal checks only
campaign = run_disturbance_campaign(true);  % Nominal checks, then 72 force cases
```

Each invocation writes a new numbered folder under Results/Disturbance/nominal_force_v1, such as run_001 or run_002. The run timestamp is recorded in campaign.mat. It contains nominal validation, frozen scenarios, final results, summary and campaign configuration; temporary checkpoints are under diagnostics/ and per-case simulation outputs are under traces/. Existing parameter and nominal result files are not overwritten. Checkpoints support diagnosis, not automatic resume. Keep the Git revision and MATLAB/Simulink versions with reported results. Do not tune controllers after inspecting this campaign without declaring a new comparison version.

## Validation status

Infrastructure assertions passed in MATLAB R2022a, including force sign/timing, rejection of missing injection, zero-mean oscillation and insufficient recovery duration. MATLAB Code Analyzer reported no findings for the seven new/changed code files. The initial separate batch process stalled during its first PID nominal simulation. The later desktop run completed; its verified outcomes are listed below.


## Completed desktop run

The user subsequently completed the campaign in MATLAB R2022a. The saved run Results/Disturbance/nominal_force_v1/run_001 contains 4/4 nominal matches, 72/72 completed disturbance cases and 72/72 passes for force injection, safety/tracking and recovery. The earlier stalled batch attempt remains incomplete and separate. See log.md for interpretation; do not infer an overall controller ranking from this nominal-plant force campaign.
