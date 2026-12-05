# Disturbance results

The active experiment is `nominal_force_v1`: pulse, step and 5 Hz sine forces on the nominal plant with frozen controllers. Each invocation allocates a new numbered run; it never overwrites earlier runs. The simulation date and software versions are stored inside campaign.mat.

Validated data: `nominal_force_v1/run_001/` (4 nominal matches and 72 disturbance passes).

- scenarios.csv: frozen experiment definitions.
- nominal_validation.csv: four frozen-baseline checks.
- all_results.csv: one row per controller/scenario combination.
- summary.csv: grouped comparison by controller and profile.
- campaign.mat: configuration, software versions, tables and completion state.
- traces/: 72 retained Simulink outputs for independent metric review.
- diagnostics/: incremental recovery checkpoints (ignored by Git).
- layout_migration.json: original folder name and hashes of unchanged CSVs.

`archive/` holds incomplete attempts and is ignored by Git. Large generated MAT files are retained locally; their existence alone does not mean a run is validated. Review campaign completion and gate flags before interpreting any new run.
