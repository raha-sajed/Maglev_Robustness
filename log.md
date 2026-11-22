# Maglev Robustness Study — Project Log

**Project Title:** Nonlinear and Intelligent Control of a Magnetic Levitation (Maglev) System: A Comparative Study of PID, LQI, SMC, and Adaptive Fuzzy-SMC Controllers  
**Author:** Raha Sajed  
**Institution:** K. N. Toosi 
**Supervisor:** Dr. Hamid Khaloozadeh
**Start Date:** 12 September 2026
**Last Updated:** 6 October 2026

---

## Table of Contents

1. [Project Overview](#1-project-overview)
2. [Phase 0: Project Setup](#2-phase-0-project-setup)
3. [Phase 1: Literature Review](#3-phase-1-literature-review)
4. [Phase 2: Mathematical Modeling and Analysis](#4-phase-2-mathematical-modeling-and-analysis)
5. [Controller Design and Nominal Validation](#5-phase-3-controller-design)
6. [Current Project Status](#6-current-project-status)
7. [Detailed Continuation Plan](#7-detailed-continuation-plan)
8. [References](#appendix-a-references)
9. [Reviewed Project Artifacts](#appendix-b-reviewed-project-artifacts)
10. [Reproducibility Record](#appendix-c-reproducibility-record)

---

## 1. Project Overview

### 1.1 Research Question

How do PID, LQI, SMC, and Adaptive Fuzzy-SMC compare in terms of tracking performance and robustness under parametric uncertainty, external disturbances, and measurement noise in a nonlinear and open-loop unstable Maglev system?

### 1.2 Preliminary Research Gaps

The literature review identified three directions requiring further systematic investigation:

1. **Simultaneous uncertainties:** Many studies evaluate mass variation, disturbance, or measurement noise separately rather than under a combined scenario.
2. **Systematic parameter tuning:** Advanced controllers often rely on trial-and-error tuning or application-specific parameter selection.
3. **Quantitative robustness comparison:** Robustness is frequently described qualitatively, while a normalized comparison index could support a fairer evaluation.

These gaps are preliminary and will be refined as the literature review expands.

### 1.3 Proposed Contributions

- Develop and validate a reproducible nonlinear Maglev model.
- Compare PID, LQI, SMC, and Adaptive Fuzzy-SMC under identical conditions.
- Define combined uncertainty scenarios involving parameter variation, disturbance, and noise.
- Investigate whether a normalized quantitative robustness index (QRI) can serve as a supplementary comparison metric, subject to validation.
- Estimate the Safe Operating Region of each controller.
- Provide a reproducible MATLAB/Simulink implementation.

### 1.4 Controller Roles

| Controller | Role in the Study |
|---|---|
| PID | Classical baseline controller |
| LQI | Optimal linear baseline with integral action |
| SMC | Nonlinear robust controller |
| Adaptive Fuzzy-SMC | Main intelligent/adaptive controller |

---

## 2. Phase 0: Project Setup

### 2.1 Directory Structure

```text
Maglev_Robustness/
├── Literature/
├── Model/
│   ├── init_params.m
│   ├── maglev_ode.m
│   ├── test_open_loop.m
│   ├── linearize_system.m
│   ├── check_controllability_observability.m
│   └── maglev_dynamics_simulink.m
├── Controllers/
│   ├── PID/
│   │   ├── design_pid_final.m
│   │   ├── setup_pid_simulation.m
│   │   ├── analyze_pid_nonlinear.m
│   │   ├── pid_final.mat
│   │   ├── pid_nominal_results.mat
│   │   ├── pid_simulink_nonlinear.slx
│   │   └── Archive/
│   ├── LQR/
│   │   ├── design_lqi.m
│   │   ├── validate_lqi_nonlinear.m
│   │   ├── analyze_lqi_nonlinear.m
│   │   ├── lqi_final.mat
│   │   ├── lqi_nominal_results.mat
│   │   ├── lqi_simulink_nonlinear.slx
│   │   └── Archive/
│   ├── SMC/
│   │   ├── design_smc.m
│   │   ├── setup_smc_simulation.m
│   │   ├── smc_controller_scalar.m
│   │   ├── analyze_smc_nonlinear.m
│   │   ├── verify_smc_stability.m
│   │   ├── SMC_STABILITY_PROOF.md
│   │   ├── smc_final.mat
│   │   ├── smc_nominal_results.mat
│   │   ├── smc_stability_report.mat
│   │   ├── smc_stability_summary.csv
│   │   ├── smc_stability_verification.png
│   │   └── SMC_simulink_nonlinear.slx
│   └── Adaptive_Fuzzy_SMC/
│       ├── AFSMC_DERIVATION.md
│       ├── design_afsmc.m
│       ├── afsmc_fuzzy_basis.m
│       ├── afsmc_controller_simulink.m
│       ├── setup_afsmc_simulation.m
│       ├── analyze_afsmc_nonlinear.m
│       ├── finalize_afsmc_nominal.m
│       ├── AFSMC_simulink_nonlinear.slx
│       ├── afsmc_final.mat
│       ├── afsmc_initial_design.mat
│       ├── afsmc_nominal_simulink_results.mat
│       ├── afsmc_nominal_summary.csv
│       └── Archive/
├── Experiments/
│   ├── rerun_pid_lqi_nominal.m
│   ├── pid_lqi_nominal_standardized_results.mat
│   ├── pid_lqi_nominal_standardized_comparison.csv
│   └── Robustness/
│       ├── common_experiment_config.m
│       ├── build_scenario_matrix.m
│       ├── scenario_to_plant_cfg.m
│       ├── maglev_dynamics_robust.m
│       ├── run_all_robustness_tests.m
│       ├── run_robustness_batch.m
│       ├── make_controller_sim_input.m
│       ├── calculate_common_metrics.m
│       ├── compare_nominal_baselines.m
│       ├── summarize_campaign.m
│       ├── pid_robustness.slx
│       ├── lqi_robustness.slx
│       ├── smc_robustness.slx
│       ├── afsmc_robustness.slx
│       ├── parameter_uncertainty_scenarios.csv
│       ├── parameter_uncertainty_all_results.csv
│       ├── parameter_uncertainty_summary.csv
│       └── parameter_uncertainty_campaign_results.mat
├── Results/
│   ├── PID/
│   ├── LQI/
│   ├── SMC/
│   └── AFSMC/
├── Report/
├── GUI/
├── Scripts/
└── PROJECT_LOG.md
```

Generated Simulink cache files such as `*.slxc` and `slprj/` are excluded from version control.

### 2.2 Tools

- MATLAB with:
  - Simulink
  - Control System Toolbox
  - Fuzzy Logic Toolbox
  - Optimization Toolbox
  - App Designer
- Git for version control

---

## 3. Phase 1: Literature Review

### 3.1 Literature Matrix

| ID | Paper | Year | Journal | Method |
|---:|---|---:|---|---|
| 1 | Self-Tuning Dual-Layer SMC | 2025 | IEEE TITS | Adaptive dual-layer SMC with a fuzzy-logic estimator |
| 2 | Adaptive Fuzzy Inversion | 2024 | Scientific Reports | Fuzzy model inversion with Lyapunov adaptation |
| 3 | Fuzzy Cooperative Control | 2023 | IEEE TFS | Adaptive fuzzy cooperative control with an FLS compensator |
| 4 | Fuzzy PID for Flywheel Rotor | 2026 | Scientific Reports | Optimized fuzzy PID with event-triggered update |
| 5 | TL-DRL for Maglev Control | 2026 | IEEE TASE | Deep reinforcement learning with transfer learning |
| 6 | FSMCF2NN + EKBF | 2023 | Engineering Applications of AI | Type-2 fuzzy neural network with an Extended Kalman–Bucy filter |
| 7 | DTASTC + RBF + PPF | 2025 | IEEE TIA | Adaptive super-twisting SMC with an RBF estimator |
| 8 | FATSMC + Regulated RNN | 2023 | Engineering Applications of AI | Fuzzy adaptive terminal SMC with RNN compensation |

### 3.2 Methodological Insights

- SMC-based methods are widely used because of their robustness against matched uncertainties.
- Fuzzy and neural methods are commonly introduced to reduce chattering, adapt controller gains, or compensate for uncertain dynamics.
- Data-driven methods can provide strong performance but may require significant training data and often lack conventional analytical stability guarantees.
- Adaptive Fuzzy-SMC is consistent with the intelligent-control focus of this project and will be treated as the principal advanced controller.

---

## 4. Phase 2: Mathematical Modeling and Analysis

### 4.1 Nonlinear Model

The vertical Maglev dynamics are modeled as:

$$
m\ddot{x} = mg - \frac{ki^2}{x^2}
$$

or:

$$
\ddot{x} = g - \frac{k}{m}\frac{i^2}{x^2}
$$

where:

- $m$ is the levitated mass in kg.
- $g$ is gravitational acceleration in m/s².
- $k$ is the electromagnetic-force constant.
- $i$ is coil current in A.
- $x$ is the air gap in m.

### 4.2 State-Space Representation

Define:

$$
x_1 = x, \qquad x_2 = \dot{x}
$$

Then:

$$
\dot{x}_1 = x_2
$$

$$
\dot{x}_2 = g - \frac{k}{m}\frac{i^2}{x_1^2}
$$

### 4.3 Equilibrium Point

At equilibrium, $\dot{x}_2 = 0$, so:

$$
i_0 = \sqrt{\frac{mgx_0^2}{k}}
$$

### 4.4 Nominal Parameters

| Parameter | Value | Unit |
|---|---:|---|
| $m$ | 0.1 | kg |
| $g$ | 9.81 | m/s² |
| $k$ | $6.146 \times 10^{-4}$ | N·m²/A² |
| $x_0$ | 0.008 | m |
| $i_0$ | Approximately 0.3196 | A |

### 4.5 Open-Loop Instability

**Simulation conditions:**

- Initial position: $x(0) = 9$ mm
- Equilibrium position: $x_0 = 8$ mm
- Initial velocity: $\dot{x}(0) = 0$
- Constant current: $i = i_0$
- Simulation duration: 3 s

**Results:**

- Final mathematical-model position: approximately 42.85 m
- Final velocity: approximately 28.99 m/s

The response diverges from equilibrium, confirming open-loop instability. The very large final values indicate that the mathematical model has left its physically meaningful operating range; they should be interpreted as evidence of divergence rather than as a physically realistic trajectory.

### 4.6 Linearization

Using perturbation variables around $(x_0, i_0)$, the linearized model is:

$$
\Delta\dot{x} = A\Delta x + B\Delta i
$$

with:

$$
A = \begin{bmatrix} 0 & 1 \\ 2g/x_0 & 0 \end{bmatrix}, \qquad
B = \begin{bmatrix} 0 \\ -2g/i_0 \end{bmatrix}
$$

Numerically:

$$
A = \begin{bmatrix} 0 & 1 \\ 2452.5 & 0 \end{bmatrix}, \qquad
B = \begin{bmatrix} 0 \\ -61.3862 \end{bmatrix}
$$

### 4.7 Eigenvalue Analysis

| Eigenvalue | Value | Interpretation |
|---|---:|---|
| $\lambda_1$ | $+49.5227$ | Unstable mode |
| $\lambda_2$ | $-49.5227$ | Stable mode |

The equilibrium has saddle-point behavior and is inherently unstable.

### 4.8 Controllability and Observability

With position as the measured output:

$$
C = \begin{bmatrix} 1 & 0 \end{bmatrix}, \qquad D = 0
$$

The controllability and observability tests produced:

```text
rank(Co) = 2
rank(Ob) = 2
```

Because the system has two states, the linearized model is fully controllable and fully observable. A pole-placement sanity check successfully placed the closed-loop poles at $-10$ and $-20$.

### 4.9 Phase 2 MATLAB Files

| File | Purpose |
|---|---|
| `Model/init_params.m` | Nominal plant and simulation parameters |
| `Model/maglev_ode.m` | Nonlinear ODE function |
| `Model/test_open_loop.m` | Open-loop instability demonstration |
| `Model/linearize_system.m` | Linearization and eigenvalue analysis |
| `Model/check_controllability_observability.m` | Controllability, observability, and pole-placement check |

---

## 5. Phase 3: Controller Design

### 5.1 PID as the Classical Baseline

PID was selected as the classical baseline. The controller was designed using the linearized model, but its final performance was evaluated on the nonlinear Simulink plant.

Because the linearized input is the current perturbation:

$$
\Delta i = i - i_0
$$

the physical current applied to the nonlinear plant was implemented as:

$$
i = i_0 + \Delta i_{\mathrm{PID}}
$$

The physical current was limited to:

$$
0 \leq i \leq 1\ \mathrm{A}
$$

### 5.2 Initial PID Investigations

Several preliminary designs were evaluated:

1. A low-bandwidth design failed to stabilize the plant.
2. A high-bandwidth design stabilized the linear model but produced excessive nonlinear overshoot.
3. Manual PID pole placement achieved the requested poles but produced an unsuitable transient response.
4. Filtered PID tuning, nonlinear validation, anti-windup, and derivative-filter adjustment were then used to obtain the final baseline.

These preliminary designs are retained in the PID archive for traceability but are not used to configure the final simulation.

### 5.3 Final PID Configuration

The filtered PID design used the following nominal tuning targets:

```text
Target bandwidth = 150 rad/s
Target phase margin = 80 degrees
```

The derivative-filter coefficient was subsequently selected through nonlinear validation. The final controller is:

| Parameter | Value |
|---|---:|
| $K_p$ | $-67.05852956$ |
| $K_i$ | $-408.99465046$ |
| $K_d$ | $-2.68710611$ |
| $N$ | 1000 |
| Anti-windup | Back-calculation |
| $K_b$ | 20 |
| Current limits | 0–1 A |
| PID integrator initial condition | 0 |
| PID filter initial condition | 0 |

The negative gains are consistent with the negative input coefficient of the linearized plant.

### 5.4 Standardized Nonlinear Simulink Validation

All final controller models use the same numerical solver settings:

```text
Solver = ode45 (Dormand-Prince)
Simulation time = 2 s
Maximum step size = 1e-3
Relative tolerance = 1e-8
Absolute tolerance = 1e-10
```

**Simulation conditions:**

- Initial position: 9 mm
- Reference position: 8 mm
- Initial velocity: 0 m/s
- Physical current limit: 0–1 A

**Standardized PID results:**

| Metric | Result |
|---|---:|
| Rise time | 0.0105543403 s |
| Settling time | 0.732571771 s |
| Overshoot | 9.84950341% |
| Steady-state position | 8.000021617 mm |
| Absolute steady-state error | $4.147107801\times10^{-5}$ mm |
| Maximum position | 9.000000000 mm |
| Minimum position | 7.901504966 mm |
| Steady-state current | 0.319616582 A |
| Maximum current | 1.000000000 A |
| Minimum current | 0.085913435 A |
| Saturation duration | 0.00133464606 s |
| RMS delta-current | 0.0242071477 A |
| Control energy | $1.171972001\times10^{-3}\ \mathrm{A^2s}$ |
| Absolute effort | $7.238254774\times10^{-3}\ \mathrm{A\,s}$ |
| RMSE | 0.1058330886 mm |
| MAE | 0.04429276738 mm |
| IAE | $8.858553475\times10^{-5}\ \mathrm{m\,s}$ |
| ISE | $2.240128529\times10^{-8}\ \mathrm{m^2\,s}$ |
| ITAE | $2.039007755\times10^{-5}\ \mathrm{m\,s^2}$ |

### 5.5 PID Interpretation

The final PID controller stabilizes the nonlinear plant and gives the fastest initial rise among the controllers evaluated so far. However, its settling time is the longest because of the oscillatory transient.

The actuator reaches the upper 1 A current limit for approximately 1.335 ms. PID also requires significantly more control energy than LQI and SMC during the nominal test. Its steady-state error remains negligible.

A solver-sensitivity check showed only small changes relative to the previously recorded PID response. Therefore, the controller design remains valid and the standardized results above are retained as the final nominal PID baseline.

PID has not yet been evaluated under parameter uncertainty, external disturbance, or measurement noise. No robustness conclusion is made at this stage.

### 5.6 Final PID Files

| File | Purpose |
|---|---|
| `Controllers/PID/design_pid_final.m` | Generate and verify the implemented PID |
| `Controllers/PID/set_default_pid.m` | Load the final validated parameters |
| `Controllers/PID/analyze_pid_nonlinear.m` | Calculate response, error, current, saturation, and effort metrics |
| `Controllers/PID/pid_final.mat` | Single source of final PID parameters |
| `Controllers/PID/pid_simulink_nonlinear.slx` | Nonlinear PID validation model |

Older designs and gain files are stored under `Controllers/PID/Archive/` and are not used by the final model.


### 5.7 LQI as the Optimal Linear Baseline

An LQI controller was designed as the optimal linear baseline. The controller was obtained by augmenting the linearized Maglev model with an integral state.

The augmented state is:

$$
x_a =
\begin{bmatrix}
\Delta x_1 \\
\Delta x_2 \\
z
\end{bmatrix}
$$

where:

$$
\Delta x_1 = x-x_0
$$

$$
\Delta x_2 = \dot{x}
$$

and the integral-state convention is:

$$
\dot{z}=x-x_{\mathrm{ref}}
$$

The LQI control law is:

$$
\Delta i=-K_{\mathrm{aug}}x_a
$$

The physical current applied to the nonlinear plant is:

$$
i=\operatorname{sat}(i_0+\Delta i,0,1)
$$

The nominal weighting matrices were selected as:

```matlab
Q = diag([1e4, 100, 1e6]);
R = 1;
```

The augmented model was fully controllable:

```text
Augmented controllability rank = 3 of 3
Augmented controllability check = PASS
```

The final LQI gains are:

```text
K1 = -219.6725879358
K2 = -10.3516697599
K3 = -1000.0000000000
```

The closed-loop poles of the augmented linear model are:

```text
-8.85 ± j4.59
-617.75
```

All closed-loop poles are in the open left half-plane:

```text
Closed-loop stability check = PASS
```

### 5.8 LQI Nominal Linear Validation

The nominal linear simulation used the same initial condition and reference as the PID baseline:

- Initial position: 9 mm
- Reference position: 8 mm
- Initial velocity: 0 m/s
- Integral-state initial condition: 0
- Simulation duration: 2 s
- Physical current limits: 0–1 A

The nominal linear results were:

| Metric | Result |
|---|---:|
| Rise time | 0.076384 s |
| Settling time | 0.525403 s |
| Overshoot | 16.2552% |
| Steady-state position | 8.000000 mm |
| Steady-state error | Approximately zero |
| Maximum position | 9.000000 mm |
| Minimum position | 7.837448 mm |
| Maximum current | 0.539288 A |
| Minimum current | 0.312841 A |
| Steady-state current | 0.319616 A |
| RMS delta-current | 0.006740 A |
| Control energy | $8.844655\times10^{-5}\ \mathrm{A^2s}$ |
| Saturation duration | 0 s |
| IAE | $8.223325\times10^{-5}\ \mathrm{m\,s}$ |
| ISE | $2.984754\times10^{-8}\ \mathrm{m^2\,s}$ |
| ITAE | $1.300283\times10^{-5}\ \mathrm{m\,s^2}$ |

The nominal linear LQI response was stable, had negligible steady-state error, and remained within the physical current limits.

### 5.9 Standardized LQI Nonlinear Simulink Validation

The final LQI controller was implemented in Simulink and validated on the same nonlinear plant and with the same standardized solver settings used for PID and SMC.

The Simulink architecture consists of:

- Nonlinear Maglev plant implemented using a MATLAB Function block.
- State vector $[x;\dot{x}]$ integrated using a continuous Integrator.
- Separate integral-state Integrator with initial condition $z(0)=0$.
- Gain blocks implementing $K_1$, $K_2$, and $K_3$.
- Current offset $i_0$.
- Physical current Saturation block with limits 0–1 A.

The nominal nonlinear conditions were:

```text
Initial position = 9.000000 mm
Nominal equilibrium position x0 = 8.000000 mm
Reference position = 8.000000 mm
Initial velocity = 0 m/s
Integral initial condition = 0
Simulation duration = 2 s
Current limits = [0, 1] A
```

The standardized nonlinear Simulink results were:

| Metric | Result |
|---|---:|
| Rise time | 0.0763222557 s |
| Settling time | 0.525291490 s |
| Overshoot | 16.235288% |
| Steady-state position | 7.999999882 mm |
| Absolute steady-state error | $1.179086758\times10^{-7}$ mm |
| Maximum position | 9.000000000 mm |
| Minimum position | 7.837647120 mm |
| Steady-state current | 0.319615775 A |
| Maximum current | 0.539288368 A |
| Minimum current | 0.312855187 A |
| Saturation duration | 0 s |
| RMS delta-current | 0.00659463496 A |
| Control energy | $8.697842052\times10^{-5}\ \mathrm{A^2s}$ |
| Absolute effort | $3.411333489\times10^{-3}\ \mathrm{A\,s}$ |
| RMSE | 0.1220827196 mm |
| MAE | 0.04107473879 mm |
| IAE | $8.214947757\times10^{-5}\ \mathrm{m\,s}$ |
| ISE | $2.980838083\times10^{-8}\ \mathrm{m^2\,s}$ |
| ITAE | $1.298695294\times10^{-5}\ \mathrm{m\,s^2}$ |

### 5.10 LQI Validation Interpretation

The nonlinear Simulink results closely match the nominal linear response and the independent nonlinear `ode45` validation.

```text
Nominal nonlinear LQI validation: PASS
Tracking performance: PASS
Closed-loop stability: PASS
Current-limit check: PASS
Linear/nonlinear agreement: PASS
Solver-sensitivity check: PASS
```

LQI has a faster settling response and substantially lower control effort than PID, but it has a slower rise and a larger overshoot. The maximum current remains below the 1 A actuator limit, so no saturation occurs.

The standardized solver rerun changed the previously recorded LQI metrics by less than 0.1% and did not change any design conclusion.

### 5.11 LQI Implementation Note

In the final Simulink model, the MATLAB Function block is used only for the nonlinear plant. It has two inputs and one output:

```text
Inputs:  x = [position; velocity], i_out
Output:  dx = [position_dot; velocity_dot]
```

The LQI controller is implemented externally using the `Gain_K1`, `Gain_K2`, `Gain_K3`, `Sum3`, `Sum1`, and `Saturation` blocks.

The plant MATLAB Function must not calculate or output `i_out`, `z_out`, or `e_out`. The saturated current `i_out` is sent to the plant and logged separately.

### 5.12 LQI Files

| File | Purpose |
|---|---|
| `Controllers/LQR/design_lqi.m` | LQI design and nominal linear validation |
| `Controllers/LQR/validate_lqi_nonlinear.m` | Independent nonlinear `ode45` validation |
| `Controllers/LQR/analyze_lqi_nonlinear.m` | Analysis of nonlinear Simulink results |
| `Controllers/LQR/lqi_simulink_nonlinear.slx` | Nonlinear Simulink LQI model |
| `Controllers/LQR/lqi_final.mat` | Final LQI gains and controller data |
| `Results/LQI/lqi_nominal_results.mat` | Nonlinear Simulink nominal results |


### 5.13 SMC Nonlinear Design

A nonlinear sliding-mode controller was designed directly from the current-input nonlinear Maglev model:

$$
\ddot{x}=g-\frac{k}{m}\frac{i^2}{x^2}
$$

The tracking error and sliding surface are defined as:

$$
e=x-x_{ref}
$$

$$
s=\dot{e}+\lambda e=v+\lambda(x-x_{ref})
$$

The boundary-layer reaching law is:

$$
\dot{s}=-\eta\operatorname{sat}\left(\frac{s}{\phi}\right)
$$

Solving the reaching law for the physical coil current gives:

$$
i_{cmd}=\sqrt{\max\left(0,\frac{mx^2}{k}
\left[g+\lambda v+\eta\operatorname{sat}\left(\frac{s}{\phi}\right)\right]\right)}
$$

The physical current is limited by an external Saturation block:

$$
i=\operatorname{sat}(i_{cmd},0,1)
$$

Unlike PID and LQI, the SMC law outputs physical current directly. No equilibrium-current offset is added after the controller.

The initial nominal SMC parameters are:

```text
lambda = 50
eta = 2
phi = 1e-4 m/s
```

A saturation boundary layer is used instead of an ideal sign function to reduce chattering.

### 5.14 Independent Nonlinear SMC Validation

The SMC was first validated using an independent nonlinear `ode45` simulation under the common nominal conditions.

The independent simulation produced approximately:

```text
Rise time = 0.04893 s
Settling time = 0.09203 s
Overshoot = approximately 0%
Maximum current = 0.39452 A
Minimum current = 0.31665 A
Saturation duration = 0 s
Control energy = 7.59e-5 A^2s
```

The response converged to the reference without measurable overshoot, and the sliding variable converged to the boundary layer.

### 5.15 SMC Simulink Implementation

The SMC Simulink model uses:

- A scalar-input MATLAB Function block for the SMC law.
- The same nonlinear plant used by PID and LQI.
- A continuous vector Integrator for $[x;v]$.
- A Demux for position and velocity feedback.
- An external physical-current Saturation block with limits 0–1 A.
- Logged signals `x_out`, `v_out`, `e_out`, `s_out`, `i_cmd_out`, and `i_out`.

The model passed the following internal signal-consistency checks:

```text
max|e-(x-x_ref)| = 0
max|s-(v+lambda*e)| = 0
max|i-sat(i_cmd)| = 0
```

### 5.16 Standardized SMC Nonlinear Simulink Validation

The final SMC model was evaluated using the same standardized solver, plant, reference, initial condition, current limits, and metric definitions used for PID and LQI.

| Metric | Result |
|---|---:|
| Rise time | 0.0489371366 s |
| Settling time | 0.0920263273 s |
| Overshoot | Approximately 0% |
| Steady-state position | 8.000000000 mm |
| Absolute steady-state error | Negligible |
| Maximum position | 9.000000000 mm |
| Minimum position | 8.000000000 mm |
| Sliding reaching time | 0.0249506617 s |
| Time inside boundary layer | 98.752512% |
| Maximum current command | 0.394521958 A |
| Minimum current command | 0.316650659 A |
| Maximum applied current | 0.394521958 A |
| Minimum applied current | 0.316650659 A |
| Saturation duration | 0 s |
| RMS physical current | 0.320328534 A |
| RMS delta-current | 0.00616075845 A |
| Control energy | $7.590988942\times10^{-5}\ \mathrm{A^2s}$ |
| Absolute effort | $1.377040192\times10^{-3}\ \mathrm{A\,s}$ |
| Current total variation | 0.08115185265 A |
| RMSE | 0.1035943620 mm |
| MAE | 0.01624891776 mm |
| IAE | $3.249783553\times10^{-5}\ \mathrm{m\,s}$ |
| ISE | $2.146358367\times10^{-8}\ \mathrm{m^2\,s}$ |
| ITAE | $7.540764914\times10^{-7}\ \mathrm{m\,s^2}$ |

The validation checks were:

```text
Finite signals: PASS
Tracking: PASS
Sliding condition: PASS
Current limits: PASS
Signal connections: PASS
Independent/Simulink agreement: PASS
```

### 5.17 SMC Interpretation

Under nominal conditions, SMC gives the shortest settling time, approximately zero overshoot, no actuator saturation, and the lowest applied control energy among the three controllers evaluated so far.

This result does not yet establish robustness. The nominal controller uses the exact plant parameters and directly available velocity. Parameter uncertainty, disturbances, noise, sampling effects, and practical chattering must be evaluated separately.

The current total-variation metric is retained as an initial chattering indicator, but it is not a formal robustness or hardware-feasibility measure.

### 5.18 Standardized Nominal Comparison

All three controllers were evaluated using identical numerical and physical conditions.

| Metric | PID | LQI | SMC |
|---|---:|---:|---:|
| Rise time (s) | 0.010554 | 0.076322 | 0.048937 |
| Settling time (s) | 0.732572 | 0.525291 | 0.092026 |
| Overshoot (%) | 9.8495 | 16.2353 | Approximately 0 |
| Steady-state error (mm) | $4.15\times10^{-5}$ | $1.18\times10^{-7}$ | Negligible |
| RMSE (mm) | 0.105833 | 0.122083 | 0.103594 |
| MAE (mm) | 0.044293 | 0.041075 | 0.016249 |
| IAE (m·s) | $8.86\times10^{-5}$ | $8.21\times10^{-5}$ | $3.25\times10^{-5}$ |
| ITAE (m·s²) | $2.04\times10^{-5}$ | $1.30\times10^{-5}$ | $7.54\times10^{-7}$ |
| Maximum current (A) | 1.000000 | 0.539288 | 0.394522 |
| Minimum current (A) | 0.085913 | 0.312855 | 0.316651 |
| Saturation duration (s) | 0.001335 | 0 | 0 |
| RMS delta-current (A) | 0.024207 | 0.006595 | 0.006161 |
| Control energy (A²·s) | $1.172\times10^{-3}$ | $8.698\times10^{-5}$ | $7.591\times10^{-5}$ |

Nominally, PID has the fastest rise but the longest settling time and highest control effort. LQI avoids saturation and reduces effort but has the largest overshoot. SMC provides the best nominal settling, overshoot, tracking-error indices, and control-energy performance.

No robustness ranking is made at this stage.

### 5.19 Formal SMC Lyapunov and Reaching Verification

After the nominal ODE and Simulink validations, the SMC was checked against
its analytical reaching law. The verification used:

```text
lambda = 50 s^-1
eta    = 2 m/s^2
phi    = 1e-4 m/s
```

The tracking error and sliding surface are:

$$
e=x-x_{\mathrm{ref}}
$$

$$
s=\dot e+\lambda e=v+\lambda e.
$$

For a constant reference,

$$
\dot s=\ddot{x}+\lambda v.
$$

The selected reaching law is:

$$
\dot s=-\eta\operatorname{sat}\left(\frac{s}{\phi}\right).
$$

Solving the nonlinear Maglev equation for the nonnegative current command
gives:

$$
i_{\mathrm{cmd}}=
\sqrt{
\frac{mx^2}{k}
\left[
g+\lambda v+
\eta\operatorname{sat}\left(\frac{s}{\phi}\right)
\right]
}.
$$

The physical current is:

$$
i=\operatorname{sat}(i_{\mathrm{cmd}},0,1).
$$

#### 5.19.1 Sliding-manifold dynamics

On the ideal sliding manifold, $s=0$, so:

$$
\dot e=-\lambda e.
$$

Therefore:

$$
e(t)=e(0)e^{-\lambda t}.
$$

Because $\lambda>0$, the tracking error is exponentially stable after the
trajectory reaches the sliding manifold.

#### 5.19.2 Lyapunov proof

Choose:

$$
V=\frac{1}{2}s^2.
$$

Then:

$$
\dot V=s\dot s
=-\eta s\operatorname{sat}\left(\frac{s}{\phi}\right).
$$

Outside the boundary layer, $|s|\geq\phi$, and:

$$
\dot V=-\eta|s|<0.
$$

Inside the boundary layer, $|s|<\phi$, and:

$$
\dot V=-\frac{\eta}{\phi}s^2\leq0.
$$

This establishes nominal convergence of the sliding variable, provided that
the square-root argument is nonnegative and actuator saturation does not
modify the derived reaching law.

#### 5.19.3 Reaching-time bound

The initial sliding variable is:

$$
s(0)=v(0)+\lambda[x(0)-x_{\mathrm{ref}}]
=50(0.009-0.008)
=0.05\ \mathrm{m/s}.
$$

The theoretical time required to enter the boundary layer satisfies:

$$
T_r\leq\frac{|s(0)|-\phi}{\eta}.
$$

For the final parameters:

$$
T_r\leq
\frac{0.05-0.0001}{2}
=0.02495\ \mathrm{s}.
$$

The numerical verification produced:

| Verification quantity | Result |
|---|---:|
| Initial $|s|$ | $5.000000000\times10^{-2}\ \mathrm{m/s}$ |
| Final $|s|$ | $4.499782410\times10^{-12}\ \mathrm{m/s}$ |
| Theoretical reaching-time upper bound | $0.02495000000\ \mathrm{s}$ |
| Measured reaching time | $0.02495021398\ \mathrm{s}$ |
| Reaching-law residual | $5.261144299\times10^{-15}\ \mathrm{m/s^2}$ |
| Maximum $\dot V$ outside the layer | $-2.009357118\times10^{-4}$ |
| Minimum current radicand | $0.1002676344\ \mathrm{A^2}$ |
| Current-command range | $0.316650650$ to $0.394521958\ \mathrm{A}$ |

The theoretical and measured reaching times differ by approximately
$2.14\times10^{-7}$ s, which is consistent with numerical solver resolution.
The reaching-law residual is at floating-point roundoff level.

```text
Nominal Lyapunov verification: PASS
Nominal reaching condition:   PASS
Input-radicand feasibility:   PASS
Current-limit feasibility:    PASS
```

The verification plot confirms:

- rapid convergence of $s$ into the boundary layer;
- monotonic decay of the Lyapunov function;
- nonpositive model-based $\dot V$;
- reaching-law residual at numerical precision.

### 5.20 Conservative Parametric-Uncertainty Certificate

The controller uses nominal parameters $m_n$, $k_n$, and $g_n$, while the
actual plant may contain $m_a$, $k_a$, and $g_a$. Define:

$$
\rho=
\frac{k_a/m_a}{k_n/m_n}
=\frac{k_a m_n}{m_a k_n}.
$$

When the nominal current command is applied to the uncertain plant, the
sliding dynamics can be written as:

$$
\dot s=
d-\rho\eta\operatorname{sat}\left(\frac{s}{\phi}\right),
$$

where:

$$
d=
g_a-\rho g_n+(1-\rho)\lambda v.
$$

If:

$$
\rho\geq\rho_{\min}>0,
\qquad
|d|\leq d_{\max},
$$

then, outside the boundary layer:

$$
\dot V
\leq
-|s|\left(\rho_{\min}\eta-d_{\max}\right).
$$

The sufficient robust-reaching condition is:

$$
\rho_{\min}\eta>d_{\max}.
$$

The robustness margin is:

$$
\mu=\rho_{\min}\eta-d_{\max}.
$$

#### 5.20.1 Declared preliminary envelope

The first conservative analytical study used:

| Quantity | Declared value |
|---|---:|
| Mass uncertainty | $\pm20\%$ |
| Magnetic-constant uncertainty | $\pm20\%$ |
| Gravity uncertainty | $0\%$ |
| Position envelope | $6$ to $10\ \mathrm{mm}$ |
| Velocity envelope | $\pm0.05\ \mathrm{m/s}$ |
| Required strict margin $\alpha$ | $0.2\ \mathrm{m/s^2}$ |

The corner analysis produced:

| Quantity | Result |
|---|---:|
| $\rho_{\min}$ | $0.666666667$ |
| $\rho_{\max}$ | $1.500000000$ |
| $d_{\max}$ | $6.155000000\ \mathrm{m/s^2}$ |
| Current $\eta$ | $2\ \mathrm{m/s^2}$ |
| Current robust margin $\mu$ | $-4.821666667\ \mathrm{m/s^2}$ |
| Required $\eta$ for $\alpha=0.2$ | $9.532500000\ \mathrm{m/s^2}$ |
| Maximum feasible $\eta$ in the envelope | $7.310000000\ \mathrm{m/s^2}$ |

Therefore:

```text
Current eta robust certificate: FAIL
Required eta feasible:          FAIL
```

This result does **not** invalidate the nominal SMC. It shows that the fixed
gain $\eta=2$ cannot formally certify the entire simultaneous $\pm20\%$
uncertainty envelope.

Blindly increasing $\eta$ is not acceptable. The square-root feasibility
condition requires:

$$
g+\lambda v+\eta\sigma\geq0,
\qquad -1\leq\sigma\leq1.
$$

At the worst declared lower corner:

$$
\eta\leq g-\lambda v_{\max}=7.31\ \mathrm{m/s^2}.
$$

The conservatively required gain, $9.5325\ \mathrm{m/s^2}$, exceeds this
limit. Consequently, no single fixed symmetric reaching gain can certify the
complete preliminary envelope without changing the controller structure or
narrowing the certified operating region.

Under the same state envelope, with equal simultaneous percentage bounds on
$m$ and $k$ and fixed gravity:

- the current $\eta=2$ has a zero-margin certificate up to approximately
  $\pm6.64\%$;
- with the selected strict margin $\alpha=0.2\ \mathrm{m/s^2}$, the
  certificate is approximately $\pm6.0\%$.

These percentages are analytical sufficient bounds, not measured failure
points. Simulations at larger uncertainties may still succeed but must not be
reported as formally guaranteed.

### 5.21 SMC Baseline Decision

The nominal SMC baseline is now frozen as:

```matlab
lambda = 50;
eta    = 2;
phi    = 1e-4;
```

The baseline will not be retuned solely to force a PASS for the preliminary
$\pm20\%$ certificate. It remains the fixed-gain nonlinear comparator for the
future robustness experiments.

The research interpretation is:

1. Nominal stability and reaching are analytically and numerically verified.
2. The current fixed-gain law has a limited conservative uncertainty
   certificate.
3. Wider uncertainty ranges will be treated as robustness experiments.
4. Adaptive Fuzzy-SMC will be designed to estimate or compensate the lumped
   uncertainty without requiring an infeasibly large fixed reaching gain.

### 5.22 Final SMC and Verification Files

| File | Status | Purpose |
|---|---|---|
| `Controllers/SMC/design_smc.m` | Active source | SMC design and independent nonlinear nominal validation |
| `Controllers/SMC/setup_smc_simulation.m` | Active source | Load final SMC parameters and initial conditions |
| `Controllers/SMC/smc_controller_scalar.m` | Active source/reference | Scalar MATLAB Function implementation for Simulink |
| `Controllers/SMC/analyze_smc_nonlinear.m` | Active source | Standardized Simulink analysis and consistency checks |
| `Controllers/SMC/SMC_simulink_nonlinear.slx` | Active model | Final nonlinear SMC Simulink model |
| `Controllers/SMC/smc_final.mat` | Generated baseline data | Final SMC parameters and independent validation trajectory |
| `Controllers/SMC/smc_nominal_results.mat` | Generated result | Standardized nonlinear Simulink result |
| `Controllers/SMC/verify_smc_stability.m` | Active verification | Lyapunov, reaching, uncertainty, and feasibility checks |
| `Controllers/SMC/SMC_STABILITY_PROOF.md` | Active documentation | Formal derivation and interpretation |
| `Controllers/SMC/smc_stability_report.mat` | Generated result | Complete verification report structure |
| `Controllers/SMC/smc_stability_summary.csv` | Generated result | Compact PASS/FAIL verification summary |
| `Controllers/SMC/smc_stability_verification.png` | Generated figure | Verification plots for $s$, $V$, $\dot V$, and residual |

---

### 5.23 Adaptive Fuzzy-SMC Design Choice

The principal intelligent controller was implemented as an **Adaptive Fuzzy
Approximator-Based Sliding Mode Controller**. The nonlinear analytical Maglev
plant remains unchanged. The fuzzy system does not replace the complete plant
model; it estimates a lumped matched-uncertainty term inside the SMC law.

This architecture differs from fuzzy-inversion control. In fuzzy inversion, a
fuzzy model of the electromagnetic acceleration surface is identified as a
function of current and gap and then inverted to obtain the required current.
In the present project, the nominal analytical inverse is retained and the
adaptive fuzzy system compensates residual parameter mismatch and matched
disturbance.

This choice preserves:

- the same nonlinear plant for PID, LQI, SMC, and AFSMC;
- direct comparability with the validated fixed-gain SMC;
- a compact Lyapunov-based adaptive structure;
- explicit current and radicand feasibility checks.

### 5.24 AFSMC Architecture

For a constant reference:

$$
e=x-x_{\mathrm{ref}},
\qquad
s=v+\lambda e.
$$

The selected sliding-surface gain is:

$$
\lambda=50\ \mathrm{s^{-1}}.
$$

The actual uncertain plant can be written as:

$$
\ddot x
=
g_a-\frac{k_a}{m_a}\frac{i^2}{x^2}+d_a(t).
$$

Using nominal parameters $m_n$, $k_n$, and $g_n$, define:

$$
\rho=
\frac{k_a/m_a}{k_n/m_n}.
$$

The nominal magnetic-acceleration command is:

$$
a_c
=
g_n+\lambda v+\hat\Delta
+k_s\operatorname{sat}\left(\frac{s}{\phi}\right).
$$

The current command is:

$$
i_{\mathrm{cmd}}
=
\sqrt{
\frac{m_nx^2}{k_n}a_c
}.
$$

The lumped uncertainty is approximated by:

$$
\hat\Delta=\hat\theta^\mathsf{T}\xi(e,s),
$$

where $\xi$ is a normalized nine-rule Takagi–Sugeno fuzzy basis.

#### 5.24.1 Fuzzy basis

The fuzzy approximator uses two normalized inputs:

```text
position error e
sliding variable s
```

Initial scaling:

```text
e_scale = 1e-3 m
s_scale = 5e-2 m/s
```

Each input has three Gaussian membership functions:

```text
Negative, Zero, Positive
centers = [-1, 0, 1]
sigma = 0.6
```

This gives a 3-by-3 rule base with nine adaptive consequent parameters.

#### 5.24.2 Adaptive law

The initial adaptive law is:

$$
\dot{\hat\theta}
=
\operatorname{Proj}
\left(
\hat\theta,\Gamma\xi s
\right),
$$

with:

```text
Gamma = 1000
theta_min = -6 m/s^2
theta_max =  8 m/s^2
```

Projection prevents parameter drift outside the declared feasible set. The
initial parameter vector is zero.

The residual robust term uses:

```text
k_s = 1 m/s^2
phi = 1e-4 m/s
```

This $k_s$ is distinct from the fixed-gain SMC parameter $\eta=2$.

#### 5.24.3 Lyapunov basis

Assume:

$$
\Delta
=
\theta^{*\mathsf{T}}\xi+\varepsilon,
\qquad
|\varepsilon|\leq\bar\varepsilon.
$$

With:

$$
\tilde\theta=\theta^*-\hat\theta,
$$

the uncertain sliding dynamics are:

$$
\dot s
=
\rho
\left[
\tilde\theta^\mathsf{T}\xi+\varepsilon
-k_s\operatorname{sat}\left(\frac{s}{\phi}\right)
\right].
$$

For constant $\rho>0$, use:

$$
V
=
\frac{1}{2\rho}s^2
+
\frac{1}{2}
\tilde\theta^\mathsf{T}
\Gamma^{-1}
\tilde\theta.
$$

The adaptation law cancels the parameter-error cross term. Outside the
boundary layer:

$$
\dot V
\leq
-\left(k_s-\bar\varepsilon\right)|s|.
$$

Therefore a sufficient condition is:

$$
k_s>\bar\varepsilon.
$$

Inside the boundary layer, the result is uniform ultimate boundedness with
the conservative bound:

$$
|s|
\leq
\frac{\phi\bar\varepsilon}{k_s}.
$$

The proof assumes positive gap, positive radicand, inactive current
saturation, bounded approximation error, and ideal parameters inside the
projection set.

### 5.25 Independent AFSMC Nonlinear Validation

The AFSMC was first implemented as an independent nonlinear `ode45`
simulation. This stage was completed before Simulink construction.

Common nominal conditions:

```text
x(0) = 9 mm
v(0) = 0 m/s
x_ref = 8 mm
simulation time = 2 s
current limits = [0, 1] A

solver = ode45
MaxStep = 1e-3
RelTol = 1e-8
AbsTol = 1e-10
```

Independent nominal results:

| Metric | Result |
|---|---:|
| Rise time | 0.0556914558 s |
| Settling time | 0.102882254 s |
| Overshoot | 0.0227527189% |
| Steady-state position | 7.999781057 mm |
| Absolute steady-state error | $2.189425841\times10^{-4}$ mm |
| Maximum position | 9.000000000 mm |
| Minimum position | 7.999772473 mm |
| Final $|s|$ | $1.091426805\times10^{-5}$ m/s |
| Reaching time | 0.0420347957 s |
| Estimated $\Delta$ range | 0 to 0.237974700 m/s² |
| Adaptive-parameter range | -0.000288155 to 0.487060007 m/s² |
| Final parameter-vector norm | 0.592287652 |
| Projection duration | 0 s |
| Maximum current | 0.377449695 A |
| Minimum current | 0.317961187 A |
| Saturation duration | 0 s |
| Minimum radicand | $1.010993165\times10^{-1}$ A² |
| Radicand-clip duration | 0 s |
| RMS delta-current | 0.00607799531 A |
| Control energy | $7.388405407\times10^{-5}$ A²·s |
| Absolute effort | $1.731424342\times10^{-3}$ A·s |
| Current total variation | 0.06127673961 A |
| RMSE | 0.1203335206 mm |
| MAE | 0.02090251333 mm |
| IAE | $4.180502666\times10^{-5}$ m·s |
| ISE | $2.896031237\times10^{-8}$ m²·s |
| ITAE | $1.564137940\times10^{-6}$ m·s² |

Validation:

```text
Finite signals:         PASS
Positive gap:           PASS
Tracking:               PASS
Sliding condition:      PASS
Applied current limits: PASS
Raw current limits:     PASS
Radicand feasibility:   PASS
Parameter bounds:       PASS
Overall nominal Gate:   PASS
```

### 5.26 AFSMC Simulink Implementation

The final AFSMC Simulink model contains two continuous state groups:

1. mechanical state $[x;v]$;
2. adaptive consequent vector $\hat\theta\in\mathbb{R}^9$.

The architecture uses:

- the same nonlinear plant used by the other controllers;
- a vector Integrator for $[x;v]$;
- a Demux for position and velocity;
- a dedicated AFSMC MATLAB Function block;
- a nine-dimensional `Theta_Integrator`;
- a 15-element controller-configuration vector;
- an external current Saturation block;
- Timeseries logging for all validation signals.

The functional controller outputs are:

```text
i_cmd      -> current Saturation -> nonlinear plant
theta_dot  -> Theta_Integrator -> theta_hat feedback
```

Diagnostic outputs are:

```text
e_out
s_out
delta_hat_out
radicand_out
projection_out
```

The acceleration-command diagnostic is terminated because it is not required
by the final analysis.

### 5.27 AFSMC Nonlinear Simulink Validation

The standardized nonlinear Simulink results were:

| Metric | Result |
|---|---:|
| Rise time | 0.0556960971 s |
| Settling time | 0.102882749 s |
| Overshoot | 0.0227527192% |
| Steady-state position | 7.999781057 mm |
| Absolute steady-state error | $2.189425554\times10^{-4}$ mm |
| Maximum position | 9.000000000 mm |
| Minimum position | 7.999772473 mm |
| Final $|s|$ | $1.091427939\times10^{-5}$ m/s |
| Reaching time | 0.0420358395 s |
| Estimated $\Delta$ range | 0 to 0.237955086 m/s² |
| Adaptive-parameter range | -0.000288155 to 0.487060007 m/s² |
| Final parameter-vector norm | 0.592287652 |
| Projection duration | 0 s |
| Maximum current | 0.377449695 A |
| Minimum current | 0.317962020 A |
| Saturation duration | 0 s |
| Minimum radicand | $1.010998464\times10^{-1}$ A² |
| Radicand-clip duration | 0 s |
| RMS delta-current | 0.00607806058 A |
| Control energy | $7.388564095\times10^{-5}$ A²·s |
| Absolute effort | $1.731359019\times10^{-3}$ A·s |
| Current total variation | 0.06118931376 A |
| RMSE | 0.1203310777 mm |
| MAE | 0.02090180209 mm |
| IAE | $4.180360417\times10^{-5}$ m·s |
| ISE | $2.895913650\times10^{-8}$ m²·s |
| ITAE | $1.564028232\times10^{-6}$ m·s² |

Signal consistency:

```text
max|e-(x-x_ref)|       = 0
max|s-(v+lambda*e)|    = 0
max|i-sat(i_cmd)|      = 0
max|DeltaHat-theta*xi| = 4.163336342e-17
```

Independent/Simulink differences:

```text
Maximum position difference = 9.995049840e-10 m
Maximum current difference  = 7.773910826e-08 A
Maximum theta difference    = 2.228029428e-10
```

Final validation:

```text
Finite signals:         PASS
Positive gap:           PASS
Tracking:               PASS
Sliding condition:      PASS
Applied current limits: PASS
Raw current limits:     PASS
Radicand feasibility:   PASS
Parameter bounds:       PASS
Signal connections:     PASS
ODE/Simulink agreement: PASS
Overall Simulink Gate:  PASS
```

The extremely small trajectory, current, and parameter differences confirm
that the Simulink model implements the same equations as the independent
`ode45` model.

### 5.28 AFSMC Baseline Freeze

After both nominal Gates passed, the controller was frozen:

```text
Independent nominal Gate: PASS
Simulink nominal Gate:    PASS
ODE/Simulink agreement:   PASS
```

The frozen parameter source is:

```text
Controllers/Adaptive_Fuzzy_SMC/afsmc_final.mat
```

The nominal summary is:

```text
Controllers/Adaptive_Fuzzy_SMC/afsmc_nominal_summary.csv
```

No PID, LQI, SMC, or AFSMC gain may be retuned during the common robustness
campaign unless the change is documented and the entire comparison is rerun.

### 5.29 Standardized Four-Controller Nominal Comparison

| Metric | PID | LQI | SMC | AFSMC |
|---|---:|---:|---:|---:|
| Rise time (s) | 0.010554 | 0.076322 | 0.048937 | 0.055696 |
| Settling time (s) | 0.732572 | 0.525291 | 0.092026 | 0.102883 |
| Overshoot (%) | 9.8495 | 16.2353 | Approximately 0 | 0.02275 |
| Steady-state error (mm) | $4.15\times10^{-5}$ | $1.18\times10^{-7}$ | Negligible | $2.19\times10^{-4}$ |
| RMSE (mm) | 0.105833 | 0.122083 | 0.103594 | 0.120331 |
| MAE (mm) | 0.044293 | 0.041075 | 0.016249 | 0.020902 |
| IAE (m·s) | $8.86\times10^{-5}$ | $8.21\times10^{-5}$ | $3.25\times10^{-5}$ | $4.18\times10^{-5}$ |
| ISE (m²·s) | $2.24\times10^{-8}$ | $2.98\times10^{-8}$ | $2.15\times10^{-8}$ | $2.90\times10^{-8}$ |
| ITAE (m·s²) | $2.04\times10^{-5}$ | $1.30\times10^{-5}$ | $7.54\times10^{-7}$ | $1.56\times10^{-6}$ |
| Maximum current (A) | 1.000000 | 0.539288 | 0.394522 | 0.377450 |
| Minimum current (A) | 0.085913 | 0.312855 | 0.316651 | 0.317962 |
| Saturation duration (s) | 0.001335 | 0 | 0 | 0 |
| RMS delta-current (A) | 0.024207 | 0.006595 | 0.006161 | 0.006078 |
| Control energy (A²·s) | $1.172\times10^{-3}$ | $8.698\times10^{-5}$ | $7.591\times10^{-5}$ | $7.389\times10^{-5}$ |
| Absolute effort (A·s) | $7.238\times10^{-3}$ | $3.411\times10^{-3}$ | $1.377\times10^{-3}$ | $1.731\times10^{-3}$ |
| Current total variation (A) | Not yet standardized | Not yet standardized | 0.08115 | 0.06119 |

Nominally, AFSMC is slightly slower than fixed-gain SMC and has somewhat
larger nominal tracking-error indices. It uses approximately 2.7% less
control energy and approximately 24.5% lower current total variation than
SMC. This tradeoff is acceptable at the nominal-design Gate because the main
purpose of adaptation is robustness under uncertainty, not nominal
performance dominance.

No robustness ranking is made from the nominal results.

### 5.30 Final AFSMC Files

Active controller sources:

```text
Controllers/Adaptive_Fuzzy_SMC/
├── AFSMC_DERIVATION.md
├── design_afsmc.m
├── afsmc_fuzzy_basis.m
├── afsmc_controller_simulink.m
├── setup_afsmc_simulation.m
├── analyze_afsmc_nonlinear.m
├── finalize_afsmc_nominal.m
├── AFSMC_simulink_nonlinear.slx
└── afsmc_final.mat
```

Nominal validation evidence:

```text
afsmc_initial_design.mat
afsmc_nominal_simulink_results.mat
afsmc_nominal_summary.csv
```

The validation evidence is not obsolete and must not be moved to `Archive/`.
It may be stored under `Results/AFSMC/Nominal/` after script paths are made
location-independent.

Only superseded controller code, incomplete models, or the incorrectly named
`AFSMC_simulink_nonlinearslx.slx` belong in `Archive/`.

---

## 6. Current Project Status

### 6.1 Common Parameter-Uncertainty Robustness Campaign

The first common robustness campaign has been completed. The purpose of this
stage was to compare the four frozen controllers under identical plant
parameter uncertainty without controller retuning.

#### 6.1.1 Shared parameterized plant

Four robustness-specific Simulink copies were created:

```text
pid_robustness.slx
lqi_robustness.slx
smc_robustness.slx
afsmc_robustness.slx
```

The controller implementation in each copy remains nominal and frozen. Only
the nonlinear plant receives the actual scenario parameters through the
fixed-layout vector `plant_cfg`.

The shared robustness plant is:

$$
\dot{x}_1=x_2,
$$

$$
\dot{x}_2=
g_{\mathrm{actual}}
-\frac{k_{\mathrm{actual}}}{m_{\mathrm{actual}}}
\frac{i^2}{x_{\mathrm{safe}}^2}
+\frac{F_d(t)}{m_{\mathrm{actual}}},
$$

with:

$$
x_{\mathrm{safe}}=\max(x,x_{\mathrm{floor}}).
$$

The controller never receives
$m_{\mathrm{actual}}$ or $k_{\mathrm{actual}}$. It continues to use the
frozen nominal model and gains.

The `plant_cfg` layout is:

```text
1  actual mass
2  actual gravity
3  actual magnetic constant
4  disturbance mode
5  disturbance amplitude
6  disturbance start time
7  disturbance end time
8  disturbance frequency
9  numerical position floor
```

The disturbance entries were zero throughout the present parameter-only
campaign.

#### 6.1.2 Common experiment and acceptance Gate

All tests used:

```text
x(0) = 9 mm
v(0) = 0 m/s
x_ref = 8 mm
simulation time = 2 s
current limits = [0, 1] A

solver = ode45
MaxStep = 1e-3
RelTol = 1e-8
AbsTol = 1e-10
```

A run passed the common Gate only when:

```text
simulation completed
all required signals were finite
gap remained positive
position remained inside [6, 10] mm
applied current remained inside [0, 1] A
absolute steady-state error was no greater than 0.05 mm
```

`SimulationPass` and `CommonGatePass` have different meanings.
`SimulationPass` records successful numerical execution; `CommonGatePass`
records physical and control-performance acceptance.

#### 6.1.3 Nominal-copy sanity Gate

Before applying uncertainty, all four robustness models reproduced their
frozen nominal baselines:

| Controller | Simulation | Common Gate | Nominal match |
|---|---:|---:|---:|
| PID | PASS | PASS | PASS |
| LQI | PASS | PASS | PASS |
| SMC | PASS | PASS | PASS |
| AFSMC | PASS | PASS | PASS |

The nominal-copy differences were approximately:

```text
rise-time difference       order 1e-11 s
settling-time difference   order 1e-10 s
maximum-current difference order 1e-10 A
IAE difference             order 1e-15 m*s
```

This Gate verified the robust-plant wiring, parameter loading, solver
configuration, signal logging, initial conditions, and controller freeze.

#### 6.1.4 Parameter-uncertainty scenario matrix

The scenario engine generated 25 cases:

```text
1 nominal case
8 mild cases      at +/-5%
8 moderate cases  at +/-10%
8 severe cases    at +/-20%
```

Each non-nominal tier contained:

```text
mass low
mass high
k low
k high
mass low and k low
mass low and k high
mass high and k low
mass high and k high
```

The campaign therefore executed:

```text
4 controllers x 25 scenarios = 100 simulations
```

All 100 simulations completed numerically. Ninety-three passed the common
Gate and seven failed it:

```text
SimulationPass = 100/100
CommonGatePass = 93/100
CommonGateFail = 7/100
```

#### 6.1.5 Dynamically repeated scenarios

The uncertain plant depends on the ratio $k/m$. When mass and magnetic
constant are multiplied by the same scale factor $\alpha$:

$$
\frac{k_{\mathrm{actual}}}{m_{\mathrm{actual}}}
=\frac{\alpha k_0}{\alpha m_0}
=\frac{k_0}{m_0}.
$$

Consequently, the following two cases at every tier reproduce the nominal
mechanical dynamics:

```text
M_LOW_K_LOW
M_HIGH_K_HIGH
```

They remain in the raw dataset for traceability, but they do not provide
independent robustness evidence. Results are therefore reported both in raw
form and after excluding these six dynamic duplicates per controller.

#### 6.1.6 Gate-pass results

Raw parameter-case results:

| Controller | Raw passes | Raw pass rate |
|---|---:|---:|
| PID | 23/24 | 95.8% |
| LQI | 24/24 | 100.0% |
| SMC | 20/24 | 83.3% |
| AFSMC | 22/24 | 91.7% |

Adjusted results after removing the six dynamic duplicates:

| Controller | Nontrivial passes | Overall adjusted rate | Mild | Moderate | Severe |
|---|---:|---:|---:|---:|---:|
| LQI | 18/18 | 100.0% | 100.0% | 100.0% | 100.0% |
| PID | 17/18 | 94.4% | 100.0% | 100.0% | 83.3% |
| AFSMC | 16/18 | 88.9% | 100.0% | 100.0% | 66.7% |
| SMC | 14/18 | 77.8% | 100.0% | 83.3% | 50.0% |

For fixed parameter uncertainty on the present direct-current nonlinear
mechanical model, the empirical ranking was:

```text
1  LQI
2  PID
3  Adaptive Fuzzy-SMC
4  fixed-gain SMC
```

This ranking is specific to the parameter grid and acceptance Gate. It is not
yet a ranking under external disturbance, measurement noise, actuator
dynamics, or hardware implementation effects.

#### 6.1.7 Failed cases and failure mechanisms

| Controller | Scenario | $m$ scale | $k$ scale | Principal failure |
|---|---|---:|---:|---|
| PID | `P020_M_HIGH_K_LOW` | 1.2 | 0.8 | Maximum position $10.02094$ mm exceeded the upper envelope |
| SMC | `P010_M_HIGH_K_LOW` | 1.1 | 0.9 | Position envelope and tracking failure |
| SMC | `P020_K_LOW` | 1.0 | 0.8 | Runaway position, tracking failure, and saturation |
| SMC | `P020_M_LOW_K_HIGH` | 0.8 | 1.2 | Nonpositive gap, envelope violation, and tracking failure |
| SMC | `P020_M_HIGH_K_LOW` | 1.2 | 0.8 | Severe runaway, envelope violation, tracking failure, and saturation |
| AFSMC | `P020_M_LOW_K_HIGH` | 0.8 | 1.2 | Minimum position $5.95887$ mm crossed the lower envelope |
| AFSMC | `P020_M_HIGH_K_LOW` | 1.2 | 0.8 | Maximum position $11.52550$ mm crossed the upper envelope |

The PID failure was marginal: its maximum position exceeded the declared
upper bound by approximately $0.02094$ mm while current and steady-state
tracking remained acceptable. The result is still classified as FAIL because
the acceptance Gate was frozen before examining the outcome.

The LQI passed all tested nontrivial parameter cases. Its integral action
removed constant tracking offsets without driving the actuator close to its
upper limit. This is an empirical grid result rather than a formal robust
stability proof.

The fixed-gain SMC failures are consistent with the earlier conservative
certificate. The nominal value $\eta=2$ passed nominal reaching verification
but did not certify the full simultaneous $\pm20\%$ envelope. The simulation
campaign now confirms this limitation.

AFSMC improved the nontrivial pass rate relative to fixed-gain SMC and avoided
the severe runaway behavior in most cases. Its two severe failures were
transient position-envelope violations with small final tracking errors rather
than complete loss of steady-state regulation.

#### 6.1.8 Physical interpretation of failed trajectories

For:

```text
m high, k low
```

the effective magnetic acceleration is weakened because:

$$
\rho=\frac{K_{\mathrm{scale}}}{M_{\mathrm{scale}}}<1.
$$

The gap therefore tends to increase. For:

```text
m low, k high
```

the magnetic action is strengthened and the gap tends to decrease.
The directions of all principal failures match these model expectations.

Any trajectory after $x\leq0$ or after a large physical-envelope violation
must not be interpreted as a realistic mechanical path. It only demonstrates
controller failure and departure from the valid range of the simplified
model. Very large post-failure SSE and RMSE values are retained for
traceability but must not be compared as ordinary physical performance
metrics.

### 6.2 Milestone Summary

| Work package | Status | Evidence |
|---|---|---|
| Project structure and parameter initialization | Complete | Reproducible folder structure and `init_params.m` |
| Nonlinear plant and equilibrium analysis | Complete | ODE, open-loop divergence, equilibrium current |
| Linearization, controllability, observability | Complete | Full-rank tests and unstable eigenvalue |
| PID baseline | Complete | Nonlinear Simulink validation and standardized metrics |
| LQI baseline | Complete | Linear, independent nonlinear, and Simulink validations |
| SMC nominal design | Complete | Independent nonlinear and Simulink validations |
| SMC Lyapunov/reaching proof | Complete | Analytical proof and numerical verification |
| Fixed-gain SMC $\pm20\%$ certificate | Not established | Negative robust margin and infeasible required gain |
| Adaptive Fuzzy-SMC nominal design | Complete | Derivation, ODE, Simulink, and baseline freeze |
| Robustness scenario engine | Complete | Shared plant, 25-case matrix, batch runner, and CSV/MAT export |
| Four-controller parameter-uncertainty comparison | Complete | 100/100 runs completed; 93 common-Gate passes |
| External-disturbance comparison | Campaign, selected-case solver sensitivity and plot review complete | 72/72 force gates; 24/24 sensitivity cases; six severe-case response plots reviewed |
| Measurement-noise comparison | Zero-noise measurement-path checks complete; noisy simulations not started | 4/4 ideal baseline matches; 4/4 common gates; sensor/estimator sensitivity and 30-seed Monte Carlo pending |
| QRI and Safe Operating Region | Not started | Depends on robustness dataset |
| GUI | Deferred | Optional after core technical results |
| Final report | In progress | Modeling and baseline sections can already be drafted |

Using the project execution checklist, the validated-work estimate is
approximately **47 of 70 tasks, or 67%**. This number is a planning indicator;
the technical Gate status is more important than the percentage.

### 6.3 Completed Checklist

- [x] Create reproducible project directory structure.
- [x] Define nominal plant parameters and equilibrium conditions.
- [x] Implement nonlinear ODE model.
- [x] Demonstrate open-loop instability.
- [x] Derive and verify the linearized model.
- [x] Verify controllability and observability.
- [x] Construct the common nonlinear Simulink plant.
- [x] Design and validate the final PID baseline.
- [x] Design and validate the final LQI baseline.
- [x] Separate $x_0$ from $x_{\mathrm{ref}}$ in the LQI implementation.
- [x] Standardize solver settings and nominal test conditions.
- [x] Rerun PID and LQI using the common solver configuration.
- [x] Design and validate the nonlinear SMC.
- [x] Verify SMC Simulink signal connections.
- [x] Complete the standardized nominal PID/LQI/SMC comparison.
- [x] Derive the SMC sliding-manifold dynamics.
- [x] Complete the nominal Lyapunov proof.
- [x] Verify theoretical and measured reaching time.
- [x] Check current-radicand and actuator feasibility.
- [x] Derive the conservative parametric-uncertainty condition.
- [x] Quantify the limitation of the fixed-gain SMC over the preliminary
  $\pm20\%$ envelope.
- [x] Derive the Adaptive Fuzzy-SMC architecture and Lyapunov argument.
- [x] Implement the normalized nine-rule fuzzy basis.
- [x] Complete independent nonlinear AFSMC validation.
- [x] Build and wire the AFSMC Simulink model.
- [x] Verify AFSMC signal consistency and ODE/Simulink agreement.
- [x] Freeze the final AFSMC nominal parameter set.
- [x] Build the shared parameterized robustness plant.
- [x] Create the 25-case parameter-uncertainty matrix.
- [x] Create four robustness-specific Simulink copies.
- [x] Verify nominal-copy equivalence for all four controllers.
- [x] Automate common metrics, run validation, and incremental export.
- [x] Complete all 100 parameter-uncertainty simulations.
- [x] Classify common-Gate failures and preserve failure reasons.
- [x] Report raw and dynamically adjusted robustness pass rates.

### 6.4 Current Technical Limitations

- The plant treats current as the direct control input.
- Coil resistance, inductance, voltage dynamics, driver bandwidth, and
  actuator delay are neglected.
- Sensor dynamics, quantization, and sampling have not been modeled.
- Velocity is taken directly from the simulation state.
- The 1 A current limit must eventually be linked to intended hardware or a
  cited experimental setup.
- The plant equation becomes singular as $x\rightarrow0$ and is not a
  contact-impact model.
- PID, LQI, SMC, and AFSMC have now been compared under fixed mass and
  magnetic-constant uncertainty up to $\pm20\%$.
- The parameter campaign is a finite simulation grid, not a formal robust
  stability proof for every point in a continuous uncertainty set.
- Equal scaling of mass and magnetic constant preserves $k/m$ and creates
  dynamic duplicates; raw and adjusted pass rates must both be reported.
- External-disturbance and measurement-noise robustness remain untested.
- The fixed-gain SMC does not have a formal certificate for simultaneous
  $\pm20\%$ mass and magnetic-constant uncertainty over the declared state
  envelope.
- Chattering has only been assessed using current total variation; frequency
  content, sampling effects, and noise sensitivity remain untested.
- AFSMC improved the nontrivial parameter-case pass rate relative to
  fixed-gain SMC, but failed two severe transient position-envelope cases.
- Post-failure trajectories after nonpositive gap or major envelope violation
  are mathematical continuations outside the model's physical validity range.
- QRI weights and normalization rules have not been frozen.
- Safe Operating Region rules have not yet been implemented.

### 6.5 Frozen Configuration Used for the Robustness Campaign

The following four-controller baseline configuration was held immutable
throughout the common parameter-uncertainty campaign:

```text
Plant:
  m = 0.1 kg
  g = 9.81 m/s^2
  k = 6.146e-4
  x0 = 8 mm
  i0 = 0.319615780 A
  current limits = [0, 1] A

Nominal experiment:
  x(0) = 9 mm
  v(0) = 0
  x_ref = 8 mm
  T = 2 s

Solver:
  ode45
  MaxStep = 1e-3
  RelTol = 1e-8
  AbsTol = 1e-10

SMC:
  lambda = 50
  eta = 2
  phi = 1e-4

AFSMC:
  lambda = 50
  residual gain k_s = 1
  phi = 1e-4
  Gamma = 1000
  fuzzy rules = 9
  theta projection = [-6, 8] m/s^2
```

Recommended project action:

```text
Git tag: baseline-pid-lqi-smc-afsmc-nominal-v1
```

The active `.m`, `.slx`, and parameter `.mat` files should remain committed and
tagged. Generated cache files must remain excluded.

---

## 7. Detailed Continuation Plan

### 7.1 Phase 4: Adaptive Fuzzy-SMC — Completed

The AFSMC work package is complete at the nominal-design Gate. Completed
deliverables are:

```text
AFSMC_DERIVATION.md
design_afsmc.m
afsmc_fuzzy_basis.m
afsmc_controller_simulink.m
setup_afsmc_simulation.m
analyze_afsmc_nonlinear.m
finalize_afsmc_nominal.m
AFSMC_simulink_nonlinear.slx
afsmc_final.mat
```

Completed checks:

```text
Independent nominal Gate: PASS
Simulink nominal Gate:    PASS
ODE/Simulink agreement:   PASS
Parameter boundedness:    PASS
Current feasibility:      PASS
Radicand feasibility:     PASS
```

The controller is frozen. The next engineering objective is not additional
nominal tuning; it is the common robustness campaign.

### 7.2 Phase 5: Robustness Scenario Specification — In Progress

All scenarios must be defined before running comparative experiments.
Controller-specific tuning after viewing robustness results is not allowed
unless the entire comparison is rerun and the retuning is documented.

#### 7.2.1 Parameter-uncertainty levels — Completed

The completed tiered plan was:

| Tier | Mass variation | Magnetic-constant variation | Purpose |
|---|---:|---:|---|
| Mild | $\pm5\%$ | $\pm5\%$ | Inside the approximate fixed-SMC certificate |
| Moderate | $\pm10\%$ | $\pm10\%$ | Outside the certificate; practical robustness test |
| Severe | $\pm20\%$ | $\pm20\%$ | Stress test |

The matrix tested separate and combined cases:

```text
m low,  k nominal
m high, k nominal
m nominal, k low
m nominal, k high
m low,  k low
m low,  k high
m high, k low
m high, k high
```

The results showed that the opposite corners were the most demanding:

```text
m high, k low  -> weak magnetic action relative to mass; gap tends to increase
m low, k high  -> strong magnetic action relative to mass; gap tends to decrease
```

The parameter campaign is complete. Its primary adjusted pass rates were:

```text
LQI   100.0%
PID    94.4%
AFSMC  88.9%
SMC    77.8%
```

#### 7.2.2 External disturbances

Define disturbance location and units explicitly. Recommended first choice:
an additive vertical force $F_d(t)$ in the mechanical equation:

$$
m\ddot x=
mg-\frac{ki^2}{x^2}+F_d(t).
$$

Required profiles:

1. finite-duration pulse;
2. step load;
3. sinusoidal disturbance.

Disturbance magnitudes must be reported both in newtons and as a percentage
of nominal weight $mg$.

#### 7.2.3 Measurement noise

Add noise to measured position, not to the true plant state:

$$
x_m=x+n_x.
$$

If velocity is estimated or numerically differentiated, the estimator and
filter must be identical for all controllers requiring velocity.

Required practices:

- state the noise distribution and standard deviation;
- use fixed random seeds;
- run multiple seeds rather than one trace;
- report both median and worst-case metrics;
- record filter delay and bandwidth.

Recommended initial Monte Carlo count:

```text
30 seeds per noise scenario
```

#### 7.2.4 Combined scenario

After separate tests, create one combined scenario containing:

- parameter uncertainty;
- external disturbance;
- measurement noise;
- current saturation.

Combined testing must not replace the separate experiments because separate
tests are needed to identify the source of degradation.

### 7.3 Phase 6: Batch Experiment Infrastructure — Core Complete

The parameter-campaign infrastructure now includes:

```text
Experiments/Robustness/
├── common_experiment_config.m
├── build_scenario_matrix.m
├── scenario_to_plant_cfg.m
├── maglev_dynamics_robust.m
├── run_all_robustness_tests.m
├── run_robustness_batch.m
├── make_controller_sim_input.m
├── calculate_common_metrics.m
├── compare_nominal_baselines.m
├── summarize_campaign.m
├── empty_result_row.m
├── validate_required_files.m
└── resolve_controller_file.m
```

Each experiment record must contain:

```text
controller
scenario_id
random_seed
plant parameters
disturbance parameters
noise parameters
solver settings
success/failure status
failure reason
all performance metrics
```

Implemented minimum run-validity checks:

- all signals finite;
- gap remains inside the declared physical envelope;
- no singularity or $x\leq0$;
- physical current remains in $[0,1]$ A;
- simulation reaches final time;
- logged signals have consistent timestamps;
- controller parameters remain bounded.

### 7.4 Phase 7: Common Evaluation Metrics — Core Implemented

The following raw metrics must be retained for every controller and scenario:

#### Tracking

- Rise time
- Settling time
- Overshoot
- Absolute steady-state error
- RMSE
- MAE
- IAE
- ISE
- ITAE

#### Control effort

- Maximum and minimum current
- RMS physical current
- RMS current perturbation
- Control energy
- Absolute control effort
- Saturation duration
- Current total variation

#### Safety and robustness

- Minimum and maximum position
- Time outside the declared position envelope
- Run completion
- Failure reason
- Recovery time after disturbance
- Maximum post-disturbance error
- Sliding-variable bound for SMC-based controllers
- Adaptive-parameter norm for AFSMC

Metric definitions and numerical integration rules must be shared by all
controllers. Variable-step trajectories must use time-weighted integrals.

The core tracking, effort, position, saturation, and run-validity metrics were
implemented for the parameter campaign. Disturbance recovery metrics and
noise-statistics aggregation remain to be added in their corresponding
campaign stages.

### 7.5 Phase 8: QRI and Safe Operating Region

QRI must be introduced only after raw metrics are finalized. The report must
always present raw metrics alongside any composite index.

Recommended sequence:

1. choose cost-type and benefit-type metrics;
2. define dimensionless normalization;
3. define weights before ranking controllers;
4. test ranking sensitivity to weight changes;
5. reject any QRI formulation that hides safety violations;
6. report confidence intervals for noisy scenarios.

The Safe Operating Region should be estimated on a grid of:

```text
mass variation
magnetic-constant variation
disturbance magnitude
noise standard deviation
initial-position offset
reference change
```

A run belongs to the Safe Operating Region only when all hard constraints and
tracking criteria pass.

### 7.6 Phase 9: Sensitivity and Ablation

Required SMC sensitivity study:

```text
lambda
eta
phi
```

Required AFSMC sensitivity/ablation study:

```text
adaptation rate Gamma
number of membership functions
projection/leakage/dead-zone setting
fuzzy estimator enabled/disabled
boundary-layer width
```

The ablation study must demonstrate whether the adaptive fuzzy component
provides measurable value beyond the fixed-gain SMC.

### 7.7 Phase 10: Reporting and Optional GUI

The report can already include finalized chapters on:

- plant modeling;
- equilibrium and open-loop instability;
- linearization;
- controllability and observability;
- PID;
- LQI;
- nominal SMC;
- SMC Lyapunov and reaching analysis;
- standardized nominal comparison.

The report can now include the parameter-uncertainty methodology, common Gate,
raw results, adjusted nontrivial pass rates, and failed-case interpretation.
The complete robustness chapter must still wait for disturbance and noise
experiments.

GUI development is optional and must not delay:

- AFSMC derivation;
- robustness experiments;
- statistical analysis;
- final report tables and figures.

### 7.8 Immediate Next Micro-Tasks

Execute in this exact order:

1. [ ] Commit and tag the frozen four-controller nominal baseline.
2. [x] Create one parameterized nonlinear plant for robustness experiments.
3. [x] Keep controller parameters nominal and immutable.
4. [x] Create `common_experiment_config.m`.
5. [x] Create `build_scenario_matrix.m`.
6. [x] Implement separate mass and magnetic-constant uncertainty cases.
7. [x] Run the mild $\pm5\%$ parameter campaign for all controllers.
8. [x] Run the moderate $\pm10\%$ campaign.
9. [x] Run the severe $\pm20\%$ campaign.
10. [x] Add and run pulse, step-load, and sinusoidal disturbances (72/72 gates passed).
11. [ ] Add measurement-noise Monte Carlo experiments.
12. [ ] Run the combined worst-case scenario.
13. [ ] Export a common long-format results table.
14. [ ] Estimate the Safe Operating Region.
15. [ ] Define QRI only after raw metrics and failure rules are frozen.

The next review task is therefore:

> Check sensitivity to the common sensor period and velocity-estimator time
> constant before freezing the noise-test configuration. All four controllers
> passed their initial zero-noise measurement-path checks; noisy simulations
> and combined-condition experiments have not started.

---

## Appendix A: References

1. Li, H.-W., et al. (2025). Self-Tuning Dual-Layer Sliding Mode Control of
   Electromagnetic Suspension System. *IEEE Transactions on Intelligent
   Transportation Systems*.
2. Jastrzębski, M., & Kabziński, J. (2024). Adaptive control of magnetic
   levitation system based on fuzzy inversion. *Scientific Reports*.
3. Sun, Y., et al. (2023). A Fuzzy-Logic-System-Based Cooperative Control for
   the Multielectromagnets Suspension System of Maglev Trains. *IEEE
   Transactions on Fuzzy Systems*.
4. Dong, W., et al. (2026). Simulation control analysis of a magnetic
   levitation flywheel rotor system based on a fuzzy PID control algorithm.
   *Scientific Reports*.
5. Wang, S.-M., et al. (2026). Transfer Learning-Based Deep Reinforcement
   Learning for Adaptive Control of Maglev Trains. *IEEE Transactions on
   Automation Science and Engineering*.
6. Abdollahzadeh, M., & Pourgholi, M. (2023). Adaptive fuzzy sliding mode
   control of magnetic levitation system based on Interval Type-2 Fuzzy Neural
   Network Identification with an Extended Kalman–Bucy filter. *Engineering
   Applications of Artificial Intelligence*.
7. Kumar, B., et al. (2025). Enhanced Position Tracking of Maglev Using
   Data-Driven Adaptive Control With Neural Network Disturbance Estimator.
   *IEEE Transactions on Industry Applications*.
8. Su, X., et al. (2023). Fuzzy adaptive terminal sliding mode control based on
   recurrent neural network compensation for a maglev system. *Engineering
   Applications of Artificial Intelligence*.

The bibliographic metadata above was carried forward from the existing
project log. DOI, volume, issue, page range, and final publication metadata
must be verified before thesis submission.

---

## Appendix B: Reviewed Project Artifacts

The following artifacts supplied during the project were reviewed while
preparing this update.

### B.1 Active PID artifacts

```text
design_pid_final.m
setup_pid_simulation.m
analyze_pid_nonlinear.m
pid_simulink_nonlinear.slx
pid_final.mat
pid_nominal_results.mat
```

### B.2 Active LQI artifacts

```text
design_lqi.m
validate_lqi_nonlinear.m
analyze_lqi_nonlinear.m
lqi_simulink_nonlinear.slx
lqi_final.mat
lqi_nominal_results.mat
lqi_nonlinear_validation.mat
lqi_nonlinear_validation_timeseries.csv
```

The historical `lqr_final.mat` file is not the active optimal baseline. The
active controller is LQI because integral action is part of the final design.
`lqr_final.mat` should remain archived for traceability.

### B.3 Active SMC artifacts

```text
design_smc.m
setup_smc_simulation.m
smc_controller_scalar.m
analyze_smc_nonlinear.m
SMC_simulink_nonlinear.slx
smc_final.mat
smc_nominal_results.mat
verify_smc_stability.m
SMC_STABILITY_PROOF.md
smc_stability_report.mat
smc_stability_summary.csv
smc_stability_verification.png
```

### B.4 Active AFSMC artifacts

```text
AFSMC_DERIVATION.md
design_afsmc.m
afsmc_fuzzy_basis.m
afsmc_controller_simulink.m
setup_afsmc_simulation.m
analyze_afsmc_nonlinear.m
finalize_afsmc_nominal.m
AFSMC_simulink_nonlinear.slx
afsmc_final.mat
afsmc_initial_design.mat
afsmc_nominal_simulink_results.mat
afsmc_nominal_summary.csv
```

The first nine items are active source/model/parameter artifacts. The final
three are nominal validation evidence and belong under Results rather than
Archive.

### B.5 Common-experiment artifacts

```text
rerun_pid_lqi_nominal.m
pid_lqi_nominal_standardized_results.mat
pid_lqi_nominal_standardized_comparison.csv

Experiments/Robustness/
├── common_experiment_config.m
├── build_scenario_matrix.m
├── scenario_to_plant_cfg.m
├── maglev_dynamics_robust.m
├── run_all_robustness_tests.m
├── run_robustness_batch.m
├── make_controller_sim_input.m
├── calculate_common_metrics.m
├── compare_nominal_baselines.m
├── summarize_campaign.m
├── empty_result_row.m
├── validate_required_files.m
├── resolve_controller_file.m
├── pid_robustness.slx
├── lqi_robustness.slx
├── smc_robustness.slx
├── afsmc_robustness.slx
├── parameter_uncertainty_scenarios.csv
├── parameter_uncertainty_scenarios.mat
├── nominal_sanity_all_controllers.csv
├── nominal_sanity_comparison.csv
├── nominal_sanity_all_controllers.mat
├── parameter_uncertainty_incremental.csv
├── parameter_uncertainty_all_results.csv
├── parameter_uncertainty_summary.csv
└── parameter_uncertainty_campaign_results.mat
```

The source scripts, robustness models, frozen scenario definitions, final
result tables, and campaign MAT file are active scientific artifacts. The
incremental CSV is a recovery/checkpoint artifact and may be retained with the
experiment record. Simulink cache files such as `*.slxc` are not scientific
results and should not be committed.

### B.6 Repository hygiene

- Keep one active copy of each final source file.
- Move superseded `.m`, `.mat`, and `.slx` files to the controller-specific
  `Archive/` directory.
- Do not archive generated scientific results that are used in the report;
  place them under `Results/`.
- Exclude `*.slxc`, `slprj/`, autosave files, and temporary MATLAB files from
  version control.
- Do not use `lqr_final.mat` to configure the final LQI model.
- Treat `pid_final.mat`, `lqi_final.mat`, `smc_final.mat`, and
  `afsmc_final.mat` as the controller parameter sources of truth.

---

## Appendix C: Reproducibility Record

### C.1 Common nominal experiment

```text
x(0) = 9 mm
v(0) = 0 m/s
x_ref = 8 mm
simulation time = 2 s
current limits = [0, 1] A
solver = ode45
MaxStep = 1e-3
RelTol = 1e-8
AbsTol = 1e-10
```

### C.2 Final nominal controller parameters

```text
PID:
  Kp = -67.05852956
  Ki = -408.99465046
  Kd = -2.68710611
  N  = 1000
  Kb = 20
  anti-windup = back-calculation

LQI:
  Q = diag([1e4, 100, 1e6])
  R = 1
  K = [-219.6725879358, -10.3516697599, -1000]
  z_dot = x - x_ref

SMC:
  lambda = 50
  eta = 2
  phi = 1e-4
  s = v + lambda*(x-x_ref)

AFSMC:
  lambda = 50
  residual gain k_s = 1
  phi = 1e-4
  Gamma = 1000
  e_scale = 1e-3 m
  s_scale = 5e-2 m/s
  Gaussian centers = [-1, 0, 1]
  Gaussian sigma = 0.6
  fuzzy rules = 9
  theta projection = [-6, 8] m/s^2
```

### C.3 Current technical Gate

```text
PID nominal baseline:       PASS
LQI nominal baseline:       PASS
SMC nominal baseline:       PASS
SMC Lyapunov verification:  PASS
SMC ±20% certificate:       NOT ESTABLISHED
AFSMC independent Gate:     PASS
AFSMC Simulink Gate:        PASS
AFSMC ODE/Simulink match:   PASS
Four-controller freeze:     COMPLETE
Robustness nominal sanity:  PASS FOR ALL FOUR CONTROLLERS
Parameter scenario matrix:  25 CASES COMPLETE
Parameter simulations:      100/100 COMPLETE
Parameter common Gate:      93/100 PASS

Adjusted nontrivial parameter-case pass rates:
  LQI:    18/18 = 100.0%
  PID:    17/18 = 94.4%
  AFSMC:  16/18 = 88.9%
  SMC:    14/18 = 77.8%

External disturbance:       72/72 FORCE GATES PASS
Solver sensitivity:         24/24 SELECTED CASES PASS (72 NEW RUNS)
Measurement noise:          NOT STARTED
Combined robustness case:   NOT STARTED
```

---

*End of Project Log — update after each controller-design, stability, and
robustness milestone.*

## 5 October 2026: External disturbance infrastructure

Added the v1 force campaign, scenario builder, rejection/recovery metrics, deterministic infrastructure checks, and protocol under Experiments/Robustness. The protocol defines 18 nominal-plant force cases per controller and 72 disturbance simulations. Results are stored separately under Results/Disturbance with per-case traces. Frozen controller gains and Simulink models were not edited. Infrastructure tests passed in MATLAB R2022a and Code Analyzer reported no findings. The numerical campaign is not verified: batch execution stopped making observable progress at the first PID nominal simulation. No new disturbance outcomes are claimed. Frozen controller MAT files are now explicitly allowed by .gitignore for reproducibility. See Experiments/Robustness/DISTURBANCE_PROTOCOL.md for execution and interpretation.


## Verified disturbance campaign: 5 October 2026

The user completed run_disturbance_campaign(true) in the existing MATLAB R2022a session. Verified saved tables under Results/Disturbance/nominal_force_v1/run_001: 4/4 frozen nominal matches and 72 unique controller/scenario combinations. All 72 passed simulation completion, actual force profile, pre-disturbance tracking, safety/tracking and recovery gates. There are 72 per-case MAT traces plus campaign.mat.

Worst post-disturbance peak error (mm), by pulse / step / sine:

| Controller | Pulse | Step | Sine |
|---|---:|---:|---:|
| PID | 0.356724 | 0.303493 | 0.310056 |
| LQI | 0.064429 | 0.064429 | 0.057007 |
| SMC | 0.000981 | 0.000981 | 0.000846 |
| AFSMC | 0.095875 | 0.095875 | 0.021733 |

SMC has the smallest peak and RMS errors in this nominal-plant force campaign. AFSMC has smaller sine error than LQI, but greater worst pulse/step peak error. No overall robustness ranking follows from this result; the parameter campaign and force campaign test different conditions. Recovery=0 means the trajectory is already inside the 0.05 mm acceptance band at the recovery anchor; it does not establish instantaneous convergence. Whole-run current peaks and saturation include the initial transient before force onset. Near-zero numerical residuals are not sensor accuracy claims.

Next: inspect retained response/force traces and numerical sensitivity before freezing the disturbance report, then implement a documented common measurement/velocity estimation path and noise Monte Carlo campaign.

## Disturbance layout review: 5 October 2026

Reorganized the verified force experiment as Results/Disturbance/nominal_force_v1/run_001. The original folder was 20261005_152536_654. All CSV contents were preserved byte-for-byte; layout_migration.json records their hashes. Per-case MAT files are under traces/, temporary checkpoints under diagnostics/, and the incomplete batch attempt under a local ignored archive/. Future invocations allocate run_002, run_003, etc.; dates remain in campaign metadata. Added a unique-folder preservation test, Results/Disturbance/README.md and DISTURBANCE_GUIDE.md. Numerical experiment conditions and metric definitions were not changed by this reorganization.


## Solver sensitivity verified: 6 October 2026

The user executed run_disturbance_solver_sensitivity(true) from the project root in MATLAB R2022a. Saved results were reviewed under Results/Disturbance/solver_sensitivity_v1/run_001. Six 10%-weight force scenarios (pulse, step, sine; both directions) were evaluated for all four frozen controllers. The 24 original results were reused as the baseline and 72 new simulations were completed. Each refinement has 24 passing common gates and 24 retained raw traces.

| Setting | MaxStep (s) | RelTol | AbsTol |
|---|---:|---:|---:|
| Original | 1e-3 | 1e-8 | 1e-10 |
| Half step | 5e-4 | 1e-8 | 1e-10 |
| Quarter step | 2.5e-4 | 1e-8 | 1e-10 |
| Tight tolerances | 2.5e-4 | 1e-9 | 1e-11 |

Acceptance requires preservation of the simulation and force/safety/tracking/recovery gates, peak and RMS differences within max(1% of the refined value, 1e-6 mm), and recovery-time differences within 2 ms. All 24 cases passed the half-to-quarter, quarter-to-tight and original-to-tight comparisons (6/6 for each controller).

Largest original-to-tight differences across the selected cases:

| Metric | Maximum absolute difference |
|---|---:|
| Post-disturbance peak error | 1.6297064e-5 mm |
| Post-disturbance RMS error | 3.2740713e-7 mm |
| Recovery time | 6.5352803e-4 s (0.654 ms) |

The output contains 96 projected result rows (24 original plus 72 refined), 96 pairwise comparison rows and a 24-row acceptance summary. Solver settings, selected scenarios and current input SHA-256 hashes are recorded alongside the results.

The original solver settings are retained: the selected cases satisfy the declared numerical-sensitivity limits. This is a refinement check for the tested scenarios and metrics, not a formal global error bound, a test of another solver family, or evidence of noise/combined-condition robustness. Very small steady-state residuals remain numerical simulation quantities.

Next single step: review disturbance response/force plots. Controller gains and Simulink models remain frozen.


## Disturbance plot review: 6 October 2026

Added and reviewed plot_disturbance_comparison.m using the retained raw traces. The six 10%-weight force scenarios (pulse, step and sine, both directions) show all four frozen controllers, covering 24 responses. The final figures are retained under Results/Disturbance/nominal_force_v1/run_001/figures/review_002; the earlier review_001 is preserved.

Each main figure contains three panels: applied force, signed position error and control current. Shared controller colors and axis limits support comparison across scenarios. The displayed interval is 0.8 to 5 s, so current plots exclude the initial transient. The position-error reference lines mark the +/-0.05 mm tracking band, not the plant safety limits. All six main figures were visually reviewed.

Absolute-error logarithmic plots are retained separately under details/. Their sharp downward notches occur when signed error crosses zero; the displayed 1e-6 mm floor prevents logarithms of zero and does not modify raw samples or metrics. Moving these plots out of the main figures makes the physical responses easier to interpret.

MATLAB R2022a generated six main and six supplementary plots in PNG and SVG formats. Code Analyzer reported no findings. The 24-row plot_checks.csv is identical between review_001 and review_002; checked trace peak errors match the saved campaign metrics within 1e-9 mm. No simulations were rerun for the layout correction, and controller gains, Simulink models and campaign data were unchanged.

Next single step: define the common measurement and velocity-estimation path, including noise injection, estimator initialization and fair controller inputs. Measurement-noise and combined-condition experiments have not started.


## Zero-noise measurement-path checks: 6 October 2026

Defined MEASUREMENT_PATH_DESIGN.md and implemented measurement_velocity_path.m. The helper prepares seeded position noise using a private random stream, samples position, initializes the estimator from the first measured position, and evaluates the continuous filtered differentiator dq/dt = (x_meas-q)/tau, v_hat = (x_meas-q)/tau. Its 11 isolated MATLAB unit tests passed. Native Simulink blocks implement the sensor and estimator in temporary experimental model copies; the helper itself is not embedded as a code-generation block.

Added independent run_lqi_measurement_sanity.m, run_smc_measurement_sanity.m, run_afsmc_measurement_sanity.m and run_pid_measurement_sanity.m. All controllers receive position sampled every 1 ms and held between sensor events. LQI, SMC and AFSMC use the same velocity estimator with candidate tau = 10 ms. PID retains its frozen derivative filter and receives no separate velocity estimate. The shared helper preparation schema includes tau in PID metadata, but PID does not use that setting.

The user executed all four runners in MATLAB R2022a. Reviewed all 16 saved CSV files under Results/Measurement/<controller>_zero_noise_v1/run_001. Each controller has one ideal-feedback result matching its retained baseline and one zero-noise measurement-path result passing the common completion, finite-state, gap/current envelope and final tracking gates. The three velocity-feedback controllers each passed seven diagnostic checks; PID passed six, including the measured-error identity.

| Controller | Whole-run RMSE (mm) | Absolute mean final error (mm) | Min current (A) | Max current (A) | Estimated saturation duration (s) |
|---|---:|---:|---:|---:|---:|
| PID | 0.10951763 | 0.0000270363 | 0 | 1 | 0.00318706 |
| LQI | 0.10446509 | 0.000000482200 | 0.16694400 | 0.53979659 | 0 |
| SMC | 0.10231854 | 0.00883869 | 0.26945040 | 0.39452196 | 0 |
| AFSMC | 0.11456731 | 0.00145153 | 0.29634211 | 0.37805942 | 0 |

The final-error gate is 0.05 mm. Whole-run RMSE includes the initial 9-to-8 mm transient. The final-error metric is the absolute time-weighted mean over the last 10% of the run, not a maximum-error bound. Saturation duration is the existing sampled-data trapezoidal estimate using the near-limit masks; PID reaching both current limits does not invalidate its passing gate. Small numerical residuals are not hardware sensor-accuracy claims. These outcomes do not establish a noise-robustness ranking.

The LQI runner initially assumed identical diagnostic time grids. Saved data showed 2001 discrete position samples and 2109 continuous estimator samples. Corrected the diagnostic lookup to reconstruct held position at estimator times and retain checks on continuous-state alignment. Rechecked the saved LQI traces without rerunning simulations: all seven checks passed. The later runners use the corrected handling.

Original controller models and frozen gain files remain unchanged. Temporary experimental models are removed after execution; raw traces and input/report MAT files remain local. Repeated runs allocate new run_NNN folders. The zero-noise sensor/estimator settings are still candidates, not final noise-test tuning.

Next single step: implement a common zero-noise sensitivity runner for tau = 5, 10 and 20 ms at a 1 ms sensor period, and sensor periods of 0.5 and 1 ms at the common 10 ms tau. PID participates in sensor-period checks only. Preserve all outcomes, including failures, and do not retune frozen controller gains. After this check, assess solver refinement with fixed sensor settings before starting the 30-seed noise campaign.


## Measurement-path follow-up and AFSMC review: recorded 7 October 2026

This entry updates the preceding next-step note using retained results and the
subsequent checks. The date is the documentation date, not a claim that every
simulation was executed on that date. Earlier progress tables are historical;
the status below supersedes their pending measurement-sensitivity items.

### Completed measurement experiments

The user executed run_measurement_path_sensitivity(true). All 14 measured cases
passed their common gates and diagnostic checks: four reference cases, three
tau_half cases, three tau_double cases and four sensor_half cases. PID participates
in sensor-period comparisons only; its EstimatorTau_s is NaN because the external
velocity estimator is not used. Results are retained under
Results/Measurement/path_sensitivity_v1/run_001.

The user then executed run_measurement_solver_sensitivity(true), with the sensor
period and estimator settings fixed. Common acceptance and numerical agreement
are separate decisions. The three refinement comparisons passed for PID and LQI,
but only one passed for SMC and none passed for AFSMC. Further diagnosis of SMC
and AFSMC also failed all three refinement comparisons for each controller.
These numerical-agreement failures remain open; later memory fixes and current
gate changes do not retrospectively convert them into passes. Saved results are
under Results/Measurement/solver_sensitivity_v1/run_001 and
Results/Measurement/solver_diagnosis_v1/run_001.

The feedback audit confirmed the logged sliding-variable identity and found
velocity-estimation errors large relative to the narrow sliding boundary layer.
The user completed run_velocity_feedback_isolation in four resumable measured
steps, using sampled position in both modes and changing only whether the
controller receives estimated or true velocity. Both modes passed their declared
gates for both controllers. Retained last-0.2-second error metrics are:

| Controller | Estimated-velocity tail RMS (mm) | True-velocity tail RMS (mm) | Estimated-velocity tail peak (mm) | True-velocity tail peak (mm) |
|---|---:|---:|---:|---:|
| SMC | 0.01759971 | 4.8654e-13 | 0.02990603 | 1.2993e-12 |
| AFSMC | 0.00852321 | 0.000217092 | 0.01694900 | 0.000217636 |

The approximately 39-fold reduction in AFSMC tail RMS supports the importance of
velocity feedback in these cases. True velocity is an ideal diagnostic input,
not a realizable replacement for a position-only sensor or a noise-robustness
certificate. Results are under Results/Measurement/velocity_isolation_v1/run_001.

### Continuous-output estimator candidate

Implemented and unit-tested a two-state continuous-output velocity estimator:
position_state_dot = velocity_hat + 2*omega*(measured_position-position_state),
velocity_hat_dot = omega^2*(measured_position-position_state). The controller
position input remains the sampled position. The helper's 10 isolated MATLAB
unit tests passed. Candidate checks use temporary SMC models and frozen gains.

The user executed the SMC candidate at omega = 200 and 400 rad/s. Both passed
their common gates and wiring checks, but neither improved the retained tail RMS
over the original first-order estimator:

| Estimator | Tail RMS error (mm) | Tail peak absolute error (mm) |
|---|---:|---:|
| First order | 0.01759971 | 0.02990603 |
| Continuous output, omega = 200 | 0.07093455 | 0.09975223 |
| Continuous output, omega = 400 | 0.02039384 | 0.03041913 |

The 400 rad/s candidate improves on 200 rad/s but is not accepted as an
improvement over the original. No corresponding AFSMC candidate experiment has
been completed. Results are under Results/Measurement/smc_continuous_estimator_v1,
with omega_400/run_001 separated from the original run_001. A wiring pass is not
an improvement certificate; the final-error mean can conceal oscillatory error.

### Timestamp-matching memory correction

An earlier diagnosis implementation created an all-pairs timestamp-distance
matrix. At 32,394 points, a single square double array requires about 7.82 GiB,
excluding temporary arrays. This contributed to a severe memory-pressure event
during the user's run. The diagnosis matcher was corrected first, and the later
isolation and candidate runners use linear timestamp storage. Resource behavior
must be considered independently of controller stability.

The following older runners have now also been corrected, one source file per
step:

- run_measurement_solver_sensitivity.m
- run_afsmc_measurement_sanity.m
- run_smc_measurement_sanity.m
- run_lqi_measurement_sanity.m
- run_pid_measurement_sanity.m
- run_measurement_path_sensitivity.m

The corrected matcher uses the sorted reference grid to bracket each query,
compares the preceding and following hits, and selects the nearer hit. Equal
distances select the first hit, matching the former min behavior. Identical grids
use direct indices. It requires finite, strictly increasing reference times and
does not interpolate signal values for the solver-hit check. Storage grows
linearly with the timestamp vectors instead of their pairwise product.

For each corrected runner, five small equivalence cases and a 33,000-point
timestamp check passed in MATLAB R2022a, and Code Analyzer reported no findings.
Saved-trace rechecks passed all seven diagnostics for each of AFSMC, SMC and LQI,
and all six for PID. The path-sensitivity checks were re-evaluated one saved trace
at a time for all 14 cases, matching the saved check labels and pass values; those
result files were not rewritten. The solver-sensitivity correction received
matcher and static checks, without a fresh campaign or a complete saved-campaign
recheck. Existing numerical-agreement failures remain unchanged.

These corrections affect post-simulation diagnostic lookup, not controller
equations, gains, solver settings or acceptance thresholds. They remove this
specific large-array allocation; they do not bound total Simulink memory usage
or the storage cost of arbitrarily large campaigns. No new plant simulations
were executed for these corrections.

### AFSMC design and acceptance review

The review found the main nominal inverse, adaptation sign and normalized fuzzy
basis consistent with the stated ideal-feedback derivation. After removing
comments and whitespace, the controller script embedded in both AFSMC SLX models
matched afsmc_controller_simulink.m. This checks code consistency, not every
model connection or physical modeling assumption.

The design remains conditional: the fuzzy approximation residual bound has not
been certified against k_s = 1 m/s^2, the stated ultimate sliding-variable bound
needs a complete argument, and the ideal-feedback proof does not directly cover
sampled position and estimated velocity. The current-input plant also omits coil
and current-loop dynamics. A matched-setting adaptation-on/off comparison is
needed to isolate the benefit of adaptation; fixed SMC uses a robust gain of 2,
while AFSMC uses 1. No universal AFSMC superiority is claimed.

In design_afsmc.m, raw_current_check was previously calculated but omitted from
overall_pass. It is now required for initial nominal acceptance and recorded as
afsmc_final.validation.raw_current_limits. The final Simulink analysis already
included this condition. Controller equations and gains were not changed.

The updated validation section was evaluated offline against the saved initial
ODE trace: it still passes, with raw current approximately 0.317961 to 0.377450 A.
Two synthetic checks requested 1.1 A and -0.1 A while keeping the applied current
clipped to the allowed range. The former gate would accept these checks; the
corrected gate rejects them. Code Analyzer reported no findings. The design
script was not rerun, and frozen gains or saved simulation traces were not
overwritten. Existing MAT files do not acquire the new validation field until
the design is intentionally regenerated.

The raw-current condition is an initial-design feasibility condition supporting
the unclipped control-law assumptions. Its failure alone is not proof of
instability. It is separate from solver refinement and does not impose a new
blanket no-saturation condition on all robustness experiments.

### Current scope and next step

The user now requires a GUI as part of the final deliverable, superseding earlier
optional-GUI wording. The GUI directory is currently empty. Before committing an
App Designer implementation, the existing *.mlapp ignore rule must be revised
for the intended GUI source. No ignore-rule change was made in this step.

Measurement-noise Monte Carlo, combined-condition experiments and final reporting
remain pending. The zero-noise estimator configuration has not been frozen for
noise testing. The GUI-inclusive planning estimate is approximately 55% complete
(50-60% range), with 90-150 focused hours remaining for a simulation-only delivery
including GUI. This is a scope-weighted planning estimate, not a measured progress
metric or a hardware-delivery commitment.

Next single step: review and tighten AFSMC_DERIVATION.md so that proved relations,
unverified assumptions and the scope of ideal-feedback claims are explicit.
Do not certify a fuzzy residual bound or measured-feedback stability without
supporting evidence. Then define a small matched-setting adaptation ablation
before launching further estimator tuning or a noise campaign.

## 2026-10-08 - Completed AFSMC adaptation ablation

Reviewed the six saved cases in
Results/Robustness/afsmc_adaptation_ablation_v1/run_003 without rerunning simulations.
The experiment uses true-state feedback and unchanged controller settings except
for gamma = 1000 (adaptation on) versus gamma = 0 (adaptation off).

| Scenario (mass scale, magnetic coefficient scale) | On RMSE (mm) | Off RMSE (mm) | On tail RMSE (mm) | Off tail RMSE (mm) | Common gates on/off |
| --- | ---: | ---: | ---: | ---: | --- |
| Nominal (1, 1) | 0.120331 | 0.125704 | 0.000218943 | 9.76121e-12 | Pass / Pass |
| Lower mass, higher coefficient (0.9, 1.1) | 0.214509 | 17.5572 | 0.00188039 | 29.1651 | Pass / Fail |
| Higher mass, lower coefficient (1.1, 0.9) | 0.301613 | 2912.21 | 0.00194371 | 6946.12 | Pass / Fail |

All six diagnostic checks sets pass, including zero compensation in off mode.
The nominal-on trace also matches the frozen baseline. With adaptation on, all
three scenarios satisfy common gates and raw-current feasibility. Nominal
adaptation slightly improves whole-run RMSE but leaves a small tail bias; off
mode approaches numerical zero in the nominal tail.

The lower-mass off case crosses the positive-gap boundary and activates the
numerical position floor. Metrics after leaving the physical domain must not be
interpreted as physical tracking performance. The higher-mass off case leaves
the position and velocity envelopes; raw current reaches approximately 2618.42 A,
while applied current is limited to 1 A. Its large errors describe a failed
simulation trajectory outside the intended operating envelope, not a validated
physical excursion. Applied-current limits passing does not imply raw-command
feasibility or successful tracking.

These matched-setting cases support a useful role for adaptation in the two
selected uncertain plants at the frozen robust gain k_s = 1. They do not prove
stability, universal robustness, superiority to the separately tuned fixed SMC,
or successful sampled/estimated-feedback operation. No controller gains were
changed during this review. Failed earlier runs remain local diagnostic records.
Next: inspect the failed traces for the first operating-envelope exit and define
an explicit invalid-domain stopping policy before further robustness campaigns.

### Position-envelope stop verification (run_004)

The user executed all six cases with the temporary-model position guard enabled.
Offline review of saved traces confirmed the lower-bound stop at
0.167624019169439 s and approximately 6 mm, and the upper-bound stop at
0.065113879648894 s and 10 mm. Both uncertain adaptation-off cases are recorded
as incomplete and fail common gates; all six diagnostic sets pass. Tail RMSE is
NaN for early stops because the specified final window was not reached. Their
partial-run RMSE must not be compared directly with full-duration RMSE.

The four successful cases remain complete and pass common gates; their whole-run
RMSE values match run_003 within 1e-8 mm. Nominal-on also matches the frozen
baseline. Raw-current feasibility passes up to the guarded stopping times; this
does not contradict the infeasible raw command later in the unguarded high-mass
trajectory. The guard stops at operating-envelope exit, not at a certified
physical-validity boundary, and is not a controller or a total-memory guarantee.
Only saved-data analysis was performed by the agent for this verification.

Guard verification is complete; no repetition of the six-case campaign is
needed. Next: document a decision on the measurement-feedback configuration
before any noise campaign, using the existing estimator and isolation results.

## 2026-10-09 - Defense scope, measurement decision and GUI

### Measurement-feedback candidate decision

The user ran run_smc_estimated_state_sanity.m with the continuous-output
estimator at 400 rad/s. This candidate supplies both estimated position and
estimated velocity to SMC, instead of held sampled position and estimated
velocity. The saved candidate is under
Results/Measurement/smc_estimated_state_v1/run_001.

| SMC input configuration | Tail RMSE (mm) | Tail peak absolute error (mm) |
| --- | ---: | ---: |
| Original first-order estimator, held position | 0.017600 | 0.029906 |
| Continuous-output estimator, held position, 400 rad/s | 0.020394 | 0.030419 |
| Continuous-output estimator, estimated position, 400 rad/s | 0.023521 | 0.033783 |

All five wiring and estimator diagnostics pass for the estimated-state case;
common operating gates and raw-current feasibility also pass. Tail RMSE is
approximately 15.3% higher and tail peak error 11.1% higher than the held-position
400 rad/s candidate. Supplying both estimated states therefore does not establish
an improvement. Neither continuous-output candidate replaces the original
measurement path as a validated configuration. A wiring pass does not resolve
the previous numerical-refinement failures or certify noise robustness.

The measurement branch remains a documented diagnostic investigation. Further
bandwidth sweeps and measurement-aware controller redesign are deferred for the
defense scope, unless the supervisor requires them. No controller equations or
frozen gains were changed by this decision.

### Defense-first scope decision

The supplied bachelor-project proposal was reviewed against the existing work.
The immediate delivery prioritizes the nonlinear plant model, controller design,
recorded comparisons, parameter uncertainty, force disturbances, and clear
documentation of assumptions and limitations. Publication-oriented novelty and
further estimator/controller development are deferred until after defense if
time permits. This is a working scope decision requiring supervisor agreement,
not a claim that the proposal has been formally signed off.

The GUI is required by the user. Recorded results and a prerecorded GUI
demonstration can support the defense without relying on heavy live simulations.
The current implementation models a current-input plant; it does not demonstrate
hardware operation or include a validated coil/current-loop implementation.
AFSMC benefits remain scenario-dependent, and ideal-feedback derivation claims
must retain their stated assumptions. No universal controller superiority or
global measured-feedback stability is claimed.

The earlier 55% estimate covered a broader research scope. For the revised
defense-first scope, the working estimates are approximately 75-85% of technical
proposal goals and 60-70% of the complete defense delivery, including reporting,
GUI and presentation preparation. These are approximate planning estimates,
not measured completion percentages; supervisor feedback may change the scope.

### Retained result organization

The failed AFSMC ablation attempts run_001 and run_002 were moved to
Results/Robustness/archive/afsmc_adaptation_ablation_v1. Their retained files were
checked for unchanged contents. The archive directory is excluded by .gitignore.
The completed unguarded run_003 and guarded run_004 remain in the active results
directory for comparison and interpretation. Archived failures are excluded from
the GUI dataset catalog.

### Defense dashboard implementation

GUI/maglev_gui.m now provides a programmatic MATLAB R2022a interface built with
uifigure. The GUI source is an ordinary tracked .m file, so the existing *.mlapp
ignore rule did not need modification. This supersedes the earlier note that
the GUI directory was empty.

The saved-results mode discovers supported result tables, filters controllers
and scenarios/settings, displays recorded metrics and loads matching saved
traces for position, true tracking error, applied current and velocity. Opening
or browsing saved results does not run Simulink. Legacy parameter-uncertainty
tables without retained per-case traces remain viewable as metrics; missing
traces are reported rather than reconstructed.

The separate single-nominal-run mode prepares one temporary model copy with
frozen controller parameters and ideal-state feedback. It retains a position
envelope stop, a 60-second simulator runtime limit and a 100,000-point cap per
workspace log. The timeout excludes loading/compilation and does not guarantee
total memory consumption. Source models are not edited. New runs are saved under
Results/GUI/nominal_v1/run_NNN with inputs, metadata, a trace, metrics and a nominal
baseline comparison. This new GUI execution path has not yet received end-to-end
runtime verification.

The viewer rejects MAT files or selected trace payloads over 128 MiB and reduces
each plotted signal to at most 6,000 display points. Recorded metrics are not
recomputed from reduced display arrays. Saved MAT traces are required locally
for plots and replay; CSV files alone do not package a complete demonstration.

### Ball and electromagnet playback

The Plant animation tab adds a schematic electromagnet and ball, with the gap
measured from the pole face to the ball surface. The scene displays saved
position, reference gap, tracking error, applied current, velocity and simulation
time. The selected controller can be replayed independently when multiple
controllers are plotted. Play/pause, reset, a time slider and 0.25x/1x/2x playback
speeds are available.

Playback interpolates the bounded display arrays one time instant at a time;
it does not rerun the plant, allocate pairwise timestamp matrices or change
recorded results. A fixed-spacing timer updates the scene. Playback stops when
changing traces, before a new simulation, when exporting an image and when the
window is closed or deleted. The schematic clips drawing positions outside its
display range while preserving the actual numeric gap and an explicit warning.
It is a saved simulation replay, not a physical apparatus or a real-time solver
visualization. The header background was also corrected for text contrast.

### Verification and remaining work

The user's screenshot confirms that the initial dashboard loads the saved
disturbance experiment, displays four controller traces and presents the recorded
metric table. The animation extension has passed MATLAB Code Analyzer with no
findings and a whitespace/diff check. No Persian comments or strings were added
to GUI source.

The read-only maglev_gui('check') path now includes playback checks for unequal,
nonuniform signal grids, interpolation, time clamping and unit conversion.
Its disturbance-duration assertion was corrected from two seconds to the
recorded five-second experiment duration. These newly added MATLAB runtime
checks have not yet been executed. Local MATLAB startup attempts stalled before
test execution and were interrupted; no new simulation was launched during GUI
implementation. The animation appearance, transport controls and timer cleanup
still require confirmation in the user's MATLAB session.

Next single step: verify saved-data animation in MATLAB without running a new
plant simulation. After that, confirm the defense scope with the supervisor and
prepare a representative demonstration, consolidated report and defense slides.
Measurement-noise robustness remains unverified and is not implied by the GUI.

## 2026-10-10 - Combined robustness pilot and verified comparison figures

### Scenario definition and guarded execution

Experiments/Robustness/build_combined_scenarios.m defines seven matched scenarios:
one nominal control, two parameter-only controls, two force-only controls and two
combined cases. The parameter pairs are mass -5% / magnetic coefficient +5% and
mass +5% / magnetic coefficient -5%. The combined cases pair these respectively
with negative and positive pulses of 0.04905 N, applied from 1 to 1.2 s. Pulse
magnitude is five percent of nominal weight and remains fixed across actual
masses. Every case uses ideal-state feedback, zero measurement noise, a
five-second duration and frozen controller parameters.

Experiments/Robustness/run_combined_campaign.m executes at most one new case per
invocation and supports resuming retained results. It uses temporary model copies,
a 6-10 mm position-envelope stop, a 60-second simulator runtime limit and a
100,000-point cap per workspace log. Loading and compilation are outside the
timeout; these controls do not guarantee total memory usage. No source model or
controller tuning was changed.

The user completed all 28 cases for PID, LQI, SMC and AFSMC under
Results/Combined/ideal_feedback_pilot_v1/run_001. All cases completed five seconds
and passed the recorded acceptance criteria. All four nominal controls also
passed their frozen-baseline comparisons. NominalMatchPass is NaN in nonnominal
cases because that check is not applicable. Acceptance covers this selected
pilot; it is not a general stability or measurement-noise robustness certificate.

### Disturbance metadata correction

Review identified five disturbance descriptor fields overwritten with NaN while
assembling result rows. The runner now preserves scenario metadata. Its repair
mode restored 140 missing descriptor values in the retained 28-case dataset from
the saved plan, with a local backup and consistency checks. The user successfully
executed the repair. Metrics, acceptance decisions and original execution input
hashes were preserved; no simulation was repeated. Historical input hashes were
not replaced with hashes of the subsequently corrected source.

### Matched analysis and interpretation

Experiments/Robustness/analyze_combined_campaign.m validates the original result
and plan CSV files, matches each combined case to its nominal, parameter-only and
force-only references, and generates tracking_comparison.csv and
effort_comparison.csv. The user executed the analysis successfully: 28 completed
cases, 28 accepted cases and eight matched combined comparisons. Analysis does
not load MAT traces or run simulations.

| Controller | Low mass / high coefficient / negative pulse: peak error (mm) | Recovery (s) | High mass / low coefficient / positive pulse: peak error (mm) | Recovery (s) |
| --- | ---: | ---: | ---: | ---: |
| PID | 0.167687 | 0.248757 | 0.190940 | 0.440456 |
| LQI | 0.031655 | 0 | 0.031796 | 0 |
| SMC | 0.001401 | 0 | 0.001549 | 0 |
| AFSMC | 0.530914 | 0.031673 | 0.172878 | 0 |

Peak absolute tracking error covers 1-5 s, beginning at pulse start. Recovery is
measured after pulse end at 1.2 s, using a +/-0.05 mm error band and a 0.2 s hold.
Zero recovery means the condition is met from pulse end; it does not mean zero
error or absence of a disturbance response. Whole-run RMS covers 0-5 s and also
includes the initial transient, so it must not substitute for post-start metrics.

SMC has the smallest combined-case post-start peak in these two scenarios. LQI
has similar peak errors in both scenarios. PID needs the longest recovery and
briefly saturates at 1 A, for approximately 1.321 and 1.348 ms. The other three
controllers have no recorded applied-current saturation. AFSMC recovers quickly
but has the largest combined peak in the low-mass case; passing acceptance does
not establish superiority in every performance metric.

Raw-command feasibility passes for SMC and AFSMC. It remains NaN for PID and LQI
because their raw-command logs are unavailable, rather than being interpreted
as a pass or failure. Maximum current and current-deviation integral cover the
whole run, including initialization. The latter is integral((i-i_nominal)^2 dt)
in A^2 s, not electrical energy in joules. Differences against matched references
are descriptive comparisons, not an additive decomposition of nonlinear effects.

### Figure export and verification

Experiments/Robustness/plot_combined_comparison.m reuses the validated CSV
analysis and exports three PNG/PDF pairs: tracking_metrics, recovery_metrics and
current_metrics. The user executed it successfully; outputs are under
Results/Combined/ideal_feedback_pilot_v1/run_001/figures/review_001. The agent
inspected all three PNG files and confirmed readable labels, displayed numeric
values and shared limits across paired tracking/recovery scenario panels. PDFs
were exported successfully but were not separately rendered for visual review.
No simulation or MAT-trace loading occurred, and original result tables were
unchanged. Comparison tables saved: 0 is expected in the plotting invocation.

Both analysis and plotting source passed MATLAB Code Analyzer without findings;
the user's executions now confirm their runtime paths on the retained dataset.
The figures summarize metrics rather than reconstructing time-domain responses.
Source code, CSV tables and selected report figures may be tracked; retained MAT
traces, checkpoints and analysis MAT files remain local under existing ignore
rules and are still needed for saved-trace replay.

### Current scope and remaining work

The combined ideal-feedback pilot is complete, analyzed and plotted. This adds
defense evidence for simultaneous mild parameter uncertainty and a force pulse,
without changing the earlier measurement-feedback limitations or closing the
pending GUI animation verification. No new completion-percentage estimate is
assigned solely from this campaign.

Next: consolidate a short supervisor-facing summary of completed objectives,
controller tradeoffs and remaining limitations, and agree whether a small,
guarded measurement-noise pilot is required for defense. A full noise campaign,
measurement-aware redesign and publication-oriented novelty remain outside the
verified results reported here. GUI replay confirmation, the final report and
defense slides are still pending.

## 2026-10-11 - GUI recorded metrics and single nominal execution

GUI/maglev_gui.m now displays recorded acceptance, post-start peak error,
recovery delay, tail errors and saturation duration when those columns exist.
Equivalent saved tail-metric names are mapped consistently without recalculation.
The selected scenario/setting is shown above the plots, with full paths and
identifiers available as tooltips. Initial selection prefers the combined pilot;
refresh retains the selected experiment when it still exists.

The user executed a single nominal LQI case from the GUI and exported a dashboard
showing the Plant animation tab at the final recorded time. The retained result
under Results/GUI/nominal_v1/run_001 completed 0-2 s, passed common operating gates
and passed its frozen nominal comparison (NominalMatchPass = 1). Whole-run tracking
RMS is 0.122083 mm; final gap is approximately 8 mm and equilibrium current is
approximately 0.319616 A. This verifies one nominal GUI execution and a rendered
saved-data animation frame, not every controller, transport control or cleanup
path. GUI adapter checks and remaining usability verification are still pending.

For this nominal GUI run, post-disturbance metrics are inapplicable because no
force pulse occurs. The common-metric execution path did not calculate the tail
RMS/peak fields, so those remain NaN rather than representing failed tracking.
Clearer distinction between unavailable and inapplicable metrics remains a GUI
presentation task. Play replays retained data; Run executes a new simulation.

## 2026-10-12 - EKF implementation, offline validation and Q-screen decision

### Supervisor feedback and estimator scope

The supervisor advised that differentiation is sensitive to measurement noise,
suggested Kalman estimation and emphasized the GUI. The user chose to pursue
Kalman estimation and GUI completion. A two-state EKF was selected to use the
existing nonlinear current-input plant model; mass/force estimation, hardware
implementation and replacement of controller gains were not included.

Experiments/Robustness/maglev_ekf.m implements explicit-state initialization and
sampled prediction/correction for [gap; velocity]. Inputs are measured position
and the applied current from the previous sample interval. True velocity is not
an estimator input. The mean prediction uses RK4 and its analytic discrete
Jacobian. Continuous white-acceleration diffusion is discretized using a frozen
local Jacobian and a fixed 4-by-4 Van Loan matrix exponential; the correction
uses Joseph covariance form. Covariance/domain failures are reported without
silent clipping, resets or regularization.

Provisional settings are Ts = 1 ms, position measurement standard deviation
5 um (R = (5e-6 m)^2), and acceleration diffusion q = 1e-4 m^2/s^3. The initial
prior is [9 mm; 0 m/s], with standard deviations 0.1 mm and 0.01 m/s before the
first measurement correction. q is a continuous diffusion intensity, not an
acceleration variance per sample. These settings were candidates, not validated
sensor specifications or final tuning.

The user ran maglev_ekf('check'): all six core checks passed, with no simulation
or trace loading. Checks cover equilibrium/timing, the discrete Jacobian,
determinism, measurement correction, covariance positivity and invalid inputs.
Independent numerical checks also passed. These checks establish implementation
behavior, not estimation performance or closed-loop stability. The agent's
bounded core Code Analyzer attempt timed out; the user's core runtime check did
complete successfully.

### Nominal saved-trace pilot and figures

Experiments/Robustness/run_ekf_saved_trace_pilot.m evaluates 0-2 s of the retained
ideal-feedback nominal LQI trace, with 2001 sensor samples. It compares EKF,
the existing first-order differentiator (tau = 10 ms) and backward difference.
Each method receives the same measured position; true velocity is used only for
scoring. Position/velocity truth is interpolated from the recorded signals, and
previous sampled applied current is held across each EKF interval. This replay
approximation and synthetic sensor noise do not reproduce a noisy closed loop.

The user completed zero-noise and 5-um noise cases with seed 1 under
Results/Measurement/ekf_saved_trace_pilot_v1/run_001. The positive EKF R remains
unchanged in the zero-noise diagnostic. Whole-window scores cover 0.001-2 s,
excluding t=0 for every method because backward difference is unavailable there;
tail scores cover 1.5-2 s. RMS is time-weighted. First-order and backward-difference
position values remain the measured position, not a separate position estimate.

| Noise | Method | Position RMS (mm) | Velocity RMS (mm/s) | Tail velocity RMS (mm/s) |
| --- | --- | ---: | ---: | ---: |
| Zero | EKF | 0.000180 | 0.148779 | 2.987e-8 |
| Zero | First order | 0 | 0.779069 | 1.032e-6 |
| Zero | Backward difference | 0 | 0.076318 | 3.728e-8 |
| 5 um | EKF | 0.002596 | 0.443673 | 0.412446 |
| 5 um | First order | 0.005136 | 0.944771 | 0.534888 |
| 5 um | Backward difference | 0.005136 | 7.256898 | 7.455082 |

All reported computational checks passed, including finite estimates,
positive covariance diagonals, finite innovations and the estimated gap range.
Core covariance checks also reject invalid full matrices during each update.
Processing took approximately 0.46-0.51 s per 2001-sample case on the user's
session; this is offline execution timing, not hardware real-time certification.
At seed 1, EKF reduces whole-window velocity RMS by approximately 53% versus the
first-order filter. It does not outperform backward difference in zero-noise
whole-window velocity RMS, and retains an initial transient error.

Experiments/Robustness/plot_ekf_saved_trace_pilot.m exports zero-noise, noisy and
RMS-comparison figures under the pilot's figures/review_001 directory. The user
completed all six metric reproduction checks; maximum differences are at most
approximately 3.6e-14, consistent with numeric rounding. The agent inspected all
three PNGs for readability and transient/tail presentation. PDFs were exported
but not separately rendered. No estimator rerun or simulation occurred.

### Five-seed nominal repeatability check

Experiments/Robustness/run_ekf_seed_check.m fixes all estimator settings and the
5-um noise level, using seeds 1-5 on the same nominal trajectory. Seed 1 was
reused from the pilot; each subsequent invocation evaluated at most one new
seed. In every seed, all three methods received the same measurement realization.
Results are under Results/Measurement/ekf_seed_check_v1/run_001.

An initial identifier-type bug caused a logical-scalar comparison error after
seed 2 had already been saved. Text normalization and a string-format plan fixed
the issue. The read-only estimator recheck mode recovered both saved results
without recomputation; original checkpoint files and execution hashes were
preserved. Compatibility permits only the specifically identified former runner
hash while keeping numerical settings, source data and other provenance strict.
Seeds 3-5 then completed successfully.

| Method | Mean position RMS (mm) | Mean velocity RMS (mm/s) | Velocity RMS range (mm/s) | Mean tail velocity RMS (mm/s) |
| --- | ---: | ---: | --- | ---: |
| EKF | 0.002554 | 0.442428 | 0.408446-0.481615 | 0.377497 |
| First order | 0.005011 | 0.924810 | 0.892662-0.944771 | 0.502473 |
| Backward difference | 0.005011 | 7.058175 | 6.898623-7.256898 | 6.951954 |

EKF had lower whole-window and tail velocity RMS than first order in all five
seeds. Based on the means, reductions are approximately 52% and 25%, respectively.
This is descriptive repeatability evidence at one noise level and one nominal
trajectory, not statistical significance or general noise robustness. Reused
seed 1 is not counted as an extra independent observation; reused runtime is NaN.

### Fixed-model mismatch check

Experiments/Robustness/run_ekf_model_mismatch.m uses three retained LQI paths:
nominal, mass -5% / magnetic coefficient +5%, and mass +5% / coefficient -5%.
The latter two have no force disturbance. EKF mass/coefficient, Q/R/P0 and
sample period remain nominal and fixed. All paths receive the same synthetic
5-um noise sequence (seed 1). Actual parameters are metadata, not observer inputs.
The nominal result is reused; the two uncertain cases were evaluated one per
invocation, completing Results/Measurement/ekf_model_mismatch_v1/run_001.

| Plant condition | EKF velocity RMS (mm/s) | First-order velocity RMS (mm/s) | EKF tail velocity bias (mm/s) |
| --- | ---: | ---: | ---: |
| Nominal | 0.443673 | 0.944771 | 0.011387 |
| Mass low / coefficient high | 4.892041 | 1.007774 | 4.900738 |
| Mass high / coefficient low | 5.440044 | 0.880881 | -5.410165 |

All computational checks pass, but estimation accuracy deteriorates with model
mismatch. Opposite signed tail biases and increased innovations support a
systematic model-error interpretation rather than only random sensor noise.
The current two-state, fixed-model EKF is not a validated robust replacement.
The trajectories differ between actual plants, so nominal-to-uncertain changes
are descriptive, not a pure decomposition of estimator model error.

### Limited acceleration-diffusion screen

Experiments/Robustness/run_ekf_q_screen.m tests only three predeclared diffusion
values: q = 1e-4, 1e-3 and 1e-2 m^2/s^3. This scales Qd at fixed Ts; measurement
R, nominal model, initial prior, recorded measurements and applied-current timing
are unchanged. The three original-q results are reused; six new evaluations ran
one per invocation. All nine comparisons and computational checks completed
under Results/Measurement/ekf_q_screen_v1/run_001. No simulation was run.

| Setting | Nominal velocity RMS (mm/s) | Low-mass velocity RMS (mm/s) | High-mass velocity RMS (mm/s) | Worst absolute tail velocity bias (mm/s) |
| --- | ---: | ---: | ---: | ---: |
| Original q | 0.443673 | 4.892041 | 5.440044 | 5.410165 |
| q x10 | 0.941651 | 2.706854 | 2.979075 | 2.814567 |
| q x100 | 2.104979 | 2.461193 | 2.543685 | 1.423817 |

Increasing q reduces mismatch bias at the cost of larger nominal noise error.
No screened setting beats the first-order velocity RMS in all three conditions.
Mean NIS is retained as a descriptive diagnostic; proximity to one alone does
not certify estimator consistency, robustness or accurate velocity reconstruction.

The user executed the pilot, plotter, seed check, mismatch check and q screen.
Those orchestration/plotting files passed Code Analyzer with no findings.
Retained data checks use bounded files and linear-size arrays; recursive EKF
covariances are 2-by-2. No pairwise timestamp matrices were introduced. Original
traces, frozen controller parameters and the EKF default q were not replaced.

### Research context and decision boundary

Related literature confirms that Kalman-based velocity estimation and its
connection to sliding-mode control have precedent. One closely related example is
Sim et al., "Simultaneous Estimation of Velocity and Mass Using an Augmented
Extended Kalman Filter for Sliding Mode Control of Precision Magnetic Levitation
Systems," IEEE Access 13 (2025), 209205-209216,
DOI: https://doi.org/10.1109/ACCESS.2025.3641913.
Its full text was reviewed at
https://www.researchgate.net/publication/398515107_Simultaneous_Estimation_of_Velocity_and_Mass_Using_an_Augmented_Extended_Kalman_Filter_for_Sliding_Mode_Control_of_Precision_Magnetic_Levitation_Systems.
It estimates mass as an additional state and includes closed-loop simulation and
hardware experiments; its force model differs from this project's plant.
Its results and parameters cannot be transferred as validation of our EKF.

The finite q screen is complete. Further blind q sweeps are deferred, and no
candidate is selected automatically. The original default remains unchanged.
The user requested recording the evidence and discussing options before deciding
the next development step. Augmented disturbance/mass estimation, alternate
observer designs and closed-loop integration are possibilities for discussion,
not approved or implemented next steps.

The documented conclusions are: nominal noisy estimation improved in this
five-seed replay; fixed-model parameter mismatch exposed substantial bias;
increasing q trades bias reduction against noise sensitivity. EKF has not been
connected to any controller, so neither the earlier SMC/AFSMC measurement-solver
refinement failures nor noisy closed-loop performance are resolved by these tests.
GUI completion, final report and defense preparation remain active priorities.
Retained MAT files stay local for reproducibility; source, comparison/check CSVs
and selected figures can be committed. No new completion-percentage estimate is
assigned from these estimator screens alone.

## 2026-10-14 - Readable saved-experiment names in the GUI

GUI/maglev_gui.m now presents descriptive experiment names in the Saved experiment
dropdown instead of CSV paths. Examples include Combined robustness, Force
disturbance tests, Parameter uncertainty and Nominal controller test. Labels
retain version/run identifiers and distinguish ideal-feedback baselines from
sampled-feedback diagnostics. Nested solver settings and estimator bandwidths
remain distinguishable. Unknown campaign names receive a readable fallback.

The experiment heading above the response plots uses the same descriptive name.
The original source path remains available in the dropdown and heading tooltips.
Data routing and refresh selection continue to use actual file paths, so changing
a display label does not change the selected dataset. The default combined-pilot
selection was updated to match file paths rather than the former path labels.
Scenario/setting identifiers, recorded metrics and retained CSV/MAT files were
not changed. No simulation or estimator evaluation was performed.

Independent catalog verification found 25 unique readable labels, including
baseline/measurement pairs and nested solver/bandwidth datasets. Code Analyzer
reported no findings for the naming change, and the final diff check passed.
The existing adapter check now checks label uniqueness and archive exclusion
against source paths. User confirmation of the updated dropdown appearance and
selection behavior in MATLAB is still pending; no new screenshot was provided.

Only GUI/maglev_gui.m was changed for this implementation. The suggested source
commit title is `gui: clarify experiment names`. EKF scope and the decision to
defer additional q sweeps remain as documented above. Remaining GUI work includes
clear handling of unavailable/inapplicable metrics and distinguishing replay
from new simulation execution, followed by defense report/demo preparation.

## 2026-10-15 - Shared estimator comparison and first SMC/EKF closed-loop pilots

### Shared offline comparison completed and displayed

`run_estimator_comparison.m` completed all eight retained-data cases in
`Results/Measurement/estimator_comparison_v1/run_001`: nominal zero noise,
five nominal 5-um noise seeds, and two opposite +/-5% mass/coefficient mismatch
paths with seed 1. Existing EKF, first-order filtered derivative and backward
finite-difference results were reused and rechecked; the existing second-order
estimator was evaluated on identical measurements/times with omega fixed at
400 rad/s. It uses exact previous-held-measurement state propagation. No new
plant simulation was performed for this comparison.

For the five nominal noisy seeds, mean whole-path velocity RMS errors were
approximately 0.4424 mm/s (EKF), 0.9248 (first-order), 7.0582 (backward difference)
and 0.8806 (second-order). Corresponding mean tail errors were approximately
0.3775, 0.5025, 6.9520 and 0.6005 mm/s. EKF was best in these nominal samples.
At the two mismatched plants, fixed-model EKF errors were 4.8920 and 5.4400 mm/s,
compared with second-order errors of 0.95333 and 0.85912 mm/s. These are limited
saved-LQI-path estimation results, not a universal ranking or control certificate.

The GUI now has an independent Estimator comparison tab with eight readable case
choices, whole/start/tail views, true/estimated velocity, velocity error,
true/measured/estimated position and position error. Measured-position outputs
are explicitly distinguished from position state estimates. Raw differentiation
is optional in the plots and always retained in the metric table. A shared color
key replaces overlaid legends; duplicate measured-position errors were removed,
position errors use micrometers, and vertical limits follow the selected time
window. The user's second screenshot confirmed improved readability. Changing
plot visibility/window does not change recorded scores or run an estimator.

### Nominal SMC with EKF feedback: zero noise and one noisy seed

The user subsequently authorized closed-loop integration. This supersedes the
older log statement that EKF had not been connected to a controller.
`run_smc_ekf_sanity.m` uses a temporary copy of the frozen SMC model. Both
controller state inputs are EKF posteriors at 1-ms sensor hits. Applied bounded
current is held across each interval; a Unit Delay supplies the previous interval
current to EKF. The Level-2 MATLAB block stores its state per instance using
DWork. No true velocity is supplied to EKF. Original EKF Q, R, P0 and controller
parameters remain unchanged, including nonzero assumed R in the zero-noise case.
The frozen ideal baseline is reused, not simulated again. Differences from that
continuous ideal baseline include sampling and the current hold, not just EKF.

The first attempt failed before simulation because block parameters were resolved
before SimulationInput variables were applied. Settings are now populated in the
temporary model workspace before constructing the observer block. The successful
zero-noise result is retained in
`Results/Measurement/smc_ekf_sanity_v1/run_002`:

- Completed; CommonGatePass, DiagnosticPass and Accepted all true.
- Whole tracking RMSE: 0.1028767362 mm.
- Tail tracking RMSE (1.8-2 s): 0.0004802744 mm (0.4803 um).
- Raw current feasible; maximum applied current 0.3945219584 A; no saturation.
- Position estimation RMSE: 2.84530495e-10 mm.
- Velocity estimation RMSE: 1.94010671e-7 mm/s; peak 1.38234860e-6 mm/s.
- All six timing, sensor, previous-current, replay, controller-state and covariance
  checks passed. Extremely small estimation errors are specific to exact nominal
  model matching and zero measurement noise.

A single nominal noisy case then used independent precomputed Gaussian samples:
5 um standard deviation, seed 1, mt19937ar, 2001 samples at 1 ms. The global random
stream is preserved and no random draws occur during solver evaluation. Noise
samples are held, with interpolation disabled. The first noisy attempt failed at
block configuration because default extrapolation is incompatible with disabled
interpolation; the block now explicitly holds its final data value.

The successful noisy result is retained in
`Results/Measurement/smc_ekf_noise_pilot_v1/run_002`:

- Completed; CommonGatePass, DiagnosticPass and Accepted all true.
- Whole tracking RMSE: 0.1027746677 mm.
- Tail tracking RMSE (1.8-2 s): 0.0037488250 mm (3.7488 um).
- Tail tracking peak: 0.0083423701 mm; maximum applied current 0.3980892031 A.
- Raw current feasible; no saturation.
- Position estimation RMSE: 0.0025787425 mm.
- Velocity estimation RMSE: 0.4159515760 mm/s; peak 6.1022149305 mm/s.
- All seven diagnostics passed, including exact saved-noise identity, previous
  applied-current identity and agreement with EKF recomputation from retained logs.

The small whole-path tracking RMSE decrease is not evidence that noise improves
control. Noise increased tail tracking error. These two cases demonstrate
acceptable behavior under declared common gates in the nominal pilots only.
No noisy multi-seed closed-loop campaign, mismatch validation or solver-refinement
certificate is claimed. Failed preparation folders were retained; no successful
trace or original metric CSV was overwritten. Inputs, traces, reports, diagnostics,
estimation metrics and the zero/noise comparison are already saved by the runner.

### GUI integration of the retained closed-loop results

`GUI/maglev_gui.m` now labels the two saved families as SMC + EKF, closed loop,
zero noise or 5-um noise/seed 1. The scenario selector and feedback heading identify
EKF state feedback explicitly. Position and velocity plots overlay the held EKF
estimates using dashed blue curves against the true SMC plant state. Tracking
error and applied-current plots continue to use true plant/applied-current data;
the animation continues to replay the true ball gap.

The table imports position/velocity estimation scores from each run's separate
`estimation_metrics.csv`, while preserving recorded control metrics. Display
labels distinguish tracking RMS from estimation RMS. The independent offline
Estimator comparison tab remains a comparison of saved LQI paths, not these
closed-loop runs. Adapter checks now include both successful closed-loop traces,
feedback identity, score routing and the two-second duration. No simulation or
estimator rerun is needed for viewing these records. Code Analyzer reported no findings, and static checks verified both metric tables
and local trace availability. MATLAB adapter execution and visual confirmation
of this closed-loop GUI addition remain pending.

## 2026-10-29 - Evidence-based status reconciliation after GUI learning and LiveLab work

This entry was written on 29 October from the conversation and files currently
present in the project. It records later work missing from the 15 October entry.
Historical entries remain historical: later evidence supersedes their pending
status where explicitly stated below. No new MATLAB simulation, performance
benchmark or GUI execution was performed during this log update.

### Learning goals and supervisor feedback (user-reported)

The user reported that the supervisor wanted online experimentation rather than
only presentation of saved results, and stronger understanding of the project's
model and control theory. The intended interface allows a new calculation with
chosen controller/noise settings and a force intervention during the run. Live
calculation and live display are distinct from guaranteed hard real-time or
hardware operation. Stored experiment outputs need not be inputs to a new
experiment; source models and frozen controller parameter files are still needed.
The supervisor's requirements are recorded as the user's account, not an
independent approval of the current implementation or defense readiness.

### App Designer learning prototype: confirmed scope

The user created `GUI/maglev_live_app.mlapp` manually. Screenshots and pasted code
confirmed `PositionAxes`, `StartButton`, `StopButton`, the private StopRequested
flag and button callbacks. The user confirmed progressive sine-wave plotting,
Stop interruption and restart from an empty plot. An external function,
`GUI/maglev_demo_signal.m`, returns sin(2*pi*t); the user confirmed that calling
this function from the app worked.

The saved MLAPP source was inspected read-only during this update. Its loop
still uses 0:0.02:10, with at most 501 animated-line points, drawnow limitrate
and pause(0.02). It calls the external demo function. It is a teaching prototype,
not a Maglev simulation. Its time variable is not a hard real-time guarantee.
The later Numeric Edit Field / DurationField exercise was proposed but has no
completion confirmation in this conversation; DurationField is absent from the
currently saved app source. Do not describe configurable duration in that app
as completed. App Designer/runtime-window confusion was resolved in the
conversation; this is not evidence of a controller or solver failure.

### Separate LiveLab implementation found in the project

A separate programmatic live laboratory exists under `GUI/LiveLab`, with its own
README dated 26 October and committed source files. This is separate from both
the teaching MLAPP and the older saved-results dashboard. Files inspected include
`maglev_live_lab.m`, `MaglevLiveSession.m`, `maglev_live_build.m`,
`maglev_live_bridge.m`, the check helpers and provenance/reproduction helpers.

The source and README describe new calculation on a temporary copy of an existing
SLX model, live sample callbacks and plotting, pause/resume, stop/reset with
partial-result retention, and a force-pulse request. The available paths are
SMC+EKF, PID with its existing derivative filter, and LQI with a filtered
velocity estimate. AFSMC is unavailable in this LiveLab version. Supported UI
noise choices are 0 and 5 um (seed 1); durations are 2 or 5 s. Availability of
SMC reference choices is gated by retained checks. The documented SMC nominal
reference checks are at 7, 8 and 9 mm; PID/LQI reference scope is 8 mm.
These choices do not establish validation of every possible combination.

The force command is a positive 0.01962-N pulse lasting 0.2 s, scheduled at the
next sensor hit after the request. The code keeps the true plant trajectory,
measurement noise and estimated feedback distinct. The model remains a nominal
current-input mechanical model; no coil-voltage dynamics were added by LiveLab.

### Stored LiveLab verification inspected on 29 October

Evidence folder: `Results/GUI_LiveLab/verification_20261026`.
Eleven `result_*.json` reports were read: baseline_smc, noise_force, baseline_pid,
baseline_lqi, stop, reference7, reference9, pacing, ui_lifecycle, refine and ui.
Each retained report contains pass=true and an empty error field. For each report
with an output folder, a corresponding local status.json exists under the
verification folder or `Results/GUI_LiveLab/v1`; some JSON output paths retain
an earlier external working directory and are not the current local path.

The installed-file hashes in preservation.json match all ten current LiveLab
source/documentation files listed there. That preservation report also records
827 original files checked with no changed/missing originals at its own creation
time; this update did not repeat that entire original-file preservation audit.
The retained JSON reports, not fresh execution today, are the basis for these
recorded observations:

- SMC zero-noise baseline matched the retained sampled-feedback baseline exactly.
  PID/LQI maximum gap differences were approximately 8.19e-12 and 3.60e-13 m.
- The SMC noise/force case completed with 2001 samples. Reported measurement-noise
  identity error was 8.67e-19 m; EKF position/velocity replay differences were
  zero. The recorded pulse began at 0.501 s with amplitude 0.01962 N.
- The stop case retained 302 samples through 0.301 s with status stopped.
- SMC nominal zero-noise 7-mm and 9-mm reference cases passed their defined checks.
- The pacing case completed 5 s with 5001 samples and about 6.00 s reported run
  wall time. This is an observed test, not a real-time guarantee.
- The refine case reports maximum gap difference 1.23e-16 m against the retained
  baseline for that particular nominal test. It does not resolve the earlier
  measured AFSMC/SMC path-refinement failures generally.
- The UI lifecycle report records pause at 0.2 s, reset_stopped status and a
  maximum timer gap of about 0.115 s. The helper drives UI callbacks with a timer;
  manual-click behavior on a defense setup remains a separate demonstration.
- The ui report records construction of both interfaces and successful old-GUI
  adapter checks: 27 datasets, eight offline estimator cases and two closed-loop
  EKF cases, with no new simulations or estimator runs by that adapter check.
  This supersedes the old GUI adapter-pending statement in the 15 October entry.

The README additionally reports nine lightweight lifecycle/noise checks as
successful. Their implementation was inspected, but this update did not execute
them or independently decode a stored unit-test MAT report. End-to-end use of
the reproduction helper and a deliberate physical gap-exit safety-stop test
remain unverified according to the README. No new acceptance result is assigned
to those unperformed checks.

### Model scope, AFSMC understanding and literature discussion

The user raised concern about omitting coil dynamics. The present analysis uses
position and velocity with directly applied current. A sufficiently fast current
loop is a possible physical justification, not an implemented/validated component
of this model. Electrical dynamics, voltage constraints and current-loop tracking
performance have not been established here. Existing results remain specific to
the current-input model. Adding coil dynamics was discussed, not implemented or
chosen as a mandatory defense requirement in this conversation.

A read-only AFSMC inspection compared the embedded robustness-model controller
with `Controllers/Adaptive_Fuzzy_SMC/afsmc_controller_simulink.m`: their extracted
scripts matched exactly at inspection. The adaptive derivative is wired to the
parameter integrator. Its sign agrees with the documented conditional derivation.
These observations exclude neither all coding errors nor design limitations.
The frozen residual robust gains differ (SMC 2 versus AFSMC 1); comparing those
controllers evaluates complete designs, not the isolated effect of adding fuzzy
adaptation. The retained adaptation on/off experiment controls that distinction.
No controller retuning or new AFSMC simulation was performed in this discussion.

The two-input, nine-rule Gaussian type-1 zero-order TSK structure was explained:
inputs e and s, clipped scaling, product memberships, normalized rule weights,
weighted consequent output, and adaptation of the nine consequents with component
projection. Membership centers/widths remain fixed. The fuzzy output estimates
lumped uncertainty, not necessarily identifiable physical mass or coil constants.
A requested interactive fuzzy visualization was started as an investigation but
no completed visual was delivered; it must not be counted as an implemented feature.
A later broad project-improvement review was requested but no completed review
was delivered in this conversation; it remains outstanding.

Local literature was inspected to support learning, including
`Literature/Adaptive_Fuzzy_Inversion_2024_SciRep.pdf.pdf` and
`Literature/FSMCF2NN_EKBF_2023_EngAppAI.pdf`. The user reports having already read
the first through page 13. Their plant/observer/controller structures differ from
ours; they are reading references, not direct validation of our implementation.
No completion percentage, defense acceptance, publication claim or unrecorded
performance result is inferred from the learning discussion or this log update.

### Updated Nonlinear Cascaded PID+PI Metrics & Plot Review (20 November 2026)
Recorded full nonlinear cascaded PID+PI metrics and exported the four-panel response figure (`Nonlinear Quanser Maglev Response with Cascaded PID+PI Controller`, covering position, position error, coil current with $I_{\text{ref}}$ and $I_{\text{actual}}$, and coil voltage across $0\text{--}2\text{ s}$ from $x(0) = 7\text{ mm}$ to $x_{\text{ref}} = 6\text{ mm}$):

- **Steady-state & position:** Steady-state position $= 6.0000\text{ mm}$ ($0.006000\text{ m}$), steady-state error $= 4.662376\times10^{-12}\text{ m}$ ($0.000000\text{ mm}$), maximum position $= 7.0328\text{ mm}$ (excursion above initial $= 0.0328\text{ mm}$), minimum position $= 5.6583\text{ mm}$ (excursion below target $= 0.3417\text{ mm}$).
- **Time-domain response:** Rise time $= 0.042492\text{ s}$, settling time $= 0.292024\text{ s}$, overshoot $= 34.17\%$.
- **Actuator signals:** Steady-state current $= 0.857627\text{ A}$ (range $[0.803621, 1.127202]\text{ A}$, current saturation duration $= 0.000000\text{ s}$); steady-state voltage $= 9.433901\text{ V}$ (range $[5.899074, 24.000000]\text{ V}$, voltage saturation duration $= 0.007794\text{ s}$).
- **Effort & error indices:** $\text{RMS }\Delta i = 0.025852\text{ A}$, $\text{RMS }\Delta v = 0.980258\text{ V}$, control energy $= 1.336627\times10^{-3}\text{ A}^2\cdot\text{s}$, $\text{IAE} = 8.682430\times10^{-5}$, $\text{ISE} = 4.406077\times10^{-8}$, $\text{ITAE} = 8.620817\times10^{-6}$.