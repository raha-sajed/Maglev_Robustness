# Maglev Robustness Study — Project Log

**Project Title:** Nonlinear and Intelligent Control of a Magnetic Levitation (Maglev) System: A Comparative Study of PID, LQI, SMC, and Adaptive Fuzzy-SMC Controllers  
**Author:** Raha Sajed  
**Institution:** K. N. Toosi 
**Supervisor:** Dr. Hamid Khaloozadeh
**Start Date:** 12 September 2026
**Last Updated:** 26 September 2026

---

## Table of Contents

1. [Project Overview](#1-project-overview)
2. [Phase 0: Project Setup](#2-phase-0-project-setup)
3. [Phase 1: Literature Review](#3-phase-1-literature-review)
4. [Phase 2: Mathematical Modeling and Analysis](#4-phase-2-mathematical-modeling-and-analysis)
5. [Phase 3: Controller Design](#5-phase-3-controller-design)
6. [Current Status and Next Steps](#6-current-status-and-next-steps)
7. [References](#appendix-a-references)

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
│   └── check_controllability_observability.m
├── Controllers/
│   ├── PID/
│   │   ├── design_pid_final.m
│   │   ├── analyze_pid_nonlinear.m
│   │   ├── pid_final.mat
│   │   └── pid_simulink_nonlinear.slx
│   ├── LQR/
│   │   ├── design_lqi.m
│   │   ├── validate_lqi_nonlinear.m
│   │   ├── analyze_lqi_nonlinear.m
│   │   ├── lqi_final.mat
│   │   └── lqi_simulink_nonlinear.slx
│   ├── SMC/
│   │   ├── design_smc.m
│   │   ├── setup_smc_simulation.m
│   │   ├── analyze_smc_nonlinear.m
│   │   ├── smc_final.mat
│   │   └── SMC_simulink_nonlinear.slx
│   └── Adaptive_Fuzzy_SMC/
├── Experiments/
│   ├── rerun_pid_lqi_nominal.m
│   ├── pid_lqi_nominal_standardized_results.mat
│   └── pid_lqi_nominal_standardized_comparison.csv
├── Results/
│   ├── PID/
│   ├── LQI/
│   └── SMC/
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

### 5.19 SMC Files

| File | Purpose |
|---|---|
| `Controllers/SMC/design_smc.m` | Nonlinear SMC design and independent nominal validation |
| `Controllers/SMC/setup_smc_simulation.m` | Load SMC parameters and Simulink initial conditions |
| `Controllers/SMC/analyze_smc_nonlinear.m` | Analyze the nonlinear Simulink response |
| `Controllers/SMC/SMC_simulink_nonlinear.slx` | Final nonlinear SMC Simulink model |
| `Controllers/SMC/smc_final.mat` | SMC parameters and independent validation data |
| `Controllers/SMC/smc_nominal_results.mat` | Standardized nonlinear Simulink results |

---

## 6. Current Status and Next Steps

### 6.1 Completed

- [x] Phase 0: Project setup and version control
- [x] Phase 1: Initial literature review and gap identification
- [x] Phase 2.1: Nonlinear model implementation
- [x] Phase 2.2: Equilibrium-point calculation
- [x] Phase 2.3: Open-loop instability verification
- [x] Phase 2.4: Linearization and eigenvalue analysis
- [x] Phase 2.5: Controllability and observability analysis
- [x] Phase 2.6: Nonlinear Simulink plant construction
- [x] Phase 3.1: Final PID design and nominal nonlinear validation
- [x] Phase 3.2: LQI design and nominal linear validation
- [x] Phase 3.3: LQI nonlinear Simulink implementation and validation
- [x] Phase 3.4: Nonlinear SMC design and independent validation
- [x] Phase 3.5: SMC nonlinear Simulink implementation and validation
- [x] Phase 3.6: Common solver standardization
- [x] Phase 3.7: PID and LQI solver-sensitivity rerun
- [x] Phase 3.8: Standardized nominal comparison of PID, LQI, and SMC

### 6.2 Current Limitations

- The plant model neglects coil resistance, inductance, voltage dynamics, actuator delay, and sensor dynamics.
- The nominal current limit of 1 A must be confirmed against the intended hardware or reference setup.
- Velocity is directly available from the simulation state; practical implementation may require a sensor or observer.
- PID, LQI, and SMC have only been evaluated under nominal conditions.
- The current SMC law uses exact nominal plant parameters.
- SMC chattering under measurement noise and discrete implementation has not yet been evaluated.
- Robustness under parameter uncertainty, external disturbance, measurement noise, and combined scenarios remains untested.
- The formal SMC Lyapunov argument and uncertainty-bound conditions must be documented.
- The QRI definition and weighting method have not yet been finalized.

### 6.3 Next Tasks

- [ ] Write the formal SMC reaching-condition and Lyapunov stability argument.
- [ ] Define the admissible mass and magnetic-constant uncertainty ranges.
- [ ] Define external-disturbance profiles.
- [ ] Define measurement-noise levels and filtering assumptions.
- [ ] Develop Adaptive Fuzzy-SMC using the validated SMC as the baseline.
- [ ] Validate Adaptive Fuzzy-SMC under nominal conditions.
- [ ] Run separate robustness experiments for PID, LQI, SMC, and Adaptive Fuzzy-SMC.
- [ ] Run combined uncertainty, disturbance, and noise scenarios.
- [ ] Define and validate QRI and Safe Operating Region rules.
- [ ] Develop the GUI if time permits.

### 6.4 Next Micro-Task

**Document the SMC Lyapunov/reaching-condition derivation and then design the Adaptive Fuzzy-SMC controller using the validated nonlinear SMC as the baseline.**

---

## Appendix A: References

1. Li, H.-W., et al. (2025). Self-Tuning Dual-Layer Sliding Mode Control of Electromagnetic Suspension System. *IEEE Transactions on Intelligent Transportation Systems*.
2. Jastrzębski, M., & Kabziński, J. (2024). Adaptive control of magnetic levitation system based on fuzzy inversion. *Scientific Reports*.
3. Sun, Y., et al. (2023). A Fuzzy-Logic-System-Based Cooperative Control for the Multielectromagnets Suspension System of Maglev Trains. *IEEE Transactions on Fuzzy Systems*.
4. Dong, W., et al. (2026). Simulation control analysis of a magnetic levitation flywheel rotor system based on a fuzzy PID control algorithm. *Scientific Reports*.
5. Wang, S.-M., et al. (2026). Transfer Learning-Based Deep Reinforcement Learning for Adaptive Control of Maglev Trains. *IEEE Transactions on Automation Science and Engineering*.
6. Abdollahzadeh, M., & Pourgholi, M. (2023). Adaptive fuzzy sliding mode control of magnetic levitation system based on Interval Type-2 Fuzzy Neural Network Identification with an Extended Kalman–Bucy filter. *Engineering Applications of Artificial Intelligence*.
7. Kumar, B., et al. (2025). Enhanced Position Tracking of Maglev Using Data-Driven Adaptive Control With Neural Network Disturbance Estimator. *IEEE Transactions on Industry Applications*.
8. Su, X., et al. (2023). Fuzzy adaptive terminal sliding mode control based on recurrent neural network compensation for a maglev system. *Engineering Applications of Artificial Intelligence*.

---

*End of Project Log — update after each controller-design and validation milestone.*
