# Maglev Robustness Study — Project Log

**Project Title:** Nonlinear and Intelligent Control of a Magnetic Levitation (Maglev) System: A Comparative Study of PID, LQI, SMC, and Adaptive Fuzzy-SMC Controllers  
**Author:** Raha Sajed  
**Institution:** K. N. Toosi 
**Supervisor:** Dr. Hamid Khaloozadeh
**Start Date:** 12 September 2026
**Last Updated:** 24 September 2026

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
│   │   ├── set_default_pid.m
│   │   ├── analyze_pid_nonlinear.m
│   │   ├── pid_final.mat
│   │   ├── pid_simulink_nonlinear.slx
│   │   └── Archive/
│   ├── LQR/
│   ├── SMC/
│   └── Adaptive_Fuzzy_SMC/
├── Experiments/
├── Results/
│   └── PID/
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

### 5.4 Nonlinear Simulink Validation

**Simulation conditions:**

- Initial position: 9 mm
- Reference position: 8 mm
- Initial velocity: 0 m/s
- Simulation duration: 2 s
- Physical current limit: 0–1 A

**Results:**

| Metric | Result |
|---|---:|
| Rise time | 0.010724 s |
| Settling time | 0.731806 s |
| Overshoot | 9.85% |
| Steady-state error | 0.000078 mm |
| Maximum position | 9.0000 mm |
| Minimum position | 7.9015 mm |
| Excursion above initial position | 0 mm |
| Excursion below reference | 0.0985 mm |
| Steady-state current | 0.320300 A |
| Maximum current | 1.000000 A |
| Minimum current | 0.087763 A |

### 5.5 PID Interpretation

The final PID controller stabilizes the nonlinear plant around the nominal operating point. It produces approximately 9.85% overshoot and negligible steady-state error. The steady-state current is close to the theoretical equilibrium current.

The actuator reaches the upper current limit briefly at the beginning of the response and then exits saturation. This behavior will be retained as a documented limitation of the PID baseline.

The controller has not yet been evaluated under parameter uncertainty, external disturbance, or measurement noise, so no robustness conclusion is made at this stage.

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

### 5.9 LQI Nonlinear Simulink Validation

The final LQI controller was implemented in Simulink and validated on the same nonlinear plant used for the PID baseline.

The final Simulink architecture consists of:

- Nonlinear Maglev plant implemented using a MATLAB Function block.
- State vector $[x;\dot{x}]$ integrated using a continuous Integrator.
- Separate integral-state Integrator with initial condition $z(0)=0$.
- Gain blocks implementing $K_1$, $K_2$, and $K_3$.
- Current offset $i_0$.
- Physical current Saturation block with limits 0–1 A.
- To Workspace blocks for position, velocity, current, and tracking error.

The nominal nonlinear Simulink conditions were:

```text
Initial position = 9.000000 mm
Nominal equilibrium position x0 = 8.000000 mm
Reference position = 8.000000 mm
Initial velocity = 0 m/s
Integral initial condition = 0
Simulation duration = 2 s
Current limits = [0, 1] A
```

The nonlinear Simulink results were:

| Metric | Result |
|---|---:|
| Rise time | 0.0763820009 s |
| Settling time | 0.525424901 s |
| Overshoot | 16.2349736% |
| Steady-state position | 7.999988045 mm |
| Absolute steady-state error | $1.1955\times10^{-5}$ mm |
| Maximum position | 9.000000000 mm |
| Minimum position | 7.837650264 mm |
| Maximum current | 0.539288368 A |
| Minimum current | 0.312904473 A |
| Saturation duration | 0 s |
| RMS applied delta-current | 0.00669610404 A |
| Applied control energy | $8.967561867\times10^{-5}\ \mathrm{A^2s}$ |
| Applied absolute effort | $3.479956211\times10^{-3}\ \mathrm{A\,s}$ |
| RMSE | 0.122228778 mm |
| MAE | 0.041102560 mm |
| IAE | $8.220511900\times10^{-5}\ \mathrm{m\,s}$ |
| ISE | $2.987974813\times10^{-8}\ \mathrm{m^2\,s}$ |
| ITAE | $1.299479287\times10^{-5}\ \mathrm{m\,s^2}$ |

### 5.10 LQI Validation Interpretation

The nonlinear Simulink results closely match the nominal linear results and the independent nonlinear `ode45` validation.

The following checks passed:

```text
Nominal nonlinear LQI validation: PASS
Tracking performance: PASS
Closed-loop stability: PASS
Current-limit check: PASS
Linear/nonlinear agreement: PASS
```

The maximum current remained below the 1 A actuator limit, so no saturation occurred during nominal LQI validation.

The steady-state error was negligible. The LQI controller therefore successfully stabilizes the nominal nonlinear Maglev plant and provides accurate position tracking.

The nominal comparison between PID and LQI shows that LQI has a faster settling response and lower nominal overshoot than the final PID baseline. However, the LQI transient overshoot is larger than the PID transient overshoot. Robustness performance has not yet been evaluated for either controller.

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
- [x] Phase 3.1: PID design investigation
- [x] Phase 3.2: Final PID configuration
- [x] Phase 3.3: Nonlinear nominal PID validation
- [x] Phase 3.4: LQI design using the augmented linear model
- [x] Phase 3.5: Nominal linear LQI validation
- [x] Phase 3.6: Nonlinear Simulink LQI implementation
- [x] Phase 3.7: Nonlinear nominal LQI validation
- [x] Phase 3.8: Common metric extraction for PID and LQI

### 6.2 Current Limitations

- The plant model currently neglects coil resistance, inductance, actuator delay, and sensor dynamics.
- The nominal current limit of 1 A must be confirmed against the intended hardware or reference setup.
- Velocity is directly available from the simulation state; a practical implementation may require a velocity sensor or observer.
- PID and LQI have only been evaluated under nominal conditions.
- Robustness under parameter uncertainty, external disturbance, and measurement noise has not yet been evaluated.
- The QRI definition and weighting method have not yet been finalized.
- The LQI controller was designed around the nominal equilibrium point $x_0=8$ mm. Large reference changes should be evaluated separately.

### 6.3 Next Tasks

- [ ] Design the SMC controller using the same nonlinear plant.
- [ ] Provide a Lyapunov-based stability argument for SMC.
- [ ] Validate SMC under nominal conditions.
- [ ] Compare PID, LQI, and SMC using identical metrics.
- [ ] Define parameter-uncertainty scenarios.
- [ ] Define external-disturbance scenarios.
- [ ] Define measurement-noise scenarios.
- [ ] Run separate robustness experiments for PID, LQI, and SMC.
- [ ] Develop Adaptive Fuzzy-SMC as the main intelligent controller.
- [ ] Define and validate QRI and Safe Operating Region rules.
- [ ] Develop the GUI if time permits.

### 6.4 Next Micro-Task

**Design and validate the SMC controller using the same nonlinear Maglev plant, initial conditions, reference, current limits, and performance metrics used for PID and LQI.**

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
