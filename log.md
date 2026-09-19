# Maglev Robustness Study â€” Project Log

**Project Title:** Nonlinear and Intelligent Control of a Magnetic Levitation (Maglev) System: A Comparative Study of PID, LQR, SMC, and Adaptive Fuzzy-SMC Controllers  
**Author:** Raha Sajed  
**Institution:** [Your University]  
**Supervisor:** [Supervisor Name]  
**Start Date:** [Date]  
**Last Updated:** 19 September 2026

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

In a nonlinear and open-loop unstable Maglev system, which of the PID, LQR, SMC, and Adaptive Fuzzy-SMC controllers provides the greatest robustness against simultaneous parametric uncertainty, external disturbance, and measurement noise, and how can that robustness be quantified?

### 1.2 Preliminary Research Gaps

The literature review identified three directions requiring further systematic investigation:

1. **Simultaneous uncertainties:** Many studies evaluate mass variation, disturbance, or measurement noise separately rather than under a combined scenario.
2. **Systematic parameter tuning:** Advanced controllers often rely on trial-and-error tuning or application-specific parameter selection.
3. **Quantitative robustness comparison:** Robustness is frequently described qualitatively, while a normalized comparison index could support a fairer evaluation.

These gaps are preliminary and will be refined as the literature review expands.

### 1.3 Proposed Contributions

- Develop and validate a reproducible nonlinear Maglev model.
- Compare PID, LQR, SMC, and Adaptive Fuzzy-SMC under identical operating conditions.
- Define combined uncertainty scenarios involving parameter variation, disturbance, and noise.
- Develop a Quantitative Robustness Index (QRI), subject to validation of its normalization and weighting rules.
- Estimate the Safe Operating Region of each controller.
- Provide a reproducible MATLAB/Simulink implementation and, if time permits, a GUI.

### 1.4 Controller Roles

| Controller | Role in the study |
|---|---|
| PID | Classical baseline controller |
| LQR | Optimal linear state-feedback baseline |
| SMC | Nonlinear robust controller |
| Adaptive Fuzzy-SMC | Main intelligent/adaptive controller |

---

## 2. Phase 0: Project Setup

### 2.1 Directory Structure

```text
Maglev_Robustness/
â”œâ”€â”€ Literature/
â”œâ”€â”€ Model/
â”‚   â”œâ”€â”€ init_params.m
â”‚   â”œâ”€â”€ maglev_ode.m
â”‚   â”œâ”€â”€ test_open_loop.m
â”‚   â”œâ”€â”€ linearize_system.m
â”‚   â””â”€â”€ check_controllability_observability.m
â”œâ”€â”€ Controllers/
â”‚   â”œâ”€â”€ PID/
â”‚   â”‚   â”œâ”€â”€ design_pid_final.m
â”‚   â”‚   â”œâ”€â”€ set_default_pid.m
â”‚   â”‚   â”œâ”€â”€ analyze_pid_nonlinear.m
â”‚   â”‚   â”œâ”€â”€ pid_final.mat
â”‚   â”‚   â”œâ”€â”€ pid_simulink_nonlinear.slx
â”‚   â”‚   â””â”€â”€ Archive/
â”‚   â”œâ”€â”€ LQR/
â”‚   â”œâ”€â”€ SMC/
â”‚   â””â”€â”€ Adaptive_Fuzzy_SMC/
â”œâ”€â”€ Experiments/
â”œâ”€â”€ Results/
â”‚   â””â”€â”€ PID/
â”œâ”€â”€ Report/
â”œâ”€â”€ GUI/
â”œâ”€â”€ Scripts/
â””â”€â”€ PROJECT_LOG.md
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

| ID | Paper (short title) | Year | Journal | Method |
|:--:|---|:--:|---|---|
| 1 | Self-Tuning Dual-Layer SMC | 2025 | IEEE TITS | Adaptive dual-layer SMC + fuzzy-logic estimator |
| 2 | Adaptive Fuzzy Inversion | 2024 | Scientific Reports | Fuzzy model inversion + Lyapunov adaptation |
| 3 | Fuzzy Cooperative Control | 2023 | IEEE TFS | Adaptive fuzzy cooperative control + FLS compensator |
| 4 | Fuzzy PID for Flywheel Rotor | 2026 | Scientific Reports | Optimized fuzzy PID + event-triggered update |
| 5 | TL-DRL for Maglev Control | 2026 | IEEE TASE | Deep reinforcement learning + transfer learning |
| 6 | FSMCF2NN + EKBF | 2023 | Engineering Applications of AI | Type-2 fuzzy NN + Extended Kalman-Bucy filter |
| 7 | DTASTC + RBF + PPF | 2025 | IEEE TIA | Adaptive super-twisting SMC + RBF estimator |
| 8 | FATSMC + Regulated RNN | 2023 | Engineering Applications of AI | Fuzzy adaptive terminal SMC + RNN compensation |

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
m\ddot{x}=mg-\frac{ki^2}{x^2}
$$

or:

$$
\ddot{x}=g-\frac{k}{m}\frac{i^2}{x^2}
$$

where:

- $m$ is the levitated mass in kg,
- $g$ is gravitational acceleration in m/sÂ²,
- $k$ is the electromagnetic-force constant,
- $i$ is coil current in A,
- $x$ is the air gap in m.

### 4.2 State-Space Representation

Define:

$$
x_1=x,\qquad x_2=\dot{x}
$$

Then:

$$
\dot{x}_1=x_2
$$

$$
\dot{x}_2=g-\frac{k}{m}\frac{i^2}{x_1^2}
$$

### 4.3 Equilibrium Point

At equilibrium, $\dot{x}_2=0$, so:

$$
i_0=\sqrt{\frac{mgx_0^2}{k}}
$$

### 4.4 Nominal Parameters

| Parameter | Value | Unit |
|---|---:|---|
| $m$ | 0.1 | kg |
| $g$ | 9.81 | m/sÂ² |
| $k$ | $6.146\times10^{-4}$ | NÂ·mÂ²/AÂ² |
| $x_0$ | 0.008 | m |
| $i_0$ | approximately 0.3196 | A |

### 4.5 Open-Loop Instability

**Simulation conditions:**

- Initial position: $x(0)=9$ mm
- Equilibrium position: $x_0=8$ mm
- Initial velocity: $\dot{x}(0)=0$
- Constant current: $i=i_0$
- Simulation duration: 3 s

**Results:**

- Final mathematical-model position: approximately 42.85 m
- Final velocity: approximately 28.99 m/s

The response diverges from equilibrium, confirming open-loop instability. The very large final values indicate that the mathematical model has left its physically meaningful operating range; they should be interpreted as evidence of divergence rather than as a physically realistic trajectory.

### 4.6 Linearization

Using perturbation variables around $(x_0,i_0)$, the linearized model is:

$$
\Delta\dot{x}=A\Delta x+B\Delta i
$$

with:

$$
A=
\begin{bmatrix}
0&1\\
2g/x_0&0
\end{bmatrix},
\qquad
B=
\begin{bmatrix}
0\\
-2g/i_0
\end{bmatrix}
$$

Numerically:

$$
A=
\begin{bmatrix}
0&1\\
2452.5&0
\end{bmatrix},
\qquad
B=
\begin{bmatrix}
0\\
-61.3862
\end{bmatrix}
$$

### 4.7 Eigenvalue Analysis

| Eigenvalue | Value | Interpretation |
|---|---:|---|
| $\lambda_1$ | +49.5227 | Unstable mode |
| $\lambda_2$ | âˆ’49.5227 | Stable mode |

The equilibrium has saddle-point behavior and is inherently unstable.

### 4.8 Controllability and Observability

With position as the measured output:

$$
C=\begin{bmatrix}1&0\end{bmatrix},\qquad D=0
$$

The controllability and observability tests produced:

```text
rank(Co) = 2
rank(Ob) = 2
```

Because the system has two states, the linearized model is fully controllable and fully observable. A pole-placement sanity check successfully placed the closed-loop poles at âˆ’10 and âˆ’20.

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
\Delta i=i-i_0
$$

the physical current applied to the nonlinear plant was implemented as:

$$
i=i_0+\Delta i_{PID}
$$

The physical current was limited to:

$$
0\le i\le1\;\text{A}
$$

### 5.2 Initial PID Investigations

Several preliminary designs were evaluated:

1. A low-bandwidth design failed to stabilize the plant.
2. A high-bandwidth design stabilized the linear model but produced excessive nonlinear overshoot.
3. Manual PID pole placement achieved the requested poles but produced an unsuitable transient response.
4. Filtered PID tuning, nonlinear validation, anti-windup, and derivative-filter adjustment were then used to obtain the final baseline.

These preliminary designs are retained in the PID archive for traceability but are not used to configure the final simulation.

### 5.3 Final PID Configuration

The filtered PID design used nominal tuning targets of:

```text
Target bandwidth = 150 rad/s
Target phase margin = 80 degrees
```

The derivative-filter coefficient was subsequently selected through nonlinear validation. The final controller is:

| Parameter | Value |
|---|---:|
| $K_p$ | âˆ’67.05852956 |
| $K_i$ | âˆ’408.99465046 |
| $K_d$ | âˆ’2.68710611 |
| $N$ | 1000 |
| Anti-windup | Back-calculation |
| $K_b$ | 20 |
| Current limits | 0â€“1 A |
| PID integrator initial condition | 0 |
| PID filter initial condition | 0 |

The negative gains are consistent with the negative input coefficient of the linearized plant.

### 5.4 Nonlinear Simulink Validation

**Simulation conditions:**

- Initial position: 9 mm
- Reference position: 8 mm
- Initial velocity: 0 m/s
- Simulation duration: 2 s
- Physical current limit: 0â€“1 A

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

The actuator reaches the upper current limit briefly at the beginning of the response and then exits saturation. This behavior will be retained as a documented limitation of the PID baseline. The controller has not yet been evaluated under parameter uncertainty, external disturbance, or measurement noise, so no robustness conclusion is made at this stage.

### 5.6 Final PID Files

| File | Purpose |
|---|---|
| `Controllers/PID/design_pid_final.m` | Generate and verify the implemented PID |
| `Controllers/PID/set_default_pid.m` | Load the final validated parameters |
| `Controllers/PID/analyze_pid_nonlinear.m` | Calculate response, error, current, saturation, and effort metrics |
| `Controllers/PID/pid_final.mat` | Single source of final PID parameters |
| `Controllers/PID/pid_simulink_nonlinear.slx` | Nonlinear PID validation model |

Older designs and gain files are stored under `Controllers/PID/Archive/` and are not used by the final model.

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
- [x] Phase 3.1: Linear PID investigation
- [x] Phase 3.2: Final PID configuration
- [x] Phase 3.3: Nonlinear nominal PID validation
- [x] Phase 3.4: Project-file cleanup and separation of final/archived PID files

### 6.2 Current Limitations

- The plant model currently neglects coil resistance, inductance, actuator delay, and sensor dynamics.
- The nominal current limit of 1 A must be confirmed against the intended hardware or reference setup.
- Velocity is available from the simulation state; an observer may be required in a practical implementation.
- PID robustness has not yet been evaluated.
- The QRI definition and weighting method have not yet been finalized.

### 6.3 Next Tasks

- [ ] Confirm modeling assumptions and actuator limits with the supervisor.
- [ ] Design the LQR controller and reference precompensator.
- [ ] Decide whether a velocity/state observer is required.
- [ ] Validate LQR on the nonlinear plant with the same current constraints.
- [ ] Design the SMC controller and provide a Lyapunov stability argument.
- [ ] Develop Adaptive Fuzzy-SMC as the main intelligent controller.
- [ ] Define nominal, uncertainty, disturbance, noise, and combined scenarios.
- [ ] Compute common metrics: overshoot, settling time, steady-state error, IAE, ISE, ITAE, RMS current, control energy, and saturation duration.
- [ ] Define and validate QRI and Safe Operating Region rules.
- [ ] Develop the GUI if time permits.

### 6.4 Next Micro-Task

**Design and validate an LQR controller using the same nonlinear plant, initial condition, reference, current limits, and performance metrics used for PID.**

---

## Appendix A: References

1. Li, H.-W., et al. (2025). Self-Tuning Dual-Layer Sliding Mode Control of Electromagnetic Suspension System. *IEEE Transactions on Intelligent Transportation Systems*.
2. JastrzÄ™bski, M., & KabziÅ„ski, J. (2024). Adaptive control of magnetic levitation system based on fuzzy inversion. *Scientific Reports*.
3. Sun, Y., et al. (2023). A Fuzzy-Logic-System-Based Cooperative Control for the Multielectromagnets Suspension System of Maglev Trains. *IEEE Transactions on Fuzzy Systems*.
4. Dong, W., et al. (2026). Simulation control analysis of a magnetic levitation flywheel rotor system based on a fuzzy PID control algorithm. *Scientific Reports*.
5. Wang, S.-M., et al. (2026). Transfer Learning-Based Deep Reinforcement Learning for Adaptive Control of Maglev Trains. *IEEE Transactions on Automation Science and Engineering*.
6. Abdollahzadeh, M., & Pourgholi, M. (2023). Adaptive fuzzy sliding mode control of magnetic levitation system based on Interval Type-2 Fuzzy Neural Network Identification with an Extended Kalmanâ€“Bucy filter. *Engineering Applications of Artificial Intelligence*.
7. Kumar, B., et al. (2025). Enhanced Position Tracking of Maglev Using Data-Driven Adaptive Control With Neural Network Disturbance Estimator. *IEEE Transactions on Industry Applications*.
8. Su, X., et al. (2023). Fuzzy adaptive terminal sliding mode control based on recurrent neural network compensation for a maglev system. *Engineering Applications of Artificial Intelligence*.

---

*End of Project Log â€” update after each controller-design and validation milestone.*