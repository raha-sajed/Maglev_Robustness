# Maglev Robustness Study — Project Log

**Project Title:** Nonlinear and Intelligent Control of a Magnetic Levitation (Maglev) System: A Comparative Study of PID, LQR, SMC, and Adaptive Fuzzy-SMC Controllers

**Author:** [Your Name]
**Institution:** [Your University]
**Supervisor:** [Supervisor Name]
**Start Date:** [Date]
**Last Updated:** [Date]

---

## Table of Contents

1. [Project Overview](#1-project-overview)
2. [Phase 0: Project Setup](#2-phase-0-project-setup)
3. [Phase 1: Literature Review](#3-phase-1-literature-review)
4. [Phase 2: Mathematical Modeling](#4-phase-2-mathematical-modeling)
5. [Current Status & Next Steps](#5-current-status--next-steps)

---

## 1. Project Overview

### 1.1 Research Question

**Main Question:**  
In a nonlinear and unstable Maglev system, which of the controllers PID, LQR, SMC, and Adaptive Fuzzy-SMC exhibits the greatest robustness against **simultaneous** parametric uncertainties, external disturbances, and measurement noise — and how can this robustness be quantified?

### 1.2 Research Gaps Identified

1. **Lack of systematic analysis against simultaneous uncertainties** — most studies test one uncertainty at a time.
2. **Lack of systematic parameter tuning rules** — advanced controllers rely on trial-and-error.
3. **Absence of a quantitative robustness index (QRI)** — "robustness" claims are rarely quantified.

### 1.3 Proposed Contributions

- Define a **Quantitative Robustness Index (QRI)** for fair controller comparison.
- Design a **combined uncertainty scenario** (mass variation + disturbance + noise).
- Identify the **Safe Operating Region** for each controller.
- Provide a reproducible MATLAB/Simulink implementation with a GUI.

---

## 2. Phase 0: Project Setup

### 2.1 Directory Structure

Maglev_Robustness/
├── Literature/ # PDFs + Literature_Matrix.csv + Gap_Analysis.txt
├── Model/ # maglev_ode.m, init_params.m, linearize_system.m
├── Controllers/ # PID, LQR, SMC, Adaptive_Fuzzy_SMC
├── Experiments/ # Scenario definitions & data
├── Results/ # Simulation outputs
├── Report/ # Final report documents
├── GUI/ # App Designer files
├── Scripts/ # Utility scripts
└── PROJECT_LOG.md # This filetext


### 2.2 Tools Verified

- MATLAB R20XX with:
  - Simulink
  - Control System Toolbox
  - Fuzzy Logic Toolbox
  - Optimization Toolbox
  - MATLAB App Designer
- Git (version control)

---

## 3. Phase 1: Literature Review

### 3.1 Literature Matrix (8 Key Papers)

| ID | Paper (Short) | Year | Journal | Method |
|:--:|:---|:--:|:---|:---|
| 1 | Self-Tuning Dual-Layer SMC | 2025 | IEEE TITS | Adaptive dual-layer SMC + FL estimator |
| 2 | Adaptive Fuzzy Inversion | 2024 | Sci Rep (Nature) | Fuzzy model inversion + Lyapunov adaptation |
| 3 | Fuzzy Cooperative Control | 2023 | IEEE TFS | Adaptive fuzzy cooperative + FLS compensator |
| 4 | Fuzzy PID for Flywheel Rotor | 2026 | Sci Rep (Nature) | Optimized Fuzzy PID + event-triggered update |
| 5 | TL-DRL for Maglev Control | 2026 | IEEE TASE | Deep RL + Transfer Learning (TD3) |
| 6 | FSMCF2NN + EKBF | 2023 | Eng App AI | Type-2 Fuzzy NN + Extended Kalman-Bucy filter |
| 7 | DTASTC + RBF + PPF | 2025 | IEEE TIA | Data-driven adaptive super-twisting SMC + RBF |
| 8 | FATSMC + Full-Regulated RNN | 2023 | Eng App AI | Fuzzy adaptive terminal SMC + RNN compensator |

### 3.2 Research Gaps (Summary)

**Gap 1 — Simultaneous Uncertainties:**  
Existing studies evaluate controllers against *one* uncertainty at a time (mass OR disturbance OR noise). No systematic study tests the *combined* effect.

**Gap 2 — Systematic Parameter Tuning:**  
Advanced controllers (SMC, fuzzy, NN, DRL) rely on trial-and-error tuning. Multiple papers explicitly acknowledge this limitation.

**Gap 3 — Quantitative Robustness Index:**  
Many papers claim "robustness" without providing a quantitative metric. A standardized index (QRI) is needed for fair comparison.

### 3.3 Key Insights for Methodology

- **SMC-based methods** dominate the literature for their robustness to matched uncertainties.
- **Fuzzy and neural approaches** are increasingly used to reduce chattering and eliminate the need for a precise model.
- **Data-driven methods (DRL)** achieve high performance but lack mathematical stability proofs and are computationally expensive.
- **The combination of fuzzy logic with SMC** (our proposed method) is well-supported by recent literature.

---

## 4. Phase 2: Mathematical Modeling

### 4.1 Nonlinear System Model

The Maglev system dynamics (vertical motion of the levitated ball):

m·ẍ = m·g − (k·i²)/x²text


where:
- `m`  = ball mass (kg)
- `g`  = gravitational acceleration (m/s²)
- `k`  = electromagnetic force constant (N·m²/A²)
- `i`  = coil current (A)
- `x`  = air gap / ball position (m)

### 4.2 State-Space Representation

Define states:
- `x₁ = x`  (position)
- `x₂ = ẋ`  (velocity)

ẋ₁ = x₂
ẋ₂ = g − (k/m)·(i²/x₁²)text


### 4.3 Equilibrium Point

At equilibrium (`ẋ₂ = 0`):
i₀ = sqrt( (m·g·x₀²) / k )text


### 4.4 Numerical Parameters

| Parameter | Value | Unit |
|:---|:---:|:---|
| `m` | 0.1 | kg |
| `g` | 9.81 | m/s² |
| `k` | 6.146 × 10⁻⁴ | N·m²/A² |
| `x₀` | 0.008 | m (8 mm) |
| `i₀` | 0.3196 | A |

### 4.5 Open-Loop Instability (Verification)

**Simulation setup:**
- Initial position: `x(0) = 9 mm` (1 mm off from equilibrium)
- Initial velocity: `ẋ(0) = 0`
- Constant current: `i = i₀ = 0.3196 A`
- Simulation time: 3 s

**Result:**
- Final position: **42.85 m** (ball falls away)
- Final velocity: **28.99 m/s**
- **Conclusion:** System is **open-loop unstable**, as expected.

### 4.6 Linearization Around Equilibrium

The linearized state-space matrices:

A = [ 0, 1 ]
[ 2g/x₀, 0 ]
B = [ 0 ]
[ −2g/i₀ ]text


**Numerical values:**

A = [ 0, 1 ]
[ 2452.5, 0 ]
B = [ 0 ]
[ −61.3862 ]text


### 4.7 Eigenvalue Analysis

| Eigenvalue | Value | Interpretation |
|:---:|:---:|:---|
| λ₁ | +49.52 | **Unstable mode** |
| λ₂ | −49.52 | Stable mode |

**Saddle-point behavior** — the system is inherently unstable with one positive real eigenvalue.

### 4.8 MATLAB Files Created

| File | Purpose |
|:---|:---|
| `Model/maglev_ode.m` | Nonlinear ODE function |
| `Model/init_params.m` | Parameter definitions |
| `Model/test_open_loop.m` | Open-loop instability demonstration |
| `Model/linearize_system.m` | Linearization & eigenvalue analysis |

---

## 5. Current Status & Next Steps

### 5.1 Completed

- [x] Phase 0: Project setup (directories, Git, toolboxes)
- [x] Phase 1: Literature review (8 papers, gap analysis)
- [x] Phase 2.1: Nonlinear model implementation
- [x] Phase 2.2: Open-loop instability verification
- [x] Phase 2.3: Linearization & eigenvalue analysis

### 5.2 In Progress

- [ ] Phase 2.4: Controllability & observability analysis
- [ ] Phase 2.5: Simulink model construction

### 5.3 Upcoming

- [ ] Phase 3: Controller design (PID, LQR, SMC, Adaptive Fuzzy-SMC)
- [ ] Phase 4: Experimental scenarios & simulations
- [ ] Phase 5: Quantitative metrics & QRI
- [ ] Phase 6: Robustness & sensitivity analysis
- [ ] Phase 7: GUI development
- [ ] Phase 8: Final report & presentation

### 5.4 Next Micro-Task

**Task 2.2.2:** Verify controllability and observability of the linearized system.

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
### Phase 3.1: PID Controller Design for Linearized Model

A PID controller was designed for the linearized Maglev system as a classical baseline controller. Since the open-loop system contains an unstable pole at +49.52 rad/s, conventional tuning methods such as Ziegler-Nichols are not directly applicable.

An initial pidtune design with a target bandwidth of 50 rad/s failed to stabilize the system. The result showed infinite peak response and undefined time-domain performance metrics. This confirmed that the selected bandwidth was too close to the unstable pole of the plant.

The design was then revised using a higher target bandwidth of 200 rad/s and a desired phase margin of 75 degrees. The resulting PID gains were:

- Kp = -178.9900
- Ki = -2356.4477
- Kd = -3.3989

The closed-loop response became stable with:

- Rise time = 0.0066 s
- Settling time = 0.1312 s
- Overshoot = 31.81 %

A second PID design based on manual pole placement was also tested with desired poles [-20, -30, -40]. After correcting the sign convention, the resulting controller placed the closed-loop poles exactly at the desired locations. However, the step response showed a high overshoot of 91.15 %, making it less suitable as the baseline PID controller.

Therefore, the pidtune-based PID controller with BW = 200 rad/s and PM = 75 degrees was selected as the preferred linear PID baseline. The next step is to test this PID controller on the nonlinear Maglev model and evaluate its performance under actuator saturation, parameter uncertainty, disturbance, and measurement noise.
### Phase 3.2: PID Validation on Nonlinear Simulink Model

The PID controller designed from the linearized model was tested on the nonlinear Maglev Simulink model. The control input was implemented as:

i = i0 + Δi

where Δi is the PID output. A saturation block was used to limit the physical coil current to 0–1 A.

Simulation conditions:
- Initial position: 9 mm
- Reference position: 8 mm
- Initial velocity: 0 m/s
- Simulation time: 2 s

Results:
- Steady-state position: 8.000 mm
- Steady-state error: 0.000061 mm
- Rise time: 0.006232 s
- Settling time: 0.236910 s
- Overshoot: 126.14 %
- Steady-state current: 0.319588 A
- Maximum current: 0.838496 A
- Minimum current: 0 A

Conclusion:
The nonlinear simulation confirms that the PID controller can stabilize the Maglev system around the operating point. However, the transient response shows large overshoot and the control current reaches the lower saturation limit. Therefore, PID is acceptable as a baseline controller, but more advanced controllers are expected to improve transient performance and robustness.

# PID Controller

## Final nominal gains

- Kp = -67.05852956
- Ki = -408.99465046
- Kd = -2.68710611
- N = 1000
- Anti-windup: Back-calculation
- Kb = 20
- Current limits: 0–1 A

## Nominal simulation

- Initial position: 9 mm
- Reference: 8 mm
- Initial velocity: 0 m/s

## Results

- Rise time: 0.010724 s
- Settling time: 0.731806 s
- Overshoot: 9.85 %
- Steady-state error: 0.000078 mm
- Minimum position: 7.9015 mm
- Maximum position: 9.0000 mm
- Maximum current: 1.0000 A
- Minimum current: 0.087763 A
- Steady-state current: 0.320300 A

## Notes

The actuator reaches the upper current limit briefly at the
beginning of the response. The controller then exits saturation
and stabilizes the nonlinear plant.