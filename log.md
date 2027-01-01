# Updated Project Log for Defense V2 — Maglev Robustness Study

**Project Title:** Nonlinear and Intelligent Control of a Magnetic Levitation (Maglev) System: A Comparative Study of PID, LQI, SMC, and Adaptive Fuzzy-SMC Controllers  
**Author:** Raha Sajed  
**Institution:** K. N. Toosi University of Technology  
**Supervisor:** Dr. Hamid Khaloozadeh  
**Start Date:** 12 September 2026  
**Last Updated:** 1 January 2027

---

## Table of Contents

1. [Project Overview](#1-project-overview)  
2. [Phase 0: Project Setup](#2-phase-0-project-setup)  
3. [Phase 1: Literature Review](#3-phase-1-literature-review)  
4. [Phase 2: Mathematical Modeling and Analysis (Initial 2nd-Order Baseline)](#4-phase-2-mathematical-modeling-and-analysis)  
5. [Controller Design and Nominal Validation (2nd-Order Current-Input Baseline)](#5-phase-3-controller-design)  
6. [Current Project Status](#6-current-project-status)  
7. [Detailed Continuation Plan](#7-detailed-continuation-plan)  
8. [Chronological Engineering & Experiment Log](#8-chronological-engineering--experiment-log)  
9. [20 November 2026: Major Model Upgrade — 3rd-Order Quanser MAGLEV Plant & Cascaded PIDF+PI](#9-20-november-2026-major-model-upgrade--3rd-order-quanser-maglev-plant--cascaded-pidfpi)  
10. [References](#appendix-a-references)  
11. [Reviewed Project Artifacts](#appendix-b-reviewed-project-artifacts)  
12. [Reproducibility Record](#appendix-c-reproducibility-record)

---

## 1\. Project Overview

### 1.1 Research Question

How do PID, LQI, SMC, and Adaptive Fuzzy-SMC compare in terms of tracking performance and robustness under parametric uncertainty, external disturbances, and measurement noise in a nonlinear and open-loop unstable Maglev system?

### 1.2 Preliminary Research Gaps

The literature review identified three directions requiring further systematic investigation:

1. **Simultaneous uncertainties:** Many studies evaluate mass variation, disturbance, or measurement noise separately rather than under a combined scenario.  
2. **Systematic parameter tuning:** Advanced controllers often rely on trial-and-error tuning or application-specific parameter selection.  
3. **Quantitative robustness comparison:** Robustness is frequently described qualitatively, while a normalized comparison index could support a fairer evaluation.

These gaps are preliminary and will be refined as the literature review expands.

### 1.3 Proposed Contributions

- Develop and validate a reproducible nonlinear Maglev model, progressing from a 2nd-order current-input benchmark to a realistic **3rd-order electromechanical Quanser MAGLEV plant** with voltage input and position-dependent inductance.  
- Compare PID, LQI, SMC, and Adaptive Fuzzy-SMC under identical conditions (both in single-loop 2nd-order and cascaded inner-current/outer-position 3rd-order architectures).  
- Define combined uncertainty scenarios involving parameter variation, disturbance, and noise.  
- Investigate whether a normalized quantitative robustness index (QRI) can serve as a supplementary comparison metric, subject to validation.  
- Estimate the Safe Operating Region of each controller.  
- Provide a reproducible MATLAB/Simulink implementation and interactive GUI.

### 1.4 Controller Roles

| Controller | Role in the Study |
| :---- | :---- |
| PID (Cascaded PIDF \+ PI) | Classical baseline controller |
| LQI (Cascaded LQI \+ PI) | Optimal linear baseline with integral action |
| SMC (Cascaded SMC \+ PI) | Nonlinear robust controller |
| Adaptive Fuzzy-SMC (Cascaded AFSMC \+ PI) | Main intelligent/adaptive controller |

---

## 2\. Phase 0: Project Setup

### 2.1 Directory Structure

```
Maglev_Robustness/
├── configure_all_solvers.m
├── log.md
├── toolboxes.txt
├── Model/
│   ├── init_params.m
│   ├── maglev_ode.m
│   ├── test_open_loop.m
│   ├── linearize_system.m
│   ├── check_controllability_observability.m
│   └── CURRENT_LOOP_MODEL_SELECTION_FA.md
├── Controllers/
│   ├── PID/
│   │   ├── design_pid_final.m
│   │   ├── setup_pid_simulation.m
│   │   ├── run_pid_nominal.m
│   │   ├── analyze_pid_nonlinear.m
│   │   ├── build_modular_pid_simulink.m
│   │   ├── pid_cascade_simulink_nonlinear.slx
│   │   ├── pid_final.mat
│   │   ├── pid_nominal_results.mat
│   │   └── Archive/
│   ├── LQI/
│   │   ├── design_lqi.m
│   │   ├── setup_lqi_simulation.m
│   │   ├── validate_lqi_nonlinear.m
│   │   ├── analyze_lqi_nonlinear.m
│   │   ├── build_modular_lqi_simulink.m
│   │   ├── lqi_cascade_simulink_nonlinear.slx
│   │   ├── lqi_final.mat
│   │   ├── lqi_nominal_results.mat
│   │   ├── lqi_nonlinear_validation.mat
│   │   ├── lqi_nonlinear_validation_timeseries.csv
│   │   └── Archive/
│   ├── SMC/
│   │   ├── design_smc.m
│   │   ├── setup_smc_simulation.m
│   │   ├── analyze_smc_nonlinear.m
│   │   ├── build_modular_smc_simulink.m
│   │   ├── verify_smc_stability.m
│   │   ├── smc_cascade_simulink_nonlinear.slx
│   │   ├── smc_final.mat
│   │   ├── smc_nominal_results.mat
│   │   └── archive/
│   └── Adaptive_Fuzzy_SMC/
│       ├── design_afsmc.m
│       ├── afsmc_fuzzy_basis.m
│       ├── afsmc_controller_simulink.m
│       ├── setup_afsmc_simulation.m
│       ├── analyze_afsmc_nonlinear.m
│       ├── build_modular_afsmc_simulink.m
│       ├── afsmc_cascade_simulink_nonlinear.slx
│       ├── afsmc_final.mat
│       ├── afsmc_nominal_results.mat
│       └── archive/
├── Experiments/
│   ├── compare_4controllers_3rd_order.m
│   ├── comparison_4ctrl_3rd_order_12s.mat
│   ├── rerun_pid_lqi_nominal.m
│   ├── pid_lqi_nominal_standardized_results.mat
│   ├── pid_lqi_nominal_standardized_comparison.csv
│   ├── 3rd_order-model/
│   │   ├── run_noise_4controllers_3rd_order.m
│   │   ├── run_ekf_comparison_3rd_order.m
│   │   └── compare_phased_ideal_vs_ekf_q001.m
│   └── Robustness/
├── GUI/
│   ├── maglev_dashboard_gui.m
│   └── Archive/
├── Results/
│   └── 3rd_Order_Quanser/
│       ├── Noise_AWGN/
│       ├── Estimator_EKF/
│       └── Combined_EKF_Phased/
├── Literature/
├── Report/
├── Scripts/
└── Legacy_2ndOrder_CurrentInput/
    ├── Controllers/
    ├── Experiments/
    ├── GUI/
    ├── Model/
    ├── Report/
    └── Results/
```

Generated Simulink cache files (`*.slxc`, `slprj/`), MATLAB autosave backups (`*.asv`), and temporary Office lock files (`~$*`) are excluded from version control.

### 2.2 Tools

- MATLAB (R2022a / R2025b on Apple Silicon macOS) with:  
  - Simulink  
  - Control System Toolbox  
  - Fuzzy Logic Toolbox  
  - Optimization Toolbox  
  - App Designer  
- Git for version control

---

## 3\. Phase 1: Literature Review

### 3.1 Literature Matrix

| ID | Paper | Year | Journal | Method |
| ----: | :---- | ----: | :---- | :---- |
| 1 | Self-Tuning Dual-Layer SMC | 2025 | IEEE TITS | Adaptive dual-layer SMC with a fuzzy-logic estimator |
| 2 | Adaptive Fuzzy Inversion | 2024 | Scientific Reports | Fuzzy model inversion with Lyapunov adaptation |
| 3 | Fuzzy Cooperative Control | 2023 | IEEE TFS | Adaptive fuzzy cooperative control with an FLS compensator |
| 4 | Fuzzy PID for Flywheel Rotor | 2026 | Scientific Reports | Optimized fuzzy PID with event-triggered update |
| 5 | TL-DRL for Maglev Control | 2026 | IEEE TASE | Deep reinforcement learning with transfer learning |
| 6 | FSMCF2NN \+ EKBF | 2023 | Engineering Applications of AI | Type-2 fuzzy neural network with an Extended Kalman–Bucy filter |
| 7 | DTASTC \+ RBF \+ PPF | 2025 | IEEE TIA | Adaptive super-twisting SMC with an RBF estimator |
| 8 | FATSMC \+ Regulated RNN | 2023 | Engineering Applications of AI | Fuzzy adaptive terminal SMC with RNN compensation |
| 9 | Sim et al. (AEKF \+ SMC) | 2025 | IEEE Access | Simultaneous estimation of velocity and mass using Augmented EKF |

---

## 4\. Phase 2: Mathematical Modeling and Analysis (Initial 2nd-Order Baseline)

> **Architectural Note for Defense:** Sections 4 and 5 document the completed **Phase A (2nd-Order Current-Input Baseline)** where coil current \$i\$ was treated directly as the control input. To address hardware realism, actuator voltage limits (\$\\pm 24\\text{ V}\$), coil resistance/inductance, and current-loop dynamics, the project was subsequently upgraded in **Section 9** to a **3rd-Order Electromechanical Quanser MAGLEV Model** with a cascaded control architecture.

### 4.1 Initial 2nd-Order Nonlinear Model

\$\$ m\\ddot{x} \= mg \- \\frac{ki^2}{x^2} \$\$

State-space representation (\$x\_1 \= x, x\_2 \= \\dot{x}\$):

\$\$ \\dot{x}\_1 \= x\_2, \\qquad \\dot{x}\_2 \= g \- \\frac{k}{m}\\frac{i^2}{x\_1^2} \$\$

### 4.2 Initial 2nd-Order Equilibrium and Parameters

At equilibrium (\$\\dot{x}\_2 \= 0\$), \$i\_0 \= \\sqrt{\\frac{mgx\_0^2}{k}}\$.

| Parameter | Value | Unit |
| :---- | ----: | :---- |
| \$m\$ | 0.1 | kg |
| \$g\$ | 9.81 | m/s² |
| \$k\$ | \$6.146 \\times 10^{-4}\$ | N·m²/A² |
| \$x\_0\$ | 0.008 | m |
| \$i\_0\$ | 0.319616 | A |

### 4.3 Open-Loop Instability and Linearization (2nd-Order)

- Open-loop simulation from \$x(0) \= 9\\text{ mm}\$ around \$x\_0 \= 8\\text{ mm}\$ diverged rapidly (\$x(3) \\approx 42.85\\text{ m}\$), confirming saddle-point instability.  
- Linearized matrices around \$(x\_0, i\_0)\$: \$\$ A \= \\begin{bmatrix} 0 & 1 \\ 2g/x\_0 & 0 \\end{bmatrix} \= \\begin{bmatrix} 0 & 1 \\ 2452.5 & 0 \\end{bmatrix}, \\qquad B \= \\begin{bmatrix} 0 \\ \-2g/i\_0 \\end{bmatrix} \= \\begin{bmatrix} 0 \\ \-61.3862 \\end{bmatrix} \$\$  
- Eigenvalues: \$\\lambda\_{1,2} \= \\pm 49.5227\\text{ s}^{-1}\$. Full controllability and observability verified (\$\\mathrm{rank}(Co) \= \\mathrm{rank}(Ob) \= 2\$).

---

## 5\. Phase 3: Controller Design and Nominal Validation (2nd-Order Baseline)

### 5.1 Standardized Four-Controller Nominal Comparison (2nd-Order Plant)

All four controllers were evaluated under identical 2nd-order conditions (\$x(0) \= 9\\text{ mm}\$, \$x\_{\\mathrm{ref}} \= 8\\text{ mm}\$, \$i \\in \[0, 1\]\\text{ A}\$, \$T \= 2\\text{ s}\$, `ode45`, `RelTol=1e-8`, `AbsTol=1e-10`):

| Metric | PID | LQI | SMC | AFSMC |
| :---- | ----: | ----: | ----: | ----: |
| Rise time (s) | 0.010554 | 0.076322 | 0.048937 | 0.055696 |
| Settling time (s) | 0.732572 | 0.525291 | 0.092026 | 0.102883 |
| Overshoot (%) | 9.8495 | 16.2353 | \$\\approx 0\$ | 0.02275 |
| Steady-state error (mm) | \$4.15\\times10^{-5}\$ | \$1.18\\times10^{-7}\$ | Negligible | \$2.19\\times10^{-4}\$ |
| RMSE (mm) | 0.105833 | 0.122083 | 0.103594 | 0.120331 |
| MAE (mm) | 0.044293 | 0.041075 | 0.016249 | 0.020902 |
| IAE (m·s) | \$8.86\\times10^{-5}\$ | \$8.21\\times10^{-5}\$ | \$3.25\\times10^{-5}\$ | \$4.18\\times10^{-5}\$ |
| ISE (m²·s) | \$2.24\\times10^{-8}\$ | \$2.98\\times10^{-8}\$ | \$2.15\\times10^{-8}\$ | \$2.90\\times10^{-8}\$ |
| ITAE (m·s²) | \$2.04\\times10^{-5}\$ | \$1.30\\times10^{-5}\$ | \$7.54\\times10^{-7}\$ | \$1.56\\times10^{-6}\$ |
| Maximum current (A) | 1.000000 | 0.539288 | 0.394522 | 0.377450 |
| Minimum current (A) | 0.085913 | 0.312855 | 0.316651 | 0.317962 |
| Saturation duration (s) | 0.001335 | 0 | 0 | 0 |
| Control energy (A²·s) | \$1.172\\times10^{-3}\$ | \$8.698\\times10^{-5}\$ | \$7.591\\times10^{-5}\$ | \$7.389\\times10^{-5}\$ |

---

## 6\. Current Project Status

### 6.1 Summary of Completed 2nd-Order Robustness Campaigns

- **Parameter Uncertainty (100 runs, \$\\pm5%, \\pm10%, \\pm20%\$ on \$m, k\$):** Adjusted nontrivial pass rates were **LQI: 100.0% (18/18)**, **PID: 94.4% (17/18)**, **AFSMC: 88.9% (16/18)**, and **SMC: 77.8% (14/18)** (confirming the analytical conservative certificate limitation of fixed-gain SMC \$\\eta=2\$).  
- **External Force Disturbances (72 runs: pulse, step, sine up to 10% weight):** 72/72 common gates passed; SMC achieved the lowest peak error (\$\\le 0.00098\\text{ mm}\$), followed by LQI (\$\\le 0.0644\\text{ mm}\$), AFSMC (\$\\le 0.0959\\text{ mm}\$), and PID (\$\\le 0.3567\\text{ mm}\$).  
- **Combined Pilot (28 runs: \$\\pm5%\$ parameter mismatch \+ force pulse):** 28/28 passed common gates.  
- **State Estimation & Closed-Loop EKF Pilot:** Two-state EKF (`maglev_ekf.m`) reduced nominal noisy velocity RMS by \~52% over 1st-order differentiation and was validated in closed loop with SMC under zero noise and \$5\\ \\mu\\text{m}\$ sensor noise.  
- **GUI & LiveLab:** Programmatic dashboard (`GUI/maglev_gui.m`) with ball-electromagnet animation and live simulation laboratory (`GUI/LiveLab`) implemented and verified.

### 6.2 Resolution of Previous Technical Limitations (Model Upgrade)

In the initial 2nd-order baseline (Sections 4–6.1), the plant treated coil current \$i\$ as a direct input, neglecting coil resistance, variable inductance, amplifier voltage saturation (\$\\pm 24\\text{ V}\$), and inner current-loop dynamics. **As of 20 November 2026**, this limitation has been directly addressed by upgrading the plant model to the **3rd-order nonlinear Quanser MAGLEV electromechanical model** and implementing a **cascaded control structure** (Section 9), and on **22 November 2026** the modular Simulink model (`pid_cascade_simulink_nonlinear.slx`) was executed and validated.

---

## 7\. Detailed Continuation Plan

1. **Completed (20–22 Nov 2026):** Upgrade plant to 3rd-order nonlinear Quanser MAGLEV dynamics (\$x, \\dot{x}, I\$) with position-dependent inductance \$L\_{\\mathrm{eff}}(x) \= L \+ k/x\$; design and validate the **Cascaded PIDF (outer) \+ PI (inner)** baseline in nonlinear `ode45` simulation and modular Simulink architecture (`pid_cascade_simulink_nonlinear.slx`).  
2. **Completed (All Four Cascaded Controllers Validated):** Cascaded **PIDF+PI**, **LQI+PI**, **SMC+PI**, and **AFSMC+PI** on the 3rd-order Quanser MAGLEV plant have all been designed and validated in both nonlinear `ode45` simulation and modular Simulink block-diagram architectures (`pid_cascade_simulink_nonlinear.slx`, `lqi_cascade_simulink_nonlinear.slx`, `smc_cascade_simulink_nonlinear.slx`, and `afsmc_cascade_simulink_nonlinear.slx`). The next immediate step is launching the full 3rd-order comparative robustness & EKF campaign.  
3. **Completed (Closed-Loop EKF State Estimation & Noise Evaluations):** Standardized 12-second phased comparisons, baseline position-sensor AWGN evaluations, and closed-loop 2-state Extended Kalman Filter (EKF) comparative evaluations (With-EKF vs. Without-EKF across all four cascaded controllers under gentle \$10\\ \\mu\\text{m}\$ and aggressive \$60\\ \\mu\\text{m}\$ AWGN) have been completed on the 3rd-order Quanser MAGLEV plant. The next active step is Safe Operating Region estimation, Normalized Quantitative Robustness Index (QRI) computation, GUI integration, and final defense package preparation.  
4. **Completed (22–27 Dec 2026 — Interactive 3rd-Order GUI Console, Final Polish & Combined Phased+AWGN+EKF Study):** Implemented and finalized the standalone real-time 3rd-order MATLAB GUI console (`maglev_dashboard_gui.m`) with manual disturbance injection, physically scaled vertical gap gauge, physical contact guards, pedestal geometry alignment, and clean legend formatting (27 Dec 2026), and completed the combined 10.5 s phased disturbance \+ 10.0 \$\\mu\\text{m}\$ AWGN \+ EKF \$q\_{\\mathrm{acc}}\$ trade-off study (`compare_phased_ideal_vs_ekf_q001.m`).  
5. **Thesis Drafting & Final Defense Package (Current Stage):** Simulation, estimation, and GUI implementations are complete; the project is now ready to transition into formal thesis drafting (with a 5-chapter thesis outline established), pending supervisor review and optional Safe Operating Region / QRI additions before finalizing the defense presentation.

---

## 8\. Chronological Engineering & Experiment Log (October 2026\)

- **5–6 October 2026:** Built and verified the external force disturbance campaign (`Results/Disturbance/nominal_force_v1/run_001`, 72/72 passing gates), solver refinement checks (24/24 passed), and comparative response plots.  
- **6–7 October 2026:** Implemented sampled position \+ 1st-order velocity estimator (`measurement_velocity_path.m`), resolved pairwise timestamp memory bottleneck via linear bracketing, and completed velocity-feedback isolation and AFSMC validation audit.  
- **8–9 October 2026:** Verified AFSMC adaptation ablation (`gamma = 1000` vs `gamma = 0`), implemented operating-envelope guard stops, adopted defense-first scope, and built `GUI/maglev_gui.m` with schematic ball-and-electromagnet playback.  
- **10–11 October 2026:** Completed and plotted the 28-case combined ideal-feedback pilot (`Results/Combined/ideal_feedback_pilot_v1/run_001`) and verified GUI single-nominal execution.  
- **12–15 October 2026:** Implemented 2-state EKF (`maglev_ekf.m`), ran 5-seed noise repeatability, model-mismatch, and \$q\$-screen studies, integrated an Estimator Comparison tab in the GUI, and validated closed-loop SMC+EKF pilots (zero-noise and \$5\\ \\mu\\text{m}\$ noise).  
- **26–29 October 2026:** Built and verified `GUI/LiveLab` for interactive online simulation, pause/resume, stop/reset, and on-demand force pulses (`Results/GUI_LiveLab/verification_20261026`).

---

## 9\. 20 November 2026: Major Model Upgrade — 3rd-Order Quanser MAGLEV Plant & Cascaded PIDF+PI

### 9.1 Motivation & Engineering Justification for Model Upgrade

To eliminate the ideal current-source simplification of the 2nd-order baseline and align the study with experimental magnetic levitation hardware (**Quanser MAGLEV**), the plant model was upgraded from a 2nd-order mechanical system to a **3rd-order coupled electromechanical system**:

| Aspect | Previous 2nd-Order Baseline | Upgraded 3rd-Order Quanser Model (20 Nov 2026\) |
| :---- | :---- | :---- |
| **State Vector** | \$\\mathbf{x} \= \[x,\\ \\dot{x}\]^\\mathsf{T} \\in \\mathbb{R}^2\$ | \$\\mathbf{x} \= \[x,\\ \\dot{x},\\ I\]^\\mathsf{T} \\in \\mathbb{R}^3\$ |
| **Control Input** | Direct coil current \$i\$ (A) | Amplifier terminal voltage \$V\$ (V) |
| **Electrical Dynamics** | Neglected (\$i \= i\_{\\mathrm{cmd}}\$ instantaneously) | Full \$RL\$ circuit with position-dependent inductance \$L\_{\\mathrm{eff}}(x) \= L \+ k/x\$ |
| **Actuator Limits** | Current saturation \$\[0, 1\]\\text{ A}\$ only | Voltage saturation \$\[-24, \+24\]\\text{ V}\$ & current limit \$\[0, 3\]\\text{ A}\$ |
| **Control Architecture** | Single-loop position controllers | **Cascaded Control:** Fast Inner Current Loop (PI) \+ Outer Position Loop (PIDF / LQI / SMC / AFSMC) |
| **Physical Parameters** | \$m=0.1\\text{ kg}\$, \$k=6.146\\times10^{-4}\$, \$x\_0=8\\text{ mm}\$ | Quanser specs: \$m=0.068\\text{ kg}\$, \$k=6.53\\times10^{-5}\\text{ N}\\cdot\\text{m}^2/\\text{A}^2\$, \$L=0.4125\\text{ H}\$, \$R=10\\ \\Omega\$, \$R\_s=1\\ \\Omega\$, \$x\_0=6\\text{ mm}\$ |

### 9.2 Third-Order Nonlinear Electromechanical Equations

The electromagnetic force is \$F\_{\\mathrm{mag}}(x, I) \= \\frac{k I^2}{2 x^2}\$, and the total coil inductance varies with air gap \$x\$ as \$L\_{\\mathrm{eff}}(x) \= L \+ \\frac{k}{x}\$. Applying Newton's second law and Kirchhoff's voltage law yields the coupled 3rd-order nonlinear state equations:

\$\$ \\begin{aligned} \\dot{x}\_1 &= x\_2 \\ \\dot{x}\_2 &= g \- \\frac{k}{2m}\\frac{x\_3^2}{x\_1^2} \\ \\dot{x}\_3 &= \\frac{-(R \+ R\_s)x\_3 \+ k\\frac{x\_2}{x\_1^2}x\_3 \+ V}{L\_{\\mathrm{eff}}(x\_1)} \\end{aligned} \$\$

where \$x\_1 \= x\$ is the ball air gap (m), \$x\_2 \= \\dot{x}\$ is ball velocity (m/s), \$x\_3 \= I\$ is coil current (A), \$R \= 10\\ \\Omega\$ is coil resistance, \$R\_s \= 1\\ \\Omega\$ is current-sense resistor, and \$V \\in \[-24, \+24\]\\text{ V}\$ is the applied coil voltage.

### 9.3 Equilibrium Point and Linearized 3rd-Order State-Space Model

At the nominal Quanser operating gap \$x\_0 \= 0.006\\text{ m}\$ (\$6.0\\text{ mm}\$) with \$\\dot{x}\_1 \= \\dot{x}\_2 \= \\dot{x}\_3 \= 0\$:

\$\$ I\_0 \= x\_0 \\sqrt{\\frac{2mg}{k}} \= 0.857627\\text{ A}, \\qquad V\_0 \= (R \+ R\_s) I\_0 \= 9.433901\\text{ V} \$\$

Linearizing around \$(x\_0, 0, I\_0, V\_0)\$ with equilibrium effective inductance \$L\_{\\mathrm{eff},0} \= L \+ \\frac{k}{x\_0} \= 0.423383\\text{ H}\$ and back-EMF coupling gives \$\\Delta\\dot{\\mathbf{x}} \= A\\Delta\\mathbf{x} \+ B\\Delta V\$:

\$\$ A \= \\begin{bmatrix} 0 & 1 & 0 \\ \\frac{2g}{x\_0} & 0 & \-\\frac{2g}{I\_0} \\ 0 & \\frac{k I\_0}{x\_0^2 L\_{\\mathrm{eff},0}} & \-\\frac{R \+ R\_s}{L\_{\\mathrm{eff},0}} \\end{bmatrix} \= \\begin{bmatrix} 0 & 1 & 0 \\ 3270.0 & 0 & \-22.8771 \\ 0 & 3.6736 & \-25.9842 \\end{bmatrix}, \\qquad B \= \\begin{bmatrix} 0 \\ 0 \\ \\frac{1}{L\_{\\mathrm{eff},0}} \\end{bmatrix} \= \\begin{bmatrix} 0 \\ 0 \\ 2.3619 \\end{bmatrix} \$\$

- **Open-loop eigenvalues:** \$\\lambda\_1 \= \+56.6777\\text{ s}^{-1}\$ (unstable mechanical mode), \$\\lambda\_2 \= \-55.7914\\text{ s}^{-1}\$ (stable mechanical mode), and \$\\lambda\_3 \= \-26.8675\\text{ s}^{-1}\$ (electrical coil mode), matching `Model/linearize_system.m` with \$L\_{\\mathrm{eff},0}\$ and back-EMF coupling.

### 9.4 Cascaded Controller Design via Analytical Pole Placement

1. **Inapplicability of Classical Heuristic Tuning (Defense Justification):**  
   - **Ziegler–Nichols (Step-Response / Ultimate-Gain):** Inapplicable because the open-loop plant has a right-half-plane pole (\$\\lambda\_1 \= \+56.87\\text{ s}^{-1}\$) and produces no bounded open-loop step response, while pure proportional feedback yields purely imaginary roots without damping.  
   - **Lambda / IMC Tuning:** Standard pole-zero cancellation cannot cancel unstable open-loop poles without internal instability.  
2. **Inner Current Loop (PI \+ Feedforward \$V\_0\$ \+ Anti-Windup):**  
   - Designed for fast time-scale separation (\$\\omega\_{ne} \= 350\\text{ rad/s} \\gg \\omega\_{nb}\$, \$\\zeta\_e \= 0.80\$, target \$PO \\le 1.5%\$, \$t\_p \= 0.015\\text{ s}\$) so that \$I(t)\$ rapidly tracks \$I\_{\\mathrm{ref}}(t)\$ despite the large coil inductance (\$L \= 0.4125\\text{ H}\$) and quadratic force sensitivity (\$F \\propto I^2\$): \$\$ k\_{pe} \= 2\\zeta\_e \\omega\_{ne} L \- (R \+ R\_s) \= 220.0\\text{ V/A}, \\qquad k\_{ie} \= \\omega\_{ne}^2 L \= 50531.25\\text{ V/(A}\\cdot\\text{s)}, \\qquad K\_{bi} \= \\frac{k\_{ie}}{k\_{pe}} \= 229.6875\\text{ s}^{-1} \$\$  
   - Control law: \$V \= \\operatorname{sat}\!\\left(V\_0 \+ k\_{pe} e\_i \+ \\int \\left\[k\_{ie} e\_i \+ K\_{bi}(V \- V\_{\\mathrm{unsat}})\\right\] dt,\\ \-24,\\ \+24\\right)\$, where \$e\_i \= I\_{\\mathrm{ref}} \- I\$.  
3. **Outer Position Loop (PIDF \+ Feedforward \$I\_0\$ \+ Anti-Windup):**  
   - Assuming inner-loop tracking (\$I \\approx I\_{\\mathrm{ref}}\$), analytical pole placement of the 3rd-order closed-loop characteristic polynomial \$(s^2 \+ 2\\zeta\_b \\omega\_{nb} s \+ \\omega\_{nb}^2)(s \+ p\_0)\$ with \$\\zeta\_b \= 0.69\$, \$\\omega\_{nb} \= 19.3\\text{ rad/s}\$, and \$p\_0 \= 40\\text{ rad/s}\$ yields: \$\$ K\_p \= \-205.7890\\text{ A/m}, \\qquad K\_i \= \-651.2897\\text{ A/(m}\\cdot\\text{s)}, \\qquad K\_d \= \-2.9127\\text{ A}\\cdot\\text{s/m}, \\qquad N \= 500\\text{ s}^{-1}, \\qquad K\_b \= 50\\text{ s}^{-1} \$\$  
   - Control law: \$I\_{\\mathrm{ref}} \= \\operatorname{sat}\!\\left(I\_0 \+ K\_p e\_x \+ \\int \\left\[K\_i e\_x \+ K\_b(I\_{\\mathrm{ref}} \- I\_{\\mathrm{unsat}})\\right\] dt \+ \\mathcal{L}^{-1}\!\\left{\\frac{K\_d N s}{s \+ N} E\_x(s)\\right},\\ 0,\\ 3\\right)\$, where \$e\_x \= x\_{\\mathrm{ref}} \- x\$.

### 9.5 Nonlinear Simulation Validation (`ode45`) & Modular Simulink Architecture

The cascaded PIDF+PI controller was validated on the full 3rd-order nonlinear Quanser plant (`design_pid_final.m`, `run_pid_nominal.m`, `analyze_pid_nonlinear.m`) from \$x(0) \= 7.0\\text{ mm}\$ to \$x\_{\\mathrm{ref}} \= 6.0\\text{ mm}\$ (\$v(0) \= 0\$, \$I(0) \= I\_0\$) over \$T \= 2\\text{ s}\$:

| Metric | Value | Unit / Notes |
| :---- | ----: | :---- |
| Initial position \$x(0)\$ | 7.0000 | mm (\$0.007000\\text{ m}\$) |
| Reference position \$x\_{\\mathrm{ref}}\$ | 6.0000 | mm (\$0.006000\\text{ m}\$) |
| Steady-state position | 6.0000 | mm (\$0.006000\\text{ m}\$) |
| Steady-state error | \$4.662376 \\times 10^{-12}\$ | m (\$0.000000\\text{ mm}\$) |
| Maximum position | 7.0328 | mm (excursion above initial: \$0.0328\\text{ mm}\$) |
| Minimum position | 5.6583 | mm (excursion below target: \$0.3417\\text{ mm}\$) |
| Rise time | 0.042492 | s |
| Settling time | 0.292024 | s (meets \$\< 0.30\\text{ s}\$ spec) |
| Overshoot | 34.17 | % (due to standard PIDF numerator zeros without setpoint weighting) |
| Steady-state current | 0.857627 | A (range \$\[0.803621, 1.127202\]\\text{ A}\$) |
| Current saturation duration | 0.000000 | s (well within \$\[0, 3\]\\text{ A}\$) |
| Steady-state voltage | 9.433901 | V (range \$\[5.899074, 24.000000\]\\text{ V}\$) |
| Voltage saturation duration | 0.007794 | s (brief initial transient clipping at \$+24\\text{ V}\$) |
| RMS \$\\Delta i\$ | 0.025852 | A |
| RMS \$\\Delta v\$ | 0.980258 | V |
| Control energy (\$\\int \\Delta i^2 dt\$) | \$1.336627 \\times 10^{-3}\$ | \$\\text{A}^2\\cdot\\text{s}\$ |
| IAE | \$8.682430 \\times 10^{-5}\$ | m·s |
| ISE | \$4.406077 \\times 10^{-8}\$ | m²·s |
| ITAE | \$8.620817 \\times 10^{-6}\$ | m·s² |

#### Engineering & Simulink Environment Notes (20 Nov 2026\)

- **Visual Response Review:** Four-panel response plot (`Nonlinear Quanser Maglev Response with Cascaded PID+PI Controller`) confirmed smooth convergence within \$0.292\\text{ s}\$, rapid tracking of \$I\_{\\mathrm{ref}}\$ by \$I\_{\\mathrm{actual}}\$ after brief \$24\\text{ V}\$ amplifier clipping (\$7.79\\text{ ms}\$), and zero steady-state offset.  
- **Modular Simulink Architecture:** Resolved macOS Apple Silicon / MATLAB R2025b Java Runtime (`JRE`) configuration for Simulink model saving and authored `build_modular_pid_simulink.m` to generate `pid_cascade_simulink_nonlinear.slx` with three visual subsystems (`Outer_Loop_Position_PIDF`, `Inner_Loop_Current_PI`, and `Quanser_Maglev_Plant`) using standard Simulink blocks (`Sum`, `Gain`, `Integrator`, `Transfer Fcn`, `Saturation`) for the controllers and a 3-state nonlinear ODE block for the plant.

#### Modular Simulink Execution & Validation (22 Nov 2026\)

After resolving signal-dimension compilation on `Maglev_Dynamics` and incorporating \$L\_{\\mathrm{eff}}(x) \= L \+ k/x\$ into the coil-current derivative, the modular Simulink model (`pid_cascade_simulink_nonlinear.slx`) was executed and analyzed (`analyze_pid_nonlinear.m`) under identical nominal conditions (\$x(0) \= 7.0\\text{ mm}\$, \$x\_{\\mathrm{ref}} \= 6.0\\text{ mm}\$, \$T \= 2\\text{ s}\$):

| Metric | Simulink Value | Unit / Notes |
| :---- | ----: | :---- |
| Initial position \$x(0)\$ | 7.0000 | mm (\$0.007000\\text{ m}\$) |
| Reference position \$x\_{\\mathrm{ref}}\$ | 6.0000 | mm (\$0.006000\\text{ m}\$) |
| Steady-state position | 6.0000 | mm (\$0.006000\\text{ m}\$) |
| Steady-state error | \$2.438508 \\times 10^{-9}\$ | m (\$0.000002\\text{ mm}\$) |
| Maximum position | 7.0342 | mm (excursion above initial: \$0.0342\\text{ mm}\$) |
| Minimum position | 5.6580 | mm (excursion below target: \$0.3420\\text{ mm}\$) |
| Rise time | 0.042402 | s |
| Settling time | 0.292429 | s |
| Overshoot | 34.20 | % |
| Steady-state current | 0.857663 | A (range \$\[0.803570, 1.126873\]\\text{ A}\$) |
| Current saturation duration | 0.000000 | s |
| Steady-state voltage | 9.425657 | V (range \$\[5.880079, 24.000000\]\\text{ V}\$) |
| Voltage saturation duration | 0.008676 | s |
| RMS \$\\Delta i\$ | 0.026028 | A |
| RMS \$\\Delta v\$ | 1.004847 | V |
| Control energy (\$\\int \\Delta i^2 dt\$) | \$1.354951 \\times 10^{-3}\$ | \$\\text{A}^2\\cdot\\text{s}\$ |
| IAE | \$8.703352 \\times 10^{-5}\$ | m·s |
| ISE | \$4.440473 \\times 10^{-8}\$ | m²·s |
| ITAE | \$8.611191 \\times 10^{-6}\$ | m·s² |

The Simulink 4-panel response plot closely matches the `ode45` script validation, confirming consistency between the modular block-diagram implementation (`pid_cascade_simulink_nonlinear.slx`) and the analytical nonlinear equations.

### 9.6 Cascaded LQI+PI Design & 3rd-Order Nonlinear Validation (22 Nov 2026\)

The optimal linear baseline controller (**Cascaded LQI \+ PI**) was designed and validated on the full 3rd-order nonlinear Quanser MAGLEV plant under identical conditions (\$x(0) \= 7.0\\text{ mm}\$, \$x\_{\\mathrm{ref}} \= 6.0\\text{ mm}\$, \$T \= 2\\text{ s}\$, `ode45`). The plant parameters match the 3rd-order electromechanical Quanser specification (\$m \= 0.068\\text{ kg}\$, \$g \= 9.81\\text{ m/s}^2\$, \$k \= 6.53 \\times 10^{-5}\\text{ N}\\cdot\\text{m}^2/\\text{A}^2\$, \$L \= 0.4125\\text{ H}\$ with variable inductance \$L\_{\\mathrm{eff}}(x) \= L \+ k/x\$, \$x\_0 \= 6.0\\text{ mm}\$, \$I\_0 \= 0.857627\\text{ A}\$, \$V\_0 \= 9.433901\\text{ V}\$, current limits \$\[0, 3\]\\text{ A}\$, voltage limits \$\[-24, \+24\]\\text{ V}\$).

#### Augmented System, Optimal Weights & Closed-Loop Stability

4. **Augmented Controllability:** The augmented mechanical state system \$\\dot{\\mathbf{z}} \= A\_a \\mathbf{z} \+ B\_a u\$ (where \$\\mathbf{z} \= \[x\_1,\\ x\_2,\\ x\_i\]^\\mathsf{T}\$ and \$\\dot{x}\_i \= x\_{\\mathrm{ref}} \- x\_1\$) has rank 3 of 3\.  
5. **LQR Weighting Matrices:** \$Q \= \\operatorname{diag}(\[1 \\times 10^5,\\ 50,\\ 2 \\times 10^7\])\$, \$R \= 1\$.  
6. **Outer-Loop LQI Gains:** \$K\_1 \= \-602.3456023219\\text{ A/m}\$, \$K\_2 \= \-10.1320942078\\text{ A}\\cdot\\text{s/m}\$, \$K\_3 \= \-4472.1359549996\\text{ A/(m}\\cdot\\text{s)}\$.  
7. **Inner-Loop PI Gains:** \$k\_{pe} \= 220.0\\text{ V/A}\$, \$k\_{ie} \= 50531.25\\text{ V/(A}\\cdot\\text{s)}\$, \$K\_{bi} \= 229.6875\\text{ s}^{-1}\$.  
8. **Complete 5th-Order Cascaded Poles:** \$-186.61 \\pm 361.19i\$, \$-13.53\$, \$-43.05\$, \$-130.20\$ (all left-half-plane, ensuring asymptotic stability).

#### Nonlinear Validation Metrics (`ode45`)

| Metric | Cascaded LQI Value | Unit / Notes |
| :---- | ----: | :---- |
| Initial position \$x(0)\$ | 7.0000 | mm (\$0.007000\\text{ m}\$) |
| Reference position \$x\_{\\mathrm{ref}}\$ | 6.0000 | mm (\$0.006000\\text{ m}\$) |
| Steady-state position | 6.0000 | mm (\$0.006000\\text{ m}\$) |
| Steady-state error | \$9.142848 \\times 10^{-15}\$ | m (\$0.000000\\text{ mm}\$) |
| Maximum position | 7.0345 | mm (excursion above initial: \$0.0345\\text{ mm}\$) |
| Minimum position | 5.7817 | mm (excursion below target: \$0.2183\\text{ mm}\$) |
| Rise time | 0.039825 | s |
| Settling time | 0.289356 | s (meets \$\< 0.30\\text{ s}\$ spec) |
| Overshoot | 21.83 | % |
| RMSE | 0.115868 | mm (\$1.158683 \\times 10^{-1}\\text{ mm}\$) |
| MAE | 0.027493 | mm (\$2.749298 \\times 10^{-2}\\text{ mm}\$) |
| IAE | \$5.498596 \\times 10^{-5}\$ | m·s |
| ISE | \$2.685092 \\times 10^{-8}\$ | m²·s |
| ITAE | \$4.326610 \\times 10^{-6}\$ | m·s² |
| RMS \$\\Delta i\$ | 0.028661 | A |
| RMS \$\\Delta v\$ | 1.822526 | V |
| Control energy (\$\\int \\Delta i^2 dt\$) | \$1.642849 \\times 10^{-3}\$ | \$\\text{A}^2\\cdot\\text{s}\$ |
| Current range | \[0.815800, 1.276802\] | A |
| Current saturation duration | 0.000000 | s (well within \$\[0, 3\]\\text{ A}\$) |
| Voltage range | \[-18.224724, 24.000000\] | V |
| Voltage saturation duration | 0.014356 | s (brief initial transient clipping at \$+24\\text{ V}\$) |

Compared to Cascaded PIDF+PI (34.17% overshoot, IAE \= \$8.68 \\times 10^{-5}\\text{ m}\\cdot\\text{s}\$), Cascaded LQI+PI achieves significantly lower overshoot (21.83%) and lower integrated absolute error (IAE \= \$5.50 \\times 10^{-5}\\text{ m}\\cdot\\text{s}\$) while retaining sub-0.30 s settling time (\$0.289\\text{ s}\$).  
---

#### Modular Simulink Execution & Validation (22 Nov 2026\)

The modular Simulink model (`lqi_cascade_simulink_nonlinear.slx`) was executed and analyzed (`analyze_lqi_nonlinear.m`) under identical nominal conditions (\$x(0) \= 7.0\\text{ mm}\$, \$x\_{\\mathrm{ref}} \= 6.0\\text{ mm}\$, \$T \= 2\\text{ s}\$):

| Metric | Simulink Value | Unit / Notes |
| :---- | :---- | :---- |
| Initial position \$x(0)\$ | 7.0000 | mm (\$0.007000\\text{ m}\$) |
| Reference position \$x\_{\\mathrm{ref}}\$ | 6.0000 | mm (\$0.006000\\text{ m}\$) |
| Steady-state position | 6.0000 | mm (\$0.006000\\text{ m}\$) |
| Steady-state error | \$9.228729 \\times 10^{-15}\$ | m (\$0.000000\\text{ mm}\$) |
| Maximum position | 7.0344 | mm (excursion above initial: \$0.0344\\text{ mm}\$) |
| Minimum position | 5.7817 | mm (excursion below target: \$0.2183\\text{ mm}\$) |
| Rise time | 0.022967 | s |
| Settling time | 0.289316 | s |
| Overshoot | 21.83 | % |
| Steady-state current | 0.857627 | A (range \$\[0.815801, 1.271520\]\\text{ A}\$) |
| Current saturation duration | 0.000000 | s |
| Steady-state voltage | 9.433901 | V (range \$\[-18.195201, 24.000000\]\\text{ V}\$) |
| Voltage saturation duration | 0.014856 | s |
| RMS \$\\Delta i\$ | 0.028660 | A |
| RMS \$\\Delta v\$ | 1.829373 | V |
| Control energy (\$\\int \\Delta i^2 dt\$) | \$1.642760 \\times 10^{-3}\$ | \$\\text{A}^2\\cdot\\text{s}\$ |
| RMSE | 0.1158685 | mm (\$1.158685 \\times 10^{-1}\\text{ mm}\$) |
| MAE | 0.02749257 | mm (\$2.749257 \\times 10^{-2}\\text{ mm}\$) |
| IAE | \$5.498513 \\times 10^{-5}\$ | m·s |
| ISE | \$2.685102 \\times 10^{-8}\$ | m²·s |
| ITAE | \$4.326492 \\times 10^{-6}\$ | m·s² |

---

### 9.7 Cascaded SMC+PI Design & 3rd-Order Nonlinear Validation (22 Nov 2026\)

The robust nonlinear sliding mode controller (**Cascaded SMC \+ PI**) was designed and validated on the full 3rd-order nonlinear Quanser MAGLEV plant under identical nominal conditions (\$x(0) \= 7.0\\text{ mm}\$, \$x\_{\\mathrm{ref}} \= 6.0\\text{ mm}\$, \$T \= 2\\text{ s}\$, `ode45`). The plant model incorporates variable inductance \$L\_{\\mathrm{eff}}(x) \= L \+ k/x\$, actuator voltage saturation \$\[-24, \+24\]\\text{ V}\$, and coil current limits \$\[0, 3\]\\text{ A}\$.

#### Sliding Surface, Control Law & Mathematical Formulation

9. **Outer-Loop Sliding Surface:** \$s(t) \= v(t) \+ \\lambda (x(t) \- x\_{\\mathrm{ref}})\$ with sliding surface bandwidth \$\\lambda \= 50.0\\text{ s}^{-1}\$.  
10. **Reaching Parameters:** Switching gain \$\\eta \= 2.0\\text{ m/s}^2\$ and boundary layer thickness \$\\phi \= 1 \\times 10^{-4}\\text{ m/s}\$ (using continuous boundary-layer saturation \$\\operatorname{sat}(s/\\phi)\$ for chattering alleviation).  
11. **Equivalent & Reaching Current Command:** \$\$ I\_{\\mathrm{cmd}} \= \\operatorname{sat}\!\\left(\\sqrt{\\max\\\!\\left(\\frac{2 m x^2}{k}\\left\[g \+ \\lambda v \+ \\eta \\operatorname{sat}\\\!\\left(\\frac{s}{\\phi}\\right)\\right\],\\ 0\\right)},\\ 0,\\ 3\\right) \$\$  
12. **Inner Current Loop:** Fast PI tracking loop (\$k\_{pe} \= 220.0\\text{ V/A}\$, \$k\_{ie} \= 50531.25\\text{ V/(A}\\cdot\\text{s)}\$, \$K\_{bi} \= 229.6875\\text{ s}^{-1}\$, feedforward \$V\_0 \= 9.433901\\text{ V}\$, voltage clipping \$\[-24, \+24\]\\text{ V}\$).  
13. **Derivation Lesson (Force Coefficient Factor of 2):** In the Quanser electromechanical model, the electromagnetic force is \$F\_{\\mathrm{mag}} \= \\frac{k I^2}{2 x^2}\$ (in contrast to the 2nd-order baseline benchmark \$F\_{\\mathrm{mag}} \= \\frac{k i^2}{x^2}\$). Omitting the factor of 2 in \$\\frac{2 m x^2}{k}\$ when solving for \$I\_{\\mathrm{cmd}}\$ underestimates the required levitation force by 50%, causing immediate open-loop downward divergence. Restoring the exact \$2m\$ factor yields perfect Lyapunov sliding convergence.

#### Nonlinear Validation Metrics (`ode45`)

| Metric | Cascaded SMC Value | Unit / Notes |
| :---- | :---- | :---- |
| Initial position \$x(0)\$ | 7.0000 | mm (\$0.007000\\text{ m}\$) |
| Reference position \$x\_{\\mathrm{ref}}\$ | 6.0000 | mm (\$0.006000\\text{ m}\$) |
| Steady-state position | 6.0000 | mm (\$0.006000\\text{ m}\$) |
| Steady-state error | \$4.336809 \\times 10^{-18}\$ | m (\$0.000000\\text{ mm}\$) |
| Maximum position | 7.0345 | mm (excursion above initial: \$0.0345\\text{ mm}\$) |
| Minimum position | 6.0000 | mm |
| Rise time | 0.048035 | s |
| Settling time | 0.100344 | s (substantially faster than PID \$0.292\\text{ s}\$ and LQI \$0.289\\text{ s}\$) |
| Overshoot | 0.00 | % (critically damped sliding manifold behavior) |
| RMSE | 0.1238113 | mm (\$1.238113 \\times 10^{-1}\\text{ mm}\$) |
| MAE | 0.02059431 | mm (\$2.059431 \\times 10^{-2}\\text{ mm}\$) |
| IAE | \$4.118862 \\times 10^{-5}\$ | m·s |
| ISE | \$3.065848 \\times 10^{-8}\$ | m²·s |
| ITAE | \$1.059895 \\times 10^{-6}\$ | m·s² |
| RMS \$\\Delta i\$ | 0.023845 | A |
| RMS \$\\Delta v\$ | 2.649886 | V |
| Control energy (\$\\int \\Delta i^2 dt\$) | \$1.137176 \\times 10^{-3}\$ | \$\\text{A}^2\\cdot\\text{s}\$ |
| Current range | \[0.783007, 1.128298\] | A |
| Current saturation duration | 0.000000 | s (well within \$\[0, 3\]\\text{ A}\$) |
| Voltage range | \[-24.000000, 24.000000\] | V |
| Voltage saturation duration | 0.025500 | s (brief transient saturation) |
| Current Total Variation (TV) | 2.030132 | A |
| Maximum \$\|s\|\$ | 0.05674079 | m/s (\$5.674079 \\times 10^{-2}\\text{ m/s}\$) |
| Final \$\|s\|\$ | \$2.150281 \\times 10^{-14}\$ | m/s |
| Reaching time | 0.065145 | s |
| In-boundary-layer fraction | 96.98 | % |

Cascaded SMC+PI delivers zero overshoot (0.00%) and a fast settling time of \$0.100\\text{ s}\$ with lower control energy (\$1.137 \\times 10^{-3}\\text{ A}^2\\cdot\\text{s}\$) and lower IAE (\$4.12 \\times 10^{-5}\\text{ m}\\cdot\\text{s}\$) than both Cascaded PIDF+PI and Cascaded LQI+PI.

#### Modular Simulink Execution & Chattering Elimination (\$\\phi \= 1\\times 10^{-2}\\text{ m/s}\$)

14. **Engineering Note on Chattering Elimination:** Increasing the boundary-layer thickness from \$\\phi \= 1\\times 10^{-4}\\text{ m/s}\$ (effective slope \$\\eta/\\phi \= 20{,}000\\text{ s}^{-1} \\gg\$ inner loop bandwidth \$350\\text{ rad/s}\$) to \$\\phi \= 1\\times 10^{-2}\\text{ m/s}\$ (effective slope \$\\eta/\\phi \= 200\\text{ s}^{-1} \< 350\\text{ rad/s}\$) and matching Simulink tolerances (`RelTol = 1e-8`, `AbsTol = 1e-10`) completely eliminated \$\\pm 24\\text{ V}\$ voltage chattering and steady-state ripple. This reduced Current Total Variation (TV) from \$4.838\\text{ A}\$ to \$0.547\\text{ A}\$ and RMS \$\\Delta v\$ from \$2.862\\text{ V}\$ to \$1.030\\text{ V}\$, while preserving perfect deadbeat sliding characteristics (\$0.00\\%\$ overshoot, \$0.101\\text{ s}\$ settling time).

The modular Simulink model (`smc_cascade_simulink_nonlinear.slx`) was executed and analyzed (`analyze_smc_nonlinear.m`) under identical nominal conditions (\$x(0) \= 7.0\\text{ mm}\$, \$x\_{\\mathrm{ref}} \= 6.0\\text{ mm}\$, \$T \= 2\\text{ s}\$):

| Metric | Simulink Value (\$\\phi \= 1\\times 10^{-2}\$) | Unit / Notes |
| :---- | :---- | :---- |
| Initial position \$x(0)\$ | 7.0000 | mm (\$0.007000\\text{ m}\$) |
| Reference position \$x\_{\\mathrm{ref}}\$ | 6.0000 | mm (\$0.006000\\text{ m}\$) |
| Steady-state position | 6.0000 | mm (\$0.006000\\text{ m}\$) |
| Steady-state error | \$6.071532 \\times 10^{-18}\$ | m (\$0.000000\\text{ mm}\$) |
| Maximum position | 7.0344 | mm (excursion above initial: \$0.0344\\text{ mm}\$) |
| Minimum position | 6.0000 | mm |
| Rise time | 0.048889 | s |
| Settling time | 0.101254 | s |
| Overshoot | 0.00 | % |
| Reaching time | 0.027680 | s |
| In-boundary-layer fraction | 98.64 | % |
| Maximum \$\|s\|\$ | 0.05672918 | m/s (\$5.672918 \\times 10^{-2}\\text{ m/s}\$) |
| Final \$\|s\|\$ | \$7.979072 \\times 10^{-17}\$ | m/s |
| Steady-state current | 0.857627 | A (range \$\[0.857627, 1.127494\]\\text{ A}\$) |
| Current saturation duration | 0.000000 | s |
| Steady-state voltage | 9.433901 | V (range \$\[1.835436, 24.000000\]\\text{ V}\$) |
| Voltage saturation duration | 0.008180 | s |
| RMS \$\\Delta i\$ | 0.023260 | A |
| RMS \$\\Delta v\$ | 1.031900 | V |
| Control energy (\$\\int \\Delta i^2 dt\$) | \$1.082011 \\times 10^{-3}\$ | \$\\text{A}^2\\cdot\\text{s}\$ |
| Current Total Variation (TV) | 0.5468319 | A (\$5.468319 \\times 10^{-1}\\text{ A}\$) |
| RMSE | 0.1241952 | mm (\$1.241952 \\times 10^{-1}\\text{ mm}\$) |
| MAE | 0.02078629 | mm (\$2.078629 \\times 10^{-2}\\text{ mm}\$) |
| IAE | \$4.157258 \\times 10^{-5}\$ | m·s |
| ISE | \$3.084890 \\times 10^{-8}\$ | m²·s |
| ITAE | \$1.081884 \\times 10^{-6}\$ | m·s² |

---

### 9.8 Cascaded AFSMC+PI Design & 3rd-Order Nonlinear Validation (22 Nov 2026\)

The intelligent adaptive sliding mode controller (**Cascaded AFSMC \+ PI**) was designed and validated on the full 3rd-order coupled nonlinear Quanser MAGLEV plant under identical nominal conditions (\$x(0) \= 7.0\\text{ mm}\$, \$x\_{\\mathrm{ref}} \= 6.0\\text{ mm}\$, \$T \= 2\\text{ s}\$, `ode45`). The plant model incorporates position-dependent coil inductance \$L\_{\\mathrm{eff}}(x) \= L \+ k/x\$, amplifier voltage saturation \$\[-24, \+24\]\\text{ V}\$, and coil current limits \$\[0, 3\]\\text{ A}\$.

#### Outer-Loop Adaptive Fuzzy Formulation & Inner-Loop Control Law

15. **Outer-Loop Sliding Surface:** \$s(t) \= v(t) \+ \\lambda (x(t) \- x\_{\\mathrm{ref}})\$ with sliding surface bandwidth \$\\lambda \= 50.0\\text{ s}^{-1}\$.  
16. **TSK Fuzzy Basis & Architecture:** A \$3\\times 3\$ Gaussian Takagi–Sugeno–Kang fuzzy basis system (9 rules) with normalized inputs \$e\_N \= (x \- x\_{\\mathrm{ref}})/e\_{\\mathrm{scale}}\$ and \$s\_N \= s/s\_{\\mathrm{scale}}\$ (\$e\_{\\mathrm{scale}} \= 1\\times 10^{-3}\\text{ m}\$, \$s\_{\\mathrm{scale}} \= 5\\times 10^{-2}\\text{ m/s}\$), grid centers \$\\{-1, 0, 1\\}\$, and membership spread \$\\sigma \= 0.6\$. The regressor basis vector \$\\boldsymbol{\\xi}(x, s) \\in \\mathbb{R}^9\$ approximates lumped system uncertainties: \$\\hat{\\delta} \= \\boldsymbol{\\theta}^\\mathsf{T} \\boldsymbol{\\xi}(x, s)\$.  
17. **Lyapunov Adaptation & Projection Algorithm:** Adaptation rate \$\\Gamma \= 1000\$ with parameter projection bounds \$\\theta\_i \\in \[-6, 8\]\\text{ m/s}^2\$: \$\\dot{\\boldsymbol{\\theta}} \= \\operatorname{Proj}\_{\[-6, 8\]}\\\!\\left(\\Gamma s \\boldsymbol{\\xi}\\right)\$.  
18. **Robust Reaching Law:** Residual switching gain \$k\_s \= 1.0\\text{ m/s}^2\$ and continuous boundary-layer saturation with thickness \$\\phi \= 1\\times 10^{-2}\\text{ m/s}\$ for smooth, chattering-free command generation.  
19. **Equivalent & Reaching Current Command:** \$\$ I\_{\\mathrm{cmd}} \= \\operatorname{sat}\!\\left(\\sqrt{\\max\\\!\\left(\\frac{2 m x^2}{k}\\left\[g \+ \\lambda v \+ \\hat{\\delta} \+ k\_s \\operatorname{sat}\\\!\\left(\\frac{s}{\\phi}\\right)\\right\],\\ 0\\right)},\\ 0,\\ 3\\right) \$\$  
20. **Inner Current Loop:** Standardized PI current loop (\$k\_{pe} \= 220.0\\text{ V/A}\$, \$k\_{ie} \= 50531.25\\text{ V/(A}\\cdot\\text{s)}\$, \$K\_{bi} \= 229.6875\\text{ s}^{-1}\$, feedforward \$V\_0 \= 9.433901\\text{ V}\$, voltage saturation \$\[-24, \+24\]\\text{ V}\$).

#### Nonlinear Validation Metrics (`ode45`)

| Metric | Cascaded AFSMC Value | Unit / Notes |
| :---- | ----: | :---- |
| Initial position \$x(0)\$ | 7.0000 | mm (\$0.007000\\text{ m}\$) |
| Reference position \$x\_{\\mathrm{ref}}\$ | 6.0000 | mm (\$0.006000\\text{ m}\$) |
| Steady-state position | 6.0003 | mm (\$0.006000\\text{ m}\$) |
| Steady-state error | \$3.187309 \\times 10^{-7}\$ | m (\$0.000319\\text{ mm}\$) |
| Maximum position | 7.0351 | mm (excursion above initial: \$0.0351\\text{ mm}\$) |
| Minimum position | 5.9798 | mm (excursion below target: \$0.0202\\text{ mm}\$) |
| Rise time | 0.051312 | s |
| Settling time | 0.181962 | s |
| Overshoot | 2.02 | % |
| RMSE | 0.1354183 | mm (\$1.354183 \\times 10^{-1}\\text{ mm}\$) |
| MAE | 0.02834485 | mm (\$2.834485 \\times 10^{-2}\\text{ mm}\$) |
| IAE | \$5.668971 \\times 10^{-5}\$ | m·s |
| ISE | \$3.667623 \\times 10^{-8}\$ | m²·s |
| ITAE | \$6.227237 \\times 10^{-6}\$ | m·s² |
| Steady-state current | 0.857672 | A (range \$\[0.854473, 1.095816\]\\text{ A}\$) |
| Current saturation duration | 0.000000 | s (well within \$\[0, 3\]\\text{ A}\$) |
| Steady-state voltage | 9.434426 | V (range \$\[6.388221, 24.000000\]\\text{ V}\$) |
| Voltage saturation duration | 0.006293 | s (brief initial transient saturation) |
| RMS \$\\Delta i\$ | 0.023369 | A |
| RMS \$\\Delta v\$ | 0.900168 | V |
| Control energy (\$\\int \\Delta i^2 dt\$) | \$1.092242 \\times 10^{-3}\$ | \$\\text{A}^2\\cdot\\text{s}\$ |
| Current Total Variation (TV) | 0.4826509 | A (\$4.826509 \\times 10^{-1}\\text{ A}\$) |
| Maximum \$\|s\|\$ | 0.05674399 | m/s (\$5.674399 \\times 10^{-2}\\text{ m/s}\$) |
| Final \$\|s\|\$ | \$1.178079 \\times 10^{-5}\$ | m/s |
| Reaching time | 0.037903 | s |
| In-boundary-layer fraction | 98.10 | % |
| \$\\hat{\\delta}\$ range | \[0.0000, 0.3569\] | \$\\text{m/s}^2\$ |
| \$\\boldsymbol{\\theta}\$ parameter range | \[-0.1176, 0.7244\] | \$\\text{m/s}^2\$ (well within \$\[-6, 8\]\\text{ m/s}^2\$; projection duration: \$0.0000\\text{ s}\$) |

#### Modular Simulink Execution & Validation (22 Nov 2026\)

The modular Simulink model (`afsmc_cascade_simulink_nonlinear.slx`) was executed and analyzed (`analyze_afsmc_nonlinear.m`) under identical nominal conditions (\$x(0) \= 7.0\\text{ mm}\$, \$x\_{\\mathrm{ref}} \= 6.0\\text{ mm}\$, \$T \= 2\\text{ s}\$):

| Metric | Simulink Value | Unit / Notes |
| :---- | ----: | :---- |
| Initial position \$x(0)\$ | 7.0000 | mm (\$0.007000\\text{ m}\$) |
| Reference position \$x\_{\\mathrm{ref}}\$ | 6.0000 | mm (\$0.006000\\text{ m}\$) |
| Steady-state position | 5.9997 | mm (\$0.006000\\text{ m}\$) |
| Steady-state error | \$3.218987 \\times 10^{-7}\$ | m (\$0.000322\\text{ mm}\$) |
| Maximum position | 7.0351 | mm (excursion above initial: \$0.0351\\text{ mm}\$) |
| Minimum position | 5.9798 | mm (excursion below target: \$0.0202\\text{ mm}\$) |
| Rise time | 0.051314 | s |
| Settling time | 0.181960 | s |
| Overshoot | 2.02 | % |
| Reaching time | 0.037931 | s |
| In-boundary-layer fraction | 98.10 | % |
| Maximum \$\|s\|\$ | 0.05674292 | m/s (\$5.674292 \\times 10^{-2}\\text{ m/s}\$) |
| Final \$\|s\|\$ | \$1.178079 \\times 10^{-5}\$ | m/s |
| \$\\hat{\\delta}\$ range | \[0.0000, 0.3569\] | \$\\text{m/s}^2\$ |
| \$\\boldsymbol{\\theta}\$ parameter range | \[-0.1176, 0.7244\] | \$\\text{m/s}^2\$ (well within \$\[-6, 8\]\\text{ m/s}^2\$; projection duration: \$0.0000\\text{ s}\$) |
| Steady-state current | 0.857581 | A (range \$\[0.854473, 1.095817\]\\text{ A}\$) |
| Current saturation duration | 0.000000 | s (well within \$\[0, 3\]\\text{ A}\$) |
| Steady-state voltage | 9.433442 | V (range \$\[6.388440, 24.000000\]\\text{ V}\$) |
| Voltage saturation duration | 0.006514 | s |
| RMS \$\\Delta i\$ | 0.023370 | A |
| RMS \$\\Delta v\$ | 0.900664 | V |
| Control energy (\$\\int \\Delta i^2 dt\$) | \$1.092283 \\times 10^{-3}\$ | \$\\text{A}^2\\cdot\\text{s}\$ |
| Current Total Variation (TV) | 0.4826537 | A (\$4.826314 \\times 10^{-1}\\text{ A}\$) |
| RMSE | 0.1354195 | mm (\$1.354195 \\times 10^{-1}\\text{ mm}\$) |
| MAE | 0.02834510 | mm (\$2.834510 \\times 10^{-2}\\text{ mm}\$) |
| IAE | \$5.669019 \\times 10^{-5}\$ | m·s |
| ISE | \$3.667688 \\times 10^{-8}\$ | m²·s |
| ITAE | \$6.227206 \\times 10^{-6}\$ | m·s² |

---

### 9.9 12-Second Phased Comparison & Baseline Position-Sensor AWGN Sensitivity (No Estimator)

#### 9.9.1 Standardized 10.5-Second Phased Comparison (Tracking, Step & External Disturbances)

The four cascaded controllers were evaluated across an extended 10.5-second multi-phase benchmark script (`compare_4controllers_3rd_order.m`, summary table exported to `Results/3rd_Order_Quanser/Phased_10p5s/compare_4controllers_3rd_order_summary.csv`) using consistent derivative-on-measurement (`-Kd * v`) for `PIDF+PI` across all 3rd-order benchmarks, designed to test regulation, tracking agility, pulse rejection, and harmonic disturbance mitigation under identical 3rd-order Quanser MAGLEV dynamics:

- **Phase 1 (\$t \\in \[0, 1.5\]\\text{ s}\$):** Initial regulation from \$x(0) \= 7.0\\text{ mm}\$ to \$x\_{\\mathrm{ref}} \= 6.0\\text{ mm}\$.  
- **Phase 2 (\$t \\in \[1.5, 4.5\]\\text{ s}\$):** Setpoint step from \$6.0\\text{ mm} \\to 5.2\\text{ mm} \\to 6.0\\text{ mm}\$.  
- **Phase 3 (\$t \\in \[4.5, 7.5\]\\text{ s}\$):** External acceleration force pulse \$+0.8\\text{ m/s}^2\$ applied during \$t \\in \[5.0, 5.5\]\\text{ s}\$.  
- **Phase 4 (\$t \\in \[7.5, 10.5\]\\text{ s}\$):** Sinusoidal external disturbance \$d(t) \= 0.4\\sin(4\\pi(t-7.5))\\text{ m/s}^2\$.

| Metric | PIDF \+ PI | LQI \+ PI | SMC \+ PI | AFSMC \+ PI |
| :---- | ----: | ----: | ----: | ----: |
| Initial Overshoot (%) | 34.254 | 21.828 | 0.000 | 2.0199 |
| Initial Settling Time (s) | 0.29271 | 0.28948 | 0.10147 | 0.18228 |
| Step Overshoot (%) | 176.52 | 0.000 | 0.000 | 1.5148 |
| Step Settling Time (s) | 0.46847 | 0.32254 | 0.091187 | 0.082434 |
| Overall RMSE (mm) | 0.23675 | 0.10213 | 0.076666 | 0.087729 |
| Pulse Peak Error (mm) | 0.43413 | 0.060227 | 0.080000 | 0.126700 |
| Recovery After Pulse (s) | 0.22543 | 0.07794 | 0.013845 | 0.32681 |
| Overall IAE (m·s) | 0.0011453 | 0.0002983 | 0.00020479 | 0.00033806 |
| Control Energy (\$\\text{A}^2\\cdot\\text{s}\$) | 0.044736 | 0.021708 | 0.022691 | 0.02326 |
| RMS \$\\Delta V\$ (V) | 1.2592 | 0.93715 | 0.77528 | 0.68874 |
| Current Total Variation (A) | 4.5691 | 1.882 | 1.765 | 1.7196 |

#### 9.9.2 Multi-Seed Position-Sensor AWGN & EKF Robustness Benchmark (5 Seeds)

To evaluate statistical repeatability and raw sensitivity vs. state estimation across random noise realizations, all four cascaded controllers were benchmarked over 5 random seeds (`seeds = [1, 7, 10, 21, 42]`, \$T \= 6.0\\text{ s}\$, \$T\_s \= 1\\text{ ms}\$) via `Experiments/3rd_order-model/run_multiseed_noise_ekf_3rd_order.m`, exporting the summary tables `Results/3rd_Order_Quanser/Estimator_EKF/multiseed_5seeds_gentle_summary.csv` and `Results/3rd_Order_Quanser/Estimator_EKF/multiseed_5seeds_aggressive_summary.csv` alongside the 2x2 summary figure `Results/3rd_Order_Quanser/Estimator_EKF/multiseed_5seeds_summary.png`. Note that RMSE means and standard deviations are computed over successful (non-dropping) runs only (e.g., 4/5 runs for LQI+PI in No-EKF mode at \$60.0\\ \\mu\\text{m}\$). In `No-EKF` mode, all controllers receive velocity from a shared unit-ramp-consistent discrete first-order filtered differentiator (\$v\_k \= \\frac{1 \- \\alpha\_d}{T\_s}(y\_k \- z\_{\\mathrm{diff},k})\$, \$N \= 500\\text{ s}^{-1}\$), while `EKF` mode employs the 2-State EKF (\$q\_{\\mathrm{acc}} \= 1\\times 10^{-6}\\text{ m}^2/\\text{s}^3\$):  
**Gentle Position AWGN (\$\\sigma\_x \= 10.0\\ \\mu\\text{m}\$, 5 Seeds Mean \$\\pm\$ Std):**

| Controller | Pass No-EKF | RMSE No-EKF (mm) | TV No-EKF (A) | Sat No-EKF (s) | Pass EKF | RMSE EKF (mm) | TV EKF (A) | Sat EKF (s) |
| :---- | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: |
| PIDF \+ PI | 5/5 | \$0.0862 \\pm 0.0003\$ | 36.61 | 0.0078 | 5/5 | \$0.0877 \\pm 0.0004\$ | 2.10 | 0.0072 |
| LQI \+ PI | 5/5 | \$0.0653 \\pm 0.0001\$ | 123.29 | 0.9937 | 5/5 | \$0.0663 \\pm 0.0001\$ | 8.36 | 0.0266 |
| SMC \+ PI | 5/5 | \$0.0723 \\pm 0.0002\$ | 128.59 | 1.0571 | 5/5 | \$0.0721 \\pm 0.0002\$ | 7.81 | 0.0080 |
| AFSMC \+ PI | 5/5 | \$0.0765 \\pm 0.0003\$ | 83.87 | 0.2704 | 5/5 | \$0.0779 \\pm 0.0004\$ | 4.06 | 0.0070 |

**Aggressive Position AWGN (\$\\sigma\_x \= 60.0\\ \\mu\\text{m}\$, 5 Seeds Mean \$\\pm\$ Std):**

| Controller | Pass No-EKF | RMSE No-EKF (mm) | TV No-EKF (A) | Sat No-EKF (s) | Pass EKF | RMSE EKF (mm) | TV EKF (A) | Sat EKF (s) |
| :---- | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: |
| PIDF \+ PI | 5/5 | \$0.1183 \\pm 0.0055\$ | 168.82 | 2.0889 | 5/5 | \$0.1065 \\pm 0.0020\$ | 8.75 | 0.0074 |
| LQI \+ PI | 4/5 (1 drop) | \$0.9475 \\pm 0.1140\$ | 262.36 | 5.2394 | 5/5 | \$0.0736 \\pm 0.0006\$ | 37.17 | 0.0280 |
| SMC \+ PI | 5/5 | \$0.3980 \\pm 0.0102\$ | 227.64 | 4.0753 | 5/5 | \$0.0791 \\pm 0.0012\$ | 38.08 | 0.0084 |
| AFSMC \+ PI | 5/5 | \$0.2914 \\pm 0.0227\$ | 244.01 | 4.5781 | 5/5 | \$0.0860 \\pm 0.0016\$ | 19.53 | 0.0068 |

- **Key Multi-Seed Takeaways:** Across all 5 random seeds under aggressive \$60.0\\ \\mu\\text{m}\$ AWGN without EKF, LQI+PI drops to a 4/5 pass rate (\$0.9475 \\pm 0.1140\\text{ mm}\$ RMSE, suffering 1 ball drop) while AFSMC+PI achieves the lowest No-EKF RMSE (\$0.2914 \\pm 0.0227\\text{ mm}\$) among state-feedback controllers, though all controllers experience high actuator stress and prolonged voltage saturation (\$2.09\\text{--}5.24\\text{ s}\$). Enabling the 2-State EKF restores 5/5 pass rates across all four controllers, reduces tracking RMSE below \$0.11\\text{ mm}\$ across every seed, and cuts Current Total Variation by \~83%–95%, with AFSMC+PI \+ EKF achieving the lowest actuator stress (\$\\text{TV} \= 19.53\\text{ A}\$, \$\\text{Sat} \= 0.0068\\text{ s}\$).  
- **Unit-Ramp Discrete Differentiator Consistency:** Using the exact unit-ramp discrete filtered differentiator gain `((1 - alpha_d)/Ts)*(yk - z_diff)` (\$N \= 500\\text{ s}^{-1}\$) in `No-EKF` mode eliminates the steady-state velocity scaling bias of the legacy `N*(1 - alpha_d)` discretization across `run_noise_4controllers_3rd_order.m`, `run_ekf_comparison_3rd_order.m`, `run_multiseed_noise_ekf_3rd_order.m`, and `maglev_dashboard_gui.m`.

#### 9.9.3 Closed-Loop 2-State EKF State Estimation & Comparative Evaluation (With-EKF vs. Without-EKF)

To rigorously address position-sensor noise and evaluate observer-based feedback under coupled 3rd-order electromechanical dynamics, a self-contained interval-wise `ode45` simulation script (`Experiments/3rd_order-model/run_ekf_comparison_3rd_order.m`, \$T \= 6.0\\text{ s}\$, \$T\_s \= 1\\text{ ms}\$, `RelTol = 1e-6`, `AbsTol = 1e-8`, seed 42, exporting `ekf_comparison_<noise_level>_4ctrl_summary.csv` under `Results/3rd_Order_Quanser/Estimator_EKF/`) was executed with consistent derivative-on-measurement (`-Kd * v`) for `PIDF+PI`. To ensure a fair like-for-like comparison in `No_EKF` mode, all four controllers receive velocity from a shared discrete first-order filtered differentiator (\$N \= N\_{\\mathrm{pid}} \= 500\\text{ s}^{-1}\$) acting on the noisy position measurement rather than accessing true plant velocity. The observer embeds a 2-state mechanical EKF (\$\\hat{\\mathbf{x}} \= \[\\hat{x},\\ \\hat{v}\]^\\mathsf{T}\$) utilizing Runge–Kutta 4th-order (RK4) state propagation (\$\\ddot{x} \= g \- \\frac{k}{2m}\\frac{i^2}{x^2}\$), analytical discrete RK4 Jacobian evaluation, Van Loan continuous process covariance discretization (\$q\_{\\mathrm{acc}} \= 1\\times 10^{-6}\\text{ m}^2/\\text{s}^3\$), and numerically stable Joseph-form covariance updates.  
**Table 1 — Gentle Position AWGN (\$\\sigma\_x \= 10.0\\ \\mu\\text{m}\$, \$q\_{\\mathrm{acc}} \= 1\\times 10^{-6}\\text{ m}^2/\\text{s}^3\$):**

| Controller | RMSE No-EKF (mm) | RMSE EKF (mm) | Current TV No-EKF (A) | Current TV EKF (A) | RMS \$\\Delta V\$ No-EKF (V) | RMS \$\\Delta V\$ EKF (V) | Sat. Dur. No-EKF (s) | Sat. Dur. EKF (s) | EKF Pos. RMSE (\$\\mu\\text{m}\$) | EKF Vel. RMSE (mm/s) |
| :---- | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: |
| PIDF \+ PI | 0.086158 | 0.087839 | 36.649 | 2.103 (94.3% \$\\downarrow\$) | 3.7578 | 0.59877 (84.1% \$\\downarrow\$) | 0.0080125 | 0.0070125 | 3.9596 | 0.30468 |
| LQI \+ PI | 0.065243 | 0.066319 | 122.96 | 8.4601 (93.1% \$\\downarrow\$) | 11.764 | 1.7094 (85.5% \$\\downarrow\$) | 1.0104 | 0.027027 | 4.2854 | 0.39753 |
| SMC \+ PI | 0.072242 | 0.072232 | 128.64 | 7.7457 (94.0% \$\\downarrow\$) | 12.253 | 1.016 (91.7% \$\\downarrow\$) | 1.0873 | 0.0080125 | 3.8063 | 0.30784 |
| AFSMC \+ PI | 0.076469 | 0.078103 | 83.71 | 4.0794 (95.1% \$\\downarrow\$) | 8.2882 | 0.67443 (91.9% \$\\downarrow\$) | 0.26941 | 0.0070125 | 3.7461 | 0.29082 |

**Table 2 — Aggressive Position AWGN (\$\\sigma\_x \= 60.0\\ \\mu\\text{m}\$, \$q\_{\\mathrm{acc}} \= 1\\times 10^{-6}\\text{ m}^2/\\text{s}^3\$; 5-Seed Unit-Ramp Differentiator No-EKF Reference vs. Seed-42 EKF):**

| Controller | RMSE No-EKF 5-Seed (mm) | RMSE EKF Seed-42 (mm) | Current TV No-EKF 5-Seed (A) | Current TV EKF Seed-42 (A) | RMS \$\\Delta V\$ No-EKF Seed-42 (V) | RMS \$\\Delta V\$ EKF Seed-42 (V) | Sat. Dur. No-EKF 5-Seed (s) | Sat. Dur. EKF Seed-42 (s) | EKF Pos. RMSE (\$\\mu\\text{m}\$) | EKF Vel. RMSE (mm/s) |
| :---- | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: |
| PIDF \+ PI | 0.1183 | 0.10637 (10.1% \$\\downarrow\$) | 168.82 | 8.7805 (94.8% \$\\downarrow\$) | 16.467 | 1.0674 (93.5% \$\\downarrow\$) | 2.0889 | 0.0070125 | 19.086 | 1.1323 |
| LQI \+ PI | 0.9475 (4/5 pass) | 0.073485 (92.2% \$\\downarrow\$) | 262.36 | 37.538 (85.7% \$\\downarrow\$) | 21.649 | 4.097 (81.1% \$\\downarrow\$) | 5.2394 | 0.030024 | 19.12 | 1.1981 |
| SMC \+ PI | 0.3980 | 0.078927 (80.2% \$\\downarrow\$) | 227.64 | 38.161 (83.2% \$\\downarrow\$) | 19.24 | 4.0086 (79.2% \$\\downarrow\$) | 4.0753 | 0.0080125 | 18.996 | 1.1628 |
| AFSMC \+ PI | 0.2914 | 0.086193 (70.4% \$\\downarrow\$) | 244.01 | 19.642 (92.0% \$\\downarrow\$) | 20.55 | 2.0873 (89.8% \$\\downarrow\$) | 4.5781 | 0.0060125 | 18.998 | 1.1329 |

- **Actuator & Saturation Relief:** Under gentle \$10\\ \\mu\\text{m}\$ AWGN, EKF tracking RMSE is slightly higher or virtually unchanged compared to No-EKF for PIDF+PI (\$0.0878\\text{ mm}\$ vs. \$0.0862\\text{ mm}\$), LQI+PI (\$0.0663\\text{ mm}\$ vs. \$0.0652\\text{ mm}\$), and AFSMC+PI (\$0.0781\\text{ mm}\$ vs. \$0.0765\\text{ mm}\$), and essentially identical for SMC+PI (\$0.0722\\text{ mm}\$); the primary benefit at \$10\\ \\mu\\text{m}\$ is a 93.1%–95.1% reduction in Current Total Variation, an 84.1%–91.9% reduction in voltage ripple RMS \$\\Delta V\$, and saturation relief (e.g., LQI+PI saturation drops from \$1.0104\\text{ s}\$ to \$0.0270\\text{ s}\$ and SMC+PI from \$1.0873\\text{ s}\$ to \$0.0080\\text{ s}\$). Under aggressive \$60\\ \\mu\\text{m}\$ AWGN, integrating the 2-state EKF reduces tracking RMSE across all four controllers by 10.1%–92.2% (relative to the 5-seed unit-ramp differentiator No-EKF baseline), cuts Current Total Variation by 83.2%–94.8%, lowers RMS \$\\Delta V\$ by 79.2%–93.5%, and eliminates severe amplifier saturation (e.g., PIDF+PI saturation drops from \$2.0889\\text{ s}\$ to \$0.0070\\text{ s}\$, and AFSMC+PI drops from \$4.5781\\text{ s}\$ to \$0.0060\\text{ s}\$).  
- **Estimation Accuracy & Standardized Differentiator Comparison:** The EKF maintains sub-sensor position estimation error (\~\$3.75\\text{--}4.29\\ \\mu\\text{m}\$ under \$10\\ \\mu\\text{m}\$ noise; \~\$19.00\\text{--}19.12\\ \\mu\\text{m}\$ under \$60\\ \\mu\\text{m}\$ noise) and smooth velocity estimates (\~\$0.29\\text{--}0.40\\text{ mm/s}\$ and \~\$1.13\\text{--}1.20\\text{ mm/s}\$). Whereas discrete differentiation (\$N \= 500\\text{ s}^{-1}\$) in `No_EKF` mode amplifies high-frequency measurement noise into severe velocity chatter—degrading \$60\\ \\mu\\text{m}\$ 5-seed tracking RMSE to \$0.2914\\text{--}0.9475\\text{ mm}\$ and causing \$4.08\\text{--}5.24\\text{ s}\$ of amplifier saturation in state-feedback controllers—the EKF restores sub-\$0.11\\text{ mm}\$ tracking across all controllers, with AFSMC+PI \+ EKF achieving the lowest actuator stress (\$\\text{Current TV} \= 19.642\\text{ A}\$, \$\\text{RMS } \\Delta V \= 2.0873\\text{ V}\$, \$\\text{SatDur} \= 0.0060\\text{ s}\$ at \$60\\ \\mu\\text{m}\$).

---

### 9.10 Interactive Real-Time 3rd-Order MATLAB GUI Console (22 Dec 2026\)

To support live defense demonstrations and interactive robustness testing on the upgraded 3rd-order Quanser MAGLEV plant, a standalone laboratory-style MATLAB `uifigure` console (`maglev_dashboard_gui.m`) was designed and implemented using a three-column `uigridlayout` architecture:

- **Real-Time Simulation Engine:** Runs an interval-wise `ode45` loop (\$T\_s \= 1\\text{ ms}\$) on the full 3rd-order nonlinear electromechanical plant (\$x\_0 \= 6.0\\text{ mm}\$, \$I\_0 \= 0.858\\text{ A}\$, \$V\_0 \= 9.43\\text{ V}\$, voltage limits \$\\pm 24\\text{ V}\$, current limits \$0\\text{--}3\\text{ A}\$) with three selectable modes: Manual (Live), Phased (Compact P1), and Regulation (\$6\\text{ mm}\$).  
- **Controller & Estimator Controls:** Instant switching among all four cascaded controllers (PIDF+PI, LQI+PI, SMC+PI, AFSMC+PI), toggleable 2-State EKF (RK4 \+ Van Loan \$Q\_d\$ \+ Joseph covariance update) vs. No-EKF raw sensor feedback, configurable AWGN position noise (\$0\\text{--}500\\ \\mu\\text{m}\$ with \$0\$ / \$10\$ / \$60\\ \\mu\\text{m}\$ presets), reproducible RNG seed, and manual EKF process noise (\$q\_{\\mathrm{acc}}\$) tuning.  
- **Manual Disturbance & Setpoint Injection:** Interactive buttons for real-time Step \$\\pm 0.8\\text{ mm}\$ reference changes, Force Pulse \$\\pm 0.8\\text{ m/s}^2\$ (\$0.5\\text{ s}\$ duration), \$2\\text{ Hz}\$ Sinusoidal disturbance toggle, Clear Manual, Run/Pause, Reset, and E-STOP, plus PNG and CSV export.  
- **Multi-Tab Telemetry & Physically Scaled Gap Gauge:** Includes four analytical tabs (Live Tracking with dual-axis Current/Voltage telemetry, 4-Controller Overlay, EKF Comparison with benchmark table, and a controller-aware AFSMC Fuzzy tab), a 6-metric KPI strip (RMSE, Current TV, RMS \$\\Delta V\$, Sat Dur, EKF Pos, EKF Vel), a timestamped Event Log, and a vertical Maglev Gap Gauge oriented with \$0\\text{ mm}\$ at the electromagnet face (copper coil windings above, positive air gap downward to the steel sphere, reference guide line, and lower pedestal at \$12.2\\text{ mm}\$) paired with timeline scrubbing.  
- **Final Polish & Physical Contact Guards (27 Dec 2026):** Added a physical contact guard in `step_n` (`x <= 0.2 mm` magnet contact or `x >= 12.2 mm` drop limit) backed by a persistent `sim.contact` flag so both live playback and `Compare 4` halt cleanly and display `CONTACT!` / `STATUS: CONTACT / DROP` without overwrite; suppressed `data1`/`data2` legend artifacts on the Upper/Lower Guard lines (`HandleVisibility = 'off'`); aligned the lower pedestal top at `12.2 + 2r` (`13.64 mm`, gauge axis extended to `15.2 mm`) so the dropped steel sphere rests visibly on the pedestal; and retained `q_acc = 1e-6` as the nominal default with manual adjustment (e.g., `1e-4`) for live disturbance demonstrations.  
- **No-EKF Fairness & UI Polish Updates (27 Dec 2026):** Aligned `No-EKF` velocity feedback to the shared unit-ramp discrete 1st-order filtered differentiator (`((1 - alpha_d)/Ts)*(yk - z_diff)`, \$N \= 500\\text{ s}^{-1}\$, removing access to true plant velocity), added an explicit dual-axis legend (`Current (left)` / `Voltage (right)`) with \$\\pm 24\\text{ V}\$ reference lines in `ax_iv`, adjusted `Upper Guard` label alignment to avoid legend overlap, and guarded `tabs.SelectedTab = t2` with `isvalid` in `run_benchmark`.

### 9.11 Combined Phased Disturbance \+ AWGN \+ EKF Evaluation & \$q\_{\\mathrm{acc}}\$ Trade-Off Study (22 Dec 2026\)

Prior evaluations tested multi-phase disturbances without sensor noise (Section 9.9.1) and AWGN \+ EKF strictly under disturbance-free regulation (Section 9.9.3, where \$q\_{\\mathrm{acc}} \= 1\\times 10^{-6}\\text{ m}^2/\\text{s}^3\$ was optimal). During live manual pulse testing in the GUI, applying external force disturbances while using the conservative regulation tuning (\$q\_{\\mathrm{acc}} \= 1\\times 10^{-6}\\text{ m}^2/\\text{s}^3\$) introduced EKF estimation lag that caused SMC+PI to lose stability and hit the electromagnet contact boundary. To systematically quantify this trade-off, a dedicated comparison script (`Experiments/3rd_order-model/compare_phased_ideal_vs_ekf_q001.m`) was developed to benchmark all four cascaded controllers (with consistent derivative-on-measurement for `PIDF+PI`) across the compact 10.5-second 4-phase scenario (Phase 1 \$\[0, 1.5\]\\text{ s}\$: initial regulation \$7.0 \\to 6.0\\text{ mm}\$; Phase 2 \$\[1.5, 4.5\]\\text{ s}\$: setpoint step \$6.0 \\to 5.2 \\to 6.0\\text{ mm}\$; Phase 3 \$\[4.5, 7.5\]\\text{ s}\$: \$+0.8\\text{ m/s}^2\$ force pulse during \$\[5.0, 5.5\]\\text{ s}\$; Phase 4 \$\[7.5, 10.5\]\\text{ s}\$: \$0.4\\sin(4\\pi(t \- 7.5))\\text{ m/s}^2\$ sine disturbance) under both Ideal (noiseless) feedback and \$10.0\\ \\mu\\text{m}\$ AWGN \+ 2-State EKF (\$T\_s \= 1\\text{ ms}\$, seed 42), exporting `phased_ideal_baseline_summary.csv` and `phased_ekf_q0.0001_10um_summary.csv` under `Results/3rd_Order_Quanser/Combined_EKF_Phased/` (alongside `phased_ideal_vs_ekf_q0.01_10um.mat`).  
**Table 1 — Compact 10.5 s Phased Baseline (Ideal / Noiseless):**

| Controller | Init OS (%) | Init \$T\_s\$ (s) | Step OS (%) | Step \$T\_s\$ (s) | RMSE (mm) | Pulse Peak Err (mm) | IAE (m·s) | Energy (\$\\text{A}^2\\cdot\\text{s}\$) | RMS \$\\Delta V\$ (V) | Current TV (A) | Sat Dur (s) |
| :---- | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: |
| PIDF+PI | 34.254 | 0.29271 | 176.52 | 0.46872 | 0.23675 | 0.43413 | 0.0011453 | 0.044736 | 1.2592 | 4.5691 | 0.024227 |
| LQI+PI | 21.828 | 0.28948 | 0.000 | 0.32254 | 0.10213 | 0.060227 | 0.0002983 | 0.021708 | 0.93715 | 1.882 | 0.014357 |
| SMC+PI | 0.000 | 0.10147 | 0.000 | 0.091187 | 0.076666 | 0.0800 | 0.00020479 | 0.022691 | 0.77528 | 1.765 | 0.0085024 |
| AFSMC+PI | 2.0199 | 0.18228 | 1.5148 | 0.082434 | 0.087729 | 0.1267 | 0.00033806 | 0.02326 | 0.68874 | 1.7196 | 0.0062883 |

**Table 2 — Compact 10.5 s Phased with AWGN (\$10.0\\ \\mu\\text{m}\$) \+ 2-State EKF (\$q\_{\\mathrm{acc}} \= 0.01\\text{ m}^2/\\text{s}^3\$):**

| Controller | Init OS (%) | Step OS (%) | Step \$T\_s\$ (s) | RMSE (mm) | Pulse Peak Err (mm) | IAE (m·s) | Energy (\$\\text{A}^2\\cdot\\text{s}\$) | RMS \$\\Delta V\$ (V) | Current TV (A) | Sat Dur (s) | EKF Pos RMSE (\$\\mu\\text{m}\$) | EKF Vel RMSE (mm/s) |
| :---- | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: |
| PIDF+PI | 34.227 | 178.12 | 0.477 | 0.2378 | 0.4389 | 0.001164 | 0.04549 | 3.1197 | 37.473 | 0.034 | 6.820 | 2.571 |
| LQI+PI | 21.663 | 3.569 | 1.246 | 0.1037 | 0.1036 | 0.000368 | 0.03551 | 9.3140 | 164.03 | 0.748 | 6.897 | 2.766 |
| SMC+PI | 1.704 | 2.322 | 1.245 | 0.0820 | 0.1393 | 0.000312 | 0.03832 | 9.7895 | 173.33 | 0.877 | 6.901 | 2.782 |
| AFSMC+PI | 2.772 | 2.484 | 0.325 | 0.0919 | 0.1755 | 0.000403 | 0.02772 | 5.5948 | 94.988 | 0.048 | 6.852 | 2.641 |

**Table 3 — Compact 10.5 s Phased with AWGN (\$10.0\\ \\mu\\text{m}\$) \+ 2-State EKF (\$q\_{\\mathrm{acc}} \= 1\\times 10^{-4}\\text{ m}^2/\\text{s}^3\$ — Optimal Combined Tuning):**

| Controller | Init OS (%) | Step OS (%) | Step \$T\_s\$ (s) | RMSE (mm) | Pulse Peak Err (mm) | IAE (m·s) | Energy (\$\\text{A}^2\\cdot\\text{s}\$) | RMS \$\\Delta V\$ (V) | Current TV (A) | Sat Dur (s) | EKF Pos RMSE (\$\\mu\\text{m}\$) | EKF Vel RMSE (mm/s) |
| :---- | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: | ----: |
| PIDF+PI | 34.059 | 177.19 | 0.481 | 0.24555 | 0.49787 | 0.0012461 | 0.046559 | 2.1334 | 17.604 | 0.034 | 7.7628 | 1.9193 |
| LQI+PI | 22.552 | 2.058 | 1.248 | 0.11186 | 0.20342 | 0.00050092 | 0.025437 | 2.8538 | 43.642 | 0.028 | 7.7724 | 1.946 |
| SMC+PI | 1.2745 | 1.6886 | 0.091 | 0.10471 | 0.27384 | 0.00049584 | 0.027474 | 2.7829 | 45.095 | 0.009 | 7.7192 | 1.9231 |
| AFSMC+PI | 2.6056 | 2.4816 | 0.332 | 0.11772 | 0.32726 | 0.00062977 | 0.026844 | 1.452 | 21.653 | 0.007 | 7.6783 | 1.8879 |

- **Key Findings on EKF \$q\_{\\mathrm{acc}}\$ Trade-Off:**  
  - **Regulation vs. Disturbance Separation:** In disturbance-free regulation (Section 9.9.3), \$q\_{\\mathrm{acc}} \= 1\\times 10^{-6}\\text{ m}^2/\\text{s}^3\$ achieves maximum noise attenuation because the nominal mechanical model matches the plant. Under external force disturbances, however, unmodeled acceleration causes lag at \$q\_{\\mathrm{acc}} \= 1\\times 10^{-6}\$, requiring a higher \$q\_{\\mathrm{acc}}\$ to preserve closed-loop stability.  
  - **Effect of \$q\_{\\mathrm{acc}} \= 0.01\$ vs. \$q\_{\\mathrm{acc}} \= 1\\times 10^{-3}\$:** At \$q\_{\\mathrm{acc}} \= 0.01\\text{ m}^2/\\text{s}^3\$, all four controllers remain stable across all four phases, but the EKF passes \~69% of raw sensor noise (\$\\mathrm{EstPosRMSE} \\approx 6.8\\text{--}6.9\\ \\mu\\text{m}\$), leading to heavy voltage chattering and actuator effort in LQI+PI and SMC+PI (\$\\text{Current TV } 164\\text{--}173\\text{ A}\$, \$\\text{Sat Dur } 0.75\\text{--}0.88\\text{ s}\$). Lowering \$q\_{\\mathrm{acc}}\$ to \$1\\times 10^{-3}\\text{ m}^2/\\text{s}^3\$ maintains full 4-phase stability while cutting Current TV roughly in half (e.g., AFSMC+PI drops from \~\$95\\text{ A}\$ to \~\$47\\text{ A}\$; SMC+PI from \~\$173\\text{ A}\$ to \~\$104\\text{ A}\$; LQI+PI from \~\$164\\text{ A}\$ to \~\$98\\text{ A}\$; PIDF+PI from \~\$37\\text{ A}\$ to \~\$26\\text{ A}\$) and noticeably calming voltage ripple.  
  - **Optimal Combined Sweet Spot (\$q\_{\\mathrm{acc}} \= 1\\times 10^{-4}\\text{ m}^2/\\text{s}^3\$):** Reducing \$q\_{\\mathrm{acc}}\$ further to \$1\\times 10^{-4}\\text{ m}^2/\\text{s}^3\$ (saved in `Results/3rd_Order_Quanser/Combined_EKF_Phased/phased_ideal_vs_ekf_q0.0001_10um.mat`) yields the best overall trade-off for simultaneous disturbances and \$10\\ \\mu\\text{m}\$ AWGN. Voltage remains calm near \$V\_0 \= 9.43\\text{ V}\$ with near-ideal saturation durations (\$0.009\\text{ s}\$ for SMC+PI, \$0.007\\text{ s}\$ for AFSMC+PI), while Current TV drops dramatically (AFSMC+PI: \$21.65\\text{ A}\$ with lowest \$\\text{RMS } \\Delta V \= 1.45\\text{ V}\$; LQI+PI: \$43.61\\text{ A}\$; SMC+PI: \$45.06\\text{ A}\$; PIDF+PI: \$17.60\\text{ A}\$). At this setting, SMC+PI achieves the lowest overall RMSE (\$0.1047\\text{ mm}\$) and fastest step settling (\$0.091\\text{ s}\$), LQI+PI achieves the lowest pulse peak error (\$0.2034\\text{ mm}\$), and AFSMC+PI delivers the best balance between low overshoot (\$2.48\\%\$), fast settling (\$0.332\\text{ s}\$), and minimal actuator stress.  
  - **Controller Differentiation Under Combined Noise \+ Disturbance:** AFSMC+PI offers the best overall balance among nonlinear/state-feedback controllers, maintaining fast step settling (\$0.325\\text{ s}\$ vs. \~\$1.25\\text{ s}\$ for LQI+PI and SMC+PI) with much lower Current TV and minimal voltage saturation (\$0.048\\text{ s}\$ at \$q\_{\\mathrm{acc}} \= 0.01\$). PIDF+PI exhibits lower high-frequency chatter (as it relies on its internal filtered derivative rather than noisy EKF velocity) but suffers from large overshoot (\$178\\%\$ step overshoot) and the highest tracking RMSE (\$0.238\\text{ mm}\$). Note that Initial Settling Time under the strict \$\\pm 2\\%\$ band (\$\\pm 20\\ \\mu\\text{m}\$) returns `NaN` at \$10\\ \\mu\\text{m}\$ AWGN due to residual noise excursions around the \$6.0\\text{ mm}\$ setpoint.

### 9.12 Conditional Stability Analysis for Cascaded SMC+PI and AFSMC+PI (1 Jan 2027\)

To establish conditional theoretical guarantees for the nonlinear outer-loop controllers on the upgraded 3rd-order Quanser MAGLEV plant, Lyapunov-based conditional stability conditions were formulated under a two-time-scale cascaded approximation within the unsaturated operating region (\$\|V\| \< 24\\text{ V}\$, \$0 \< I \< 3\\text{ A}\$, \$x \> 0\$). Outside the boundary layer, the outer sliding-surface bandwidth is \$\\lambda \= 50\\text{ s}^{-1}\$ (\$7\\times\$ slower than the inner current-loop natural frequency \$\\omega\_{ne} \= 350\\text{ rad/s}\$, \$\\zeta\_e \= 0.80\$). Inside the boundary layer (\$\|s\| \\le \\phi \= 1\\times 10^{-2}\\text{ m/s}\$), however, the linearized switching slope \$\\eta/\\phi \= 200\\text{ s}^{-1}\$ reduces the time-scale separation relative to \$\\omega\_{ne} \= 350\\text{ rad/s}\$ to \$\\sim 1.75\\times\$, so fast electrical transients and actuator saturation must be treated explicitly as bounded unmodeled dynamics rather than idealized instantaneous current tracking. Under parametric uncertainty in \$m\$ and \$k\$, define the multiplicative input-gain mismatch ratio \$\\rho \= \\frac{k\_{\\mathrm{actual}} m\_{\\mathrm{nom}}}{k\_{\\mathrm{nom}} m\_{\\mathrm{actual}}}\$, yielding the perturbed mechanical dynamics \$\\ddot{x} \= g \- \\rho \\frac{k\_{\\mathrm{nom}}}{2 m\_{\\mathrm{nom}}}\\frac{I^2}{x^2} \+ \\delta\_{\\mathrm{tot}}(t)\$, where \$\\delta\_{\\mathrm{tot}}(t)\$ absorbs external disturbances and residual inner-loop tracking errors.

- **Cascaded SMC+PI (Conditional Finite-Time Reaching & UUB Stability):** With sliding surface \$s \= v \+ \\lambda(x \- x\_{\\mathrm{ref}})\$ and boundary-layer control law \$I\_{\\mathrm{cmd}} \= \\sqrt{\\frac{2 m\_{\\mathrm{nom}} x^2}{k\_{\\mathrm{nom}}}\[g \+ \\lambda v \+ \\eta \\operatorname{sat}(s/\\phi)\]}\$ (\$\\eta \= 2.0\\text{ m/s}^2\$, \$\\phi \= 1\\times 10^{-2}\\text{ m/s}\$), the parametric mismatch \$(1 \- \\rho)(g \+ \\lambda v)\$ enters as matched uncertainty through the input channel, yielding the closed-loop sliding dynamics \$\\dot{s} \= (1 \- \\rho)(g \+ \\lambda v) \- \\rho \\eta \\operatorname{sat}(s/\\phi) \+ \\delta\_{\\mathrm{tot}}(t)\$. Choosing \$V\_1(s) \= \\frac{1}{2} s^2\$ yields \$\\dot{V}\_1 \\le \-\[\\rho \\eta \- \|(1 \- \\rho)(g \+ \\lambda v) \+ \\delta\_{\\mathrm{tot}}(t)\|\]\|s\|\$ for all \$\|s\| \> \\phi\$. Because \$(1 \- \\rho)g\$ enters as a persistent bias whenever \$\\rho \\ne 1\$, finite-time reaching and Uniformly Ultimately Bounded (UUB) stability hold conditionally only when \$\\rho \\eta \> \|(1 \- \\rho)g\| \+ D\_{\\mathrm{dyn}}\$, defining an analytical admissible range \$\\rho \\in \[0.831,\\ 1.257\]\$ for \$D\_{\\mathrm{dyn}} \= 0\$ (which narrows further under transient velocity \$\\lambda v\$ and inner-loop lag, consistent with the empirical pass boundary \$\\rho \\in \[0.833,\\ 1.250\]\$ and failures at \$\\rho \\le 0.80\$ or \$\\rho \= 1.50\$ in Section 9.13). Within this admissible regime, trajectories reach \$\|s\| \\le \\phi\$ in finite time with ideal unsaturated upper bound \$t\_{r,\\mathrm{ideal}} \\le (\|s(0)\| \- \\phi)/(\\eta \- D) \\approx 0.020\\text{ s}\$ in the nominal case (\$\\rho \= 1\$, \$D \\approx 0\$, \$\|s(0)\| \= 0.050\\text{ m/s}\$); the observed reaching time of \$0.0277\\text{ s}\$ exceeds this ideal bound due to initial \$+24\\text{ V}\$ voltage saturation (\$8.18\\text{ ms}\$) and inner-loop current rise lag, which explain the discrepancy rather than corroborating the unsaturated bound. Inside \$\|s\| \\le \\phi\$ with \$\\rho \\ne 1\$ and \$\\delta\_{\\mathrm{tot}} \= 0\$, setting \$\\dot{s} \= 0\$ (\$v \= 0\$, \$s \= \\lambda e\_{\\mathrm{ss}}\$) yields a non-zero equilibrium offset \$e\_{\\mathrm{ss}} \= \\frac{(1 \- \\rho) g \\phi}{\\rho \\eta \\lambda}\$ due to the lack of integral action.  
- **Cascaded AFSMC+PI (Conditional Lyapunov Adaptation with Projection & UUB Stability):** Grouping the matched parametric mismatch and residual uncertainty normalized by \$\\rho \> 0\$ as \$\\Delta\_{\\mathrm{norm}}(x, s, t) \= \\frac{1 \- \\rho}{\\rho}(g \+ \\lambda v) \+ \\frac{1}{\\rho}\\delta\_{\\mathrm{tot}}(t) \= \\boldsymbol{\\theta}^{\*\\mathsf{T}} \\boldsymbol{\\xi}(x, s) \+ \\varepsilon(t)\$ over the compact operating domain—under the explicit assumption that optimal weights \$\\boldsymbol{\\theta}^\* \\in \[-6, 8\]^9\$ exist with bounded universal approximation error \$\|\\varepsilon(t)\| \\le \\bar{\\varepsilon}\$—the outer control law \$I\_{\\mathrm{cmd}} \= \\sqrt{\\frac{2 m\_{\\mathrm{nom}} x^2}{k\_{\\mathrm{nom}}}\[g \+ \\lambda v \+ \\boldsymbol{\\theta}^\\mathsf{T}\\boldsymbol{\\xi} \+ k\_s \\operatorname{sat}(s/\\phi)\]}\$ (\$k\_s \= 1.0\\text{ m/s}^2\$, \$\\Gamma \= 1000\$) yields \$\\dot{s} \= \\rho\\left\[\\tilde{\\boldsymbol{\\theta}}^\\mathsf{T}\\boldsymbol{\\xi} \+ \\varepsilon \- k\_s \\operatorname{sat}(s/\\phi)\\right\]\$, where \$\\tilde{\\boldsymbol{\\theta}} \= \\boldsymbol{\\theta}^\* \- \\boldsymbol{\\theta}\$. Using the projection adaptation law \$\\dot{\\theta}\_i \= \\operatorname{Proj}\_{\[-6, 8\]}(\\Gamma s \\xi\_i)\$ guarantees \$\\boldsymbol{\\theta}(t) \\in \[-6, 8\]^9\$ for all \$t \\ge 0\$ (preventing parameter drift) and satisfies \$\\tilde{\\boldsymbol{\\theta}}^\\mathsf{T}(s\\boldsymbol{\\xi} \- \\frac{1}{\\Gamma}\\dot{\\boldsymbol{\\theta}}) \\le 0\$. For the \$\\rho\$-weighted composite Lyapunov candidate \$V\_2(s, \\tilde{\\boldsymbol{\\theta}}) \= \\frac{1}{2\\rho} s^2 \+ \\frac{1}{2\\Gamma}\\tilde{\\boldsymbol{\\theta}}^\\mathsf{T}\\tilde{\\boldsymbol{\\theta}}\$, differentiating outside the boundary layer (\$\|s\| \> \\phi\$) gives \$\\dot{V}\_2 \= s\\tilde{\\boldsymbol{\\theta}}^\\mathsf{T}\\boldsymbol{\\xi} \+ s\\varepsilon \- k\_s \|s\| \- \\frac{1}{\\Gamma}\\tilde{\\boldsymbol{\\theta}}^\\mathsf{T}\\dot{\\boldsymbol{\\theta}} \\le \-(k\_s \- \\bar{\\varepsilon})\|s\|\$. Conditionally upon remaining inside the compact approximation domain and unsaturated actuator envelope with \$k\_s \> \\bar{\\varepsilon}\$, UUB stability of \$(s, e, \\boldsymbol{\\theta})\$ holds while online fuzzy estimation \$\\hat{\\delta} \= \\boldsymbol{\\theta}^\\mathsf{T}\\boldsymbol{\\xi}\$ compensates the \$\\frac{1 \- \\rho}{\\rho}g\$ bias; empirically, AFSMC+PI maintains levitation across the tested mismatch cases \$\\rho \\in \[0.667,\\ 1.500\]\$ (Section 9.13), though analytical UUB guarantees remain local to the compact domain where \$k\_s \> \\bar{\\varepsilon}\$ holds.  
- **Numerical Observation & Artifact Storage:** The nominal 3rd-order validations in Sections 9.7–9.8 (SMC+PI reaching time \$0.0277\\text{ s}\$ with \$98.64\\%\$ in-boundary-layer residency; AFSMC+PI reaching time \$0.0379\\text{ s}\$ with \$98.10\\%\$ in-boundary-layer residency and bounded weights \$\\boldsymbol{\\theta} \\in \[-0.1176, 0.7244\]\\text{ m/s}^2\$) and the parameter mismatch and adaptation ablation benchmarks in Section 9.13 (stored as lightweight CSV summary tables rather than large `.mat` trajectory archives) illustrate how saturation, inner-loop lag, and online adaptation affect transient reaching and steady-state behavior.

### 9.13 3rd-Order Parameter Mismatch & AFSMC Adaptation Ablation (1 Jan 2027\)

To rigorously quantify parametric robustness and isolate the contribution of online Lyapunov fuzzy adaptation on the upgraded 3rd-order Quanser MAGLEV plant, a dedicated benchmark script (`Experiments/3rd_order-model/run_mismatch_ablation_3rd_order.m`, \$T \= 3.0\\text{ s}\$, nominal regulation from \$x(0) \= 7.0\\text{ mm}\$ to \$x\_{\\mathrm{ref}} \= 6.0\\text{ mm}\$, interval-wise `ode45` at \$T\_s \= 1\\text{ ms}\$) was executed. To keep repository artifacts compact, results are stored as lightweight CSV summaries in `Results/3rd_Order_Quanser/Mismatch_Ablation/mismatch_3rd_order_summary.csv` and `Results/3rd_Order_Quanser/Mismatch_Ablation/afsmc_ablation_3rd_order_summary.csv` rather than large `.mat` trajectory files.

#### Part A — Parameter Mismatch Benchmark (10 Scenarios, 4 Controllers)

> **Audit & Authoritative Data Note:** The exported CSV file `Results/3rd_Order_Quanser/Mismatch_Ablation/mismatch_3rd_order_summary.csv` is the authoritative source for exact per-scenario RMSE, SSE, and settling-time values across all 10 mismatch cases (where LQI+PI achieves the lowest RMSE across all 10 scenarios). Note also that this parametric mismatch benchmark uses continuous ideal state feedback (\$T\_s \= 1\\text{ ms}\$ logging grid) and tests `Coupled: m+15%, k-15%, R+20%, L+10%` in the coupled perturbation case; additionally, while AFSMC+PI achieves a 10/10 pass rate, it exhibits longer settling times (\$\~1.2\\text{--}2.5\\text{ s}\$) under severe mass and force-constant errors while its fuzzy weights adapt.  
All four cascaded controllers (`PIDF+PI`, `LQI+PI`, `SMC+PI`, and `AFSMC+PI`) were evaluated across 10 parametric perturbation cases covering mass \$m\$ (\$\\pm 20\\%\$), force constant \$k\$ (\$\\pm 20\\%\$), coil resistance \$R\$ (\$+25\\%\$), coil inductance \$L\$ (\$+20\\%\$), and severe multi-parameter combinations. Across the campaign, **PIDF+PI, LQI+PI, and AFSMC+PI each achieved a 10/10 PASS rate**, whereas **SMC+PI achieved 6/10 PASS**, failing on the 4 scenarios outside its admissible input-gain mismatch ratio \$\\rho \= (k\_{\\mathrm{actual}} m\_{\\mathrm{nom}}) / (k\_{\\mathrm{nom}} m\_{\\mathrm{actual}})\$:

- `Force k -20%` (\$\\rho \= 0.80000\$): `FAIL (Drop)` — insufficient equivalent current command causes the ball to fall to the lower pedestal (\$x \\ge 12.2\\text{ mm}\$).  
- `Worst1: m+20%, k-20%` (\$\\rho \= 0.66667\$): `FAIL (Drop)` — severe downward gravity bias \$(1 \- \\rho)g \= \+3.27\\text{ m/s}^2\$ exceeds fixed switching authority \$\\rho\\eta \= 1.33\\text{ m/s}^2\$.  
- `Worst2: m-20%, k+20%` (\$\\rho \= 1.50000\$): `FAIL (Magnet Contact)` — over-estimated upward magnetic force pulls the sphere into the electromagnet contact guard (\$x \\le 0.2\\text{ mm}\$).  
- `Coupled: m+15%, k-15%, R+20%, L+10%` (\$\\rho \= 0.73913\$): `FAIL (Drop)` — combined mechanical gain deficit and elevated coil resistance/inductance lead to loss of levitation.  
- **Boundary-Layer Offset Behavior on Single-Parameter Perturbations:** In `Mass +20%` (\$\\rho \= 0.83333\$, \$\\mathrm{SSE} \= 0.1962\\text{ mm}\$), `Mass -20%` (\$\\rho \= 1.25000\$, \$\\mathrm{SSE} \= 0.1962\\text{ mm}\$), and `Force k +20%` (\$\\rho \= 1.20000\$, \$\\mathrm{SSE} \= 0.1635\\text{ mm}\$), `SMC+PI` avoids physical contact (`PASS`), but without integral action or online adaptation it exhibits a persistent steady-state offset outside the strict \$\\pm 2\\%\$ (\$\\pm 0.020\\text{ mm}\$) settling band, resulting in `Settling_s = NaN`.

| Scenario (\$\\rho\$) | PIDF+PI RMSE / SSE / \$T\_s\$ | LQI+PI RMSE / SSE / \$T\_s\$ | SMC+PI Status & RMSE / SSE / \$T\_s\$ | AFSMC+PI RMSE / SSE / \$T\_s\$ |
| :---- | ----: | ----: | ----: | ----: |
| Nominal (\$1.00000\$) | 0.1045 / 0.0000 / 0.292 | 0.0946 / 0.0000 / 0.289 | PASS: 0.1011 / 0.0000 / 0.101 | 0.1106 / 0.0003 / 0.182 |
| Mass \+20% (\$0.83333\$) | 0.1014 / 0.0000 / 0.487 | 0.0948 / 0.0000 / 0.304 | PASS\*: 0.2070 / 0.1962 / NaN | 0.1048 / 0.0011 / 0.244 |
| Mass \-20% (\$1.25000\$) | 0.1112 / 0.0000 / 0.541 | 0.0945 / 0.0000 / 0.270 | PASS\*: 0.2074 / 0.1962 / NaN | 0.1173 / 0.0000 / 0.114 |
| Force k \+20% (\$1.20000\$) | 0.1102 / 0.0000 / 0.525 | 0.0946 / 0.0000 / 0.274 | PASS\*: 0.1782 / 0.1635 / NaN | 0.1157 / 0.0000 / 0.125 |
| Force k \-20% (\$0.80000\$) | 0.1008 / 0.0000 / 0.506 | 0.0950 / 0.0000 / 0.309 | FAIL (Drop) | 0.1066 / 0.0012 / 0.309 |
| Coil R \+25% (\$1.00000\$) | 0.1045 / 0.0000 / 0.292 | 0.0946 / 0.0000 / 0.289 | PASS: 0.1011 / 0.0000 / 0.101 | 0.1106 / 0.0003 / 0.182 |
| Coil L \+20% (\$1.00000\$) | 0.1046 / 0.0000 / 0.293 | 0.0947 / 0.0000 / 0.289 | PASS: 0.1011 / 0.0000 / 0.101 | 0.1106 / 0.0003 / 0.182 |
| Worst1: m+20%, k-20% (\$0.66667\$) | 0.0987 / 0.0000 / 0.677 | 0.0974 / 0.0000 / 0.340 | FAIL (Drop) | 0.6723 / 0.0029 / 2.273 |
| Worst2: m-20%, k+20% (\$1.50000\$) | 0.1235 / 0.0000 / 0.659 | 0.1045 / 0.0000 / 0.264 | FAIL (Magnet Contact) | 0.3516 / 0.0016 / 1.484 |
| Coupled: m+15%, k-15%, R+20%, L+10% (\$0.73913\$) | 0.0996 / 0.0000 / 0.562 | 0.0956 / 0.0000 / 0.321 | FAIL (Drop) | 0.3204 / 0.0022 / 1.242 |

*\*Note: In `Mass +20%`, `Mass -20%`, and `Force k +20%`, `SMC+PI` remains levitated without contact but exhibits a persistent steady-state offset outside the \$\\pm 2\\%\$ settling band (`Settling_s = NaN`).*

#### Part B — AFSMC Adaptation Ablation (\$\\Gamma \= 1000\$ vs. \$\\Gamma \= 0\$, 5 Cases)

To isolate the impact of online fuzzy parameter adaptation, `AFSMC+PI` (\$\\Gamma \= 1000\$, \$k\_s \= 1.0\\text{ m/s}^2\$) was compared directly against its non-adaptive ablated counterpart (\$\\Gamma \= 0\$, \$\\hat{\\delta}(t) \\equiv 0\$, \$k\_s \= 1.0\\text{ m/s}^2\$) across 5 nominal, disturbance, and severe mismatch scenarios. While both variants pass the benign nominal and nominal-plus-pulse cases, freezing adaptation (\$\\Gamma \= 0\$) leaves only the low residual switching gain \$k\_s \= 1.0\\text{ m/s}^2\$, causing physical contact failure on all three severe mismatch and combined cases, whereas enabling Lyapunov adaptation (\$\\Gamma \= 1000\$) achieves 5/5 PASS by driving \$\\hat{\\delta}(t)\$ up to \$4.08\\text{--}6.22\\text{ m/s}^2\$ to compensate the unmodeled force bias:

| Test Case | Ablated (\$\\Gamma \= 0\$) Status | Ablated RMSE (mm) | Adaptive (\$\\Gamma \= 1000\$) Status | Adaptive RMSE (mm) | Max \$\|\\hat{\\delta}\|\$ (\$\\text{m/s}^2\$) |
| :---- | ----: | ----: | ----: | ----: | ----: |
| Nominal (0%) | PASS | 0.11810 | PASS | 0.11057 | 0.35687 |
| Nominal \+ Pulse \$0.8\\text{ m/s}^2\$ | PASS | 0.13421 | PASS | 0.11965 | 0.56891 |
| Worst1: m+20%, k-20% | FAIL (Drop) | NaN | PASS | 0.67232 | 6.22330 |
| Worst2: m-20%, k+20% | FAIL (Magnet Contact) | NaN | PASS | 0.35158 | 4.07770 |
| Worst1 \+ Pulse \$0.8\\text{ m/s}^2\$ | FAIL (Drop) | NaN | PASS | 0.67529 | 6.22330 |

## Appendix A: References

1. Li, H.-W., et al. (2025). Self-Tuning Dual-Layer Sliding Mode Control of Electromagnetic Suspension System. *IEEE Transactions on Intelligent Transportation Systems*.  
2. Jastrzębski, M., & Kabziński, J. (2024). Adaptive control of magnetic levitation system based on fuzzy inversion. *Scientific Reports*.  
3. Sun, Y., et al. (2023). A Fuzzy-Logic-System-Based Cooperative Control for the Multielectromagnets Suspension System of Maglev Trains. *IEEE Transactions on Fuzzy Systems*.  
4. Dong, W., et al. (2026). Simulation control analysis of a magnetic levitation flywheel rotor system based on a fuzzy PID control algorithm. *Scientific Reports*.  
5. Wang, S.-M., et al. (2026). Transfer Learning-Based Deep Reinforcement Learning for Adaptive Control of Maglev Trains. *IEEE Transactions on Automation Science and Engineering*.  
6. Abdollahzadeh, M., & Pourgholi, M. (2023). Adaptive fuzzy sliding mode control of magnetic levitation system based on Interval Type-2 Fuzzy Neural Network Identification with an Extended Kalman–Bucy filter. *Engineering Applications of Artificial Intelligence*.  
7. Kumar, B., et al. (2025). Enhanced Position Tracking of Maglev Using Data-Driven Adaptive Control With Neural Network Disturbance Estimator. *IEEE Transactions on Industry Applications*.  
8. Su, X., et al. (2023). Fuzzy adaptive terminal sliding mode control based on recurrent neural network compensation for a maglev system. *Engineering Applications of Artificial Intelligence*.  
9. Sim, et al. (2025). Simultaneous Estimation of Velocity and Mass Using an Augmented Extended Kalman Filter for Sliding Mode Control of Precision Magnetic Levitation Systems. *IEEE Access*, 13, 209205–209216.

---

## Appendix B: Reviewed Project Artifacts

### B.1 Active PID Artifacts (Upgraded 3rd-Order Cascaded Baseline)

```
Controllers/PID/
├── design_pid_final.m
├── setup_pid_simulation.m
├── run_pid_nominal.m
├── analyze_pid_nonlinear.m
├── build_modular_pid_simulink.m
├── pid_cascade_simulink_nonlinear.slx
├── pid_final.mat
└── pid_nominal_results.mat
```

### B.2 Active LQI, SMC, AFSMC, Robustness & GUI Artifacts (2nd-Order Baseline & Platform)

- **LQI:** `design_lqi.m`, `setup_lqi_simulation.m`, `validate_lqi_nonlinear.m`, `analyze_lqi_nonlinear.m`, `build_modular_lqi_simulink.m`, `lqi_cascade_simulink_nonlinear.slx`, `lqi_final.mat`, `lqi_nominal_results.mat`  
- **SMC:** `design_smc.m`, `setup_smc_simulation.m`, `smc_controller_scalar.m`, `analyze_smc_nonlinear.m`, `build_modular_smc_simulink.m`, `smc_cascade_simulink_nonlinear.slx`, `SMC_simulink_nonlinear.slx`, `smc_final.mat`, `smc_nominal_results.mat`, `verify_smc_stability.m`, `SMC_STABILITY_PROOF.md`  
- **AFSMC:** `design_afsmc.m`, `afsmc_fuzzy_basis.m`, `afsmc_controller_simulink.m`, `setup_afsmc_simulation.m`, `analyze_afsmc_nonlinear.m`, `build_modular_afsmc_simulink.m`, `afsmc_cascade_simulink_nonlinear.slx`, `afsmc_final.mat`, `afsmc_nominal_results.mat`  
- **Robustness, Estimation & 3rd-Order Benchmarks:** `Experiments/Robustness/` (`maglev_ekf.m`, parameter uncertainty, force disturbance, combined pilot, and estimator comparison scripts), `Experiments/compare_4controllers_3rd_order.m`, `Experiments/3rd_order-model/run_noise_4controllers_3rd_order.m`, `Experiments/3rd_order-model/run_ekf_comparison_3rd_order.m`, `Experiments/3rd_order-model/run_multiseed_noise_ekf_3rd_order.m`, `Experiments/3rd_order-model/compare_phased_ideal_vs_ekf_q001.m`, `Experiments/3rd_order-model/run_mismatch_ablation_3rd_order.m`, `Results/3rd_Order_Quanser/Phased_10p5s/compare_4controllers_3rd_order_summary.csv`, `Results/3rd_Order_Quanser/Noise_AWGN/`, `Results/3rd_Order_Quanser/Estimator_EKF/ekf_comparison_gentle_4ctrl_summary.csv`, `Results/3rd_Order_Quanser/Estimator_EKF/multiseed_5seeds_gentle_summary.csv`, `Results/3rd_Order_Quanser/Estimator_EKF/multiseed_5seeds_aggressive_summary.csv`, `Results/3rd_Order_Quanser/Estimator_EKF/multiseed_5seeds_summary.png`, `Results/3rd_Order_Quanser/Combined_EKF_Phased/phased_ideal_baseline_summary.csv`, `Results/3rd_Order_Quanser/Combined_EKF_Phased/phased_ekf_q0.0001_10um_summary.csv`, `Results/3rd_Order_Quanser/Combined_EKF_Phased/phased_ideal_vs_ekf_q0.01_10um.mat`, `Results/3rd_Order_Quanser/Combined_EKF_Phased/phased_ideal_vs_ekf_q0.0001_10um.mat`, `Results/3rd_Order_Quanser/Mismatch_Ablation/mismatch_3rd_order_summary.csv`, and `Results/3rd_Order_Quanser/Mismatch_Ablation/afsmc_ablation_3rd_order_summary.csv`  
- **GUI:** `GUI/maglev_dashboard_gui.m` (active 3rd-order real-time console with manual disturbance injection and vertical gap gauge); legacy 2nd-order GUIs (`maglev_gui.m`, `maglev_live_app.mlapp`, `LiveLab/`) are archived under `GUI/Archive/` and `Legacy_2ndOrder_CurrentInput/GUI/`.

---

## Appendix C: Reproducibility Record

### C.1 Upgraded 3rd-Order Cascaded Quanser MAGLEV Baseline (20–22 Nov 2026\)

```
Plant (Quanser MAGLEV 3rd-Order Electromechanical):
  m = 0.068 kg
  g = 9.81 m/s^2
  k = 6.53e-5 N*m^2/A^2
  L = 0.4125 H (with variable inductance L_eff(x) = L + k/x)
  R = 10 Ohm
  Rs = 1 Ohm
  x0 = 6.0 mm (0.006 m)
  I0 = 0.857627 A
  V0 = 9.433901 V
  Current limits = [0, 3] A
  Voltage limits = [-24, +24] V

Nominal Experiment:
  x(0) = 7.0 mm (0.007 m)
  v(0) = 0 m/s
  I(0) = 0.857627 A
  x_ref = 6.0 mm (0.006 m)
  T = 2 s

Inner Current Loop (PI + Feedforward V0 + Anti-Windup):
  zeta_e = 0.80, omega_ne = 350 rad/s
  kpe = 220.0 V/A
  kie = 50531.25 V/(A*s)
  Kbi = 229.6875 s^-1

Outer Position Loop (PIDF + Feedforward I0 + Anti-Windup):
  zeta_b = 0.69, omega_nb = 19.3 rad/s, p0 = 40 rad/s
  Kp = -205.7890 A/m
  Ki = -651.2897 A/(m*s)
  Kd = -2.9127 A*s/m
  N_pid = 500 s^-1
  Kb = 50 s^-1

Cascaded LQI+PI Outer Position & Inner Current Loop (3rd-Order Quanser MAGLEV):
  Q = diag([1e5, 50, 2e7]), R = 1
  K1 = -602.3456023219 A/m, K2 = -10.1320942078 A*s/m, K3 = -4472.1359549996 A/(m*s)
  kpe = 220.0 V/A, kie = 50531.25 V/(A*s), Kbi = 229.6875 s^-1

  Closed-loop poles: -186.61 +- 361.19i, -13.53, -43.05, -130.20


Cascaded SMC+PI Outer Sliding Mode & Inner Current Loop (3rd-Order Quanser MAGLEV):

  lambda = 50.0 s^-1, eta = 2.0 m/s^2, phi = 1e-2 m/s
  i_cmd = sqrt(max((2*m*x^2/k)*(g + lambda*v + eta*sat(s/phi)), 0)), saturated to [0, 3] A
  kpe = 220.0 V/A, kie = 50531.25 V/(A*s), Kbi = 229.6875 s^-1



  Reaching time = 0.027680 s, In-BL fraction = 98.64 %, Current TV = 0.5468 A

Cascaded AFSMC+PI Outer Adaptive Fuzzy Sliding Mode & Inner Current Loop (3rd-Order Quanser MAGLEV):
  lambda = 50.0 s^-1, k_s = 1.0 m/s^2, phi = 1e-2 m/s, Gamma = 1000
  TSK Fuzzy basis: 3x3 Gaussian (9 rules), e_scale = 1e-3 m, s_scale = 5e-2 m/s, sigma = 0.6
  Projection bounds: theta in [-6, 8] m/s^2
  i_cmd = sqrt(max((2*m*x^2/k)*(g + lambda*v + delta_hat + k_s*sat(s/phi)), 0)), saturated to [0, 3] A
  kpe = 220.0 V/A, kie = 50531.25 V/(A*s), Kbi = 229.6875 s^-1



  Reaching time = 0.037931 s, In-BL fraction = 98.10 %, Current TV = 0.4827 A, Delta_hat = [0.0000, 0.3569] m/s^2


```

### C.2 Legacy 2nd-Order Baseline Parameters (Sections 4–6.1)

```
Plant: m = 0.1 kg, g = 9.81 m/s^2, k = 6.146e-4, x0 = 8 mm, i0 = 0.319615780 A, i in [0, 1] A
PID: Kp = -67.05852956, Ki = -408.99465046, Kd = -2.68710611, N = 1000, Kb = 20
LQI: Q = diag([1e4, 100, 1e6]), R = 1, K = [-219.6725879358, -10.3516697599, -1000]
SMC: lambda = 50, eta = 2, phi = 1e-4
AFSMC: lambda = 50, k_s = 1, phi = 1e-4, Gamma = 1000, 9 Gaussian rules, theta in [-6, 8]
```

---

*End of Project Log — updated on 1 January 2027 to include the 3rd-order parameter mismatch and AFSMC adaptation ablation benchmarks (Section 9.13), conditional stability analysis for Cascaded SMC+PI and AFSMC+PI (Section 9.12), final 3rd-order GUI refinements, and the No-EKF fairness audit across `run_noise_4controllers_3rd_order.m`, `run_ekf_comparison_3rd_order.m`, and `maglev_dashboard_gui.m`.*