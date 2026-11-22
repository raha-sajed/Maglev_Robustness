# Adaptive Fuzzy-SMC — Initial Derivation

## 1. Design objective

The fixed-gain SMC has been validated nominally, but its conservative
simultaneous uncertainty certificate is limited. The purpose of the Adaptive
Fuzzy-SMC is to estimate the lumped matched uncertainty online while retaining
a smaller bounded robust term.

This first design is intentionally minimal and reproducible:

- constant position reference;
- current as the direct plant input;
- two normalized fuzzy inputs;
- nine zero-order Takagi–Sugeno rules;
- online adaptation of consequent parameters;
- projection bounds on adaptive parameters;
- an external physical-current limit of 0–1 A.

The initial implementation must be validated independently with `ode45`
before a Simulink model is constructed.

### Evidence status

This document derives conditional ideal-feedback relations. It does not certify
the implemented controller over the full robustness campaign or with sampled
measurements. Nominal ODE/Simulink checks and finite scenario results provide
separate numerical evidence; they do not establish all assumptions below.

The controller equations and frozen gains are unchanged by this clarification.

## 2. Uncertain plant

The actual Maglev model is written as

$$
\ddot x
=
g_a-\frac{k_a}{m_a}\frac{i^2}{x^2}+d_a(t),
$$

where \(d_a(t)\) is an additive matched acceleration disturbance.

The controller uses nominal parameters \(m_n\), \(k_n\), and \(g_n\). Define:

$$
b_n(x)=\frac{k_n}{m_nx^2},
\qquad
b_a(x)=\frac{k_a}{m_ax^2},
$$

and:

$$
\rho=\frac{b_a}{b_n}
=\frac{k_am_n}{m_ak_n}.
$$

For constant positive \(m_a\) and \(k_a\), \(\rho\) is an unknown positive
constant.

## 3. Error and sliding variable

For a constant reference:

$$
e=x-x_{\mathrm{ref}},
\qquad
\dot e=v.
$$

The sliding variable remains identical to the fixed-gain SMC:

$$
s=v+\lambda e,
\qquad
\lambda=50\ \mathrm{s^{-1}}.
$$

Therefore:

$$
\dot s
=
g_a+\lambda v+d_a-b_a i^2.
$$

## 4. Nominal inverse and lumped uncertainty

Define the nominal magnetic-acceleration command:

$$
a_c
=
g_n+\lambda v+\hat\Delta
+k_s\operatorname{sat}\left(\frac{s}{\phi}\right).
$$

For true position feedback, positive gap, and a nonnegative acceleration
command, the nonnegative current command is:

$$
i_{\mathrm{cmd}}
=
\sqrt{
\frac{m_nx^2}{k_n}a_c
}.
$$

Substitution into the actual plant gives the following relation only when the
applied current equals this command. The implementation's position floor,
radicand clipping and external current saturation must be inactive for this
identity to apply unchanged:

$$
\dot s
=
g_a+\lambda v+d_a
-\rho
\left[
g_n+\lambda v+\hat\Delta
+k_s\operatorname{sat}\left(\frac{s}{\phi}\right)
\right].
$$

Define the unknown lumped term:

$$
\Delta(\chi,t)
=
\frac{g_a+\lambda v+d_a}{\rho}
-
\left(g_n+\lambda v\right).
$$

Then:

$$
\dot s
=
\rho
\left[
\Delta-\hat\Delta
-k_s\operatorname{sat}\left(\frac{s}{\phi}\right)
\right].
$$

The uncertain parameter ratio, disturbance, and nominal-model mismatch are
now contained in \(\Delta\).

## 5. Fuzzy approximator

Use two normalized inputs:

$$
z_e
=
\operatorname{sat}\left(\frac{e}{e_{\mathrm{scale}}}\right),
\qquad
z_s
=
\operatorname{sat}\left(\frac{s}{s_{\mathrm{scale}}}\right).
$$

Initial scaling:

```text
e_scale = 1e-3 m
s_scale = 5e-2 m/s
```

Each input uses three Gaussian membership functions:

```text
Negative, Zero, Positive
centers = [-1, 0, 1]
sigma = 0.6
```

The product rule strengths are:

$$
w_{pq}
=
\mu_p(z_e)\mu_q(z_s).
$$

The normalized fuzzy basis is:

$$
\xi_j
=
\frac{w_j}{\sum_{\ell=1}^{9}w_\ell}.
$$

Consequently:

$$
\xi_j\geq0,
\qquad
\sum_{j=1}^{9}\xi_j=1.
$$

The zero-order Takagi–Sugeno estimate is:

$$
\hat\Delta
=
\hat\theta^\mathsf{T}\xi.
$$

Assume that, over a declared operating region and time interval, there is a
single constant vector \(\theta^*\) in the projection box such that:

$$
\Delta
=
\theta^{*\mathsf{T}}\xi+\varepsilon,
\qquad
|\varepsilon|\leq\bar\varepsilon.
$$

This is an assumption, not a certified approximation result for the nine rules.
The residual includes everything the fixed basis cannot represent, including
time-varying disturbance effects. Equal fuzzy inputs can correspond to different
disturbances; clipping the normalized inputs also removes information outside
their scaling intervals. Neither a small residual nor a suitable ideal vector
follows solely from the number of rules or the normalization of their weights.

A numerical value of \(\bar\varepsilon\) has not been established for the tested
uncertainty/disturbance range. In particular, membership of an ideal vector in
the box and the required gain margin must not be inferred from nominal success.
If a time-varying ideal vector is used instead, its derivative contributes an
additional term to the Lyapunov derivative and requires a different argument.

Define:

$$
\tilde\theta=\theta^*-\hat\theta.
$$

Then:

$$
\dot s
=
\rho
\left[
\tilde\theta^\mathsf{T}\xi+\varepsilon
-k_s\operatorname{sat}\left(\frac{s}{\phi}\right)
\right].
$$

## 6. Adaptive law

The initial adaptation law is:

$$
\dot{\hat\theta}
=
\Gamma\xi s,
$$

with scalar initial adaptation gain:

$$
\Gamma=1000.
$$

The parameter vector is initialized at zero.

To avoid unbounded parameter drift and preserve current feasibility, a
componentwise projection operator is used:

$$
\dot{\hat\theta}
=
\operatorname{Proj}
\left(
\hat\theta,\Gamma\xi s
\right).
$$

Initial projection bounds:

$$
-6\leq\hat\theta_j\leq8
\quad
\mathrm{m/s^2}.
$$

Because the normalized fuzzy output is a convex combination of the
consequents:

$$
-6\leq\hat\Delta\leq8
\quad
\mathrm{m/s^2}.
$$

These bounds are preliminary and belong to the declared state envelope. They
must be revisited if the envelope or disturbance limits change.

The implementation blocks an outward parameter derivative at either box face.
For the ideal continuous-time system initialized in the box, this is a
componentwise projection onto allowable directions. A numerical integrator can
overshoot a face; recorded bounds and integration tolerances must be checked
separately. Projection bounds the estimate, but does not prove convergence to
physical parameters or exact identification of the disturbance.

## 7. Conditional Lyapunov argument

This section assumes constant \(\rho>0\), constant \(\theta^*\), true position
and velocity feedback, the residual representation in Section 5, and an
unclipped current inverse. Relations hold while those assumptions remain valid.

For constant \(\rho>0\), choose:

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

Without active projection:

$$
\dot V
=
s
\left[
\tilde\theta^\mathsf{T}\xi+\varepsilon
-k_s\operatorname{sat}\left(\frac{s}{\phi}\right)
\right]
-
\tilde\theta^\mathsf{T}
\Gamma^{-1}
\dot{\hat\theta}.
$$

Using:

$$
\dot{\hat\theta}=\Gamma\xi s,
$$

the parameter-error cross term cancels:

$$
\dot V
=
s\varepsilon
-
k_s s\operatorname{sat}\left(\frac{s}{\phi}\right).
$$

### Projection contribution

Let \(y=\Gamma\xi s\) and use the implemented scalar gain
\(\Gamma=\gamma I\). The derivative with projection is:

$$
\dot V
=
s\varepsilon-k_s s\operatorname{sat}(s/\phi)
+\tilde\theta^\mathsf{T}\Gamma^{-1}
\left[y-\operatorname{Proj}(\hat\theta,y)\right].
$$

At an upper face, an outward \(y_j>0\) is blocked and
\(\theta_j^*-\hat\theta_j\leq0\). At a lower face, an outward \(y_j<0\)
is blocked and \(\theta_j^*-\hat\theta_j\geq0\). Thus each blocked
component contributes a nonpositive product when \(\theta^*\) is inside the
box. Unblocked components contribute zero. Therefore:

$$
\dot V\leq s\varepsilon-k_s s\operatorname{sat}(s/\phi).
$$

This argument is specific to the componentwise box projection and scalar gain
used here. It is not an automatic justification for arbitrary matrix gains,
different projection operators or numerical states outside the box.

### Outside the boundary layer

For \(|s|\geq\phi\):

$$
\dot V
\leq
-
\left(k_s-\bar\varepsilon\right)|s|.
$$

The strict decrease condition for this region is:

$$
k_s>\bar\varepsilon.
$$

This is not a global stability certificate by itself. For the frozen
\(k_s=1\ \mathrm{m/s^2}\), the necessary evidence for this sufficient
condition, namely \(\bar\varepsilon<1\ \mathrm{m/s^2}\), is still missing.
An unverified sufficient condition is not proof that the controller is unstable.

### Inside the boundary layer

For \(|s|\leq\phi\):

$$
\dot V
\leq
|s|\bar\varepsilon
-
\frac{k_s}{\phi}s^2.
$$

If \(\bar\varepsilon<k_s\), the right-hand side is negative where:

$$
|s|
>
\frac{\phi\bar\varepsilon}{k_s}.
$$

This quantity is a derivative-sign threshold, not a certified ultimate bound on
\(s\) in this document. The function \(V\) contains parameter error as well
as \(s\); decrease of \(V\) is not identical to monotone decrease of
\(|s|\). The earlier direct claim that this inequality alone establishes
\(|s|\leq\phi\bar\varepsilon/k_s\) as an ultimate bound is withdrawn.

A complete boundedness or convergence statement requires the domain of the
solution, parameter bounds, regularity and an attracting/invariant-set argument
to be stated and established. In particular, a compact region used to define
the residual cannot also be claimed invariant without independent justification.
No exact asymptotic tracking or parameter convergence is certified here.

### Conditional implication for tracking error

For constant reference and true states, \(\dot e+\lambda e=s\), so:

$$
e(t)=e^{-\lambda(t-t_0)}e(t_0)
+\int_{t_0}^{t}e^{-\lambda(t-\tau)}s(\tau)\,d\tau.
$$

If an independent argument establishes \(|s(t)|\leq S\) for all
\(t\geq t_0\), then:

$$
|e(t)|\leq e^{-\lambda(t-t_0)}|e(t_0)|
+\frac{S}{\lambda}\left(1-e^{-\lambda(t-t_0)}\right).
$$

This is a conditional tracking implication, not evidence that such an \(S\)
has already been established for the implementation. A final-error sample or
signed mean is not a bound on \(|s(t)|\) or on peak position error.

## 8. Initial controller parameters

```text
lambda = 50
k_s = 1
phi = 1e-4
Gamma = 1000

e_scale = 1e-3 m
s_scale = 5e-2 m/s

membership centers = [-1, 0, 1]
membership sigma = 0.6

theta_min = -6 m/s^2
theta_max =  8 m/s^2
number of rules = 9
```

The value \(k_s=1\) is the residual robust gain, not the fixed-SMC
\(\eta=2\). The fuzzy estimate is expected to compensate part of the lumped
uncertainty.

## 9. Input-feasibility check

Over the preliminary envelope:

```text
x in [6, 10] mm
|v| <= 0.05 m/s
hat_Delta in [-6, 8] m/s^2
k_s = 1 m/s^2
```

the minimum nominal acceleration command is:

$$
a_{c,\min}
=
9.81-50(0.05)-6-1
=
0.31\ \mathrm{m/s^2}.
$$

Therefore the square-root argument remains positive within this envelope,
provided that the estimate remains in the projection box.

The largest command occurs approximately at:

```text
x = 10 mm
v = +0.05 m/s
hat_Delta = +8 m/s^2
sat(s/phi) = +1
```

The envelope upper bound on acceleration command is
\(9.81+2.5+8+1=21.31\ \mathrm{m/s^2}\), giving:

$$
i_{\mathrm{cmd}}\leq
\sqrt{\frac{0.1(0.01)^2}{6.146\times10^{-4}}\,21.31}
\approx0.589\ \mathrm{A}<1\ \mathrm{A}.
$$

This is an envelope bound, not proof that its extreme components occur together
or that a trajectory stays inside the envelope. Raw-current feasibility is
included in the initial ODE acceptance and final nominal Simulink analysis.
Other robustness gates must be interpreted according to their own definitions;
limited applied current alone does not establish feasibility of the raw inverse.

If the parameter bounds, state envelope, or disturbance magnitude are
increased, this feasibility calculation must be repeated.

## 10. Assumptions and limitations

The initial proof assumes:

1. the reference is constant;
2. \(m_a\) and \(k_a\) are unknown positive constants;
3. true position and velocity are supplied to the controller;
4. bounded disturbance yields well-defined trajectories and derivative relations
   almost everywhere, including piecewise disturbance changes;
5. one constant ideal vector provides a uniformly bounded approximation residual
   throughout the declared region and interval;
6. the ideal parameters lie inside the projection bounds, and the implemented
   projection property holds;
7. the current command does not saturate;
8. the square-root argument is positive;
9. \(x>0\) and the numerical position floor is inactive;
10. any boundedness/convergence claim additionally establishes forward existence,
    its domain of validity and the relevant gain/residual condition.

If current clipping or radicand clipping becomes active, the ideal closed-loop
equation changes and the nominal Lyapunov derivation no longer applies
directly. Every simulation must therefore log the raw command, applied
current, radicand, and projection activity.

### Sampled measurement feedback is a separate case

The experiment path supplies sampled/held position \(x_m\) and estimated
velocity \(\hat v\), giving the controller surface
\(s_m=\hat v+\lambda(x_m-x_{\mathrm{ref}})\). It differs from the true-state
surface by:

$$
s_m-s=(\hat v-v)+\lambda(x_m-x).
$$

Between sample events the held position does not satisfy \(\dot x_m=v\),
and at events it can jump. In addition, the nominal current inverse uses the
controller's measured position. Thus substituting measured inputs into the
code does not preserve the true-feedback closed-loop identity of Section 4.
An extension must include sampling, estimator dynamics, measurement errors and
input feasibility. The present proof does not establish stability under noise.

Replacing estimated velocity by true velocity is useful diagnostic evidence,
but cannot by itself certify the sampled/estimated-feedback controller.

### Verification status

| Item | Current status |
|---|---|
| Ideal closed-loop substitution and adaptation cross-term sign | Algebraically derived under stated assumptions |
| Componentwise projection contribution | Nonpositive under the box/constant-ideal-vector/scalar-gain assumptions |
| Positive radicand and raw current below 1 A | Computed within the stated nominal envelope; trajectory invariance not proved |
| Constant ideal vector in the box and sufficiently small residual | Not certified over the robustness scenarios |
| Exact ultimate bound on the sliding variable | Not certified by the derivative inequality alone |
| Sampled/estimated-feedback stability and noise robustness | Not established by this derivation |
| Nominal ODE/Simulink checks | Finite numerical evidence, separate from a general proof |
| Measurement solver-refinement agreement | Previously failed SMC/AFSMC comparisons remain unresolved |

## 11. Validation sequence

The required order is:

1. run `design_afsmc.m` on the nominal nonlinear ODE;
2. verify tracking, bounded parameters, current feasibility, and finite
   signals;
3. compare the independent nominal result with fixed-gain SMC;
4. build the AFSMC Simulink model without changing the plant;
5. verify independent/Simulink agreement;
6. freeze AFSMC parameters;
7. run the predefined robustness scenarios.

No robustness ranking should be reported before steps 1–6 pass.

Before extending theoretical claims or finalizing the measurement/noise campaign:

1. define the operating domain and justify the residual bound and gain margin;
2. establish the relevant invariant-set/boundedness argument without assuming
   the desired safe operating region is invariant;
3. extend the analysis to the actual measurement path or explicitly limit claims
   to simulation evidence for the tested cases;
4. compare adaptation enabled/disabled with otherwise identical settings to
   isolate its effect; fixed SMC and AFSMC currently use different robust gains;
5. retain failures, raw feasibility diagnostics and solver agreement status.

## 12. Method references

- [Bessa, de Paula and Savi, An adaptive fuzzy sliding mode controller applied
  to a chaotic pendulum](https://arxiv.org/html/2206.01617v1): an example of
  adaptive zero-order TSK compensation with a sliding surface and explicit
  assumptions in the stability analysis. Its theorem and gains do not directly
  certify this Maglev implementation.
- [Lavretsky, Gibson and Annaswamy, Projection Operator in Adaptive
  Systems](https://arxiv.org/pdf/1112.4232): projection properties used in
  adaptive-control Lyapunov arguments. The box-projection sign argument above
  is stated for this implementation, rather than assuming identity with the
  paper's smooth operator.
