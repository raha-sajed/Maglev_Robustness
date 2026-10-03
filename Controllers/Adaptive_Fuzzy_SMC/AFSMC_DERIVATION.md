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

The nonnegative current command is:

$$
i_{\mathrm{cmd}}
=
\sqrt{
\frac{m_nx^2}{k_n}a_c
}.
$$

Substitution into the actual plant gives:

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

Assume that, in a compact operating region:

$$
\Delta
=
\theta^{*\mathsf{T}}\xi+\varepsilon,
\qquad
|\varepsilon|\leq\bar\varepsilon.
$$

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

## 7. Lyapunov argument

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

Outside the boundary layer:

$$
\dot V
\leq
-
\left(k_s-\bar\varepsilon\right)|s|.
$$

Therefore the sufficient condition is:

$$
k_s>\bar\varepsilon.
$$

Inside the boundary layer:

$$
\dot V
\leq
|s|\bar\varepsilon
-
\frac{k_s}{\phi}s^2.
$$

Thus the conservative ultimate sliding-variable bound is:

$$
|s|
\leq
\frac{\phi\bar\varepsilon}{k_s}.
$$

The projection operator preserves the Lyapunov inequality when the ideal
parameter vector is contained in the declared projection set and the standard
projection property holds.

This establishes uniform ultimate boundedness rather than exact asymptotic
convergence in the presence of nonzero fuzzy approximation error.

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

Therefore the square-root argument remains positive.

The largest command occurs approximately at:

```text
x = 10 mm
v = +0.05 m/s
hat_Delta = +8 m/s^2
sat(s/phi) = +1
```

which gives a current below 1 A for the nominal inverse model. The exact
current limit is checked numerically during every validation run.

If the parameter bounds, state envelope, or disturbance magnitude are
increased, this feasibility calculation must be repeated.

## 10. Assumptions and limitations

The initial proof assumes:

1. the reference is constant;
2. \(m_a\) and \(k_a\) are unknown positive constants;
3. position and velocity are available;
4. the lumped uncertainty is continuous or bounded;
5. the fuzzy approximation error is bounded in the declared compact region;
6. the ideal fuzzy parameters lie inside the projection bounds;
7. the current command does not saturate;
8. the square-root argument is positive;
9. \(x>0\).

If current clipping or radicand clipping becomes active, the ideal closed-loop
equation changes and the nominal Lyapunov derivation no longer applies
directly. Every simulation must therefore log the raw command, applied
current, radicand, and projection activity.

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
