# SMC Stability and Reaching Analysis

## 1. Plant and assumptions

The nonlinear current-driven magnetic levitation model is

$$
\ddot{x}=g-\frac{k}{m}\frac{i^2}{x^2}.
$$

The reference is constant during the nominal regulation test. Therefore,

$$
e=x-x_{\mathrm{ref}}, \qquad \dot e=\dot x=v.
$$

The controller assumes that position and velocity are available and that the
physical current satisfies

$$
0\leq i\leq 1\ \mathrm{A}.
$$

The model is physically meaningful only for \(x>0\).

## 2. Sliding surface

The selected sliding surface is

$$
s=\dot e+\lambda e=v+\lambda(x-x_{\mathrm{ref}}),
$$

with

$$
\lambda=50\ \mathrm{s^{-1}}.
$$

On the ideal sliding manifold \(s=0\),

$$
\dot e=-\lambda e,
$$

and consequently

$$
e(t)=e(0)e^{-\lambda t}.
$$

Because \(\lambda>0\), the tracking error converges exponentially to zero
after the trajectory reaches the sliding manifold.

## 3. Reaching law and control input

To reduce chattering, the discontinuous sign function is replaced by a
unit saturation function:

$$
\operatorname{sat}(q)=
\begin{cases}
-1, & q<-1,\\
q, & |q|\leq1,\\
1, & q>1.
\end{cases}
$$

The desired reaching law is

$$
\dot s=-\eta\operatorname{sat}\left(\frac{s}{\phi}\right),
$$

where the current design uses

$$
\eta=2\ \mathrm{m/s^2}, \qquad
\phi=10^{-4}\ \mathrm{m/s}.
$$

For a constant reference,

$$
\dot s=\ddot x+\lambda v.
$$

Substitution of the nonlinear plant gives

$$
\dot s=
g-\frac{k}{m}\frac{i^2}{x^2}+\lambda v.
$$

Equating this expression to the desired reaching law and solving for the
nonnegative physical current gives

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

The applied current is

$$
i=\operatorname{sat}(i_{\mathrm{cmd}},0,1).
$$

The exact reaching law is obtained only while:

1. the square-root argument is nonnegative;
2. the current command remains inside the physical limits;
3. the gap remains positive.

## 4. Nominal Lyapunov proof

Choose

$$
V=\frac{1}{2}s^2.
$$

This function is positive definite with respect to \(s\). Its derivative is

$$
\dot V=s\dot s
=-\eta s\operatorname{sat}\left(\frac{s}{\phi}\right).
$$

### 4.1 Outside the boundary layer

For \(|s|\geq\phi\),

$$
\operatorname{sat}\left(\frac{s}{\phi}\right)
=\operatorname{sign}(s),
$$

so

$$
\dot V=-\eta|s|<0
$$

for every \(s\neq0\). Therefore the trajectory moves toward the boundary
layer.

### 4.2 Inside the boundary layer

For \(|s|<\phi\),

$$
\operatorname{sat}\left(\frac{s}{\phi}\right)=\frac{s}{\phi},
$$

and

$$
\dot V=-\frac{\eta}{\phi}s^2\leq0.
$$

Thus the nominal closed loop is stable with respect to the sliding variable.
Inside the boundary layer,

$$
\dot s=-\frac{\eta}{\phi}s,
$$

so the nominal sliding variable converges exponentially to zero.

## 5. Reaching-time bound

Outside the boundary layer,

$$
\frac{d|s|}{dt}=-\eta.
$$

The time required to enter \(|s|\leq\phi\) is bounded by

$$
T_r\leq\frac{|s(0)|-\phi}{\eta}.
$$

For the nominal test,

$$
x(0)=9\ \mathrm{mm},\qquad
x_{\mathrm{ref}}=8\ \mathrm{mm},\qquad
v(0)=0.
$$

Therefore,

$$
s(0)=50(0.009-0.008)=0.05\ \mathrm{m/s},
$$

and

$$
T_r\leq
\frac{0.05-0.0001}{2}
=0.02495\ \mathrm{s}.
$$

The previously measured Simulink reaching time was approximately
\(0.0249507\ \mathrm{s}\), which agrees with the analytical bound.

## 6. Parametric uncertainty model

Let the controller use nominal parameters \(m_n,k_n,g_n\), while the actual
plant contains \(m_a,k_a,g_a\). Define

$$
\rho=
\frac{k_a/m_a}{k_n/m_n}
=\frac{k_a m_n}{m_a k_n}.
$$

After applying the nominal current command to the uncertain plant,

$$
\dot s=d-\rho\eta
\operatorname{sat}\left(\frac{s}{\phi}\right),
$$

where

$$
d=
g_a-\rho g_n+(1-\rho)\lambda v.
$$

Assume that, over the declared operating envelope,

$$
\rho\geq\rho_{\min}>0,
\qquad
|d|\leq d_{\max}.
$$

Outside the boundary layer,

$$
\dot V
\leq
-|s|\left(\rho_{\min}\eta-d_{\max}\right).
$$

A sufficient robust-reaching condition is therefore

$$
\rho_{\min}\eta>d_{\max}.
$$

Define the robustness margin

$$
\mu=\rho_{\min}\eta-d_{\max}.
$$

The declared uncertainty envelope is certified only when \(\mu>0\).

Inside the boundary layer, a conservative ultimate bound is

$$
|s|
\leq
\frac{\phi d_{\max}}{\rho_{\min}\eta}.
$$

Because \(\dot e+\lambda e=s\), the corresponding conservative asymptotic
position-error bound is

$$
|e|
\leq
\frac{\phi d_{\max}}
{\lambda\rho_{\min}\eta}.
$$

## 7. Preliminary engineering envelope

The verification script initially uses the following provisional values:

| Quantity | Preliminary value |
| --- | ---: |
| Mass uncertainty | \(\pm20\%\) |
| Magnetic constant uncertainty | \(\pm20\%\) |
| Gravity uncertainty | \(0\%\) |
| Position envelope | \(6\) to \(10\ \mathrm{mm}\) |
| Velocity envelope | \(\pm0.05\ \mathrm{m/s}\) |
| Required strict reaching margin | \(0.2\ \mathrm{m/s^2}\) |

These values must be confirmed before the final robustness claim is made.

For this conservative envelope, the expected corner calculation gives
approximately

$$
\rho_{\min}=0.6667,\qquad
\rho_{\max}=1.5,\qquad
d_{\max}=6.155\ \mathrm{m/s^2}.
$$

With the current \(\eta=2\),

$$
\mu
=0.6667(2)-6.155
\approx-4.822\ \mathrm{m/s^2}.
$$

Therefore, the current gain is sufficient for the validated nominal case,
but it does not provide a formal certificate for the preliminary
\(\pm20\%\) uncertainty envelope.

A conservative gain satisfying a strict margin
\(\alpha=0.2\ \mathrm{m/s^2}\) would be

$$
\eta_{\mathrm{required}}
=\frac{d_{\max}+\alpha}{\rho_{\min}}
\approx9.53\ \mathrm{m/s^2}.
$$

However, square-root feasibility over the declared velocity envelope
requires

$$
\eta\leq g_n-\lambda v_{\max}
=9.81-50(0.05)
=7.31\ \mathrm{m/s^2}.
$$

Consequently, simply increasing \(\eta\) cannot certify the complete
preliminary envelope while preserving the current symmetric reaching law.
This is an important design result, not a simulation failure.

The next engineering decision must be one of the following:

1. justify a narrower uncertainty/state envelope;
2. redesign the robust reaching law while respecting the one-sided magnetic
   actuator;
3. proceed to the Adaptive Fuzzy-SMC design so the uncertain term is
   estimated online.

## 8. Reproducibility

Run the nominal SMC design first:

```matlab
design_smc
```

Then place `verify_smc_stability.m` beside `smc_final.mat` and run:

```matlab
report = verify_smc_stability();
```

The script creates:

```text
smc_stability_report.mat
smc_stability_summary.csv
smc_stability_verification.png
```

The MATLAB output must distinguish:

- nominal Lyapunov verification;
- robust certification for the declared envelope;
- feasibility of the gain required by the uncertainty bound.

Nominal success must not be reported as a robust-stability guarantee.