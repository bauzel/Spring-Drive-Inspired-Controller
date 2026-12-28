# Speed Control of a Spring Drive-Inspired Electromagnetic Regulator

## Overview

This project models, analyzes, and controls a contactless electromagnetic speed regulator inspired by the **Seiko Spring Drive** watch mechanism. A constant driving torque rotates a rotor while an electromagnetic brake coil modulates braking torque to keep the angular velocity locked to a quartz reference.

The electromechanical model is linearized around a constant nominal speed $\omega_0$ and nominal brake coil voltage $v_{c,0} = 15\text{ V}$ with physical actuator bounds $v_c \in [0, 30]\text{ V}$, yielding a symmetric control input $u(t) = -\Delta v_c(t) \in [-15, +15]\text{ V}$.

### Design Requirements
- **Maximum Overshoot:** $\le 30\%$
- **Damping Ratio ($\zeta$):** $0.6 \le \zeta \le 0.8$
- **Steady-State Error ($e_{ss}$):** $\le 5\%$

---

## System Model

Electromechanical parameters are adapted from Franklin, Powell, and Emami-Naeini [1]:

| Parameter / Signal | Symbol | Value | Unit / Notes |
| :--- | :---: | :---: | :--- |
| Rotor Inertia / Viscous Friction | $J$ / $b$ | $0.01$ / $0.10$ | $\text{kg}\cdot\text{m}^2$ / $\text{N}\cdot\text{m}\cdot\text{s/rad}$ |
| Torque / Back-EMF Constant | $K_t$ / $K_e$ | $0.01$ / $0.01$ | $\text{N}\cdot\text{m/A}$ / $\text{V}\cdot\text{s/rad}$ |
| Brake Coil Resistance / Inductance | $R$ / $L$ | $1.00$ / $0.50$ | $\Omega$ / $\text{H}$ |
| Nominal Brake Voltage / Bounds | $v_{c,0}$ / $u_{\lim}$ | $15.0$ / $\pm 15.0$ | $\text{V}$ ($v_c \in [0, 30]\text{ V}$) |
| States / Output | $x_1, x_2$ / $y$ | $\Delta\omega, \Delta i$ / $\Delta\omega$ | $\text{rad/s}, \text{A}$ / $\text{rad/s}$ |
| Control Input / Disturbance | $u$ / $d$ | $-\Delta v_c$ / $\Delta T_d$ | $\text{V}$ / $\text{N}\cdot\text{m}$ |

### Governing Equations & Transfer Functions

$$J\dot{x}_1 + b x_1 = -K_t x_2 + d(t), \qquad L\dot{x}_2 + R x_2 = K_e x_1 - u(t)$$

$$A = \begin{bmatrix} -10 & -1 \\ 0.02 & -2 \end{bmatrix}, \quad B = \begin{bmatrix} 0 \\ -2 \end{bmatrix}, \quad B_d = \begin{bmatrix} 100 \\ 0 \end{bmatrix}, \quad C = \begin{bmatrix} 1 & 0 \end{bmatrix}, \quad D = 0$$

$$G_p(s) = \frac{\Delta\Omega(s)}{U(s)} = \frac{2}{s^2 + 12s + 20.02}, \qquad G_d(s) = \frac{\Delta\Omega(s)}{D(s)} = \frac{100(s + 2)}{s^2 + 12s + 20.02}$$

- **Open-loop poles:** $\lambda_1 = -2.0025$, $\lambda_2 = -9.9975$ (stable, overdamped, Type-0)
- **Open-loop DC gain:** $G_p(0) = 0.0999\text{ (rad/s)/V}$ ($10.01\text{ V}$ required per $1\text{ rad/s}$ steady-state step)

---

## Controller Design & Summary of Results

A **Proportional-Integral (PI)** controller $C(s) = K_p + K_i/s = K_p(s + z_c)/s$ makes the closed-loop system Type-1, eliminating steady-state error for both step references and constant external torque disturbances.

Placing the PI zero at $z_c = 2.0$ safely cancels the slower stable plant pole at $-2.0025$ (without degrading disturbance rejection since $G_d(s)$ shares a zero at $s = -2$). Selecting $\zeta = 0.707$ on the root locus yields **$K_p = 25.0$**, **$K_i = 50.0$**, closed-loop dominant poles at $s_{1,2} = -5.00 \pm 5.00j$, and a phase margin of $65.6^\circ$.

### Performance Comparison

| Metric | Target | Root Locus PI (Linear) | Root Locus PI (Sat. $\pm 15\text{ V}$) | MATLAB PID Tuner PI |
| :--- | :---: | :---: | :---: | :---: |
| Gains ($K_p, K_i$) | — | $25.00, 50.00$ | $25.00, 50.00$ | $16.58, 49.18$ |
| Damping Ratio ($\zeta$) / PM | $0.6\text{--}0.8$ / — | $0.707$ / $65.6^\circ$ | N/A (nonlinear) | $0.758$ / $60.0^\circ$ |
| Rise / Settling Time (2%) | — | $0.304\text{ s}$ / $0.842\text{ s}$ | $0.471\text{ s}$ / $1.999\text{ s}$ | $0.368\text{ s}$ / $1.416\text{ s}$ |
| Max. Overshoot (%OS) | $\le 30\%$ | $4.30\%$ | $16.03\%$ | $10.39\%$ |
| Steady-State Error ($e_{ss}$) | $\le 5\%$ | $0.00\%$ | $0.00\%$ | $0.00\%$ |
| Peak Control Effort ($u_{\max}$) | — | $26.14\text{ V}$ | $15.00\text{ V}$ | $19.38\text{ V}$ |

### Additional Verification Tests
- **External Magnetic Torque Disturbance ($d = +0.05\text{ N}\cdot\text{m}$ at $t = 0.5\text{ s}$):** Peak rotor speed deviation is $0.3224\text{ rad/s}$; the brake coil voltage increases to a peak of $\Delta v_c \approx 10.2\text{ V}$ (without saturating) and settles at $\Delta v_c = +5.00\text{ V}$ ($20\text{ V}$ total), returning speed error to $0.000\text{ rad/s}$ in $\sim 1\text{ s}$.
- **Forward Euler vs. `ode45` Verification:** Stability analysis of $\lambda_{1,2} = -5 \pm 5j$ gives the stability boundary $h_{\max} = 0.2\text{ s}$. Maximum error relative to `ode45` (`RelTol = 1e-8`) drops from $0.1134\text{ rad/s}$ at $h = 0.050\text{ s}$ to $0.0092\text{ rad/s}$ at $h = 0.005\text{ s}$ ($\sim 12\times$ reduction), confirming $O(h)$ accuracy.

---

## Requirements & Usage

### Prerequisites
- **MATLAB** (R2019b or newer recommended for `yline`/`xline` and HG2 graphics)
- **Control System Toolbox** (`ss`, `tf`, `pid`, `feedback`, `rlocus`, `sgrid`, `damp`, `margin`, `stepinfo`, `pidtune`)

---

## Future Improvements
- **Anti-Windup Compensation:** Add integrator clamping or back-calculation to suppress the saturation-induced overshoot increase ($4.30\% \to 16.03\%$).
- **Outer Phase Loop (PLL):** Add an outer angular-position/phase feedback loop to eliminate small accumulated phase drift following transient disturbances.

---
