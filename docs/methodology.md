# Single Inverted Pendulum on a Cart — Physical & Mathematical Background

## 1. System Overview

A single inverted pendulum on a cart consists of a cart of mass $M$ moving horizontally along a frictionless track, with a uniform rod of mass $m$ and full length $2L$ hinged at the top. A horizontal control force $F$ is applied to the cart to keep the pole balanced upright ($\theta = 0$).

### Parameters

|     Symbol      | Description                                                                                          |            Unit            |
| :-------------: | :--------------------------------------------------------------------------------------------------- | :------------------------: |
|       $M$       | Mass of the cart                                                                                     |        $\text{kg}$         |
|       $m$       | Mass of the pole (uniform rod)                                                                       |        $\text{kg}$         |
|       $L$       | **Half-length** of the pole (pivot to center of mass)                                                |         $\text{m}$         |
|       $g$       | Gravitational acceleration ($9.81$)                                                                  |       $\text{m/s}^2$       |
|       $F$       | Horizontal force applied to the cart                                                                 |         $\text{N}$         |
| $I_{\text{cm}}$ | Moment of inertia of a uniform rod about its center of mass: $\frac{1}{12}m(2L)^2 = \frac{1}{3}mL^2$ | $\text{kg}\cdot\text{m}^2$ |

> **Why half-length $L$?** Because the center of mass of a uniform rod sits halfway up the pole. Using $L = \ell / 2$ avoids carrying $\frac{\ell}{2}$ through every equation. When rendering the pole visually, draw its full length as $2L$.

---

## 2. State Vector

At any time $t$, the system is fully described by 4 state variables:
$$\mathbf{s} = \begin{bmatrix} x \\ \dot{x} \\ \theta \\ \dot{\theta} \end{bmatrix}$$

- $x$: cart horizontal position ($\text{m}$)
- $\dot{x}$: cart horizontal velocity ($\text{m/s}$)
- $\theta$: pole angle from straight up ($\text{rad}$, where $\theta = 0$ is upright)
- $\dot{\theta}$: pole angular velocity ($\text{rad/s}$)

---

## 3. Derivation via Lagrangian Mechanics

### 3.1 Pole Center-of-Mass Kinematics

Position of the pole's center of mass:
$$x_p = x + L\sin\theta, \qquad y_p = L\cos\theta$$

Velocity (differentiating with respect to time):
$$\dot{x}_p = \dot{x} + L\dot{\theta}\cos\theta, \qquad \dot{y}_p = -L\dot{\theta}\sin\theta$$

### 3.2 Kinetic & Potential Energy

**Kinetic energy ($T$)** is the sum of the cart's translation, the pole's center-of-mass translation, and the pole's rotation about its center of mass:
$$T = \frac{1}{2}M\dot{x}^2 + \frac{1}{2}m(\dot{x}_p^2 + \dot{y}_p^2) + \frac{1}{2}I_{\text{cm}}\dot{\theta}^2$$

Expanding $\dot{x}_p^2 + \dot{y}_p^2$ and using $\sin^2\theta + \cos^2\theta = 1$ simplifies this to:
$$T = \frac{1}{2}(M + m)\dot{x}^2 + mL\dot{x}\dot{\theta}\cos\theta + \frac{2}{3}mL^2\dot{\theta}^2$$

**Potential energy ($V$)** (with $y = 0$ at the pivot):
$$V = mgL\cos\theta$$

**Lagrangian:**
$$\mathcal{L} = T - V = \frac{1}{2}(M + m)\dot{x}^2 + mL\dot{x}\dot{\theta}\cos\theta + \frac{2}{3}mL^2\dot{\theta}^2 - mgL\cos\theta$$

### 3.3 Euler–Lagrange Equations

For each generalized coordinate $q \in \{x, \theta\}$:
$$\frac{d}{dt}\left(\frac{\partial \mathcal{L}}{\partial \dot{q}}\right) - \frac{\partial \mathcal{L}}{\partial q} = Q_q$$

where $Q_x = F$ (external force on the cart) and $Q_\theta = 0$ (no torque motor at the pivot).

1. **Cart ($q = x$):**
   $$(M + m)\ddot{x} + mL\ddot{\theta}\cos\theta - mL\dot{\theta}^2\sin\theta = F$$

2. **Pole ($q = \theta$):**
   $$\frac{4}{3}mL^2\ddot{\theta} + mL\ddot{x}\cos\theta - mgL\sin\theta = 0$$
   Dividing through by $mL$:
   $$\frac{4}{3}L\ddot{\theta} + \ddot{x}\cos\theta = g\sin\theta$$

---

## 4. Decoupled Equations of Motion (For Code)

Because both equations contain $\ddot{x}$ and $\ddot{\theta}$, isolate $\ddot{x}$ from the cart equation and substitute it into the pole equation. Let $s = \sin\theta$ and $c = \cos\theta$:

1. **Compute pole angular acceleration ($\ddot{\theta}$) first:**
   $$\ddot{\theta} = \frac{g s + c\left(\dfrac{-F - mL\dot{\theta}^2 s}{M + m}\right)}{L\left(\dfrac{4}{3} - \dfrac{m c^2}{M + m}\right)}$$

2. **Plug $\ddot{\theta}$ into cart linear acceleration ($\ddot{x}$):**
   $$\ddot{x} = \frac{F + mL\left(\dot{\theta}^2 s - \ddot{\theta} c\right)}{M + m}$$

_(If modeling a point mass at the tip instead of a uniform rod, $I_{\text{cm}} = 0$ and $\frac{4}{3}$ becomes $1$.)\_

---

## 5. Numerical Integration

With a fixed timestep $\Delta t$ (e.g. `0.01` s), the state derivative function is:
$$f(\mathbf{s}, F) = \begin{bmatrix} \dot{x} \\ \ddot{x} \\ \dot{\theta} \\ \ddot{\theta} \end{bmatrix}$$

- **Euler method (simple):**
  $$\mathbf{s}_{k+1} = \mathbf{s}_k + \Delta t \cdot f(\mathbf{s}_k, F_k)$$

- **RK4 method (recommended for stability):**
  $$
  \begin{aligned}
  k_1 &= f(\mathbf{s}_k, F_k) \\
  k_2 &= f\!\left(\mathbf{s}_k + \tfrac{\Delta t}{2}k_1,\; F_k\right) \\
  k_3 &= f\!\left(\mathbf{s}_k + \tfrac{\Delta t}{2}k_2,\; F_k\right) \\
  k_4 &= f(\mathbf{s}_k + \Delta t\, k_3,\; F_k) \\
  \mathbf{s}_{k+1} &= \mathbf{s}_k + \frac{\Delta t}{6}(k_1 + 2k_2 + 2k_3 + k_4)
  \end{aligned}
  $$

---

## 6. Piddy PID Controller

The simulator uses the published `piddy` package directly. Each update returns a `PIDResult` named tuple with `output`, `p`, `i`, and `d` values. Piddy 0.3.0 packages its C99 backend in Windows x64 and Linux x64 wheels; its pure-Python implementation is used on macOS and other unsupported platforms.
Given setpoint $r_k$ and measured angle $y_k$, Piddy defines:
$$e_k = r_k - y_k$$

The parallel-form controller is:
$$u_k = \underbrace{K_p e_k}_{P} + \underbrace{K_i I_k}_{I} + \underbrace{K_d d_k}_{D}$$
where the candidate integral is $I_k = I_{k-1} + e_k\Delta t$.

### Derivative Modes and Filtering

Piddy defaults to derivative-on-measurement to avoid derivative kick when the
setpoint changes:
$$d_k = -\frac{y_k-y_{k-1}}{\Delta t}$$

The optional derivative-on-error mode instead uses
$$d_k = \frac{e_k-e_{k-1}}{\Delta t}$$

When $\tau > 0$, both modes use a first-order low-pass filter:

$$
\alpha = \frac{\Delta t}{\tau+\Delta t}, \qquad
d_k^{filtered} = d_{k-1}^{filtered} + \alpha(d_k-d_{k-1}^{filtered})
$$

### Practical Implementation Safeguards

- **Conditional integration anti-windup:** Piddy rejects a candidate integral
  update only when the unclamped output is already saturated and $K_i e_k$
  would drive it farther into that same limit.
- **Configurable output saturation:** Clamp $u_k$ to $[u_{min},u_{max}]$;
  the simulator configures this as a symmetric $[-50,50]$ N force range.
- **Invalid-input safety:** A non-positive or non-finite timestep, setpoint, or
  measurement returns the previous output without changing controller state.
- **Cart drift:** A single PID loop on $\theta$ balances the pole but allows
  $x$ to drift. The simulator's gentle outer position bias remains separate
  from Piddy's inner loop.

---

## 7. Energy-Based Swing-Up Control (Hybrid Mode)

A single linear PID controller cannot swing a uniform rod up from hanging straight down ($\theta = \pi$) because it lacks the energy-pumping behavior needed to cross the horizontal plane. In **Swing-Up + Balance** mode (default), a two-stage controller handles the full maneuver:

### 7.1 Angle Wrapping

Before evaluating control error or switching thresholds, wrap $\theta$ into $[-\pi, \pi]$:
$$\theta_{\text{wrap}} = \operatorname{atan2}(\sin\theta, \cos\theta)$$
This ensures full rotations do not appear as multiples of $2\pi$ of error to the PID loop.

### 7.2 Stage 1 — Energy-Based Swing-Up

With pivot moment of inertia for a uniform rod $I_{\text{pivot}} = I_{\text{cm}} + mL^2 = \frac{4}{3}mL^2$, the pole's mechanical energy about the pivot is:
$$E = \frac{1}{2}\left(\frac{4}{3}mL^2\right)\dot{\theta}^2 + mgL\cos\theta$$

The target energy at upright equilibrium ($\theta = 0, \dot{\theta} = 0$) is:
$$E_{\text{target}} = mgL$$

The energy-pumping control law applies horizontal force in the direction that injects energy when $E < E_{\text{target}}$ (and removes excess energy when $E > E_{\text{target}}$):
$$F_k = \operatorname{clamp}\!\left(k_e\,(E - E_{\text{target}})\,\operatorname{sign}(\dot{\theta}\cos\theta),\; -F_{\max},\; F_{\max}\right)$$
where $k_e > 0$ is the swing-up energy gain. When $\dot{\theta}\cos\theta = 0$ (dead stop at the bottom), a small kick may be applied or initial $\dot{\theta}_0 \neq 0$ breaks symmetry.

### 7.3 Stage 2 — Catch & Balance Handoff

When the pole enters the catch window:
$$\vert{}\theta_{\text{wrap}}\vert{} < \theta_{\text{catch}} \qquad (\text{e.g., } 25^\circ \approx 0.436\text{ rad})$$
the controller switches to `balance` mode, **resets the PID integrator and derivative history once**, and hands control directly to the discrete PID controller (C99 via `ctypes` or pure-Python fallback). If the pole falls outside the window again, control reverts to `swing_up`.
