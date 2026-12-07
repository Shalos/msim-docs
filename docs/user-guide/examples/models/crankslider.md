# Crank-Slider

Planar kinematic slider-crank mechanism driven at constant crank angular velocity from top dead center, demonstrating closed-loop Newton–Raphson position solving, kinematic velocity/acceleration propagation, and inverse-dynamics driver effort recovery.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/models/crankslider.msim` |
| **Category** | Mechanism Models (`models`) |
| **Mode / Up-Axis** | Planar 2D / Y-up (motion in XY plane, rotation about Z) |
| **Analysis Type** | Kinematic (`kinematic`) |
| **Bodies / Joints / Drivers** | 4 bodies (1 ground + 3 moving), 4 joints, 1 motion driver |
| **Verified Constraints / DOF** | 12 coordinates, 12 constraint equations, **0 DOF** |
| **Duration / Step Size** | $t_{\text{end}} = 10.0\text{ s}$, $\Delta t = 0.01\text{ s}$ (1,000 steps) |
| **Gravity** | $[0, 0, 0]\text{ m/s}^2$ |
| **Solver & Stabilization** | Baumgarte enabled ($\alpha = 10$, $\beta = 10$), `kinematic_tolerance = 1e-4` |
| **Units** | MKS ($\text{m}$, $\text{s}$, $\text{N}$; angle display: degrees) |
| **Tags** | `planar`, `kinematic`, `revolute`, `prismatic`, `driver` |

---

## 1. Physical Overview & Learning Objectives

The **slider-crank** is one of the foundational mechanisms in mechanical engineering, converting continuous rotary input at a crank into reciprocating linear translation of a piston/slider (as in internal combustion engines, reciprocating compressors, and stamping presses).

This model runs in **kinematic analysis** mode ($\text{DOF} = 0$): a single motion driver prescribes the crank angle $\phi_1(t) = 5t$, and `msim-core` solves the nonlinear closed-loop constraint equations at every time step to determine the exact positions, velocities, accelerations, and **inverse-dynamics reaction forces and driving torque** required to sustain that constant crank speed against the inertial loads of the connecting rod and slider.

**What you will learn:**

- How a single closed kinematic loop (`ground → link1 → link2 → link3 → ground`) is formulated with 3 revolute joints and 1 prismatic joint.
- Why kinematic analysis requires $\text{DOF} = 0$ ($n_{\text{coord}} = n_{\text{constr}}$) and how a motion driver removes the last remaining degree of freedom.
- How higher-harmonic slider acceleration produces a fluctuating driver torque (`drv1.driver_effort.value`) even at constant crank speed and zero gravity.

> **Theory cross-reference:** See [Lecture 2: Planar Kinematic Constraints](../../../technical/msim-core/02-planar-constraints.md) for the revolute and prismatic constraint Jacobians, and [Lecture 4: Kinematic Analysis & Inverse Dynamics](../../../technical/msim-core/04-kinematic-analysis.md) for the Newton–Raphson position, linear velocity/acceleration, and Lagrange-multiplier inverse-dynamics pipeline.

---

## 2. Model Anatomy (Bodies, Attachment Points & Joints)

### Mechanism Topology

```mermaid
flowchart LR
    G["ground (fixed)"]
    L1["link1 (crank, L1 = 1.0 m)"]
    L2["link2 (connecting rod, L2 = 4.0 m)"]
    L3["link3 (slider)"]
    D["drv1: phi = 5*t"]

    G -- "jnt1 (Revolute, 2 eq)" --> L1
    L1 -- "jnt2 (Revolute, 2 eq)" --> L2
    L2 -- "jnt3 (Revolute, 2 eq)" --> L3
    G -- "jnt4 (Prismatic, 2 eq)" --> L3
    D -. "1 driver eq" .-> L1
```

### Bodies

All four bodies use custom `.glb` meshes under `meshes/crankslider/`. Gravity is disabled on all moving links.

| Body | Ground | Mass $m$ (kg) | Planar Inertia $I_{zz}$ (kg·m²) | Initial Position $[x, y, z]$ (m) | Initial Angle $\phi$ | Initial Velocity $\mathbf{v}$ / $\omega$ | Gravity | Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | 1.0 | 1.0 | $[0, 0, 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0}$ / $0$ | Yes | `meshes/crankslider/ground.glb` |
| `link1` | No | 1.0 | 0.001 | $[0, 0.5, 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0}$ / $0$ | No | `meshes/crankslider/link1.glb` |
| `link2` | No | 1.0 | 0.001 | $[1.9365, 0.5, 0]$ | $-0.2527\text{ rad}$ ($-14.48^\circ$) | $\mathbf{0}$ / $0$ | No | `meshes/crankslider/link2.glb` |
| `link3` | No | 1.0 | 0.001 | $[3.873, 0, 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0}$ / $0$ | No | `meshes/crankslider/link3.glb` |

> **Geometry check:** On `link1`, `jnt1` sits at local $[0, -0.5]$ and `jnt2` at $[0, +0.5]$, giving an effective crank length $L_1 = 1.0\text{ m}$ pointing vertically upward along $+y$ at $t = 0$. On `link2`, `jnt2` sits at $[-2, 0]$ and `jnt3` at $[+2, 0]$, giving a connecting rod length $L_2 = 4.0\text{ m}$. At $t = 0$, the horizontal slider offset is $\sqrt{L_2^2 - L_1^2} = \sqrt{16 - 1} = \sqrt{15} \approx 3.8730\text{ m}$, placing the rod midpoint at $(1.9365, 0.5)$ at angle $\phi_2 = -\arcsin(1/4) \approx -0.2527\text{ rad}$.

### Attachment Points

None (`0` attachment points, `0` POIs).

### Joints

| Joint | Type | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{q}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | $\mathbf{q}_j$ (local $j$) | Constraints Removed |
|---|---|---|---|---|---|---|---|---|
| `jnt1` | `revolute` | `ground` | `link1` | $[0, 0, 0]$ | $[0, 0, 0]$ | $[0, -0.5, 0]$ | $[0, 0, 0]$ | 2 |
| `jnt2` | `revolute` | `link1` | `link2` | $[0, 0.5, 0]$ | $[0, 0, 0]$ | $[-2, 0, 0]$ | $[0, 0, 0]$ | 2 |
| `jnt3` | `revolute` | `link2` | `link3` | $[2, 0, 0]$ | $[0, 0, 0]$ | $[0, 0, 0]$ | $[0, 0, 0]$ | 2 |
| `jnt4` | `prismatic` | `ground` | `link3` | $[2.873, 0, 0]$ | $[3.873, 0, 0]$ | $[0, 0, 0]$ | $[0, 0, 0]$ | 2 |

### Grübler–Kutzbach DOF Accounting (`sim.validate`)

In planar 2D, every body (including ground) has 3 generalized coordinates $\mathbf{q}_k = [x_k, y_k, \phi_k]^T$:

$$
\begin{aligned}
n_{\text{coord}} &= 4 \times 3 = 12, \\
n_{\text{constr}} &= \underbrace{3}_{\text{ground}} + \underbrace{3 \times 2}_{\text{3 revolutes}} + \underbrace{2}_{\text{1 prismatic}} + \underbrace{1}_{\text{drv1}} = 12, \\
\text{DOF} &= n_{\text{coord}} - n_{\text{constr}} = 12 - 12 = 0.
\end{aligned}
$$

The mechanism is kinematically determinate ($\text{DOF} = 0$), with `initial_constraint_error = 0` and `initial_velocity_error = 8.8818e-16`.

---

## 3. Forces, Drivers, Parameters & Control/Analysis Elements

- **Motion Drivers (1):**

  | Name | Target Body | Coordinate | Expression |
  |---|---|---|---|
  | `drv1` | `link1` | `phi` | `5*t` |

- **Force Elements / Spring-Dampers / Colliders:** None (`0`).
- **User Parameters / Bindings / Signal Blocks / Plots / States:** None (`0`).

---

## 4. Governing Equations & Mechanics

Let the crank angle measured counterclockwise from the initial vertical pose be $\phi_1(t) = \omega t$ with $\omega = 5\text{ rad/s}$. Because the crank pin starts at $(0, L_1) = (0, 1)$, its global coordinates at time $t$ are:

$$
x_A(t) = -L_1 \sin(\omega t), \qquad y_A(t) = L_1 \cos(\omega t).
$$

Closing the loop through the connecting rod of length $L_2 = 4\text{ m}$ to the slider on the $x$-axis ($y_3 = 0$) gives the exact analytical kinematics:

$$
\sin\phi_2(t) = -\frac{L_1}{L_2}\cos(\omega t) = -\frac{1}{4}\cos(5t),
$$

$$
x_3(t) = -L_1\sin(\omega t) + \sqrt{L_2^2 - L_1^2 \cos^2(\omega t)} = -\sin(5t) + \sqrt{16 - \cos^2(5t)}.
$$

From this closed-form expression, several exact benchmarks follow immediately:

1. **Slider stroke bounds:** $x_3 \in [L_2 - L_1,\; L_2 + L_1] = [3.0,\; 5.0]\text{ m}$ (total stroke $2L_1 = 2.0\text{ m}$).
2. **Connecting rod angular bounds:** $|\phi_2|_{\max} = \arcsin(1/4) \approx 0.25268\text{ rad}$ ($14.48^\circ$) and $|\dot{\phi}_2|_{\max} = \frac{L_1}{L_2}\omega = \frac{1}{4}(5) = 1.25\text{ rad/s}$.
3. **Crank COM velocity at $t = 0$:** $\dot{x}_1(0) = -0.5\omega = -2.5\text{ m/s}$, $\dot{y}_1(0) = 0$.
4. **Non-harmonic slider speed:** Differentiating $x_3(t)$ yields:
   $$
   \dot{x}_3(t) = -\omega L_1 \cos(\omega t) + \frac{\omega L_1^2 \sin(\omega t)\cos(\omega t)}{\sqrt{L_2^2 - L_1^2 \cos^2(\omega t)}},
   $$
   whose second-harmonic term raises the peak slider speed slightly above the crank-pin speed ($5.0\text{ m/s}$) to $\approx 5.155\text{ m/s}$.

Internally, `msim-core` does **not** use the hand-derived closed form—it solves the general $12 \times 12$ kinematic system at each step $t_k$:

$$
\mathbf{\Phi}(\mathbf{q}_k, t_k) = \mathbf{0}, \qquad \mathbf{\Phi}_{\mathbf{q}}\dot{\mathbf{q}}_k = -\mathbf{\Phi}_t, \qquad \mathbf{\Phi}_{\mathbf{q}}\ddot{\mathbf{q}}_k = \boldsymbol{\gamma}(\mathbf{q}_k, \dot{\mathbf{q}}_k, t_k),
$$

and then solves the **inverse-dynamics** linear system for all 12 Lagrange multipliers (joint reactions and driver effort torque):

$$
\mathbf{\Phi}_{\mathbf{q}}^T \boldsymbol{\lambda}_k = \mathbf{Q}_A - \mathbf{M}\ddot{\mathbf{q}}_k.
$$

Because $\mathbf{Q}_A = \mathbf{0}$ (zero gravity, no applied forces), the driver torque $\tau_{\text{drv}} = -\lambda_{\text{drv}}$ supplies exactly the instantaneous inertial power $\frac{dT}{dt}$ needed to accelerate and decelerate `link2` and `link3` throughout each revolution.

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the model:** Choose **File → Open example... → Mechanism Models → Crank-Slider**, or run:
   ```bash
   msim-editor --open assets/examples/models/crankslider.msim
   ```
2. **Inspect structure:** In the **Scene** hierarchy, select `drv1` to view its expression `5*t` on `link1.phi`. Toggle the **Viewport** mechanism overlays (`View → Joints`) to see the three revolute pins and the horizontal prismatic slide axis on `link3`.
3. **Validate & Run:** Click **Validate** (confirming `DOF = 0`, 12 coordinates, 12 constraint equations), then press **F5** to execute all 1,000 steps over $10\text{ s}$ ($\approx 7.96$ full crank revolutions).
4. **Plot kinematic & inverse-dynamics curves:** Open **Plots** and add:
   - `link3.position.x` and `link3.velocity.x` to see the asymmetric reciprocating stroke and non-sinusoidal peak speed ($\pm 5.155\text{ m/s}$).
   - `drv1.driver_effort.value` to inspect the inertial torque required to maintain $\dot{\phi}_1 = 5\text{ rad/s}$.
5. **Inspect matrices:** Pause at any frame and open **Matrices** to inspect the $12 \times 12$ square Jacobian $\mathbf{\Phi}_{\mathbf{q}}$ and its condition number throughout the cycle.

---

## 6. Verified Simulation Results

Headless verification (`msim-editor --headless`) completed **1,000 / 1,000 steps** ($10.0\text{ s}$, 1,001 samples, 135 recorded signals, 0 invalid samples) with final-step constraint residuals of $\max|\mathbf{\Phi}| = 9.2664 \times 10^{-12}$ and $\max|\dot{\mathbf{\Phi}}| = 6.3838 \times 10^{-16}$.

### Energy Summary (`analysis.energy`)

| Quantity | Start ($t = 0\text{ s}$) | End ($t = 10\text{ s}$) | Notes |
|---|---|---|---|
| Kinetic Energy (KE) | $28.1298\text{ J}$ | $29.0524\text{ J}$ | Oscillates with slider/rod inertia ($\Delta \text{KE} = +0.9226\text{ J}$) |
| Potential / Elastic Energy | $0\text{ J}$ | $0\text{ J}$ | Zero gravity, no springs |
| External Work (Driver) | $0\text{ J}$ | $0.9202\text{ J}$ | Matches $\Delta \text{KE}$ (`balance_drift = 0.0221 J` from trapezoidal work quadrature at $\Delta t = 0.01\text{ s}$) |

### Key Verified Signals (`analysis.signal`)

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `link1.position.x` | m | 0.0000 | 0.1312 | $-0.5000$ | 0.5000 | $-0.0003$ | 0.3543 |
| `link1.position.y` | m | 0.5000 | 0.4825 | $-0.5000$ | 0.5000 | $-0.0021$ | 0.3528 |
| `link1.position.phi` | rad | 0.0000 | 50.0000 | 0.0000 | 50.0000 | 25.0000 | 28.8747 |
| `link1.velocity.phi` | rad/s | 5.0000 | 5.0000 | 5.0000 | 5.0000 | 5.0000 | 5.0000 |
| `link2.position.phi` | rad | $-0.2527$ | $-0.2437$ | $-0.2527$ | 0.2527 | 0.0011 | 0.1778 |
| `link2.velocity.phi` | rad/s | 0.0010 | $-0.3369$ | $-1.2500$ | 1.2500 | 0.0007 | 0.8928 |
| `link3.position.x` | m | 3.8730 | 4.1442 | 3.0000 | 5.0000 | 3.9364 | 4.0000 |
| `link3.velocity.x` | m/s | $-4.9990$ | $-5.1500$ | $-5.1534$ | 5.1553 | 0.0220 | 3.5558 |
| `drv1.driver_effort.value` | N·m | $-9.6838$ | 3.2564 | $-26.6137$ | 26.5995 | 0.0152 | 16.4102 |

---

## 7. Experiments to Try

1. **Double the crank speed & check quadratic torque scaling:** Edit `drv1` from `5*t` to `10*t` and re-run. Because inertial accelerations scale as $\omega^2$, verify that `drv1.driver_effort.value` peak torque quadruples from $\approx 26.6\text{ N}\cdot\text{m}$ to $\approx 106.4\text{ N}\cdot\text{m}$ while `link3.position.x` retains the exact same $[3, 5]\text{ m}$ bounds.
2. **Add a smooth speed ramp:** Change `drv1` to `2.5*t^2` (constant angular acceleration $\alpha_1 = 5\text{ rad/s}^2$) so the mechanism starts from rest ($\dot{\phi}_1(0) = 0$) and observe the growing envelope of `link3.velocity.x` and `drv1.driver_effort.value`.
3. **Compare against pure harmonic motion:** Open [Scotch Yoke](scotch_yoke.md) side-by-side (or export `link3.velocity.x` to the FFT **Spectrum** tool) and observe the second-harmonic peak at $2\omega/(2\pi) \approx 1.59\text{ Hz}$ caused by the finite connecting-rod ratio $L_1/L_2 = 1/4$, which is completely absent in a Scotch yoke.

---

**Related Examples:** [Scotch Yoke](scotch_yoke.md) · [Four-Bar Linkage](four_bar_linkage.md) · [Spatial Slider-Crank](spatial_slidercrank.md) · [Constant-Speed Crank](../drivers/constant_speed_crank.md) · [Back to Catalog](../index.md)
