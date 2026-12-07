# Crank-Slider (C7)

Planar dynamic closed-loop four-bar mechanism swinging freely under gravity, showcasing index-3 DAE integration with Baumgarte stabilization on a conservative 1-DOF closed kinematic loop.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/models/crankslider_c7.msim` |
| **Category** | Mechanism Models (`models`) |
| **Mode / Up-Axis** | Planar 2D / Y-up (motion in XY plane, rotation about Z) |
| **Analysis Type** | Dynamic (`dynamic`) |
| **Bodies / Joints / Forces** | 4 bodies (1 ground + 3 moving), 4 revolute joints, 1 gravity force |
| **Verified Constraints / DOF** | 12 coordinates, 11 constraint equations, **1 DOF** |
| **Duration / Step Size** | $t_{\text{end}} = 5.0\text{ s}$, $\Delta t = 0.01\text{ s}$ (500 steps) |
| **Gravity** | Gravity Force entity `gravity`: $[0, -9.8, 0]\text{ m/s}^2$ (`settings.gravity = [0, 0, 0]`) |
| **Solver & Stabilization** | Baumgarte enabled ($\alpha = 10$, $\beta = 10$), `kinematic_tolerance = 1e-4` |
| **Units** | MKS ($\text{m}$, $\text{s}$, $\text{N}$; angle display: degrees) |
| **Tags** | `planar`, `dynamic`, `four-bar`, `gravity` |

> **Naming note:** Although the legacy filename `crankslider_c7.msim` preserves the benchmark name from Chapter 7 of the original `msim` thesis test suite, its actual joint topology consists of **four revolute joints** forming a closed-loop **planar four-bar linkage** (a Grashof crank-rocker) swinging freely under gravity.

---

## 1. Physical Overview & Learning Objectives

Unlike open-chain pendulums (where joint forces propagate serially from tip to base), a **closed-loop dynamic four-bar linkage** couples all three moving links through an algebraic loop-closure constraint. During forward dynamic integration, the DAE solver must simultaneously compute all 9 body accelerations and all 11 Lagrange multipliers (3 ground + 8 revolute reactions) while preventing constraint drift over large nonlinear swings.

Released from rest at an elevated initial pose ($\phi_1 = 60^\circ$, $\text{PE}_0 = 97.866\text{ J}$), the heavy coupler (`link2`, $2.25\text{ kg}$) and rocker (`link3`, $2.0\text{ kg}$) drop under gravity, driving the shorter crank (`link1`, $1.0\text{ kg}$) through wide multi-radian excursions while conserving total mechanical energy to better than $2 \times 10^{-7}\text{ J}$.

**What you will learn:**

- How a planar closed-loop mechanism achieves $\text{DOF} = 1$ with 4 revolute joints and zero drivers.
- How Grashof's criterion classifies link mobility ($s + l < p + q$) even in free dynamic motion.
- How Baumgarte stabilization ($\alpha = 10, \beta = 10$) maintains position and velocity loop closure to $\sim 10^{-11}$ while preserving mechanical energy to $\sim 10^{-7}\text{ J}$ in a conservative system.

> **Theory cross-reference:** See [Lecture 5: Multibody Dynamics, Quasi-Velocities & Forces](../../../technical/msim-core/05-dynamics-and-forces.md) and [Lecture 6: DAE Solvers, Stabilization & Schur Reduction](../../../technical/msim-core/06-dae-solvers-and-stabilization.md).

---

## 2. Model Anatomy (Bodies, Attachment Points & Joints)

### Mechanism Topology

```mermaid
flowchart LR
    G["ground (fixed, L0 = 2.5 m)"]
    L1["link1 (crank, L1 = 2.0 m)"]
    L2["link2 (coupler, L2 = 4.0 m)"]
    L3["link3 (rocker, L3 = 4.0 m)"]
    GR["gravity: [0, -9.8, 0]"]

    G -- "jnt1 (Revolute, 2 eq)" --> L1
    L1 -- "jnt2 (Revolute, 2 eq)" --> L2
    L2 -- "jnt3 (Revolute, 2 eq)" --> L3
    L3 -- "jnt4 (Revolute, 2 eq)" --> G
    GR -. "acts on all moving links" .-> L2
```

### Bodies

| Body | Ground | Mass $m$ (kg) | Planar Inertia $I_{zz}$ (kg·m²) | Initial Position $[x, y, z]$ (m) | Initial Angle $\phi$ | Initial Velocity $\mathbf{v}$ / $\omega$ | Gravity | Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | 1.0 | 1.0 | $[0, 0, 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0}$ / $0$ | Yes | `meshes/crankslider_c7/ground.glb` |
| `link1` | No | 1.0 | 0.3 | $[0.5, 0.866, 0]$ | $1.0472\text{ rad}$ ($60.00^\circ$) | $\mathbf{0}$ / $0$ | Yes | `meshes/crankslider_c7/link1.glb` |
| `link2` | No | 2.25 | 2.0 | $[2.8235, 2.5535, 0]$ | $0.4232\text{ rad}$ ($24.25^\circ$) | $\mathbf{0}$ / $0$ | Yes | `meshes/crankslider_c7/link2.glb` |
| `link3` | No | 2.0 | 1.35 | $[3.5735, 1.6875, 0]$ | $1.0042\text{ rad}$ ($57.54^\circ$) | $\mathbf{0}$ / $0$ | Yes | `meshes/crankslider_c7/link3.glb` |

### Attachment Points

None (`0` attachment points, `0` POIs).

### Joints

| Joint | Type | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{q}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | $\mathbf{q}_j$ (local $j$) | Constraints Removed |
|---|---|---|---|---|---|---|---|---|
| `jnt1` | `revolute` | `ground` | `link1` | $[0, 0, 0]$ | $[0, 0, 0]$ | $[-1, 0, 0]$ | $[0, 0, 0]$ | 2 |
| `jnt2` | `revolute` | `link1` | `link2` | $[1, 0, 0]$ | $[0, 0, 0]$ | $[-2, 0, 0]$ | $[0, 0, 0]$ | 2 |
| `jnt3` | `revolute` | `link2` | `link3` | $[2, 0, 0]$ | $[0, 0, 0]$ | $[2, 0, 0]$ | $[0, 0, 0]$ | 2 |
| `jnt4` | `revolute` | `link3` | `ground` | $[-2, 0, 0]$ | $[0, 0, 0]$ | $[2.5, 0, 0]$ | $[0, 0, 0]$ | 2 |

> **Link-length summary:** Ground span $L_0 = 2.5\text{ m}$ (`jnt1` at $(0,0)$ to `jnt4` at $(2.5,0)$), crank $L_1 = 2.0\text{ m}$, coupler $L_2 = 4.0\text{ m}$, and rocker $L_3 = 4.0\text{ m}$. Notice that on `link3`, `jnt4` sits at $[-2, 0]$ and `jnt3` sits at $[+2, 0]$, so `link3` is a symmetric $4\text{ m}$ link pivoting about `jnt4`.

### Grübler–Kutzbach DOF Accounting (`sim.validate`)

$$
\begin{aligned}
n_{\text{coord}} &= 4 \times 3 = 12, \\
n_{\text{constr}} &= \underbrace{3}_{\text{ground}} + \underbrace{4 \times 2}_{\text{4 revolutes}} = 11, \\
\text{DOF} &= 12 - 11 = 1.
\end{aligned}
$$

Verified initial errors: `initial_constraint_error = 2.2204e-16`, `initial_velocity_error = 0`.

---

## 3. Forces, Drivers, Parameters & Control/Analysis Elements

- **Force Elements (1):**
  - `gravity`: type `gravity`, enabled, acceleration $\mathbf{g} = [0, -9.8, 0]\text{ m/s}^2$.
- **Motion Drivers / Spring-Dampers / Colliders / Parameters / Signal Blocks:** None (`0`).

---

## 4. Governing Equations & Mechanics

### Grashof Mobility Classification

Sorting the four pin-to-pin link lengths gives shortest link $s = L_1 = 2.0\text{ m}$, longest link $l = L_2 = 4.0\text{ m}$, and intermediate links $p = L_3 = 4.0\text{ m}$ and $q = L_0 = 2.5\text{ m}$:

$$
s + l = 2.0 + 4.0 = 6.0\text{ m} < p + q = 4.0 + 2.5 = 6.5\text{ m}.
$$

Because $s + l < p + q$ and the shortest link `link1` is adjacent to ground, the linkage satisfies **Grashof's crank-rocker criterion**: `link1` is geometrically capable of full $360^\circ$ rotation while `link3` rocks back and forth through a bounded angular arc.

### Constrained Equations of Motion (Planar Index-1 Stabilized DAE)

At every RK4 substep, `msim-core` assembles and solves the $23 \times 23$ augmented saddle-point system (12 coordinates + 11 Lagrange multipliers):

$$
\begin{bmatrix}
\mathbf{M} & \mathbf{\Phi}_{\mathbf{q}}^T \\
\mathbf{\Phi}_{\mathbf{q}} & \mathbf{0}
\end{bmatrix}
\begin{bmatrix}
\ddot{\mathbf{q}} \\
\boldsymbol{\lambda}
\end{bmatrix}
=
\begin{bmatrix}
\mathbf{Q}_g \\
\boldsymbol{\gamma} - 2\alpha \dot{\mathbf{\Phi}} - \beta^2 \mathbf{\Phi}
\end{bmatrix},
$$

where $\mathbf{M} = \text{diag}(m_0, m_0, I_0, m_1, m_1, I_1, m_2, m_2, I_2, m_3, m_3, I_3)$, $\mathbf{Q}_g$ applies $-m_k g$ to each moving body's $y$-coordinate, and $(\alpha, \beta) = (10, 10)$ provides critically damped Baumgarte feedback against numerical constraint drift.

### Conservation of Mechanical Energy

Because gravity is conservative and all four revolute joints are ideal (workless constraints, $\dot{\mathbf{q}}^T \mathbf{\Phi}_{\mathbf{q}}^T \boldsymbol{\lambda} = 0$), total mechanical energy $E = T + V$ is invariant:

$$
V(0) = \sum_{k=1}^{3} m_k g\, y_k(0) = \big(1(0.8660) + 2.25(2.5535) + 2(1.6875)\big)(9.8) = 97.866\text{ J}, \qquad T(0) = 0.
$$

During the downward swing, potential energy converts into coupled translational and rotational kinetic energy across all three links, with `link1` reaching $|\omega_1|_{\max} \approx 7.02\text{ rad/s}$ and sweeping from $+1.047\text{ rad}$ ($+60^\circ$) down to $-3.751\text{ rad}$ ($-214.9^\circ$) before reversing.

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the model:** Choose **File → Open example... → Mechanism Models → Crank-Slider (C7)**, or run:
   ```bash
   msim-editor --open assets/examples/models/crankslider_c7.msim
   ```
2. **Verify initial assembly:** Click **Validate** to confirm `DOF = 1` and `initial_constraint_error = 2.22e-16`—showing the initial angles (`60°`, `24.25°`, `57.54°`) satisfy exact loop closure.
3. **Run & observe:** Press **F5** to integrate 500 steps ($5.0\text{ s}$). Watch the elevated linkage accelerate downward under gravity and swing rhythmically back and forth.
4. **Inspect energy & motion in Plots:**
   - Open **Plots** and inspect the built-in energy balance (`KE`, `PE`, `Mechanical`) to confirm flat total energy at $97.866\text{ J}$.
   - Plot `link1.position.phi`, `link2.position.phi`, and `link3.position.phi` together to see how the short crank undergoes a $275^\circ$ excursion while the rocker oscillates within $[46.6^\circ, 155.9^\circ]$.

---

## 6. Verified Simulation Results

Headless verification (`msim-editor --headless`) completed **500 / 500 steps** ($5.0\text{ s}$, 501 samples, 128 recorded signals, 0 invalid samples) with final-step constraint residuals of $\max|\mathbf{\Phi}| = 3.4055 \times 10^{-12}$ and $\max|\dot{\mathbf{\Phi}}| = 6.5706 \times 10^{-11}$.

### Energy Summary (`analysis.energy`)

| Quantity | Start ($t = 0\text{ s}$) | End ($t = 5\text{ s}$) | Notes |
|---|---|---|---|
| Kinetic Energy (KE) | $0.0000\text{ J}$ | $15.1120\text{ J}$ | Peak KE exchanged continuously with PE |
| Potential Energy (PE) | $97.8660\text{ J}$ | $82.7540\text{ J}$ | Drops as COM lowers under $-9.8\text{ m/s}^2$ |
| Total Mechanical Energy | $97.8660\text{ J}$ | $97.8660\text{ J}$ | Conserved to `balance_drift = 1.9597e-07 J` |

### Key Verified Signals (`analysis.signal`)

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `link1.position.x` | m | 0.5000 | 0.9952 | $-1.0000$ | 1.0000 | 0.2229 | 0.8795 |
| `link1.position.y` | m | 0.8660 | 0.0975 | $-1.0000$ | 0.8660 | 0.0238 | 0.4760 |
| `link1.position.phi` | rad | 1.0472 | 0.0976 | $-3.7506$ | 1.0472 | $-1.1877$ | 2.0208 |
| `link1.velocity.phi` | rad/s | 0.0000 | 0.3889 | $-7.0152$ | 7.0184 | $-0.1891$ | 2.5589 |
| `link2.position.x` | m | 2.8235 | 2.8308 | $-1.0601$ | 3.5225 | 0.9404 | 1.7765 |
| `link2.position.y` | m | 2.5535 | 2.0098 | $-0.1056$ | 2.5535 | 1.6587 | 1.8184 |
| `link2.position.phi` | rad | 0.4232 | 1.1372 | 0.4214 | 2.3288 | 1.2820 | 1.4054 |
| `link3.position.phi` | rad | 1.0042 | 1.2737 | 0.8128 | 2.7202 | 1.8746 | 1.9520 |
| `link3.velocity.phi` | rad/s | 0.0000 | $-1.2323$ | $-2.0018$ | 2.0016 | 0.0526 | 1.1769 |

---

## 7. Experiments to Try

1. **Add joint damping and find the static equilibrium pose:** Create a **Torsional Spring-Damper** between `ground` and `link1` with stiffness $k_\theta = 0$ and damping $c_\theta = 1.5\text{ N}\cdot\text{m}\cdot\text{s/rad}$, extend `end_time` to $15\text{ s}$, and watch the mechanism settle into its minimum-potential-energy equilibrium configuration.
2. **Test Baumgarte stabilization sensitivity:** Set `stabilization = false` (or reduce $\alpha = \beta = 1$) in **Simulation Settings**, re-run for $20\text{ s}$, and compare the final-step constraint residual against the default $(\alpha, \beta) = (10, 10)$.
3. **Add a coupler tracer:** Attach a **Point of Interest** at `link2` local `[0, 0, 0]` with a visible **Trail** to trace the coupler curve traced dynamically in gravity, and compare it with the kinematically driven [Four-Bar Linkage](four_bar_linkage.md).

---

**Related Examples:** [Four-Bar Linkage](four_bar_linkage.md) · [Dynamic Pendulum](dynpend.md) · [Crank-Slider](crankslider.md) · [Sensors, Trails & Pose States](../diagrams/sensors_trails_and_states.md) · [Back to Catalog](../index.md)
