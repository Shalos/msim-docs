# Spatial Slider-Crank

Classic 3D dynamic **R-S-U-P** (Revolute–Spherical–Universal–Prismatic) spatial slider-crank mechanism running under gravity, demonstrating 3D closed-loop constraint formulation, elimination of passive connecting-rod spin via a universal joint, and tight energy conservation across coupled 3D rotational/translational motion.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/models/spatial_slidercrank.msim` |
| **Category** | Mechanism Models (`models`) |
| **Mode / Up-Axis** | Spatial 3D / Y-up (gravity along $-Y$) |
| **Analysis Type** | Dynamic (`dynamic`) |
| **Bodies / Joints / Forces** | 4 bodies (1 ground + 3 moving), 4 joints (`revolute`, `spherical`, `universal`, `prismatic`), 1 gravity force |
| **Verified Constraints / DOF** | 24 coordinates, 23 constraint equations, **1 DOF** |
| **Duration / Step Size** | $t_{\text{end}} = 4.0\text{ s}$, $\Delta t = 0.01\text{ s}$ (400 steps) |
| **Gravity** | Gravity Force entity `gravity`: $[0, -9.8, 0]\text{ m/s}^2$ (`settings.gravity = [0, 0, 0]`) |
| **Solver & Stabilization** | Baumgarte enabled ($\alpha = 1$, $\beta = 1$), `kinematic_tolerance = 1e-4` |
| **Units** | MKS ($\text{m}$, $\text{s}$, $\text{N}$; angle display: degrees) |
| **Tags** | `spatial`, `dynamic`, `slider-crank`, `universal`, `gravity` |

---

## 1. Physical Overview & Learning Objectives

The **Spatial Slider-Crank (R-S-U-P)** is one of the most famous validation benchmarks in computational multibody dynamics (featured in both Nikravesh and Haug's textbooks and John Dye's M.S. thesis). Unlike a planar slider-crank, the crank rotates in the vertical **$Y$-$Z$ plane** (about the $X$-axis) while the heavy $5\text{ kg}$ slider translates along an **offset line parallel to the $X$-axis** at $(y = -1\text{ m}, z = 0\text{ m})$.

A $5.0\text{ m}$ connecting rod bridges this 3D offset, requiring spatial joint mobility at both ends. Crucially, the crank-to-rod connection is a **spherical joint** (3 constraints), while the rod-to-slider connection is a **universal joint** (4 constraints) rather than a second spherical joint. Replacing one spherical joint with a universal joint removes the passive, physically irrelevant axial spin of the connecting rod around its own centerline—yielding a clean, non-redundant **1-DOF** closed spatial loop.

**What you will learn:**

- How four different spatial joint types (`revolute`, `spherical`, `universal`, `prismatic`) combine to create a 1-DOF closed 3D loop ($24 - 23 = 1$).
- Why an **R-S-U-P** loop has 1 DOF whereas an **R-S-S-P** loop has 2 DOF (one active mechanism DOF plus one passive rod-spin DOF).
- How to initialize consistent 3D positions, quaternions, linear velocities, and angular velocities for a dynamic closed-loop mechanism so `initial_constraint_error ≈ 0` and `initial_velocity_error ≈ 0`.

> **Theory cross-reference:** See [Lecture 3: Spatial Constraint Primitives & Joints](../../../technical/msim-core/03-spatial-constraints.md) for the exact `dot1`/`dot2`/point-coincidence composition of all four 3D joints, and [Lecture 6: DAE Solvers, Stabilization & Schur Reduction](../../../technical/msim-core/06-dae-solvers-and-stabilization.md).

---

## 2. Model Anatomy (Bodies, Attachment Points & Joints)

### Mechanism Topology

```mermaid
flowchart LR
    G["ground (fixed)"]
    C["crank (m = 1 kg, R = 2.0 m, rotates in Y-Z)"]
    R["rod (m = 1 kg, L = 5.0 m)"]
    S["slider (m = 5 kg, slides along X at y = -1)"]
    GR["gravity: [0, -9.8, 0]"]

    G -- "jnt1 (Revolute, 5 eq)" --> C
    C -- "jnt2 (Spherical, 3 eq)" --> R
    R -- "jnt3 (Universal, 4 eq)" --> S
    G -- "jnt4 (Prismatic, 5 eq)" --> S
    GR -. "acts on crank, rod, slider" .-> R
```

### Bodies

| Body | Ground | Mass $m$ (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ (kg·m²) | Initial Pos $[x, y, z]$ (m) | Initial Orientation Quat $[w, x, y, z]$ | Initial Velocity $\mathbf{v}$ (m/s) / $\boldsymbol{\omega}'$ (rad/s) | Gravity | Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | 1.0 | $[1, 1, 1]$ | $[0, 0, 0]$ | $[1, 0, 0, 0]$ (identity) | $\mathbf{0}$ / $\mathbf{0}$ | Yes | `meshes/spatial_slidercrank/ground.glb` |
| `crank` | No | 1.0 | $[0.1, 0.1, 0.1]$ | $[0, 1, 0]$ | $[1, 0, 0, 0]$ (identity) | $[0, 0, 6.283]$ / $[6.283, 0, 0]$ | Yes | `meshes/spatial_slidercrank/crank.glb` |
| `rod` | No | 1.0 | $[0.1, 0.1, 0.1]$ | $[2, 0.5, 0]$ | $[0.9487, 0, 0, -0.3162]$ ($-36.87^\circ$ about $Z$) | $[0, 0, 6.283]$ / $[0, 2.513, 0]$ | Yes | `meshes/spatial_slidercrank/rod.glb` |
| `slider` | No | 5.0 | $[0.1, 0.1, 0.1]$ | $[4, -1, 0]$ | $[1, 0, 0, 0]$ (identity) | $\mathbf{0}$ / $\mathbf{0}$ | Yes | `meshes/spatial_slidercrank/slider.glb` |

> **3-4-5 triangle assembly check:** At $t = 0$, the crank extends from the ground pivot $(0,0,0)$ through its COM $(0,1,0)$ to the crank pin `jnt2` at $(0,2,0)$ (crank radius $R = 2.0\text{ m}$). The slider sits at $(4, -1, 0)$. The vector from crank pin to slider is $[4, -3, 0]^T$, a classic **3-4-5 right triangle** of length $L = 5.0\text{ m}$ angled at $\arctan(-3/4) = -36.87^\circ$ about $+Z$, with rod midpoint at $(2, 0.5, 0)$!
>
> **Velocity consistency check:** Launching the crank at body-fixed $\omega'_x = 2\pi \approx 6.2832\text{ rad/s}$ gives crank COM velocity $[0,0,6.2832]\text{ m/s}$ and crank-pin velocity $[0,0,12.5664]\text{ m/s}$. Because the crank is at top dead center ($\theta = 0$), the slider is instantaneously at rest ($\mathbf{v}_{\text{slider}} = \mathbf{0}$), so the rod midpoint translates at half the pin velocity ($[0,0,6.2832]\text{ m/s}$) while yawing at body-fixed $\omega'_y = 12.5664 / 5.0 = 2.5133\text{ rad/s}$.

### Attachment Points

None (`0` attachment points, `0` POIs).

### Joints

| Joint | Type | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{q}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | $\mathbf{q}_j$ (local $j$) | Constraints Removed |
|---|---|---|---|---|---|---|---|---|
| `jnt1` | `revolute` | `ground` | `crank` | $[0, 0, 0]$ | $[-1, 0, 0]$ | $[0, -1, 0]$ | $[-1, -1, 0]$ | 5 |
| `jnt2` | `spherical` | `crank` | `rod` | $[0, 1, 0]$ | $[0, 0, 0]$ | $[-2.5, 0, 0]$ | $[0, 0, 0]$ | 3 |
| `jnt3` | `universal` | `rod` | `slider` | $[2.5, 0, 0]$ | $[2.5, -1, 0]$ | $[0, 0, 0]$ | $[0, 0, -1]$ | 4 |
| `jnt4` | `prismatic` | `ground` | `slider` | $[0, -1, 0]$ | $[-1, -1, 0]$ | $[0, 0, 0]$ | $[-1, 0, 0]$ | 5 |

### Grübler–Kutzbach DOF Accounting (`sim.validate`)

$$
\begin{aligned}
n_{\text{coord}} &= 4 \times 6 = 24, \\
n_{\text{constr}} &= \underbrace{6}_{\text{ground}} + \underbrace{5}_{\text{revolute}} + \underbrace{3}_{\text{spherical}} + \underbrace{4}_{\text{universal}} + \underbrace{5}_{\text{prismatic}} = 23, \\
\text{DOF} &= 24 - 23 = 1.
\end{aligned}
$$

Verified initial errors: `initial_constraint_error = 4.4409e-16`, `initial_velocity_error = 8.8818e-16`.

---

## 3. Forces, Drivers, Parameters & Control/Analysis Elements

- **Force Elements (1):**
  - `gravity`: type `gravity`, enabled, acceleration $\mathbf{g} = [0, -9.8, 0]\text{ m/s}^2$.
- **Motion Drivers / Spring-Dampers / Colliders / Parameters / Signal Blocks:** None (`0`).

---

## 4. Governing Equations & Mechanics

### 3D Spatial Loop-Closure Geometry

Let $\theta(t)$ denote the crank angle measured from the initial $+Y$ pose about the $+X$ axis. The crank pin `jnt2` traces a circle of radius $R = 2.0\text{ m}$ in the $Y$-$Z$ plane:

$$
\mathbf{r}_A(\theta) = \begin{bmatrix} 0 \\ R\cos\theta \\ R\sin\theta \end{bmatrix} = \begin{bmatrix} 0 \\ 2\cos\theta \\ 2\sin\theta \end{bmatrix}.
$$

The slider `jnt3` is constrained by `jnt4` to lie on the line $\mathbf{r}_S = [x_S,\; -1,\; 0]^T$. Because the connecting rod maintains fixed length $L = 5.0\text{ m}$ between $\mathbf{r}_A$ and $\mathbf{r}_S$:

$$
x_S^2 + (2\cos\theta + 1)^2 + (2\sin\theta)^2 = L^2 = 25 \quad \Longrightarrow \quad x_S(\theta) = \sqrt{20 - 4\cos\theta}.
$$

This single closed-form relation predicts the exact slider stroke bounds:

- **Minimum $x_S$ (at $\theta = 0$, top dead center):** $x_{S,\min} = \sqrt{20 - 4} = \sqrt{16} = 4.0000\text{ m}$.
- **Maximum $x_S$ (at $\theta = \pi$, bottom dead center):** $x_{S,\max} = \sqrt{20 + 4} = \sqrt{24} \approx 4.8990\text{ m}$.

### Energy Budget & Continuous Over-the-Top Motion

At $t = 0$, the initial kinetic and gravitational potential energies are:

$$
\begin{aligned}
T(0) &= \underbrace{\frac{1}{2}(1 + 0.1)(6.2832)^2}_{\text{crank: } 21.713\text{ J}} + \underbrace{\frac{1}{2}(1)(6.2832)^2 + \frac{1}{2}(0.1)(2.5133)^2}_{\text{rod: } 20.055\text{ J}} = 41.7682\text{ J}, \\
V(0) &= g\big(m_c y_c + m_r y_r + m_s y_s\big) = 9.8\big(1(1.0) + 1(0.5) + 5(-1.0)\big) = -34.3000\text{ J}, \\
E &= T(0) + V(0) = 7.4682\text{ J}.
\end{aligned}
$$

Across the full cycle, the crank COM height is $y_c(\theta) = \cos\theta$, the rod COM height is $y_r(\theta) = \cos\theta - 0.5$, and the slider stays at $y_s = -1.0\text{ m}$, giving the exact potential-energy profile $V(\theta) = 19.6\cos\theta - 53.9\text{ J}$. Because the crank begins at top dead center ($\theta = 0$), $V(0) = -34.30\text{ J}$ is already the **global maximum** $V_{\max}$ of potential energy—meaning any nonzero initial kinetic energy $T(0) > 0$ places the total mechanical energy above the top-dead-center barrier ($E = 7.47\text{ J} > V_{\max} = -34.30\text{ J}$) and produces continuous over-the-top rotation in an undamped run. As the crank and rod sweep down through bottom dead center ($\theta = \pi$), potential energy drops to $V(\pi) = -73.50\text{ J}$ and kinetic energy surges to $T(\pi) = E - V(\pi) = 80.97\text{ J}$ (matching the peak crank speed $\omega_{x,\max} = 8.7481\text{ rad/s}$), before decelerating back to $\omega_x \approx 5.87\text{ rad/s}$ near top dead center. At the end of the $4.0\text{ s}$ run ($y_c = 0.1008\text{ m}$), the energies stand at $\text{PE} = -51.92\text{ J}$ and $\text{KE} = 59.39\text{ J}$.

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the model:** Choose **File → Open example... → Mechanism Models → Spatial Slider-Crank**, or run:
   ```bash
   msim-editor --open assets/examples/models/spatial_slidercrank.msim
   ```
2. **Orbit in 3D:** Drag in the **Viewport** to inspect the orthogonal offset between the $Y$-$Z$ crank plane and the $X$-axis slider rail, and enable **Joint Overlays** to see all four distinct 3D joint glyphs (`revolute`, `spherical`, `universal`, `prismatic`).
3. **Validate & Run:** Click **Validate** (confirming 24 coordinates, 23 constraint equations, `DOF = 1`), then press **F5** to run 400 steps ($4.0\text{ s}$).
4. **Analyze 3D dynamics in Plots:**
   - Plot `slider.position.x` (oscillating cleanly between $4.000$ and $4.899\text{ m}$) and `slider.velocity.x` ($\pm 2.799\text{ m/s}$).
   - Plot `crank.velocity.wx` ($5.865$ to $8.748\text{ rad/s}$) to see gravity modulating the flywheel speed each revolution.
   - Plot `rod.velocity.wx`, `rod.velocity.wy`, `rod.velocity.wz` to verify the connecting rod's 3D spatial angular velocity components induced by the universal joint.

---

## 6. Verified Simulation Results

Headless verification (`msim-editor --headless`) completed **400 / 400 steps** ($4.0\text{ s}$, 401 samples, 255 recorded signals, 0 invalid samples) with final-step constraint residuals of $\max|\mathbf{\Phi}| = 1.1777 \times 10^{-9}$ and $\max|\dot{\mathbf{\Phi}}| = 1.8476 \times 10^{-10}$.

### Energy Summary (`analysis.energy`)

| Quantity | Start ($t = 0\text{ s}$) | End ($t = 4\text{ s}$) | Notes |
|---|---|---|---|
| Kinetic Energy (KE) | $41.7682\text{ J}$ | $59.3924\text{ J}$ | Increases as crank & rod pass lower half of stroke |
| Potential Energy (PE) | $-34.3000\text{ J}$ | $-51.9243\text{ J}$ | Slider stays at $y = -1\text{ m}$ ($-49\text{ J}$ baseline) |
| Total Mechanical Energy | $7.4682\text{ J}$ | $7.4682\text{ J}$ | Conserved to `balance_drift = 1.6542e-08 J` |

### Key Verified Signals (`analysis.signal`)

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `crank.position.y` | m | 1.0000 | 0.1008 | $-1.0000$ | 1.0000 | 0.1202 | 0.6950 |
| `crank.position.z` | m | 0.0000 | 0.9949 | $-1.0000$ | 1.0000 | 0.0388 | 0.7190 |
| `crank.velocity.wx` | rad/s | 6.2832 | 6.1111 | 5.8653 | 8.7481 | 6.6495 | 6.7117 |
| `rod.position.x` | m | 2.0000 | 2.2134 | 2.0000 | 2.4495 | 2.2036 | 2.2090 |
| `rod.velocity.wx` | rad/s | 0.0000 | $-1.0806$ | $-1.1224$ | 0.0000 | $-0.5674$ | 0.6904 |
| `rod.velocity.wy` | rad/s | 2.5133 | 0.2686 | $-3.4992$ | 2.5133 | 0.1055 | 1.9838 |
| `rod.velocity.wz` | rad/s | 0.0000 | 2.4910 | $-2.5989$ | 2.5993 | 0.0924 | 1.8560 |
| `slider.position.x` | m | 4.0000 | 4.4268 | 4.0000 | 4.8990 | 4.4073 | 4.4180 |
| `slider.velocity.x` | m/s | 0.0000 | 2.7469 | $-2.7993$ | 2.7994 | 0.1098 | 2.0766 |

---

## 7. Experiments to Try

1. **Observe the passive DOF of an R-S-S-P loop:** Change `jnt3` from `universal` to `spherical` and click **Validate**. Notice that the constraint count drops from 23 to 22 and **DOF increases from 1 to 2**, corresponding to free axial spin of the connecting rod around its own centerline!
2. **Cross the separatrix from continuous rotation into rocking (libration):** Because the initial pose ($\theta = 0$) is already at the potential-energy maximum $V_{\max} = -34.30\text{ J}$, any undamped run with $T(0) > 0$ will always clear top dead center. To trigger a separatrix crossing into rocking/libration, scale the initial velocities down by roughly one-quarter (`crank`: `v=[0,0,1.5]`, `ω'=[1.5,0,0]`; `rod`: `v=[0,0,1.5]`, `ω'=[0,0.6,0]`) and add a light **Torsional Spring-Damper** force element between `ground` and `crank` about the $X$-axis (`k = 0`, `c = 0.5 N·m·s/rad`). As soon as damping reduces total mechanical energy below $V_{\max} = -34.30\text{ J}$, the crank stalls before top dead center and reverses into oscillatory libration.
3. **Add slider load damping:** Attach a **Linear Spring-Damper** between `ground` (`[0, -1, 0]`) and `slider` (`[0, 0, 0]`) with $k = 0$, $c = 10\text{ N}\cdot\text{s/m}$, and $l_0 = 4.0\text{ m}$ to model a compressor load, and watch `crank.velocity.wx` decay as energy dissipates through the reciprocating piston.

---

**Related Examples:** [Crank-Slider](crankslider.md) · [Cardan Shaft](cardan_shaft.md) · [Spatial RSSR Linkage](spatial_rssr.md) · [Universal Joint](../joints/universal_joint.md) · [Back to Catalog](../index.md)
