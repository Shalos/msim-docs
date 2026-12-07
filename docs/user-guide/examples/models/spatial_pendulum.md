# Spatial Pendulum

Three-dimensional dynamic ball-and-socket pendulum swinging under **Z-up** gravity, introducing 3D Euler-parameter (quaternion) kinematics, spatial spherical joints, and 3-DOF rotational dynamics in `msim-core`.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/models/spatial_pendulum.msim` |
| **Category** | Mechanism Models (`models`) |
| **Mode / Up-Axis** | Spatial 3D / **Z-up** (gravity along $-Z$) |
| **Analysis Type** | Dynamic (`dynamic`) |
| **Bodies / Joints / Forces** | 2 bodies (1 ground + 1 moving), 1 spherical joint, 1 gravity force |
| **Verified Constraints / DOF** | 12 generalized velocity DOF (6 per body), 9 constraint equations, **3 DOF** |
| **Duration / Step Size** | $t_{\text{end}} = 4.0\text{ s}$, $\Delta t = 0.01\text{ s}$ (400 steps) |
| **Gravity** | Gravity Force entity `gravity`: $[0, 0, -9.8]\text{ m/s}^2$ (`settings.gravity = [0, 0, 0]`) |
| **Solver & Stabilization** | Baumgarte enabled ($\alpha = 1$, $\beta = 1$), `kinematic_tolerance = 1e-4` |
| **Units** | MKS ($\text{m}$, $\text{s}$, $\text{N}$; angle display: degrees) |
| **Tags** | `spatial`, `dynamic`, `spherical`, `z-up`, `gravity` |

---

## 1. Physical Overview & Learning Objectives

The **Spatial Pendulum** extends the planar [Dynamic Pendulum](dynpend.md) into three dimensions by replacing the 1-DOF revolute hinge with a 3-DOF **spherical (ball-and-socket) joint** and switching to a **Z-up** world frame ($\mathbf{g} = [0, 0, -9.8]\text{ m/s}^2$).

Even though the spherical joint permits all three rotational degrees of freedom—elevation swing, azimuthal precession, and axial spin about the rod's own centerline—this baseline scene releases the slender pendulum from rest horizontally along $+Y$ ($\mathbf{v}_0 = \mathbf{0}$, $\boldsymbol{\omega}_0 = \mathbf{0}$). By symmetry, the resulting trajectory stays strictly within the $Y$-$Z$ plane (pure rotation about the $X$-axis), providing an exact 1D compound-pendulum analytical check inside the full 3D Euler-parameter / quasi-velocity DAE solver. Adding any transverse velocity or spin immediately unlocks full 3D conical and nutating motion.

**What you will learn:**

- How `msim-core` represents 3D rigid-body orientation using unit **Euler parameters** $\mathbf{p} = [e_0, e_1, e_2, e_3]^T$ and integrates angular motion in body-fixed **quasi-velocities** $\boldsymbol{\omega}'$.
- How a 3D spherical joint removes 3 translational DOFs while leaving 3 rotational DOFs unconstrained.
- How **Z-up** scenes configure gravity along $[0, 0, -9.8]\text{ m/s}^2$ and how the 3D principal inertia tensor $[I_{xx}, I_{yy}, I_{zz}]$ governs rotation about the active swing axis.

> **Theory cross-reference:** See [Lecture 1: Rigid-Body Kinematics & Euler Parameters](../../../technical/msim-core/01-rigid-body-kinematics.md), [Lecture 3: Spatial Constraint Primitives & Joints](../../../technical/msim-core/03-spatial-constraints.md), and [Lecture 5: Multibody Dynamics, Quasi-Velocities & Forces](../../../technical/msim-core/05-dynamics-and-forces.md).

---

## 2. Model Anatomy (Bodies, Attachment Points & Joints)

### Mechanism Topology

```mermaid
flowchart LR
    G["ground (fixed, Z-up)"]
    P["Pendulum (m = 2 kg, L = 0.15 m)"]
    GR["gravity: [0, 0, -9.8]"]

    G -- "jnt1 (Spherical, 3 eq)" --> P
    GR -. "weight = -19.6 N along -Z" .-> P
```

### Bodies

| Body | Ground | Mass $m$ (kg) | Principal Inertia $[I_{xx}, I_{yy}, I_{zz}]$ (kg·m²) | Initial Position $[x, y, z]$ (m) | Initial Orientation Quat $[w, x, y, z]$ | Initial Velocity $\mathbf{v}$ / $\boldsymbol{\omega}$ | Gravity | Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | 1.0 | $[1, 1, 1]$ | $[0, 0, 0]$ | $[1, 0, 0, 0]$ (identity) | $\mathbf{0}$ / $\mathbf{0}$ | Yes | `meshes/spatial_pendulum/ground.glb` |
| `Pendulum` | No | 2.0 | $[0.0151, 0.0003, 0.0153]$ | $[0, 0.15, 0]$ | $[1, 0, 0, 0]$ (identity) | $\mathbf{0}$ / $\mathbf{0}$ | Yes | `meshes/spatial_pendulum/Pendulum.glb` |

> **Inertia geometry check:** Notice the rod is slender along its local $Y$-axis: $I_{yy} = 0.0003\text{ kg}\cdot\text{m}^2$ is $50\times$ smaller than the transverse moments $I_{xx} = 0.0151$ and $I_{zz} = 0.0153\text{ kg}\cdot\text{m}^2$. The spherical joint attaches at local $\mathbf{p}_j = [0, -0.15, 0]$, placing the COM at radial distance $L = 0.15\text{ m}$ along $+Y$.

### Attachment Points

None (`0` attachment points, `0` POIs).

### Joints

| Joint | Type | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{q}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | $\mathbf{q}_j$ (local $j$) | Constraints Removed |
|---|---|---|---|---|---|---|---|---|
| `jnt1` | `spherical` | `ground` | `Pendulum` | $[0, 0, 0]$ | $[-1, 0, 0]$ | $[0, -0.15, 0]$ | $[1, -0.15, 0]$ | 3 |

*(For a spherical joint, only the coincidence anchor points $\mathbf{p}_i$ and $\mathbf{p}_j$ enter the 3 algebraic constraint equations; $\mathbf{q}_i, \mathbf{q}_j$ are unused metadata.)*

### Grübler–Kutzbach DOF Accounting (`sim.validate`)

In spatial 3D quasi-velocity coordinates, each rigid body contributes 6 independent velocity coordinates (3 translational + 3 rotational):

$$
\begin{aligned}
n_{\text{coord}} &= 2 \times 6 = 12, \\
n_{\text{constr}} &= \underbrace{6}_{\text{ground}} + \underbrace{3}_{\text{jnt1 (spherical)}} = 9, \\
\text{DOF} &= 12 - 9 = 3.
\end{aligned}
$$

Verified initial errors: `initial_constraint_error = 0`, `initial_velocity_error = 0`.

---

## 3. Forces, Drivers, Parameters & Control/Analysis Elements

- **Force Elements (1):**
  - `gravity`: type `gravity`, enabled, acceleration $\mathbf{g} = [0, 0, -9.8]\text{ m/s}^2$.
- **Motion Drivers / Spring-Dampers / Colliders / Parameters / Signal Blocks:** None (`0`).

---

## 4. Governing Equations & Mechanics

### Spatial Spherical Constraint

The spherical joint `jnt1` enforces point coincidence in 3D space between ground anchor $\mathbf{s}'_{Pi} = \mathbf{0}$ and pendulum local anchor $\mathbf{s}'_{Pj} = [0, -0.15, 0]^T$:

$$
\mathbf{\Phi}^{s}(\mathbf{r}_j, \mathbf{p}_j) = \mathbf{r}_j + \mathbf{A}(\mathbf{p}_j)\,\mathbf{s}'_{Pj} - \mathbf{r}_i - \mathbf{A}(\mathbf{p}_i)\,\mathbf{s}'_{Pi} = \mathbf{0} \in \mathbb{R}^3,
$$

where $\mathbf{A}(\mathbf{p}_j) \in SO(3)$ is the $3\times 3$ rotation matrix constructed from the unit Euler-parameter quaternion $\mathbf{p}_j = [e_0, e_1, e_2, e_3]^T$ ($\mathbf{p}_j^T\mathbf{p}_j = 1$).

### 3D Newton–Euler Equations in Quasi-Velocities

`msim-core` solves the 3D constrained dynamics using the Newton–Euler equations with body-fixed angular velocity $\boldsymbol{\omega}'_j$ and mass/inertia matrix $\mathbf{M}_j = \text{blkdiag}(m_j\mathbf{I}_3, \mathbf{J}'_j)$:

$$
\begin{aligned}
m_j \ddot{\mathbf{r}}_j + \mathbf{\Phi}_{\mathbf{r}_j}^T \boldsymbol{\lambda} &= m_j \mathbf{g}, \\
\mathbf{J}'_j \dot{\boldsymbol{\omega}}'_j + \tilde{\boldsymbol{\omega}}'_j \mathbf{J}'_j \boldsymbol{\omega}'_j + \mathbf{\Phi}_{\boldsymbol{\pi}'_j}^T \boldsymbol{\lambda} &= \mathbf{0},
\end{aligned}
$$

coupled with the quaternion kinematic map $\dot{\mathbf{p}}_j = \frac{1}{2}\mathbf{L}(\mathbf{p}_j)^T \boldsymbol{\omega}'_j$.

### Symmetry Reduction & Exact Benchmark Check

Because the pendulum starts from rest along $+Y$ with $\mathbf{g} = [0, 0, -9.8]\text{ m/s}^2$ and principal axes aligned with the world frame, the gravity torque acts purely along the $-X$ axis, so $x(t) \equiv 0$, $\omega_y(t) \equiv 0$, and $\omega_z(t) \equiv 0$. The motion reduces to a compound pendulum rotating about $X$ with effective pivot inertia:

$$
I_{Ox} = I_{xx} + m L^2 = 0.0151 + 2.0(0.15)^2 = 0.0601\text{ kg}\cdot\text{m}^2.
$$

From conservation of mechanical energy ($T + V = 0$), the peak angular and linear speeds at bottom dead center ($z = -0.15\text{ m}$) are:

$$
\omega_{x,\max} = \sqrt{\frac{2 m g L}{I_{Ox}}} = \sqrt{\frac{2(2.0)(9.8)(0.15)}{0.0601}} \approx 9.8913\text{ rad/s}, \qquad
v_{y,\max} = L\omega_{x,\max} \approx 1.4837\text{ m/s},
$$

with exact large-angle ($90^\circ$ release) period $T_{\text{exact}} = 4\sqrt{\frac{I_{Ox}}{mgL}}\,K(1/\sqrt{2}) \approx 1.060\text{ s}$ ($\approx 3.77$ full cycles over $4.0\text{ s}$).

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the model:** Choose **File → Open example... → Mechanism Models → Spatial Pendulum**, or run:
   ```bash
   msim-editor --open assets/examples/models/spatial_pendulum.msim
   ```
2. **Notice the Z-up coordinate system:** Check the viewport gizmo and select `gravity` in the **Scene** tree to confirm acceleration `[0, 0, -9.8]`.
3. **Validate & Run:** Click **Validate** (`DOF = 3`, 12 coordinates, 9 constraint equations), then press **F5** to simulate 400 steps ($4.0\text{ s}$).
4. **Inspect 3D kinematics in Plots:**
   - Plot `Pendulum.position.y` and `Pendulum.position.z` to observe the symmetric semicircle of radius $0.15\text{ m}$ in the $Y$-$Z$ plane, while `Pendulum.position.x` stays identically `0`.
   - Plot `Pendulum.velocity.wx` (reaching $\pm 9.8885\text{ rad/s}$) alongside `wy` and `wz` (both identically `0`).

---

## 6. Verified Simulation Results

Headless verification (`msim-editor --headless`) completed **400 / 400 steps** ($4.0\text{ s}$, 401 samples, 115 recorded signals, 0 invalid samples) with final-step constraint residuals of $\max|\mathbf{\Phi}| = 1.8089 \times 10^{-10}$ and $\max|\dot{\mathbf{\Phi}}| = 6.9813 \times 10^{-11}$.

### Energy Summary (`analysis.energy`)

| Quantity | Start ($t = 0\text{ s}$) | End ($t = 4\text{ s}$) | Notes |
|---|---|---|---|
| Kinetic Energy (KE) | $0.0000\text{ J}$ | $2.8530\text{ J}$ | Peak KE $= m g L = 2.94\text{ J}$ at $z = -0.15\text{ m}$ |
| Potential Energy (PE) | $0.0000\text{ J}$ | $-2.8530\text{ J}$ | Reference $z = 0$ at pivot |
| Total Mechanical Energy | $0.0000\text{ J}$ | $2.9802 \times 10^{-9}\text{ J}$ | Conserved to `balance_drift = 1.0913e-09 J` |

### Key Verified Signals (`analysis.signal`)

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `Pendulum.position.x` | m | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 0.0000 |
| `Pendulum.position.y` | m | 0.1500 | 0.0362 | $-0.1500$ | 0.1500 | $-0.0072$ | 0.1221 |
| `Pendulum.position.z` | m | 0.0000 | $-0.1456$ | $-0.1498$ | 0.0000 | $-0.0690$ | 0.0872 |
| `Pendulum.velocity.y` | m/s | 0.0000 | 1.4187 | $-1.4816$ | 1.4816 | $-0.0266$ | 0.7838 |
| `Pendulum.velocity.z` | m/s | 0.0000 | 0.3531 | $-0.9207$ | 0.9207 | $-0.0358$ | 0.6321 |
| `Pendulum.velocity.wx` | rad/s | 0.0000 | 9.7465 | $-9.8884$ | 9.8885 | $-0.3187$ | 6.7127 |
| `Pendulum.velocity.wy` | rad/s | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 0.0000 |
| `Pendulum.velocity.wz` | rad/s | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 0.0000 | 0.0000 |

---

## 7. Experiments to Try

1. **Excite 3D conical & nutating orbits:** Give `Pendulum` an initial transverse velocity `v = [0.6, 0, 0]` and consistent angular velocity `ω = [0, 0, -4.0]` (matching $\mathbf{v} = \boldsymbol{\omega} \times [0, 0.15, 0]$ so `initial_velocity_error = 0`), add a **Trail** on a tip POI, and watch the spherical pendulum trace 3D rosette orbits on the sphere $x^2 + y^2 + z^2 = 0.15^2$!
2. **Demonstrate gyroscopic stabilization (Lagrange heavy top):** Increase $I_{yy}$ to $0.01\text{ kg}\cdot\text{m}^2$ and give `Pendulum` a high axial spin `ω = [0, 40, 0]` while keeping `v = [0, 0, 0]`. Observe how the gyroscopic term $\tilde{\boldsymbol{\omega}}'\mathbf{J}'\boldsymbol{\omega}'$ converts gravity's downward pull into steady horizontal precession instead of a vertical drop.
3. **Compare Y-up vs. Z-up spherical pendulums:** Open [Spherical Joint](../joints/spherical_joint.md) (which runs in Y-up with nonzero initial conical velocity) and compare the inertia, joint axes, and 3D rosette path.

---

**Related Examples:** [Spherical Joint](../joints/spherical_joint.md) · [Dynamic Pendulum](dynpend.md) · [Distance Joint](../joints/distance_joint.md) · [Quarter Car Suspension](quarter_car.md) · [Back to Catalog](../index.md)
