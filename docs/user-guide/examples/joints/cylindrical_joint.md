# Cylindrical Joint (`cylindrical_joint.msim`)

A two-degree-of-freedom (2-DOF) spatial demonstration in which a sliding collar simultaneously oscillates vertically along a central guide column under gravity and an axial return spring while spinning freely about the column axis.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/joints/cylindrical_joint.msim` |
| **Category** | Joints (`joint`, `cylindrical`, `spatial`, `spring-damper`) |
| **Mode & Up-Axis** | Spatial (3D), Y-up |
| **Analysis Type** | Dynamic (fixed-step RK4 DAE) |
| **Verified Entities** | 2 bodies (1 ground, 1 moving), 1 joint, 1 linear spring-damper, 1 force element (5 entities total) |
| **Coordinates / Constraints / DOF** | 12 coordinates, 10 constraint equations, **2 DOF** |
| **Duration & Step Size** | $t_{\text{end}} = 3.5\text{ s}$, $\Delta t = 0.005\text{ s}$ (700 steps, 701 samples) |
| **Gravity** | `settings.gravity = [0, 0, 0]`; `gravity` force entity $[0, -9.81, 0]\text{ m/s}^2$ |
| **Baumgarte Stabilization** | Enabled: $\alpha = 1$, $\beta = 1$ (`kinematic_tolerance = 0.0001`) |
| **Units** | `mks` (`m`, `s`, `N`, angle display: `degrees`) |
| **Joint Highlighted** | `column_sleeve` — Spatial **Cylindrical** (`cylindrical`), removes 2 transverse translations + 2 tilts, leaves 1 axial translation + 1 axial rotation |

---

## 1. Physical Overview & Joint Purpose

A **cylindrical joint** combines the motions of a revolute joint and a prismatic joint along a shared 3D axis—exactly like a hydraulic piston rod or a rotating sleeve bearing sliding on a smooth shaft. In spatial (3D) mechanics:

- **Motions removed (4 DOF):** Both transverse translations perpendicular to the axis ($x, z$ here), and both tilting rotations perpendicular to the axis ($\theta_x, \theta_z$ here).
- **Motions allowed (2 DOF):** Independent linear sliding along the shared axis ($y$) and continuous rotation about that same axis ($\theta_y$).

In `cylindrical_joint.msim`, `collar` fits around a vertical stationary shaft (`ground`) along the global $+Y$ axis. At $t = 0$, the collar is held at $y_0 = +0.25\text{ m}$ (compressing an overhead `axial_spring`) and given an initial axial spin of $\omega'_y = 5.0\text{ rad/s}$. Because the cylindrical joint is frictionless and the spring attaches directly on the axis, the two allowed DOFs decouple cleanly: the collar bounces vertically with damped harmonic motion while maintaining an exact constant spin rate of $5.0\text{ rad/s}$.

> **Underlying Theory:** For the exact composition of `msim::spatial::cylindrical<T>` (`msim-core/include/msim/3D/constraints/cylindrical.h`) from two `perpendicular2Rows` and two `perpendicular1Rows` primitives using `perpendicularPair`, see [Lecture 3: Spatial Constraint Primitives & Joints (§2.3, §2.4 & §3.4 Cylindrical Joint)](../../../technical/msim-core/03-spatial-constraints.md).

---

## 2. Model Anatomy (Bodies, Attachment Points & Joints)

### Rigid Bodies

| Body Name | Ground | Mass $m$ (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Position $[x, y, z]$ (m) | Initial Orientation Quat $[w, x, y, z]$ | Initial Velocity $\mathbf{v}$ (m/s) / $\boldsymbol{\omega}'$ (rad/s) | Gravity | Visual Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | `1` | `[1, 1, 1]` | `[0, 0, 0]` | `[1, 0, 0, 0]` ($0^\circ$, identity) | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega}' = [0, 0, 0]$ | Yes | `meshes/cylindrical_column.glb` |
| `collar` | No | `1.5` | `[0.04, 0.06, 0.04]` | `[0, 0.25, 0]` | `[1, 0, 0, 0]` ($0^\circ$, identity) | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega}' = [0, 5, 0]$ | Yes | `meshes/cylindrical_collar.glb` |

### Attachment Points

This model defines **0** separate `AttachmentPoint` child entities; joint and spring anchors are specified directly as local body vectors.

### Kinematic Joints

| Joint Name | Type | Base Body (`body_i`) | Follower Body (`body_j`) | `pi` (local $i$, m) | `qi` (local $i$, m) | `pj` (local $j$, m) | `qj` (local $j$, m) | Length | Constraints Removed |
|---|---|---|---|---|---|---|---|---|---|
| `column_sleeve` | `cylindrical` | `ground` | `collar` | `[0, 0, 0]` | `[0, 1, 0]` | `[0, 0, 0]` | `[0, 1, 0]` | `0` | **4** ($x, z$ trans; $\theta_x, \theta_z$ tilt) |

*Assembly check at $t = 0$:* Both body axis vectors are $\mathbf{s}_i = \mathbf{P}_i - \mathbf{Q}_i = [0, -1, 0]^T$ and $\mathbf{s}_j = \mathbf{P}_j - \mathbf{Q}_j = [0, -1, 0]^T$, which are strictly parallel, and the connecting vector $\mathbf{d}_{ij} = [0, 0.25, 0]^T$ is strictly collinear with $\mathbf{s}_i$. Both initial position and velocity residuals are identically zero (`0`).

### Mechanism Topology

```mermaid
flowchart LR
    G["ground (Ground)\nFixed 6 eqs\nVertical column along Y"] ---|"column_sleeve (Cylindrical)\n4 eqs | Axis: Y\nAllows Y slide + Ry spin (2 DOF)"| C["collar (Moving)\nm=1.5 kg, I=[0.04, 0.06, 0.04]\nStart: y=0.25 m, wy=5 rad/s"]
    G -.-|"axial_spring (Spring-Damper)\nk=45 N/m, c=0.6 N*s/m, l0=0.55 m\npi=[0, 0.65, 0], pj=[0, 0, 0]"| C
    F["gravity (Force)\na = [0, -9.81, 0] m/s^2"] -.->|"Acts along -Y"| C
```

### Degrees-of-Freedom Accounting (`sim.validate`)

| Term | Formula | Count |
|---|---|---|
| Total generalized coordinates $n_c$ | $6 \times 2\text{ bodies}$ (3 trans + 3 rot each) | **12** |
| Ground constraint equations | 1 spatial `fixed` lock on `ground` | **6** |
| Joint constraint equations | 1 spatial `cylindrical` (`column_sleeve`) | **4** |
| Driver constraint equations | 0 drivers | **0** |
| Total constraint equations $n_m$ | $6 + 4 + 0$ | **10** |
| **Net Degrees of Freedom** | $\text{DOF} = n_c - n_m = 12 - 10$ | **2** |

---

## 3. Forces, Springs & Supporting Elements

### Linear Spring-Damper

| Name | Body $i$ | Body $j$ | `pi` (local $i$, m) | `pj` (local $j$, m) | Stiffness $k$ (N/m) | Damping $c$ ($\text{N}\cdot\text{s/m}$) | Free Length $l_0$ (m) | Actuator Force (N) | Enabled |
|---|---|---|---|---|---|---|---|---|---|
| `axial_spring` | `ground` | `collar` | `[0, 0.65, 0]` | `[0, 0, 0]` | `45` | `0.6` | `0.55` | `0` | Yes |

At $t = 0$, the collar is at $y_0 = 0.25\text{ m}$ below the upper mount at $y = 0.65\text{ m}$, so the initial spring length is $l(0) = 0.40\text{ m}$ — **compressed** by $0.15\text{ m}$ relative to $l_0 = 0.55\text{ m}$. This stores $U_e(0) = \frac{1}{2}(45)(0.15)^2 = 0.50625\text{ J}$ and initially pushes the collar downward with $+6.75\text{ N}$ (adding to gravity).

### Force Elements & Visuals

- **Gravity Force (`gravity`):** `type = gravity`, `enabled = true`, acceleration $[0, -9.81, 0]\text{ m/s}^2$. Applies downward weight $W = 1.5 \times 9.81 = 14.715\text{ N}$ directly along the free sliding axis.
- **Visual Meshes:** `ground` uses `meshes/cylindrical_column.glb`; `collar` uses `meshes/cylindrical_collar.glb`.
- **Drivers / Colliders / Sensors / Signal Blocks:** None (0 each).

---

## 4. Constraint Equations & Mechanics

### Exact Spatial Cylindrical Constraints (`msim::spatial::cylindrical`)

Given axis vectors $\mathbf{s}_i = \mathbf{P}_i - \mathbf{Q}_i$ and $\mathbf{s}_j = \mathbf{P}_j - \mathbf{Q}_j$, `cylindrical.h` constructs two mutually orthogonal unit vectors $(\mathbf{w}_i, \mathbf{v}_i) = \texttt{perpendicularPair}(\mathbf{s}_i)$ perpendicular to $\mathbf{s}_i$ (here spanning the horizontal $X$–$Z$ plane), defines the connecting vector $\mathbf{d}_{ij} = \mathbf{R}_j + \mathbf{A}_j\mathbf{P}_j - \mathbf{R}_i - \mathbf{A}_i\mathbf{P}_i$, and enforces 4 scalar dot-product equations:

$$
\mathbf{\Phi}^{\text{cyl}} = \begin{bmatrix}
(\mathbf{A}_i\mathbf{w}_i)^T \mathbf{d}_{ij} \\
(\mathbf{A}_i\mathbf{v}_i)^T \mathbf{d}_{ij} \\
(\mathbf{A}_i\mathbf{w}_i)^T (\mathbf{A}_j\mathbf{s}_j) \\
(\mathbf{A}_i\mathbf{v}_i)^T (\mathbf{A}_j\mathbf{s}_j)
\end{bmatrix} = \mathbf{0}
$$

- **Rows 0–1 (`perpendicular2Rows`):** Keep $\mathbf{d}_{ij}$ collinear with $\mathbf{s}_i$, locking $x_{\text{collar}}(t) = 0$ and $z_{\text{collar}}(t) = 0$.
- **Rows 2–3 (`perpendicular1Rows`):** Keep $\mathbf{s}_j$ parallel to $\mathbf{s}_i$, locking $\omega'_x(t) = 0$ and $\omega'_z(t) = 0$.

### Resulting Decoupled 2-DOF Dynamics

1. **Free Axial Rotation ($\theta_y$):** Zero external or constraint torque acts about $+Y$, so:
   $$
   I_{yy}\dot{\omega}'_y = 0 \implies \omega'_y(t) \equiv 5.0\text{ rad/s}, \qquad
   T_{\text{rot}} = \frac{1}{2} I_{yy} {\omega'_y}^2 = \frac{1}{2}(0.06)(5^2) = 0.75\text{ J}
   $$
   Over $3.5\text{ s}$, the collar completes $5.0 \times 3.5 / (2\pi) \approx 2.785$ smooth revolutions while its rotational kinetic energy stays fixed at $0.75\text{ J}$.

2. **Damped Axial Translation ($y$):** With $l(y) = 0.65 - y$ ($y < 0.65\text{ m}$), the vertical equation of motion is:
   $$
   m\ddot{y} + c\dot{y} + k\left(y - (0.65 - l_0)\right) = -m g \implies 1.5\ddot{y} + 0.6\dot{y} + 45(y - 0.10) = -14.715
   $$
   - **Static equilibrium height:** $y_{\text{eq}} = 0.10 - \frac{14.715}{45} = -0.227\text{ m}$ (where spring length is $0.877\text{ m}$ and tension equals weight $-14.715\text{ N}$).
   - **Natural frequency & damping ratio:** $\omega_n = \sqrt{45 / 1.5} = \sqrt{30} \approx 5.4772\text{ rad/s}$, $\zeta = \frac{0.6}{2\sqrt{67.5}} \approx 0.03651$, damped period $T_d \approx 1.148\text{ s}$.
   - **Initial amplitude about equilibrium:** $A_0 = y_0 - y_{\text{eq}} = 0.25 - (-0.227) = +0.477\text{ m}$, sending the collar down to $y_{\min} \approx -0.6523\text{ m}$ on the first half-cycle ($l_{\max} = 1.3023\text{ m}$, peak tensile force $-33.90\text{ N}$).

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Model:** Choose **File > Open** and load `assets/examples/joints/cylindrical_joint.msim`.
2. **Inspect the Cylindrical Sleeve & Spring:**
   - Select `column_sleeve` in **Model > Joints** to inspect `type = cylindrical` and the collinear $+Y$ axis points `pi = [0, 0, 0]`, `qi = [0, 1, 0]` on `ground` and `pj = [0, 0, 0]`, `qj = [0, 1, 0]` on `collar`.
   - Toggle Viewport display to **Shapes and wires** to see the **cylinder-on-a-rod** cylindrical joint glyph alongside `axial_spring`.
3. **Validate & Run:** Check **Model > Validate** (`2 DOF`, 10 constraints on 12 coordinates, `initial_constraint_error = 0`), then press **F5** to simulate $3.5\text{ s}$ (700 steps).
4. **Inspect Simultaneous Sliding & Spinning:**
   - Watch the collar mesh spin smoothly about the column while oscillating vertically past the static equilibrium level $y_{\text{eq}} = -0.227\text{ m}$.
   - Open **Plot 1** and plot `collar.position.y`, `collar.velocity.y`, and `collar.velocity.wy` together: notice `y` decays smoothly toward `-0.227 m` while `wy` remains an exact horizontal line at `5.0 rad/s`.
   - Plot `collar.position.x`, `collar.position.z`, `collar.velocity.wx`, and `collar.velocity.wz` to verify exact zero transverse motion and tilt.

---

## 6. Verified Simulation Results

Results verified by running `assets/examples/joints/cylindrical_joint.msim` headlessly through `msim-editor`:

- **Validation:** `valid = true`, 0 errors, 0 warnings, `initial_constraint_error = 0`, `initial_velocity_error = 0`.
- **Run Summary:** `state = finished`, `700 / 700` steps (`final_time = 3.5 s`, `701` samples, `0` invalid samples, `123` recorded signals).
- **Final-Step Constraint Compliance:** Max position residual $= 0$, max velocity residual $= 0$ (exact machine zero).
- **Energy Balance (`analysis.energy`):**
  - Kinetic Energy: $0.75 \to 0.8661\text{ J}$ | Potential Energy: $3.6787 \to 0.0199\text{ J}$ | Elastic Energy: $0.5063 \to 0.219\text{ J}$
  - Total Mechanical Energy: $4.935 \to 1.105\text{ J}$ | Dissipated Energy: $0 \to 3.83\text{ J}$ | `balance_drift = 4.2648e-05 J`

### Key Recorded Signals

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `collar.position.x` | `length` (m) | `0` | `0` | `0` | `0` | `0` | `0` |
| `collar.position.y` | `length` (m) | `0.25` | `0.0014` | `-0.6523` | `0.25` | `-0.2218` | `0.3336` |
| `collar.position.z` | `length` (m) | `0` | `0` | `0` | `0` | `0` | `0` |
| `collar.velocity.x` | `velocity` (m/s) | `0` | `0` | `0` | `0` | `0` | `0` |
| `collar.velocity.y` | `velocity` (m/s) | `0` | `-0.3935` | `-2.4702` | `2.2023` | `-0.0712` | `1.3496` |
| `collar.velocity.z` | `velocity` (m/s) | `0` | `0` | `0` | `0` | `0` | `0` |
| `collar.velocity.wx` | `angular_velocity` (rad/s) | `0` | `0` | `0` | `0` | `0` | `0` |
| `collar.velocity.wy` | `angular_velocity` (rad/s) | `5` | `5` | `5` | `5` | `5` | `5` |
| `collar.velocity.wz` | `angular_velocity` (rad/s) | `0` | `0` | `0` | `0` | `0` | `0` |
| `axial_spring.spring_damper.length` | `length` (m) | `0.4` | `0.6486` | `0.4` | `1.3023` | `0.8718` | `0.9067` |
| `axial_spring.spring_damper.force` | `force` (N) | `6.75` | `-4.6753` | `-33.9032` | `6.75` | `-14.5241` | `18.3291` |

---

## 7. Experiments to Try

1. **Lock the Spin by Switching to Spatial Prismatic:** Select `column_sleeve`, change `type` from `cylindrical` to `prismatic`, and set `collar`'s initial `angular_velocity` to `[0, 0, 0]`. Confirm via **Model > Validate** that DOF drops from **2** to **1** (5 constraint equations instead of 4), while the vertical oscillation remains identical!
2. **Couple Spin and Slide with an Off-Axis Spring:** Move `axial_spring`'s `pi` to `[0.15, 0.65, 0]` and `pj` to `[0.15, 0, 0]` (radially offset from the column axis). Now the spring wraps slightly as the collar rotates, generating a restoring twisting torque that couples the rotational and vertical DOFs into a torsional-axial pendulum!
3. **Add Viscous Rotational Spin-Down:** Attach a **Torsional Spring-Damper** (`Force` with `type = torsional_spring_damper`) between `ground` and `collar` along axis `[0, 1, 0]` with $k_\theta = 0$ and $c_\theta = 0.05\text{ N}\cdot\text{m}\cdot\text{s/rad}$. Plot `collar.velocity.wy` to observe exponential spin decay with time constant $\tau = I_{yy}/c_\theta = 1.2\text{ s}$ while the vertical bounce continues independently.

---

**Related Pages:** [Previous Joint: Spherical Joint](spherical_joint.md) | [Example Library Catalog](../index.md) | [Next Joint: Distance Joint](distance_joint.md)
