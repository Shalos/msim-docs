# Universal Joint (`universal_joint.msim`)

A single-degree-of-freedom (1-DOF) spatial Cardan / Hooke driveline demonstrating a **universal joint** transmitting continuous rotation between two rigid shafts bent at a $30^\circ$ angle, showcasing the classic non-constant-velocity (Cardan) angular-speed fluctuation and non-redundant bearing support.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/joints/universal_joint.msim` |
| **Category** | Joints (`joint`, `universal`, `spatial`, `cardan`) |
| **Mode & Up-Axis** | Spatial (3D), Y-up (zero-gravity) |
| **Analysis Type** | Dynamic (fixed-step RK4 DAE) |
| **Verified Entities** | 3 bodies (1 ground, 2 moving), 4 joints, 0 forces, 0 springs (7 entities total) |
| **Coordinates / Constraints / DOF** | 18 coordinates, 17 constraint equations, **1 DOF** |
| **Duration & Step Size** | $t_{\text{end}} = 4.0\text{ s}$, $\Delta t = 0.01\text{ s}$ (400 steps, 401 samples) |
| **Gravity** | Disabled (`settings.gravity = [0, 0, 0]`; `gravity = false` on both shafts) |
| **Baumgarte Stabilization** | Enabled: $\alpha = 1$, $\beta = 1$ (`kinematic_tolerance = 0.0001`) |
| **Units** | `mks` (`m`, `s`, `N`, angle display: `degrees`) |
| **Joint Highlighted** | `jnt2` — Spatial **Universal** (`universal`), removes 3 translations + 1 cross-orthogonality rotation (4 eqs), leaves 2 rotational DOFs |

---

## 1. Physical Overview & Joint Purpose

A **universal (Hooke / Cardan) joint** connects two intersecting shafts through a rigid cross spider whose two yoke pins meet at a common center and remain permanently perpendicular to each other. In spatial (3D) mechanics:

- **Motions removed (4 DOF):** All 3 relative translations at the cross center (point coincidence), plus 1 relative rotation enforcing orthogonality between yoke axis $\mathbf{s}_i$ on body $i$ and yoke axis $\mathbf{s}_j$ on body $j$ (preventing independent axial twist across the joint).
- **Motions allowed (2 DOF):** Two independent bending (articulation) rotations about the two perpendicular cross-pin axes.

In `universal_joint.msim`, `shaft1` spins about the horizontal $+X$ axis and drives `shaft2`, whose spin axis is inclined upward by $\beta = 30^\circ$ in the X–Y plane, with zero gravity and zero external torque (free-wheeling inertia-coupled driveline). As the driveline rotates, the universal joint produces the famous twice-per-revolution **Cardan velocity fluctuation**: because total kinetic energy is strictly conserved and the velocity ratio $r(\theta_1) = \omega_2 / \omega_1$ oscillates between $\cos 30^\circ \approx 0.8660$ and $1/\cos 30^\circ \approx 1.1547$, both shafts exchange kinetic energy periodically while keeping total mechanical energy constant to $10^{-13}\text{ J}$!

> **Underlying Theory:** For the exact 4-row composition of `msim::spatial::universal<T>` (`msim-core/include/msim/3D/constraints/universal.h`) from `sphericalRows` (3 eqs) + `perpendicular1Rows` (1 eq), see [Lecture 3: Spatial Constraint Primitives & Joints (§3.7 Universal Joint)](../../../technical/msim-core/03-spatial-constraints.md).

---

## 2. Model Anatomy (Bodies, Attachment Points & Joints)

### Rigid Bodies

| Body Name | Ground | Mass $m$ (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Position $[x, y, z]$ (m) | Initial Orientation Quat $[w, x, y, z]$ | Initial Velocity $\mathbf{v}$ (m/s) / $\boldsymbol{\omega}'$ (rad/s) | Gravity | Visual Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | `1` | `[1, 1, 1]` | `[0, 0, 0]` | `[1, 0, 0, 0]` ($0^\circ$, identity) | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega}' = [0, 0, 0]$ | Yes | `meshes/cardan_ground.glb` |
| `shaft1` | No | `1` | `[0.01, 0.1, 0.1]` | `[-0.5, 0, 0]` | `[1, 0, 0, 0]` ($0^\circ$, identity) | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega}' = [5, 0, 0]$ | No | `meshes/cardan_shaft1.glb` |
| `shaft2` | No | `1` | `[0.02, 0.1, 0.1]` | `[0.433, 0.25, 0]` | `[0.9659, 0, 0, 0.2588]` ($30.00^\circ$ about $[0, 0, 1]$) | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega}' = [4.33, 0, 0]$ | No | `meshes/cardan_shaft2.glb` |

### Attachment Points

This model defines **0** separate `AttachmentPoint` child entities; all four joints specify local anchor and axis points directly.

### Kinematic Joints

| Joint Name | Type | Base Body (`body_i`) | Follower Body (`body_j`) | `pi` (local $i$, m) | `qi` (local $i$, m) | `pj` (local $j$, m) | `qj` (local $j$, m) | Length (m) | Constraints Removed |
|---|---|---|---|---|---|---|---|---|---|
| `jnt1` | `revolute` | `ground` | `shaft1` | `[-1, 0, 0]` | `[-2, 0, 0]` | `[-0.5, 0, 0]` | `[-1.5, 0, 0]` | `0` | **5** (fixes input shaft axis along $+X$) |
| `jnt2` | `universal` | `shaft1` | `shaft2` | `[0.5, 0, 0]` | `[0.5, 0, -1]` | `[-0.5, 0, 0]` | `[-0.5, -1, 0]` | `0` | **4** (coincident cross at origin + $\mathbf{s}_1 \perp \mathbf{s}_2$) |
| `jnt3` | `distance` | `ground` | `shaft2` | `[0.866, 0.5, -1]` | `[0, 0, 0]` | `[0.5, 0, 0]` | `[0, 0, 0]` | `1` | **1** (holds output tip against $Z$ motion) |
| `jnt4` | `distance` | `ground` | `shaft2` | `[0.366, 1.366, 0]` | `[0, 0, 0]` | `[0.5, 0, 0]` | `[0, 0, 0]` | `1` | **1** (holds output tip against in-plane normal motion) |

> **Why Are Two `distance` Joints Used Instead of a Second `revolute` Joint on `shaft2`?**
> This is an essential 3D multibody modeling technique to **avoid redundant constraints**! If `shaft2` were mounted to `ground` with a second spatial `revolute` joint (5 eqs), total constraints would jump to $6 + 5 + 4 + 5 = 20$ for only $18$ coordinates—making the Jacobian $\mathbf{C}_q$ rank-deficient (over-constrained by 3 equations, since the cross center at $[0,0,0]$ already constrains `shaft2`'s axial and inner-end position!). Instead, holding `shaft2`'s outer tip (at world $[\cos 30^\circ, \sin 30^\circ, 0] = [0.8660, 0.5, 0]$) with two orthogonal $1\text{ m}$ `distance` rods (`jnt3` along $-Z$ and `jnt4` perpendicular to the shaft in the X–Y plane) removes **exactly 2** transverse DOFs—yielding an exact, full-rank, **1-DOF** driveline!

*Assembly & velocity check at $t = 0$:*
- **Cross center (`jnt2`):** On `shaft1`, $[-0.5, 0, 0] + [0.5, 0, 0] = [0, 0, 0]$. On `shaft2`, $[0.5\cos 30^\circ, 0.5\sin 30^\circ, 0] + \mathbf{A}(30^\circ)[-0.5, 0, 0]^T = [0, 0, 0]$.
- **Yoke axes (`jnt2`):** $\mathbf{s}_1 = \mathbf{P}_i - \mathbf{Q}_i = [0, 0, 1]^T$ (world $+Z$) and $\mathbf{s}_2 = \mathbf{P}_j - \mathbf{Q}_j = [0, 1, 0]^T$ (world $[-\sin 30^\circ, \cos 30^\circ, 0]^T$), strictly perpendicular ($\mathbf{s}_1 \cdot \mathbf{s}_2 = 0$, `initial_constraint_error = 1.1102e-16`).
- **Velocity ratio at $\theta_1 = 0$:** $\omega_{2,0} = \omega_{1,0}\cos 30^\circ = 5.0 \times 0.866025 = 4.3301\text{ rad/s}$ (`initial_velocity_error = 0`).

### Mechanism Topology

```mermaid
flowchart LR
    G["ground (Ground)\nFixed 6 eqs\nBearing pedestal"] ---|"jnt1 (Revolute)\n5 eqs | +X axis"| S1["shaft1 (Input)\nIxx=0.01 kg*m^2\nStart: wx=5.0 rad/s"]
    S1 ---|"jnt2 (Universal)\n4 eqs | Cross at (0,0,0)\ns1=[0,0,1], s2=[0,1,0]"| S2["shaft2 (Output, 30 deg)\nIxx=0.02 kg*m^2\nStart: wx=4.3301 rad/s"]
    G ---|"jnt3 (Distance, 1 eq, L=1 m)\nLateral Z support"| S2
    G ---|"jnt4 (Distance, 1 eq, L=1 m)\nIn-plane normal support"| S2
```

### Degrees-of-Freedom Accounting (`sim.validate`)

| Term | Formula | Count |
|---|---|---|
| Total generalized coordinates $n_c$ | $6 \times 3\text{ bodies}$ (3 trans + 3 rot each) | **18** |
| Ground constraint equations | 1 spatial `fixed` lock on `ground` | **6** |
| Joint constraint equations | `jnt1` (5) + `jnt2` (4) + `jnt3` (1) + `jnt4` (1) | **11** |
| Driver constraint equations | 0 drivers | **0** |
| Total constraint equations $n_m$ | $6 + 11 + 0$ | **17** |
| **Net Degrees of Freedom** | $\text{DOF} = n_c - n_m = 18 - 17$ | **1** |

---

## 3. Forces, Springs & Supporting Elements

- **Force Elements / Spring-Dampers / Drivers / Colliders / Sensors / Signal Blocks:** None (0 each). Gravity is intentionally disabled so the pure inertial energy exchange of the Hooke/Cardan joint can be observed cleanly without gravitational torque modulation.
- **Visual Meshes:** `ground` (`meshes/cardan_ground.glb`), `shaft1` (`meshes/cardan_shaft1.glb`), and `shaft2` (`meshes/cardan_shaft2.glb`).

---

## 4. Constraint Equations & Mechanics

### Exact Spatial Universal Constraint (`msim::spatial::universal`)

With cross center $(\mathbf{P}_i, \mathbf{P}_j)$ and yoke-pin vectors $\mathbf{s}_i = \mathbf{P}_i - \mathbf{Q}_i$ on `shaft1` and $\mathbf{s}_j = \mathbf{P}_j - \mathbf{Q}_j$ on `shaft2`, `universal.h` assembles 4 scalar equations:

$$
\mathbf{\Phi}^{\text{uni}} = \begin{bmatrix}
\mathbf{R}_i + \mathbf{A}_i\mathbf{P}_i - \mathbf{R}_j - \mathbf{A}_j\mathbf{P}_j \\
(\mathbf{A}_i\mathbf{s}_i)^T (\mathbf{A}_j\mathbf{s}_j)
\end{bmatrix} = \mathbf{0} \in \mathbb{R}^4
$$

- **Rows 0–2 (`sphericalRows`):** Pin the two yoke centers permanently together at the origin.
- **Row 3 (`perpendicular1Rows`):** Keep the two rotating yoke pins strictly perpendicular at every instant, transmitting rotational torque across the $30^\circ$ bend.

### Exact Cardan Kinematics & Free-Wheeling Speed Extrema

Let $\theta_1$ and $\theta_2$ be the spin angles of `shaft1` and `shaft2` about their respective local $+X$ axes, with bend angle $\beta = 30^\circ$ ($\cos\beta = \sqrt{3}/2$). Expanding $(\mathbf{A}_1\mathbf{s}_1)^T(\mathbf{A}_2\mathbf{s}_2) = 0$ yields the classical Hooke/Cardan angle and velocity-ratio laws:

$$
\tan\theta_2 = \cos\beta\,\tan\theta_1 \implies r(\theta_1) \equiv \frac{\omega_2}{\omega_1} = \frac{\cos\beta}{1 - \sin^2\beta\sin^2\theta_1}
$$

Because this driveline coasts freely with zero external forces or torques, total rotational kinetic energy is strictly conserved:

$$
T = \frac{1}{2} I_{1,xx}\,\omega_1^2 + \frac{1}{2} I_{2,xx}\,\omega_2^2 = \frac{1}{2}\left(I_{1,xx} + I_{2,xx}\,r(\theta_1)^2\right)\omega_1^2 = T_0
$$

Substituting $I_{1,xx} = 0.01\text{ kg}\cdot\text{m}^2$, $I_{2,xx} = 0.02\text{ kg}\cdot\text{m}^2$, $\omega_{1,0} = 5.0\text{ rad/s}$, and $\omega_{2,0} = 5\cos 30^\circ \approx 4.3301\text{ rad/s}$ gives $T_0 = 0.125 + 0.1875 = 0.3125\text{ J}$, predicting exact analytical speed bounds twice per shaft revolution:

- **At $\theta_1 = 0, \pi, 2\pi, \dots$ ($r_{\min} = \cos 30^\circ = \sqrt{3}/2$):**
  $$
  I_{\text{eff}} = 0.01 + 0.02\left(\tfrac{3}{4}\right) = 0.025\text{ kg}\cdot\text{m}^2 \implies \omega_{1,\max} = 5.0000\text{ rad/s}, \quad \omega_{2,\min} = 4.3301\text{ rad/s}
  $$
- **At $\theta_1 = \pi/2, 3\pi/2, \dots$ ($r_{\max} = 1/\cos 30^\circ = 2/\sqrt{3}$):**
  $$
  I_{\text{eff}} = 0.01 + 0.02\left(\tfrac{4}{3}\right) = 0.03667\text{ kg}\cdot\text{m}^2 \implies \omega_{1,\min} = \sqrt{\frac{0.625}{0.03667}} = 4.1286\text{ rad/s}, \quad \omega_{2,\max} = \omega_{1,\min}\frac{2}{\sqrt{3}} = 4.7673\text{ rad/s}
  $$

Notice how both shafts pulsate out of phase at twice the rotational frequency ($2\omega$), transferring kinetic energy back and forth through the cross spider!

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Model:** Choose **File > Open** and load `assets/examples/joints/universal_joint.msim`.
2. **Inspect the Cross Spider & Non-Redundant Supports:**
   - Select `jnt2` in **Model > Joints** to inspect `type = universal`, `pi = [0.5, 0, 0]`, `qi = [0.5, 0, -1]` (yoke pin along $+Z$ on `shaft1`), and `pj = [-0.5, 0, 0]`, `qj = [-0.5, -1, 0]` (yoke pin along $+Y$ on `shaft2`).
   - Switch Viewport display to **Shapes and wires** to see the **Cardan cross** glyph at the origin, the revolute bearing on `shaft1`, and the two perpendicular distance-rod glyphs (`jnt3`, `jnt4`) supporting the tip of `shaft2`.
3. **Validate & Run:** Check **Model > Validate** (`1 DOF`, 17 constraints on 18 coordinates, `initial_constraint_error = 1.1102e-16`), then press **F5** to integrate 400 steps ($4.0\text{ s}$).
4. **Visualize the Twice-Per-Revolution Speed Fluctuation:**
   - Open **Plot 1** and plot `shaft1.velocity.wx` and `shaft2.velocity.wx` on the same axes. Watch the two curves oscillate cleanly out of phase between `[4.1286, 5.0000]` and `[4.3301, 4.7673]` rad/s!
   - Plot the derived expression `{shaft2.velocity.wx} / {shaft1.velocity.wx}` to verify the exact Cardan transmission ratio sweeping smoothly between $\cos 30^\circ = 0.8660$ and $1/\cos 30^\circ = 1.1547$.
   - Open **Matrices** to inspect the $17\times 18$ Jacobian $\mathbf{C}_q$ and confirm full row rank (`17`) with zero redundant constraints.

---

## 6. Verified Simulation Results

Results verified by running `assets/examples/joints/universal_joint.msim` headlessly through `msim-editor`:

- **Validation:** `valid = true`, 0 errors, 0 warnings, `initial_constraint_error = 1.1102e-16`, `initial_velocity_error = 0`.
- **Run Summary:** `state = finished`, `400 / 400` steps (`final_time = 4.0 s`, `401` samples, `0` invalid samples, `206` recorded signals).
- **Final-Step Constraint Compliance:** Max position residual $= 5.9721 \times 10^{-12}$, max velocity residual $= 6.5410 \times 10^{-13}$.
- **Energy Balance (`analysis.energy`):**
  - Kinetic Energy: $0.3125 \to 0.3125\text{ J}$ | Potential Energy: $0\text{ J}$ | Elastic: $0\text{ J}$
  - Total Mechanical Energy: $0.3125 \to 0.3125\text{ J}$ | Dissipated: $0\text{ J}$ | `balance_drift = 3.6449e-13 J`

### Key Recorded Signals

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `shaft1.position.x` | `length` (m) | `-0.5` | `-0.5` | `-0.5` | `-0.5` | `-0.5` | `0.5` |
| `shaft1.position.y` | `length` (m) | `0` | `-9.1142e-34` | `-9.1142e-34` | `0` | `-5.1571e-34` | `5.9818e-34` |
| `shaft1.position.z` | `length` (m) | `0` | `-4.3394e-36` | `-3.2840e-35` | `3.6327e-35` | `4.5821e-36` | `1.7878e-35` |
| `shaft1.velocity.wx` | `angular_velocity` (rad/s) | `5` | `4.7031` | `4.1286` | `5` | `4.5486` | `4.5589` |
| `shaft2.position.x` | `length` (m) | `0.433` | `0.433` | `0.433` | `0.433` | `0.433` | `0.433` |
| `shaft2.position.y` | `length` (m) | `0.25` | `0.25` | `0.25` | `0.25` | `0.25` | `0.25` |
| `shaft2.position.z` | `length` (m) | `0` | `-1.4792e-12` | `-1.4792e-12` | `0` | `-8.5835e-13` | `9.8525e-13` |
| `shaft2.velocity.wx` | `angular_velocity` (rad/s) | `4.3301` | `4.4934` | `4.3301` | `4.7673` | `4.5645` | `4.5671` |

Every single speed extremum (`shaft1.velocity.wx` in `[4.1286, 5.0000]` and `shaft2.velocity.wx` in `[4.3301, 4.7673]`) matches the closed-form energy + Cardan kinematics derivation to all five significant digits, with energy balance drift below $4 \times 10^{-13}\text{ J}$!

---

## 7. Experiments to Try

1. **Drive `shaft1` at Constant Speed (Observe Pure Output Ripple):** Increase `shaft1`'s axial inertia $I_{xx}$ from `0.01` to `10.0 kg*m^2` (acting as a massive flywheel). Re-run and observe `shaft1.velocity.wx` stay virtually flat at `5.0 rad/s` while `shaft2.velocity.wx` sweeps the full kinematic Cardan band from $5\cos 30^\circ = 4.3301\text{ rad/s}$ up to $5/\cos 30^\circ = 5.7735\text{ rad/s}$!
2. **Test a Steeper Bend Angle ($\beta = 45^\circ$):** Rotate `shaft2` to $45^\circ$ about $+Z$ (`position = [0.3536, 0.3536, 0]`, `quat = [0.9239, 0, 0, 0.3827]`, `wx = 5*cos(45 deg) = 3.5355 rad/s`), move `jnt3`/`jnt4` ground anchors to `[0.7071, 0.7071, -1]` and `[0, 1.4142, 0]`, and re-run to watch the speed ratio swing dramatically between $0.7071$ and $1.4142$ (a 2:1 speed ratio every quarter turn!).
3. **Inspect the Built-In Cardan Shaft Model & Double-Cardan Phasing:** Compare this joint showcase with the companion [Cardan Shaft](../models/cardan_shaft.md) mechanism model, and explore why automotive driveshafts pair **two** identically phased universal joints in a Z- or W-layout so the second joint's velocity ripple exactly cancels the first.

---

**Related Pages:** [Previous Joint: Distance Joint](distance_joint.md) | [Example Library Catalog](../index.md) | [Cardan Shaft Model](../models/cardan_shaft.md)
