# Fixed Joint (`fixed_joint.msim`)

A 1-DOF planar assembly demonstrating a **fixed (weld) joint** that rigidly anchors a cantilever bracket to ground while supporting a swinging pendulum arm hinged at the bracket's outer tip.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/joints/fixed_joint.msim` |
| **Category** | Joints (`joint`, `fixed`, `revolute`, `planar`) |
| **Mode & Up-Axis** | Planar (2D, X–Y plane, rotation about $+Z$), Y-up |
| **Analysis Type** | Dynamic (fixed-step RK4 DAE) |
| **Verified Entities** | 3 bodies (1 ground, 2 non-ground), 2 joints, 1 force element (6 entities total) |
| **Coordinates / Constraints / DOF** | 9 coordinates, 8 constraint equations, **1 DOF** |
| **Duration & Step Size** | $t_{\text{end}} = 4.0\text{ s}$, $\Delta t = 0.01\text{ s}$ (400 steps, 401 samples) |
| **Gravity** | `settings.gravity = [0, 0, 0]`; `gravity` force entity $[0, -9.81, 0]\text{ m/s}^2$ |
| **Baumgarte Stabilization** | Enabled: $\alpha = 10$, $\beta = 10$ (`kinematic_tolerance = 0.0001`) |
| **Units** | `mks` (`m`, `s`, `N`, angle display: `degrees`) |
| **Joint Highlighted** | `weld_mount` — Planar **Fixed** (`fixed`), removes all 3 DOFs ($x, y, \phi$), leaves 0 DOFs |

---

## 1. Physical Overview & Joint Purpose

A **fixed (weld) joint** locks all coordinates of a body permanently to its initial pose relative to `ground`:

- **Motions removed (3 DOF in 2D / 6 DOF in 3D):** All translations ($x, y$) and the in-plane rotation ($\phi$).
- **Motions allowed (0 DOF):** None — the welded body remains completely immobile throughout the simulation.

Why attach a non-ground body (`bracket`) to `ground` with an explicit `fixed` joint instead of merging it into `ground`? In mechanical engineering analysis, modeling a structural support, mount, or cantilever bracket as a separate rigid body joined by a `fixed` joint lets `msim-core` directly compute the **static and dynamic weld reaction forces ($F_x, F_y$) and cantilever bending moment ($M_z$)** transmitted across the mounting interface into the foundation—without adding any numerical drift!

In `fixed_joint.msim`, `bracket` ($m = 3\text{ kg}$, COM at $[0.3, 0]$) is rigidly welded to `ground` via `weld_mount`, while a $1.5\text{ kg}$ `pendulum` hangs from a revolute pin (`tip_pivot`) at the bracket's outer tip $[0.6, 0]$ and swings freely from an initial $60^\circ$ release angle.

> **Underlying Theory:** For the exact formulation of `msim::planar::fixed<T>` (`msim-core/include/msim/2D/constraints/fixed2d.h`) and how C12 fixed-body static elimination guarantees bit-constant pose (`+0.0` drift) while still recovering exact weld reaction forces and moments in `EvaluateResults()`, see [Lecture 2: Planar Kinematic Constraints (§2.1 Ground / Fixed Joint)](../../../technical/msim-core/02-planar-constraints.md).

---

## 2. Model Anatomy (Bodies, Attachment Points & Joints)

### Rigid Bodies

| Body Name | Ground | Mass $m$ (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Position $[x, y, z]$ (m) | Initial Orientation | Initial Velocity $\mathbf{v}$ / $\boldsymbol{\omega}$ | Gravity | Visual Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | `1` | `[1, 1, 1]` | `[0, 0, 0]` | $\phi = 0\text{ rad}$ ($0^\circ$, `use_angle = false`), $q = [1, 0, 0, 0]$ | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | Yes | `meshes/floor_anchor_plate.glb` |
| `bracket` | No | `3` | `[1, 1, 0.15]` | `[0.3, 0, 0]` | $\phi = 0\text{ rad}$ ($0^\circ$, `use_angle = false`), $q = [1, 0, 0, 0]$ | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | Yes | `meshes/cantilever_bracket.glb` |
| `pendulum` | No | `1.5` | `[1, 1, 0.15]` | `[1.033, -0.25, 0]` | $\phi = 1.0472\text{ rad}$ ($60^\circ$, `use_angle = true`), $q = [0.866, 0, 0, 0.5]$ | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | Yes | `meshes/pendulum_arm_1m.glb` |

### Attachment Points

This model defines **0** separate `AttachmentPoint` child entities; joint anchors are specified directly via local vectors on each joint.

### Kinematic Joints

| Joint Name | Type | Base Body (`body_i`) | Follower Body (`body_j`) | `pi` (local $i$, m) | `qi` (local $i$, m) | `pj` (local $j$, m) | `qj` (local $j$, m) | Length | Constraints Removed |
|---|---|---|---|---|---|---|---|---|---|
| `weld_mount` | `fixed` | `bracket` | `ground` | `[0, 0, 0]` | `[0, 0, 0]` | `[0, 0, 0]` | `[0, 0, 0]` | `0` | **3** ($x, y, \phi$ locked) |
| `tip_pivot` | `revolute` | `bracket` | `pendulum` | `[0.3, 0, 0]` | `[0, 0, 0]` | `[0, 0.5, 0]` | `[0, 0, 0]` | `0` | **2** ($x, y$ coincidence) |

*Assembly check at $t = 0$:*
- `weld_mount` locks `bracket` at its initial pose $(0.3, 0, 0)$ (zero residual).
- `tip_pivot` on `bracket` lies at $[0.3, 0] + [0.3, 0] = [0.6, 0]\text{ m}$. On `pendulum` ($\phi_0 = 60^\circ$), $\mathbf{R}_{\text{pend}} + \mathbf{A}(60^\circ)[0, 0.5]^T = [1.03301, -0.25]^T + [-0.43301, +0.25]^T = [0.6, 0]\text{ m}$, matching `bracket`'s outer tip identically (`initial_constraint_error = 0`).

### Mechanism Topology

```mermaid
flowchart LR
    G["ground (Ground)\nFixed 3 eqs\nFloor anchor plate"] ---|"weld_mount (Fixed)\n3 eqs | Locks x, y, phi\nCarries cantilever reactions"| B["bracket (Welded)\nm=3 kg, Izz=0.15 kg*m^2\nLocked at (0.3, 0, 0 deg)"]
    B ---|"tip_pivot (Revolute)\n2 eqs | pi=[0.3,0], pj=[0,0.5]\nHinge at world (0.6, 0)"| P["pendulum (Moving)\nm=1.5 kg, Izz=0.15 kg*m^2\nStart: phi = 60 deg"]
    F["gravity (Force)\na = [0, -9.81, 0] m/s^2"] -.-> B
    F -.-> P
```

### Degrees-of-Freedom Accounting (`sim.validate`)

| Term | Formula | Count |
|---|---|---|
| Total generalized coordinates $n_c$ | $3 \times 3\text{ bodies}$ ($x, y, \phi$ each) | **9** |
| Ground constraint equations | 1 planar `fixed` lock on `ground` | **3** |
| Joint constraint equations | `weld_mount` (3) + `tip_pivot` (2) | **5** |
| Driver constraint equations | 0 drivers | **0** |
| Total constraint equations $n_m$ | $3 + 5 + 0$ | **8** |
| **Net Degrees of Freedom** | $\text{DOF} = n_c - n_m = 9 - 8$ | **1** |

---

## 3. Forces, Springs & Supporting Elements

- **Gravity Force (`gravity`):** `type = gravity`, `enabled = true`, acceleration $[0, -9.81, 0]\text{ m/s}^2$. Acts on both `bracket` ($W_b = 3 \times 9.81 = 29.43\text{ N}$, carried directly by `weld_mount`) and `pendulum` ($W_p = 1.5 \times 9.81 = 14.715\text{ N}$, driving the swing).
- **Visual Meshes:** `ground` (`meshes/floor_anchor_plate.glb`), `bracket` (`meshes/cantilever_bracket.glb`), and `pendulum` (`meshes/pendulum_arm_1m.glb`).
- **Spring-Dampers / Drivers / Colliders / Sensors / Signal Blocks:** None (0 each).

---

## 4. Constraint Equations & Mechanics

### Exact Planar Fixed Constraint (`msim::planar::fixed`)

`weld_mount` acts on `bracket` ($i = 1$) and enforces that all three coordinates stay equal to their defined initial values $(x_{i,0}, y_{i,0}, \phi_{i,0}) = (0.3, 0, 0)$:

$$
\mathbf{C}^{\text{fix}}(\mathbf{q}_i) = \begin{bmatrix} x_i - x_{i,0} \\ y_i - y_{i,0} \\ \phi_i - \phi_{i,0} \end{bmatrix} = \mathbf{0}, \qquad
\mathbf{C}_{\mathbf{q}_i}^{\text{fix}} = \mathbf{I}_3, \qquad
\boldsymbol{\gamma}^{\text{fix}} = \mathbf{0}
$$

Because `bracket` is held by `planar::fixed` and starts at rest ($\dot{\mathbf{q}}_i = \mathbf{0}$), `msim-core`'s static elimination (`recordFreeSystem`) removes `bracket`'s 3 columns and `weld_mount`'s 3 rows from the dynamic linear solve at every step, guaranteeing bit-exact immobility (`bracket.position = [0.3, 0, 0]`, `bracket.velocity = [0, 0, 0]`) while solving static equilibrium in `EvaluateResults()` to recover the exact 3-component weld reaction wrench acting on `bracket` at its center of mass, $[R_{x,\text{weld}}, R_{y,\text{weld}}, M_{z,\text{weld}}]^T = \mathbf{Q}_{c,\text{weld}} = -\mathbf{C}_{\mathbf{q}_i}^T\boldsymbol{\lambda}_{\text{weld}} = -\boldsymbol{\lambda}_{\text{weld}}$:

$$
R_{x,\text{weld}} = F_{x,\text{pin}}, \qquad
R_{y,\text{weld}} = m_b g + F_{y,\text{pin}}, \qquad
M_{z,\text{weld}} = +(0.3\text{ m})\,F_{y,\text{pin}}
$$

where $(F_{x,\text{pin}}, F_{y,\text{pin}})$ is the dynamic pin reaction force exerted **by `bracket` onto `pendulum`** at the cantilever tip $x = 0.6\text{ m}$ ($0.3\text{ m}$ to the right of `bracket`'s COM)—so its equal-and-opposite load $(-F_{x,\text{pin}}, -F_{y,\text{pin}})$ pulls on the bracket tip, adding positively to the bracket's own weight $m_b g$ and generating a counterclockwise resisting moment $M_{z,\text{weld}} = +(0.3\text{ m})\,F_{y,\text{pin}}$ at the weld.

### Resulting Pendulum Mechanics

The `pendulum` executes a 1-DOF compound-pendulum oscillation about the stationary bracket tip $(0.6, 0)$:

$$
I_O \ddot{\phi} + m_p g d \sin\phi = 0, \qquad I_O = I_{zz} + m_p d^2 = 0.15 + 1.5(0.5)^2 = 0.525\text{ kg}\cdot\text{m}^2
$$

- **Initial potential energy** (with `bracket` at $y = 0$ and `pendulum` at $y_0 = -0.25\text{ m}$): $U_0 = m_p g y_0 = 1.5(9.81)(-0.25) = -3.67875\text{ J}$.
- **Drop to bottom dead center ($\phi = 0$, $y = -0.50\text{ m}$):** $\Delta y = d(1 - \cos 60^\circ) = 0.25\text{ m}$, converting $3.67875\text{ J}$ of potential energy into kinetic energy.
- **Peak angular speed at bottom dead center:**

$$
\dot{\phi}_{\max} = \sqrt{\frac{2 m_p g d (1 - \cos 60^\circ)}{I_O}} = \sqrt{\frac{2(1.5)(9.81)(0.25)}{0.525}} \approx 3.7436\text{ rad/s}, \qquad
v_{x,\max} = d\dot{\phi}_{\max} \approx 1.8718\text{ m/s}
$$

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Model:** Choose **File > Open** and load `assets/examples/joints/fixed_joint.msim`.
2. **Inspect the Weld & Tip Hinge:**
   - Select `weld_mount` in **Model > Joints**. Note that `body_i = bracket`, `body_j = ground`, and `type = fixed`. (In `msim-gui`, a fixed joint requires `body_j` to be the `Ground` body.)
   - Switch Viewport display mode to **Shapes and wires** to see the **cube** fixed-joint glyph anchoring `bracket` and the **disc** revolute-joint glyph at the cantilever tip $(0.6, 0, 0)$.
3. **Validate & Run:** Check **Model > Validate** (`1 DOF`, 8 constraints on 9 coordinates, `initial_constraint_error = 0`), then press **F5** to simulate $4.0\text{ s}$.
4. **Verify Zero Bracket Motion & Inspect Cantilever Reactions:**
   - Open **Plot 1** and plot `bracket.position.x`, `bracket.position.y`, and `bracket.position.phi` — confirm all three remain completely flat at `0.3`, `0`, and `0`.
   - Plot the reaction forces and reaction torque on `weld_mount` alongside `pendulum.position.phi`: notice the static baseline vertical reaction ($29.43\text{ N}$ from the bracket's weight plus the pendulum's load) modulated by the dynamic swing, and the oscillating cantilever bending moment transmitted through `weld_mount`.

---

## 6. Verified Simulation Results

Results verified by running `assets/examples/joints/fixed_joint.msim` headlessly through `msim-editor`:

- **Validation:** `valid = true`, 0 errors, 0 warnings, `initial_constraint_error = 0`, `initial_velocity_error = 0`.
- **Run Summary:** `state = finished`, `400 / 400` steps (`final_time = 4.0 s`, `401` samples, `0` invalid samples, `92` recorded signals).
- **Final-Step Constraint Compliance:** Max position residual $= 1.1224 \times 10^{-11}$, max velocity residual $= 1.4430 \times 10^{-10}$.
- **Energy Balance (`analysis.energy`):**
  - Kinetic Energy: $0 \to 3.5376\text{ J}$ | Potential Energy: $-3.6788 \to -7.2163\text{ J}$ | Elastic: $0\text{ J}$
  - Total Mechanical Energy: $-3.6788 \to -3.6787\text{ J}$ | Dissipated: $0\text{ J}$ | `balance_drift = 5.2207e-09 J`

### Key Recorded Signals

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `bracket.position.x` | `length` (m) | `0.3` | `0.3` | `0.3` | `0.3` | `0.3` | `0.3` |
| `bracket.position.y` | `length` (m) | `0` | `0` | `0` | `0` | `0` | `0` |
| `bracket.position.phi` | `angle` (rad) | `0` | `0` | `0` | `0` | `0` | `0` |
| `bracket.velocity.x` | `velocity` (m/s) | `0` | `0` | `0` | `0` | `0` | `0` |
| `bracket.velocity.y` | `velocity` (m/s) | `0` | `0` | `0` | `0` | `0` | `0` |
| `bracket.velocity.phi` | `angular_velocity` (rad/s) | `0` | `0` | `0` | `0` | `0` | `0` |
| `pendulum.position.x` | `length` (m) | `1.033` | `0.6975` | `0.167` | `1.033` | `0.6333` | `0.7115` |
| `pendulum.position.y` | `length` (m) | `-0.25` | `-0.4904` | `-0.5` | `-0.25` | `-0.3688` | `0.3792` |
| `pendulum.position.phi` | `angle` (rad) | `1.0472` | `0.1962` | `-1.0472` | `1.0472` | `0.0757` | `0.7498` |
| `pendulum.velocity.x` | `velocity` (m/s) | `0` | `-1.8003` | `-1.8718` | `1.8718` | `-0.0859` | `1.1316` |
| `pendulum.velocity.y` | `velocity` (m/s) | `0` | `-0.3578` | `-0.8776` | `0.8775` | `-0.0604` | `0.6206` |
| `pendulum.velocity.phi` | `angular_velocity` (rad/s) | `0` | `-3.671` | `-3.7436` | `3.7435` | `-0.2168` | `2.5811` |

Every `bracket` position and velocity signal stays strictly constant (`0.3`, `0`, `0`), while `pendulum` hits the exact analytical peak speeds $|\dot{\phi}|_{\max} = 3.7436\text{ rad/s}$ and $|v_x|_{\max} = 1.8718\text{ m/s}$.

---

## 7. Experiments to Try

1. **Release the Weld into a Double Pendulum:** Change `weld_mount`'s `type` from `fixed` to `revolute` with `pi = [-0.3, 0, 0]` (on `bracket`) and `pj = [0, 0, 0]` (on `ground`). Watch `sim.validate` jump from **1 DOF** to **2 DOF** and observe chaotic coupled double-pendulum motion as the cantilever bracket itself swings freely!
2. **Replace the Weld with a Compliant Mount (Bushing):** Delete `weld_mount` (increasing DOF from 1 to 4) and add a **Bushing** (`Force` with `type = bushing`) between `ground` and `bracket` with high translational and rotational stiffness ($k_x = k_y = 5000\text{ N/m}$, $k_{\theta z} = 2000\text{ N}\cdot\text{m/rad}$, plus modest damping). Compare the bracket's micro-deflection against the ideal rigid `fixed` joint.
3. **Measure Tip Deflection Zero-Check with a Sensor:** Add a **Sensor** (`PointOfInterest`) attached to `bracket` (`body = bracket`) at local `position = [0.3, 0, 0]` (the cantilever tip) and inspect it in the **Sensors** panel during the run to verify zero tip displacement and zero tip acceleration while `pendulum` swings.

---

**Related Pages:** [Previous Joint: Prismatic Joint](prismatic_joint.md) | [Example Library Catalog](../index.md) | [Next Joint: Spherical Joint](spherical_joint.md)
