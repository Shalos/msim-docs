# Spherical Joint (`spherical_joint.msim`)

A three-degree-of-freedom (3-DOF) spatial ball-and-socket pendulum executing 3D gyroscopic precession and nutation under gravity.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/joints/spherical_joint.msim` |
| **Category** | Joints (`joint`, `spherical`, `spatial`, `dynamic`) |
| **Mode & Up-Axis** | Spatial (3D), Y-up |
| **Analysis Type** | Dynamic (fixed-step RK4 DAE) |
| **Verified Entities** | 2 bodies (1 ground, 1 moving), 1 joint, 1 force element (4 entities total) |
| **Coordinates / Constraints / DOF** | 12 coordinates, 9 constraint equations, **3 DOF** |
| **Duration & Step Size** | $t_{\text{end}} = 3.5\text{ s}$, $\Delta t = 0.005\text{ s}$ (700 steps, 701 samples) |
| **Gravity** | `settings.gravity = [0, 0, 0]`; `gravity` force entity $[0, -9.81, 0]\text{ m/s}^2$ |
| **Baumgarte Stabilization** | Enabled: $\alpha = 1$, $\beta = 1$ (`kinematic_tolerance = 0.0001`) |
| **Units** | `mks` (`m`, `s`, `N`, angle display: `degrees`) |
| **Joint Highlighted** | `ball_socket` — Spatial **Spherical** (`spherical`), removes 3 translational DOFs, leaves 3 rotational DOFs |

---

## 1. Physical Overview & Joint Purpose

A **spherical (ball-and-socket) joint** is the 3D spatial analogue of a pin connection: it forces a local point $\mathbf{P}_i$ on body $i$ to coincide permanently with a local point $\mathbf{P}_j$ on body $j$ in all three spatial dimensions, while imposing zero rotational constraints.

- **Motions removed (3 DOF):** All three relative translations ($x, y, z$) between $\mathbf{P}_i$ and $\mathbf{P}_j$.
- **Motions allowed (3 DOF):** Unrestricted 3D relative orientation (precession, nutation, and axial spin about the body's symmetry axis).

In `spherical_joint.msim`, an axisymmetric pendulum body ($I_{xx} = I_{zz} = 0.08\text{ kg}\cdot\text{m}^2$, $I_{yy} = 0.02\text{ kg}\cdot\text{m}^2$) hangs from an overhead socket at the origin with pivot-to-COM distance $d = 0.4\text{ m}$. It is launched tilted at $\theta_0 = 35^\circ$ from the vertical with a pure world-vertical angular velocity of $3.0\text{ rad/s}$, producing classic 3D heavy-symmetric-top precession and nutation with exact conservation of mechanical energy and body-axis spin.

> **Underlying Theory:** For the exact 6-quasi-velocity derivation of `sphericalRows` (`msim-core/include/msim/3D/constraints/spherical.h` and `primitives.h`) and why `msim-core` does not require an extra Euler-parameter normalization constraint, see [Lecture 3: Spatial Constraint Primitives & Joints (§2.2 & §3.2 Spherical Joint)](../../../technical/msim-core/03-spatial-constraints.md).

---

## 2. Model Anatomy (Bodies, Attachment Points & Joints)

### Rigid Bodies

| Body Name | Ground | Mass $m$ (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Position $[x, y, z]$ (m) | Initial Orientation Quat $[w, x, y, z]$ | Initial Velocity $\mathbf{v}$ (m/s) / $\boldsymbol{\omega}'$ (rad/s) | Gravity | Visual Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | `1` | `[1, 1, 1]` | `[0, 0, 0]` | `[1, 0, 0, 0]` ($0^\circ$, identity) | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega}' = [0, 0, 0]$ | Yes | `meshes/spherical_socket_base.glb` |
| `pendulum` | No | `1.5` | `[0.08, 0.02, 0.08]` | `[0.2294, -0.3277, 0]` | `[0.9537, 0, 0, 0.3007]` ($35.00^\circ$ about $[0, 0, 1]$) | $\mathbf{v} = [0, 0, -0.688]$, $\boldsymbol{\omega}' = [1.721, 2.457, 0]$ | Yes | `meshes/spherical_gimbal_pendulum.glb` |

### Attachment Points

This model defines **0** separate `AttachmentPoint` child entities; the ball-and-socket center is defined directly via `pi` and `pj`.

### Kinematic Joints

| Joint Name | Type | Base Body (`body_i`) | Follower Body (`body_j`) | `pi` (local $i$, m) | `qi` (local $i$, m) | `pj` (local $j$, m) | `qj` (local $j$, m) | Length | Constraints Removed |
|---|---|---|---|---|---|---|---|---|---|
| `ball_socket` | `spherical` | `ground` | `pendulum` | `[0, 0, 0]` | `[0, 0, 0]` | `[0, 0.4, 0]` | `[0, 0, 0]` | `0` | **3** ($x, y, z$ coincidence) |

*Assembly & velocity consistency check at $t = 0$:*
- **Position:** Rotating $\mathbf{P}_j = [0, 0.4, 0]^T$ by $+35^\circ$ about $+Z$ gives $[-0.4\sin 35^\circ, 0.4\cos 35^\circ, 0]^T = [-0.22943, 0.32766, 0]^T$, canceling $\mathbf{R}_j = [0.22943, -0.32766, 0]^T$ to place the socket center at $[0, 0, 0]$ (`initial_constraint_error = 5.5511e-17`).
- **Velocity:** Transforming the body-local angular velocity $\boldsymbol{\omega}'_0 = [1.7207, 2.4575, 0]^T\text{ rad/s}$ into the world frame yields $\boldsymbol{\omega}_{\text{world}, 0} = \mathbf{A}_j\boldsymbol{\omega}'_0 = [0, 3.0000, 0]^T\text{ rad/s}$ (pure precession about global $+Y$). The consistent COM velocity is $\mathbf{v}_0 = \boldsymbol{\omega}_{\text{world}, 0} \times \mathbf{R}_j = [0, 0, -0.6883]^T\text{ m/s}$, giving `initial_velocity_error = 0`.

### Mechanism Topology

```mermaid
flowchart LR
    G["ground (Ground)\nFixed 6 eqs\nOverhead socket at (0,0,0)"] ---|"ball_socket (Spherical)\n3 eqs | pi=[0,0,0], pj=[0,0.4,0]\nAllows 3D rotation (3 DOF)"| P["pendulum (Moving)\nm=1.5 kg, I=[0.08, 0.02, 0.08]\nTilt 35 deg, w_world=[0, 3, 0]"]
    F["gravity (Force)\na = [0, -9.81, 0] m/s^2"] -.->|"Acts on COM"| P
```

### Degrees-of-Freedom Accounting (`sim.validate`)

| Term | Formula | Count |
|---|---|---|
| Total generalized coordinates $n_c$ | $6 \times 2\text{ bodies}$ (3 trans + 3 rot each) | **12** |
| Ground constraint equations | 1 spatial `fixed` lock on `ground` | **6** |
| Joint constraint equations | 1 spatial `spherical` (`ball_socket`) | **3** |
| Driver constraint equations | 0 drivers | **0** |
| Total constraint equations $n_m$ | $6 + 3 + 0$ | **9** |
| **Net Degrees of Freedom** | $\text{DOF} = n_c - n_m = 12 - 9$ | **3** |

---

## 3. Forces, Springs & Supporting Elements

- **Gravity Force (`gravity`):** `type = gravity`, `enabled = true`, acceleration $[0, -9.81, 0]\text{ m/s}^2$. Applies weight $W = 1.5 \times 9.81 = 14.715\text{ N}$ vertically downward at the pendulum's COM, creating a restoring gravitational torque of magnitude $m g d \sin\theta$ about the socket.
- **Visual Meshes:** `ground` uses `meshes/spherical_socket_base.glb`; `pendulum` uses `meshes/spherical_gimbal_pendulum.glb`.
- **Spring-Dampers / Drivers / Colliders / Sensors / Signal Blocks:** None (0 each).

---

## 4. Constraint Equations & Mechanics

### Exact Spatial Spherical Constraint (`msim::spatial::spherical`)

Using the 3D rotation matrices $\mathbf{A}_i(\mathbf{p}_i)$, $\mathbf{A}_j(\mathbf{p}_j)$ and skew-symmetric operator $\tilde{\mathbf{v}}$, `ball_socket` enforces three scalar point-coincidence equations (`sphericalRows`):

$$
\mathbf{\Phi}^{\text{sph}} = \mathbf{R}_i + \mathbf{A}_i\mathbf{P}_i - \mathbf{R}_j - \mathbf{A}_j\mathbf{P}_j = \mathbf{0} \in \mathbb{R}^3
$$

Differentiating once and twice with respect to the 6-component body quasi-velocities $\mathbf{v}_k = [\dot{\mathbf{R}}_k^T, \boldsymbol{\omega}'^T_k]^T$ yields:

$$
\mathbf{\Phi}_{\mathbf{q}_i}^{\text{sph}} = \begin{bmatrix} \mathbf{I}_3 & -\mathbf{A}_i\tilde{\mathbf{P}}_i \end{bmatrix}, \qquad
\mathbf{\Phi}_{\mathbf{q}_j}^{\text{sph}} = \begin{bmatrix} -\mathbf{I}_3 & +\mathbf{A}_j\tilde{\mathbf{P}}_j \end{bmatrix}
$$

$$
\boldsymbol{\gamma}^{\text{sph}} = -\mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i\tilde{\boldsymbol{\omega}}'_i\mathbf{P}_i + \mathbf{A}_j\tilde{\boldsymbol{\omega}}'_j\tilde{\boldsymbol{\omega}}'_j\mathbf{P}_j
$$

The 3-element Lagrange multiplier $\boldsymbol{\lambda} \in \mathbb{R}^3$ is the exact 3D reaction force vector exerted by the socket onto the pendulum ball (zero reaction torque is transmitted because no rotational constraints exist).

### Resulting 3D Precession, Nutation & Exact Spin Conservation

Because `pendulum` is axisymmetric about its local $y'$-axis ($I_{xx} = I_{zz} = 0.08\text{ kg}\cdot\text{m}^2$) and both gravity and the socket reaction pass through that axis, the body-frame $y'$-component of Euler's rotational equation simplifies identically:

$$
I_{yy}\dot{\omega}'_y - (I_{zz} - I_{xx})\omega'_z\omega'_x = \tau'_y = 0 \implies \omega'_y(t) \equiv \omega'_y(0) = 3.0\cos 35^\circ \approx 2.4575\text{ rad/s}
$$

Thus body-axis spin $\omega'_y$ is an **exact invariant of motion** alongside total mechanical energy $E = -4.2874\text{ J}$ and the vertical component of angular momentum $L_y$. Because the initial precession rate ($3.0\text{ rad/s}$) is below the steady-conical equilibrium rate for $\theta_0 = 35^\circ$, gravity pulls the pendulum inward from $\theta_0 = 35^\circ$ ($y = -0.3277\text{ m}$) down to a lower nutation bound of $\theta_{\min} = \arccos(0.3725/0.4) \approx 21.37^\circ$ ($y = -0.3725\text{ m}$), where angular-momentum conservation accelerates precession and lifts the bob back to $\theta_0 = 35^\circ$ repeatedly.

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Model:** Choose **File > Open** and load `assets/examples/joints/spherical_joint.msim`.
2. **Inspect the 3D Socket & Initial Spin:**
   - Select `ball_socket` in **Model > Joints** and verify `type = spherical`, `pi = [0, 0, 0]`, and `pj = [0, 0.4, 0]` (notice `qi` and `qj` are unused because a spherical joint has no axis).
   - Select `pendulum` in **Model > Bodies** to inspect its axisymmetric inertia `[0.08, 0.02, 0.08]`, $35^\circ$ quaternion, and body-frame initial angular velocity `[1.721, 2.457, 0]`.
   - Toggle Viewport display to **Shapes and wires** to see the spherical **ball** glyph at the origin.
3. **Validate & Run:** Check **Model > Validate** (`3 DOF`, 0 errors, `initial_velocity_error = 0`), then press **F5** to integrate 700 steps ($\Delta t = 0.005\text{ s}$, $3.5\text{ s}$).
4. **Inspect 3D Conical & Nutating Motion:**
   - Orbit the Viewport camera to a top-down view (press **`7`**) and watch the pendulum trace a scalloped rosette orbit around the vertical $+Y$ axis.
   - Open **Plot 1** and plot `pendulum.position.x` versus `pendulum.position.z` (X–Y mode) to see the horizontal rosette projection cleanly.
   - Plot `pendulum.position.y` against time to observe the smooth periodic nutation between `-0.3277 m` and `-0.3725 m`, and plot `pendulum.velocity.wy` to confirm exact conservation of body-axis spin at `2.4575 rad/s`.

---

## 6. Verified Simulation Results

Results verified by running `assets/examples/joints/spherical_joint.msim` headlessly through `msim-editor`:

- **Validation:** `valid = true`, 0 errors, 0 warnings, `initial_constraint_error = 5.5511e-17`, `initial_velocity_error = 0`.
- **Run Summary:** `state = finished`, `700 / 700` steps (`final_time = 3.5 s`, `701` samples, `0` invalid samples, `115` recorded signals).
- **Final-Step Constraint Compliance:** Max position residual $= 1.0444 \times 10^{-12}$, max velocity residual $= 1.2786 \times 10^{-12}$.
- **Energy Balance (`analysis.energy`):**
  - Kinetic Energy: $0.5341 \to 1.0697\text{ J}$ | Potential Energy: $-4.8215 \to -5.3571\text{ J}$ | Elastic: $0\text{ J}$
  - Total Mechanical Energy: $-4.2874 \to -4.2874\text{ J}$ | Dissipated: $0\text{ J}$ | `balance_drift = 2.8699e-11 J`

### Key Recorded Signals

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `pendulum.position.x` | `length` (m) | `0.2294` | `-0.1269` | `-0.2225` | `0.2294` | `-0.004` | `0.137` |
| `pendulum.position.y` | `length` (m) | `-0.3277` | `-0.3641` | `-0.3725` | `-0.3277` | `-0.3505` | `0.3509` |
| `pendulum.position.z` | `length` (m) | `0` | `0.1065` | `-0.2274` | `0.2136` | `-0.0215` | `0.1346` |
| `pendulum.velocity.x` | `velocity` (m/s) | `0` | `0.3556` | `-1.0565` | `0.9947` | `-0.1014` | `0.6183` |
| `pendulum.velocity.y` | `velocity` (m/s) | `0` | `0.1475` | `-0.1869` | `0.1869` | `-0.0103` | `0.131` |
| `pendulum.velocity.z` | `velocity` (m/s) | `-0.6883` | `0.9279` | `-1.0302` | `1.0647` | `0.0306` | `0.6407` |
| `pendulum.velocity.wx` | `angular_velocity` (rad/s) | `1.7207` | `1.9745` | `-2.6598` | `2.1684` | `-0.1681` | `1.5513` |
| `pendulum.velocity.wy` | `angular_velocity` (rad/s) | `2.4575` | `2.4575` | `2.4575` | `2.4575` | `2.4575` | `2.4575` |
| `pendulum.velocity.wz` | `angular_velocity` (rad/s) | `0` | `1.5522` | `-2.5511` | `2.4825` | `-0.0724` | `1.6297` |

Both invariants hold to extraordinary accuracy: total mechanical energy drifts by only $2.87 \times 10^{-11}\text{ J}$ over 700 steps, and the body-axis spin $\omega'_y$ remains locked at `2.4575 rad/s` across every sample.

---

## 7. Experiments to Try

1. **Add Fast Gyroscopic Spin:** Increase `pendulum`'s initial body-local spin $\omega'_y$ from `2.4575` to `25.0 rad/s` (leaving `v` and $\omega'_x, \omega'_z$ unchanged, since spin along the shaft axis does not change the COM velocity!). Re-run and observe dramatically tighter, faster nutation loops as gyroscopic stiffness stabilizes the pendulum.
2. **Trace the 3D Rosette with a Trail:** Add a **Sensor** (`PointOfInterest`) attached via `body = pendulum` at local `position = [0, -0.4, 0]` (the lower tip of `pendulum`), enable the **Trails** toggle in the **Timeline** toolbar, and re-run to visualize the 3D spherical rosette curve directly in the Viewport.
3. **Compare with a Spatial Revolute Joint:** Change `ball_socket` from `spherical` to `revolute` with `qi = [0, 0, 1]` and `qj = [0, 0.4, 1]` (hinge axis along $+Z$), reset initial velocities to zero, and observe DOF drop from **3** to **1** as the motion collapses into a single vertical plane.

---

**Related Pages:** [Previous Joint: Fixed Joint](fixed_joint.md) | [Example Library Catalog](../index.md) | [Next Joint: Cylindrical Joint](cylindrical_joint.md)
