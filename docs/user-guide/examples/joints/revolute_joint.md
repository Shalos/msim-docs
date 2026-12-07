# Revolute Joint (`revolute_joint.msim`)

A single-degree-of-freedom (1-DOF) planar hinge demonstration in which a rigid pendulum arm is pinned to a stationary clevis pedestal and swings freely from the horizontal under gravity.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/joints/revolute_joint.msim` |
| **Category** | Joints (`joint`, `revolute`, `planar`, `dynamic`) |
| **Mode & Up-Axis** | Planar (2D, X–Y plane, rotation about $+Z$), Y-up |
| **Analysis Type** | Dynamic (fixed-step RK4 DAE) |
| **Verified Entities** | 2 bodies (1 ground, 1 moving), 1 joint, 1 force element (4 entities total) |
| **Coordinates / Constraints / DOF** | 6 coordinates, 5 constraint equations, **1 DOF** |
| **Duration & Step Size** | $t_{\text{end}} = 4.0\text{ s}$, $\Delta t = 0.01\text{ s}$ (400 steps, 401 samples) |
| **Gravity** | `settings.gravity = [0, 0, 0]`; `gravity` force entity $[0, -9.81, 0]\text{ m/s}^2$ |
| **Baumgarte Stabilization** | Enabled: $\alpha = 10$, $\beta = 10$ (`kinematic_tolerance = 0.0001`) |
| **Units** | `mks` (`m`, `s`, `N`, angle display: `degrees`) |
| **Joint Highlighted** | `pivot` — Planar **Revolute** (`revolute`), removes 2 translational DOFs, leaves 1 rotational DOF |

---

## 1. Physical Overview & Joint Purpose

A **revolute (pin / hinge) joint** enforces permanent point-to-point coincidence between a local point $\mathbf{P}_i$ fixed on body $i$ and a local point $\mathbf{P}_j$ fixed on body $j$. In planar (2D) mechanics:

- **Motions removed (2 DOF):** Relative translation along $X$ and along $Y$ between the two attachment points.
- **Motion allowed (1 DOF):** Unrestricted relative rotation $\Delta\phi = \phi_j - \phi_i$ about the out-of-plane $+Z$ axis passing through the shared pin center.

In `revolute_joint.msim`, `ground` represents a rigid clevis pedestal anchored at the world origin, and `pendulum` is a $1\text{ m}$ compound pendulum arm whose center of mass lies $d = 0.5\text{ m}$ from the hinge pin. The arm is released from rest at the horizontal pose ($\phi_0 = 90^\circ$) and oscillates conservatively between $+90^\circ$ and $-90^\circ$ under gravity, cleanly demonstrating frictionless pin kinematics, exact centripetal reaction loading, and long-horizon mechanical energy conservation.

> **Underlying Theory:** For the full first-principles derivation of the planar revolute position constraint, $2\times 3$ Jacobian blocks, centripetal acceleration RHS, and Lagrange multiplier sign convention in `msim-core`, see [Lecture 2: Planar Kinematic Constraints (§2.2 Revolute Joint)](../../../technical/msim-core/02-planar-constraints.md) (`msim-core/include/msim/2D/constraints/revolute2d.h`).

---

## 2. Model Anatomy (Bodies, Attachment Points & Joints)

### Rigid Bodies

| Body Name | Ground | Mass $m$ (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Position $[x, y, z]$ (m) | Initial Orientation | Initial Velocity $\mathbf{v}$ / $\boldsymbol{\omega}$ | Gravity | Visual Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | `1` | `[1, 1, 1]` | `[0, 0, 0]` | $\phi = 0\text{ rad}$ ($0^\circ$, `use_angle = false`), $q = [1, 0, 0, 0]$ | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | Yes | `meshes/clevis_pedestal.glb` |
| `pendulum` | No | `2` | `[1, 1, 0.18]` | `[0.5, 0, 0]` | $\phi = 1.5708\text{ rad}$ ($90^\circ$, `use_angle = true`), $q = [0.7071, 0, 0, 0.7071]$ | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | Yes | `meshes/pendulum_arm_1m.glb` |

*Note:* In planar mode, `msim-core` uses only the out-of-plane moment of inertia $I_{zz} = 0.18\text{ kg}\cdot\text{m}^2$ for `pendulum`. Enabling `use_angle = true` sets the exact planar start angle $\phi_0 = \pi/2\text{ rad}$ directly.

### Attachment Points

This model defines **0** separate `AttachmentPoint` child entities; the hinge coordinates are stored directly in the `pivot` joint's local vectors `pi` and `pj`.

### Kinematic Joints

| Joint Name | Type | Base Body (`body_i`) | Follower Body (`body_j`) | `pi` (local $i$, m) | `qi` (local $i$, m) | `pj` (local $j$, m) | `qj` (local $j$, m) | Length | Constraints Removed |
|---|---|---|---|---|---|---|---|---|---|
| `pivot` | `revolute` | `ground` | `pendulum` | `[0, 0, 0]` | `[0, 0, 0]` | `[0, 0.5, 0]` | `[0, 0, 0]` | `0` | **2** ($x, y$ coincidence) |

*Assembly check at $t = 0$:* Rotating $\mathbf{P}_j = [0, 0.5]^T$ by $\phi_0 = +90^\circ$ gives $\mathbf{A}(\pi/2)\mathbf{P}_j = [-0.5, 0]^T$, so the pin on `pendulum` sits at $\mathbf{R}_j + \mathbf{A}_j\mathbf{P}_j = [0.5, 0]^T + [-0.5, 0]^T = [0, 0]^T$, matching $\mathbf{P}_i$ on `ground` to machine precision (`initial_constraint_error = 3.0616e-17`).

### Mechanism Topology

```mermaid
flowchart LR
    G["ground (Ground)\nFixed 3 eqs\nPose: (0, 0, 0 deg)"] ---|"pivot (Revolute)\n2 eqs | pi=[0,0], pj=[0,0.5]\nAllows Rz rotation"| P["pendulum (Moving)\nm=2 kg, Izz=0.18 kg*m^2\nPose: (0.5, 0, 90 deg)"]
    F["gravity (Force)\na = [0, -9.81, 0] m/s^2"] -.->|"Acts on COM"| P
```

### Degrees-of-Freedom Accounting (`sim.validate`)

| Term | Formula | Count |
|---|---|---|
| Total generalized coordinates $n_c$ | $3 \times 2\text{ bodies}$ ($x, y, \phi$ each) | **6** |
| Ground constraint equations | 1 planar `fixed` lock on `ground` | **3** |
| Joint constraint equations | 1 planar `revolute` (`pivot`) | **2** |
| Driver constraint equations | 0 drivers | **0** |
| Total constraint equations $n_m$ | $3 + 2 + 0$ | **5** |
| **Net Degrees of Freedom** | $\text{DOF} = n_c - n_m = 6 - 5$ | **1** |

---

## 3. Forces, Springs & Supporting Elements

- **Gravity Force (`gravity`):** `type = gravity`, `enabled = true`, acceleration $\mathbf{g} = [0, -9.81, 0]\text{ m/s}^2$. Applies downward weight $W = m g = 2 \times 9.81 = 19.62\text{ N}$ at the `pendulum` center of mass. (`settings.gravity` is kept at `[0, 0, 0]` because gravity is supplied by this explicit force entity.)
- **Spring-Dampers / Drivers / Colliders / Sensors / Signal Blocks:** None (0 each).
- **Visual Meshes:** `ground` uses `meshes/clevis_pedestal.glb` and `pendulum` uses `meshes/pendulum_arm_1m.glb` for realistic PBR rendering in **Meshes** display mode.

---

## 4. Constraint Equations & Mechanics

### Exact Planar Revolute Constraints (`msim::planar::revolute`)

With planar rotation matrix $\mathbf{A}(\phi) = \begin{bmatrix}\cos\phi & -\sin\phi \\ \sin\phi & \cos\phi\end{bmatrix}$ and its derivative $\mathbf{B}(\phi) = \begin{bmatrix}-\sin\phi & -\cos\phi \\ \cos\phi & -\sin\phi\end{bmatrix}$, `pivot` enforces two holonomic position equations:

$$
\mathbf{C}^{\text{rev}}(\mathbf{q}_i, \mathbf{q}_j) = \mathbf{R}_i + \mathbf{A}_i\mathbf{P}_i - \mathbf{R}_j - \mathbf{A}_j\mathbf{P}_j = \mathbf{0}
$$

Because `ground` is held stationary at $(\mathbf{R}_i = \mathbf{0}, \phi_i = 0)$ and $\mathbf{P}_i = \mathbf{0}$, $\mathbf{P}_j = [0, d]^T$ with $d = 0.5\text{ m}$, this reduces to the circular locus of the pendulum center of mass:

$$
\begin{bmatrix} -x_j + d\sin\phi_j \\ -y_j - d\cos\phi_j \end{bmatrix} = \mathbf{0}
\quad \Longleftrightarrow \quad
x_j = d\sin\phi_j, \qquad y_j = -d\cos\phi_j
$$

Differentiating once and twice yields the Jacobian blocks and acceleration right-hand side used by `msim-core`:

$$
\mathbf{C}_{\mathbf{q}_i}^{\text{rev}} = \begin{bmatrix} \mathbf{I}_2 & \mathbf{B}_i\mathbf{P}_i \end{bmatrix}, \qquad
\mathbf{C}_{\mathbf{q}_j}^{\text{rev}} = \begin{bmatrix} -\mathbf{I}_2 & -\mathbf{B}_j\mathbf{P}_j \end{bmatrix}, \qquad
\boldsymbol{\gamma}^{\text{rev}} = \dot{\phi}_i^2\mathbf{A}_i\mathbf{P}_i - \dot{\phi}_j^2\mathbf{A}_j\mathbf{P}_j
$$

In dynamics, the 2-component Lagrange multiplier vector $\boldsymbol{\lambda} \in \mathbb{R}^2$ represents the world-frame hinge reaction force exerted by `ground` on `pendulum`.

### Resulting Compound Pendulum Dynamics

Taking moments about the fixed pivot $O$ yields the exact nonlinear single-DOF equation of motion:

$$
I_O \ddot{\phi} + m g d \sin\phi = 0, \qquad I_O = I_{zz} + m d^2 = 0.18 + 2(0.5)^2 = 0.68\text{ kg}\cdot\text{m}^2
$$

Key analytical predictions for release from rest at $\phi_0 = \pi/2$ ($y_0 = 0$):

- **Small-angle natural frequency:** $\omega_0 = \sqrt{m g d / I_O} = \sqrt{9.81 / 0.68} \approx 3.7982\text{ rad/s}$ ($T_0 \approx 1.654\text{ s}$).
- **Exact $90^\circ$ large-amplitude period:** $T = T_0 \cdot \frac{2}{\pi} K(\sin 45^\circ) \approx 1.654 \times 1.1803 \approx 1.953\text{ s}$, so over $4.0\text{ s}$ the arm executes slightly more than two complete back-and-forth cycles.
- **Peak angular speed at bottom dead center ($\phi = 0$, $y = -0.5\text{ m}$):**

$$
\dot{\phi}_{\max} = \sqrt{\frac{2 m g d}{I_O}} = \sqrt{\frac{2(2)(9.81)(0.5)}{0.68}} \approx 5.3715\text{ rad/s}, \qquad
v_{x,\max} = d\dot{\phi}_{\max} \approx 2.6857\text{ m/s}
$$

- **Peak vertical pin reaction at bottom dead center:** $R_{y,\max} = m g + m d \dot{\phi}_{\max}^2 \approx 19.62 + 28.85 = 48.47\text{ N}$ (nearly $2.5\times$ the pendulum's static weight).

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Model:** Choose **File > Open** and load `assets/examples/joints/revolute_joint.msim` (or run `msim-editor --open assets/examples/joints/revolute_joint.msim`).
2. **Inspect the Joint Glyph & Local Anchors:**
   - Select `pivot` in the **Model** tree under **Joints**. In **Properties**, examine `body_i = ground`, `body_j = pendulum`, `pi = [0, 0, 0]`, and `pj = [0, 0.5, 0]`.
   - Switch the Viewport display toggle from **Meshes** to **Shapes and wires** to see the planar revolute disc glyph centered at $(0, 0, 0)$ connecting the pedestal origin to the pendulum center of mass.
3. **Validate Before Running:** Check the **Status Bar** (or click **Model > Validate**). Confirm `1 DOF`, `0 errors`, `0 warnings`, and near-zero assembly residual.
4. **Run the Simulation:** Press **F5** (Play) to integrate 400 steps over $4.0\text{ s}$. Use the **Timeline** scrubber to step cleanly across bottom dead center ($\phi = 0$, $t \approx 0.49\text{ s}$) and both horizontal turnarounds ($\phi = \pm 90^\circ$).
5. **Inspect Motion, Reactions & Constraint Matrices:**
   - Open **Plot 1** and plot `pendulum.position.phi` and `pendulum.velocity.phi` versus time to observe the non-sinusoidal large-amplitude swing and $\pm 5.3715\text{ rad/s}$ peak speed.
   - Plot the joint reaction force signals for `pivot` to observe the vertical pin load surging from $< 19.62\text{ N}$ near the horizontal release up to $\approx 48.5\text{ N}$ at the bottom of the swing.
   - Open the **Matrices** panel at any timeline frame to inspect the $2\times 6$ revolute block inside $\mathbf{C}_q$ and confirm full row rank.

---

## 6. Verified Simulation Results

Results verified by running `assets/examples/joints/revolute_joint.msim` headlessly through `msim-editor` (`sim.validate` + `sim.run` + `analysis.energy` + `analysis.signal`):

- **Validation:** `valid = true`, 0 errors, 0 warnings, `initial_constraint_error = 3.0616e-17`, `initial_velocity_error = 0`.
- **Run Summary:** `state = finished`, `400 / 400` steps (`final_time = 4.0 s`, `401` samples, `0` invalid samples, `62` recorded signals).
- **Final-Step Constraint Compliance:** Max position residual $= 7.8509 \times 10^{-13}$, max velocity residual $= 2.5953 \times 10^{-11}$.
- **Energy Balance (`analysis.energy`):**
  - Kinetic Energy: $0 \to 0.6361\text{ J}$ | Potential Energy: $0 \to -0.6361\text{ J}$ | Elastic: $0\text{ J}$
  - Total Mechanical Energy: $0 \to 8.6074 \times 10^{-10}\text{ J}$ | Dissipated: $0\text{ J}$ | `balance_drift = 1.3697e-08 J`

### Key Recorded Signals

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `pendulum.position.x` | `length` (m) | `0.5` | `0.4989` | `-0.5` | `0.5` | `0.0131` | `0.4109` |
| `pendulum.position.y` | `length` (m) | `0` | `-0.0324` | `-0.5` | `0` | `-0.2228` | `0.2849` |
| `pendulum.position.phi` | `angle` (rad) | `1.5708` | `1.5059` | `-1.5708` | `1.5708` | `0.0405` | `1.1403` |
| `pendulum.velocity.x` | `velocity` (m/s) | `0` | `-0.0443` | `-2.6857` | `2.6852` | `-0.0003` | `1.3878` |
| `pendulum.velocity.y` | `velocity` (m/s) | `0` | `-0.6825` | `-1.6662` | `1.6662` | `-0.0089` | `1.135` |
| `pendulum.velocity.phi` | `angular_velocity` (rad/s) | `0` | `-1.3678` | `-5.3715` | `5.3711` | `-0.0179` | `3.5856` |

Notice how the simulated peak speeds ($|\dot{\phi}|_{\max} = 5.3715\text{ rad/s}$ and $|v_x|_{\max} = 2.6857\text{ m/s}$) match the exact analytical conservation-of-energy values to five significant digits while total mechanical energy remains conserved to $< 10^{-8}\text{ J}$.

---

## 7. Experiments to Try

1. **Test Small-Angle vs. Large-Angle Period Shift:** Select `pendulum`, set `angle = 0.1745` ($10^\circ$) and update its initial `Transform.position` to `[0.5*sin(10 deg), -0.5*cos(10 deg), 0]` = `[0.08682, -0.49240, 0]` so `pivot` remains assembled. Re-run and open the **Spectrum** panel on `pendulum.position.phi` to see the fundamental frequency shift up from $\approx 0.512\text{ Hz}$ ($90^\circ$ release) to $\approx 0.605\text{ Hz}$ (the small-angle limit $\omega_0 / 2\pi$).
2. **Launch Over the Top (Full Rotation):** Restore the $90^\circ$ start pose and give `pendulum` an initial angular velocity $\omega_z = +6.0\text{ rad/s}$ alongside the consistent COM velocity $\mathbf{v} = [0, +3.0, 0]\text{ m/s}$ (so $\mathbf{v}_{\text{pin}} = \mathbf{0}$). Run the simulation and watch `pendulum.position.phi` climb monotonically past $180^\circ$ in continuous full-circle rotation.
3. **Add Joint Damping with a Torsional Spring-Damper:** Add a **Torsional Spring-Damper** (`Force` with `type = torsional_spring_damper`) between `ground` and `pendulum` with $k_\theta = 0$, $c_\theta = 0.25\text{ N}\cdot\text{m}\cdot\text{s/rad}$, and observe the exponentially decaying oscillation envelope and rising dissipated energy in **Plot 1**.

---

**Related Pages:** [Example Library Catalog](../index.md) | [Modeling Basics](../../modeling-basics.md) | [Next Joint: Prismatic Joint](prismatic_joint.md)
