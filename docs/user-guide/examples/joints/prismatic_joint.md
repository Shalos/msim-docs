# Prismatic Joint (`prismatic_joint.msim`)

A single-degree-of-freedom (1-DOF) planar translational slider demonstration in which a linear carriage is constrained to translate without rotating along a horizontal rail while oscillating under a damped return spring.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/joints/prismatic_joint.msim` |
| **Category** | Joints (`joint`, `prismatic`, `planar`, `spring-damper`) |
| **Mode & Up-Axis** | Planar (2D, X–Y plane, rotation about $+Z$), Y-up |
| **Analysis Type** | Dynamic (fixed-step RK4 DAE) |
| **Verified Entities** | 2 bodies (1 ground, 1 moving), 1 joint, 1 linear spring-damper, 1 force element (5 entities total) |
| **Coordinates / Constraints / DOF** | 6 coordinates, 5 constraint equations, **1 DOF** |
| **Duration & Step Size** | $t_{\text{end}} = 4.0\text{ s}$, $\Delta t = 0.01\text{ s}$ (400 steps, 401 samples) |
| **Gravity** | `settings.gravity = [0, 0, 0]`; `gravity` force entity $[0, -9.81, 0]\text{ m/s}^2$ |
| **Baumgarte Stabilization** | Enabled: $\alpha = 10$, $\beta = 10$ (`kinematic_tolerance = 0.0001`) |
| **Units** | `mks` (`m`, `s`, `N`, angle display: `degrees`) |
| **Joint Highlighted** | `linear_guide` — Planar **Prismatic** (`prismatic`), removes 1 transverse translation + 1 rotation, leaves 1 axial translation |

---

## 1. Physical Overview & Joint Purpose

A **prismatic (translational / slider) joint** restricts one rigid body to slide purely along a straight guide line fixed on a second body without rotating relative to it. In planar (2D) mechanics:

- **Motions removed (2 DOF):** Translation perpendicular to the guide axis, and relative in-plane rotation $\phi_j - \phi_i$.
- **Motion allowed (1 DOF):** Pure linear translation along the guide direction $\mathbf{Q}_i - \mathbf{P}_i$.

In `prismatic_joint.msim`, `carriage` starts displaced $+0.55\text{ m}$ from equilibrium along the horizontal $+X$ rail (`ground`). A stretched linear spring-damper (`return_spring`) pulls it back toward $x = 0\text{ m}$, producing a classical lightly underdamped 1-DOF linear oscillation while the prismatic guide supports the carriage's full $19.62\text{ N}$ vertical weight and prevents any pitching rotation.

> **Underlying Theory:** For the complete derivation of the planar prismatic guide-normal construction, $2\times 3$ Jacobian blocks, velocity-quadratic acceleration RHS $\gamma_1^{\text{pris}}$, and implementation notes (`msim-core/include/msim/2D/constraints/prismatic2d.h`), see [Lecture 2: Planar Kinematic Constraints (§2.3 Prismatic Joint)](../../../technical/msim-core/02-planar-constraints.md).

---

## 2. Model Anatomy (Bodies, Attachment Points & Joints)

### Rigid Bodies

| Body Name | Ground | Mass $m$ (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Position $[x, y, z]$ (m) | Initial Orientation | Initial Velocity $\mathbf{v}$ / $\boldsymbol{\omega}$ | Gravity | Visual Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | `1` | `[1, 1, 1]` | `[0, 0, 0]` | $\phi = 0\text{ rad}$ ($0^\circ$, `use_angle = false`), $q = [1, 0, 0, 0]$ | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | Yes | `meshes/linear_rail_2m.glb` |
| `carriage` | No | `2` | `[1, 1, 0.05]` | `[0.55, 0, 0]` | $\phi = 0\text{ rad}$ ($0^\circ$, `use_angle = false`), $q = [1, 0, 0, 0]$ | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | Yes | `meshes/linear_carriage.glb` |

### Attachment Points

This model defines **0** separate `AttachmentPoint` child entities; all joint and spring endpoints are stored as local coordinate vectors.

### Kinematic Joints

| Joint Name | Type | Base Body (`body_i`) | Follower Body (`body_j`) | `pi` (local $i$, m) | `qi` (local $i$, m) | `pj` (local $j$, m) | `qj` (local $j$, m) | Length | Constraints Removed |
|---|---|---|---|---|---|---|---|---|---|
| `linear_guide` | `prismatic` | `ground` | `carriage` | `[-0.45, 0, 0]` | `[0.55, 0, 0]` | `[0, 0, 0]` | `[1, 0, 0]` | `0` | **2** (transverse $y$, rotation $\phi$) |

*Guide-axis check:* On `ground`, the guide vector is $\mathbf{Q}_i - \mathbf{P}_i = [0.55 - (-0.45), 0]^T = [1, 0]^T$ (unit length along $+X$). At $t = 0$, `carriage` sits at $[0.55, 0]$ directly on the guide line through $\mathbf{P}_i$ and $\mathbf{Q}_i$ with $\phi_i - \phi_j = 0$, giving `initial_constraint_error = 0`.

### Mechanism Topology

```mermaid
flowchart LR
    G["ground (Ground)\nFixed 3 eqs\n2 m horizontal rail"] ---|"linear_guide (Prismatic)\n2 eqs | Axis: +X\nAllows X translation only"| C["carriage (Moving)\nm=2 kg, Izz=0.05 kg*m^2\nStart: x = +0.55 m"]
    G -.-|"return_spring (Spring-Damper)\nk=25 N/m, c=0.8 N*s/m, l0=0.9 m\npi=[-0.9,0], pj=[0,0]"| C
    F["gravity (Force)\na = [0, -9.81, 0] m/s^2"] -.->|"Supported by rail normal"| C
```

### Degrees-of-Freedom Accounting (`sim.validate`)

| Term | Formula | Count |
|---|---|---|
| Total generalized coordinates $n_c$ | $3 \times 2\text{ bodies}$ ($x, y, \phi$ each) | **6** |
| Ground constraint equations | 1 planar `fixed` lock on `ground` | **3** |
| Joint constraint equations | 1 planar `prismatic` (`linear_guide`) | **2** |
| Driver constraint equations | 0 drivers | **0** |
| Total constraint equations $n_m$ | $3 + 2 + 0$ | **5** |
| **Net Degrees of Freedom** | $\text{DOF} = n_c - n_m = 6 - 5$ | **1** |

*(Note: `return_spring` is a compliant force element and removes 0 kinematic DOFs.)*

---

## 3. Forces, Springs & Supporting Elements

### Linear Spring-Damper

| Name | Body $i$ | Body $j$ | `pi` (local $i$, m) | `pj` (local $j$, m) | Stiffness $k$ (N/m) | Damping $c$ ($\text{N}\cdot\text{s/m}$) | Free Length $l_0$ (m) | Actuator Force (N) | Enabled |
|---|---|---|---|---|---|---|---|---|---|
| `return_spring` | `ground` | `carriage` | `[-0.9, 0, 0]` | `[0, 0, 0]` | `25` | `0.8` | `0.9` | `0` | Yes |

Because `pi = [-0.9, 0, 0]` and `l0 = 0.9 m`, the spring is completely relaxed when `carriage` sits at $x = 0\text{ m}$. At $t = 0$ ($x_0 = 0.55\text{ m}$), the initial length is $l(0) = 1.45\text{ m}$ (extension $\Delta l = +0.55\text{ m}$), storing initial elastic energy $U_e(0) = \frac{1}{2}k(\Delta l)^2 = \frac{1}{2}(25)(0.55)^2 = 3.78125\text{ J}$ and exerting $-13.75\text{ N}$ of restoring tension.

### Force Elements & Visuals

- **Gravity Force (`gravity`):** `type = gravity`, `enabled = true`, acceleration $[0, -9.81, 0]\text{ m/s}^2$. Acts vertically on `carriage` and is reacted cleanly by the horizontal rail's normal constraint force ($R_y \approx 19.62\text{ N}$).
- **Visual Meshes:** `ground` uses `meshes/linear_rail_2m.glb`; `carriage` uses `meshes/linear_carriage.glb`.
- **Drivers / Colliders / Sensors / Signal Blocks:** None (0 each).

---

## 4. Constraint Equations & Mechanics

### Exact Planar Prismatic Constraints (`msim::planar::prismatic`)

`msim::planar::prismatic` constructs a constant body-$i$-fixed normal vector $\mathbf{h}_i = \mathbf{A}(90^\circ)(\mathbf{Q}_i - \mathbf{P}_i)$ perpendicular to the slide axis, maps it to global coordinates $\mathbf{H}_i = \mathbf{A}_i\mathbf{h}_i$, and enforces two scalar equations:

$$
C_1^{\text{pris}} = \mathbf{H}_i^T \left(\mathbf{R}_i + \mathbf{A}_i\mathbf{Q}_i - \mathbf{R}_j - \mathbf{A}_j\mathbf{P}_j\right) = 0
$$

$$
C_2^{\text{pris}} = \phi_i - \phi_j - (\theta_i - \theta_j) = 0
$$

With `ground` fixed at $(\mathbf{R}_i = \mathbf{0}, \phi_i = 0)$, $\mathbf{P}_j = \mathbf{0}$, and $\theta_i - \theta_j = 0$, the constraints hold `carriage` at $\phi_j(t) \equiv 0$ and keep its COM on the straight line passing through $\mathbf{Q}_i = [0.55, 0]^T$ normal to $\mathbf{h}_i$. Defining the point-to-point connecting vector $\mathbf{R}_{ij} = \mathbf{R}_i + \mathbf{A}_i\mathbf{P}_i - \mathbf{R}_j - \mathbf{A}_j\mathbf{P}_j$, the Jacobian blocks are:

$$
\mathbf{C}_{\mathbf{q}_i}^{\text{pris}} = \begin{bmatrix} H_{i,x} & H_{i,y} & \mathbf{R}_{ij}^T\mathbf{B}_i\mathbf{h}_i + \mathbf{H}_i^T\mathbf{B}_i\mathbf{P}_i \\ 0 & 0 & 1 \end{bmatrix}, \qquad
\mathbf{C}_{\mathbf{q}_j}^{\text{pris}} = \begin{bmatrix} -H_{i,x} & -H_{i,y} & -\mathbf{H}_i^T\mathbf{B}_j\mathbf{P}_j \\ 0 & 0 & -1 \end{bmatrix}
$$

Because both bodies have zero angular velocity ($\dot{\phi}_i = \dot{\phi}_j = 0$), the acceleration right-hand side vanishes identically ($\boldsymbol{\gamma}^{\text{pris}} = \mathbf{0}$).

### Resulting Damped Linear Oscillator Mechanics

Along the unconstrained $X$ axis, `carriage` obeys the textbook linear second-order ODE:

$$
m\ddot{x} + c\dot{x} + k x = 0 \qquad (m = 2\text{ kg},\; c = 0.8\text{ N}\cdot\text{s/m},\; k = 25\text{ N/m})
$$

- **Undamped natural frequency:** $\omega_n = \sqrt{k / m} = \sqrt{12.5} \approx 3.5355\text{ rad/s}$ ($f_n \approx 0.5627\text{ Hz}$).
- **Damping ratio:** $\zeta = \frac{c}{2\sqrt{k m}} = \frac{0.8}{2\sqrt{50}} \approx 0.05657$ (lightly underdamped).
- **Damped natural frequency & period:** $\omega_d = \omega_n\sqrt{1 - \zeta^2} \approx 3.5299\text{ rad/s}$, $T_d = 2\pi / \omega_d \approx 1.780\text{ s}$.
- **First negative peak (at $t = T_d / 2 \approx 0.890\text{ s}$):** $x_{\min} \approx -x_0 e^{-\zeta\omega_n T_d/2} \approx -0.55\,e^{-0.178} \approx -0.460\text{ m}$, matching the verified simulation minimum of `-0.4592 m`.

> **Sub-Millimeter Lateral Slope Note (`msim-core` Issue C13):** In the verified output below, `carriage.position.y` varies slightly between `0` and `0.0008 m` ($0.8\text{ mm}$) across the $1.01\text{ m}$ travel range. As documented in [Lecture 2 (§2.3 Prismatic Joint)](../../../technical/msim-core/02-planar-constraints.md), `prismatic2d.h` rotates $\mathbf{Q}_i - \mathbf{P}_i$ by `90.0 * 3.14 / 180.0 = 1.57 rad` rather than $\pi/2 \approx 1.5707963\text{ rad}$, tilting the guide line by $7.96 \times 10^{-4}\text{ rad}$ ($0.0456^\circ$). Over $\Delta x = 1.009\text{ m}$ of leftward travel from $\mathbf{Q}_i = [0.55, 0]$, that exact angle produces $\Delta y \approx 7.96\times 10^{-4} \times 1.009 = 0.00080\text{ m}$ while satisfying the solver's constraint equation $C_1^{\text{pris}} = 0$ to $10^{-19}$ precision.

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Model:** Load `assets/examples/joints/prismatic_joint.msim` via **File > Open**.
2. **Inspect the Slide Guide & Return Spring:**
   - Select `linear_guide` in **Model > Joints** to inspect its local rail points `pi = [-0.45, 0, 0]` and `qi = [0.55, 0, 0]` on `ground`, and `pj = [0, 0, 0]`, `qj = [1, 0, 0]` on `carriage`.
   - Toggle the Viewport display mode to **Shapes and wires** to see the prismatic rail-and-block glyph alongside the helical coil rendering of `return_spring`.
   - Select `return_spring` in **Model > Spring-Dampers** to inspect $k = 25\text{ N/m}$, $c = 0.8\text{ N}\cdot\text{s/m}$, and $l_0 = 0.9\text{ m}$.
3. **Validate & Simulate:** Confirm `1 DOF` and `initial_constraint_error = 0` via **Model > Validate**, then press **F5** to run 400 steps ($4.0\text{ s}$).
4. **Analyze the Damped Oscillation:**
   - Open **Plot 1** and plot `carriage.position.x` and `carriage.velocity.x` to view the exponentially decaying harmonic waveform.
   - Add `return_spring.spring_damper.force` and `return_spring.spring_damper.length` to confirm the linear restoring force peaking at `-13.75 N` at $t = 0$ and `+11.55 N` at maximum compression.
   - Switch to **Plot 1** in X–Y mode with `carriage.position.x` vs. `carriage.velocity.x` to observe the inward-spiraling damped phase portrait.
   - Open **Spectrum** on `carriage.position.x` to verify the resonant peak near $0.56\text{ Hz}$.

---

## 6. Verified Simulation Results

Results verified by running `assets/examples/joints/prismatic_joint.msim` headlessly through `msim-editor`:

- **Validation:** `valid = true`, 0 errors, 0 warnings, `initial_constraint_error = 0`, `initial_velocity_error = 0`.
- **Run Summary:** `state = finished`, `400 / 400` steps (`final_time = 4.0 s`, `401` samples, `0` invalid samples, `67` recorded signals).
- **Final-Step Constraint Compliance:** Max position residual $= 1.0842 \times 10^{-19}$, max velocity residual $= 8.6736 \times 10^{-19}$.
- **Energy Balance (`analysis.energy`):**
  - Kinetic Energy: $0 \to 0.7639\text{ J}$ | Potential Energy: $0 \to 0.0083\text{ J}$ | Elastic Energy: $3.7813 \to 0.0045\text{ J}$
  - Total Mechanical Energy: $3.7813 \to 0.7767\text{ J}$ | Dissipated Energy: $0 \to 3.0046\text{ J}$ | `balance_drift = 7.7345e-05 J`

### Key Recorded Signals

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `carriage.position.x` | `length` (m) | `0.55` | `0.019` | `-0.4592` | `0.55` | `0.023` | `0.2772` |
| `carriage.position.y` | `length` (m) | `0` | `0.0004` | `0` | `0.0008` | `0.0004` | `0.0005` |
| `carriage.position.phi` | `angle` (rad) | `0` | `0` | `0` | `0` | `0` | `0` |
| `carriage.velocity.x` | `velocity` (m/s) | `0` | `-0.874` | `-1.7826` | `1.492` | `-0.1335` | `0.9683` |
| `carriage.velocity.y` | `velocity` (m/s) | `0` | `0.0007` | `-0.0012` | `0.0014` | `0.0001` | `0.0008` |
| `carriage.velocity.phi` | `angular_velocity` (rad/s) | `0` | `0` | `0` | `0` | `0` | `0` |
| `return_spring.spring_damper.length` | `length` (m) | `1.45` | `0.919` | `0.4408` | `1.45` | `0.923` | `0.9635` |
| `return_spring.spring_damper.force` | `force` (N) | `-13.75` | `0.2248` | `-13.75` | `11.5529` | `-0.4683` | `6.8649` |

---

## 7. Experiments to Try

1. **Critically Damp the Carriage:** Select `return_spring` and change the damping coefficient from $c = 0.8$ to the critical value $c_{\text{crit}} = 2\sqrt{k m} = 2\sqrt{50} \approx 14.14\text{ N}\cdot\text{s/m}$. Re-run and verify in **Plot 1** that `carriage.position.x` approaches $0\text{ m}$ monotonically without any overshoot.
2. **Incline the Prismatic Rail:** Tilt the rail by $30^\circ$ by updating `linear_guide` (`pi = [0, 0, 0]`, `qi = [0.8660, 0.5, 0]`), rotating `carriage` to `angle = 0.5236 rad` ($30^\circ$) at a point on the inclined line, and re-orienting `return_spring` along the slope. Observe how gravity shifts the static equilibrium downward along the rail by $\Delta s = m g \sin 30^\circ / k = 0.3924\text{ m}$.
3. **Apply a Constant Actuator Bias Force:** In `return_spring`, set **Actuator Force** to `+5.0 N` (pushing the carriage right). Re-run and confirm that the oscillation now centers around the shifted equilibrium $x_{\text{eq}} = F_{\text{act}} / k = +0.20\text{ m}$.

---

**Related Pages:** [Previous Joint: Revolute Joint](revolute_joint.md) | [Example Library Catalog](../index.md) | [Next Joint: Fixed Joint](fixed_joint.md)
