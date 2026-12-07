# Distance Joint (`distance_joint.msim`)

A five-degree-of-freedom (5-DOF) spatial demonstration of a rigid massless link (**distance / spherical–spherical joint**) constraining a pendulum bob to move on a fixed $0.85\text{ m}$ sphere around an overhead tower anchor while leaving all three body rotations completely unconstrained.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/joints/distance_joint.msim` |
| **Category** | Joints (`joint`, `distance`, `spatial`, `conical-pendulum`) |
| **Mode & Up-Axis** | Spatial (3D), Y-up |
| **Analysis Type** | Dynamic (fixed-step RK4 DAE) |
| **Verified Entities** | 2 bodies (1 ground, 1 moving), 1 joint, 1 force element (4 entities total) |
| **Coordinates / Constraints / DOF** | 12 coordinates, 7 constraint equations, **5 DOF** |
| **Duration & Step Size** | $t_{\text{end}} = 3.5\text{ s}$, $\Delta t = 0.005\text{ s}$ (700 steps, 701 samples) |
| **Gravity** | `settings.gravity = [0, 0, 0]`; `gravity` force entity $[0, -9.81, 0]\text{ m/s}^2$ |
| **Baumgarte Stabilization** | Enabled: $\alpha = 1$, $\beta = 1$ (`kinematic_tolerance = 0.0001`) |
| **Units** | `mks` (`m`, `s`, `N`, angle display: `degrees`) |
| **Joint Highlighted** | `tether` — Spatial **Distance** (`distance`), removes 1 radial translational DOF, leaves 5 DOFs (2 spherical-surface translations + 3 rotations) |

---

## 1. Physical Overview & Joint Purpose

A **distance (spherical–spherical / massless tie-rod) joint** enforces a single scalar algebraic condition: the Euclidean distance between point $\mathbf{P}_i$ on body $i$ and point $\mathbf{P}_j$ on body $j$ must equal a fixed positive constant $L$. Physically, it models a rigid, massless rod with ball-and-socket joints at both ends—without introducing an extra body or its 6 coordinates!

- **Motion removed (1 DOF):** Radial separation change along the line connecting $\mathbf{P}_i$ and $\mathbf{P}_j$ (constraining $\mathbf{P}_j$ to the sphere of radius $L$ centered at $\mathbf{P}_i$).
- **Motions allowed (5 DOF):** 2 tangential translational DOFs over the surface of the $L$-sphere, plus all 3 rotational DOFs of the connected body.

Because it removes only **1 DOF**, the `distance` joint is indispensable in 3D multibody modeling—both for modeling tie rods, pushrods, and suspension control links, and for preventing over-constrained mechanisms (as demonstrated in the [Universal Joint](universal_joint.md) example).

In `distance_joint.msim`, `bob` ($m = 1.2\text{ kg}$) is tethered at distance $L = 0.85\text{ m}$ from the origin and launched tangentially at $v_z = 2.2\text{ m/s}$—faster than the steady conical-pendulum speed—causing it to sweep out an elevated 3D orbital band on the lower hemisphere while remaining completely non-rotating because the tether attaches directly at its center of mass.

> **Underlying Theory:** For the exact squared-distance constraint $\mathbf{d}^T\mathbf{d} - L^2 = 0$, $1\times 6$ quasi-velocity Jacobian blocks, and acceleration RHS implemented in `msim-core/include/msim/3D/constraints/distance.h`, see [Lecture 3: Spatial Constraint Primitives & Joints (§3.6 Distance Joint)](../../../technical/msim-core/03-spatial-constraints.md).

---

## 2. Model Anatomy (Bodies, Attachment Points & Joints)

### Rigid Bodies

| Body Name | Ground | Mass $m$ (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Position $[x, y, z]$ (m) | Initial Orientation Quat $[w, x, y, z]$ | Initial Velocity $\mathbf{v}$ (m/s) / $\boldsymbol{\omega}'$ (rad/s) | Gravity | Visual Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | `1` | `[1, 1, 1]` | `[0, 0, 0]` | `[1, 0, 0, 0]` ($0^\circ$, identity) | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega}' = [0, 0, 0]$ | Yes | `meshes/distance_tower.glb` |
| `bob` | No | `1.2` | `[0.01, 0.01, 0.01]` | `[0.45, -0.7211, 0]` | `[1, 0, 0, 0]` ($0^\circ$, identity) | $\mathbf{v} = [0, 0, 2.2]$, $\boldsymbol{\omega}' = [0, 0, 0]$ | Yes | `meshes/distance_bob.glb` |

### Attachment Points

This model defines **0** separate `AttachmentPoint` child entities; both tether endpoints are set to `[0, 0, 0]` directly on `tether`.

### Kinematic Joints

| Joint Name | Type | Base Body (`body_i`) | Follower Body (`body_j`) | `pi` (local $i$, m) | `qi` (local $i$, m) | `pj` (local $j$, m) | `qj` (local $j$, m) | Length $L$ (m) | Constraints Removed |
|---|---|---|---|---|---|---|---|---|---|
| `tether` | `distance` | `ground` | `bob` | `[0, 0, 0]` | `[0, 0, 0]` | `[0, 0, 0]` | `[0, 0, 0]` | `0.85` | **1** ($\|\mathbf{d}\| = 0.85\text{ m}$) |

*Assembly & velocity consistency check at $t = 0$:*
- **Distance:** $\|\mathbf{d}_0\| = \sqrt{0.45^2 + (-0.72111)^2 + 0^2} = \sqrt{0.2025 + 0.5200} = \sqrt{0.7225} = 0.8500\text{ m} = L$ (`initial_constraint_error = 0`).
- **Velocity orthogonality:** $\mathbf{d}_0 \cdot \mathbf{v}_0 = [0.45, -0.72111, 0] \cdot [0, 0, 2.2] = 0$ (`initial_velocity_error = 0`).

### Mechanism Topology

```mermaid
flowchart LR
    G["ground (Ground)\nFixed 6 eqs\nOverhead boom anchor (0,0,0)"] ---|"tether (Distance)\n1 eq | pi=[0,0,0], pj=[0,0,0], L=0.85 m\nRemoves radial motion only (5 DOF left)"| B["bob (Moving)\nm=1.2 kg, I=[0.01, 0.01, 0.01]\nStart: [0.45, -0.7211, 0], vz=2.2 m/s"]
    F["gravity (Force)\na = [0, -9.81, 0] m/s^2"] -.->|"Acts on COM"| B
```

### Degrees-of-Freedom Accounting (`sim.validate`)

| Term | Formula | Count |
|---|---|---|
| Total generalized coordinates $n_c$ | $6 \times 2\text{ bodies}$ (3 trans + 3 rot each) | **12** |
| Ground constraint equations | 1 spatial `fixed` lock on `ground` | **6** |
| Joint constraint equations | 1 spatial `distance` (`tether`) | **1** |
| Driver constraint equations | 0 drivers | **0** |
| Total constraint equations $n_m$ | $6 + 1 + 0$ | **7** |
| **Net Degrees of Freedom** | $\text{DOF} = n_c - n_m = 12 - 7$ | **5** |

---

## 3. Forces, Springs & Supporting Elements

- **Gravity Force (`gravity`):** `type = gravity`, `enabled = true`, acceleration $[0, -9.81, 0]\text{ m/s}^2$. Applies weight $W = 1.2 \times 9.81 = 11.772\text{ N}$ vertically downward on `bob`.
- **Visual Meshes:** `ground` uses `meshes/distance_tower.glb`; `bob` uses `meshes/distance_bob.glb`.
- **Spring-Dampers / Drivers / Colliders / Sensors / Signal Blocks:** None (0 each).

---

## 4. Constraint Equations & Mechanics

### Exact Spatial Distance Constraint (`msim::spatial::distance`)

Let $\mathbf{d} = \mathbf{R}_j + \mathbf{A}_j\mathbf{P}_j - \mathbf{R}_i - \mathbf{A}_i\mathbf{P}_i$ be the world-frame vector from $\mathbf{P}_i$ to $\mathbf{P}_j$. To avoid square roots and division by $\|\mathbf{d}\|$, `msim-core` enforces the squared-distance equation:

$$
\Phi^{\text{dist}} = \mathbf{d}^T\mathbf{d} - L^2 = 0
$$

Differentiating once and twice with respect to the 6-quasi-velocity vectors yields the exact $1\times 6$ Jacobian blocks and scalar acceleration RHS:

$$
\mathbf{\Phi}_{\mathbf{q}_i}^{\text{dist}} = \begin{bmatrix} -2\mathbf{d}^T & +2\mathbf{d}^T\mathbf{A}_i\tilde{\mathbf{P}}_i \end{bmatrix}, \qquad
\mathbf{\Phi}_{\mathbf{q}_j}^{\text{dist}} = \begin{bmatrix} +2\mathbf{d}^T & -2\mathbf{d}^T\mathbf{A}_j\tilde{\mathbf{P}}_j \end{bmatrix}
$$

$$
\gamma^{\text{dist}} = -2\dot{\mathbf{d}}^T\dot{\mathbf{d}} - 2\mathbf{d}^T\left(\mathbf{A}_j\tilde{\boldsymbol{\omega}}'_j\tilde{\boldsymbol{\omega}}'_j\mathbf{P}_j - \mathbf{A}_i\tilde{\boldsymbol{\omega}}'_i\tilde{\boldsymbol{\omega}}'_i\mathbf{P}_i\right)
$$

*Note on physical tension:* Because $-\mathbf{\Phi}_{\mathbf{q}_j}^T\lambda$ applies $-2\lambda\mathbf{d}$ to body $j$, the axial rod tension magnitude is $T_{\text{rod}} = 2 L |\lambda|$.

### Resulting Orbital & Non-Spinning Mechanics

1. **Zero Rotation Throughout Motion:** Because $\mathbf{P}_j = \mathbf{0}$ (the tether terminates directly at `bob`'s center of mass), the rotational Jacobian column $-2\mathbf{d}^T\mathbf{A}_j\tilde{\mathbf{P}}_j = \mathbf{0}$. Neither the tether nor gravity exerts any torque about the COM, so $\boldsymbol{\omega}'(t) \equiv \mathbf{0}$ identically—the bob translates on the sphere without turning!
2. **Super-Conical Elevation Oscillations:** At the launch latitude ($r_0 = 0.45\text{ m}$, $y_0 = -0.7211\text{ m}$, $\theta_0 = \arcsin(0.45/0.85) \approx 31.97^\circ$), the steady circular conical-pendulum speed would be:
   $$
   v_{\text{conical}} = r_0\sqrt{\frac{g}{|y_0|}} = 0.45\sqrt{\frac{9.81}{0.7211}} \approx 1.6598\text{ m/s}
   $$
   Because `bob` is launched faster at $v_{z,0} = 2.2\text{ m/s} > 1.66\text{ m/s}$, outward centrifugal acceleration initially exceeds the inward component of gravity, lifting the bob upward from $y_{\min} = -0.7211\text{ m}$ to an upper turning parallel $y_{\max} = -0.6249\text{ m}$ ($\theta_{\max} = \arccos(0.6249/0.85) \approx 42.68^\circ$, horizontal radius $r_{\max} \approx 0.576\text{ m}$) and cycling smoothly between these two latitudes while conserving both mechanical energy ($E = 2.904 - 8.4889 = -5.5849\text{ J}$) and vertical angular momentum ($L_y = -m r_0 v_{z,0} = -1.188\text{ kg}\cdot\text{m}^2/\text{s}$).

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Model:** Choose **File > Open** and load `assets/examples/joints/distance_joint.msim`.
2. **Inspect the Massless Link Glyph & Length Parameter:**
   - Select `tether` in **Model > Joints**. Inspect `type = distance`, `pi = [0, 0, 0]`, `pj = [0, 0, 0]`, and `length = 0.85`.
   - Switch Viewport display to **Shapes and wires** to see the **rod-with-two-end-balls** distance-joint glyph connecting the tower apex to the bob center of mass.
3. **Validate & Run:** Check **Model > Validate** (`5 DOF`, 7 constraints on 12 coordinates, `initial_constraint_error = 0`), then press **F5** to integrate 700 steps ($\Delta t = 0.005\text{ s}$, $3.5\text{ s}$).
4. **Verify Spherical-Surface Orbit & Constant Radius:**
   - Orbit to a top-down view (press **`7`**) to see `bob` precessing smoothly around the tower while breathing radially between $r = 0.45\text{ m}$ and $r \approx 0.576\text{ m}$.
   - Open **Plot 1** and create a derived expression plot `sqrt({bob.position.x}^2 + {bob.position.y}^2 + {bob.position.z}^2)` to confirm the radial distance remains locked at exactly `0.85 m`.
   - Plot `bob.velocity.wx`, `bob.velocity.wy`, and `bob.velocity.wz` to verify zero rotation throughout the entire 3D orbit.

---

## 6. Verified Simulation Results

Results verified by running `assets/examples/joints/distance_joint.msim` headlessly through `msim-editor`:

- **Validation:** `valid = true`, 0 errors, 0 warnings, `initial_constraint_error = 0`, `initial_velocity_error = 0`.
- **Run Summary:** `state = finished`, `700 / 700` steps (`final_time = 3.5 s`, `701` samples, `0` invalid samples, `109` recorded signals).
- **Final-Step Constraint Compliance:** Max position residual $= 5.3613 \times 10^{-13}$, max velocity residual $= 3.0909 \times 10^{-13}$.
- **Energy Balance (`analysis.energy`):**
  - Kinetic Energy: $2.904 \to 1.8908\text{ J}$ | Potential Energy: $-8.4889 \to -7.4758\text{ J}$ | Elastic: $0\text{ J}$
  - Total Mechanical Energy: $-5.5849 \to -5.5849\text{ J}$ | Dissipated: $0\text{ J}$ | `balance_drift = 7.6197e-12 J`

### Key Recorded Signals

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `bob.position.x` | `length` (m) | `0.45` | `0.4557` | `-0.5721` | `0.5678` | `0.0255` | `0.3827` |
| `bob.position.y` | `length` (m) | `-0.7211` | `-0.635` | `-0.7211` | `-0.6249` | `-0.6713` | `0.6722` |
| `bob.position.z` | `length` (m) | `0` | `0.334` | `-0.5276` | `0.5702` | `0.0244` | `0.3524` |
| `bob.velocity.x` | `velocity` (m/s) | `0` | `-1.2073` | `-2.122` | `2.1992` | `0.0008` | `1.3784` |
| `bob.velocity.y` | `velocity` (m/s) | `0` | `-0.1893` | `-0.3117` | `0.3117` | `0.0244` | `0.2178` |
| `bob.velocity.z` | `velocity` (m/s) | `2.2` | `1.2876` | `-2.1067` | `2.2` | `0.0978` | `1.384` |
| `bob.velocity.wx` | `angular_velocity` (rad/s) | `0` | `0` | `0` | `0` | `0` | `0` |
| `bob.velocity.wy` | `angular_velocity` (rad/s) | `0` | `0` | `0` | `0` | `0` | `0` |
| `bob.velocity.wz` | `angular_velocity` (rad/s) | `0` | `0` | `0` | `0` | `0` | `0` |

---

## 7. Experiments to Try

1. **Achieve an Exact Steady Conical Orbit:** Select `bob` and change its initial `linear_velocity` from `[0, 0, 2.2]` to the exact conical-equilibrium speed `[0, 0, 1.6598]`. Re-run and verify in **Plot 1** that `bob.position.y` remains completely flat at `-0.7211 m` while `bob.position.x` and `bob.position.z` trace a pure constant-radius circle!
2. **Exciting the 3 Rotational DOFs (Off-Center Tether):** Shift `tether`'s `pj` from `[0, 0, 0]` to `[0, 0.08, 0]` (an eyelet on top of the bob) and adjust `bob`'s initial position slightly downward by $0.08\text{ m}$ so $\|\mathbf{d}\| = 0.85\text{ m}$ stays satisfied. Now tether tension generates a restoring torque $\mathbf{P}_j \times \mathbf{F}$ that swings the bob like a double-hinged wrecking ball—watch `wx`, `wy`, and `wz` come alive!
3. **Compare Spherical vs. Distance Joints:** Contrast this 5-DOF model with [Spherical Joint](spherical_joint.md) (3 DOF). Add a second `distance` joint from a second tower point to `bob` (keeping it consistent with the initial pose) and watch DOF drop from **5** to **4** as the bob is constrained to the intersection circle of two spheres.

---

**Related Pages:** [Previous Joint: Cylindrical Joint](cylindrical_joint.md) | [Example Library Catalog](../index.md) | [Next Joint: Universal Joint](universal_joint.md)
