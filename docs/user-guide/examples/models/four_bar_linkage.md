# Four-Bar Linkage

A planar Grashof crank-rocker four-bar mechanism driven at constant input angular velocity, featuring a `Point of Interest` sensor on the coupler midpoint to record and visualize its closed algebraic coupler curve.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/models/four_bar_linkage.msim` |
| **Category** | Mechanism Models |
| **Mode & Up-Axis** | Planar 2D (`Y-up`, $XY$ plane, $Z$ out-of-plane) |
| **Analysis Type** | Kinematic |
| **Verified Topology** | 4 bodies (1 ground, 3 moving) · 4 revolute joints · 1 driver · 12 constraints · **0 DOF** |
| **Sensors & POIs** | 1 Point of Interest (`coupler_midpoint` on `coupler` at `[0, 0, 0]`) |
| **Time Settings** | Duration $t_{\text{end}} = 4.0\text{ s}$ · Step size $\Delta t = 0.01\text{ s}$ (400 steps) |
| **Solver & Stabilization** | Kinematic Newton-Raphson (`kinematic_tolerance = 0.0001`), Baumgarte $(\alpha = 10, \beta = 10)$ |
| **Units** | MKS (`m`, `s`, `N`; angles displayed in degrees) |
| **Key Features** | Closed-loop planar kinematics, Grashof crank-rocker proportions, inverse-dynamics driver torque (`crank_drive`), POI coupler-curve tracking |

---

## 1. Physical Overview & Learning Objectives

The **planar four-bar linkage** is the workhorse of mechanical engineering kinematics, appearing in windshield wipers, suspension linkages, sewing machines, and walking robots. Four rigid links (`ground`, `crank`, `coupler`, and `rocker`) are joined in a single closed loop by four revolute pin joints.

With link lengths $L_1 = 1.2\text{ m}$ (ground), $L_2 = 0.5\text{ m}$ (crank), $L_3 = 1.0\text{ m}$ (coupler), and $L_4 = 0.8\text{ m}$ (rocker), the linkage satisfies **Grashof's law** ($s + l < p + q$) with the shortest link serving as the input crank. As `crank_drive` rotates the crank continuously at $\omega_2 = 3\text{ rad/s}$, the output rocker oscillates smoothly back and forth without encountering toggle singularities, while the `coupler_midpoint` sensor traces a smooth closed **coupler curve**.

### Learning Objectives

- Formulate and verify closed-loop planar revolute constraints and kinematic mobility (see [Planar Constraints](../../../technical/msim-core/02-planar-constraints.md)).
- Understand how `msim-core` solves position, velocity, acceleration, and inverse-dynamics driver effort in a 0-DOF kinematic analysis (see [Kinematic Analysis](../../../technical/msim-core/04-kinematic-analysis.md)).
- Check Grashof's mobility criterion and transmission-angle bounds against simulated link motion.
- Use a **Point of Interest (POI)** sensor to track arbitrary points on moving bodies and plot coupler trajectories.

---

## 2. Model Anatomy (Bodies, Attachment Points & Joints)

### Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ (kg·m²) | Initial Position $[x, y, z]$ (m) | Initial Angle $\phi$ / Quat | Initial Velocity $\mathbf{v}$ / $\boldsymbol{\omega}$ | Gravity | Visual Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | $1.0$ | $[1, 1, 1]$ | $[0, 0, 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{0}$ / $\mathbf{0}$ | Yes | `meshes/four_bar_linkage/ground.glb` |
| `crank` | No | $1.0$ | $[1, 1, 0.02]$ | $[0.25, 0, 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{0}$ / $\mathbf{0}$ | No | `meshes/four_bar_linkage/crank.glb` |
| `coupler` | No | $1.5$ | $[1, 1, 0.12]$ | $[0.8036, 0.3973, 0]$ | $\phi = 0.9183\text{ rad}$ ($52.62^\circ$), $q = [0.8964, 0, 0, 0.4432]$ | $\mathbf{0}$ / $\mathbf{0}$ | No | `meshes/four_bar_linkage/coupler.glb` |
| `rocker` | No | $1.2$ | $[1, 1, 0.06]$ | $[1.1536, 0.3973, 0]$ | $\phi = 0.1163\text{ rad}$ ($6.67^\circ$), $q = [0.9983, 0, 0, 0.0581]$ | $\mathbf{0}$ / $\mathbf{0}$ | No | `meshes/four_bar_linkage/rocker.glb` |

> **Note:** Even in kinematic analysis, body masses and inertias ($I_{zz}$) are used by the inverse-dynamics post-step to compute exact joint reaction forces and the required actuator torque (`crank_drive.driver_effort.value`). Gravity is disabled (`[0, 0, 0]`).

### Joints

| Name | Type | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | Constraints Removed |
|---|---|---|---|---|---|---|
| `crank_pivot` | `revolute` | `ground` | `crank` | $[0, 0, 0]$ | $[-0.25, 0, 0]$ | 2 |
| `crank_pin` | `revolute` | `crank` | `coupler` | $[0.25, 0, 0]$ | $[-0.5, 0, 0]$ | 2 |
| `rocker_pin` | `revolute` | `coupler` | `rocker` | $[0.5, 0, 0]$ | $[0, 0.4, 0]$ | 2 |
| `rocker_pivot` | `revolute` | `ground` | `rocker` | $[1.2, 0, 0]$ | $[0, -0.4, 0]$ | 2 |

The local joint anchors define the four effective link lengths directly:

- **Ground ($L_1$):** $\|[1.2, 0] - [0, 0]\| = 1.2\text{ m}$
- **Crank ($L_2$):** $\|[0.25, 0] - [-0.25, 0]\| = 0.5\text{ m}$
- **Coupler ($L_3$):** $\|[0.5, 0] - [-0.5, 0]\| = 1.0\text{ m}$
- **Rocker ($L_4$):** $\|[0, 0.4] - [0, -0.4]\| = 0.8\text{ m}$

> **Note:** This example defines **0 attachment points**; `coupler_midpoint` is a standalone Point of Interest referencing `coupler` at local `[0, 0, 0]`.

### Degrees-of-Freedom Accounting

Matches `sim.validate` (`valid = True`, 0 errors, 0 warnings):

| Contribution | Count | Calculation |
|---|---|---|
| Planar generalized coordinates | $+12$ | $4\text{ bodies} \times 3\text{ planar coordinates}$ |
| Ground lock constraints | $-3$ | $1\text{ fixed body} \times 3$ |
| Revolute joint constraints | $-8$ | $4\text{ joints} \times 2\text{ equations}$ |
| Motion driver constraint | $-1$ | `crank_drive` on `crank.phi` |
| **Net Degrees of Freedom** | **$0$** | $12 - 12 = 0$ (fully determined kinematic system) |

### Kinematic Topology

```mermaid
flowchart LR
    G["ground (fixed)<br/>L_1 = 1.2 m"]
    C["crank<br/>L_2 = 0.5 m<br/>Driver: phi = 3*t"]
    P["coupler<br/>L_3 = 1.0 m"]
    R["rocker<br/>L_4 = 0.8 m"]
    POI["coupler_midpoint<br/>(POI at [0, 0, 0])"]

    G -- "crank_pivot (Revolute)" --> C
    C -- "crank_pin (Revolute)" --> P
    P -- "rocker_pin (Revolute)" --> R
    R -- "rocker_pivot (Revolute)" --> G
    P -. "tracks pose & vel" .-> POI
```

---

## 3. Forces, Drivers, Sensors, Plots & Analysis Elements

### Motion Drivers

| Name | Target Body | Coordinate | Expression | Constant Rate |
|---|---|---|---|---|
| `crank_drive` | `crank` | `phi` | `3*t` | $\dot{\phi}_2 = 3.0\text{ rad/s}$ ($\approx 28.65\text{ rpm}$, period $T = 2\pi/3 \approx 2.094\text{ s}$) |

### Points of Interest (Sensors / Trails)

| Name | Parent Body | Attachment Point Ref | Local Position $[x, y, z]$ | Recorded Signals |
|---|---|---|---|---|
| `coupler_midpoint` | `coupler` | None | $[0, 0, 0]$ | `point_position.{x,y}`, `point_velocity.{x,y}` (plus accelerations) |

- **Forces / Spring-Dampers / Colliders / Signal Blocks / Scripts:** None (141 signals recorded automatically).

---

## 4. Governing Equations & Mechanics

### Grashof Criterion & Transmission Angle

Ordering the link lengths gives shortest $s = L_2 = 0.5\text{ m}$, longest $l = L_1 = 1.2\text{ m}$, and intermediate links $p = L_3 = 1.0\text{ m}$, $q = L_4 = 0.8\text{ m}$:

$$
s + l = 0.5 + 1.2 = 1.7\text{ m} < p + q = 1.0 + 0.8 = 1.8\text{ m}
$$

Because $s + l < p + q$ and the shortest link is adjacent to ground, the mechanism is a **Grashof crank-rocker**. The minimum and maximum transmission angles $\mu$ (the interior angle between coupler and rocker) occur when the crank aligns with the ground line ($\theta_2 = 0$ and $\theta_2 = \pi$):

$$
\cos \mu_{\min} = \frac{L_3^2 + L_4^2 - (L_1 - L_2)^2}{2 L_3 L_4} = \frac{1.0 + 0.64 - 0.49}{1.6} = 0.71875 \implies \mu_{\min} \approx 44.05^\circ
$$

$$
\cos \mu_{\max} = \frac{L_3^2 + L_4^2 - (L_1 + L_2)^2}{2 L_3 L_4} = \frac{1.64 - 2.89}{1.6} = -0.78125 \implies \mu_{\max} \approx 141.38^\circ
$$

Both extrema stay well clear of the $0^\circ / 180^\circ$ lock-up singularities, ensuring good mechanical advantage and a well-conditioned constraint Jacobian throughout the cycle.

### Vector Loop-Closure & Kinematic Pipeline

Defining $\theta_2(t) = 3t$, $\theta_3 = \phi_{\text{coupler}}$, and $\theta_4 = \phi_{\text{rocker}} + \frac{\pi}{2}$ (since the rocker's rod runs along its local $+y$ axis), the geometric loop-closure equations are:

$$
L_2 \cos\theta_2 + L_3 \cos\theta_3 - L_4 \cos\theta_4 - L_1 = 0
$$

$$
L_2 \sin\theta_2 + L_3 \sin\theta_3 - L_4 \sin\theta_4 = 0
$$

In Cartesian body coordinates $\mathbf{q} \in \mathbb{R}^{12}$, `msim-core` enforces the equivalent 12 constraint equations $\mathbf{\Phi}(\mathbf{q}, t) = \mathbf{0}$ at every time step $t_k$:

1. **Position (Newton-Raphson):** Solve $\mathbf{\Phi}_{\mathbf{q}} \Delta \mathbf{q} = -\mathbf{\Phi}(\mathbf{q}, t_k)$ until $\|\mathbf{\Phi}\|_\infty < 10^{-4}$.
2. **Velocity:** Solve $\mathbf{\Phi}_{\mathbf{q}} \dot{\mathbf{q}} = -\mathbf{\Phi}_t = \boldsymbol{\nu}$.
3. **Acceleration:** Solve $\mathbf{\Phi}_{\mathbf{q}} \ddot{\mathbf{q}} = -(\mathbf{\Phi}_{\mathbf{q}} \dot{\mathbf{q}})_{\mathbf{q}} \dot{\mathbf{q}} - 2\mathbf{\Phi}_{\mathbf{q}t}\dot{\mathbf{q}} - \mathbf{\Phi}_{tt} = \boldsymbol{\gamma}$.
4. **Inverse Dynamics (Lagrange Multipliers):** Solve $\mathbf{\Phi}_{\mathbf{q}}^T \boldsymbol{\lambda} = \mathbf{Q}_e - \mathbf{M}\ddot{\mathbf{q}}$ to recover joint reactions and the crank driving torque $\tau_{\text{drv}}(t)$ (which balances the rate of change of kinetic energy of the accelerating coupler and rocker: $\tau_{\text{drv}} \omega_2 = \frac{dT}{dt}$).

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Example:** Load `assets/examples/models/four_bar_linkage.msim` via **File → Open Example → Models → Four-Bar Linkage**.
2. **Inspect the Closed Loop:** In the **Viewport**, verify the four pin joints forming the closed quadrilateral and locate the `coupler_midpoint` Point of Interest marker at the center of `coupler`.
3. **Inspect Diagram & Properties:**
   - Open the **Diagram** panel to see the cyclic four-node graph (`ground → crank → coupler → rocker → ground`) plus the `crank_drive` motion driver (`3*t`).
   - Select `coupler_midpoint` to verify its parent (`coupler`) and local offset (`[0, 0, 0]`).
4. **Validate & Run:** Click **Validate** to confirm `DOF = 0` and zero initial assembly error (`1.11e-16`), then click **Run** (`4.0 s`, $\Delta t = 0.01\text{ s}$ — nearly two complete crank revolutions).
5. **Trace the Coupler Curve & Driver Torque:**
   - Enable the trail on `coupler_midpoint` in the Viewport to visualize the closed kidney-shaped coupler path directly in 3D.
   - In the **Plots** panel, create an X–Y phase plot of `coupler_midpoint.point_position.x` vs. `coupler_midpoint.point_position.y`, and a time-series plot of `rocker.position.phi` and `crank_drive.driver_effort.value`.

---

## 6. Verified Simulation Results

Verified via headless `msim-editor` execution (`state = finished`, `400/400` steps, `401` samples, `0` invalid samples, `141` recorded signals, `0` failures/warnings).

### Constraint & Energy Verification

- **Initial constraint residual:** position $= 1.1102 \times 10^{-16}$, velocity $= 2.2204 \times 10^{-16}$.
- **Final-step max constraint residual:** position $= 5.7812 \times 10^{-12}$, velocity $= 2.7756 \times 10^{-16}$.
- **Energy balance:**
  - Kinetic energy: $2.3102 \to 3.0608\text{ J}$ ($\Delta\text{KE} = +0.7506\text{ J}$, fluctuating periodically with crank phase).
  - Potential & Elastic energy: $0\text{ J}$ (zero gravity, no springs).
  - External Work done by `crank_drive`: $0 \to 0.7505\text{ J}$ (matching $\Delta\text{KE}$ to $0.001292\text{ J}$ balance drift).

### Verified Signal Summary

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `crank.position.phi` | rad | $0$ | $12.0000$ | $0$ | $12.0000$ | $6.0000$ | $6.9325$ |
| `crank.velocity.phi` | rad/s | $3.0000$ | $3.0000$ | $3.0000$ | $3.0000$ | $3.0000$ | $3.0000$ |
| `coupler.position.phi` | rad | $0.9183$ | $1.2210$ | $0.2045$ | $1.2530$ | $0.6188$ | $0.7193$ |
| `coupler.velocity.phi` | rad/s | $-2.1429$ | $-0.7811$ | $-2.1533$ | $1.6330$ | $0.0718$ | $1.1495$ |
| `rocker.position.phi` | rad | $0.1163$ | $0.5755$ | $-0.0887$ | $1.2634$ | $0.6920$ | $0.8402$ |
| `rocker.velocity.phi` | rad/s | $-2.1429$ | $-2.2925$ | $-2.5430$ | $1.9551$ | $0.1089$ | $1.4106$ |
| `crank_drive.driver_effort.value` | N·m | $-4.6374$ | $1.8677$ | $-4.7004$ | $2.3195$ | $0.0589$ | $1.5990$ |
| `coupler_midpoint.point_position.x` | m | $0.8036$ | $0.5933$ | $-0.0246$ | $0.8595$ | $0.3604$ | $0.4699$ |
| `coupler_midpoint.point_position.y` | m | $0.3973$ | $0.2014$ | $-0.0823$ | $0.6384$ | $0.2755$ | $0.3801$ |
| `coupler_midpoint.point_velocity.x` | m/s | $0.8513$ | $1.1718$ | $-1.4449$ | $1.1940$ | $-0.0499$ | $0.9238$ |
| `coupler_midpoint.point_velocity.y` | m/s | $0.8495$ | $1.1319$ | $-1.2306$ | $1.1356$ | $-0.0464$ | $0.7603$ |

Notice that the rocker oscillates across a total angular stroke of $1.2634 - (-0.0887) = 1.3521\text{ rad}$ ($\approx 77.5^\circ$), and the driver torque required to maintain constant $\omega_2 = 3\text{ rad/s}$ peaks sharply at $-4.70\text{ N·m}$ near the minimum transmission angle ($\theta_2 \approx 0$).

---

## 7. Experiments to Try

1. **Offset Coupler Curve Synthesis:** Move `coupler_midpoint` off the coupler centerline—for example to local position `[0, 0.35, 0]` (forming a triangular coupler plate). Re-run and compare the new X–Y coupler curve; small offsets can synthesize near-straight-line or dwell segments used in transfer mechanisms.
2. **Speed Scaling of Inertial Torque:** Double the `crank_drive` expression from `3*t` to `6*t`. Because gravity is zero and all inertia forces scale with $\omega^2$, verify that `crank_drive.driver_effort.value` peaks quadruple from $-4.70\text{ N·m}$ to $\approx -18.8\text{ N·m}$.
3. **Convert to a Free Dynamic Mechanism:** Switch the analysis type from `kinematic` to `dynamic`, disable `crank_drive`, add a gravity force (`[0, -9.81, 0]`), enable gravity on the three moving links, and give `crank` an initial angular velocity. Observe how the 1-DOF mechanism now slows down and speeds up dynamically as potential and kinetic energy exchange around the loop.
