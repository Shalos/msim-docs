# Sensors, Trails & Pose States

| Property | Value |
|---|---|
| **Example File** | `assets/examples/diagrams/sensors_trails_and_states.msim` |
| **Category** | Diagrams & Analysis |
| **Mode / Analysis** | Planar (`2D`) / Kinematic (Y-up, MKS units, angle display in degrees) |
| **Verified Topology** | 4 bodies (`12` coordinates), 4 revolute joints, 1 motion driver, 2 attachment points, 2 POIs, `12` constraint equations, **0 DOF** |
| **Duration & Step Size** | $t_{\text{end}} = 4.0\,\text{s}$, $\Delta t = 0.01\,\text{s}$ (`400` steps, `401` recorded samples, `kinematic_tolerance = 1e-4`) |
| **Gravity & Stabilization** | Gravity $[0, 0, 0]\,\text{m/s}^2$ (`gravity = false` on moving links); kinematic Newton-Raphson solver |
| **Key Features** | Child `AttachmentPoint` markers (`coupler_mid_pt`, `rocker_tip_pt`), 2 `PointOfInterest` sensors & 3D motion trails (`coupler_midpoint`, `rocker_tip`), 3 saved **Pose States** with consistent velocities (`Initial`, `Quarter Turn`, `Half Turn`) |

---

## 1. Physical Overview & Feature Focus

This example demonstrates `msim-gui`'s spatial instrumentation and state-management toolkit on a **Grashof crank-rocker four-bar linkage** driven kinematically at a constant angular velocity of $\pi\,\text{rad/s}$ ($0.5\,\text{rev/s}$).

Mechanically, a $0.50\,\text{m}$ crank rotates through two full $360^\circ$ revolutions over $4.0\,\text{s}$, driving a $1.00\,\text{m}$ coupler and an $0.80\,\text{m}$ rocker anchored to a $1.20\,\text{m}$ ground base. Because the crank is driven by a prescribed motion constraint (`phi = pi*t`), the mechanism has **0 net degrees of freedom** and solves deterministically via kinematic position, velocity, and acceleration analysis at every step.

In `msim-gui`, this model showcases four interconnected features from [Simulation, Playback, Plots, FFT Spectrum & Matrices](../../simulation-and-analysis.md) (and complements the schematic authoring workflow in [Node Diagram, Signal Blocks, Vectors & Closed-Loop Control](../../diagram-and-blocks.md)):

1. **Named Attachment Points (`AttachmentPoint`):** Two child markers (`coupler_mid_pt` on `coupler`, `rocker_tip_pt` on `rocker`) define reusable body-local reference frames in the scene hierarchy.
2. **Points of Interest (`PointOfInterest`) & Sensors Table:** Two sensors (`coupler_midpoint` and `rocker_tip`) reference those attachment points to record exact world-frame position, velocity, and acceleration throughout the cycle, viewable live in the **Sensors** panel and exportable as CSV.
3. **3D Motion Trails:** Toggling **Trails** on the **Timeline** draws crisp 3D trajectory ribbons directly in the Viewport—revealing the classic closed **coupler curve** traced by `coupler_midpoint` beside the pure **circular arc** traced by `rocker_tip`.
4. **Saved Pose States (`States` Panel):** Three pre-captured snapshots (`Initial` at $0^\circ$, `Quarter Turn` at $90^\circ$, and `Half Turn` at $180^\circ$) store complete body poses and kinematically consistent velocities (`has_velocities = true`) for instant non-destructive preview, comparison, or `.msimstate` export.

---

## 2. Mechanical Plant Anatomy

The document contains **13 entities** in total: 4 bodies, 2 attachment points, 4 revolute joints, 1 motion driver, and 2 points of interest.

### Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Orientation | Gravity | Mesh |
|---|---|---|---|---|---|---|---|
| `ground` | Yes | `1.0` | `[1.0, 1.0, 1.0]` | `[0, 0, 0]` | $\phi = 0^\circ$ (`use_angle=false`), $q = [1, 0, 0, 0]$ | Yes | `meshes/four_bar_base.glb` |
| `crank` | No | `1.0` | `[1.0, 1.0, 0.02]` | `[0.2500, 0.0000, 0]` | $\phi = 0^\circ$ (`use_angle=false`), $q = [1, 0, 0, 0]$ | No | `meshes/crank_link_05m.glb` |
| `coupler` | No | `1.5` | `[1.0, 1.0, 0.12]` | `[0.8036, 0.3973, 0]` | $\phi = 52.62^\circ = 0.9183\,\text{rad}$ (`use_angle=true`), $q = [0.8964, 0, 0, 0.4432]$ | No | `meshes/coupler_link_1m.glb` |
| `rocker` | No | `1.2` | `[1.0, 1.0, 0.06]` | `[1.1536, 0.3973, 0]` | $\phi = 6.67^\circ = 0.1163\,\text{rad}$ (`use_angle=true`), $q = [0.9983, 0, 0, 0.0581]$ | No | `meshes/rocker_link_08m.glb` |

*(All authoring-pose initial velocities are zero; the kinematic solver immediately computes exact constraint-consistent velocities from `crank_drive` at $t = 0$.)*

### Attachment Points

| Name | Parent Body | Local Position $[x, y, z]$ (m) | Local Rotation $[w, x, y, z]$ | Local Axis | Physical Location |
|---|---|---|---|---|---|
| `coupler_mid_pt` | `coupler` | `[0, 0, 0]` | `[1, 0, 0, 0]` | `[0, 0, 1]` | Exact geometric midpoint (COM) of the $1.0\,\text{m}$ coupler link |
| `rocker_tip_pt` | `rocker` | `[0, 0.4, 0]` | `[1, 0, 0, 0]` | `[0, 0, 1]` | Upper end of the $0.8\,\text{m}$ rocker link (coincident with `rocker_pin`) |

### Joints

| Name | Type | Body $i$ | Body $j$ | Local $\mathbf{p}_i$ (m) | Local $\mathbf{p}_j$ (m) | Equations Removed |
|---|---|---|---|---|---|---|
| `crank_pivot` | `revolute` | `ground` | `crank` | `[0, 0, 0]` | `[-0.25, 0, 0]` | 2 |
| `crank_pin` | `revolute` | `crank` | `coupler` | `[0.25, 0, 0]` | `[-0.5, 0, 0]` | 2 |
| `rocker_pin` | `revolute` | `coupler` | `rocker` | `[0.5, 0, 0]` | `[0, 0.4, 0]` | 2 |
| `rocker_pivot` | `revolute` | `ground` | `rocker` | `[1.2, 0, 0]` | `[0, -0.4, 0]` | 2 |

### Motion Drivers

| Name | Target Body | Coordinate | Symbolic Expression | Physical Meaning |
|---|---|---|---|---|
| `crank_drive` | `crank` | `phi` | `pi*t` | Constant angular velocity $\dot{\phi}_{\text{crank}} = \pi \approx 3.1416\,\text{rad/s}$ ($180^\circ/\text{s}$, $T = 2.0\,\text{s/rev}$) |

### DOF Accounting (`sim.validate`)

- **Generalized coordinates:** 4 planar bodies $\times$ 3 coordinates $(x, y, \phi) = 12$.
- **Constraint equations:** 3 ground constraints + 8 from 4 revolute joints + 1 from 1 motion driver (`crank_drive`) $= 12$.
- **Degrees of freedom:** $12 - 12 = \mathbf{0\text{ DOF}}$ (fully kinematically determined, as required for kinematic analysis).
- **Initial residuals:** `initial_constraint_error = 1.1102e-16`, `initial_velocity_error = 2.2204e-16` (exact machine precision; `valid = true`, 0 errors, 0 warnings).

---

## 3. Diagram, Signal Pipeline & Analysis Configuration

This example has **0 signal blocks**, **0 saved plots**, and **0 spectrum configs**—instead, it showcases **Points of Interest**, **3D Motion Trails**, and **3 Saved Pose States** stored directly in the `.msim` document (`states.items`).

### Points of Interest (Sensors & Motion Trails)

| POI Name | Parent Body | Attachment Point Ref | Local Position $[x, y, z]$ (m) | Recorded Channels | 3D Trail Shape |
|---|---|---|---|---|---|
| `coupler_midpoint` | `coupler` | `coupler_mid_pt` | `[0, 0, 0]` | `point_position.{x,y}`, `point_velocity.{x,y}`, `point_acceleration.{x,y}` | Closed oval/bean **coupler curve** ($x \in [-0.0245, 0.8595]\,\text{m}$, $y \in [-0.0822, 0.6384]\,\text{m}$) |
| `rocker_tip` | `rocker` | `rocker_tip_pt` | `[0, 0.4, 0]` | `point_position.{x,y}`, `point_velocity.{x,y}`, `point_acceleration.{x,y}` | Exact **circular arc** of radius $0.80\,\text{m}$ centered at $(1.20, 0)$ |

### All 3 Saved Pose States (`states.items`)

Every snapshot stores `dimension = "planar"`, `analysis = "kinematic"`, and `has_velocities = true` for all three moving bodies (`crank`, `coupler`, `rocker`):

#### State 1 — `"Initial"` ($t = 0.0\,\text{s}$)
*Notes:* `"Crank at 0 deg (start configuration)"`

| Body | Position $[x, y, z]$ (m) | Angle $\phi$ | Linear Velocity $[v_x, v_y, v_z]$ (m/s) | Angular Velocity $\omega_z$ (rad/s) |
|---|---|---|---|---|
| `crank` | `[0.2500, 0.0000, 0]` | `0.0000 rad` (`0.00°`) | `[0.0000, 0.7854, 0]` | `3.1416` |
| `coupler` | `[0.8036, 0.3973, 0]` | `0.9183 rad` (`52.62°`) | `[0.8915, 0.8896, 0]` | `-2.2440` |
| `rocker` | `[1.1536, 0.3973, 0]` | `0.1163 rad` (`6.67°`) | `[0.8915, 0.1042, 0]` | `-2.2440` |

#### State 2 — `"Quarter Turn"` ($t = 0.5\,\text{s}$)
*Notes:* `"Crank at 90 deg (t = 0.5 s)"`

| Body | Position $[x, y, z]$ (m) | Angle $\phi$ | Linear Velocity $[v_x, v_y, v_z]$ (m/s) | Angular Velocity $\omega_z$ (rad/s) |
|---|---|---|---|---|
| `crank` | `[0.0000, 0.2500, 0]` | `1.5708 rad` (`90.00°`) | `[-0.7854, 0.0000, 0]` | `3.1416` |
| `coupler` | `[0.4822, 0.6323, 0]` | `0.2677 rad` (`15.34°`) | `[-1.5096, -0.2232, 0]` | `-0.4629` |
| `rocker` | `[1.0822, 0.3823, 0]` | `0.2990 rad` (`17.13°`) | `[-0.7242, -0.2232, 0]` | `1.8945` |

#### State 3 — `"Half Turn"` ($t = 1.0\,\text{s}$)
*Notes:* `"Crank at 180 deg (t = 1.0 s)"`

| Body | Position $[x, y, z]$ (m) | Angle $\phi$ | Linear Velocity $[v_x, v_y, v_z]$ (m/s) | Angular Velocity $\omega_z$ (rad/s) |
|---|---|---|---|---|
| `crank` | `[-0.2500, 0.0000, 0]` | `3.1416 rad` (`180.00°`) | `[0.0000, -0.7854, 0]` | `3.1416` |
| `coupler` | `[-0.0221, 0.1469, 0]` | `0.2981 rad` (`17.08°`) | `[-0.1357, -1.1292, 0]` | `0.9240` |
| `rocker` | `[0.8279, 0.1469, 0]` | `1.1948 rad` (`68.46°`) | `[-0.1357, -0.3438, 0]` | `0.9240` |

### Kinematic & Instrumentation Architecture

```mermaid
flowchart LR
    DRV["crank_drive (phi = pi*t)"]
    CRK["crank (L2 = 0.5 m)"]
    CPL["coupler (L3 = 1.0 m)"]
    RCK["rocker (L4 = 0.8 m)"]
    GND["ground (L1 = 1.2 m)"]

    DRV -. "driver" .-> CRK
    GND -- "crank_pivot" --> CRK
    CRK -- "crank_pin" --> CPL
    CPL -- "rocker_pin" --> RCK
    RCK -- "rocker_pivot" --> GND

    AP1["coupler_mid_pt [0, 0, 0]"]
    AP2["rocker_tip_pt [0, 0.4, 0]"]
    POI1["POI: coupler_midpoint (Sensors + 3D Trail)"]
    POI2["POI: rocker_tip (Sensors + 3D Trail)"]
    ST["Saved States: Initial / Quarter Turn / Half Turn"]

    CPL --> AP1 --> POI1
    RCK --> AP2 --> POI2
    CRK -. "snapshots" .-> ST
    CPL -. "snapshots" .-> ST
    RCK -. "snapshots" .-> ST
```

---

## 4. Governing Equations & Analytical Verification

### Link Lengths & Grashof Mobility Criterion

Reading the distances between the revolute joint local anchor points directly gives the four link lengths:

$$
L_1 = 1.20\,\text{m}\;\text{(ground)}, \quad L_2 = 0.50\,\text{m}\;\text{(crank)}, \quad L_3 = 1.00\,\text{m}\;\text{(coupler)}, \quad L_4 = 0.80\,\text{m}\;\text{(rocker)}
$$

Testing the Grashof condition with shortest link $s = L_2 = 0.50\,\text{m}$, longest link $l = L_1 = 1.20\,\text{m}$, and intermediate links $p = 1.00\,\text{m}$, $q = 0.80\,\text{m}$:

$$
s + l = 0.50 + 1.20 = 1.70\,\text{m} \;<\; p + q = 1.00 + 0.80 = 1.80\,\text{m}
$$

Because $s + l < p + q$ and the shortest link ($L_2$) is adjacent to ground ($L_1$), the mechanism is a **Grashof crank-rocker**: `crank` rotates continuously without lockup while `rocker` oscillates smoothly between finite limits.

### Exact Initial Loop-Closure & Velocity Verification

At $t = 0$ ($\phi_2 = 0$), the crank pin $A$ lies at $[L_2, 0]^T = [0.50, 0]^T\,\text{m}$, so its distance to the ground rocker pivot $O_4 = [1.20, 0]^T\,\text{m}$ is $d = L_1 - L_2 = 0.70\,\text{m}$. Applying the law of cosines to triangle $A B O_4$ (sides $d = 0.70$, $L_3 = 1.00$, $L_4 = 0.80$):

$$
\cos\phi_3 = \frac{d^2 + L_3^2 - L_4^2}{2 d L_3} = \frac{0.49 + 1.00 - 0.64}{1.40} = \frac{17}{28} \approx 0.607143 \implies \phi_3 = \arccos\!\left(\frac{17}{28}\right) \approx 0.918336\,\text{rad}\;(52.62^\circ)
$$

This reproduces the authored `coupler` angle (`0.9183 rad`), the `coupler_midpoint` coordinates:

$$
x_{\text{mid}} = 0.50 + 0.50\cos\phi_3 = \frac{45}{56} = 0.8036\,\text{m}, \qquad y_{\text{mid}} = 0.50\sin\phi_3 = 0.3973\,\text{m}
$$

and the `rocker_tip` coordinates (which coincide with `rocker_pin` $B$):

$$
x_B = 0.50 + 1.00\cos\phi_3 = 1.1071\,\text{m}, \qquad y_B = 1.00\sin\phi_3 = 0.7946\,\text{m}
$$

Because the rocker's local $+y$-axis points from `rocker_pivot` (`[0, -0.4, 0]`) to `rocker_tip_pt` (`[0, 0.4, 0]`), rotating the rocker by $\phi_4$ maps local $+y$ to $[-\sin\phi_4, \cos\phi_4]^T$, giving:

$$
\phi_4 = \arcsin\!\left(\frac{1.20 - x_B}{0.80}\right) = \arcsin(0.116071) \approx 0.116334\,\text{rad}\;(6.67^\circ)
$$

### Rigid-Body Lever Verification on `rocker_tip`

Since `rocker` pivots purely about fixed ground pin $O_4$, its center of mass lies at radius $r_{\text{COM}} = 0.40\,\text{m}$ from $O_4$ while `rocker_tip` lies at exact radius $r_{\text{tip}} = L_4 = 0.80\,\text{m} = 2\,r_{\text{COM}}$ along the same radial line. Therefore, at every instant:

$$
\mathbf{v}_{\text{rocker\_tip}}(t) = 2\,\mathbf{v}_{\text{rocker}}(t), \qquad (x_{\text{rocker\_tip}} - 1.20)^2 + y_{\text{rocker\_tip}}^2 \equiv (0.80)^2
$$

Checking the verified signal table at $t = 0$ confirms this identity immediately:
- `rocker.velocity` $= [0.8915, 0.1042]\,\text{m/s}$ $\implies$ `rocker_tip.point_velocity` $= [1.7831, 0.2084]\,\text{m/s}$ (exact $2\times$ scaling!).
- Maximum `rocker_tip.point_position.y` $= 0.8000\,\text{m}$ (exact radius $L_4$ as the rocker sweeps through vertical $\phi_4 = 0$).

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the example:** Load **File > Examples > Diagrams & Analysis > Sensors, Trails & Pose States** (`assets/examples/diagrams/sensors_trails_and_states.msim`).
2. **Inspect the Hierarchy & Attachment Points:**
   - Expand `coupler` and `rocker` in the **Model** tree to see their child `AttachmentPoint` entities (`coupler_mid_pt` and `rocker_tip_pt`).
   - Select `coupler_midpoint` and `rocker_tip` under Points of Interest and verify in **Properties** that each references its parent body and attachment point.
3. **Preview the 3 Saved Pose States:**
   - Switch to the **States** tab behind the 3D Viewport.
   - Click through **`Initial`**, **`Quarter Turn`**, and **`Half Turn`** in the master list—watch the 3D Viewport preview each configuration non-destructively while the per-body pose & velocity table updates and the live assembly checker confirms zero constraint error.
   - *(Optional)* Click **Export** on any state to see how `.msimstate` JSON snapshots can be shared across models.
4. **Enable 3D Motion Trails & Run (`F5`):**
   - Click the **Trails** toggle on the bottom **Timeline** bar (or in Viewport **Overlays**).
   - Press **`F5`** to run the $4.0\,\text{s}$ kinematic analysis (two full crank revolutions).
   - Watch the two glowing 3D path ribbons trace out simultaneously in the Viewport: a closed loop around the coupler workspace (`coupler_midpoint`) and a crisp circular arc (`rocker_tip`).
5. **Inspect the Sensors Panel & Export CSV:**
   - Open the **Sensors** panel (`points`) in the bottom dock and scrub the **Timeline** across $t = 0.0\,\text{s}$, $t = 0.5\,\text{s}$, and $t = 1.0\,\text{s}$—verify that the live coordinates match the three saved Pose States identically!
   - Click **History of the selected point as CSV** to export the complete $401$-sample trajectory of `coupler_midpoint` or `rocker_tip`.
6. **Plot the Coupler Curve in 2D:**
   - Open **Plot 1**, set the **X axis** to `coupler_midpoint.point_position.x`, add Y curve `coupler_midpoint.point_position.y`, and enable **Equal axes** to view a scaled 2D engineering drawing of the coupler curve.

---

## 6. Verified Simulation Results

Verified via headless execution (`msim-editor --headless`):

- **Execution:** `state = finished`, `400 / 400` steps (`final_time = 4.0 s`), `401` samples, `0` invalid samples, `147` recorded signals, `0` errors/warnings.
- **Constraint accuracy (final step):** Max position residual $= 4.1784 \times 10^{-12}$, max velocity residual $= 3.4694 \times 10^{-16}$.
- **Periodicity check:** Because the crank completes exactly 2 revolutions ($4\pi = 12.5664\,\text{rad}$), every non-angle body and POI signal returns to its exact $t = 0$ value at $t = 4.0\,\text{s}$, and kinetic energy returns identically (`KE: 2.5334 -> 2.5334 J`, `balance_drift = 0.001554 J`).

### Key Recorded Signals (Bodies, Driver & Points of Interest)

| Signal | Unit | Start ($t=0$) | End ($t=4\,\text{s}$) | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `crank.position.phi` | rad | `0.0000` | `12.5664` | `0.0000` | `12.5664` | `6.2832` | `7.2597` |
| `crank.velocity.phi` | rad/s | `3.1416` | `3.1416` | `3.1416` | `3.1416` | `3.1416` | `3.1416` |
| `crank_drive.driver_effort.value` | N·m | `-5.0854` | `-5.0854` | `-5.1551` | `2.5432` | `-0.0127` | `1.8185` |
| `coupler.position.phi` | rad | `0.9183` | `0.9183` | `0.2045` | `1.2530` | `0.6398` | `0.7399` |
| `rocker.position.phi` | rad | `0.1163` | `0.1163` | `-0.0886` | `1.2634` | `0.6757` | `0.8246` |
| `coupler_midpoint.point_position.x` | m | `0.8036` | `0.8036` | `-0.0245` | `0.8595` | `0.3761` | `0.4834` |
| `coupler_midpoint.point_position.y` | m | `0.3973` | `0.3973` | `-0.0822` | `0.6384` | `0.2771` | `0.3774` |
| `coupler_midpoint.point_velocity.x` | m/s | `0.8915` | `0.8915` | `-1.5131` | `1.2504` | `0.0022` | `0.9770` |
| `coupler_midpoint.point_velocity.y` | m/s | `0.8896` | `0.8896` | `-1.2885` | `1.1892` | `0.0022` | `0.8112` |
| `rocker_tip.point_position.x` | m | `1.1071` | `1.1071` | `0.4375` | `1.2708` | `0.7509` | `0.8067` |
| `rocker_tip.point_position.y` | m | `0.7946` | `0.7946` | `0.2421` | `0.8000` | `0.5541` | `0.5928` |
| `rocker_tip.point_velocity.x` | m/s | `1.7831` | `1.7831` | `-1.4611` | `2.0249` | `0.0044` | `1.0243` |
| `rocker_tip.point_velocity.y` | m/s | `0.2084` | `0.2084` | `-1.1835` | `1.0848` | `0.0005` | `0.6864` |

---

## 7. Experiments to Try

1. **Capture a Fourth Pose State (`Three-Quarter Turn`):** Scrub the **Timeline** to $t = 1.50\,\text{s}$ ($\phi_{\text{crank}} = 270^\circ = 4.7124\,\text{rad}$), switch to the **States** tab, and click **Capture from playback** to add a **`Three-Quarter Turn`** snapshot. Confirm that its live position and velocity constraint residuals read near $10^{-16}$!
2. **Add an Off-Axis Coupler Tracer Point:** Add a new child `AttachmentPoint` on `coupler` at local position `[0.0, 0.35, 0.0]` (a triangular offset above the coupler centerline) and attach a third `PointOfInterest` to it. Re-run with **Trails** enabled to see how moving the tracer point perpendicular to the coupler line dramatically reshapes the coupler curve into a sharp loop or D-shape!
3. **Inspect Required Driving Torque (`driver_effort`):** Plot `crank_drive.driver_effort.value` vs. `time` in **Plot 1** alongside `rocker.velocity.phi`. Even in pure kinematic mode with zero gravity, `msim-core` solves the inverse dynamics reaction torque required to maintain constant crank speed $\dot{\phi} = \pi\,\text{rad/s}$ against the links' inertia—peaking at `-5.155 N·m` near $t = 0$ and $t = 2\,\text{s}$ where the coupler and rocker experience peak inertial acceleration!

---

**Related Documentation:**
- [Simulation, Playback, Plots, FFT Spectrum & Matrices](../../simulation-and-analysis.md)
- [Node Diagram, Signal Blocks, Vectors & Closed-Loop Control](../../diagram-and-blocks.md)
- Previous example: [FFT Spectrum Analysis](fft_spectrum_analysis.md)
- Next example: [Signal Filtering & Lua Analytics](signal_filtering_and_scripting.md)
