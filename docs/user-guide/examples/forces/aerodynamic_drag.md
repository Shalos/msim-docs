# Aerodynamic Drag

Swing a bluff-body pendulum vane inside a steady horizontal crosswind using the **`drag`** force element with combined linear, quadratic, and rotational fluid resistance.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/forces/aerodynamic_drag.msim` |
| **Category** | Forces & Contact (`forces`) |
| **Tags** | `force`, `drag`, `aerodynamics`, `planar` |
| **Mode / Analysis** | Planar (2D, $Y$-up) / Dynamic |
| **Verified Bodies / Constraints / DOF** | 2 bodies (6 coords) / 5 constraint eqs (3 ground + 2 revolute) / **1 DOF** |
| **Duration & Step Size ($\Delta t$)** | $t \in [0,\; 4.0]\text{ s}$, $\Delta t = 0.005\text{ s}$ (800 steps) |
| **Gravity** | `settings.gravity = [0, 0, 0]`; active `Force` entity `gravity`: $[0,\; -9.81,\; 0]\text{ m/s}^2$ |
| **Collision World** | Inactive (0 colliders) |
| **Force Element Highlighted** | `Force` (`type: drag`, steady crosswind $\mathbf{v}_f = [3, 0, 0]\text{ m/s}$ acting at center of pressure $\mathbf{p}_i = [0, -0.35, 0]\text{ m}$) |
| **Solver & Units** | RK4 with Baumgarte stabilization ($\alpha = 10$, $\beta = 10$), MKS (`m`, `s`, `N`, `deg` display) |

---

## 1. Physical Overview & Force Element Purpose

This example isolates the **`Force` (`type: drag`)** element on a hinged weather-vane pendulum (`drag_vane`) exposed to a steady $+X$ horizontal crosswind of $3.0\text{ m/s}$. The vane starts released from rest at $\phi_0 = -45^\circ$ ($-0.7854\text{ rad}$, swung upwind to the left).

Notice an essential aerodynamic design detail in this model: the drag force's local application point (center of pressure) is set to $\mathbf{p}_i = [0,\; -0.35,\; 0]\text{ m}$—located $0.35\text{ m}$ **below** the vane's center of mass ($L_{\text{cg}} = 0.5\text{ m}$ from the pivot), placing the center of pressure at $L_{\text{cp}} = 0.85\text{ m}$ from the pivot! Consequently, the crosswind exerts a strong downwind torque that sweeps the vane through bottom dead center, overshoots slightly to $+59.68^\circ$ ($1.0416\text{ rad}$), and damps rapidly to an exact wind-blown equilibrium angle of $+53.33^\circ$ ($0.9308\text{ rad}$).

For complete conceptual and theoretical details, see [Forces, Springs, Dampers & Penalty Contact](../../forces-and-contact.md) and [Lecture 5: Multibody Dynamics, Quasi-Velocities & Force Elements](../../../technical/msim-core/05-dynamics-and-forces.md).

---

## 2. Model Anatomy (Bodies, Joints, Colliders & Force Elements)

The scene contains **5 entities** total: 2 bodies, 1 revolute joint, and 2 `Force` elements (`crosswind_drag` and `gravity`). There are 0 spring-dampers, 0 colliders, 0 drivers, and 0 signal blocks.

```mermaid
flowchart LR
    GR["Body: ground (Fixed)\nClevis Pedestal"] ---|"Joint: pivot\nRevolute at pi=[0,0,0], pj=[0,0.5,0]\n(2 constraint eqs)"| DV["Body: drag_vane\nm = 1.2 kg, Izz = 0.15 kg·m²\nStart: φ = -45° (-0.7854 rad)"]
    CD["Force: crosswind_drag\ndrag at pi = [0, -0.35, 0] m\nv_fluid = [3, 0, 0] m/s\nc1 = 0.4, c2 = 0.9, cω1 = 0.05, cω2 = 0.02"] -->|"Fluid Force + Lever Moment"| DV
    GV["Force: gravity\n[0, -9.81, 0] m/s²"] -->|"Weight m·g at CG"| DV
```

### Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Orientation | Initial Velocity $\mathbf{v}$ / $\boldsymbol{\omega}$ | Gravity | Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | 1 | $[1,\; 1,\; 1]$ | $[0,\; 0,\; 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | `true` | `meshes/clevis_pedestal.glb` |
| `drag_vane` | No | 1.2 | $[1,\; 1,\; 0.15]$ | $[-0.3536,\; -0.3536,\; 0]$ | $\phi = -0.7854\text{ rad}$ ($-45^\circ$, `use_angle = true`), $q = [0.9239, 0, 0, -0.3827]$ | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | `true` | `meshes/drag_vane_pendulum.glb` |

> **DOF Accounting:** 2 planar bodies give $2 \times 3 = 6$ coordinates. Ground fixed constraints remove 3 DOF and the revolute joint `pivot` removes 2 translational DOF, leaving $6 - 5 = \mathbf{1\text{ DOF}}$ (vane angle $\phi$).

### Joints

| Name | Type | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{q}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | $\mathbf{q}_j$ (local $j$) | Length |
|---|---|---|---|---|---|---|---|---|
| `pivot` | `revolute` | `ground` | `drag_vane` | $[0,\; 0,\; 0]$ | $[0,\; 0,\; 0]$ | $[0,\; 0.5,\; 0]$ | $[0,\; 0,\; 0]$ | $0$ |

### Force Elements

| Name | Type | Enabled | Target Body | Center of Pressure $\mathbf{p}_i$ (m) | Parameters |
|---|---|---|---|---|---|
| `crosswind_drag` | `drag` | `true` | `drag_vane` | $[0,\; -0.35,\; 0]$ | $\mathbf{v}_f = [3,\; 0,\; 0]\text{ m/s}$, $c_1 = 0.4\text{ N}\cdot\text{s/m}$, $c_2 = 0.9\text{ N}\cdot\text{s}^2/\text{m}^2$, $c_{\omega 1} = 0.05\text{ N}\cdot\text{m}\cdot\text{s/rad}$, $c_{\omega 2} = 0.02\text{ N}\cdot\text{m}\cdot\text{s}^2/\text{rad}^2$ |
| `gravity` | `gravity` | `true` | Global | — | `acceleration = [0, -9.81, 0]` $\text{m/s}^2$ |

---

## 3. Governing Force Law & Sign Conventions

### Linear & Quadratic Aerodynamic Drag (`forcerun.cpp`)

For a `drag` element acting at local point $\mathbf{p}_i$ on `body_i` (world lever arm $\mathbf{r}_i = \mathbf{R}(\mathbf{q}_i)\mathbf{p}_i$) moving through an ambient fluid with world-frame velocity $\mathbf{v}_f$:

1. **Relative Fluid Velocity at the Center of Pressure:**
   $$
   \mathbf{v}_{\text{rel}} = \left(\mathbf{v}_i + \boldsymbol{\omega}_i \times \mathbf{r}_i\right) - \mathbf{v}_f
   $$
2. **Translational Drag Force (Stokes Linear + Bluff-Body Quadratic):**
   $$
   \mathbf{F}_d = -\left(c_1 + c_2\,\|\mathbf{v}_{\text{rel}}\|\right)\mathbf{v}_{\text{rel}}
   $$
3. **Centroidal Torque (Offset Moment + Rotational Drag):**
   $$
   \mathbf{T}_d = \mathbf{r}_i \times \mathbf{F}_d - \left(c_{\omega 1} + c_{\omega 2}\,\|\boldsymbol{\omega}_i\|\right)\boldsymbol{\omega}_i
   $$

Notice how **both** translational damping and steady wind pushing emerge from the single relative-velocity vector $\mathbf{v}_{\text{rel}}$: when the vane swings into the wind or faster than the wind, $\|\mathbf{v}_{\text{rel}}\|$ increases and opposes the motion; when the vane rests at zero velocity, $\mathbf{v}_{\text{rel}} = -\mathbf{v}_f$ produces a steady downwind push!

### Exact Wind-Blown Static Equilibrium Verification

When `drag_vane` settles to static equilibrium ($\mathbf{v}_i = \mathbf{0}$, $\boldsymbol{\omega}_i = \mathbf{0}$), $\mathbf{v}_{\text{rel}} = [-3, 0, 0]^T\text{ m/s}$ and $\|\mathbf{v}_{\text{rel}}\| = 3.0\text{ m/s}$. The steady horizontal wind force at the center of pressure is:

$$
F_{d,x} = \left(c_1 + c_2 \|\mathbf{v}_f\|\right) v_{f,x} = \left(0.4 + 0.9 \times 3.0\right)(3.0) = 3.1 \times 3.0 = +9.30\text{ N}
$$

The gravity weight at the CG ($L_{\text{cg}} = 0.5\text{ m}$ from the pivot) is $W = m g = 1.2 \times 9.81 = 11.772\text{ N}$, while the aerodynamic drag acts at $L_{\text{cp}} = 0.5 + 0.35 = 0.85\text{ m}$ from the pivot. Setting net moment about the pivot to zero:

$$
F_{d,x}\,L_{\text{cp}}\cos\phi_{\text{eq}} = m g\,L_{\text{cg}}\sin\phi_{\text{eq}}
\;\Longrightarrow\;
\tan\phi_{\text{eq}} = \frac{9.30 \times 0.85}{11.772 \times 0.50} = \frac{7.905}{5.886} = 1.34302
$$

$$
\phi_{\text{eq}} = \arctan(1.34302) = 0.9308\text{ rad}\;\left(53.33^\circ\right)
$$

This matches the verified final simulation angle **`0.9308 rad`** to all four printed decimals! And checking stability in `ForceSystem::Prepare` at $h = 0.005\text{ s}$: $c_1 h / m = 0.4(0.005)/1.2 = 0.0017 \le 0.1$ and $c_{\omega 1} h / I_{zz} = 0.05(0.005)/0.15 = 0.0017 \le 0.1$.

---

## 4. GUI Inspection & Simulation Walkthrough

1. **Open & Validate:** Load `assets/examples/forces/aerodynamic_drag.msim`. Confirm **1 DOF** and zero warnings.
2. **Inspect the Center of Pressure & Wind Settings:** Select `crosswind_drag` in the **Model** tree. In **Properties**, check `fluid_velocity = [3, 0, 0]`, `pi = [0, -0.35, 0]`, `linear_drag = 0.4`, `quadratic_drag = 0.9`, `rotational_linear_drag = 0.05`, and `rotational_quadratic_drag = 0.02`.
3. **Run the Simulation:** Press **F5** (Play) to run 800 steps ($4.0\text{ s}$). Watch the vane release from $-45^\circ$, whip rapidly downwind under both gravity and crosswind drag (peaking at $\dot{\phi} = 3.124\text{ rad/s}$), overshoot slightly to $+59.7^\circ$ ($1.0416\text{ rad}$), and settle smoothly onto the equilibrium hang angle $+53.33^\circ$ ($0.9308\text{ rad}$).
4. **Plot Angle, Velocity, and Aerodynamic Wrench:**
   - Open **Plot 1** and graph `drag_vane.position.phi` and `drag_vane.velocity.phi`.
   - Add `crosswind_drag.force.fx` and `crosswind_drag.torque.tz` to watch how the horizontal drag force drops when the vane swings rapidly downwind (reducing $\|\mathbf{v}_{\text{rel}}\|$) and rises back to $+9.30\text{ N}$ once the vane comes to rest!

---

## 5. Verified Simulation Results

Verified via headless `msim-editor`:

- **Validation:** `valid = true`, `0` errors, `0` warnings; `initial_constraint_error = 0`, `initial_velocity_error = 0`.
- **Execution:** `state = finished`, `800 / 800` steps, `final_time = 4.0 s`, `801` samples, `0` invalid samples, `69` recorded signals, `collision_world = false`.
- **Final-Step Constraint Residuals:** Position max residual = `6.1062e-16`, velocity max residual = `2.0609e-15` (exact machine precision).

### System Energy Audit (`analysis.energy`)

| Energy Quantity | Start ($t = 0\text{ s}$) | End ($t = 4.0\text{ s}$) | Physical Interpretation |
|---|---:|---:|---|
| Kinetic Energy (KE) | $0\text{ J}$ | $4.4257\times 10^{-11}\text{ J}$ | Vane has converged cleanly to static wind-blown rest ($\dot{\phi} = 1.4\times 10^{-5}\text{ rad/s}$). |
| Potential Energy (PE) | $-4.162\text{ J}$ | $-3.5153\text{ J}$ | Net **increase** of $+0.6467\text{ J}$: the crosswind lifts the vane's CG from $y = -0.3536\text{ m}$ ($-45^\circ$) up to $y = -0.2986\text{ m}$ ($+53.33^\circ$). |
| Elastic / Dissipated / Ext. Work | $0\text{ J}$ | $0\text{ J}$ / $0\text{ J}$ / $6.355\times 10^{-10}\text{ J}$ | Crosswind work and aerodynamic dissipation are external `ForceComponent` loads not tallied in `analysis.energy`, yielding `balance_drift = 1.190576 J`. |

### Verified Key Signal Ranges (`analysis.signal`)

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---:|---:|---:|---:|---:|---:|
| `drag_vane.position.x` | `length` (m) | $-0.3536$ | $0.401$ | $-0.3536$ | $0.4316$ | $0.3319$ | $0.3825$ |
| `drag_vane.position.y` | `length` (m) | $-0.3536$ | $-0.2986$ | $-0.5$ | $-0.2524$ | $-0.3167$ | $0.322$ |
| `drag_vane.position.phi` | `angle` (rad) | $-0.7854$ | $0.9308$ | $-0.7854$ | $1.0416$ | $0.7751$ | $0.8882$ |
| `drag_vane.velocity.x` | `velocity` (m/s) | $0$ | $4.1880\times 10^{-6}$ | $-0.0648$ | $1.5615$ | $0.1884$ | $0.4736$ |
| `drag_vane.velocity.y` | `velocity` (m/s) | $0$ | $5.6245\times 10^{-6}$ | $-0.6193$ | $0.6686$ | $0.0137$ | $0.2241$ |
| `drag_vane.velocity.phi` | `angular_velocity` (rad/s) | $0$ | $1.4025\times 10^{-5}$ | $-0.24$ | $3.1237$ | $0.4285$ | $1.0479$ |

---

## 6. Experiments to Try

1. **Still-Air Pendulum Damping (`fluid_velocity = [0, 0, 0]`):** Zero out `crosswind_drag.fluid_velocity`. The vane now swings symmetrically around $\phi = 0^\circ$, decaying nonlinearly (fast quadratic decay at high speed, slower linear Stokes decay at low speed). Compare `drag_vane.position.phi` against a purely linear damper by setting `quadratic_drag = 0`.
2. **Double the Wind Speed (Quadratic Scaling):** Change `crosswind_drag.fluid_velocity` from `[3, 0, 0]` to `[6, 0, 0]`. Because quadratic drag scales as $v_f^2$, steady drag jumps from $9.30\text{ N}$ to $(0.4 + 0.9 \times 6)(6) = 34.8\text{ N}$—predicting $\phi_{\text{eq}} = \arctan\!\left(\frac{34.8 \times 0.85}{11.772 \times 0.5}\right) \approx 78.7^\circ$ ($1.374\text{ rad}$). Verify in `Plot 1`!
3. **Shift Center of Pressure to the CG:** Change `crosswind_drag.pi` from `[0, -0.35, 0]` to `[0, 0, 0]` so $L_{\text{cp}} = L_{\text{cg}} = 0.5\text{ m}$. Re-run and verify that the equilibrium hang angle drops from $53.33^\circ$ to $\arctan(9.30 / 11.772) = 38.31^\circ$ ($0.6686\text{ rad}$).
