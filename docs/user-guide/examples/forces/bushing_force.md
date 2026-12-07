# 6-DOF Bushing Force

Suspend an unconstrained 3D mass block on an anisotropic elastomeric **`bushing`** force element, coupling all three translational axes and all three rotational axes without any rigid kinematic joints.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/forces/bushing_force.msim` |
| **Category** | Forces & Contact (`forces`) |
| **Tags** | `force`, `bushing`, `spatial`, `6-dof` |
| **Mode / Analysis** | Spatial (3D, $Y$-up) / Dynamic |
| **Verified Bodies / Constraints / DOF** | 2 bodies (12 quasi-coords) / 6 constraint eqs (ground fixed) / **6 DOF** |
| **Duration & Step Size ($\Delta t$)** | $t \in [0,\; 3.0]\text{ s}$, $\Delta t = 0.005\text{ s}$ (600 steps) |
| **Gravity** | `settings.gravity = [0, 0, 0]`; active `Force` entity `gravity`: $[0,\; -9.81,\; 0]\text{ m/s}^2$ |
| **Collision World** | Inactive (0 colliders) |
| **Force Element Highlighted** | `Force` (`type: bushing`, 6-axis Kelvin–Voigt compliant mount) |
| **Solver & Units** | RK4 with Baumgarte stabilization ($\alpha = 1$, $\beta = 1$), MKS (`m`, `s`, `N`, `deg` display) |

---

## 1. Physical Overview & Force Element Purpose

Real engine mounts, vehicle suspension bushings, and vibration isolation pads are never infinitely rigid ideal joints—they allow controlled compliance in all six degrees of freedom while dissipating vibrational energy through elastomer hysteresis. This example isolates the **`Force` (`type: bushing`)** element in full 3D spatial dynamics.

A $2.5\text{ kg}$ cubic mass block (`mass_block`) is connected to a fixed base (`ground`) **exclusively** by a 6-DOF `bushing` (`compliant_mount`)—there are **zero kinematic joints** in the model. At $t = 0$, the attachment points coincide (`pi = [0, 0.05, 0]` on `ground`, `pj = [0, 0, 0]` on `mass_block` located at `[0, 0.05, 0]`), so the bushing starts unstrained. An initial spatial impulse velocity $\mathbf{v}_0 = [0.6,\; 0,\; -0.4]\text{ m/s}$ and angular velocity $\boldsymbol{\omega}_0 = [1.2,\; 0.8,\; -1.0]\text{ rad/s}$ simultaneously excite all three translational modes ($X, Y, Z$) and all three rotational modes (roll, yaw, pitch), while gravity pulls the block downward to a static vertical sag of $y_{\text{eq}} \approx -0.0443\text{ m}$.

For complete conceptual and theoretical details, see [Forces, Springs, Dampers & Penalty Contact](../../forces-and-contact.md) and [Lecture 5: Multibody Dynamics, Quasi-Velocities & Force Elements](../../../technical/msim-core/05-dynamics-and-forces.md).

---

## 2. Model Anatomy (Bodies, Joints, Colliders & Force Elements)

The scene contains **4 entities** total: 2 spatial bodies and 2 `Force` elements (`compliant_mount` and `gravity`). There are 0 joints, 0 spring-dampers, 0 colliders, 0 drivers, and 0 signal blocks.

```mermaid
flowchart LR
    GR["Body: ground (Fixed)\nBushing Base\n(6 ground constraint eqs)"] <-->|"Force: compliant_mount\n6-DOF Bushing\nKt = [180, 260, 180] N/m, Ct = [4, 5, 4] N·s/m\nKr = [14, 10, 14] N·m/rad, Cr = [0.4, 0.3, 0.4] N·m·s/rad"| MB["Body: mass_block\nm = 2.5 kg, I = [0.08, 0.08, 0.08] kg·m²\nv0 = [0.6, 0, -0.4] m/s, ω0 = [1.2, 0.8, -1] rad/s"]
    GV["Force: gravity\n[0, -9.81, 0] m/s²"] -->|"Weight m·g = -24.525 N"| MB
```

### Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Quat $[w,x,y,z]$ | Initial Velocity $\mathbf{v}$ (m/s) / $\boldsymbol{\omega}$ (rad/s) | Gravity | Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | 1 | $[1,\; 1,\; 1]$ | $[0,\; 0,\; 0]$ | $[1, 0, 0, 0]$ ($0^\circ$, identity) | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | `true` | `meshes/bushing_base.glb` |
| `mass_block` | No | 2.5 | $[0.08,\; 0.08,\; 0.08]$ | $[0,\; 0.05,\; 0]$ | $[1, 0, 0, 0]$ ($0^\circ$, identity) | $\mathbf{v} = [0.6,\; 0,\; -0.4]$, $\boldsymbol{\omega} = [1.2,\; 0.8,\; -1.0]$ | `true` | `meshes/bushing_mass_block.glb` |

> **DOF Accounting:** 2 spatial bodies yield $2 \times 6 = 12$ quasi-velocity degrees of freedom (7 position coordinates per body with unit-quaternion evolution). Ground fixed constraints remove 6 DOF and there are 0 joints or drivers, leaving $12 - 6 = \mathbf{6\text{ DOF}}$ (all 3 translations and 3 rotations of `mass_block`). Notice also that because $I_{xx} = I_{yy} = I_{zz} = 0.08\text{ kg}\cdot\text{m}^2$, the gyroscopic coupling term $-\tilde{\boldsymbol{\omega}}'\mathbf{J}'\boldsymbol{\omega}'$ vanishes identically, keeping all three rotational modes cleanly decoupled!

### Force Elements

| Name | Type | Enabled | Body $i$ / Body $j$ | Points $\mathbf{p}_i$ / $\mathbf{p}_j$ (m) | Parameters |
|---|---|---|---|---|---|
| `compliant_mount` | `bushing` | `true` | `ground` / `mass_block` | $[0, 0.05, 0]$ / $[0, 0, 0]$ | $\mathbf{K}_t = [180, 260, 180]\text{ N/m}$, $\mathbf{C}_t = [4, 5, 4]\text{ N}\cdot\text{s/m}$, $\mathbf{K}_r = [14, 10, 14]\text{ N}\cdot\text{m/rad}$, $\mathbf{C}_r = [0.4, 0.3, 0.4]\text{ N}\cdot\text{m}\cdot\text{s/rad}$ |
| `gravity` | `gravity` | `true` | Global | — | `acceleration = [0, -9.81, 0]` $\text{m/s}^2$ |

---

## 3. Governing Force Law & Sign Conventions

### 6-DOF Anisotropic Kelvin–Voigt Bushing (`forcerun.cpp`)

`ForceSystem::EvaluateForceElement` resolves all deflections and velocities in **`body_i`'s local coordinate frame** (allowing arbitrarily oriented anisotropic mounts):

1. **World Attachment Positions & Velocities:**
   $$
   \mathbf{x}_i = \mathbf{R}_i + \mathbf{r}_i, \quad \mathbf{x}_j = \mathbf{R}_j + \mathbf{r}_j, \qquad
   \mathbf{v}_{P_i} = \mathbf{v}_i + \boldsymbol{\omega}_i \times \mathbf{r}_i, \quad \mathbf{v}_{P_j} = \mathbf{v}_j + \boldsymbol{\omega}_j \times \mathbf{r}_j
   $$
   where $\mathbf{r}_i = \mathbf{q}_i \mathbf{p}_i$ and $\mathbf{r}_j = \mathbf{q}_j \mathbf{p}_j$.
2. **Relative Translation & Rotation in `body_i` Frame:**
   $$
   \Delta\mathbf{p}' = \mathbf{q}_i^{-1}(\mathbf{x}_j - \mathbf{x}_i), \qquad
   \Delta\mathbf{v}' = \mathbf{q}_i^{-1}(\mathbf{v}_{P_j} - \mathbf{v}_{P_i}), \qquad
   \Delta\boldsymbol{\omega}' = \mathbf{q}_i^{-1}(\boldsymbol{\omega}_j - \boldsymbol{\omega}_i)
   $$
   The relative orientation quaternion $\mathbf{q}_{\text{rel}} = \mathbf{q}_i^{-1}\mathbf{q}_j$ (flipped to shortest hemisphere $q_w \ge 0$) is mapped to the exact 3D axis-angle rotation vector $\Delta\boldsymbol{\theta}'$:
   $$
   \Delta\boldsymbol{\theta}' = 2\operatorname{atan2}(\|\mathbf{q}_v\|, q_w)\,\frac{\mathbf{q}_v}{\|\mathbf{q}_v\|}
   $$
3. **Midpoint-Predicted Deflections (RK4 Zero-Order-Hold Compensation):**
   $$
   \Delta\mathbf{p}'_{\text{pred}} = \Delta\mathbf{p}' + \frac{1}{2}\,h\,\Delta\mathbf{v}', \qquad
   \Delta\boldsymbol{\theta}'_{\text{pred}} = \Delta\boldsymbol{\theta}' + \frac{1}{2}\,h\,\Delta\boldsymbol{\omega}'
   $$
4. **Anisotropic Local Restoring Force & Torque (Element-Wise Product $\odot$):**
   $$
   \mathbf{f}' = -\mathbf{K}_t \odot \Delta\mathbf{p}'_{\text{pred}} - \mathbf{C}_t \odot \Delta\mathbf{v}', \qquad
   \mathbf{t}' = -\mathbf{K}_r \odot \Delta\boldsymbol{\theta}'_{\text{pred}} - \mathbf{C}_r \odot \Delta\boldsymbol{\omega}'
   $$
5. **World-Frame Action–Reaction Wrench:** Rotating back via $\mathbf{f}_w = \mathbf{q}_i \mathbf{f}'$ and $\mathbf{t}_w = \mathbf{q}_i \mathbf{t}'$, `ForceSystem` applies $(\mathbf{f}_w,\; \mathbf{t}_w + \mathbf{r}_j \times \mathbf{f}_w)$ to `body_j` (`mass_block`) and $(-\mathbf{f}_w,\; -\mathbf{t}_w - \mathbf{r}_i \times \mathbf{f}_w)$ to `body_i` (`ground`).

### Analytical Modal Frequencies, Static Sag & Stability Verification

Because `ground` is stationary with identity orientation and $\mathbf{p}_j = \mathbf{0}$, all six axes decouple into independent damped harmonic oscillators:

| Mode | Axis | Stiffness | Damping | Natural Freq. $\omega_n$ (rad/s) / $f_n$ (Hz) | Damping Ratio $\zeta$ | Static Equilibrium |
|---|---|---:|---:|---:|---:|---:|
| Lateral $X$ / $Z$ | $x, z$ | $180\text{ N/m}$ | $4\text{ N}\cdot\text{s/m}$ | $8.485\text{ rad/s}$ ($1.350\text{ Hz}$) | $0.0943$ | $0\text{ m}$ |
| Vertical $Y$ | $y$ | $260\text{ N/m}$ | $5\text{ N}\cdot\text{s/m}$ | $10.198\text{ rad/s}$ ($1.623\text{ Hz}$) | $0.0981$ | $0.05 - \frac{2.5\times 9.81}{260} = -0.04433\text{ m}$ |
| Roll / Pitch | $\theta_x, \theta_z$ | $14\text{ N}\cdot\text{m/rad}$ | $0.4\text{ N}\cdot\text{m}\cdot\text{s/rad}$ | $13.229\text{ rad/s}$ ($2.105\text{ Hz}$) | $0.1890$ | $0\text{ rad}$ |
| Yaw | $\theta_y$ | $10\text{ N}\cdot\text{m/rad}$ | $0.3\text{ N}\cdot\text{m}\cdot\text{s/rad}$ | $11.180\text{ rad/s}$ ($1.779\text{ Hz}$) | $0.1677$ | $0\text{ rad}$ |

Checking `ForceSystem::Prepare` stability ratios at $h = 0.005\text{ s}$:
- Translational worst case ($Y$): $h\sqrt{260/2.5} = 0.0510 \le 0.2$, $5(0.005)/2.5 = 0.010 \le 0.1$.
- Rotational worst case ($X, Z$): $h\sqrt{14/0.08} = 0.0661 \le 0.2$, $0.4(0.005)/0.08 = 0.025 \le 0.1$.

Notice the rotational damping ratio ($\zeta \approx 0.17\text{–}0.19$) is nearly twice the translational damping ratio ($\zeta \approx 0.094\text{–}0.098$), explaining why angular velocities decay to $\sim 10^{-4}\text{ rad/s}$ by $t = 3.0\text{ s}$ while small translational oscillations ($\sim 0.05\text{ m/s}$) still ring softly.

---

## 4. GUI Inspection & Simulation Walkthrough

1. **Open & Validate:** Load `assets/examples/forces/bushing_force.msim`. Confirm the Status Bar reads **6 DOF** (Spatial / Dynamic) with zero warnings.
2. **Inspect the Anisotropic Mount:** Select `compliant_mount` in the **Model** tree and inspect its four 3-vector fields (`translational_stiffness`, `translational_damping`, `rotational_stiffness`, `rotational_damping`) in **Properties**—note how the vertical stiffness ($260\text{ N/m}$) is stiffer than the horizontal shear stiffness ($180\text{ N/m}$), while yaw rotational stiffness ($10\text{ N}\cdot\text{m/rad}$) is softer than roll/pitch ($14\text{ N}\cdot\text{m/rad}$).
3. **Run & Orbit in 3D:** Press **F5** (Play) to run 600 steps ($3.0\text{ s}$). Orbit the 3D Viewport with right-drag to watch the block plunge under gravity while simultaneously wobbling in roll, pitch, yaw, and lateral shear before settling at $y \approx -0.044\text{ m}$.
4. **Plot Modal Ring-Down & FFT Peaks:**
   - Open **Plot 1** and graph `mass_block.position.x`, `mass_block.position.y`, and `mass_block.position.z`. Verify that $y$ oscillates symmetrically around the analytical static sag $-0.0443\text{ m}$ (observed mean: $-0.0438\text{ m}$).
   - Plot `mass_block.velocity.wx`, `mass_block.velocity.wy`, and `mass_block.velocity.wz` to verify that all three rotational modes decay faster than the translational modes.
   - Switch to **Spectrum** on `mass_block.position.y` and `mass_block.position.x` to distinguish the $1.62\text{ Hz}$ vertical bounce mode from the $1.35\text{ Hz}$ lateral shear mode.

---

## 5. Verified Simulation Results

Verified via headless `msim-editor`:

- **Validation:** `valid = true`, `0` errors, `0` warnings; `initial_constraint_error = 0`, `initial_velocity_error = 0`.
- **Execution:** `state = finished`, `600 / 600` steps, `final_time = 3.0 s`, `601` samples, `0` invalid samples, `101` recorded signals, `collision_world = false`.
- **Final-Step Constraint Residuals:** Position max residual = `0`, velocity max residual = `0`.

### System Energy Audit (`analysis.energy`)

| Energy Quantity | Start ($t = 0\text{ s}$) | End ($t = 3.0\text{ s}$) | Physical Interpretation |
|---|---:|---:|---|
| Kinetic Energy (KE) | $0.7732\text{ J}$ | $0.0064\text{ J}$ | Starts at $\frac{1}{2}(2.5)(0.6^2 + 0.4^2) + \frac{1}{2}(0.08)(1.2^2 + 0.8^2 + 1^2) = 0.65 + 0.1232 = 0.7732\text{ J}$; decays $> 99\%$ by $t = 3\text{ s}$. |
| Potential Energy (PE) | $1.2263\text{ J}$ | $-1.0244\text{ J}$ | Drops as the block settles from $y = +0.05\text{ m}$ to $y \approx -0.042\text{ m}$. |
| Elastic Energy | $0\text{ J}$ | $0\text{ J}$ | `analysis.energy` elastic channel tracks native `SpringDamper` elements only; the bushing stores $\frac{1}{2}(260)(-0.0943)^2 \approx 1.156\text{ J}$ of vertical strain energy at static sag while dissipating the rest. |
| Total Mechanical Energy | $1.9995\text{ J}$ | $-1.0181\text{ J}$ | Combined bushing strain storage and elastomer damping account for `balance_drift = 4.447036 J`. |

### Verified Key Signal Ranges (`analysis.signal`)

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---:|---:|---:|---:|---:|---:|
| `mass_block.position.x` | `length` (m) | $0$ | $0.0016$ | $-0.0455$ | $0.0613$ | $0.0025$ | $0.0226$ |
| `mass_block.position.y` | `length` (m) | $0.05$ | $-0.0418$ | $-0.1135$ | $0.05$ | $-0.0438$ | $0.0518$ |
| `mass_block.position.z` | `length` (m) | $0$ | $-0.0011$ | $-0.0409$ | $0.0303$ | $-0.0017$ | $0.0151$ |
| `mass_block.velocity.x` | `velocity` (m/s) | $0.6$ | $0.0507$ | $-0.4534$ | $0.6$ | $0.0011$ | $0.1931$ |
| `mass_block.velocity.y` | `velocity` (m/s) | $0$ | $0.0369$ | $-0.8341$ | $0.6115$ | $-0.0305$ | $0.2772$ |
| `mass_block.velocity.z` | `velocity` (m/s) | $-0.4$ | $-0.0338$ | $-0.4$ | $0.3023$ | $-0.0007$ | $0.1288$ |
| `mass_block.velocity.wx` | `angular_velocity` (rad/s) | $1.2$ | $-8.8244\times 10^{-5}$ | $-0.7105$ | $1.2$ | $7.4364\times 10^{-5}$ | $0.2208$ |
| `mass_block.velocity.wy` | `angular_velocity` (rad/s) | $0.8$ | $-0.0011$ | $-0.4958$ | $0.8$ | $0.0007$ | $0.1694$ |
| `mass_block.velocity.wz` | `angular_velocity` (rad/s) | $-1$ | $6.5991\times 10^{-5}$ | $-1$ | $0.5767$ | $-0.002$ | $0.1829$ |

---

## 6. Experiments to Try

1. **Couple Translation and Rotation via Offset Attachment:** Change `compliant_mount.pj` from `[0, 0, 0]` to `[0, -0.05, 0]` (and `pi` to `[0, 0, 0]` so the mount attaches at the bottom face of the block instead of its CG). Re-run and observe how horizontal shear forces now generate strong pitching and rolling moments $\mathbf{r}_j \times \mathbf{f}_w$, coupling the lateral and angular modes!
2. **Stiff Vertical Mount / Soft Shear Isolator:** Raise `translational_stiffness.y` from `260` to `1000` N/m (still safe: $h\sqrt{1000/2.5} = 0.10 \le 0.2$) while lowering `translational_stiffness.x` and `.z` to `40` N/m. Verify that vertical static sag shrinks by nearly $4\times$ to $\Delta y_{\text{eq}} = -0.0245\text{ m}$ while the block glides softly in the horizontal plane.
3. **Zero-Damping Energy Conservation Check:** Set `translational_damping = [0, 0, 0]` and `rotational_damping = [0, 0, 0]`, and run for $3\text{ s}$. Watch all six modes sustain steady, undamped periodic oscillations around $y = -0.0443\text{ m}$.
