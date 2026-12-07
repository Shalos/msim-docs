# Torsional Spring-Damper

Release a hinged 1-DOF pendulum lever from $60^\circ$ and watch it return smoothly to vertical equilibrium under a **`torsional_spring_damper`** element combined with gravity.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/forces/torsional_spring_damper.msim` |
| **Category** | Forces & Contact (`forces`) |
| **Tags** | `force`, `torsional`, `spring-damper`, `planar` |
| **Mode / Analysis** | Planar (2D, $Y$-up) / Dynamic |
| **Verified Bodies / Constraints / DOF** | 2 bodies (6 coords) / 5 constraint eqs (3 ground + 2 revolute) / **1 DOF** |
| **Duration & Step Size ($\Delta t$)** | $t \in [0,\; 4.0]\text{ s}$, $\Delta t = 0.005\text{ s}$ (800 steps) |
| **Gravity** | `settings.gravity = [0, 0, 0]`; active `Force` entity `gravity`: $[0,\; -9.81,\; 0]\text{ m/s}^2$ |
| **Collision World** | Inactive (0 colliders) |
| **Force Element Highlighted** | `Force` (`type: torsional_spring_damper`, $k_\theta = 18\text{ N}\cdot\text{m/rad}$, $c_\theta = 0.6\text{ N}\cdot\text{m}\cdot\text{s/rad}$) |
| **Solver & Units** | RK4 with Baumgarte stabilization ($\alpha = 10$, $\beta = 10$), MKS (`m`, `s`, `N`, `deg` display) |

---

## 1. Physical Overview & Force Element Purpose

This example isolates the **`Force` (`type: torsional_spring_damper`)** element mounted concentrically with a revolute joint (`pivot`) between a fixed pedestal (`ground`) and a $1\text{ m}$ pendulum lever (`lever`). The lever's center of mass sits $L = 0.5\text{ m}$ below the hinge pin, and the arm starts rotated counterclockwise by $\phi_0 = +60^\circ$ ($+1.0472\text{ rad}$), placing its CG at $(0.433,\; -0.25,\; 0)\text{ m}$.

When released from rest, both the torsional spring ($k_\theta = 18\text{ N}\cdot\text{m/rad}$, free angle $\theta_0 = 0\text{ rad}$) and gravitational restoring torque ($m g L \sin\phi$) pull the lever back toward $\phi = 0$. The viscous torsional damper ($c_\theta = 0.6\text{ N}\cdot\text{m}\cdot\text{s/rad}$) removes energy on every swing, producing a classic underdamped ring-down from $+60^\circ$ to an overshoot of $-46.28^\circ$ ($-0.8077\text{ rad}$) and smoothly converging toward equilibrium by $t = 4.0\text{ s}$.

For conceptual and theoretical background, see [Forces, Springs, Dampers & Penalty Contact](../../forces-and-contact.md) and [Lecture 5: Multibody Dynamics, Quasi-Velocities & Force Elements](../../../technical/msim-core/05-dynamics-and-forces.md).

---

## 2. Model Anatomy (Bodies, Joints, Colliders & Force Elements)

The scene contains **5 entities** total: 2 bodies, 1 revolute joint, and 2 `Force` elements (`torsion_spring` and `gravity`). There are 0 linear spring-dampers, 0 colliders, 0 drivers, and 0 signal blocks.

```mermaid
flowchart LR
    GR["Body: ground (Fixed)\nClevis Pedestal"] ---|"Joint: pivot\nRevolute at pi=[0,0,0], pj=[0,0.5,0]\n(2 constraint eqs)"| LV["Body: lever\nm = 1.5 kg, Izz = 0.18 kg·m²\nStart: φ = 60° (1.0472 rad)"]
    GR <-->|"Force: torsion_spring\ntorsional_spring_damper (+Z)\nkθ = 18 N·m/rad, cθ = 0.6 N·m·s/rad, θ0 = 0"| LV
    GV["Force: gravity\n[0, -9.81, 0] m/s²"] -->|"Weight m·g"| LV
```

### Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Orientation | Initial Velocity $\mathbf{v}$ / $\boldsymbol{\omega}$ | Gravity | Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | 1 | $[1,\; 1,\; 1]$ | $[0,\; 0,\; 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | `true` | `meshes/clevis_pedestal.glb` |
| `lever` | No | 1.5 | $[1,\; 1,\; 0.18]$ | $[0.433,\; -0.25,\; 0]$ | $\phi = 1.0472\text{ rad}$ ($60^\circ$, `use_angle = true`), $q = [0.866, 0, 0, 0.5]$ | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | `true` | `meshes/pendulum_arm_1m.glb` |

> **DOF Accounting:** 2 planar bodies give $2 \times 3 = 6$ coordinates. Ground fixed constraints remove 3 DOF and the revolute joint `pivot` removes 2 translational DOF, leaving $6 - 5 = \mathbf{1\text{ DOF}}$ (lever angle $\phi$). Note the exact kinematic assembly at $t = 0$: $\mathbf{R}_{\text{lever}} + \mathbf{A}(60^\circ)[0, 0.5]^T = [0.43301, -0.25]^T + [-0.5\sin 60^\circ, 0.5\cos 60^\circ]^T = [0, 0]^T$, so `initial_constraint_error = 0`.

### Joints

| Name | Type | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{q}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | $\mathbf{q}_j$ (local $j$) | Length |
|---|---|---|---|---|---|---|---|---|
| `pivot` | `revolute` | `ground` | `lever` | $[0,\; 0,\; 0]$ | $[0,\; 0,\; 0]$ | $[0,\; 0.5,\; 0]$ | $[0,\; 0,\; 0]$ | $0$ |

### Force Elements

| Name | Type | Enabled | Body $i$ / Body $j$ | Local Axis $\hat{\mathbf{a}}_i$ | Free Angle $\theta_0$ | Stiffness $k_\theta$ | Damping $c_\theta$ | Actuator Torque $\tau_{\text{act}}$ |
|---|---|---|---|---|---|---|---|---|
| `torsion_spring` | `torsional_spring_damper` | `true` | `ground` / `lever` | $[0,\; 0,\; 1]$ | $0\text{ rad}$ ($0^\circ$) | $18\text{ N}\cdot\text{m/rad}$ | $0.6\text{ N}\cdot\text{m}\cdot\text{s/rad}$ | $0\text{ N}\cdot\text{m}$ |
| `gravity` | `gravity` | `true` | Global | — | — | — | — | Acceleration $[0, -9.81, 0]\text{ m/s}^2$ |

---

## 3. Governing Force Law & Sign Conventions

### Torsional Spring-Damper Law (`forcerun.cpp`)

For a `torsional_spring_damper` connecting `body_i` (`ground`) and `body_j` (`lever`) about world axis $\hat{\mathbf{a}}_w$ ($[0, 0, 1]^T$ in planar mode; normalized $\mathbf{R}(\mathbf{q}_i)\hat{\mathbf{a}}_i$ in spatial mode):

- **Relative Angle & Rate:** $\theta = \phi_j - \phi_i$ (in spatial mode, continuously unwrapped across $\pm\pi$), $\dot{\theta} = (\boldsymbol{\omega}_j - \boldsymbol{\omega}_i)\cdot \hat{\mathbf{a}}_w$.
- **Midpoint Angle Prediction (RK4 Zero-Order-Hold Compensation):**
  $$
  \theta_{\text{pred}} = \theta + \frac{1}{2}\,h\,\dot{\theta}
  $$
- **Scalar Restoring Torque:**
  $$
  \tau = k_\theta\,(\theta_0 - \theta_{\text{pred}}) - c_\theta\,\dot{\theta} + \tau_{\text{act}}
  $$
- **Action–Reaction Convention:** Vector torque $+\tau\,\hat{\mathbf{a}}_w$ acts on `body_j` (`lever`) and $-\tau\,\hat{\mathbf{a}}_w$ acts on `body_i` (`ground`). When $\theta > \theta_0$ (lever rotated counterclockwise to $+60^\circ$), $\tau = 18(0 - 1.0472) = -18.85\text{ N}\cdot\text{m}$, pulling the lever clockwise back toward $\theta_0 = 0$.

### Coupled Pendulum Dynamics & Analytical Check

By the parallel-axis theorem, the lever's total moment of inertia about the hinge `pivot` ($L = 0.5\text{ m}$) is:

$$
I_{\text{pivot}} = I_{zz} + m L^2 = 0.18 + 1.5\,(0.5)^2 = 0.555\text{ kg}\cdot\text{m}^2
$$

Summing gravitational and torsional torques about the pivot gives the nonlinear 1-DOF equation of motion:

$$
I_{\text{pivot}}\,\ddot{\phi} + c_\theta\,\dot{\phi} + k_\theta\,(\phi - \theta_0) + m g L \sin\phi = 0
$$

Linearizing around $\phi = 0$ ($\sin\phi \approx \phi$), the combined effective angular stiffness is $k_{\text{eff}} = k_\theta + m g L = 18 + 1.5(9.81)(0.5) = 25.3575\text{ N}\cdot\text{m/rad}$, giving:

$$
\omega_n = \sqrt{\frac{k_{\text{eff}}}{I_{\text{pivot}}}} = \sqrt{\frac{25.3575}{0.555}} \approx 6.759\text{ rad/s}\;(f_n \approx 1.076\text{ Hz}), \qquad
\zeta = \frac{c_\theta}{2\sqrt{k_{\text{eff}} I_{\text{pivot}}}} \approx 0.080
$$

The exponential decay time constant is $\tau_{\text{env}} = \frac{2 I_{\text{pivot}}}{c_\theta} = \frac{1.11}{0.6} = 1.85\text{ s}$, so over $4.0\text{ s}$ oscillation amplitude decays by $e^{-4/1.85} \approx 0.115$ (roughly $88.5\%$ attenuation).

### Explicit Step-Size Stability Check

`ForceSystem::Prepare` verifies stability against centroidal inertia $I_{zz} = 0.18\text{ kg}\cdot\text{m}^2$ and $h = 0.005\text{ s}$:

$$
h\sqrt{\frac{k_\theta}{I_{zz}}} = 0.005\sqrt{\frac{18}{0.18}} = 0.050 \le 0.2, \qquad
\frac{c_\theta\,h}{I_{zz}} = \frac{0.6 \times 0.005}{0.18} = 0.0167 \le 0.1
$$

Both criteria pass with generous margin.

---

## 4. GUI Inspection & Simulation Walkthrough

1. **Open & Validate:** Load `assets/examples/forces/torsional_spring_damper.msim`. Confirm **1 DOF** and zero warnings in the Status Bar.
2. **Inspect the Initial Pose & Force Settings:**
   - Select `lever` to confirm its initial angle `60 deg` (`1.0472 rad`) and mass properties ($m = 1.5\text{ kg}$, $I_{zz} = 0.18\text{ kg}\cdot\text{m}^2$).
   - Select `torsion_spring` to inspect `stiffness = 18`, `damping = 0.6`, `free_angle = 0`, `actuator_torque = 0`, and `axis_i = [0, 0, 1]`.
3. **Run the Simulation:** Press **F5** (Play) to run 800 steps ($4.0\text{ s}$). Watch the lever execute roughly 4.3 damped oscillation cycles about the vertical equilibrium.
4. **Inspect Phase Portrait, Ring-Down & FFT Spectrum:**
   - Open **Plot 1** and plot `lever.position.phi` and `torsion_spring.torque.tz` against time to see the initial $-18.85\text{ N}\cdot\text{m}$ restoring torque and exponentially decaying sinusoid.
   - Create an X–Y phase portrait with `lever.position.phi` on the X-axis and `lever.velocity.phi` on the Y-axis—it forms a clean inward-spiraling stable focus centered at $(0, 0)$.
   - Open the **Spectrum** tab on `lever.position.phi` to verify the resonant peak near $f_d \approx f_n \sqrt{1 - \zeta^2} \approx 1.07\text{ Hz}$.

---

## 5. Verified Simulation Results

Verified via headless `msim-editor`:

- **Validation:** `valid = true`, `0` errors, `0` warnings; `initial_constraint_error = 0`, `initial_velocity_error = 0`.
- **Execution:** `state = finished`, `800 / 800` steps, `final_time = 4.0 s`, `801` samples, `0` invalid samples, `69` recorded signals, `collision_world = false`.
- **Final-Step Constraint Residuals:** Position max residual = `4.4587e-13`, velocity max residual = `7.1255e-12` (machine-precision revolute pin locking).

### System Energy Audit (`analysis.energy`)

| Energy Quantity | Start ($t = 0\text{ s}$) | End ($t = 4.0\text{ s}$) | Physical Interpretation |
|---|---:|---:|---|
| Kinetic Energy (KE) | $0\text{ J}$ | $0.1762\text{ J}$ | Matches $\frac{1}{2} I_{\text{pivot}} \dot{\phi}^2 = \frac{1}{2}(0.555)(-0.7969)^2 = 0.1762\text{ J}$. |
| Potential Energy (PE) | $-3.6788\text{ J}$ | $-7.3572\text{ J}$ | Drops from $m g (-0.25) = -3.6788\text{ J}$ to bottom equilibrium $m g (-0.50) = -7.3575\text{ J}$. |
| Elastic Energy | $0\text{ J}$ | $0\text{ J}$ | `analysis.energy` elastic channel tracks native `SpringDamper` elements only; the torsional spring's initial stored energy $\frac{1}{2}k_\theta \phi_0^2 = \frac{1}{2}(18)(1.0472)^2 = 9.8696\text{ J}$ converts into KE and is dissipated by $c_\theta$. |
| Total Mechanical Energy | $-3.6788\text{ J}$ | $-7.1809\text{ J}$ | Reflects rigid-body KE + gravitational PE; `balance_drift = 7.097571 J` reflects the un-tallied torsional spring release minus damper dissipation. |

### Verified Key Signal Ranges (`analysis.signal`)

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---:|---:|---:|---:|---:|---:|
| `lever.position.x` | `length` (m) | $0.433$ | $-0.0048$ | $-0.3614$ | $0.433$ | $0.0049$ | $0.1662$ |
| `lever.position.y` | `length` (m) | $-0.25$ | $-0.5$ | $-0.5$ | $-0.25$ | $-0.4692$ | $0.4716$ |
| `lever.position.phi` | `angle` (rad) | $1.0472$ | $-0.0095$ | $-0.8077$ | $1.0472$ | $0.0118$ | $0.3578$ |
| `lever.velocity.x` | `velocity` (m/s) | $0$ | $-0.3984$ | $-3.0813$ | $2.3945$ | $-0.1096$ | $1.1018$ |
| `lever.velocity.y` | `velocity` (m/s) | $0$ | $0.0038$ | $-1.585$ | $1.0858$ | $-0.0624$ | $0.4214$ |
| `lever.velocity.phi` | `angular_velocity` (rad/s) | $0$ | $-0.7969$ | $-6.1995$ | $4.8093$ | $-0.2643$ | $2.3593$ |

---

## 6. Experiments to Try

1. **Critical Damping Without Overshoot:** Increase `torsion_spring.damping` from `0.6` to $c_{\text{cr}} \approx 2\sqrt{k_{\text{eff}} I_{\text{pivot}}} \approx 7.50\text{ N}\cdot\text{m}\cdot\text{s/rad}$ (reduce `step_size` to `0.002 s` so $c_\theta h / I_{zz} = 7.5 \times 0.002 / 0.18 = 0.083 \le 0.1$). Verify that `lever.position.phi` settles monotonically to $0^\circ$ without swinging negative.
2. **Non-Zero Free Angle & Gravity Offset:** Set `torsion_spring.free_angle` to `0.5236` ($30^\circ$) and re-run. Observe that the lever settles to a static balance angle slightly *below* $30^\circ$ where $k_\theta(\theta_0 - \phi_{\text{eq}}) = m g L \sin\phi_{\text{eq}}$ ($\phi_{\text{eq}} \approx 0.374\text{ rad} = 21.4^\circ$).
3. **Constant Preload Actuator Torque:** Leave `free_angle = 0` and set `torsion_spring.actuator_torque = 7.3575` ($\text{N}\cdot\text{m}$). Because $\tau_{\text{act}}$ shifts the effective equilibrium angle positively, watch the lever hold steady at a deflected angle balanced against both spring stiffness and gravity.
