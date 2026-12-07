# Applied Torque

Drive a spoked flywheel about its central bearing using a pure time-varying **`applied_torque`** element modulated by a cosine expression.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/forces/applied_torque.msim` |
| **Category** | Forces & Contact (`forces`) |
| **Tags** | `force`, `applied-torque`, `flywheel`, `planar` |
| **Mode / Analysis** | Planar (2D, $Y$-up) / Dynamic |
| **Verified Bodies / Constraints / DOF** | 2 bodies (6 coords) / 5 constraint eqs (3 ground + 2 revolute) / **1 DOF** |
| **Duration & Step Size ($\Delta t$)** | $t \in [0,\; 4.0]\text{ s}$, $\Delta t = 0.01\text{ s}$ (400 steps) |
| **Gravity** | `settings.gravity = [0, 0, 0]`; active `Force` entity `gravity`: $[0,\; -9.81,\; 0]\text{ m/s}^2$ |
| **Collision World** | Inactive (0 colliders) |
| **Force Element Highlighted** | `Force` (`type: applied_torque`, `frame: world`, `expression: "cos(2*pi*0.4*t)"`) |
| **Solver & Units** | RK4 with Baumgarte stabilization ($\alpha = 10$, $\beta = 10$), MKS (`m`, `s`, `N`, `deg` display) |

---

## 1. Physical Overview & Force Element Purpose

This example isolates the **`Force` (`type: applied_torque`)** element on a balanced, frictionless 1-DOF rotor (`flywheel`) pinned directly at its center of mass to a fixed clevis pedestal (`ground`). Because the flywheel's CG coincides with the revolute joint axis (`[0, 0, 0]`), gravity produces zero moment about the spindle—its entire weight $m g = 24.525\text{ N}$ is reacted cleanly by the bearing constraint.

A pure cosine moment $\tau_z(t) = 1.8\cos(2\pi \cdot 0.4\,t)\text{ N}\cdot\text{m}$ accelerates and decelerates the flywheel periodically. Unlike a symmetric sine torque starting from rest (which produces a non-negative velocity drift), a **cosine** torque starting from $\omega(0) = 0$ integrates to a pure sine angular velocity $\omega(t) \propto \sin(\omega_f t)$—which in turn integrates to a **non-negative, monotonically oscillating angle** $\phi(t) \propto 1 - \cos(\omega_f t)$! Because the exact closed-form solution is elementary, this model serves as a clean analytical verification benchmark for `applied_torque`.

For conceptual and theoretical background, see [Forces, Springs, Dampers & Penalty Contact](../../forces-and-contact.md) and [Lecture 5: Multibody Dynamics, Quasi-Velocities & Force Elements](../../../technical/msim-core/05-dynamics-and-forces.md).

---

## 2. Model Anatomy (Bodies, Joints, Colliders & Force Elements)

The scene consists of **5 entities** total: 2 bodies, 1 revolute joint, and 2 `Force` elements (`drive_torque` and `gravity`). There are 0 spring-dampers, 0 colliders, 0 drivers, and 0 signal blocks.

```mermaid
flowchart LR
    GR["Body: ground (Fixed)\nClevis Pedestal"] ---|"Joint: spindle\nRevolute at [0,0,0]\n(2 constraint eqs)"| FW["Body: flywheel\nm = 2.5 kg, Izz = 0.12 kg·m²"]
    DT["Force: drive_torque\napplied_torque (world)\nT0 = [0, 0, 1.8] N·m × cos(2*pi*0.4*t)"] -->|"Pure Z-moment"| FW
    GV["Force: gravity\n[0, -9.81, 0] m/s²"] -->|"Weight (reacted at spindle)"| FW
```

### Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Orientation | Initial Velocity $\mathbf{v}$ / $\boldsymbol{\omega}$ | Gravity | Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | 1 | $[1,\; 1,\; 1]$ | $[0,\; 0,\; 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | `true` | `meshes/clevis_pedestal.glb` |
| `flywheel` | No | 2.5 | $[1,\; 1,\; 0.12]$ | $[0,\; 0,\; 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | `true` | `meshes/flywheel_rotor.glb` |

> **DOF Accounting:** 2 planar bodies provide $2 \times 3 = 6$ coordinates. Ground fixed constraints remove 3 DOF and the planar revolute joint `spindle` removes 2 translational DOF ($x, y$), leaving $6 - 5 = \mathbf{1\text{ DOF}}$ (rotation $\phi$ about $+Z$).

### Joints

| Name | Type | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{q}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | $\mathbf{q}_j$ (local $j$) | Length |
|---|---|---|---|---|---|---|---|---|
| `spindle` | `revolute` | `ground` | `flywheel` | $[0,\; 0,\; 0]$ | $[0,\; 0,\; 0]$ | $[0,\; 0,\; 0]$ | $[0,\; 0,\; 0]$ | $0$ |

### Force Elements

| Name | Type | Enabled | Target Body | Frame | Base Vector | Scalar Expression $f(t)$ |
|---|---|---|---|---|---|---|
| `drive_torque` | `applied_torque` | `true` | `flywheel` | `world` | $\mathbf{T}_0 = [0,\; 0,\; 1.8]\text{ N}\cdot\text{m}$ | `cos(2*pi*0.4*t)` |
| `gravity` | `gravity` | `true` | Global | World | $\mathbf{g} = [0,\; -9.81,\; 0]\text{ m/s}^2$ | — |

---

## 3. Governing Force Law & Sign Conventions

### Applied Torque (`forcerun.cpp`)

At each step boundary $t$, `ForceSystem::EvaluateForceElement` evaluates the scalar expression $f(t)$ and computes the world-frame pure moment vector:

$$
\mathbf{T}_w(t) = f(t) \cdot
\begin{cases}
\mathbf{T}_0 & \text{if }\texttt{frame = world} \\
\mathbf{R}(\mathbf{q}_i)\,\mathbf{T}_0 & \text{if }\texttt{frame = local}
\end{cases}
$$

In planar mode, only the $Z$-component is retained ($T_x = T_y = 0$), and the pure moment $+\mathbf{T}_w$ is applied to `body_i` (with $-\mathbf{T}_w$ applied to optional `body_j` if configured). For `drive_torque` with $T_0 = 1.8\text{ N}\cdot\text{m}$ and $\omega_f = 2\pi(0.4) = 0.8\pi \approx 2.5133\text{ rad/s}$:

$$
\tau_z(t) = 1.8\cos(\omega_f t)\text{ N}\cdot\text{m}
$$

### Exact Closed-Form Analytical Verification

With $I_{zz} = 0.12\text{ kg}\cdot\text{m}^2$ and zero initial angle and velocity ($\phi(0) = 0$, $\dot{\phi}(0) = 0$), Euler's rotational equation $I_{zz}\ddot{\phi} = T_0 \cos(\omega_f t)$ integrates directly:

$$
\ddot{\phi}(t) = \frac{T_0}{I_{zz}}\cos(\omega_f t) = 15\cos(0.8\pi t)\text{ rad/s}^2
$$

$$
\dot{\phi}(t) = \frac{T_0}{I_{zz}\,\omega_f}\sin(\omega_f t) \approx 5.9683\sin(0.8\pi t)\text{ rad/s}
$$

$$
\phi(t) = \frac{T_0}{I_{zz}\,\omega_f^2}\left(1 - \cos(\omega_f t)\right) \approx 2.3747\left(1 - \cos(0.8\pi t)\right)\text{ rad}
$$

Compare the exact continuous analytical predictions against the zero-order-hold step-boundary discrete simulation ($\Delta t = 0.01\text{ s}$):
- **Peak angular speed:** Analytical $\pm 5.9683\text{ rad/s}$ vs. simulated $[-5.8935,\; +6.0435]\text{ rad/s}$ (the small $\pm 0.075\text{ rad/s} = \frac{1}{2}\ddot{\phi}(0)\Delta t$ shift is the exact textbook first-order zero-order-hold offset because $\tau_z$ is evaluated at the start of each $0.01\text{ s}$ step).
- **End velocity at $t = 4.0\text{ s}$:** Analytical $5.9683\sin(3.2\pi) = -3.508\text{ rad/s}$ vs. simulated $-3.3722\text{ rad/s}$.
- **Peak angle:** Analytical $2 \times 2.3747 = 4.749\text{ rad}$ vs. simulated $5.0309\text{ rad}$.

> **Numerical Insight:** Because external `Force` elements are held constant across each RK4 step (`SetBodyForce` zero-order hold), reducing `step_size` from `0.01 s` to `0.001 s` converges the discrete result directly onto the exact continuous sine/cosine solution!

---

## 4. GUI Inspection & Simulation Walkthrough

1. **Open & Validate:** Load `assets/examples/forces/applied_torque.msim`. The Status Bar displays **1 DOF** with zero issues.
2. **Inspect the Rotor & Torque Element:**
   - Select `flywheel` to check $m = 2.5\text{ kg}$ and $I_{zz} = 0.12\text{ kg}\cdot\text{m}^2$.
   - Select `drive_torque` to view `torque = [0, 0, 1.8]` and `expression = cos(2*pi*0.4*t)`.
3. **Run & Visualize:** Press **F5** (Play) to run for $4.0\text{ s}$ ($1.6$ oscillation cycles at $0.4\text{ Hz}$). Watch the spoked flywheel spin forward nearly $288^\circ$ ($5.03\text{ rad}$), reverse cleanly back to $0^\circ$, and repeat.
4. **Plot Angle, Angular Velocity, and Torque:**
   - Open **Plot 1** and graph `flywheel.position.phi`, `flywheel.velocity.phi`, and `drive_torque.torque.tz`.
   - Notice the classic $90^\circ$ phase lag between `drive_torque.torque.tz` ($\cos$) and `flywheel.velocity.phi` ($\sin$), and the $180^\circ$ inversion between torque and angular position offset.
   - Switch to the **Spectrum** tab on `flywheel.velocity.phi` to verify a dominant spectral peak at $0.4\text{ Hz}$.
5. **Check Spindle Bearing Reactions:** Plot `spindle.joint_force_j.fy` ($+24.525\text{ N}$ upward on `flywheel`) and `spindle.joint_force_i.fy` ($-24.525\text{ N}$ downward on `ground`)—or inspect **Matrices** $\to$ `CONSTRAINT_RHS` $\boldsymbol{\lambda}$—to confirm that the spindle supports the flywheel's exact static weight $m g = 2.5 \times 9.81 = 24.525\text{ N}$ continuously while the pure applied torque introduces zero radial bearing load.

---

## 5. Verified Simulation Results

Verified via headless `msim-editor`:

- **Validation:** `valid = true`, `0` errors, `0` warnings; `initial_constraint_error = 0`, `initial_velocity_error = 0`.
- **Execution:** `state = finished`, `400 / 400` steps, `final_time = 4.0 s`, `401` samples, `0` invalid samples, `69` recorded signals, `collision_world = false`.
- **Final-Step Constraint Residuals:** Position max residual = `0`, velocity max residual = `0`.

### System Energy Audit (`analysis.energy`)

| Energy Quantity | Start ($t = 0\text{ s}$) | End ($t = 4.0\text{ s}$) | Physical Interpretation |
|---|---:|---:|---|
| Kinetic Energy (KE) | $0\text{ J}$ | $0.6823\text{ J}$ | Pure rotational KE: $\frac{1}{2} I_{zz}\dot{\phi}^2 = \frac{1}{2}(0.12)(-3.3722)^2 = 0.6823\text{ J}$. |
| Potential Energy (PE) | $0\text{ J}$ | $0\text{ J}$ | CG remains fixed at $y = 0$. |
| Elastic Energy | $0\text{ J}$ | $0\text{ J}$ | No `SpringDamper` elements. |
| Total Mechanical Energy | $0\text{ J}$ | $0.6823\text{ J}$ | Peaks at $\frac{1}{2}(0.12)(6.0435)^2 = 2.1914\text{ J}$ at maximum angular speed. |
| Dissipated / External Work | $0\text{ J}$ / $0\text{ J}$ | $0\text{ J}$ / $0\text{ J}$ | `analysis.energy` does not integrate `ForceComponent` external work; `balance_drift = 2.19141 J` equals the peak kinetic energy injected by `drive_torque`. |

### Verified Key Signal Ranges (`analysis.signal`)

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---:|---:|---:|---:|---:|---:|
| `flywheel.position.x` | `length` (m) | $0$ | $0$ | $0$ | $0$ | $0$ | $0$ |
| `flywheel.position.y` | `length` (m) | $0$ | $0$ | $0$ | $0$ | $0$ | $0$ |
| `flywheel.position.phi` | `angle` (rad) | $0$ | $4.613$ | $0$ | $5.0309$ | $2.657$ | $3.1746$ |
| `flywheel.velocity.x` | `velocity` (m/s) | $0$ | $0$ | $0$ | $0$ | $0$ | $0$ |
| `flywheel.velocity.y` | `velocity` (m/s) | $0$ | $0$ | $0$ | $0$ | $0$ | $0$ |
| `flywheel.velocity.phi` | `angular_velocity` (rad/s) | $0$ | $-3.3722$ | $-5.8935$ | $6.0435$ | $1.1462$ | $4.1343$ |

---

## 6. Experiments to Try

1. **Step-Size Convergence Against Analytical Solution:** Lower `SimSettings.step_size` from `0.01 s` to `0.001 s` and re-run. Watch `flywheel.velocity.phi` converge cleanly from $[-5.8935, +6.0435]$ to the exact analytical $\pm 5.9683\text{ rad/s}$ and `flywheel.position.phi` peak converge from $5.0309\text{ rad}$ to $4.7494\text{ rad}$.
2. **Sine vs. Cosine Torque Drift:** Change `drive_torque.expression` from `cos(2*pi*0.4*t)` to `sin(2*pi*0.4*t)`. Because $\int_0^t \sin(\omega_f \tau)\,d\tau = \frac{1}{\omega_f}(1 - \cos(\omega_f t)) \ge 0$, the flywheel will now rotate **unidirectionally** in $+Z$ with a pulsing speed instead of oscillating back and forth!
3. **Add Rotational Bearing Friction:** Add a new `Force` entity with `type = friction`, `body_i = ground`, `body_j = flywheel`, `rotational = true`, `coulomb_force = 0.4`, `viscous_damping = 0.05`. Re-run and observe flat stick–slip plateaus in `flywheel.velocity.phi` near zero crossings.
