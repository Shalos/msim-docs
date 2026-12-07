# Linear Spring-Damper

Oscillate a vertical 1-DOF suspended mass inside an overhead test frame using `msim-core`'s native **`SpringDamper`** component—demonstrating full 4-stage RK4 integration and exact energy conservation auditing.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/forces/linear_spring_damper.msim` |
| **Category** | Forces & Contact (`forces`) |
| **Tags** | `force`, `spring-damper`, `oscillator`, `planar` |
| **Mode / Analysis** | Planar (2D, $Y$-up) / Dynamic |
| **Verified Bodies / Constraints / DOF** | 2 bodies (6 coords) / 5 constraint eqs (3 ground + 2 prismatic) / **1 DOF** |
| **Duration & Step Size ($\Delta t$)** | $t \in [0,\; 4.0]\text{ s}$, $\Delta t = 0.005\text{ s}$ (800 steps) |
| **Gravity** | `settings.gravity = [0, 0, 0]`; active `Force` entity `gravity`: $[0,\; -9.81,\; 0]\text{ m/s}^2$ |
| **Collision World** | Inactive (0 colliders) |
| **Force Element Highlighted** | Native `SpringDamper` (`coil_spring`: $k = 90\text{ N/m}$, $c = 1.8\text{ N}\cdot\text{s/m}$, $l_0 = 0.45\text{ m}$, $F_{\text{act}} = 0\text{ N}$) |
| **Solver & Units** | RK4 with Baumgarte stabilization ($\alpha = 10$, $\beta = 10$), MKS (`m`, `s`, `N`, `deg` display) |

---

## 1. Physical Overview & Force Element Purpose

This example isolates the dedicated **`SpringDamper`** component (backed directly by `msim-core`'s `msim::planar::SpringDamper<T>`), configured as a textbook vertical 1-DOF mass–spring–damper oscillator. A $2.5\text{ kg}$ weight (`suspended_mass`) is guided vertically by a prismatic joint (`vertical_guide`) inside a rigid test frame (`ground`) and suspended from the top crossbar by `coil_spring` ($k = 90\text{ N/m}$, $c = 1.8\text{ N}\cdot\text{s/m}$, free length $l_0 = 0.45\text{ m}$).

At $t = 0$, the mass is released from rest at the spring's exact unloaded free length ($y_0 = -0.55\text{ m}$, mass's top hook attachment at $y = -0.45\text{ m}$, $0.45\text{ m}$ below the crossbar anchor at $y = 0\text{ m}$). Gravity pulls the mass downward past its static equilibrium ($y_{\text{eq}} = -0.8225\text{ m}$) to a lowest excursion of $y_{\min} = -1.0481\text{ m}$, initiating a lightly damped ($\zeta = 0.06$) oscillation at $\omega_n = 6.0\text{ rad/s}$ ($0.955\text{ Hz}$).

Unlike the external `Force` components (`bushing`, `drag`, `friction`, `torsional_spring_damper`) which inject zero-order-hold wrenches between steps, a native `SpringDamper` is evaluated inside `msim-core` at **all four RK4 stages** ($t$, $t+h/2$, $t+h/2$, $t+h$) and has its elastic potential energy and viscous dissipation explicitly audited by `analysis.energy`—achieving a verified total energy balance drift of only **$5.19 \times 10^{-5}\text{ J}$** over 800 steps!

For complete conceptual and theoretical details, see [Forces, Springs, Dampers & Penalty Contact](../../forces-and-contact.md) and [Lecture 5: Multibody Dynamics, Quasi-Velocities & Force Elements](../../../technical/msim-core/05-dynamics-and-forces.md#62-2d-3d-springdamperactuator-sda-elements).

---

## 2. Model Anatomy (Bodies, Joints, Colliders & Force Elements)

The scene contains **5 entities** total: 2 bodies, 1 prismatic joint, 1 native linear `SpringDamper`, and 1 `Force` entity (`gravity`). There are 0 colliders, 0 drivers, and 0 signal blocks.

```mermaid
flowchart TD
    GR["Body: ground (Fixed)\nOverhead Test Frame"] ---|"Joint: vertical_guide\nPrismatic along +Y\n(2 constraint eqs)"| SM["Body: suspended_mass\nm = 2.5 kg, Izz = 0.05 kg·m²\nStart: y = -0.55 m (unloaded)"]
    GR <-->|"SpringDamper: coil_spring\npi=[0,0,0], pj=[0,0.1,0]\nk = 90 N/m, c = 1.8 N·s/m, l0 = 0.45 m"| SM
    GV["Force: gravity\n[0, -9.81, 0] m/s²"] -->|"Weight m·g = -24.525 N"| SM
```

### Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Orientation | Initial Velocity $\mathbf{v}$ / $\boldsymbol{\omega}$ | Gravity | Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | 1 | $[1,\; 1,\; 1]$ | $[0,\; 0,\; 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | `true` | `meshes/overhead_test_frame.glb` |
| `suspended_mass` | No | 2.5 | $[1,\; 1,\; 0.05]$ | $[0,\; -0.55,\; 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | `true` | `meshes/suspended_mass.glb` |

> **DOF Accounting:** 2 planar bodies yield $2 \times 3 = 6$ coordinates. Ground fixed constraints remove 3 DOF and the vertical prismatic joint `vertical_guide` removes 2 DOF ($x, \phi$), leaving $6 - 5 = \mathbf{1\text{ DOF}}$ (vertical translation along $Y$).

### Joints

| Name | Type | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{q}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | $\mathbf{q}_j$ (local $j$) | Length |
|---|---|---|---|---|---|---|---|---|
| `vertical_guide` | `prismatic` | `ground` | `suspended_mass` | $[0,\; -1.55,\; 0]$ | $[0,\; -0.55,\; 0]$ | $[0,\; 0,\; 0]$ | $[0,\; 1,\; 0]$ | $0$ |

### Linear Spring-Dampers

| Name | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | $k$ (N/m) | $c$ (N·s/m) | $l_0$ (m) | $F_{\text{act}}$ (N) | Enabled |
|---|---|---|---|---|---|---|---|---|---|
| `coil_spring` | `ground` | `suspended_mass` | $[0,\; 0,\; 0]$ | $[0,\; 0.1,\; 0]$ | $90$ | $1.8$ | $0.45$ | $0$ | `true` |

### Force Elements

| Name | Type | Enabled | Parameters |
|---|---|---|---|
| `gravity` | `gravity` | `true` | `acceleration = [0, -9.81, 0]` $\text{m/s}^2$ |

---

## 3. Governing Force Law & Sign Conventions

### Native Linear Spring–Damper–Actuator Law (`msim-core` `springdamper2d.h`)

Let $\mathbf{d} = \mathbf{r}_{P_j} - \mathbf{r}_{P_i}$ be the separation vector pointing from `ground` anchor $P_i = [0, 0]^T$ to `suspended_mass` hook $P_j = [0, y + 0.1]^T$, with length $l = \|\mathbf{d}\|$, unit direction $\hat{\mathbf{u}} = \mathbf{d}/l = [0, -1]^T$ (pointing downward), and lengthening rate $\dot{l} = \hat{\mathbf{u}}\cdot \dot{\mathbf{d}} = -\dot{y}$.

`msim-core` evaluates the scalar axial force using the **compression-positive (push-apart) convention**:

$$
F_s = k\,(l_0 - l) - c\,\dot{l} + F_{\text{act}} = 90\,(0.45 - l) - 1.8\,\dot{l}
$$

The vector force $\mathbf{F} = F_s\,\hat{\mathbf{u}}$ acts on `body_j` (`suspended_mass`) at $P_j$ and $-\mathbf{F}$ acts on `body_i` (`ground`) at $P_i$. Verify the sign when the mass drops below $y_0 = -0.55\text{ m}$:
- The spring stretches ($l > 0.45\text{ m}$), making $F_s = k(l_0 - l) < 0$ (negative = tension).
- Multiplying negative $F_s$ by downward unit vector $\hat{\mathbf{u}} = [0, -1]^T$ produces an **upward** restoring force $\mathbf{F} = [0,\; +|F_s|]^T$ on `suspended_mass`!

### Exact Analytical Oscillator Parameters

Let $z(t) = l(t) - l_0 = -y(t) - 0.55 \ge 0$ be the downward spring stretch. Newton's second law along the vertical rail is:

$$
m\ddot{z} + c\dot{z} + k z = m g \quad \Longleftrightarrow \quad 2.5\ddot{z} + 1.8\dot{z} + 90 z = 24.525
$$

This yields exact closed-form characteristics:
- **Undamped natural frequency:** $\omega_n = \sqrt{k / m} = \sqrt{90 / 2.5} = 6.0\text{ rad/s}$ ($f_n = \frac{6}{2\pi} = 0.9549\text{ Hz}$, period $T_n = 1.0472\text{ s}$).
- **Damping ratio:** $\zeta = \frac{c}{2\sqrt{k m}} = \frac{1.8}{2\sqrt{225}} = 0.0600$ (lightly underdamped; damped frequency $\omega_d = \omega_n\sqrt{1 - \zeta^2} = 5.9892\text{ rad/s}$).
- **Static equilibrium stretch & CG height:**
  $$
  z_{\text{eq}} = \frac{m g}{k} = \frac{24.525}{90} = 0.2725\text{ m} \;\Longrightarrow\; l_{\text{eq}} = 0.7225\text{ m}, \qquad y_{\text{eq}} = -0.8225\text{ m}
  $$
- **Peak dynamic excursion (first bottom dead center at $t \approx \pi / \omega_d = 0.5245\text{ s}$):**
  $$
  z_{\max} \approx z_{\text{eq}}\!\left(1 + e^{-\pi\zeta / \sqrt{1 - \zeta^2}}\right) = 0.2725\,(1 + 0.8280) = 0.4981\text{ m} \;\Longrightarrow\; l_{\max} \approx 0.9481\text{ m},\; y_{\min} \approx -1.0481\text{ m}
  $$
  Look at the verified headless simulation results below: `coil_spring.spring_damper.length` max = **`0.9481 m`** and `suspended_mass.position.y` min = **`-1.0481 m`**—an **exact 4-decimal match** with the closed-form solution!

---

## 4. GUI Inspection & Simulation Walkthrough

1. **Open & Validate:** Load `assets/examples/forces/linear_spring_damper.msim`. Confirm **1 DOF** and zero warnings in the Status Bar.
2. **Inspect the Native `SpringDamper`:** Select `coil_spring` in the **Model** tree. Notice in **Properties** that all four parameters (`free_length = 0.45`, `stiffness = 90`, `damping = 1.8`, `actuator_force = 0`) are **`run`-bindable**—meaning they can even be adjusted live mid-run via parameters, Lua scripts, or Actuator signal blocks.
3. **Run the Simulation:** Press **F5** (Play) to run 800 steps ($4.0\text{ s}$, nearly 4 complete oscillation periods). Watch the suspended mass oscillate vertically inside the overhead frame around $y = -0.8225\text{ m}$.
4. **Verify Exact Energy Conservation in `Plot 1`:**
   - Open **Plot 1** and plot `suspended_mass.position.y`, `coil_spring.spring_damper.length`, and `coil_spring.spring_damper.force` (remember: tension reads negative under `msim-core`'s compression-positive sign convention, peaking at $-44.98\text{ N}$ at bottom dead center!).
   - In a second plot or the same plot, graph `system.energy.kinetic`, `system.energy.potential`, `system.energy.elastic`, `system.energy.dissipated`, and the derived expression `{system.energy.mechanical} + {system.energy.dissipated}`. Watch the sum remain a rock-solid flat horizontal line at $-13.4888\text{ J}$ across the entire $4.0\text{ s}$ run!
   - Switch to **Spectrum** on `suspended_mass.position.y` to confirm a sharp fundamental peak at $f_d \approx 0.953\text{ Hz}$.

---

## 5. Verified Simulation Results

Verified via headless `msim-editor`:

- **Validation:** `valid = true`, `0` errors, `0` warnings; `initial_constraint_error = 0`, `initial_velocity_error = 0`.
- **Execution:** `state = finished`, `800 / 800` steps, `final_time = 4.0 s`, `801` samples, `0` invalid samples, `67` recorded signals, `collision_world = false`.
- **Final-Step Constraint Residuals:** Position max residual = `1.6263e-19`, velocity max residual = `1.0842e-18` (machine epsilon).

### System Energy Audit (`analysis.energy`)

| Energy Quantity | Start ($t = 0\text{ s}$) | End ($t = 4.0\text{ s}$) | Physical Interpretation |
|---|---:|---:|---|
| Kinetic Energy (KE) | $0\text{ J}$ | $0.1604\text{ J}$ | Matches $\frac{1}{2}(2.5)(0.3582)^2 = 0.1604\text{ J}$. |
| Potential Energy (PE) | $-13.4888\text{ J}$ | $-19.6506\text{ J}$ | Starts at $2.5 \times 9.81 \times (-0.55) = -13.4888\text{ J}$; ends at $2.5 \times 9.81 \times (-0.8012) = -19.6506\text{ J}$. |
| Elastic Energy | $1.3867\times 10^{-31}\text{ J}$ | $2.8407\text{ J}$ | Exact $\frac{1}{2}(90)(0.7012 - 0.45)^2 = 2.8407\text{ J}$ stored in `coil_spring`. |
| Total Mechanical Energy | $-13.4888\text{ J}$ | $-16.6496\text{ J}$ | Drops monotonically as damper removes energy. |
| Dissipated Energy (`SpringDamper`) | $0\text{ J}$ | $3.1608\text{ J}$ | Exact trapezoidal integral $\int_0^4 c\dot{l}^2\,dt$. |
| External Work | $0\text{ J}$ | $9.6515\times 10^{-21}\text{ J}$ | Zero external drivers or actuators. |
| **Energy Balance Drift** | — | **$5.1900\times 10^{-5}\text{ J}$** | $\text{Mechanical} + \text{Dissipated} = -16.6496 + 3.1608 = -13.4888\text{ J}$—confirming exact 4th-order RK4 energy conservation! |

### Verified Key Signal Ranges (`analysis.signal`)

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---:|---:|---:|---:|---:|---:|
| `suspended_mass.position.x` | `length` (m) | $0$ | $-0.0002$ | $-0.0004$ | $0$ | $-0.0002$ | $0.0002$ |
| `suspended_mass.position.y` | `length` (m) | $-0.55$ | $-0.8012$ | $-1.0481$ | $-0.55$ | $-0.8235$ | $0.831$ |
| `suspended_mass.position.phi` | `angle` (rad) | $0$ | $0$ | $0$ | $0$ | $0$ | $0$ |
| `suspended_mass.velocity.x` | `velocity` (m/s) | $0$ | $0.0003$ | $-0.0012$ | $0.001$ | $-4.9775\times 10^{-5}$ | $0.0005$ |
| `suspended_mass.velocity.y` | `velocity` (m/s) | $0$ | $0.3582$ | $-1.4929$ | $1.2361$ | $-0.0625$ | $0.6622$ |
| `suspended_mass.velocity.phi` | `angular_velocity` (rad/s) | $0$ | $0$ | $0$ | $0$ | $0$ | $0$ |
| `coil_spring.spring_damper.length` | `length` (m) | $0.45$ | $0.7012$ | $0.45$ | $0.9481$ | $0.7235$ | $0.732$ |
| `coil_spring.spring_damper.force` | `force` (N) | $-4.9960\times 10^{-15}$ | $-21.9676$ | $-44.9768$ | $-4.9960\times 10^{-15}$ | $-24.7317$ | $26.6485$ |

---

## 6. Experiments to Try

1. **Undamped Exact Conservation Benchmark (`damping = 0`):** Set `coil_spring.damping = 0` and re-run. Verify that `suspended_mass.position.y` oscillates indefinitely between exactly $-0.5500\text{ m}$ and $-1.0950\text{ m}$ ($y_0 - 2 z_{\text{eq}}$) with `coil_spring.spring_damper.force` swinging between $0\text{ N}$ and $-49.05\text{ N}$ ($-2 m g$), while `system.energy.mechanical` stays constant to $< 10^{-4}\text{ J}$!
2. **Active Gravity Compensation via `actuator_force`:** Remember `msim-core`'s push-apart sign convention (`actuator_force > 0` pushes apart, `actuator_force < 0` pulls together). Set `coil_spring.actuator_force = -24.525` N (pulling `suspended_mass` upward with exact weight $m g$). Re-run and watch the mass hover motionless at $y = -0.55\text{ m}$!
3. **Critical Damping Comparison:** Increase `coil_spring.damping` from `1.8` to $c_{\text{cr}} = 2\sqrt{k m} = 30.0\text{ N}\cdot\text{s/m}$ and verify that `suspended_mass.position.y` glides smoothly to $y_{\text{eq}} = -0.8225\text{ m}$ with zero overshoot (since `SpringDamper` runs natively inside all 4 RK4 stages, RK4 handles $c = 30\text{ N}\cdot\text{s/m}$ smoothly at $\Delta t = 0.005\text{ s}$!).
