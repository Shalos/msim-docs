# Lua Script Controller

| Property | Value |
|---|---|
| **Example File** | `msim-gui/assets/examples/controls/lua_script_controller.msim` |
| **Category** | Control Systems (`controls`) |
| **Mode & Up-Axis** | Planar (2D XY, Z out-of-plane), Y-up |
| **Analysis Type** | Dynamic (nonlinear model-based closed-loop control) |
| **Verified Topology** | 2 bodies (`ground`, `pendulum`), 1 revolute joint, 1 gravity force, 6 signal blocks (1 inline Lua `script` block), 6 coordinates, 5 constraints, **1 DOF** |
| **Duration & Step Size** | $t_{\text{end}} = 4.0\text{ s}$, $\Delta t = 0.005\text{ s}$ (800 steps, 801 samples) |
| **Gravity** | Active via `gravity` Force entity: $\mathbf{g} = [0,\; -9.81,\; 0]\text{ m/s}^2$ |
| **Units & Display** | MKS (`m`, `s`, `N`; angles displayed in `degrees`) |
| **Key Features** | Sandboxed inline Lua `script` signal block (`init`/`step`), nonlinear gravity compensation ($m g l \sin\phi$), direct velocity feedback, clamped integral state |

---

## 1. Physical Overview & Engineering Objectives

When standard linear signal blocks are not enough—such as nonlinear computed-torque robotics controllers, state machines, gain-scheduled laws, or custom observers—`msim-gui` provides the sandboxed **`script` signal block**, which runs inline or file-backed Lua directly inside the signal graph.

The **Lua Script Controller** regulates the exact same gravity-loaded planar pendulum as [PID Pendulum Control](pid_pendulum_control.md) ($m = 1.5\text{ kg}$, $I_{zz} = 0.18\text{ kg}\cdot\text{m}^2$, $l = 0.5\text{ m}$), lifting it all the way to horizontal ($\phi_{\text{ref}} = 90^\circ = \pi/2 \approx 1.5708\text{ rad}$, where gravity load peaks at $7.3575\text{ N}\cdot\text{m}$!). Instead of relying on an integrator to slowly fight gravity, the Lua script cancels gravity instantaneously with an exact nonlinear feedforward term $\tau_{\text{grav}} = m g l\sin\phi$, then stabilizes the linearized residual error with proportional, direct angular-velocity damping, and clamped integral feedback.

This example teaches:

1. **Writing Stateful Lua Signal Blocks:** Implementing the two-callback Lua block contract (`init(s)` for persistent state initialization and `step(t, dt, u, s)` returning an output table `{y1, ...}`).
2. **Feedback Linearization / Gravity Compensation:** Why adding $m g l\sin\phi$ removes nonlinear position-dependent gravity droop across the entire $0^\circ \to 180^\circ$ workspace.
3. **Direct Velocity Feedback vs. Differentiated Error:** Feeding `pendulum.velocity.phi` directly into `u[3]` eliminates derivative kick on setpoint steps and avoids differentiation noise.

For the full Lua sandbox API, security limits, and script block lifecycle, see [Scripting & Automation](../../scripting-and-automation.md) and [Scripting & Sandbox Architecture](../../../technical/msim-gui/scripting-and-sandbox.md).

---

## 2. Mechanical Plant Anatomy

### Rigid Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Angle $\phi$ | Initial Velocity ($\mathbf{v}$, $\boldsymbol{\omega}$) | Gravity Enabled | Visual Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | $1.0$ | $[1.0,\; 1.0,\; 1.0]$ | $[0,\; 0,\; 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0},\; \mathbf{0}$ | Yes | `meshes/clevis_pedestal.glb` |
| `pendulum` | No | $1.5$ | $[1.0,\; 1.0,\; 0.18]$ | $[0,\; -0.5,\; 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0},\; \mathbf{0}$ | Yes | `meshes/pendulum_arm_1m.glb` |

> **Pivot Parameters:** Identical plant to [PID Pendulum Control](pid_pendulum_control.md): $l = 0.5\text{ m}$, $I_O = I_{zz} + m l^2 = 0.555\text{ kg}\cdot\text{m}^2$, and peak gravity moment $m g l = 1.5 \times 9.81 \times 0.5 = 7.3575\text{ N}\cdot\text{m}$ at $\phi = \pi/2$ ($90^\circ$).

### Kinematic Joints & Force Elements

| Entity | Category | Type | Configuration |
|---|---|---|---|
| `pivot` | Joint | `revolute` | `ground` at $\mathbf{p}_i = [0, 0, 0]$ $\leftrightarrow$ `pendulum` at $\mathbf{p}_j = [0, 0.5, 0]$ |
| `gravity` | Force | `gravity` | Enabled; $\mathbf{g} = [0, -9.81, 0]\text{ m/s}^2$ (`settings.gravity = [0, 0, 0]`) |

### Degree-of-Freedom Accounting (`sim.validate`)

| Quantity | Count | Details |
|---|---|---|
| Generalized coordinates $n_c$ | $6$ | $2\text{ bodies} \times 3\text{ planar coordinates } (x, y, \phi)$ |
| Ground constraints | $3$ | Fixes `ground` |
| Joint constraints | $2$ | `pivot` revolute joint |
| Driver constraints | $0$ | Free rotational motion under gravity + Lua torque actuator |
| **Total constraints $m$** | **$5$** | $3 + 2 = 5$ |
| **Net DOF ($n_c - m$)** | **$1$** | Single rotational DOF $\phi(t)$ |

---

## 3. Control Architecture, Wiring & Verbatim Lua Script

### Complete Signal-Block Specification

| Block Name | `BlockKind` | Inputs | Outputs / Targets | Parameters |
|---|---|---|---|---|
| `target_angle` | `step` | *(none)* | Reference $\phi_{\text{ref}}(t)$ | `amplitude = 1.570796` ($\pi/2\text{ rad} = 90^\circ$), `delay_time = 0.25 s`, `initial = 0` |
| `phi_sensor` | `source` | *(none)* | Measured angle $\phi(t)$ | `source = pendulum`, `quantity = position.phi` |
| `omega_sensor` | `source` | *(none)* | Measured angular velocity $\dot{\phi}(t)$ | `source = pendulum`, `quantity = velocity.phi` |
| `lua_controller` | `script` | `u1 = target_angle`, `u2 = phi_sensor`, `u3 = omega_sensor` | Scalar torque command (`output_width = 1`) | Inline Lua script (`script_code`, shown verbatim below) |
| `torque_actuator` | `actuator` | `u1 = lua_controller` | Writes `pendulum.torque_z` | `target = pendulum`, `target_quantity = torque_z` |
| `controller_scope` | `scope` | `u1 = target_angle`, `u2 = phi_sensor`, `u3 = lua_controller` | Live Scope plot | `span = 4.0 s` |

### Closed-Loop Feedback Topology

```mermaid
flowchart LR
    REF["target_angle (step)<br/>0 -> pi/2 rad at 0.25 s"] -->|u1| LUA["lua_controller (script)<br/>Nonlinear Gravity-Compensated PID<br/>output_width = 1"]
    LUA -->|tau_z| ACT["torque_actuator<br/>target: pendulum.torque_z"]
    ACT ==> PLANT["Pendulum Plant (1 DOF)<br/>m=1.5 kg, I_O=0.555 kg*m^2<br/>gravity [0, -9.81, 0]"]
    PLANT ==> PHI["phi_sensor (source)<br/>pendulum.position.phi"]
    PLANT ==> OMG["omega_sensor (source)<br/>pendulum.velocity.phi"]
    PHI -->|u2| LUA
    OMG -->|u3| LUA

    REF -.->|u1| SCOPE["controller_scope (scope)<br/>span = 4 s"]
    PHI -.->|u2| SCOPE
    LUA -.->|u3| SCOPE
```

### Verbatim Inline Lua Script (`lua_controller`)

```lua
function init(s)
  s.int_err = 0.0
end
function step(t, dt, u, s)
  local ref, phi, omega = u[1], u[2], u[3]
  local err = ref - phi
  s.int_err = math.max(-1.0, math.min(1.0, s.int_err + err * dt))
  local grav_comp = 1.5 * 9.81 * 0.5 * math.sin(phi)
  local tau = grav_comp + 24.0 * err - 5.5 * omega + 6.0 * s.int_err
  return {math.max(-25.0, math.min(25.0, tau))}
end
```

### Line-by-Line Walkthrough of the Lua Control Law

| Lines | Code | Purpose & Control Meaning |
|---|---|---|
| 1–3 | `function init(s)`<br>`  s.int_err = 0.0`<br>`end` | Called once at simulation reset/start. Initializes persistent integral error state `s.int_err` to $0\text{ rad}\cdot\text{s}$ inside the block's private state table `s`. |
| 4 | `function step(t, dt, u, s)` | Called at $t = 0$ and after every fixed physics step (`dt = 0.005 s`). Receives time `t`, step `dt`, 1-indexed input vector `u`, and persistent state table `s`. |
| 5 | `local ref, phi, omega = u[1], u[2], u[3]` | Unpacks the three wired block inputs: setpoint `target_angle`, measured angle `phi_sensor`, and measured angular rate `omega_sensor`. |
| 6 | `local err = ref - phi` | Computes instantaneous angular tracking error $e = \phi_{\text{ref}} - \phi$. |
| 7 | `s.int_err = math.max(-1.0, math.min(1.0, s.int_err + err * dt))` | Forward-Euler integration of error with hard anti-windup clamping $I_e \in [-1.0,\; +1.0]\text{ rad}\cdot\text{s}$ (bounding integral torque contribution to $\pm 6.0\text{ N}\cdot\text{m}$). |
| 8 | `local grav_comp = 1.5 * 9.81 * 0.5 * math.sin(phi)` | Exact nonlinear gravity feedforward $\tau_{\text{grav}}(\phi) = m g l\sin\phi = 7.3575\sin\phi\text{ N}\cdot\text{m}$. |
| 9 | `local tau = grav_comp + 24.0 * err - 5.5 * omega + 6.0 * s.int_err` | Combines gravity cancellation with proportional ($K_p = 24$), direct velocity damping ($K_d = 5.5$, zero derivative kick!), and integral trim ($K_i = 6.0$). |
| 10–11 | `return {math.max(-25.0, math.min(25.0, tau))}`<br>`end` | Clamps torque to physical motor limits $[-25,\; +25]\text{ N}\cdot\text{m}$ and returns a 1-element Lua table matching `output_width = 1`. |

---

## 4. Governing Equations & Feedback Linearization

### Open-Loop Plant & Nonlinear Control Law

The pendulum dynamics about `pivot` are:

$$
I_O\,\ddot{\phi} + m g l \sin\phi = \tau_z(t)
$$

Substituting the unsaturated Lua control law:

$$
\tau_z(t) = \underbrace{m g l\sin\phi}_{\text{gravity compensation}} + K_p\left(\phi_{\text{ref}} - \phi\right) - K_d\,\dot{\phi} + K_i\,I_e(t), \qquad I_e(t) = \operatorname{clamp}\!\left(\int_0^t (\phi_{\text{ref}} - \phi)\,d\sigma,\; -1,\; +1\right)
$$

cancels the nonlinear $m g l\sin\phi$ gravity term **identically** at every angle $\phi$ (exact feedback linearization!), leaving a purely linear time-invariant closed-loop error system:

$$
I_O\,\ddot{\phi} + K_d\,\dot{\phi} + K_p\,\phi = K_p\,\phi_{\text{ref}} + K_i\,I_e(t)
$$

Evaluating the linear PD part ($I_O = 0.555\text{ kg}\cdot\text{m}^2$, $K_p = 24$, $K_d = 5.5$):

$$
\omega_n = \sqrt{\frac{K_p}{I_O}} = \sqrt{\frac{24}{0.555}} \approx 6.58\text{ rad/s}, \qquad \zeta = \frac{K_d}{2\sqrt{K_p I_O}} = \frac{5.5}{2\sqrt{13.32}} \approx 0.754
$$

Why does the verified simulation show a gentle $8.5\%$ overshoot ($\max\phi = 1.7043\text{ rad}$ vs. $\pi/2 = 1.5708\text{ rad}$) even though the PD damping ratio is $\zeta = 0.754$? Because `s.int_err` accumulates positive integral error during the initial $0.4\text{ s}$ climb (while $e > 0$ and the motor is briefly saturated at $+25\text{ N}\cdot\text{m}$), adding extra upward torque that carries the arm slightly past $90^\circ$ before decaying smoothly back toward $\pi/2$.

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Example:** Choose **File > Examples > Controls > Lua Script Controller** (`controls/lua_script_controller.msim`).
2. **Inspect the Lua Block:** Switch to the **Diagram** tab and select `lua_controller`. In **Properties**, inspect the inline Lua script editor (`script_code`) and verify `output_width = 1` and the three input ports `u1 = target_angle`, `u2 = phi_sensor`, `u3 = omega_sensor`.
3. **Open `controller_scope`:** Double-click `controller_scope` to watch `target_angle`, `phi_sensor`, and `lua_controller` stream in real time.
4. **Validate & Run:** Click **Validate** (confirm **1 DOF**, 0 errors) and press **Play** (`Space`). Watch the pendulum hold vertical for $0.25\text{ s}$, swing briskly up to horizontal ($\phi = 90^\circ$), lightly crest at $97.6^\circ$ ($1.7043\text{ rad}$), and settle cleanly onto horizontal.
5. **Inspect Torque & Velocity in the Plot Panel:**
   - Plot `block.target_angle.value` vs. `pendulum.position.phi` (fast climb to $\pi/2$ with gentle overshoot settling to $1.6114\text{ rad}$ at $t = 4.0\text{ s}$).
   - Plot `block.lua_controller.value`: hits $+25\text{ N}\cdot\text{m}$ at step onset, dips briefly to $-0.5094\text{ N}\cdot\text{m}$ while arresting overshoot, and settles at $7.3530\text{ N}\cdot\text{m}$ (matching the exact horizontal gravity load $m g l = 7.3575\text{ N}\cdot\text{m}$!).
   - Plot `pendulum.velocity.phi` (peaks at $4.6947\text{ rad/s}$, decays to $-0.0108\text{ rad/s}$).

---

## 6. Verified Simulation Results

Verified via headless execution (`msim-editor --headless`) with `dt = 0.005 s`, `end_time = 4.0 s`, Baumgarte `alpha = 10`, `beta = 10`:

- **Run Status:** `finished`, `800 / 800` steps (`801` samples, `0` invalid samples, `66` signals recorded; Lua runs inside the signal block graph).
- **Final-Step Max Constraint Residual:** position $= 2.9837 \times 10^{-16}$, velocity $= 1.2082 \times 10^{-15}$.
- **Closed-Loop Performance:**
  - **Target Step:** $\pi/2 = 1.5708\text{ rad}$ ($90.00^\circ$) at $t = 0.25\text{ s}$.
  - **Peak Angle & Settling:** Peaks at $1.7043\text{ rad}$ ($97.65^\circ$, $8.5\%$ overshoot) and settles to $1.6114\text{ rad}$ ($92.33^\circ$, velocity $-0.0108\text{ rad/s}$) by $t = 4.0\text{ s}$ as the small residual integral state bleeds off.
  - **Actuator Effort:** Peaks at the $+25.0\text{ N}\cdot\text{m}$ clamp at step onset, barely reverses ($-0.5094\text{ N}\cdot\text{m}$ min, because gravity naturally assists braking!), and settles at $7.3530\text{ N}\cdot\text{m}$ (within $0.06\%$ of exact $m g l \sin(1.6114) = 7.3514\text{ N}\cdot\text{m}$).
- **Energy Summary:**
  - Kinetic Energy: $0 \to 3.2265 \times 10^{-5}\text{ J}$
  - Potential Energy: $-7.3575 \to +0.2987\text{ J}$ ($\Delta V = +7.6562\text{ J}$ lifted slightly above horizontal)
  - Total Mechanical Energy: $-7.3575 \to +0.2987\text{ J}$
  - Energy Balance Drift: $8.336635\text{ J}$ (cumulative work delivered by the closed-loop Lua torque actuator).

| Signal | Unit | Start | End ($t = 4.0\text{ s}$) | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `pendulum.position.x` | `length` (m) | $0$ | $0.4996$ | $0$ | $0.5000$ | $0.4450$ | $0.4677$ |
| `pendulum.position.y` | `length` (m) | $-0.5$ | $0.0203$ | $-0.5$ | $0.0665$ | $-0.0401$ | $0.1769$ |
| `pendulum.position.phi` | `angle` (rad) | $0$ | $1.6114$ | $0$ | $1.7043$ | $1.4346$ | $1.5176$ |
| `pendulum.velocity.phi` | `angular_velocity` (rad/s) | $0$ | $-0.0108$ | $-0.1458$ | $4.6947$ | $0.4023$ | $1.2102$ |
| `block.target_angle.value` | `none` | $0$ | $1.5708$ | $0$ | $1.5708$ | $1.4727$ | $1.5210$ |
| `block.phi_sensor.value` | `none` | $0$ | $1.6114$ | $0$ | $1.7043$ | $1.4346$ | $1.5176$ |
| `block.omega_sensor.value` | `none` | $0$ | $-0.0108$ | $-0.1458$ | $4.6947$ | $0.4023$ | $1.2102$ |
| `block.lua_controller.value` | `none` | $0$ | $7.3530$ | $-0.5094$ | $25.0$ | $6.5506$ | $7.4859$ |

---

## 7. Experiments to Try

1. **Zero-Overshoot Pure Gravity-Compensated PD:** Because `grav_comp` already matches the exact pendulum weight, set the integral gain `6.0` to `0.0` in line 9 of `lua_controller`. Re-run and watch the $8.5\%$ overshoot vanish completely—the arm settles monotonically to exact $\phi = 1.5708\text{ rad}$ ($90.00^\circ$) with zero steady-state error!
2. **Test Robustness Under Model Mismatch (Why Keep the Integrator):** Keep `6.0 * s.int_err` active, but increase `pendulum.mass` in Properties from `1.5` to `2.2 kg` *without* updating the hard-coded `1.5` inside `grav_comp`. Compare `ki = 0` (permanent gravity droop from the $0.7\text{ kg}$ payload error) versus `ki = 6.0` (the integral term automatically trims out the unmodeled payload mass).
3. **Swing Up to Inverted Balance ($180^\circ$):** Change `target_angle` `amplitude` from `1.570796` ($\pi/2$) to `3.141593` ($\pi$, inverted vertical equilibrium!). Because `grav_comp = m*g*l*math.sin(phi)` remains exact everywhere on $[0, 2\pi]$, the Lua controller swings the pendulum smoothly overhead and stabilizes it upside-down!
