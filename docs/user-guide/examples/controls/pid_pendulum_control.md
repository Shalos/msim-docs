# PID Pendulum Control

| Property | Value |
|---|---|
| **Example File** | `msim-gui/assets/examples/controls/pid_pendulum_control.msim` |
| **Category** | Control Systems (`controls`) |
| **Mode & Up-Axis** | Planar (2D XY, Z out-of-plane), Y-up |
| **Analysis Type** | Dynamic (closed-loop feedback control) |
| **Verified Topology** | 2 bodies (`ground`, `pendulum`), 1 revolute joint, 1 gravity force, 6 signal blocks, 6 coordinates, 5 constraints, **1 DOF** |
| **Duration & Step Size** | $t_{\text{end}} = 4.0\text{ s}$, $\Delta t = 0.005\text{ s}$ (800 steps, 801 samples) |
| **Gravity** | Active via `gravity` Force entity: $\mathbf{g} = [0,\; -9.81,\; 0]\text{ m/s}^2$ |
| **Units & Display** | MKS (`m`, `s`, `N`; angles displayed in `degrees`) |
| **Key Features** | Closed-loop PID block with filtered derivative & anti-windup clamp, `torque_z` actuator, live `scope` |

---

## 1. Physical Overview & Engineering Objectives

**PID Pendulum Control** introduces closed-loop feedback control in `msim-gui` by regulating a nonlinear, gravity-loaded planar pendulum from rest ($\phi = 0^\circ$, hanging straight down) to a $60^\circ$ ($\pi/3 \approx 1.0472\text{ rad}$) step setpoint applied at $t = 0.3\text{ s}$.

Unlike [Smooth Step Positioning](../drivers/smooth_step_positioning.md) (which uses a 0-DOF hard kinematic constraint), the pendulum here retains its natural **1 DOF**. Its motion emerges purely from Newton–Euler rigid-body dynamics driven by a torque actuator computed every step by a signal-block feedback loop.

This example teaches:

1. **Closing the Sensor-Controller-Actuator Loop:** Reading a body coordinate via a `source` block (`pendulum.position.phi`), subtracting from a `step` reference, computing control effort in a `pid` block, and injecting world-frame torque back into the plant via an `actuator` (`torque_z`).
2. **Integral Action Under Gravity Disturbance:** Why a purely proportional–derivative (PD) controller always droops below $60^\circ$ under constant gravity load $\tau_g = m g l \sin\phi$, and how integral action (`ki = 18`) builds up the steady-state holding torque ($6.37\text{ N}\cdot\text{m}$ at $60^\circ$).
3. **Practical PID Protections:** Observing derivative low-pass filtering (`time_constant = 0.03 s`) and output saturation with integral anti-windup (`lower = -25`, `upper = 25` N·m) when the step command first hits.

For the full catalog of signal blocks and actuator targets, see [Node Diagram & Signal Blocks](../../diagram-and-blocks.md) and [Simulation, Physics & Signals Architecture](../../../technical/msim-gui/simulation-physics-signals.md).

---

## 2. Mechanical Plant Anatomy

### Rigid Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Angle $\phi$ | Initial Velocity ($\mathbf{v}$, $\boldsymbol{\omega}$) | Gravity Enabled | Visual Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | $1.0$ | $[1.0,\; 1.0,\; 1.0]$ | $[0,\; 0,\; 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0},\; \mathbf{0}$ | Yes | `meshes/clevis_pedestal.glb` |
| `pendulum` | No | $1.5$ | $[1.0,\; 1.0,\; 0.18]$ | $[0,\; -0.5,\; 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0},\; \mathbf{0}$ | Yes | `meshes/pendulum_arm_1m.glb` |

> **Pivot Inertia & Gravity Load:** With CG $l = 0.5\text{ m}$ below `pivot`:
> - Pivot moment of inertia: $I_O = I_{zz} + m l^2 = 0.18 + 1.5(0.5)^2 = 0.555\text{ kg}\cdot\text{m}^2$.
> - Maximum gravity torque (horizontal, $90^\circ$): $m g l = 1.5 \times 9.81 \times 0.5 = 7.3575\text{ N}\cdot\text{m}$.
> - Holding torque at $60^\circ$ ($\pi/3$): $m g l \sin(\pi/3) = 7.3575 \times \frac{\sqrt{3}}{2} = 6.3718\text{ N}\cdot\text{m}$.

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
| Driver constraints | $0$ | Free dynamic motion under gravity and actuated torque |
| **Total constraints $m$** | **$5$** | $3 + 2 = 5$ |
| **Net DOF ($n_c - m$)** | **$1$** | Single rotational DOF $\phi(t)$ regulated by closed-loop control |

---

## 3. Control Architecture & Signal-Block Wiring

### Complete Signal-Block Specification

| Block Name | `BlockKind` | Inputs | Outputs / Targets | Parameters |
|---|---|---|---|---|
| `setpoint` | `step` | *(none)* | Scalar reference $\phi_{\text{ref}}(t)$ | `amplitude = 1.047198` ($\pi/3\text{ rad} = 60^\circ$), `delay_time = 0.3 s`, `initial = 0` |
| `angle_sensor` | `source` | *(none)* | Scalar angle $\phi(t)$ | `source = pendulum`, `quantity = position.phi` |
| `angle_error` | `sum` | `u1 = setpoint`, `u2 = angle_sensor` | Scalar error $e(t) = u_1 - u_2$ | `signs = "+-"` |
| `pid_controller` | `pid` | `u1 = angle_error` | Saturated torque command $u(t)$ | `kp = 32`, `ki = 18`, `kd = 6`, `lower = -25`, `upper = 25` (with anti-windup), `time_constant = 0.03 s`, `initial = 0` |
| `torque_actuator` | `actuator` | `u1 = pid_controller` | Writes `pendulum.torque_z` | `target = pendulum`, `target_quantity = torque_z` |
| `response_scope` | `scope` | `u1 = setpoint`, `u2 = angle_sensor`, `u3 = pid_controller` | Live Scope plot | `span = 4.0 s` |

### Closed-Loop Feedback Topology

```mermaid
flowchart LR
    SP["setpoint (step)<br/>0 -> 1.0472 rad at 0.3 s"] -->|u1 +| SUM(("angle_error<br/>sum +-"))
    SUM -->|e| PID["pid_controller (pid)<br/>kp=32, ki=18, kd=6<br/>clamp [-25, 25], tau_d=0.03 s"]
    PID -->|tau_z| ACT["torque_actuator<br/>target: pendulum.torque_z"]
    ACT ==> PLANT["Pendulum Plant (1 DOF)<br/>m=1.5 kg, I_O=0.555 kg*m^2<br/>gravity [0, -9.81, 0]"]
    PLANT ==> SENS["angle_sensor (source)<br/>pendulum.position.phi"]
    SENS -->|u2 -| SUM

    SP -.->|u1| SCOPE["response_scope (scope)<br/>span = 4 s"]
    SENS -.->|u2| SCOPE
    PID -.->|u3| SCOPE
```

> **Zero-Order Hold Execution:** `msim-gui` evaluates the signal graph after each fixed integration step ($\Delta t = 0.005\text{ s}$, i.e., $200\text{ Hz}$ control update rate) and holds `torque_z` constant across the next physics step. Because the feedback loop closes through the physical rigid body, it naturally breaks algebraic cycles without requiring an explicit delay block.

---

## 4. Governing Equations & Control Law

### Nonlinear Pendulum Dynamics

About `pivot`, the closed-loop equation of motion for the 1-DOF pendulum is:

$$
I_O\,\ddot{\phi} + m g l \sin\phi = \tau_z(t)
$$

with $I_O = 0.555\text{ kg}\cdot\text{m}^2$ and $m g l = 7.3575\text{ N}\cdot\text{m}$.

### Filtered PID Control Law with Anti-Windup

Defining the tracking error $e(t) = \phi_{\text{ref}}(t) - \phi(t)$, the continuous-time counterpart of the `pid_controller` block with derivative filter time constant $\tau_d = 0.03\text{ s}$ is:

$$
\tau_{\text{raw}}(t) = K_p\,e(t) + K_i \int_0^t e(\sigma)\,d\sigma + K_d\,d_f(t), \qquad \tau_d\,\dot{d}_f + d_f = \dot{e}
$$

$$
\tau_z(t) = \operatorname{clamp}\!\left(\tau_{\text{raw}}(t),\; -25,\; +25\right)
$$

with $K_p = 32\text{ N}\cdot\text{m/rad}$, $K_i = 18\text{ N}\cdot\text{m/(rad}\cdot\text{s)}$, and $K_d = 6\text{ N}\cdot\text{m}\cdot\text{s/rad}$. When the raw output exceeds $\pm 25\text{ N}\cdot\text{m}$—which occurs immediately at the $t = 0.3\text{ s}$ step onset because $K_p e + K_d d_f$ jumps well above $25\text{ N}\cdot\text{m}$—the PID block's built-in anti-windup clamps integral growth to prevent excessive overshoot.

Linearizing about $\phi_0 = 60^\circ$ ($\cos\phi_0 = 0.5$), the proportional stiffness + gravity restoring stiffness yields an approximate closed-loop undamped frequency and damping ratio:

$$
\omega_n \approx \sqrt{\frac{K_p + m g l\cos\phi_0}{I_O}} = \sqrt{\frac{32 + 3.68}{0.555}} \approx 8.02\text{ rad/s}, \qquad \zeta \approx \frac{K_d}{2\sqrt{I_O(K_p + m g l\cos\phi_0)}} \approx 0.67
$$

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Example:** Choose **File > Examples > Controls > PID Pendulum Control** (`controls/pid_pendulum_control.msim`).
2. **Inspect the Diagram:** Switch to the **Diagram** tab to examine the full closed-loop signal chain (`setpoint`, `angle_sensor`, `angle_error`, `pid_controller`, `torque_actuator`, `response_scope`).
3. **Open the Live Scope Tab:** Double-click `response_scope` in the Diagram (or toggle **Open Scope** in Properties) to dock the live 3-channel Scope at the bottom of the window.
4. **Inspect PID Gains:** Select `pid_controller` in the Diagram or Model tree and check **Properties**: `kp = 32`, `ki = 18`, `kd = 6`, `lower = -25`, `upper = 25`, `time_constant = 0.03 s`.
5. **Validate & Run:** Click **Validate** (confirm **1 DOF**, 0 errors) and press **Play** (`Space`). Watch the pendulum hold vertical for $0.3\text{ s}$, then swing briskly upward without overshoot toward $60^\circ$ while the Scope plots setpoint, measured angle, and control torque in real time.
6. **Compare Signals in the Plot Panel:** Plot `block.setpoint.value` vs. `pendulum.position.phi` (tracking accuracy), `block.angle_error.value` (error decay), and `block.pid_controller.value` (initial $25\text{ N}\cdot\text{m}$ saturation pulse followed by braking dip to $-10.51\text{ N}\cdot\text{m}$ and steady holding torque near $6.28\text{ N}\cdot\text{m}$).

---

## 6. Verified Simulation Results

Verified via headless execution (`msim-editor --headless`) with `dt = 0.005 s`, `end_time = 4.0 s`, Baumgarte `alpha = 10`, `beta = 10`:

- **Run Status:** `finished`, `800 / 800` steps (`801` samples, `0` invalid samples, `66` signals recorded).
- **Final-Step Max Constraint Residual:** position $= 1.6653 \times 10^{-16}$, velocity $= 1.2421 \times 10^{-15}$.
- **Closed-Loop Performance:**
  - **Setpoint:** $1.0472\text{ rad}$ ($60.00^\circ$) applied at $t = 0.3\text{ s}$.
  - **Zero Overshoot:** `pendulum.position.phi` climbs smoothly to a maximum (and final) value of $1.0250\text{ rad}$ ($58.73^\circ$) at $t = 4.0\text{ s}$—remaining error $0.0222\text{ rad}$ ($1.27^\circ$) continues decaying toward zero via integral action.
  - **Peak Angular Speed:** $4.7511\text{ rad/s}$, settling to $0.0123\text{ rad/s}$ by $t = 4.0\text{ s}$.
  - **Actuator Effort:** Hits the upper clamp ($+25.0\text{ N}\cdot\text{m}$) at step onset, dips to $-10.5075\text{ N}\cdot\text{m}$ while braking, and settles to $6.2849\text{ N}\cdot\text{m}$ (closely matching the exact static gravity torque $7.3575\sin(1.0250) = 6.2877\text{ N}\cdot\text{m}$).
- **Energy Summary:**
  - Kinetic Energy: $0 \to 4.1751 \times 10^{-5}\text{ J}$
  - Potential Energy: $-7.3575 \to -3.8193\text{ J}$ ($\Delta V = +3.5382\text{ J}$ lifted against gravity)
  - Total Mechanical Energy: $-7.3575 \to -3.8192\text{ J}$
  - *Note on `balance_drift = 6.778576 J`:* Signal-block `actuator` torques inject energy directly into body external forces rather than through kinematic driver constraints, so `External Work` reports `6.78e-10 J` while `balance_drift` reflects the cumulative mechanical work performed by the closed-loop PID motor.

| Signal | Unit | Start | End ($t = 4.0\text{ s}$) | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `pendulum.position.x` | `length` (m) | $0$ | $0.4274$ | $0$ | $0.4274$ | $0.3685$ | $0.3892$ |
| `pendulum.position.y` | `length` (m) | $-0.5$ | $-0.2596$ | $-0.5$ | $-0.2596$ | $-0.3055$ | $0.3139$ |
| `pendulum.position.phi` | `angle` (rad) | $0$ | $1.0250$ | $0$ | $1.0250$ | $0.8681$ | $0.9184$ |
| `pendulum.velocity.phi` | `angular_velocity` (rad/s) | $0$ | $0.0123$ | $-0.0687$ | $4.7511$ | $0.2559$ | $0.8919$ |
| `block.setpoint.value` | `none` | $0$ | $1.0472$ | $0$ | $1.0472$ | $0.9688$ | $1.0072$ |
| `block.angle_sensor.value` | `none` | $0$ | $1.0250$ | $0$ | $1.0250$ | $0.8681$ | $0.9184$ |
| `block.angle_error.value` | `none` | $0$ | $0.0222$ | $0$ | $1.0472$ | $0.1007$ | $0.1996$ |
| `block.pid_controller.value` | `none` | $0$ | $6.2849$ | $-10.5075$ | $25.0$ | $5.4283$ | $7.0560$ |

---

## 7. Experiments to Try

1. **Observe Steady-State Gravity Droop (PD Only):** Set `ki = 0` on `pid_controller` and re-run. Without integral action, the pendulum stalls permanently below $60^\circ$ where $K_p(\phi_{\text{ref}} - \phi_{\text{ss}}) = m g l \sin\phi_{\text{ss}}$ (around $\phi_{\text{ss}} \approx 0.87\text{ rad} \approx 50^\circ$, a $10^\circ$ droop error!).
2. **Faster Integral Elimination vs. Overshoot:** Increase `ki` from `18` to `45` (keeping `kp = 32`, `kd = 6`) or raise `end_time` to `8.0 s`. Compare how quickly `block.angle_error.value` reaches zero versus how much overshoot appears above $1.0472\text{ rad}$.
3. **Compare Linear PID Against Nonlinear Gravity Compensation:** Open [Lua Script Controller](lua_script_controller.md), which controls the exact same pendulum plant (`m = 1.5 kg`, `Izz = 0.18 kg·m²`) using an inline Lua feedforward term $m g l\sin\phi$, and compare rise time and steady-state error against pure linear PID.
