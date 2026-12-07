# PID Position Servo

| Property | Value |
|---|---|
| **Example File** | `msim-gui/assets/examples/controls/pid_position_servo.msim` |
| **Category** | Control Systems (`controls`) |
| **Mode & Up-Axis** | Planar (2D XY, Z out-of-plane), Y-up |
| **Analysis Type** | Dynamic (closed-loop linear servo) |
| **Verified Topology** | 2 bodies (`ground`, `carriage`), 1 prismatic joint, 1 gravity force, 8 signal blocks, 6 coordinates, 5 constraints, **1 DOF** |
| **Duration & Step Size** | $t_{\text{end}} = 4.0\text{ s}$, $\Delta t = 0.005\text{ s}$ (800 steps, 801 samples) |
| **Gravity** | Active via `gravity` Force entity: $\mathbf{g} = [0,\; -9.81,\; 0]\text{ m/s}^2$ (carried vertically by rail) |
| **Units & Display** | MKS (`m`, `s`, `N`; angles displayed in `degrees`) |
| **Key Features** | Low-pass filtered feedback (`low_pass`), PID controller, explicit `saturation` stage (`[-20, 20] N`), `force_x` actuator |

---

## 1. Physical Overview & Engineering Objectives

The **PID Position Servo** models a motorized linear stage sliding along a horizontal rail, driven to a $0.5\text{ m}$ step target at $t = 0.2\text{ s}$. Compared with [PID Pendulum Control](pid_pendulum_control.md), this example expands the control pipeline with two realistic mechatronic stages: a **first-order low-pass sensor filter** (`sensor_filter`) in the feedback path and an **explicit actuator saturation block** (`force_limit`) downstream of the PID controller.

This example teaches:

1. **Translational Force Actuation:** Closing a loop from `carriage.position.x` back to `carriage.force_x` on a 1-DOF prismatic stage.
2. **Sensor Filtering Trade-Offs:** Seeing how a `low_pass` feedback filter ($T_f = 0.03\text{ s}$) smooths measurements while introducing phase lag that slightly increases overshoot.
3. **Internal Anti-Windup vs. External Actuator Saturation:** Because `servo_pid` clamps internally at $\pm 30\text{ N}$ while the downstream `force_limit` block clips harder at $\pm 20\text{ N}$, the PID output briefly hits $30\text{ N}$ while the physical motor only delivers $20\text{ N}$—providing a textbook demonstration of mild saturation-induced overshoot ($9.8\%$).

For block equations and execution ordering, see [Node Diagram & Signal Blocks](../../diagram-and-blocks.md) and [Simulation, Physics & Signals Architecture](../../../technical/msim-gui/simulation-physics-signals.md).

---

## 2. Mechanical Plant Anatomy

### Rigid Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Angle $\phi$ | Initial Velocity ($\mathbf{v}$, $\boldsymbol{\omega}$) | Gravity Enabled | Visual Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | $1.0$ | $[1.0,\; 1.0,\; 1.0]$ | $[0,\; 0,\; 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0},\; \mathbf{0}$ | Yes | `meshes/linear_rail_2m.glb` |
| `carriage` | No | $2.0$ | $[1.0,\; 1.0,\; 0.05]$ | $[0,\; 0,\; 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0},\; \mathbf{0}$ | Yes | `meshes/linear_carriage.glb` |

### Kinematic Joints & Force Elements

| Entity | Category | Type | Configuration |
|---|---|---|---|
| `rail_guide` | Joint | `prismatic` | `ground` ($\mathbf{p}_i = [-1, 0, 0]$, $\mathbf{q}_i = [0, 0, 0]$) $\leftrightarrow$ `carriage` ($\mathbf{p}_j = [0, 0, 0]$, $\mathbf{q}_j = [1, 0, 0]$); horizontal $+X$ rail |
| `gravity` | Force | `gravity` | Enabled; $\mathbf{g} = [0, -9.81, 0]\text{ m/s}^2$ (supported vertically by `rail_guide` normal reaction) |

### Degree-of-Freedom Accounting (`sim.validate`)

| Quantity | Count | Details |
|---|---|---|
| Generalized coordinates $n_c$ | $6$ | $2\text{ bodies} \times 3\text{ planar coordinates } (x, y, \phi)$ |
| Ground constraints | $3$ | Fixes `ground` |
| Joint constraints | $2$ | `rail_guide` prismatic joint removes $y$ and $\phi$ |
| Driver constraints | $0$ | Free horizontal translation $x(t)$ |
| **Total constraints $m$** | **$5$** | $3 + 2 = 5$ |
| **Net DOF ($n_c - m$)** | **$1$** | Single translational DOF $x(t)$ driven by `force_actuator` |

---

## 3. Control Architecture & Signal-Block Wiring

### Complete Signal-Block Specification

| Block Name | `BlockKind` | Inputs | Outputs / Targets | Parameters |
|---|---|---|---|---|
| `target_position` | `step` | *(none)* | Reference $x_{\text{ref}}(t)$ | `amplitude = 0.5` m, `delay_time = 0.2 s`, `initial = 0` |
| `position_sensor` | `source` | *(none)* | Raw position $x(t)$ | `source = carriage`, `quantity = position.x` |
| `sensor_filter` | `low_pass` | `u1 = position_sensor` | Filtered position $x_f(t)$ | `time_constant = 0.03 s`, `initial = 0` |
| `position_error` | `sum` | `u1 = target_position`, `u2 = sensor_filter` | Error $e(t) = x_{\text{ref}} - x_f$ | `signs = "+-"` |
| `servo_pid` | `pid` | `u1 = position_error` | Commanded force $u_{\text{pid}}(t)$ | `kp = 28`, `ki = 6`, `kd = 10`, `lower = -30`, `upper = 30` (with anti-windup), `time_constant = 0.03 s`, `initial = 0` |
| `force_limit` | `saturation` | `u1 = servo_pid` | Saturated force $F_x(t)$ | `lower = -20` N, `upper = 20` N |
| `force_actuator` | `actuator` | `u1 = force_limit` | Writes `carriage.force_x` | `target = carriage`, `target_quantity = force_x` |
| `servo_scope` | `scope` | `u1 = target_position`, `u2 = position_sensor`, `u3 = force_limit` | Live Scope plot | `span = 4.0 s` |

### Closed-Loop Feedback Topology

```mermaid
flowchart LR
    REF["target_position (step)<br/>0 -> 0.5 m at 0.2 s"] -->|u1 +| SUM(("position_error<br/>sum +-"))
    SUM -->|e| PID["servo_pid (pid)<br/>kp=28, ki=6, kd=10<br/>clamp [-30, 30], tau_d=0.03 s"]
    PID -->|u_pid| SAT["force_limit (saturation)<br/>[-20, +20] N"]
    SAT -->|F_x| ACT["force_actuator<br/>target: carriage.force_x"]
    ACT ==> PLANT["Linear Stage Plant (1 DOF)<br/>m=2.0 kg on horizontal rail"]
    PLANT ==> SENS["position_sensor (source)<br/>carriage.position.x"]
    SENS -->|x| LPF["sensor_filter (low_pass)<br/>T_f = 0.03 s"]
    LPF -->|u2 -| SUM

    REF -.->|u1| SCOPE["servo_scope (scope)<br/>span = 4 s"]
    SENS -.->|u2| SCOPE
    SAT -.->|u3| SCOPE
```

---

## 4. Governing Equations & Control Law

### Mechanical Plant (Double Integrator)

Because `rail_guide` constrains motion strictly to the horizontal $X$-axis, gravity exerts zero work along $X$ and the carriage obeys a pure frictionless double-integrator plant:

$$
m\,\ddot{x}(t) = F_x(t), \qquad m = 2.0\text{ kg}
$$

### Discrete Low-Pass Feedback Filter

At each fixed step $h = \Delta t = 0.005\text{ s}$, `sensor_filter` (`low_pass` with $T_f = 0.03\text{ s}$) outputs its current state $x_{f,n}$ and updates via the implicit-Euler first-order recursion:

$$
x_{f,n+1} = x_{f,n} + \frac{h}{T_f + h}\left(x_n - x_{f,n}\right) = x_{f,n} + \frac{1}{7}\left(x_n - x_{f,n}\right)
$$

This corresponds to a continuous cutoff frequency $f_c = \frac{1}{2\pi T_f} \approx 5.31\text{ Hz}$.

### PID Controller & Downstream Force Saturation

With filtered error $e(t) = x_{\text{ref}}(t) - x_f(t)$, the PID and saturation cascade computes:

$$
u_{\text{pid}}(t) = \operatorname{clamp}\!\left(K_p\,e + K_i\!\int e\,dt + K_d\,d_f,\; -30,\; +30\right), \qquad \tau_d\,\dot{d}_f + d_f = \dot{e}
$$

$$
F_x(t) = \operatorname{clamp}\!\left(u_{\text{pid}}(t),\; -20,\; +20\right)
$$

with $K_p = 28\text{ N/m}$, $K_i = 6\text{ N/(m}\cdot\text{s)}$, $K_d = 10\text{ N}\cdot\text{s/m}$, and $\tau_d = 0.03\text{ s}$.

Notice the unsaturated linear PD characteristics on the $2\text{ kg}$ carriage:

$$
\omega_n = \sqrt{\frac{K_p}{m}} = \sqrt{\frac{28}{2}} \approx 3.74\text{ rad/s}, \qquad \zeta = \frac{K_d}{2\sqrt{K_p m}} = \frac{10}{2\sqrt{56}} \approx 0.668
$$

Because $u_{\text{pid}}$ saturates at $+30\text{ N}$ during the step onset while `force_limit` clips the applied force to $+20\text{ N}$ (maximum acceleration $a_{\max} = 20/2 = 10\text{ m/s}^2$), the carriage experiences brief actuator saturation plus filter lag, producing a peak position of $0.5490\text{ m}$ ($9.8\%$ overshoot) before settling smoothly back toward $0.50\text{ m}$.

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Example:** Select **File > Examples > Controls > PID Position Servo** (`controls/pid_position_servo.msim`).
2. **Inspect the Signal Chain in the Diagram:** Switch to the **Diagram** tab and trace the feedback loop: `position_sensor` $\to$ `sensor_filter` $\to$ `position_error` $\to$ `servo_pid` $\to$ `force_limit` $\to$ `force_actuator`.
3. **Open `servo_scope`:** Double-click `servo_scope` to watch `target_position`, `position_sensor`, and `force_limit` stream live during playback.
4. **Validate & Run:** Click **Validate** (confirm **1 DOF**, 0 errors) and press **Play** (`Space`). Watch the carriage accelerate rapidly rightward at $t = 0.2\text{ s}$, slightly overshoot $0.5\text{ m}$ to $0.549\text{ m}$, and ease back to the target.
5. **Compare Pre- and Post-Saturation Effort:** Open the **Plot** panel and overlay:
   - `block.servo_pid.value` (peaks at $+30\text{ N}$) vs. `block.force_limit.value` (flat-topped at $+20\text{ N}$),
   - `block.position_sensor.value` vs. `block.sensor_filter.value` (visible phase lag of $\approx 0.03\text{ s}$ during the fast transient),
   - `carriage.velocity.x` (peaks at $1.327\text{ m/s}$ and reverses lightly to $-0.0609\text{ m/s}$ during overshoot recovery).

---

## 6. Verified Simulation Results

Verified via headless execution (`msim-editor --headless`) with `dt = 0.005 s`, `end_time = 4.0 s`, Baumgarte `alpha = 10`, `beta = 10`:

- **Run Status:** `finished`, `800 / 800` steps (`801` samples, `0` invalid samples, `68` signals recorded).
- **Final-Step Max Constraint Residual:** position $= 1.6263 \times 10^{-19}$, velocity $= 7.9198 \times 10^{-20}$.
- **Closed-Loop Performance:**
  - **Target Step:** $0.5000\text{ m}$ at $t = 0.2\text{ s}$.
  - **Peak Position & Overshoot:** $0.5490\text{ m}$ ($9.8\%$ overshoot), settling to $0.5121\text{ m}$ (remaining error $-0.0122\text{ m}$) with near-zero velocity ($-0.0028\text{ m/s}$) at $t = 4.0\text{ s}$.
  - **Actuator Saturation:** `servo_pid` hits $+30.0\text{ N}$ while `force_limit` caps applied motor force at $+20.0\text{ N}$; braking force peaks at $-6.3895\text{ N}$ (unsaturated) and decays to $-0.0143\text{ N}$ at $t = 4.0\text{ s}$.
- **Energy Summary:**
  - Kinetic Energy: $0 \to 7.9783 \times 10^{-6}\text{ J}$
  - Potential Energy: $0 \to -0.0080\text{ J}$ (caused by the tiny $-0.0004\text{ m}$ downward drift along the $0.0456^\circ$ rail-normal tilt in `msim-core`'s `prismatic2d.h`, which constructs the planar normal using `90.0 * 3.14 / 180.0` $\implies \cos(1.57) \approx 7.963 \times 10^{-4}\text{ rad}$, while the constraint residual itself stays at $1.63 \times 10^{-19}$)
  - Energy Balance Drift: $1.758133\text{ J}$ (reflects closed-loop actuator work injected and removed by `force_actuator`).

| Signal | Unit | Start | End ($t = 4.0\text{ s}$) | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `carriage.position.x` | `length` (m) | $0$ | $0.5121$ | $0$ | $0.5490$ | $0.4584$ | $0.4833$ |
| `carriage.position.y` | `length` (m) | $0$ | $-0.0004$ | $-0.0004$ | $0$ | $-0.0004$ | $0.0004$ |
| `carriage.velocity.x` | `velocity` (m/s) | $0$ | $-0.0028$ | $-0.0609$ | $1.3270$ | $0.1279$ | $0.3647$ |
| `block.target_position.value` | `none` | $0$ | $0.5000$ | $0$ | $0.5000$ | $0.4750$ | $0.4874$ |
| `block.position_sensor.value` | `none` | $0$ | $0.5121$ | $0$ | $0.5490$ | $0.4584$ | $0.4833$ |
| `block.sensor_filter.value` | `none` | $0$ | $0.5122$ | $0$ | $0.5486$ | $0.4539$ | $0.4807$ |
| `block.position_error.value` | `none` | $0$ | $-0.0122$ | $-0.0486$ | $0.4999$ | $0.0211$ | $0.1214$ |
| `block.servo_pid.value` | `none` | $0$ | $-0.0143$ | $-6.3895$ | $30.0$ | $0.1803$ | $4.9527$ |
| `block.force_limit.value` | `none` | $0$ | $-0.0143$ | $-6.3895$ | $20.0$ | $-0.0170$ | $3.8403$ |

---

## 7. Experiments to Try

1. **Match Internal Anti-Windup to External Saturation:** Lower `servo_pid` clamp limits from `[-30, 30]` to `[-20, 20]` so the PID block's anti-windup matches `force_limit` exactly. Re-run and observe the reduction in overshoot and faster return to $0.500\text{ m}$.
2. **Explore Feedback-Filter Phase Lag:** Increase `sensor_filter` `time_constant` from `0.03 s` to `0.15 s` and then `0.30 s`. Watch the added phase lag steadily erode phase margin, increasing overshoot and eventually triggering sustained oscillations.
3. **Add a Constant Disturbance Load:** Because this plant is a pure double integrator, adding a horizontal disturbance force (e.g., `Force` type `applied_force` with `force = [-5, 0, 0]` on `carriage`) reveals the power of integral action (`ki = 6`): the carriage deflects briefly, then `servo_pid` automatically builds up $+5\text{ N}$ of steady-state force to reject the load with zero steady-state error.
