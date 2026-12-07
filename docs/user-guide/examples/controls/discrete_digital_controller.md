# Discrete Digital Controller

| Property | Value |
|---|---|
| **Example File** | `msim-gui/assets/examples/controls/discrete_digital_controller.msim` |
| **Category** | Control Systems (`controls`) |
| **Mode & Up-Axis** | Planar (2D XY, Z out-of-plane), Y-up |
| **Analysis Type** | Dynamic (sampled-data digital control loop) |
| **Verified Topology** | 2 bodies (`ground`, `flywheel`), 1 revolute joint, 1 gravity force, 9 signal blocks, 6 coordinates, 5 constraints, **1 DOF** |
| **Duration & Step Size** | $t_{\text{end}} = 4.0\text{ s}$, $\Delta t = 0.005\text{ s}$ (800 steps, 801 samples) |
| **Gravity** | Active via `gravity` Force entity: $\mathbf{g} = [0,\; -9.81,\; 0]\text{ m/s}^2$ (balanced CG at spindle $\implies$ zero gravity torque) |
| **Units & Display** | MKS (`m`, `s`, `N`; angles displayed in `degrees`) |
| **Key Features** | Zero-order hold (`zoh`), 1-step computational delay (`unit_delay`), digital `pid`, slew-rate limiter (`rate_limiter`), limit-cycle stability study |

---

## 1. Physical Overview & Engineering Objectives

Real embedded controllers never act instantaneously in continuous time: encoders are sampled periodically through a **zero-order hold**, microcontrollers incur **computational transport delay**, power stages clamp **peak torque**, and motor drivers impose **slew-rate limits** on how rapidly torque can reverse.

The **Discrete Digital Controller** wires all four real-world digital-control blocks in series to drive a balanced, frictionless $0.12\text{ kg}\cdot\text{m}^2$ flywheel toward a $90^\circ$ ($\pi/2 \approx 1.5708\text{ rad}$) step target. Crucially, with its stock parameters—a slow $20\text{ Hz}$ sampler ($T_s = 0.05\text{ s}$), a $1$-step compute delay, a $\pm 4\text{ N}\cdot\text{m}$ PID clamp, and a tight $\pm 15\text{ N}\cdot\text{m/s}$ slew-rate limiter on an undamped double-integrator plant—the accumulated phase lag pushes the closed loop into a **large-amplitude, saturation-bounded limit cycle**!

This example teaches:

1. **Sampled-Data Block Pipeline:** Chaining `zoh`, `unit_delay`, `pid`, and `rate_limiter` in `msim-gui` to model realistic digital firmware and drive electronics.
2. **Phase-Lag & Slew-Rate Instability:** Observing firsthand why a PID controller that would be benign in continuous time becomes violently oscillatory when paired with slow sampling, transport lag, and slow torque slewing on a low-inertia frictionless rotor.
3. **Diagnostic Control Stabilization:** Using the Scope and Plot tools to identify the destabilizing blocks and systematically tune the loop back into crisp, well-damped convergence.

For exact definitions of `zoh`, `unit_delay`, and `rate_limiter`, see [Node Diagram & Signal Blocks](../../diagram-and-blocks.md) and [Simulation, Physics & Signals Architecture](../../../technical/msim-gui/simulation-physics-signals.md).

---

## 2. Mechanical Plant Anatomy

### Rigid Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Angle $\phi$ | Initial Velocity ($\mathbf{v}$, $\boldsymbol{\omega}$) | Gravity Enabled | Visual Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | $1.0$ | $[1.0,\; 1.0,\; 1.0]$ | $[0,\; 0,\; 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0},\; \mathbf{0}$ | Yes | `meshes/clevis_pedestal.glb` |
| `flywheel` | No | $2.5$ | $[1.0,\; 1.0,\; 0.12]$ | $[0,\; 0,\; 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0},\; \mathbf{0}$ | Yes | `meshes/flywheel_rotor.glb` |

> **Zero Gravity Load, Zero Passive Damping:** Because `flywheel` has its center of mass directly on `spindle` at `[0, 0, 0]`, gravity produces zero net torque (potential energy remains $0\text{ J}$). With no viscous friction, the flywheel is a pure undamped rotational double integrator ($I_{zz}\ddot{\phi} = \tau_z$) with zero natural phase margin of its own.

### Kinematic Joints & Force Elements

| Entity | Category | Type | Configuration |
|---|---|---|---|
| `spindle` | Joint | `revolute` | `ground` at $\mathbf{p}_i = [0, 0, 0]$ $\leftrightarrow$ `flywheel` at $\mathbf{p}_j = [0, 0, 0]$ |
| `gravity` | Force | `gravity` | Enabled; $\mathbf{g} = [0, -9.81, 0]\text{ m/s}^2$ (reacted entirely by `spindle`) |

### Degree-of-Freedom Accounting (`sim.validate`)

| Quantity | Count | Details |
|---|---|---|
| Generalized coordinates $n_c$ | $6$ | $2\text{ bodies} \times 3\text{ planar coordinates } (x, y, \phi)$ |
| Ground constraints | $3$ | Fixes `ground` |
| Joint constraints | $2$ | `spindle` revolute joint fixes $x_2 = y_2 = 0$ |
| Driver constraints | $0$ | Free rotation $\phi(t)$ |
| **Total constraints $m$** | **$5$** | $3 + 2 = 5$ |
| **Net DOF ($n_c - m$)** | **$1$** | Single rotational DOF $\phi(t)$ driven by `motor_torque` |

---

## 3. Control Architecture & Signal-Block Wiring

### Complete Signal-Block Specification

| Block Name | `BlockKind` | Inputs | Outputs / Targets | Parameters |
|---|---|---|---|---|
| `angle_ref` | `step` | *(none)* | Reference angle $\phi_{\text{ref}}(t)$ | `amplitude = 1.570796` ($\pi/2\text{ rad} = 90^\circ$), `delay_time = 0.2 s`, `initial = 0` |
| `encoder` | `source` | *(none)* | Measured angle $\phi(t)$ | `source = flywheel`, `quantity = position.phi` |
| `tracking_error` | `sum` | `u1 = angle_ref`, `u2 = encoder` | Continuous error $e(t) = \phi_{\text{ref}} - \phi$ | `signs = "+-"` |
| `sampler_zoh` | `zoh` | `u1 = tracking_error` | Sample-and-held error $e_s(t)$ | `sample_time = 0.05 s` ($20\text{ Hz}$ sample rate, i.e., every 10 physics steps) |
| `compute_delay` | `unit_delay` | `u1 = sampler_zoh` | Delayed sample $e_d[n] = e_s[n-1]$ | 1-step delay ($\Delta t = 0.005\text{ s}$), `initial = 0` |
| `digital_pid` | `pid` | `u1 = compute_delay` | Clamped PID command $u_{\text{pid}}$ | `kp = 3.5`, `ki = 0.6`, `kd = 0.6`, `lower = -4`, `upper = 4` (with anti-windup), `time_constant = 0.04 s`, `initial = 0` |
| `slew_limiter` | `rate_limiter` | `u1 = digital_pid` | Slew-limited torque $\tau_z(t)$ | `lower = -15` /s, `upper = 15` /s ($\text{N}\cdot\text{m/s}$), `initial = 0` |
| `motor_torque` | `actuator` | `u1 = slew_limiter` | Writes `flywheel.torque_z` | `target = flywheel`, `target_quantity = torque_z` |
| `digital_scope` | `scope` | `u1 = angle_ref`, `u2 = encoder`, `u3 = slew_limiter` | Live Scope plot | `span = 4.0 s` |

### Closed-Loop Sampled-Data Topology

```mermaid
flowchart LR
    REF["angle_ref (step)<br/>0 -> pi/2 rad at 0.2 s"] -->|u1 +| SUM(("tracking_error<br/>sum +-"))
    SUM -->|e| ZOH["sampler_zoh (zoh)<br/>T_s = 0.05 s (20 Hz)"]
    ZOH -->|e_s| DEL["compute_delay (unit_delay)<br/>z^-1 (dt = 0.005 s)"]
    DEL -->|e_d| PID["digital_pid (pid)<br/>kp=3.5, ki=0.6, kd=0.6<br/>clamp [-4, 4], tau_d=0.04 s"]
    PID -->|u_pid| RL["slew_limiter (rate_limiter)<br/>[-15, +15] N*m/s"]
    RL -->|tau_z| ACT["motor_torque<br/>target: flywheel.torque_z"]
    ACT ==> PLANT["Flywheel Plant (1 DOF)<br/>I_zz = 0.12 kg*m^2 (undamped)"]
    PLANT ==> ENC["encoder (source)<br/>flywheel.position.phi"]
    ENC -->|u2 -| SUM

    REF -.->|u1| SCOPE["digital_scope (scope)<br/>span = 4 s"]
    ENC -.->|u2| SCOPE
    RL -.->|u3| SCOPE
```

---

## 4. Governing Equations & Sampled-Data Stability Analysis

### Undamped Flywheel Plant

$$
I_{zz}\,\ddot{\phi}(t) = \tau_z(t), \qquad I_{zz} = 0.12\text{ kg}\cdot\text{m}^2
$$

### Discrete Digital Chain

1. **Zero-Order Hold (`sampler_zoh`, $T_s = 0.05\text{ s}$):**
   $$e_s(t) = e(k T_s), \qquad k T_s \le t < (k+1)T_s$$
   In the frequency domain, a zero-order hold contributes an average phase lag equivalent to half a sample period ($\tau_{\text{ZOH}} \approx T_s/2 = 0.025\text{ s}$).
2. **Computational Delay (`compute_delay`, $\Delta t = 0.005\text{ s}$):**
   $$e_d[n] = e_s[n - 1]$$
3. **Filtered PID with Saturation (`digital_pid`):**
   $$u_{\text{pid}}[n] = \operatorname{clamp}\!\left(K_p\,e_d[n] + K_i\,I[n] + K_d\,d_f[n],\; -4,\; +4\right)$$
   with $K_p = 3.5$, $K_i = 0.6$, $K_d = 0.6$, and derivative filter $\tau_d = 0.04\text{ s}$.
4. **Slew-Rate Limiter (`slew_limiter`, $\pm R = \pm 15\text{ N}\cdot\text{m/s}$):**
   $$\tau_z[n] = \tau_z[n-1] + \operatorname{clamp}\!\left(u_{\text{pid}}[n] - \tau_z[n-1],\; -R\,\Delta t,\; +R\,\Delta t\right), \qquad R\,\Delta t = 0.075\text{ N}\cdot\text{m/step}$$

### Why the Stock Configuration Enters a Limit Cycle

Calculate the continuous-time crossover frequency of the linear controller on this lightweight flywheel:

$$
\omega_n = \sqrt{\frac{K_p}{I_{zz}}} = \sqrt{\frac{3.5}{0.12}} \approx 5.40\text{ rad/s}, \qquad \zeta_{\text{ideal}} = \frac{K_d}{2\sqrt{K_p I_{zz}}} = \frac{0.6}{2\sqrt{0.42}} \approx 0.463
$$

Now examine the nonlinear **slew-rate lag** and **ZOH/derivative staircasing**:

- Because `sampler_zoh` holds $e_s$ flat for $10$ steps at a time ($T_s = 0.05\text{ s}$) and then jumps abruptly, the derivative filter inside `digital_pid` ($\tau_d = 0.04\text{ s}$) sees brief impulses separated by $0.045\text{ s}$ of zero slope—severely degrading effective derivative damping.
- Even more critically, once `digital_pid` rails to $+4\text{ N}\cdot\text{m}$ and then switches to $-4\text{ N}\cdot\text{m}$ to brake the flywheel, `slew_limiter` ($\pm 15\text{ N}\cdot\text{m/s}$) takes a full:
  $$\Delta t_{\text{slew}} = \frac{8\text{ N}\cdot\text{m}}{15\text{ N}\cdot\text{m/s}} = 0.533\text{ s}$$
  just to swing torque from $+4$ to $-4\text{ N}\cdot\text{m}$!
- During that $0.533\text{ s}$ torque-reversal lag, the flywheel continues accelerating and overshooting past $90^\circ$—at $\omega \approx 5.4\text{ rad/s}$, a $0.27\text{ s}$ half-slew lag alone adds nearly $83^\circ$ of phase lag, completely exhausting the phase margin and driving the rotor into a large-amplitude bang-bang / trapezoidal limit cycle (`phi` swinging from $-4.54\text{ rad}$ to $+13.22\text{ rad}$).

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Example:** Choose **File > Examples > Controls > Discrete Digital Controller** (`controls/discrete_digital_controller.msim`).
2. **Inspect the 9-Block Chain in the Diagram:** Switch to the **Diagram** tab and trace every digital stage: `tracking_error` $\to$ `sampler_zoh` $\to$ `compute_delay` $\to$ `digital_pid` $\to$ `slew_limiter` $\to$ `motor_torque`.
3. **Open `digital_scope`:** Double-click `digital_scope` to watch `angle_ref`, `encoder`, and `slew_limiter` live.
4. **Validate & Run:** Click **Validate** (confirm **1 DOF**, 0 errors) and press **Play** (`Space`). Watch the flywheel spin aggressively past $90^\circ$, brake late, reverse, and oscillate back and forth across multiple revolutions.
5. **Diagnose the Staircase & Slew Lag in the Plot Panel:**
   - Zoom in on $t \in [0.2, 0.8]\text{ s}$ and overlay `block.tracking_error.value` (smooth) vs. `block.sampler_zoh.value` (20 Hz staircase) vs. `block.compute_delay.value` (shifted right by $0.005\text{ s}$).
   - Overlay `block.digital_pid.value` (sharp square transitions between $\pm 4\text{ N}\cdot\text{m}$) against `block.slew_limiter.value` (slow trapezoidal ramps taking $0.533\text{ s}$ to reverse)—visually exposing the exact cause of the limit cycle!

---

## 6. Verified Simulation Results

Verified via headless execution (`msim-editor --headless`) with `dt = 0.005 s`, `end_time = 4.0 s`, Baumgarte `alpha = 10`, `beta = 10`:

- **Run Status:** `finished`, `800 / 800` steps (`801` samples, `0` invalid samples, `69` signals recorded).
- **Final-Step Max Constraint Residual:** position $= 0$, velocity $= 0$.
- **Observed Limit-Cycle Behavior:**
  - Rather than settling at $\phi_{\text{ref}} = 1.5708\text{ rad}$ ($90^\circ$), the combined ZOH staircasing, compute delay, and $\pm 15\text{ N}\cdot\text{m/s}$ slew-rate lag drive `flywheel.position.phi` into a growing oscillation spanning $[-4.5379,\; +13.2212]\text{ rad}$ (nearly three full revolutions peak-to-peak), ending at $11.7616\text{ rad}$ with angular speed $-9.8646\text{ rad/s}$ (peak speed $+20.3854\text{ rad/s}$).
  - Both `digital_pid` and `slew_limiter` rail repeatedly between $-4.0$ and $+4.0\text{ N}\cdot\text{m}$ (RMS torque $3.1853\text{ N}\cdot\text{m}$).
- **Energy Summary:**
  - Kinetic Energy: $0 \to 5.8386\text{ J}$ (exact match to $\frac{1}{2}I_{zz}\omega^2 = \frac{1}{2}(0.12)(-9.8646)^2 = 5.8386\text{ J}$)
  - Potential / Elastic / Dissipated Energy: $0\text{ J}$
  - Energy Balance Drift: $24.933841\text{ J}$ (net energy pumped into the oscillating flywheel by `motor_torque`).

| Signal | Unit | Start | End ($t = 4.0\text{ s}$) | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `flywheel.position.x, y` | `length` (m) | $0$ | $0$ | $0$ | $0$ | $0$ | $0$ |
| `flywheel.position.phi` | `angle` (rad) | $0$ | $11.7616$ | $-4.5379$ | $13.2212$ | $3.0069$ | $6.2277$ |
| `flywheel.velocity.phi` | `angular_velocity` (rad/s) | $0$ | $-9.8646$ | $-13.6083$ | $20.3854$ | $2.9306$ | $10.0957$ |
| `block.angle_ref.value` | `none` | $0$ | $1.5708$ | $0$ | $1.5708$ | $1.4924$ | $1.5311$ |
| `block.encoder.value` | `none` | $0$ | $11.7616$ | $-4.5379$ | $13.2212$ | $3.0069$ | $6.2277$ |
| `block.tracking_error.value` | `none` | $0$ | $-10.1908$ | $-11.6504$ | $6.1087$ | $-1.5146$ | $5.6287$ |
| `block.sampler_zoh.value` | `none` | $0$ | $-10.1908$ | $-11.6501$ | $6.1067$ | $-1.4480$ | $5.5769$ |
| `block.compute_delay.value` | `none` | $0$ | $-10.6423$ | $-11.6501$ | $6.1067$ | $-1.4353$ | $5.5653$ |
| `block.digital_pid.value` | `none` | $0$ | $-4.0$ | $-4.0$ | $4.0$ | $-0.5580$ | $3.7259$ |
| `block.slew_limiter.value` | `none` | $0$ | $-4.0$ | $-4.0$ | $4.0$ | $-0.3006$ | $3.1853$ |

---

## 7. Experiments to Try

1. **Cure the Slew-Rate Instability:** Raise `slew_limiter` limits from `[-15, 15]` to `[-100, 100]` N·m/s and increase the sampling rate (`sampler_zoh` `sample_time` from `0.05 s` down to `0.01 s`, i.e., $100\text{ Hz}$). Re-run and watch the wild multi-revolution limit cycle collapse into clean, stable convergence to $\phi = 1.5708\text{ rad}$ ($90^\circ$)!
2. **Stabilize at Low Sampling Rate via Gain Detuning:** Keep the slow `sample_time = 0.05 s` and `slew_limiter = [-15, 15]`, but reduce closed-loop bandwidth below the sampling/slew ceiling—try `kp = 0.8`, `ki = 0.0`, `kd = 0.45` on `digital_pid`. Verify that lowering crossover frequency restores ample phase margin even with slow digital hardware.
3. **Measure Exact Phase Margin by Adding Transport Delay:** Once stabilized (Experiment 1), replace `compute_delay` (`unit_delay`, $5\text{ ms}$) with a `time_delay` block and sweep `delay_time` from `0.01 s` upward in `0.01 s` steps to find the exact transport-delay stability boundary of the digital servo.
