# Active Suspension Control

| Property | Value |
|---|---|
| **Example File** | `msim-gui/assets/examples/controls/active_suspension_control.msim` |
| **Category** | Control Systems (`controls`) |
| **Mode & Up-Axis** | Spatial (3D), **Z-up** |
| **Analysis Type** | Dynamic (2-DOF active quarter-car suspension) |
| **Verified Topology** | 3 bodies (`ground`, `body`, `wheel`), 2 prismatic joints, 2 linear spring-dampers, 1 gravity force, 5 signal blocks, 18 coordinates, 16 constraints, **2 DOF** |
| **Duration & Step Size** | $t_{\text{end}} = 3.5\text{ s}$, $\Delta t = 0.01\text{ s}$ (350 steps, 351 samples) |
| **Gravity** | Active via `gravity` Force entity: $\mathbf{g} = [0,\; 0,\; -9.8]\text{ m/s}^2$ (Z-up) |
| **Units & Display** | MKS (`m`, `s`, `N`; angles displayed in `degrees`) |
| **Key Features** | 3D Z-up automotive quarter-car, Karnopp skyhook damping, `spring_actuator_force` actuator target, child visual meshes |

---

## 1. Physical Overview & Engineering Objectives

**Active Suspension Control** models a classic 2-DOF automotive **quarter-car suspension** in 3D Z-up coordinates—a $250\text{ kg}$ sprung chassis (`body`) supported above a $35\text{ kg}$ unsprung wheel assembly (`wheel`) by a passive coil-over strut (`suspension`) and elastic tire (`tire`)—augmented with a closed-loop **skyhook damper**.

The vehicle body starts $50\text{ mm}$ ($0.05\text{ m}$) above its static equilibrium ride height ($z_b(0) = 0.6794\text{ m}$ vs. $z_{b,\text{eq}} = 0.6294\text{ m}$) and is released under gravity. A passive damper only opposes *relative* velocity between chassis and wheel, which forces a fundamental ride-vs.-handling compromise. A **skyhook controller** feeds back the chassis's *absolute* vertical velocity $\dot{z}_b$ to command an active hydraulic/electromagnetic force inside the suspension strut, effectively attaching a virtual damper between the car body and an inertial "sky" reference!

This example teaches:

1. **Spring-Damper Force Actuation (`spring_actuator_force`):** Driving the built-in parallel actuator channel of a `SpringDamper` element so action–reaction forces apply automatically with equal magnitude and opposite direction to `body` and `wheel`.
2. **Skyhook Feedback Sign Convention:** Why a negative gain (`gain = -1800 N·s/m`) applied to `body.velocity.z` produces a positive (extending/upward) strut force when the chassis drops ($\dot{z}_b < 0$), raising the effective sprung-mass damping ratio from $\zeta_{\text{passive}} = 0.25$ to $\zeta_{\text{eff}} \approx 0.70$.
3. **Multi-Body Z-Up Conventions & Child Visual Meshes:** Working in an automotive Z-up frame ($\mathbf{g} = [0, 0, -9.8]\text{ m/s}^2$) with hierarchical visual meshes (`wheel_tire` and `wheel_rim` parented to `wheel`).

For linear spring-damper physics and actuator targets, see [Forces, Springs & Contact](../../forces-and-contact.md), [Node Diagram & Signal Blocks](../../diagram-and-blocks.md), and [Dynamics & Forces](../../../technical/msim-core/05-dynamics-and-forces.md).

---

## 2. Mechanical Plant Anatomy

### Rigid Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Orientation Quat $[e_0, e_1, e_2, e_3]$ | Initial Velocity ($\mathbf{v}$, $\boldsymbol{\omega}$) | Gravity Enabled | Visual Mesh(es) |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | $1.0$ | $[1.0,\; 1.0,\; 1.0]$ | $[0,\; 0,\; 0]$ | $[1,\; 0,\; 0,\; 0]$ | $\mathbf{0},\; \mathbf{0}$ | Yes | `meshes/quarter_car/ground.glb` |
| `body` | No | $250.0$ | $[25.0,\; 25.0,\; 25.0]$ | $[0,\; 0,\; 0.6794]$ | $[1,\; 0,\; 0,\; 0]$ | $\mathbf{0},\; \mathbf{0}$ | Yes | `meshes/quarter_car/body.glb` |
| `wheel` | No | $35.0$ | $[1.0,\; 1.6,\; 1.0]$ | $[0,\; 0,\; 0.2825]$ | $[1,\; 0,\; 0,\; 0]$ | $\mathbf{0},\; \mathbf{0}$ | Yes | Child meshes: `wheel_tire.glb`, `wheel_rim.glb` |

> **Child Visual Mesh Entities:** `wheel_tire` (`meshes/quarter_car/wheel_tire.glb`) and `wheel_rim` (`meshes/quarter_car/wheel_rim.glb`) are parented to `wheel` at local offset `[0, 0, 0]`, identity rotation, scale `[1, 1, 1]`.

### Kinematic Joints

| Name | Type | Body $i$ | Body $j$ | $\mathbf{p}_i$ | $\mathbf{q}_i$ (axis) | $\mathbf{p}_j$ | $\mathbf{q}_j$ (axis) | Constraints Removed |
|---|---|---|---|---|---|---|---|---|
| `jnt1` | `prismatic` (spatial) | `ground` | `body` | $[0, 0, 0]$ | $[0, 0, -1]$ | $[0, 0, 0]$ | $[0, 0, -1]$ | $5$ (vertical $Z$ travel only) |
| `jnt2` | `prismatic` (spatial) | `body` | `wheel` | $[0, 0, 0]$ | $[0, 0, -1]$ | $[0, 0, 0]$ | $[0, 0, -1]$ | $5$ (vertical $Z$ travel only) |

### Linear Spring-Dampers & Force Elements

| Name | Type | Body $i$ $\leftrightarrow$ Body $j$ | $\mathbf{p}_i,\; \mathbf{p}_j$ | Stiffness $k$ (N/m) | Damping $c$ ($\text{N}\cdot\text{s/m}$) | Free Length $l_0$ (m) | Base Actuator Force (N) |
|---|---|---|---|---|---|---|---|
| `suspension` | `SpringDamper` | `wheel` $\leftrightarrow$ `body` | $[0, 0, 0],\; [0, 0, 0]$ | $16\,000$ | $1\,000$ | $0.50$ | $0$ *(driven live by `skyhook_actuator`)* |
| `tire` | `SpringDamper` | `ground` $\leftrightarrow$ `wheel` | $[0, 0, 0],\; [0, 0, 0]$ | $160\,000$ | $0$ | $0.30$ | $0$ |

- **`gravity`**: type = `gravity`, enabled = `true`, acceleration = $[0,\; 0,\; -9.8]\text{ m/s}^2$ (`settings.gravity = [0, 0, 0]`).

### Static Equilibrium & Initial Perturbation Check

- **Tire equilibrium:** Total vehicle corner weight is $(m_b + m_w)g = (250 + 35)(9.8) = 2793\text{ N}$, giving tire equilibrium height $z_{w,\text{eq}} = l_{0,t} - \frac{2793}{160\,000} = 0.28254\text{ m}$ (matching initial $z_w(0) = 0.2825\text{ m}$ and initial tire force $2793\text{ N}$).
- **Suspension equilibrium:** Sprung weight is $m_b g = 250(9.8) = 2450\text{ N}$, giving equilibrium strut length $l_{s,\text{eq}} = 0.50 - \frac{2450}{16\,000} = 0.34688\text{ m}$ and ride height $z_{b,\text{eq}} = 0.28254 + 0.34688 = 0.62942\text{ m}$.
- **Initial release condition:** `body` starts at $z_b(0) = 0.6794\text{ m}$, exactly $+50\text{ mm}$ above static equilibrium (initial suspension force $= 16\,000(0.50 - 0.3969) = 1650\text{ N} < 2450\text{ N}$).

### Degree-of-Freedom Accounting (`sim.validate`)

| Quantity | Count | Details |
|---|---|---|
| Independent spatial coordinates | $18$ | $3\text{ bodies} \times 6\text{ spatial DOF}$ |
| Ground constraints | $6$ | Fixes `ground` |
| Joint constraints | $10$ | $2\text{ spatial prismatic joints} \times 5\text{ constraints each}$ |
| Driver constraints | $0$ | Free dynamic response |
| **Total constraints** | **$16$** | $6 + 10 = 16$ |
| **Net DOF** | **$2$** | Sprung heave $z_b(t)$ and unsprung wheel hop $z_w(t)$ |

---

## 3. Control Architecture & Signal-Block Wiring

### Complete Signal-Block Specification

| Block Name | `BlockKind` | Inputs | Outputs / Targets | Parameters |
|---|---|---|---|---|
| `body_vz` | `source` | *(none)* | Absolute body velocity $\dot{z}_b(t)$ | `source = body`, `quantity = velocity.z` |
| `skyhook_gain` | `gain` | `u1 = body_vz` | Desired skyhook force $-c_{\text{sky}}\dot{z}_b$ | `gain = -1800` ($\text{N}\cdot\text{s/m}$) |
| `actuator_limit` | `saturation` | `u1 = skyhook_gain` | Clamped actuator force $F_{\text{act}}(t)$ | `lower = -1500` N, `upper = 1500` N |
| `skyhook_actuator` | `actuator` | `u1 = actuator_limit` | Writes `suspension.spring_actuator_force` | `target = suspension`, `target_quantity = spring_actuator_force` |
| `ride_scope` | `scope` | `u1 = body_vz`, `u2 = actuator_limit` | Live Scope plot | `span = 3.5 s` |

### Closed-Loop Skyhook Feedback Topology

```mermaid
flowchart LR
    PLANT["Quarter-Car Plant (2 DOF, Z-up)<br/>body (250 kg) + wheel (35 kg)<br/>suspension (k=16k, c=1k) + tire (k=160k)"] ==> VZ["body_vz (source)<br/>body.velocity.z"]
    VZ -->|z_dot_b| GAIN["skyhook_gain (gain)<br/>K = -1800 N*s/m"]
    GAIN -->|F_cmd| SAT["actuator_limit (saturation)<br/>[-1500, +1500] N"]
    SAT -->|F_act| ACT["skyhook_actuator<br/>target: suspension.spring_actuator_force"]
    ACT ==> PLANT

    VZ -.->|u1| SCOPE["ride_scope (scope)<br/>span = 3.5 s"]
    SAT -.->|u2| SCOPE
```

---

## 4. Governing Equations & Control Law

### Coupled 2-DOF Quarter-Car Equations of Motion

Let $z_b(t)$ and $z_w(t)$ denote the world vertical ($+Z$) positions of `body` and `wheel`, with suspension length $l_s = z_b - z_w$ and tire length $l_t = z_w$. In `msim-core`, a positive `spring_actuator_force` $F_{\text{act}}$ pushes the two attachment points apart (upward $+Z$ on `body`, downward $-Z$ on `wheel`), giving the total strut force pushing `body` upward:

$$
F_{\text{susp}} = k_s\left(l_{0,s} - (z_b - z_w)\right) - c_s\left(\dot{z}_b - \dot{z}_w\right) + F_{\text{act}}(t)
$$

and the tire normal force pushing `wheel` upward:

$$
F_{\text{tire}} = k_t\left(l_{0,t} - z_w\right)
$$

The coupled vertical equations of motion are therefore:

$$
m_b\,\ddot{z}_b = F_{\text{susp}} - m_b g
$$

$$
m_w\,\ddot{z}_w = F_{\text{tire}} - F_{\text{susp}} - m_w g
$$

### Saturated Skyhook Control Law

The active force commanded by `skyhook_actuator` is:

$$
F_{\text{act}}(t) = \operatorname{clamp}\!\left(-c_{\text{sky}}\,\dot{z}_b(t),\; -1500,\; +1500\right), \qquad c_{\text{sky}} = 1800\text{ N}\cdot\text{s/m}
$$

When unsaturated ($|c_{\text{sky}}\dot{z}_b| \le 1500\text{ N}$, which holds throughout this $50\text{ mm}$ release since $|F_{\text{act}}|_{\max} = 334.3\text{ N}$), substituting $F_{\text{act}} = -c_{\text{sky}}\dot{z}_b$ into the sprung-mass equation gives:

$$
m_b\,\ddot{z}_b + (c_s + c_{\text{sky}})\,\dot{z}_b + k_s\,z_b = c_s\,\dot{z}_w + k_s(z_w + l_{0,s}) - m_b g
$$

Comparing passive versus active sprung-mass modal parameters (holding wheel approximately fixed):

- **Sprung bounce natural frequency:** $f_b = \frac{1}{2\pi}\sqrt{\frac{k_s}{m_b}} = \frac{1}{2\pi}\sqrt{\frac{16\,000}{250}} = \frac{8}{2\pi} \approx 1.27\text{ Hz}$
- **Unsprung wheel-hop frequency:** $f_w = \frac{1}{2\pi}\sqrt{\frac{k_t + k_s}{m_w}} = \frac{1}{2\pi}\sqrt{\frac{176\,000}{35}} \approx 11.29\text{ Hz}$
- **Passive body damping ratio:** $\zeta_{\text{passive}} = \frac{c_s}{2\sqrt{k_s m_b}} = \frac{1000}{4000} = 0.25$ (bouncy, noticeable ringing)
- **Active skyhook body damping ratio:** $\zeta_{\text{active}} = \frac{c_s + c_{\text{sky}}}{2\sqrt{k_s m_b}} = \frac{2800}{4000} = 0.70$ (near-optimal critically damped ride!)

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Example:** Choose **File > Examples > Controls > Active Suspension Control** (`controls/active_suspension_control.msim`).
2. **Inspect the 3D Z-Up Assembly:** Orbit the viewport to inspect the quarter-car chassis, coil-over suspension, and wheel assembly (`wheel_tire` + `wheel_rim`). Confirm `gravity = [0, 0, -9.8]` in the Model tree.
3. **Inspect the Skyhook Loop:** Switch to the **Diagram** tab to trace `body_vz` $\to$ `skyhook_gain` (`-1800`) $\to$ `actuator_limit` (`[-1500, 1500]`) $\to$ `skyhook_actuator` (`suspension.spring_actuator_force`), plus `ride_scope`.
4. **Open `ride_scope`:** Double-click `ride_scope` to display live body vertical velocity (`body_vz`) and active skyhook force (`actuator_limit`).
5. **Validate & Run:** Click **Validate** (confirm **2 DOF**, 18 coordinates, 16 constraints) and press **Play** (`Space`). Watch the chassis drop smoothly $50\text{ mm}$ onto its equilibrium ride height with virtually zero bounce.
6. **Inspect Suspension & Tire Telemetry:** Plot:
   - `body.position.z` (smooth decay from $0.6794\text{ m}$ to $0.6294\text{ m}$, tiny $2.8\text{ mm}$ undershoot to $0.6266\text{ m}$),
   - `wheel.position.z` (high-frequency wheel-hop transient bounded tightly within $[0.2814, 0.2884]\text{ m}$),
   - `suspension.spring_damper.force` (rises from $1650\text{ N}$, peaks at $2622.1\text{ N}$, settles to $2450\text{ N}$) and `block.actuator_limit.value` (peaks at $+334.3\text{ N}$ while arresting the drop, then settles cleanly to $0\text{ N}$).

---

## 6. Verified Simulation Results

Verified via headless execution (`msim-editor --headless`) with `dt = 0.01 s`, `end_time = 3.5 s`, Baumgarte `alpha = 1`, `beta = 1`:

- **Run Status:** `finished`, `350 / 350` steps (`351` samples, `0` invalid samples, `192` signals recorded).
- **Final-Step Max Constraint Residual:** position $= 0$, velocity $= 0$.
- **Ride & Actuator Performance:**
  - **Chassis Heave Settling:** Drops from $0.6794\text{ m}$ to exact static equilibrium $0.6294\text{ m}$ with only $2.8\text{ mm}$ undershoot ($\min = 0.6266\text{ m}$, i.e., $5.6\%$ of the $50\text{ mm}$ drop) and final velocity $-3.14 \times 10^{-9}\text{ m/s}$.
  - **Skyhook Effort:** Peak downward chassis speed is $-0.1857\text{ m/s}$, generating a peak upward skyhook force of $-1800 \times (-0.1857) = +334.3066\text{ N}$ (well inside the $\pm 1500\text{ N}$ saturation limit) and RMS actuator force $82.59\text{ N}$.
  - **Tire Contact Force:** Remains strictly positive throughout ($1863.2\text{ N}$ to $2983.2\text{ N}$, settling at exact static load $2793.0\text{ N}$)—confirming uninterrupted road contact.
- **Energy Summary:**
  - Kinetic Energy: $0 \to 1.2314 \times 10^{-15}\text{ J}$ (completely settled)
  - Potential Energy: $1761.4884 \to 1638.9884\text{ J}$ ($\Delta V = -122.500\text{ J}$)
  - Elastic Energy: $109.4558 \to 211.9558\text{ J}$ ($\Delta U = +102.500\text{ J}$)
  - Total Mechanical Energy Drop: $1870.9442 \to 1850.9442\text{ J}$ ($\Delta E = -20.000\text{ J}$ exact: $\frac{1}{2}k_s(0.05)^2 = \frac{1}{2}(16\,000)(0.0025) = 20.0\text{ J}$!)
  - Passive Damper Dissipation: $7.9382\text{ J}$
  - Active Skyhook Energy Extraction (`balance_drift`): $12.0618\text{ J}$ ($7.9382 + 12.0618 = 20.0000\text{ J}$ exact!)

| Signal | Unit | Start | End ($t = 3.5\text{ s}$) | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `body.position.z` | `length` (m) | $0.6794$ | $0.6294$ | $0.6266$ | $0.6794$ | $0.6320$ | $0.6321$ |
| `body.velocity.z` | `velocity` (m/s) | $0$ | $-3.1387 \times 10^{-9}$ | $-0.1857$ | $0.0105$ | $-0.0142$ | $0.0459$ |
| `wheel.position.z` | `length` (m) | $0.2825$ | $0.2825$ | $0.2814$ | $0.2884$ | $0.2825$ | $0.2825$ |
| `wheel.velocity.z` | `velocity` (m/s) | $0$ | $4.5326 \times 10^{-11}$ | $-0.1658$ | $0.2207$ | $-5.4634 \times 10^{-5}$ | $0.0233$ |
| `suspension.spring_damper.length` | `length` (m) | $0.3969$ | $0.3469$ | $0.3443$ | $0.3969$ | $0.3494$ | $0.3496$ |
| `suspension.spring_damper.force` | `force` (N) | $1650.0$ | $2450.0$ | $1650.0$ | $2622.1272$ | $2448.7981$ | $2450.5075$ |
| `tire.spring_damper.length` | `length` (m) | $0.2825$ | $0.2825$ | $0.2814$ | $0.2884$ | $0.2825$ | $0.2825$ |
| `tire.spring_damper.force` | `force` (N) | $2793.0$ | $2793.0$ | $1863.1889$ | $2983.1758$ | $2793.0005$ | $2794.9272$ |
| `block.body_vz.value` | `none` | $0$ | $-3.1387 \times 10^{-9}$ | $-0.1857$ | $0.0105$ | $-0.0142$ | $0.0459$ |
| `block.actuator_limit.value` | `none` | $0$ | $5.6496 \times 10^{-6}$ | $-18.9464$ | $334.3066$ | $25.6274$ | $82.5929$ |

> **Energy Conservation Check:** Notice that out of the exact $20.000\text{ J}$ of excess initial suspension energy, the passive damper absorbs $7.938\text{ J}$ ($39.7\%$) while the active skyhook actuator absorbs the remaining $12.062\text{ J}$ ($60.3\%$).

---

## 7. Experiments to Try

1. **Passive vs. Active A/B Comparison:** Set `skyhook_gain` `gain = 0` (turning off active control) and re-run. Compare `body.position.z` and `body.velocity.z` against the active baseline: passive undershoot jumps dramatically (roughly $45\%$ overshoot at $\zeta = 0.25$) and the body rings for several cycles instead of settling cleanly in one swing.
2. **Test the Sign Convention (Positive Feedback Hazard):** Temporarily flip `skyhook_gain` from `-1800` to `+1800`. Because positive gain injects energy in phase with body velocity, the suspension becomes actively unstable and immediately slams into the $\pm 1500\text{ N}$ actuator limit!
3. **Add a Larger Drop to Trigger Actuator Saturation:** Raise `body` initial `position.z` from `0.6794` to `0.95` m (a $32\text{ cm}$ drop) and re-run. Watch `block.actuator_limit.value` hit the $+1500\text{ N}$ saturation ceiling while arresting the landing, and inspect whether `tire.spring_damper.force` approaches zero (wheel lift-off).
