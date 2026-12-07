# Coulomb & Viscous Friction

Decelerate a high-speed linear carriage smoothly to rest along a fixed guide rail under a smoothly regularized **`friction`** force element combining dry Coulomb sliding friction and linear viscous drag.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/forces/coulomb_viscous_friction.msim` |
| **Category** | Forces & Contact (`forces`) |
| **Tags** | `force`, `friction`, `coulomb`, `planar` |
| **Mode / Analysis** | Planar (2D, $Y$-up) / Dynamic |
| **Verified Bodies / Constraints / DOF** | 2 bodies (6 coords) / 5 constraint eqs (3 ground + 2 prismatic) / **1 DOF** |
| **Duration & Step Size ($\Delta t$)** | $t \in [0,\; 2.5]\text{ s}$, $\Delta t = 0.005\text{ s}$ (500 steps) |
| **Gravity** | `settings.gravity = [0, 0, 0]`; active `Force` entity `gravity`: $[0,\; -9.81,\; 0]\text{ m/s}^2$ |
| **Collision World** | Inactive (0 colliders) |
| **Force Element Highlighted** | `Force` (`type: friction`, `rotational: false`, $F_c = 3.2\text{ N}$, $c_v = 0.8\text{ N}\cdot\text{s/m}$, $v_\varepsilon = 0.04\text{ m/s}$) |
| **Solver & Units** | RK4 with Baumgarte stabilization ($\alpha = 10$, $\beta = 10$), MKS (`m`, `s`, `N`, `deg` display) |

---

## 1. Physical Overview & Force Element Purpose

Dry sliding friction poses a classic challenge for explicit fixed-step ODE integrators: an ideal discontinuous Coulomb law $-F_c\,\operatorname{sgn}(v)$ chatters violently across $v = 0$. This example isolates the **`Force` (`type: friction`)** element in translational sliding mode (`rotational = false`), demonstrating how `msim-gui`'s hyperbolic-tangent regularization $\tanh(v / v_\varepsilon)$ produces smooth, chatter-free deceleration to a complete stop.

A $2\text{ kg}$ linear carriage (`carriage`) starts near the left end of a $2\text{ m}$ horizontal rail (`x = -0.75 m`) with an initial sliding velocity of $+2.5\text{ m/s}$ ($6.25\text{ J}$ of kinetic energy). Constrained to 1-DOF horizontal translation by `rail_guide`, it decelerates rapidly under combined dry Coulomb friction ($F_c = 3.2\text{ N}$) and linear viscous rail damping ($c_v = 0.8\text{ N}\cdot\text{s/m}$), gliding to a clean stop at $x = +0.6494\text{ m}$ (a total stopping distance of $1.3994\text{ m}$) in roughly $1.25\text{ s}$ without reversing direction or oscillating.

For complete conceptual and theoretical details, see [Forces, Springs, Dampers & Penalty Contact](../../forces-and-contact.md) and [Lecture 5: Multibody Dynamics, Quasi-Velocities & Force Elements](../../../technical/msim-core/05-dynamics-and-forces.md).

---

## 2. Model Anatomy (Bodies, Joints, Colliders & Force Elements)

The scene contains **5 entities** total: 2 bodies, 1 prismatic joint, and 2 `Force` elements (`rail_friction` and `gravity`). There are 0 spring-dampers, 0 colliders, 0 drivers, and 0 signal blocks.

```mermaid
flowchart LR
    GR["Body: ground (Fixed)\nLinear Rail 2 m"] ---|"Joint: rail_guide\nPrismatic along +X\n(2 constraint eqs)"| CR["Body: carriage\nm = 2 kg, Izz = 0.05 kg·m²\nStart: x = -0.75 m, vx = +2.5 m/s"]
    GR <-->|"Force: rail_friction\nTranslational friction along +X\nFc = 3.2 N, cv = 0.8 N·s/m, vε = 0.04 m/s"| CR
    GV["Force: gravity\n[0, -9.81, 0] m/s²"] -->|"Weight (reacted by rail)"| CR
```

### Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Orientation | Initial Velocity $\mathbf{v}$ (m/s) / $\boldsymbol{\omega}$ (rad/s) | Gravity | Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | 1 | $[1,\; 1,\; 1]$ | $[0,\; 0,\; 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | `true` | `meshes/linear_rail_2m.glb` |
| `carriage` | No | 2 | $[1,\; 1,\; 0.05]$ | $[-0.75,\; 0,\; 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{v} = [2.5,\; -0.002,\; 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | `true` | `meshes/linear_carriage.glb` |

> **DOF Accounting:** 2 planar bodies yield $2 \times 3 = 6$ coordinates. Ground fixed constraints remove 3 DOF and the planar prismatic joint `rail_guide` removes 2 DOF, leaving $6 - 5 = \mathbf{1\text{ DOF}}$ (horizontal sliding along $X$).

### Joints

| Name | Type | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{q}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | $\mathbf{q}_j$ (local $j$) | Length |
|---|---|---|---|---|---|---|---|---|
| `rail_guide` | `prismatic` | `ground` | `carriage` | $[-1.75,\; 0,\; 0]$ | $[-0.75,\; 0,\; 0]$ | $[0,\; 0,\; 0]$ | $[1,\; 0,\; 0]$ | $0$ |

### Force Elements

| Name | Type | Enabled | Body $i$ / Body $j$ | Mode | Local Axis $\hat{\mathbf{a}}_i$ | Coulomb $F_c$ (N) | Viscous $c_v$ (N·s/m) | Transition Speed $v_\varepsilon$ (m/s) |
|---|---|---|---|---|---|---|---|---|
| `rail_friction` | `friction` | `true` | `ground` / `carriage` | Translational (`rotational = false`) | $[1,\; 0,\; 0]$ | $3.2$ | $0.8$ | $0.04$ |
| `gravity` | `gravity` | `true` | Global | — | — | — | — | Acceleration $[0, -9.81, 0]\text{ m/s}^2$ |

---

## 3. Governing Force Law & Sign Conventions

### Smoothly Regularized Coulomb + Viscous Friction (`forcerun.cpp`)

For a translational friction element (`rotational = false`) acting along unit world axis $\hat{\mathbf{a}}_w = \operatorname{normalize}(\mathbf{R}(\mathbf{q}_i)\hat{\mathbf{a}}_i)$ between `body_i` and `body_j` (where an unset `body_j` defaults to zero velocity):

1. **Relative Sliding Velocity along Axis:**
   $$
   v = (\mathbf{v}_i - \mathbf{v}_j)\cdot \hat{\mathbf{a}}_w
   $$
2. **Scalar Friction Force:**
   $$
   F_f = -\left(F_c\,\tanh\!\left(\frac{v}{v_\varepsilon}\right) + c_v\,v\right), \qquad \mathbf{F}_w = F_f\,\hat{\mathbf{a}}_w
   $$
3. **Action–Reaction Sign Check:** `ForceSystem` applies $+\mathbf{F}_w$ to `body_i` (`ground`) and $-\mathbf{F}_w$ to `body_j` (`carriage`). Let's verify the sign physically: when `carriage` slides in $+X$ ($v_j = +2.5\text{ m/s}$, $v_i = 0$), $v = -2.5\text{ m/s} < 0$, so $F_f > 0$ pulls `ground` rightward while $-\mathbf{F}_w = -F_f\,\hat{\mathbf{x}}$ pushes `carriage` **leftward**, opposing its motion:
   $$
   F_{\text{on carriage}, x} = -\left(3.2\,\tanh\!\left(\frac{\dot{x}}{0.04}\right) + 0.8\,\dot{x}\right)
   $$
   *(For rotational friction with `rotational = true`, the identical law replaces $(\mathbf{v}_i - \mathbf{v}_j)$ with $(\boldsymbol{\omega}_i - \boldsymbol{\omega}_j)$ and applies pure action–reaction torques $\pm\tau_f\,\hat{\mathbf{a}}_w$.)*

### Analytical Stopping Time & Distance Benchmark

For an ideal sharp Coulomb + viscous deceleration ($m\dot{v} = -F_c - c_v v$ for $v > 0$) with $m = 2\text{ kg}$, $v_0 = 2.5\text{ m/s}$, $F_c = 3.2\text{ N}$, and $c_v = 0.8\text{ N}\cdot\text{s/m}$, separating variables yields exact closed-form expressions:

$$
t_{\text{stop}} = \frac{m}{c_v}\ln\!\left(1 + \frac{c_v v_0}{F_c}\right) = \frac{2}{0.8}\ln\!\left(1 + \frac{2.0}{3.2}\right) = 2.5\ln(1.625) = 1.2138\text{ s}
$$

$$
\Delta x_{\text{stop}} = \frac{m}{c_v}\left[v_0 - \frac{F_c}{c_v}\ln\!\left(1 + \frac{c_v v_0}{F_c}\right)\right] = 2.5\,(2.5 - 1.9420) = 1.3949\text{ m}
$$

Starting from $x_0 = -0.75\text{ m}$, the ideal sharp-Coulomb stopping coordinate is $x_{\text{stop}} = +0.6449\text{ m}$. Because $\tanh(v / 0.04)$ smoothly tapers the dry friction force as $v$ enters the $\pm 0.04\text{ m/s}$ regularization band, the carriage glides an extra $4.5\text{ mm}$ to rest cleanly at **`x = +0.6494 m`** with $v_x = 0.0002\text{ m/s}$ and zero velocity overshoot!

Checking stability in `ForceSystem::Prepare` at $h = 0.005\text{ s}$: $c_v h / m = 0.8(0.005)/2 = 0.002 \le 0.1$ (note also that the effective linear slope of $\tanh$ near $v = 0$ is $F_c / v_\varepsilon = 3.2 / 0.04 = 80\text{ N}\cdot\text{s/m}$, giving an effective zero-velocity decay rate $(80 + 0.8)(0.005)/2 = 0.202$, which remains completely smooth and non-oscillatory for RK4).

---

## 4. GUI Inspection & Simulation Walkthrough

1. **Open & Validate:** Load `assets/examples/forces/coulomb_viscous_friction.msim`. Confirm **1 DOF** and zero warnings in the Status Bar.
2. **Inspect Carriage Velocity & Friction Parameters:**
   - Select `carriage` to inspect its starting position `[-0.75, 0, 0]` and initial velocity `[2.5, -0.002, 0]`.
   - Select `rail_friction` to view `rotational = false`, `axis_i = [1, 0, 0]`, `coulomb_force = 3.2`, `viscous_damping = 0.8`, and `transition_speed = 0.04`.
3. **Run the Simulation:** Press **F5** (Play) to run 500 steps ($2.5\text{ s}$). Watch the carriage slide smoothly across the $2\text{ m}$ rail from left to right and come to a gentle halt just past $x = +0.649\text{ m}$ roughly halfway through the recording.
4. **Inspect the Two-Regime Deceleration Curve:**
   - Open **Plot 1** and graph `carriage.velocity.x` and `carriage.position.x`. Notice the subtly concave decay (steeper initial deceleration of $-(3.2 + 0.8 \times 2.5)/2 = -2.60\text{ m/s}^2$ transitioning to a nearly constant Coulomb deceleration slope of $-3.2/2 = -1.60\text{ m/s}^2$ before rounding exponentially into $v_x \to 0$).
   - Plot `rail_friction.force.fx` (recorded on `body_i = ground`, so $+5.2\text{ N}$ initially, dropping linearly with speed to $+3.2\text{ N}$ and then smoothly to $0\text{ N}$ through the $\tanh$ transition zone).

---

## 5. Verified Simulation Results

Verified via headless `msim-editor`:

- **Validation:** `valid = true`, `0` errors, `0` warnings; `initial_constraint_error = 0`, `initial_velocity_error = 0`.
- **Execution:** `state = finished`, `500 / 500` steps, `final_time = 2.5 s`, `501` samples, `0` invalid samples, `69` recorded signals, `collision_world = false`.
- **Final-Step Constraint Residuals:** Position max residual = `1.0408e-17`, velocity max residual = `4.7482e-17` (exact floating-point precision).

### System Energy Audit (`analysis.energy`)

| Energy Quantity | Start ($t = 0\text{ s}$) | End ($t = 2.5\text{ s}$) | Physical Interpretation |
|---|---:|---:|---|
| Kinetic Energy (KE) | $6.25\text{ J}$ | $3.7391\times 10^{-8}\text{ J}$ | Starts at $\frac{1}{2}(2)(2.5^2) = 6.25\text{ J}$; $99.999999\%$ dissipated by friction. |
| Potential Energy (PE) | $0\text{ J}$ | $-0.0219\text{ J}$ | Small $1.1\text{ mm}$ vertical settling ($2 \times 9.81 \times (-0.0011) \approx -0.022\text{ J}$) from the tiny initial $v_y = -0.002\text{ m/s}$ before Baumgarte stabilization locks $y$. |
| Elastic / Dissipated / Ext. Work | $0\text{ J}$ | $0\text{ J}$ / $0\text{ J}$ / $5.07\times 10^{-16}\text{ J}$ | `ForceComponent` friction heat dissipation is not summed in the `SpringDamper` dissipation channel; `balance_drift = 6.271868 J` equals the exact total mechanical energy converted to heat ($\text{KE}_0 - \text{PE}_{\text{end}} = 6.25 + 0.0219 = 6.2719\text{ J}$). |

### Verified Key Signal Ranges (`analysis.signal`)

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---:|---:|---:|---:|---:|---:|
| `carriage.position.x` | `length` (m) | $-0.75$ | $0.6494$ | $-0.75$ | $0.6494$ | $0.4305$ | $0.565$ |
| `carriage.position.y` | `length` (m) | $0$ | $-0.0011$ | $-0.0011$ | $0$ | $-0.0009$ | $0.001$ |
| `carriage.position.phi` | `angle` (rad) | $0$ | $0$ | $0$ | $0$ | $0$ | $0$ |
| `carriage.velocity.x` | `velocity` (m/s) | $2.5$ | $0.0002$ | $0.0002$ | $2.5$ | $0.5611$ | $0.9485$ |
| `carriage.velocity.y` | `velocity` (m/s) | $-0.002$ | $-1.5398\times 10^{-7}$ | $-0.002$ | $-1.5398\times 10^{-7}$ | $-0.0004$ | $0.0008$ |
| `carriage.velocity.phi` | `angular_velocity` (rad/s) | $0$ | $0$ | $0$ | $0$ | $0$ | $0$ |

---

## 6. Experiments to Try

1. **Pure Coulomb vs. Pure Viscous Deceleration:** First set `viscous_damping = 0` (`coulomb_force = 3.2`)—velocity decays as a **straight line** with constant slope $-1.6\text{ m/s}^2$, stopping at $t = 2.5/1.6 = 1.56\text{ s}$ and $\Delta x = 2.5^2/(2\times 1.6) = 1.953\text{ m}$. Next set `coulomb_force = 0` (`viscous_damping = 0.8`)—velocity decays **exponentially** as $2.5\,e^{-0.4 t}$ and never fully reaches zero in finite time!
2. **Effect of Regularization Band $v_\varepsilon$:** Tighten `transition_speed` from `0.04` to `0.005` m/s (lowering `step_size` to `0.001 s` to resolve the steeper slope near zero). Observe how the final position tightens right onto the exact analytical sharp-Coulomb value $x = +0.6449\text{ m}$. Conversely, try `transition_speed = 0.5` m/s to see overly soft creep.
3. **Breakaway Stick–Slip Test:** Add an `applied_force` on `carriage` with `force = [5, 0, 0]` and `expression = sin(2*pi*0.5*t)`, and set `carriage`'s initial velocity to `[0, 0, 0]`. Because peak applied force ($5\text{ N}$) exceeds $F_c = 3.2\text{ N}$, watch the carriage remain nearly stuck until $|5\sin(\pi t)| > 3.2\text{ N}$ and then break away into periodic stick–slip cycles!
