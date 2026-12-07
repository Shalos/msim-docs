# Applied Force

Drive a 1-DOF thruster sled along a spring-centered linear rail using a time-varying sinusoidal **`applied_force`** element evaluated from a symbolic expression.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/forces/applied_force.msim` |
| **Category** | Forces & Contact (`forces`) |
| **Tags** | `force`, `applied-force`, `expression`, `planar` |
| **Mode / Analysis** | Planar (2D, $Y$-up) / Dynamic |
| **Verified Bodies / Constraints / DOF** | 2 bodies (6 coords) / 5 constraint eqs (3 ground + 2 prismatic) / **1 DOF** |
| **Duration & Step Size ($\Delta t$)** | $t \in [0,\; 4.0]\text{ s}$, $\Delta t = 0.01\text{ s}$ (400 steps) |
| **Gravity** | `settings.gravity = [0, 0, 0]`; active `Force` entity `gravity`: $[0,\; -9.81,\; 0]\text{ m/s}^2$ |
| **Collision World** | Inactive (0 colliders) |
| **Force Element Highlighted** | `Force` (`type: applied_force`, `frame: world`, `expression: "sin(2*pi*0.5*t)"`) |
| **Solver & Units** | RK4 with Baumgarte stabilization ($\alpha = 10$, $\beta = 10$), MKS (`m`, `s`, `N`, `deg` display) |

---

## 1. Physical Overview & Force Element Purpose

This example demonstrates the **`Force` (`type: applied_force`)** component driving a classic forced, damped, 1-DOF mechanical oscillator. A $2\text{ kg}$ thruster sled (`thruster_sled`) slides horizontally along a fixed prismatic guide rail (`rail_guide`), restrained by a linear `SpringDamper` (`centering_spring`) anchored to the left end of the rail. A world-frame sinusoidal external force `thruster_force` pushes the sled back and forth at $f = 0.5\text{ Hz}$ ($\omega = \pi\text{ rad/s}$).

Crucially, notice the forcing frequency relative to the sled's natural frequency:

$$
\omega_n = \sqrt{\frac{k}{m}} = \sqrt{\frac{20\text{ N/m}}{2\text{ kg}}} = \sqrt{10} \approx 3.1623\text{ rad/s} \quad (f_n \approx 0.5033\text{ Hz})
$$

Because the excitation frequency $f = 0.5\text{ Hz}$ ($\omega = 3.1416\text{ rad/s}$) sits right on **resonance** ($\omega / \omega_n \approx 0.9935$) with light viscous damping ($\zeta = \frac{c}{2\sqrt{km}} = \frac{1.5}{2\sqrt{40}} \approx 0.1186$), the sled builds up large-amplitude oscillations—even passing briefly past the spring anchor at $x = -0.9\text{ m}$ to $x_{\min} = -3.055\text{ m}$, showcasing nonlinear geometric line-of-action reversal of a 2D point-to-point `SpringDamper`!

For full reference documentation, see [Forces, Springs, Dampers & Penalty Contact](../../forces-and-contact.md) and [Lecture 5: Multibody Dynamics, Quasi-Velocities & Force Elements](../../../technical/msim-core/05-dynamics-and-forces.md).

---

## 2. Model Anatomy (Bodies, Joints, Colliders & Force Elements)

The scene has **6 entities** total: 2 bodies, 1 prismatic joint, 1 native linear `SpringDamper`, and 2 `Force` elements (`thruster_force` and `gravity`). There are 0 colliders, 0 drivers, and 0 signal blocks.

```mermaid
flowchart LR
    GR["Body: ground (Fixed)\nLinear Rail 2 m"] ---|"Joint: rail_guide\nPrismatic along +X\n(2 constraint eqs)"| SL["Body: thruster_sled\nm = 2 kg, Izz = 0.06 kg·m²"]
    GR ---|"SpringDamper: centering_spring\nk = 20 N/m, c = 1.5 N·s/m, l0 = 0.9 m"| SL
    TF["Force: thruster_force\napplied_force (world)\nF0 = [14, 0, 0] N × sin(2*pi*0.5*t)"] -->|"Action on CG (pi = [0,0,0])"| SL
    GV["Force: gravity\n[0, -9.81, 0] m/s²"] -->|"Weight (reacted by rail)"| SL
```

### Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Orientation | Initial Velocity $\mathbf{v}$ / $\boldsymbol{\omega}$ | Gravity | Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | 1 | $[1,\; 1,\; 1]$ | $[0,\; 0,\; 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | `true` | `meshes/linear_rail_2m.glb` |
| `thruster_sled` | No | 2 | $[1,\; 1,\; 0.06]$ | $[0,\; 0,\; 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | `true` | `meshes/thruster_sled.glb` |

> **DOF Accounting:** 2 planar bodies give $2 \times 3 = 6$ coordinates. Ground fixed constraints remove 3 DOF and the planar prismatic joint `rail_guide` removes 2 DOF (restricting $y$ translation and $\phi$ rotation), leaving $6 - 5 = \mathbf{1\text{ DOF}}$ (translation along $X$).

### Joints

| Name | Type | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{q}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | $\mathbf{q}_j$ (local $j$) | Length |
|---|---|---|---|---|---|---|---|---|
| `rail_guide` | `prismatic` | `ground` | `thruster_sled` | $[-1,\; 0,\; 0]$ | $[0,\; 0,\; 0]$ | $[0,\; 0,\; 0]$ | $[1,\; 0,\; 0]$ | $0$ |

### Linear Spring-Dampers

| Name | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | $k$ (N/m) | $c$ (N·s/m) | $l_0$ (m) | $F_{\text{act}}$ (N) | Enabled |
|---|---|---|---|---|---|---|---|---|---|
| `centering_spring` | `ground` | `thruster_sled` | $[-0.9,\; 0,\; 0]$ | $[0,\; 0,\; 0]$ | $20$ | $1.5$ | $0.9$ | $0$ | `true` |

At $t = 0$, the distance between `ground`'s anchor $[-0.9, 0, 0]$ and `thruster_sled`'s origin $[0, 0, 0]$ is $l(0) = 0.9\text{ m} = l_0$, so the spring starts completely unloaded ($F_s(0) = 0\text{ N}$).

### Force Elements

| Name | Type | Enabled | Target Body | Application Point $\mathbf{p}_i$ | Frame | Base Vector | Scalar Expression $f(t)$ |
|---|---|---|---|---|---|---|---|
| `thruster_force` | `applied_force` | `true` | `thruster_sled` | $[0,\; 0,\; 0]$ | `world` | $\mathbf{F}_0 = [14,\; 0,\; 0]\text{ N}$ | `sin(2*pi*0.5*t)` |
| `gravity` | `gravity` | `true` | Global | — | World | $\mathbf{g} = [0,\; -9.81,\; 0]\text{ m/s}^2$ | — |

---

## 3. Governing Force Law & Sign Conventions

### Applied Force (`forcerun.cpp`)

At each step boundary $t$, `ForceSystem::EvaluateForceElement` evaluates the compiled symbolic scalar expression $f(t)$ and scales the base force vector $\mathbf{F}_0$:

$$
\mathbf{F}_w(t) = f(t) \cdot
\begin{cases}
\mathbf{F}_0 & \text{if }\texttt{frame = world} \\
\mathbf{R}(\mathbf{q}_i)\,\mathbf{F}_0 & \text{if }\texttt{frame = local}
\end{cases}
$$

For `thruster_force` (`frame = world`, $\mathbf{F}_0 = [14, 0, 0]^T\text{ N}$, $f(t) = \sin(\pi t)$):

$$
\mathbf{F}_w(t) = \begin{bmatrix} 14\sin(\pi t) \\ 0 \end{bmatrix}\text{ N}
$$

The moment induced on `body_i` about its CG is $\mathbf{T}_i = (\mathbf{R}(\mathbf{q}_i)\,\mathbf{p}_i) \times \mathbf{F}_w$. Because $\mathbf{p}_i = [0, 0, 0]^T$, `thruster_force` produces zero torque on the sled. If an optional reaction body `body_j` were specified, `ForceSystem` would automatically apply the equal-and-opposite wrench $(-\mathbf{F}_w,\; -(\mathbf{R}(\mathbf{q}_j)\mathbf{p}_j) \times \mathbf{F}_w)$ to `body_j`.

### Coupled Linear Spring-Damper (`msim-core` `springdamper2d.h`)

The native `centering_spring` element is evaluated at all four RK4 sub-stages along $\mathbf{d} = \mathbf{r}_{P_j} - \mathbf{r}_{P_i} = [x + 0.9,\; y]^T$ with $l = \|\mathbf{d}\|$, $\hat{\mathbf{u}} = \mathbf{d}/l$, and $\dot{l} = \hat{\mathbf{u}}\cdot \dot{\mathbf{d}}$:

$$
F_s = k\,(l_0 - l) - c\,\dot{l} + F_{\text{act}} = 20\,(0.9 - l) - 1.5\,\dot{l}, \qquad \mathbf{F}_{\text{spring}} = F_s\,\hat{\mathbf{u}}
$$

Using `msim-core`'s **compression-positive** convention, $\mathbf{F}_{\text{spring}}$ pushes `thruster_sled` away from the anchor when $l < 0.9\text{ m}$ ($F_s > 0$) and pulls it toward the anchor when $l > 0.9\text{ m}$ ($F_s < 0$). Combining both horizontal forces yields the 1-DOF equation of motion along $x$ (while $x > -0.9\text{ m}$ so $\hat{\mathbf{u}} = [+1, 0]^T$):

$$
m\ddot{x} + c\dot{x} + k x = 14\sin(\pi t) \quad \Longleftrightarrow \quad 2\ddot{x} + 1.5\dot{x} + 20 x = 14\sin(\pi t)
$$

When resonant oscillation drives the sled past the left spring anchor ($x < -0.9\text{ m}$), the unit vector $\hat{\mathbf{u}}$ flips to $[-1, 0]^T$ because a point-to-point spring pulls radially toward $[-0.9, 0]$ from *either* side. That geometric flip produces the asymmetric excursion $x \in [-3.055,\; 0.9685]\text{ m}$ seen in the verified results below!

---

## 4. GUI Inspection & Simulation Walkthrough

1. **Open & Validate:** Load `assets/examples/forces/applied_force.msim` via **File > Open**. Confirm the Status Bar reads **1 DOF** with zero warnings.
2. **Inspect the Expression Force:** Select `thruster_force` in the **Model** tree. In the **Properties** panel, verify `type = applied_force`, `body_i = thruster_sled`, `frame = world`, `force = [14, 0, 0]`, and `expression = sin(2*pi*0.5*t)`.
3. **Run the Simulation:** Press **F5** (Play) to integrate 400 steps over $4.0\text{ s}$ (two full excitation cycles at $0.5\text{ Hz}$). Watch the sled accelerate on the first positive half-cycle and then swing strongly past the anchor on the negative half-cycle due to near-resonant pumping.
4. **Plot Displacement, Velocity, and Spring Force:**
   - Open **Plot 1** and plot `thruster_sled.position.x` and `thruster_sled.velocity.x`.
   - Add `centering_spring.spring_damper.length` and `centering_spring.spring_damper.force` to observe the sharp sign/slope transition whenever $x$ crosses the anchor at $x = -0.9\text{ m}$ ($l \to 0.0155\text{ m}$).
   - Plot the recorded force element channel `thruster_force.force.fx` to confirm the exact $\pm 14\text{ N}$ sine wave at $0.5\text{ Hz}$.
5. **Inspect Energy Breakdown:** Open **Console** or check `system.energy.*` channels in **Plot 1** (`system.energy.kinetic`, `system.energy.elastic`, `system.energy.dissipated`) to track how external thrust energy pumps mechanical energy and dissipates $57.54\text{ J}$ through `centering_spring`'s viscous damper.

---

## 5. Verified Simulation Results

Verified via headless `msim-editor`:

- **Validation:** `valid = true`, `0` errors, `0` warnings; `initial_constraint_error = 0`, `initial_velocity_error = 0`.
- **Execution:** `state = finished`, `400 / 400` steps, `final_time = 4.0 s`, `401` samples, `0` invalid samples, `74` recorded signals, `collision_world = false`.
- **Final-Step Constraint Residuals:** Position max residual = `0`, velocity max residual = `0`.

### System Energy Audit (`analysis.energy`)

| Energy Quantity | Start ($t = 0\text{ s}$) | End ($t = 4.0\text{ s}$) | Physical Interpretation |
|---|---:|---:|---|
| Kinetic Energy (KE) | $0\text{ J}$ | $10.1793\text{ J}$ | Matches $\frac{1}{2}(2)(-3.1905)^2 = 10.179\text{ J}$ at $t = 4\text{ s}$. |
| Potential Energy (PE) | $0\text{ J}$ | $0.011\text{ J}$ | Tiny $\sim 0.6\text{ mm}$ Baumgarte-stabilized vertical compliance under gravity on the prismatic rail. |
| Elastic Energy | $0\text{ J}$ | $4.9382\text{ J}$ | Matches $\frac{1}{2}(20)(0.1973 - 0.9)^2 = 4.938\text{ J}$ stored in `centering_spring`. |
| Total Mechanical Energy | $0\text{ J}$ | $15.1284\text{ J}$ | Active energy in the oscillator at $t = 4\text{ s}$. |
| Dissipated Energy (`SpringDamper`) | $0\text{ J}$ | $57.5449\text{ J}$ | Integrated viscous work $\int_0^4 c\dot{l}^2\,dt$ in `centering_spring`. |
| External Work / Balance Drift | $0\text{ J}$ | $-1.185\times 10^{-18}\text{ J}$ / $72.6733\text{ J}$ | `analysis.energy` tallies driver work in `External Work`, not `ForceComponent` work; notice $\text{Mechanical} + \text{Dissipated} = 15.1284 + 57.5449 = 72.6733\text{ J}$, matching `balance_drift` identically—proving that `thruster_force` injected $72.6733\text{ J}$ of net mechanical work! |

### Verified Key Signal Ranges (`analysis.signal`)

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---:|---:|---:|---:|---:|---:|
| `thruster_sled.position.x` | `length` (m) | $0$ | $-0.7027$ | $-3.055$ | $0.9685$ | $-0.4506$ | $1.3563$ |
| `thruster_sled.position.y` | `length` (m) | $0$ | $0.0006$ | $-0.0008$ | $0.0024$ | $0.0004$ | $0.0011$ |
| `thruster_sled.position.phi` | `angle` (rad) | $0$ | $0$ | $0$ | $0$ | $0$ | $0$ |
| `thruster_sled.velocity.x` | `velocity` (m/s) | $0$ | $-3.1905$ | $-4.8465$ | $5.0532$ | $-0.1792$ | $3.0951$ |
| `thruster_sled.velocity.y` | `velocity` (m/s) | $0$ | $0.0025$ | $-0.004$ | $0.0039$ | $0.0001$ | $0.0025$ |
| `thruster_sled.velocity.phi` | `angular_velocity` (rad/s) | $0$ | $0$ | $0$ | $0$ | $0$ | $0$ |
| `centering_spring.spring_damper.length` | `length` (m) | $0.9$ | $0.1973$ | $0.0155$ | $2.155$ | $1.232$ | $1.3559$ |
| `centering_spring.spring_damper.force` | `force` (N) | $0$ | $18.8401$ | $-26.0868$ | $24.0271$ | $-6.3772$ | $14.0537$ |

---

## 6. Experiments to Try

1. **Detune Away from Resonance:** Edit `thruster_force.expression` from `sin(2*pi*0.5*t)` to `sin(2*pi*1.5*t)` (3× above $f_n \approx 0.503\text{ Hz}$). Re-run and observe the dramatic drop in oscillation amplitude—the sled now stays strictly inside $x > -0.9\text{ m}$ and behaves as a textbook linear harmonic oscillator.
2. **Step / Smooth Ramp Response:** Replace `thruster_force.expression` with a unit step `step(t - 0.2)` (note that `step(x)` takes a single argument and switches from `0` to `1` at $x = 0$) or a smooth ramp `0.5 * (1 + tanh((t - 0.35) / 0.05))`. Verify that the sled settles to the static equilibrium displacement $x_{\text{eq}} = F_0 / k = 14 / 20 = +0.70\text{ m}$ ($l = 1.60\text{ m}$).
3. **Critical Damping Test:** Increase `centering_spring.damping` from `1.5` to the critical damping value $c_{\text{cr}} = 2\sqrt{k m} = 2\sqrt{40} \approx 12.65\text{ N}\cdot\text{s/m}$ (note: $c\,h/m = 12.65 \times 0.01 / 2 = 0.063 \le 0.1$, well within stability limits). Compare peak sled amplitude and phase lag against the underdamped baseline.
