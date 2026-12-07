# Gravity Force

Accelerate a dropped sphere and a launched projectile under an explicit `gravity` force element onto a beveled impact anvil, combining uniform gravitational acceleration with multi-body penalty collision contact in planar dynamics.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/forces/gravity_force.msim` |
| **Category** | Forces & Contact (`forces`) |
| **Tags** | `force`, `gravity`, `contact`, `planar` |
| **Mode / Analysis** | Planar (2D, $Y$-up) / Dynamic |
| **Verified Bodies / Constraints / DOF** | 3 bodies (9 coords) / 3 constraint eqs (ground fixed) / **6 DOF** |
| **Duration & Step Size ($\Delta t$)** | $t \in [0,\; 2.0]\text{ s}$, $\Delta t = 0.002\text{ s}$ (1,000 steps) |
| **Gravity** | `settings.gravity = [0, 0, 0]`; active `Force` entity `gravity`: $[0,\; -9.81,\; 0]\text{ m/s}^2$ |
| **Collision World** | Active (3 penalty colliders: 1 static box, 2 dynamic spheres) |
| **Force Element Highlighted** | `Force` (`type: gravity`) + `Collider` (`response: penalty`) |
| **Solver & Units** | RK4 with Baumgarte stabilization ($\alpha = 10$, $\beta = 10$), MKS (`m`, `s`, `N`, `deg` display) |

---

## 1. Physical Overview & Force Element Purpose

This example isolates the dedicated **`Force` (`type: gravity`)** entity in `msim-gui` and demonstrates how explicit gravity fields interact with free-falling and ballistic rigid bodies colliding with a rigid target.

By default, `msim-gui` applies `SimSettings.gravity` to every non-ground body whose `Body.gravity` flag is `true`. Here, `settings.gravity` is intentionally set to `[0, 0, 0]` and replaced by an enabled **`gravity` Force entity** with acceleration $\mathbf{g} = [0,\; -9.81,\; 0]^T\text{ m/s}^2$. Whenever one or more enabled `gravity` Force entities exist in a scene, `resolveSceneGravity` sums them and **supersedes `SimSettings.gravity`**. Modeling gravity as a first-class scene entity allows you to toggle gravity on or off, bind its acceleration vector to user parameters, or jump straight to it from the Viewport's bottom-right **Gravity HUD**.

Two identical $1\text{ kg}$ spheres test two distinct trajectories under the same uniform gravitational field:
- **`drop_ball`** is released from rest directly above the left side of the anvil (`[-0.18, 0.72, 0]`).
- **`projectile_ball`** is launched upward and rightward (`v = [0.45, 2.5, 0] m/s`) from a lower-left release point (`[-0.3, 0.22, 0]`), following a parabolic arc that intersects the falling sphere and the anvil top surface, triggering multi-body rebounds before both spheres bounce off the anvil edges and accelerate downward.

For complete conceptual and engine-level details, see [Forces, Springs, Dampers & Penalty Contact](../../forces-and-contact.md) and [Lecture 5: Multibody Dynamics, Quasi-Velocities & Force Elements](../../../technical/msim-core/05-dynamics-and-forces.md).

---

## 2. Model Anatomy (Bodies, Joints, Colliders & Force Elements)

The scene contains **4 entities** total: 3 bodies (`ground`, `drop_ball`, `projectile_ball`) each carrying a penalty `Collider`, and 1 global `Force` entity (`gravity`). There are **0 joints**, **0 spring-dampers**, **0 drivers**, and **0 signal blocks**.

```mermaid
flowchart TD
    G["Force: gravity\n[0, -9.81, 0] m/s²"] -->|"Weight m·g"| DB["Body: drop_ball\nm = 1 kg, Izz = 0.004 kg·m²\nSphere Collider r = 0.1 m"]
    G -->|"Weight m·g"| PB["Body: projectile_ball\nm = 1 kg, Izz = 0.004 kg·m²\nSphere Collider r = 0.1 m"]
    DB <-->|"Penalty Contact\nk_eff = 4000 N/m, c_eff = 6 N·s/m"| PB
    DB <-->|"Penalty Contact\nk_eff = 4000 N/m, c_eff = 6 N·s/m"| GR["Body: ground (Fixed)\nBox Collider half-extents [0.44, 0.0675, 0.44] m"]
    PB <-->|"Penalty Contact\nk_eff = 4000 N/m, c_eff = 6 N·s/m"| GR
```

### Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Orientation | Initial Velocity $\mathbf{v}$ (m/s) / $\boldsymbol{\omega}$ (rad/s) | Gravity | Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | 1 | $[1,\; 1,\; 1]$ | $[0,\; 0,\; 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | `true` | `meshes/impact_anvil.glb` |
| `drop_ball` | No | 1 | $[1,\; 1,\; 0.004]$ | $[-0.18,\; 0.72,\; 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | `true` | `meshes/impact_sphere.glb` |
| `projectile_ball` | No | 1 | $[1,\; 1,\; 0.004]$ | $[-0.3,\; 0.22,\; 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{v} = [0.45,\; 2.5,\; 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | `true` | `meshes/impact_sphere.glb` |

> **DOF Accounting:** 3 planar bodies contribute $3 \times 3 = 9$ generalized coordinates $(x_i, y_i, \phi_i)$. Ground contributes 3 fixed-body constraint equations and there are 0 joints or drivers, leaving $9 - 3 = \mathbf{6\text{ DOF}}$ (3 free planar degrees of freedom per sphere). Note that for a solid uniform sphere of mass $m = 1\text{ kg}$ and radius $r = 0.1\text{ m}$, $I_{zz} = \frac{2}{5} m r^2 = 0.004\text{ kg}\cdot\text{m}^2$.

### Force Elements

| Name | Type | Enabled | Parameters |
|---|---|---|---|
| `gravity` | `gravity` | `true` | `acceleration = [0, -9.81, 0]` $\text{m/s}^2$ |

### Colliders & Contact Parameters

| Entity | Shape | Size (m) | Offset (m) | Rotation $[w,x,y,z]$ | Response | Stiffness $k$ (N/m) | Damping $c$ (N·s/m) | Layer / Mask | Collide Connected | Enabled |
|---|---|---|---|---|---|---|---|---|---|---|
| `ground` | `box` | $[0.44,\; 0.0675,\; 0.44]$ *(half-extents)* | $[0,\; -0.0675,\; 0]$ | $[1, 0, 0, 0]$ | `penalty` | $8000$ | $12$ | `0` / `65535` | `false` | `true` |
| `drop_ball` | `sphere` | $[0.1,\; 0.1,\; 0.1]$ *($r = 0.1\text{ m}$)* | $[0,\; 0,\; 0]$ | $[1, 0, 0, 0]$ | `penalty` | $8000$ | $12$ | `0` / `65535` | `false` | `true` |
| `projectile_ball` | `sphere` | $[0.1,\; 0.1,\; 0.1]$ *($r = 0.1\text{ m}$)* | $[0,\; 0,\; 0]$ | $[1, 0, 0, 0]$ | `penalty` | $8000$ | $12$ | `0` / `65535` | `false` | `true` |

Note that the ground box's half-height is $0.0675\text{ m}$ and its local offset is $[0, -0.0675, 0]\text{ m}$, placing the top collision face of the anvil cleanly at $y = 0\text{ m}$ across $x \in [-0.44,\; +0.44]\text{ m}$. `msim-gui`'s penalty contact model has **no separate restitution coefficient or tangential contact friction**—rebound elasticity emerges directly from $k$, $c$, mass, and $\Delta t$, and contact forces are purely normal.

---

## 3. Governing Force Law & Sign Conventions

### Uniform Gravity Force

Inside `msim-core`, gravity is not stored as a global solver field; instead, `msim-gui`'s simulation bridge (`resolveSceneGravity` $\to$ `SimModel` (`FillInfo` / `ApplyTotalForce`)) computes the base constant load for every non-ground body $i$ with `Body.gravity = true`:

$$
\mathbf{F}_{\text{grav}, i} = m_i \mathbf{g} = m_i \begin{bmatrix} g_x \\ g_y \end{bmatrix} = (1\text{ kg}) \begin{bmatrix} 0 \\ -9.81 \end{bmatrix} = \begin{bmatrix} 0 \\ -9.81 \end{bmatrix}\text{ N}
$$

Because weight acts through the center of mass (the body-frame origin), it generates zero centroidal torque ($\tau_{\text{grav}, i} = 0$). In free flight (between impacts), Newton's second law integrates directly to ballistic motion:

$$
\ddot{x}_i = 0, \qquad \ddot{y}_i = -g = -9.81\text{ m/s}^2, \qquad \ddot{\phi}_i = 0
$$

Without contact, `projectile_ball` ($y_0 = 0.22\text{ m}$, $v_{y0} = 2.5\text{ m/s}$) would reach an apex of $y_{\text{apex}} = y_0 + \frac{v_{y0}^2}{2g} = 0.22 + \frac{6.25}{19.62} \approx 0.539\text{ m}$ at $t = v_{y0}/g \approx 0.255\text{ s}$; however, it intercepts `drop_ball` in mid-air before reaching that unobstructed apex, capping its peak height at $y_{\max} = 0.467\text{ m}$.

### Series Penalty Contact Law (with RK4 Lookahead)

Whenever any pair $(A, B)$ of penalty colliders overlaps with penetration depth $d > 0$ and closing normal velocity $v = \left(\mathbf{v}_A(P) - \mathbf{v}_B(P)\right)\cdot \hat{\mathbf{n}}$ (positive when approaching), `contactresponse.cpp` combines their stiffness and damping **in series**:

$$
k_{\text{eff}} = \frac{k_A k_B}{k_A + k_B} = \frac{8000 \times 8000}{8000 + 8000} = 4000\text{ N/m}, \qquad
c_{\text{eff}} = \frac{c_A c_B}{c_A + c_B} = \frac{12 \times 12}{12 + 12} = 6\text{ N}\cdot\text{s/m}
$$

At each contact point $P$, the unilateral normal force with zero-order-hold RK4 lookahead ($0.85\,h\,v$) is:

$$
F_n = \max\!\left(0,\; k_{\text{eff}}\,(d + 0.85\,h\,v) + c_{\text{eff}}\,v\right)
$$

where $h = \Delta t = 0.002\text{ s}$. Force $+\mathbf{F} = F_n \hat{\mathbf{n}}$ acts on body $B$ (creating centroidal torque $(\mathbf{r}_P - \mathbf{r}_B) \times \mathbf{F}$) and $-\mathbf{F}$ acts on body $A$. Because sphere normals pass through the sphere center ($\mathbf{r}_P - \mathbf{r}_{\text{sphere}} \parallel \hat{\mathbf{n}}$), the induced spin torque is effectively zero (numerical angular velocity stays at $\sim 10^{-6}\text{ rad/s}$).

### Stability Bounds Check

`checkPenaltyResponse` verifies the per-collider stability ratios against the step size $h = 0.002\text{ s}$ and mass $m = 1\text{ kg}$:

$$
\sqrt{\frac{k}{m}}\,h = \sqrt{\frac{8000}{1}}\,(0.002) = 0.1789 \le 0.2, \qquad
\frac{c\,h}{m} = \frac{12 \times 0.002}{1} = 0.024 \le 0.1
$$

Both bounds pass cleanly with zero validation warnings.

---

## 4. GUI Inspection & Simulation Walkthrough

1. **Open the Example:** Choose **File > Open** and load `assets/examples/forces/gravity_force.msim`.
2. **Inspect the Gravity HUD & Entity:**
   - Look at the bottom-right **Gravity HUD** inside the 3D Viewport—it displays the active gravity acceleration `[0, -9.81, 0]` sourced from the `gravity` Force entity rather than `SimSettings.gravity`. Click the HUD indicator to select `gravity` in the **Model** tree and inspect its `acceleration` field in the **Properties** panel.
   - Select `drop_ball` and `projectile_ball` to verify their initial vertical positions (`0.72 m` vs. `0.22 m`), initial velocity (`[0.45, 2.5, 0]` on `projectile_ball`), and identical sphere collider settings (`r = 0.1 m`, `k = 8000`, `c = 12`).
3. **Check Collision Overlays:** In the Viewport floating toolbar's **Overlays** menu, verify that **Colliders** and **Contacts** are enabled (both are on by default) so you can see the box anvil wireframe, both sphere wireframes, and contact normal arrows flash at each impact.
4. **Run and Scrub the Motion:**
   - Press **F5** (Play) to run all 1,000 steps ($2.0\text{ s}$).
   - Use the **Timeline** scrubber and **Step (F10)** around the early collision phase to watch `projectile_ball` strike `drop_ball` mid-air, transferring horizontal momentum to `drop_ball` (driving it rightward off the anvil) while deflecting `projectile_ball` leftward off the anvil.
5. **Plot Trajectories & Check Contact Events:**
   - Open **Plot 1** and add `drop_ball.position.y`, `projectile_ball.position.y`, `drop_ball.velocity.x`, and `projectile_ball.velocity.x` to see the sharp momentum-exchange step during the ball–ball collision and the downward parabolic arcs afterward.
   - Create an X–Y phase/trajectory plot of `projectile_ball.position.x` vs. `projectile_ball.position.y` and `drop_ball.position.x` vs. `drop_ball.position.y`.
   - In the **Console** panel (or via headless tools), run `physics.events` to list all 8 recorded contact `BEGIN`/`END` events with timestamps, penetration depths, and approach speeds.

---

## 5. Verified Simulation Results

Verified via headless `msim-editor` (`sim.validate`, `sim.run`, `analysis.energy`, `analysis.signal`):

- **Validation:** `valid = true`, `0` errors, `0` warnings; `initial_constraint_error = 0`, `initial_velocity_error = 0`.
- **Execution:** `state = finished`, `1000 / 1000` steps, `final_time = 2.0 s`, `1001` samples, `0` invalid samples, `65` recorded signals.
- **Collision World:** Active, `3` colliders, **`8` contact events** recorded (4 contact `BEGIN` + `END` interaction cycles across ball–ball and ball–anvil impacts).
- **Final-Step Constraint Residuals:** Position max residual = `0`, velocity max residual = `0`.

### System Energy Audit (`analysis.energy`)

| Energy Quantity | Start ($t = 0\text{ s}$) | End ($t = 2.0\text{ s}$) | Physical Interpretation |
|---|---:|---:|---|
| Kinetic Energy (KE) | $3.2262\text{ J}$ | $124.2693\text{ J}$ | Starts from `projectile_ball`'s $\frac{1}{2}(1)(0.45^2 + 2.5^2) = 3.22625\text{ J}$; grows sharply as both spheres fall past $y = -5.8\text{ m}$. |
| Potential Energy (PE) | $9.2214\text{ J}$ | $-116.5571\text{ J}$ | Initial $m g (y_1 + y_2) = 1 \times 9.81 \times (0.72 + 0.22) = 9.2214\text{ J}$. |
| Elastic Energy | $0\text{ J}$ | $0\text{ J}$ | No `SpringDamper` elements in scene. |
| Total Mechanical Energy | $12.4477\text{ J}$ | $7.7123\text{ J}$ | Drops by $4.7354\text{ J}$ across the damped penalty collisions. |
| Dissipated / External Work | $0\text{ J}$ / $0\text{ J}$ | $0\text{ J}$ / $0\text{ J}$ | `analysis.energy` tracks native `SpringDamper` dissipation and driver work, not penalty-contact damper loss; the resulting `balance_drift = 7.958833 J` reflects penalty contact energy dissipation across impacts. |

### Verified Key Signal Ranges (`analysis.signal`)

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---:|---:|---:|---:|---:|---:|
| `drop_ball.position.x` | `length` (m) | $-0.18$ | $1.2641$ | $-0.18$ | $1.2641$ | $0.4917$ | $0.6615$ |
| `drop_ball.position.y` | `length` (m) | $0.72$ | $-5.812$ | $-5.812$ | $0.72$ | $-0.7262$ | $1.8974$ |
| `drop_ball.position.phi` | `angle` (rad) | $0$ | $-9.6306\times 10^{-6}$ | $-9.6306\times 10^{-6}$ | $0$ | $-3.4809\times 10^{-6}$ | $4.7259\times 10^{-6}$ |
| `drop_ball.velocity.x` | `velocity` (m/s) | $0$ | $0.7763$ | $0$ | $0.7763$ | $0.7217$ | $0.7477$ |
| `drop_ball.velocity.y` | `velocity` (m/s) | $0$ | $-11.0937$ | $-11.0937$ | $2.6834$ | $-3.2683$ | $4.931$ |
| `drop_ball.velocity.phi` | `angular_velocity` (rad/s) | $0$ | $-6.6728\times 10^{-6}$ | $-7.1647\times 10^{-6}$ | $5.5795\times 10^{-8}$ | $-4.8138\times 10^{-6}$ | $5.6464\times 10^{-6}$ |
| `projectile_ball.position.x` | `length` (m) | $-0.3$ | $-2.934$ | $-2.934$ | $-0.2394$ | $-1.1073$ | $1.403$ |
| `projectile_ball.position.y` | `length` (m) | $0.22$ | $-6.0695$ | $-6.0695$ | $0.467$ | $-0.9885$ | $2.0311$ |
| `projectile_ball.position.phi` | `angle` (rad) | $0$ | $2.7965\times 10^{-6}$ | $-1.6018\times 10^{-8}$ | $2.7965\times 10^{-6}$ | $1.0988\times 10^{-6}$ | $1.4246\times 10^{-6}$ |
| `projectile_ball.velocity.x` | `velocity` (m/s) | $0.45$ | $-2.1924$ | $-2.1924$ | $0.45$ | $-1.3165$ | $1.6536$ |
| `projectile_ball.velocity.y` | `velocity` (m/s) | $2.5$ | $-10.9571$ | $-10.9571$ | $2.5$ | $-3.1458$ | $4.8531$ |
| `projectile_ball.velocity.phi` | `angular_velocity` (rad/s) | $0$ | $1.8058\times 10^{-6}$ | $-3.9655\times 10^{-7}$ | $2.1989\times 10^{-6}$ | $1.3978\times 10^{-6}$ | $1.5578\times 10^{-6}$ |

Notice how `drop_ball` gains a positive upward rebound velocity ($v_{y,\max} = 2.6834\text{ m/s}$) and rightward speed ($v_{x,\text{end}} = 0.7763\text{ m/s}$) from the collisions, while `projectile_ball`'s horizontal velocity reverses from $+0.45\text{ m/s}$ to $-2.1924\text{ m/s}$ before both clear the anvil ($|x| > 0.44\text{ m}$) and accelerate downward under $-9.81\text{ m/s}^2$.

---

## 6. Experiments to Try

1. **Lunar vs. Martian Gravity Sweep:** Select the `gravity` Force entity and change `acceleration` from `[0, -9.81, 0]` to `[0, -1.62, 0]` (Moon) or `[0, -3.72, 0]` (Mars). Re-run and compare `projectile_ball.position.y` peak height and whether the two spheres still collide in mid-air before `projectile_ball` clears the anvil.
2. **Per-Body Gravity Toggle (Microgravity Target):** Select `drop_ball` and set `Body.gravity = false` while leaving `projectile_ball.gravity = true`. Notice that `drop_ball` floats stationary at `[-0.18, 0.72, 0]` until struck (or missed) by `projectile_ball`, illustrating how `Body.gravity` opts individual bodies into or out of the global `gravity` Force entity.
3. **Zero-Gravity Elastic Collision Check:** Disable the `gravity` Force entity (`enabled = false`) and adjust `projectile_ball`'s initial velocity toward `drop_ball` (e.g., `[0.24, 1.0, 0]`). Observe pure linear momentum conservation between the two equal-mass spheres in zero-g, and test changing `Collider.damping` from `12` to `0` to measure how close the collision approaches elastic rebound.
