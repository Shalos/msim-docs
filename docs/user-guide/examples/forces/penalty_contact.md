# Penalty Contact

Drop a 3D spinning rigid sphere onto a fixed impact anvil to isolate **`Collider` (`response: penalty`)** normal impact dynamics, series stiffness/damping combination, RK4 lookahead stabilization, and frictionless spin conservation.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/forces/penalty_contact.msim` |
| **Category** | Forces & Contact (`forces`) |
| **Tags** | `contact`, `collider`, `penalty`, `spatial` |
| **Mode / Analysis** | Spatial (3D, $Y$-up) / Dynamic |
| **Verified Bodies / Constraints / DOF** | 2 bodies (12 quasi-coords) / 6 constraint eqs (ground fixed) / **6 DOF** |
| **Duration & Step Size ($\Delta t$)** | $t \in [0,\; 2.0]\text{ s}$, $\Delta t = 0.002\text{ s}$ (1,000 steps) |
| **Gravity** | `settings.gravity = [0, 0, 0]`; active `Force` entity `gravity`: $[0,\; -9.81,\; 0]\text{ m/s}^2$ |
| **Collision World** | Active (2 penalty colliders: 1 static box anvil, 1 dynamic sphere) |
| **Force Element Highlighted** | `Collider` (`response: penalty`, $k = 8000\text{ N/m}$, $c = 10\text{ N}\cdot\text{s/m}$ on both shapes) |
| **Solver & Units** | RK4 with Baumgarte stabilization ($\alpha = 1$, $\beta = 1$), MKS (`m`, `s`, `N`, `deg` display) |

---

## 1. Physical Overview & Force Element Purpose

This example isolates `msim-gui`'s Jolt-backed **penalty contact** pipeline (`mse::PhysicsWorld` + `contactresponse.cpp`) in full 3D spatial dynamics. A $1\text{ kg}$ uniform sphere (`impact_sphere`, radius $r = 0.1\text{ m}$, $I = [0.004, 0.004, 0.004]\text{ kg}\cdot\text{m}^2$) is released from $y_0 = 0.65\text{ m}$ directly above a rigid horizontal anvil (`ground`, top face at $y = 0\text{ m}$) with zero linear velocity and an initial 3D spin of $\boldsymbol{\omega}_0 = [0,\; 2.0,\; 1.5]^T\text{ rad/s}$.

As the sphere falls $0.55\text{ m}$ and bounces four times over $2.0\text{ s}$, this clean benchmark reveals three foundational properties of `msim-gui`'s penalty contact model:
1. **Series Stiffness & Damping Combination:** Both colliders specify $k = 8000\text{ N/m}$ and $c = 10\text{ N}\cdot\text{s/m}$, which combine in series to $k_{\text{eff}} = 4000\text{ N/m}$ and $c_{\text{eff}} = 5\text{ N}\cdot\text{s/m}$.
2. **Emergent Rebound (No Explicit Restitution Parameter):** Bounce height decays naturally from impact damping and the $0.85\,h\,v$ RK4 lookahead term (yielding an effective first-bounce restitution $e_{\text{eff}} \approx 0.831$).
3. **Purely Normal Contact (No Tangential Contact Friction):** Because penalty contact exerts normal force only and the sphere's normal passes through its CG, the initial angular velocity $\boldsymbol{\omega} = [0,\; 2.0,\; 1.5]^T\text{ rad/s}$ remains **strictly invariant** across every impact!

For complete conceptual and architectural details, see [Forces, Springs, Dampers & Penalty Contact](../../forces-and-contact.md#2-colliders-penalty-contact), [Lecture 5: Multibody Dynamics, Quasi-Velocities & Force Elements](../../../technical/msim-core/05-dynamics-and-forces.md), and [Physics (Jolt), Simulation Bridge, Force System & Signal Blocks](../../../technical/msim-gui/simulation-physics-signals.md#24-penalty-contact-response-rk4-lookahead-contactresponseh).

---

## 2. Model Anatomy (Bodies, Joints, Colliders & Force Elements)

The scene contains **3 entities** total: 2 spatial bodies (`ground` and `impact_sphere`), each with an enabled penalty `Collider`, plus 1 `Force` entity (`gravity`). There are 0 joints, 0 spring-dampers, 0 drivers, and 0 signal blocks.

```mermaid
flowchart TD
    GV["Force: gravity\n[0, -9.81, 0] m/s²"] -->|"Weight m·g = -9.81 N"| SP["Body: impact_sphere\nm = 1 kg, I = [0.004, 0.004, 0.004] kg·m²\ny0 = 0.65 m, ω0 = [0, 2, 1.5] rad/s\nSphere Collider r = 0.1 m (k=8000, c=10)"]
    SP <-->|"Penalty Contact (Normal Only)\nk_eff = 4000 N/m, c_eff = 5 N·s/m\nFn = max(0, k_eff(d + 0.85 h v) + c_eff v)"| GR["Body: ground (Fixed)\nBox Collider half-extents [0.44, 0.0675, 0.44] m\nOffset [0, -0.0675, 0] m (top face at y = 0)\nk = 8000 N/m, c = 10 N·s/m"]
```

### Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Quat $[w,x,y,z]$ | Initial Velocity $\mathbf{v}$ (m/s) / $\boldsymbol{\omega}$ (rad/s) | Gravity | Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | 1 | $[1,\; 1,\; 1]$ | $[0,\; 0,\; 0]$ | $[1, 0, 0, 0]$ ($0^\circ$, identity) | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0, 0, 0]$ | `true` | `meshes/impact_anvil.glb` |
| `impact_sphere` | No | 1 | $[0.004,\; 0.004,\; 0.004]$ | $[0,\; 0.65,\; 0]$ | $[1, 0, 0, 0]$ ($0^\circ$, identity) | $\mathbf{v} = [0, 0, 0]$, $\boldsymbol{\omega} = [0,\; 2,\; 1.5]$ | `true` | `meshes/impact_sphere.glb` |

> **DOF Accounting:** 2 spatial bodies yield $2 \times 6 = 12$ quasi-velocity degrees of freedom. Ground fixed constraints remove 6 DOF and there are 0 joints or drivers, leaving $12 - 6 = \mathbf{6\text{ DOF}}$ (free 3D motion of `impact_sphere`).

### Force Elements

| Name | Type | Enabled | Parameters |
|---|---|---|---|
| `gravity` | `gravity` | `true` | `acceleration = [0, -9.81, 0]` $\text{m/s}^2$ |

### Colliders & Contact Parameters

| Entity | Shape | Size (m) | Offset (m) | Rotation $[w,x,y,z]$ | Response | Stiffness $k$ (N/m) | Damping $c$ (N·s/m) | Layer / Mask | Collide Connected | Enabled |
|---|---|---|---|---|---|---|---|---|---|---|
| `ground` | `box` | $[0.44,\; 0.0675,\; 0.44]$ *(half-extents)* | $[0,\; -0.0675,\; 0]$ | $[1, 0, 0, 0]$ | `penalty` | $8000$ | $10$ | `0` / `65535` | `false` | `true` |
| `impact_sphere` | `sphere` | $[0.1,\; 0.1,\; 0.1]$ *($r = 0.1\text{ m}$)* | $[0,\; 0,\; 0]$ | $[1, 0, 0, 0]$ | `penalty` | $8000$ | $10$ | `0` / `65535` | `false` | `true` |

Note that `Collider` does **not** expose restitution or tangential friction coefficients—normal elasticity is governed solely by $(k, c, m, \Delta t)$, and contact tangents are frictionless.

---

## 3. Governing Force Law & Sign Conventions

### Series Penalty Contact Law with RK4 Lookahead (`contactresponse.cpp`)

When Jolt's narrow-phase GJK/EPA solver reports penetration depth $d > 0$ at contact point $P$ with unit normal $\hat{\mathbf{n}}$ (pointing from collider $A$ to collider $B$) and closing normal speed $v = (\mathbf{v}_A(P) - \mathbf{v}_B(P))\cdot \hat{\mathbf{n}}$ (positive when approaching):

1. **Series Stiffness & Damping Combination:**
   $$
   k_{\text{eff}} = \frac{k_a k_b}{k_a + k_b} = \frac{8000 \times 8000}{8000 + 8000} = 4000\text{ N/m}, \qquad
   c_{\text{eff}} = \frac{c_a c_b}{c_a + c_b} = \frac{10 \times 10}{10 + 10} = 5\text{ N}\cdot\text{s/m}
   $$
   *(Important: setting $k = 0$ on either body sets $k_{\text{eff}} = 0$! Always assign positive stiffness to both colliding shapes, including `ground`.)*

2. **Unilateral Normal Force with Zero-Order-Hold Lookahead:**
   $$
   F_n = \max\!\left(0,\; k_{\text{eff}}\,(d + 0.85\,h\,v) + c_{\text{eff}}\,v\right)
   $$
   where $h = \Delta t = 0.002\text{ s}$. The $0.85\,h\,v$ prediction compensates for the zero-order hold of external wrenches across the 4-stage RK4 step—preventing artificial rebound energy gain without requiring implicit integration. The $\max(0, \dots)$ clamp enforces unilaterality (the anvil pushes the sphere upward during impact and never pulls it downward during separation).

3. **Wrench Distribution:** $+\mathbf{F} = F_n \hat{\mathbf{n}}$ and moment $(\mathbf{r}_P - \mathbf{r}_B) \times \mathbf{F}$ act on body $B$; $-\mathbf{F}$ and $-(\mathbf{r}_P - \mathbf{r}_A) \times \mathbf{F}$ act on body $A$. Because `impact_sphere`'s contact point lies directly beneath its center ($\mathbf{r}_P - \mathbf{r}_{\text{sphere}} \parallel \hat{\mathbf{n}}$), $(\mathbf{r}_P - \mathbf{r}_{\text{sphere}})\times \mathbf{F} = \mathbf{0}$, preserving $\boldsymbol{\omega}$ identically.

### Analytical Impact & Stability Verification

- **Free-fall touch-down speed** (center drops from $y_0 = 0.65\text{ m}$ to $y = r = 0.10\text{ m}$, $\Delta y = 0.55\text{ m}$):
  $$
  v_{\text{touch}} = -\sqrt{2 g \Delta y} = -\sqrt{2(9.81)(0.55)} = -3.285\text{ m/s}
  $$
  (verified peak downward speed `velocity.y` min = `-3.2962 m/s`, slightly faster as gravity accelerates the sphere briefly during initial penetration before $F_n$ exceeds $m g$).
- **Peak penetration depth & minimum center height:** From $\frac{1}{2} k_{\text{eff}} d_{\max}^2 \approx \frac{1}{2} m v^2$ (slightly reduced by damping and lookahead), $d_{\max} \approx 0.050\text{ m}$, matching the verified minimum sphere center height $y_{\min} = 0.0502\text{ m}$ ($d_{\max} = r - y_{\min} = 0.0498\text{ m}$) and contact duration $\Delta t_{\text{contact}} \approx \pi\sqrt{m / k_{\text{eff}}} = \pi / \sqrt{4000} \approx 0.050\text{ s}$ ($\sim 25$ steps per bounce).
- **Effective first-bounce restitution:** $e_{\text{eff}} \approx |v_{\text{rebound}} / v_{\text{impact}}| = 2.7396 / 3.2962 \approx 0.831$.
- **Stability bounds (`checkPenaltyResponse`):**
  $$
  \sqrt{\frac{k}{m}}\,h = \sqrt{\frac{8000}{1}}\,(0.002) = 0.1789 \le 0.2, \qquad
  \frac{c\,h}{m} = \frac{10 \times 0.002}{1} = 0.020 \le 0.1
  $$
  Both bounds pass cleanly with zero validation warnings.

---

## 4. GUI Inspection & Simulation Walkthrough

1. **Open & Validate:** Load `assets/examples/forces/penalty_contact.msim`. Confirm **6 DOF** (Spatial / Dynamic) and zero warnings in the Status Bar.
2. **Check Collider & Contact Overlays:** Open the Viewport floating toolbar's **Overlays** menu and confirm that **Colliders** and **Contacts** are enabled (both are on by default). You will immediately see the anvil box wireframe flush with $y = 0$ and the sphere wireframe around `impact_sphere`.
3. **Run & Inspect Live Impacts:**
   - Press **F5** (Play) to run 1,000 steps ($2.0\text{ s}$). Watch the spinning sphere bounce four times on the anvil with smoothly decreasing apex heights while maintaining its exact diagonal spin axis!
   - Scrub the **Timeline** into the first impact ($\sim 0.33\text{–}0.38\text{ s}$) and advance step-by-step with **F10** to inspect the contact point marker and upward normal arrow flashing directly beneath the sphere as penetration peaks at $d \approx 5\text{ cm}$.
4. **Plot Bounce Trajectories, Spin Invariance & Contact Log:**
   - Open **Plot 1** and graph `impact_sphere.position.y` and `impact_sphere.velocity.y` to view the four clean parabolic bounce arcs and sharp velocity reversals.
   - Add `impact_sphere.velocity.wy` and `impact_sphere.velocity.wz` to verify flat horizontal lines at `2.0 rad/s` and `1.5 rad/s` across every impact.
   - Run `physics.events` in the **Console** panel to inspect all 8 logged contact events (4 `BEGIN` + 4 `END` pairs) with exact timestamps, maximum penetration depths, and impact velocities.

---

## 5. Verified Simulation Results

Verified via headless `msim-editor`:

- **Validation:** `valid = true`, `0` errors, `0` warnings; `initial_constraint_error = 0`, `initial_velocity_error = 0`.
- **Execution:** `state = finished`, `1000 / 1000` steps, `final_time = 2.0 s`, `1001` samples, `0` invalid samples, `94` recorded signals.
- **Collision World:** Active, `2` colliders, **`8` contact events** recorded (4 complete bounce `BEGIN`/`END` cycles).
- **Final-Step Constraint Residuals:** Position max residual = `0`, velocity max residual = `0`.

### System Energy Audit (`analysis.energy`)

| Energy Quantity | Start ($t = 0\text{ s}$) | End ($t = 2.0\text{ s}$) | Physical Interpretation |
|---|---:|---:|---|
| Kinetic Energy (KE) | $0.0125\text{ J}$ | $0.3339\text{ J}$ | Starts with pure rotational KE $\frac{1}{2}(0.004)(2^2 + 1.5^2) = 0.0125\text{ J}$; ends rising on its 4th rebound ($v_y = +0.8018\text{ m/s}$, translational KE $= 0.3214\text{ J}$ + invariant spin KE $= 0.0125\text{ J}$). |
| Potential Energy (PE) | $6.3765\text{ J}$ | $1.7603\text{ J}$ | Drops from $m g (0.65) = 6.3765\text{ J}$ to $m g (0.1794) = 1.7603\text{ J}$. |
| Elastic Energy | $0\text{ J}$ | $0\text{ J}$ | No native `SpringDamper` elements. |
| Total Mechanical Energy | $6.389\text{ J}$ | $2.0942\text{ J}$ | Flat between bounces; steps downward on each damped impact (net $4.2948\text{ J}$ lost across 4 impacts). |
| Dissipated / External Work | $0\text{ J}$ / $0\text{ J}$ | $0\text{ J}$ / $0\text{ J}$ | Penalty contact dissipation is not integrated by `analysis.energy`, producing `balance_drift = 5.877033 J`. |

### Verified Key Signal Ranges (`analysis.signal`)

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---:|---:|---:|---:|---:|---:|
| `impact_sphere.position.x` | `length` (m) | $0$ | $0$ | $0$ | $0$ | $0$ | $0$ |
| `impact_sphere.position.y` | `length` (m) | $0.65$ | $0.1794$ | $0.0502$ | $0.65$ | $0.2913$ | $0.3282$ |
| `impact_sphere.position.z` | `length` (m) | $0$ | $0$ | $0$ | $0$ | $0$ | $0$ |
| `impact_sphere.velocity.x` | `velocity` (m/s) | $0$ | $0$ | $0$ | $0$ | $0$ | $0$ |
| `impact_sphere.velocity.y` | `velocity` (m/s) | $0$ | $0.8018$ | $-3.2962$ | $2.7396$ | $-0.2346$ | $1.4929$ |
| `impact_sphere.velocity.z` | `velocity` (m/s) | $0$ | $0$ | $0$ | $0$ | $0$ | $0$ |
| `impact_sphere.velocity.wx` | `angular_velocity` (rad/s) | $0$ | $0$ | $0$ | $0$ | $0$ | $0$ |
| `impact_sphere.velocity.wy` | `angular_velocity` (rad/s) | $2$ | $2$ | $2$ | $2$ | $2$ | $2$ |
| `impact_sphere.velocity.wz` | `angular_velocity` (rad/s) | $1.5$ | $1.5$ | $1.5$ | $1.5$ | $1.5$ | $1.5$ |

---

## 6. Experiments to Try

1. **Tune Rebound Height via Contact Damping (`c`):** Change `Collider.damping` on **both** `ground` and `impact_sphere` from `10` to `0` (near-elastic bounce; observe the small residual discrete-step loss from the $0.85\,h\,v$ lookahead) and then to `40` (note: $c\,h/m = 40 \times 0.002 / 1 = 0.08 \le 0.1$, heavily damped dead-blow bounce). Compare the rebound peak heights in **Plot 1**.
2. **Test the Series Stiffness Pitfall (`k = 0` on Ground):** Temporarily set `ground`'s `Collider.stiffness = 0` while leaving `impact_sphere.stiffness = 8000` (and `damping = 0`). Because $k_{\text{eff}} = \frac{0 \times 8000}{0 + 8000} = 0$, the sphere passes straight through the anvil! Restore `8000` afterward to reinforce why both sides require positive stiffness.
3. **Stability Limit & Step-Size Scaling:** Raise `Collider.stiffness` on both bodies from `8000` to `20000` N/m at `step_size = 0.002 s` and click **Model > Validate**. Observe the exact stability warning ($\sqrt{20000 / 1}\,(0.002) = 0.283 > 0.2$), then reduce `step_size` to `0.001 s` ($\sqrt{20000}(0.001) = 0.141 \le 0.2$) to clear the warning and watch penetration depth shrink by $\sqrt{2.5}\times$!
