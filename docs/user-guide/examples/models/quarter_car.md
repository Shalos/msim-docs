# Quarter Car Suspension

A classic two-degree-of-freedom automotive vertical suspension model combining a sprung chassis mass, an unsprung wheel assembly, two coaxial spatial prismatic guides, a damped suspension strut, and an undamped pneumatic tire spring under Z-up gravity.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/models/quarter_car.msim` |
| **Category** | Mechanism Models |
| **Mode & Up-Axis** | Spatial 3D (`Z-up`) |
| **Analysis Type** | Dynamic |
| **Verified Topology** | 3 bodies (1 ground, 2 moving) · 2 joints · 16 constraints · **2 DOF** |
| **Force Elements** | 2 linear spring-dampers (`suspension`, `tire`) · 1 gravity (`[0, 0, -9.8]` m/s²) |
| **Time Settings** | Duration $t_{\text{end}} = 4.0\text{ s}$ · Step size $\Delta t = 0.01\text{ s}$ (400 steps) |
| **Solver & Stabilization** | Baumgarte stabilization enabled ($\alpha = 1$, $\beta = 1$), `kinematic_tolerance = 0.0001` |
| **Units** | MKS (`m`, `s`, `N`; angles displayed in degrees) |
| **Key Features** | 2-DOF coupled vibration modes (body bounce vs. wheel hop), static-equilibrium settling, viscous energy dissipation, child visual meshes (`wheel_tire`, `wheel_rim`) |

---

## 1. Physical Overview & Learning Objectives

The **quarter-car model** is the foundational benchmark in vehicle ride and handling dynamics. It isolates one corner of a passenger vehicle into two vertically translating lumped masses:

1. The **sprung mass** (`body`, $m_s = 250\text{ kg}$), representing one quarter of the vehicle chassis.
2. The **unsprung mass** (`wheel`, $m_u = 35\text{ kg}$), representing the wheel, tire, brake, and hub assembly.

The chassis is released $50\text{ mm}$ above its static equilibrium height while the wheel starts at static equilibrium on the tire spring. As the chassis settles, the suspension damper dissipates the initial elastic-gravitational excess energy and excites both the low-frequency **body-bounce mode** ($\approx 1.21\text{ Hz}$) and the high-frequency **wheel-hop mode** ($\approx 11.29\text{ Hz}$).

### Learning Objectives

- Understand how serial spatial prismatic joints constrain 3D rigid bodies to pure 1-axis translation while removing 5 DOF per joint (see [Spatial Constraints](../../../technical/msim-core/03-spatial-constraints.md)).
- Model multi-stage compliant assemblies using coaxial linear spring-damper elements (see [Dynamics and Applied Forces](../../../technical/msim-core/05-dynamics-and-forces.md)).
- Verify coupled 2-DOF natural frequencies, static-equilibrium deflections, and viscous energy dissipation against analytical predictions.
- Inspect child visual meshes attached to a single dynamic rigid body without adding extra coordinates or constraints.

---

## 2. Model Anatomy (Bodies, Attachment Points & Joints)

### Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ (kg·m²) | Initial Position $[x, y, z]$ (m) | Initial Orientation $[w, x, y, z]$ | Initial Velocity $\mathbf{v}$ / $\boldsymbol{\omega}$ | Gravity | Visual Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | $1.0$ | $[1, 1, 1]$ | $[0, 0, 0]$ | $[1, 0, 0, 0]$ ($0^\circ$) | $\mathbf{0}$ / $\mathbf{0}$ | Yes | `meshes/quarter_car/ground.glb` |
| `body` | No | $250.0$ | $[25, 25, 25]$ | $[0, 0, 0.6794]$ | $[1, 0, 0, 0]$ ($0^\circ$) | $\mathbf{0}$ / $\mathbf{0}$ | Yes | `meshes/quarter_car/body.glb` |
| `wheel` | No | $35.0$ | $[1, 1.6, 1]$ | $[0, 0, 0.2825]$ | $[1, 0, 0, 0]$ ($0^\circ$) | $\mathbf{0}$ / $\mathbf{0}$ | Yes | None (uses child meshes) |

**Child Visual Mesh Entities** (rigidly parented to `wheel` at local offset $[0, 0, 0]$, identity rotation, unit scale):

- `wheel_tire` — `meshes/quarter_car/wheel_tire.glb`
- `wheel_rim` — `meshes/quarter_car/wheel_rim.glb`

> **Note:** This example defines **0 attachment points**; all joints and spring-dampers anchor directly to body centers of mass (`[0, 0, 0]`).

### Joints

| Name | Type | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{q}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | $\mathbf{q}_j$ (local $j$) | Constraints Removed |
|---|---|---|---|---|---|---|---|---|
| `jnt1` | `prismatic` | `ground` | `body` | $[0, 0, 0]$ | $[0, 0, -1]$ | $[0, 0, 0]$ | $[0, 0, -1]$ | 5 |
| `jnt2` | `prismatic` | `body` | `wheel` | $[0, 0, 0]$ | $[0, 0, -1]$ | $[0, 0, 0]$ | $[0, 0, -1]$ | 5 |

Both prismatic joints define their sliding axis along local $[0, 0, -1]$ (vertical $Z$-axis), locking all horizontal translations ($x, y$) and all three rotational coordinates for both `body` and `wheel`.

### Degrees-of-Freedom Accounting

Matches `sim.validate` (`valid = True`, 0 errors, 0 warnings):

| Contribution | Count | Calculation |
|---|---|---|
| Spatial generalized coordinates | $+18$ | $3\text{ bodies} \times 6\text{ spatial DOF}$ |
| Ground lock constraints | $-6$ | $1\text{ fixed body} \times 6$ |
| Prismatic joint constraints | $-10$ | $2\text{ joints} \times 5\text{ equations}$ |
| Motion drivers | $0$ | None |
| **Net Degrees of Freedom** | **$2$** | $18 - 16 = 2$ ($z_{\text{body}}$ and $z_{\text{wheel}}$) |

### Kinematic & Force Topology

```mermaid
flowchart TD
    G["ground (fixed)<br/>z = 0 m"]
    B["body (sprung mass)<br/>m_s = 250 kg, z_0 = 0.6794 m"]
    W["wheel (unsprung mass)<br/>m_u = 35 kg, z_0 = 0.2825 m"]
    WT["wheel_tire & wheel_rim<br/>(child visual meshes)"]

    G -- "jnt1: Prismatic (Z-axis, -5 DOF)" --> B
    B -- "jnt2: Prismatic (Z-axis, -5 DOF)" --> W
    W -. "suspension: k=16000 N/m, c=1000 N·s/m, l_0=0.5 m" .- B
    G -. "tire: k=160000 N/m, c=0, l_0=0.3 m" .- W
    W --- WT
```

---

## 3. Forces, Drivers, Sensors, Plots & Analysis Elements

### Linear Spring-Dampers

| Name | Body $i$ | Body $j$ | $\mathbf{p}_i$ | $\mathbf{p}_j$ | Stiffness $k$ (N/m) | Damping $c$ (N·s/m) | Free Length $l_0$ (m) | Actuator Force (N) | Enabled |
|---|---|---|---|---|---|---|---|---|---|
| `suspension` | `wheel` | `body` | $[0, 0, 0]$ | $[0, 0, 0]$ | $16000$ | $1000$ | $0.5$ | $0$ | Yes |
| `tire` | `ground` | `wheel` | $[0, 0, 0]$ | $[0, 0, 0]$ | $160000$ | $0$ | $0.3$ | $0$ | Yes |

### Gravity & Other Elements

- **Gravity force (`gravity`):** Enabled on all bodies, $\mathbf{g} = [0, 0, -9.8]\text{ m/s}^2$ (`settings.gravity` is `[0, 0, 0]`; gravity is applied via the dedicated force entity).
- **Motion Drivers:** None.
- **Sensors / POIs / Colliders / Signal Blocks / Scripts:** None (standard body and spring-damper signals are automatically recorded—189 signals total).

---

## 4. Governing Equations & Mechanics

Because both prismatic joints eliminate lateral motion and rotation, the spatial DAE system reduces exactly to two coupled vertical equations of motion in the sprung height $z_s(t) = z_{\text{body}}$ and unsprung height $z_u(t) = z_{\text{wheel}}$ (with $z_s > z_u > 0$):

$$
m_s \ddot{z}_s = -k_s \bigl((z_s - z_u) - l_{0,s}\bigr) - c_s (\dot{z}_s - \dot{z}_u) - m_s g
$$

$$
m_u \ddot{z}_u = k_s \bigl((z_s - z_u) - l_{0,s}\bigr) + c_s (\dot{z}_s - \dot{z}_u) - k_t (z_u - l_{0,t}) - m_u g
$$

### Static Equilibrium

Setting $\ddot{z}_s = \ddot{z}_u = \dot{z}_s = \dot{z}_u = 0$ yields the exact static equilibrium positions:

$$
z_{u,\text{eq}} = l_{0,t} - \frac{(m_s + m_u) g}{k_t} = 0.3 - \frac{(250 + 35)(9.8)}{160000} = 0.282544\text{ m}
$$

$$
l_{s,\text{eq}} = l_{0,s} - \frac{m_s g}{k_s} = 0.5 - \frac{250(9.8)}{16000} = 0.346875\text{ m}
$$

$$
z_{s,\text{eq}} = z_{u,\text{eq}} + l_{s,\text{eq}} = 0.629419\text{ m}
$$

At $t = 0$, the wheel begins at $z_u(0) = 0.2825\text{ m} \approx z_{u,\text{eq}}$ (bearing the full static vehicle corner weight $2793\text{ N}$), while the chassis starts at $z_s(0) = 0.6794\text{ m}$—an initial upward offset of $\Delta z_0 = +0.050\text{ m}$ above equilibrium.

### Linearized Modal Dynamics & Energy Balance

Defining perturbations $u_s = z_s - z_{s,\text{eq}}$ and $u_u = z_u - z_{u,\text{eq}}$, the homogeneous matrix system is:

$$
\begin{bmatrix} m_s & 0 \\ 0 & m_u \end{bmatrix} \begin{bmatrix} \ddot{u}_s \\ \ddot{u}_u \end{bmatrix}
+ \begin{bmatrix} c_s & -c_s \\ -c_s & c_s \end{bmatrix} \begin{bmatrix} \dot{u}_s \\ \dot{u}_u \end{bmatrix}
+ \begin{bmatrix} k_s & -k_s \\ -k_s & k_s + k_t \end{bmatrix} \begin{bmatrix} u_s \\ u_u \end{bmatrix}
= \begin{bmatrix} 0 \\ 0 \end{bmatrix}
$$

Solving the undamped eigenvalue problem $\det(\mathbf{K} - \omega^2 \mathbf{M}) = 0$ produces the two well-separated ride modes:

- **Mode 1 (Body Bounce):** $\omega_1 \approx 7.62\text{ rad/s}$ ($f_1 \approx 1.21\text{ Hz}$), with uncoupled sprung damping ratio $\zeta_s = \frac{c_s}{2\sqrt{k_s m_s}} = \frac{1000}{4000} = 0.25$ (underdamped ride-comfort tuning).
- **Mode 2 (Wheel Hop):** $\omega_2 \approx 70.95\text{ rad/s}$ ($f_2 \approx 11.29\text{ Hz}$), dominated by the stiff tire spring $k_t = 10 k_s$ acting on the light unsprung mass $m_u$.

Because the initial state is displaced purely by $\Delta z_0 = 0.05\text{ m}$ in the suspension strut relative to static equilibrium, the total mechanical energy available to be dissipated as heat in the shock absorber is:

$$
E_{\text{diss},\infty} = \frac{1}{2} k_s (\Delta z_0)^2 = \frac{1}{2}(16000)(0.05)^2 = 20.00\text{ J}
$$

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Example:** In `msim-gui`, open `assets/examples/models/quarter_car.msim` via **File → Open Example → Models → Quarter Car Suspension**.
2. **Inspect the Viewport:** Confirm the **Z-up** orientation in the 3D Viewport. Notice how `wheel` contains the child visual meshes `wheel_tire` and `wheel_rim` under the Scene Outliner, while the physical spring-damper lines connect `ground → wheel` (`tire`) and `wheel → body` (`suspension`).
3. **Inspect the Diagram & Properties:**
   - Open the **Diagram** view to verify the serial chain `ground —[jnt1]— body —[jnt2]— wheel` paired with the parallel compliance paths `tire` and `suspension`.
   - Select `suspension` in the Outliner and inspect its **Properties** panel ($k = 16000\text{ N/m}$, $c = 1000\text{ N·s/m}$, $l_0 = 0.5\text{ m}$), then compare with `tire` ($k = 160000\text{ N/m}$, $c = 0$, $l_0 = 0.3\text{ m}$).
4. **Validate & Run:** Click **Validate** to verify `DOF = 2` and zero initial constraint error, then press **Run** (`4.0 s`, $\Delta t = 0.01\text{ s}$).
5. **Plot Key Signals:** Open the **Plots** panel (see [Simulation and Analysis](../../simulation-and-analysis.md)) and compare:
   - `body.position.z` and `wheel.position.z` to observe the slow damped body bounce versus the fast low-amplitude wheel-hop transient.
   - `suspension.spring_damper.force` and `tire.spring_damper.force` to verify convergence toward the static corner loads ($2450\text{ N}$ and $2793\text{ N}$).
   - **Energy** breakdown to confirm mechanical energy decays smoothly as `Dissipated` climbs to $20.0\text{ J}$.

---

## 6. Verified Simulation Results

Verified via headless `msim-editor` execution (`state = finished`, `400/400` steps, `401` samples, `0` invalid samples, `189` recorded signals, `0` failures/warnings).

### Constraint & Energy Verification

- **Initial constraint residual:** position $= 0$, velocity $= 0$.
- **Final-step max constraint residual:** position $= 0$, velocity $= 0$.
- **Energy balance:**
  - Kinetic energy: $0 \to 2.8681 \times 10^{-5}\text{ J}$ (effectively at rest by $t = 4\text{ s}$).
  - Gravitational PE: $1761.4884 \to 1638.9812\text{ J}$ ($\Delta\text{PE} = -122.5072\text{ J}$).
  - Elastic PE: $109.4558 \to 211.9631\text{ J}$ ($\Delta\text{Elastic} = +102.5073\text{ J}$).
  - Total Mechanical Energy: $1870.9442 \to 1850.9443\text{ J}$ ($\Delta E_{\text{mech}} = -19.9999\text{ J}$).
  - Viscous Dissipated Energy: $0 \to 19.998\text{ J}$ (matching the analytical $20.00\text{ J}$ prediction).
  - External Work: $0\text{ J}$ · Balance drift: $0.048772\text{ J}$.

### Verified Signal Summary

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `body.position.z` | m | $0.6794$ | $0.6294$ | $0.6047$ | $0.6794$ | $0.6303$ | $0.6304$ |
| `body.velocity.z` | m/s | $0$ | $0.0005$ | $-0.2853$ | $0.1409$ | $-0.0125$ | $0.0741$ |
| `wheel.position.z` | m | $0.2825$ | $0.2825$ | $0.2800$ | $0.2888$ | $0.2825$ | $0.2825$ |
| `wheel.velocity.z` | m/s | $0$ | $3.72 \times 10^{-5}$ | $-0.1474$ | $0.2316$ | $-4.72 \times 10^{-5}$ | $0.0223$ |
| `suspension.spring_damper.length` | m | $0.3969$ | $0.3469$ | $0.3244$ | $0.3969$ | $0.3477$ | $0.3479$ |
| `suspension.spring_damper.force` | N | $1650.0$ | $2449.65$ | $1650.0$ | $2854.71$ | $2448.98$ | $2453.23$ |
| `tire.spring_damper.length` | m | $0.2825$ | $0.2825$ | $0.2800$ | $0.2888$ | $0.2825$ | $0.2825$ |
| `tire.spring_damper.force` | N | $2793.0$ | $2792.64$ | $1785.19$ | $3206.14$ | $2793.03$ | $2797.10$ |

All lateral positions (`x`, `y`), lateral velocities, and angular velocities (`wx`, `wy`, `wz`) remain identically $0$ throughout the simulation.

---

## 7. Experiments to Try

1. **Critical vs. Overdamped Shock Tuning:** Increase `suspension` damping $c$ from $1000\text{ N·s/m}$ ($\zeta_s = 0.25$) to $4000\text{ N·s/m}$ ($\zeta_s = 1.0$, critical damping) and re-run. Observe how `body.position.z` settles monotonically to $0.6294\text{ m}$ without undershooting below equilibrium (`min` increases from $0.6047\text{ m}$ to $\approx 0.6294\text{ m}$), while peak initial damper force spikes.
2. **Exciting Pure Wheel Hop:** Set `body` initial height to equilibrium ($z = 0.6294\text{ m}$) and apply an initial upward velocity to `wheel` (e.g., $v_z = 0.5\text{ m/s}$, simulating hitting a sharp road bump). Reduce $\Delta t$ to $0.002\text{ s}$ to resolve the $11.3\text{ Hz}$ wheel-hop cycle cleanly and measure whether `tire.spring_damper.force` approaches zero (wheel lift-off).
3. **Sport vs. Comfort Spring Rate:** Double `suspension` stiffness to $k = 32000\text{ N/m}$ (adjusting initial `body.position.z` to stay $50\text{ mm}$ above the new static equilibrium $z_{s,\text{eq}} \approx 0.7060\text{ m}$). Verify that the bounce frequency rises by roughly $\sqrt{2}$ and peak chassis acceleration increases accordingly.
