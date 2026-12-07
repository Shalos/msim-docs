# Scotch Yoke

A planar kinematic Scotch yoke mechanism using two orthogonal prismatic joints and two revolute joints to convert uniform rotary crank motion into **exact pure simple harmonic translation** without the higher-order connecting-rod harmonics of a slider-crank.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/models/scotch_yoke.msim` |
| **Category** | Mechanism Models |
| **Mode & Up-Axis** | Planar 2D (`Y-up`, $XY$ plane, $Z$ out-of-plane) |
| **Analysis Type** | Kinematic |
| **Verified Topology** | 4 bodies (1 ground, 3 moving) · 4 joints (2 revolute, 2 prismatic) · 1 driver · 12 constraints · **0 DOF** |
| **Force Elements** | None (gravity `[0, 0, 0]`, pure inverse-dynamics inertia) |
| **Time Settings** | Duration $t_{\text{end}} = 3.5\text{ s}$ · Step size $\Delta t = 0.01\text{ s}$ (350 steps) |
| **Solver & Stabilization** | Kinematic Newton-Raphson (`kinematic_tolerance = 0.0001`), Baumgarte $(\alpha = 10, \beta = 10)$ |
| **Units** | MKS (`m`, `s`, `N`; angles displayed in degrees) |
| **Key Features** | Exact harmonic displacement $r\cos(\omega t)$, orthogonal cross-slot prismatic guidance (`yoke_guide` + `slot_slide`), analytical second-harmonic driver torque $\frac{1}{2}m_{\text{yoke}}r^2\omega^2\sin(2\omega t)$ |

---

## 1. Physical Overview & Learning Objectives

The **Scotch yoke** (slotted-link mechanism) converts rotary input into reciprocating linear output—or vice versa—in valve actuators, compact pneumatic/hydraulic rotary drives, and harmonic testing rigs. Unlike a conventional slider-crank, whose finite connecting rod introduces second- and higher-order harmonic distortions into piston motion, the Scotch yoke isolates the $x$-component of circular pin motion directly through a vertical sliding slot:

- The `crank` rotates about the origin at constant angular velocity $\omega = 4\text{ rad/s}$.
- A sliding `block` pivots on the crank pin at radius $r = 0.35\text{ m}$ (`crank_pin`).
- The `yoke` translates purely horizontally along the $X$-axis (`yoke_guide`), while its vertical slot (`slot_slide`) constrains the `block` to move vertically relative to the yoke without rotating.

The result is textbook **simple harmonic motion** for `yoke.position.x` and an exact closed-form expression for the crank driver torque.

### Learning Objectives

- Combine orthogonal **planar prismatic joints** (`yoke_guide` along $X$ and `slot_slide` along $Y$) with revolute pins to build a sliding-slot mechanism without contact modeling (see [Planar Constraints](../../../technical/msim-core/02-planar-constraints.md)).
- Verify exact harmonic kinematics and inverse-dynamics driver effort against closed-form analytical solutions (see [Kinematic Analysis](../../../technical/msim-core/04-kinematic-analysis.md)).
- Contrast Scotch yoke sinusoidal output and torque waveforms with the crank-slider mechanism (`crankslider.msim`).

---

## 2. Model Anatomy (Bodies, Attachment Points & Joints)

### Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ (kg·m²) | Initial Position $[x, y, z]$ (m) | Initial Angle $\phi$ / Quat | Initial Velocity $\mathbf{v}$ / $\boldsymbol{\omega}$ | Gravity | Visual Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | $1.0$ | $[1, 1, 1]$ | $[0, 0, 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{0}$ / $\mathbf{0}$ | Yes | `meshes/scotch_yoke/ground.glb` |
| `crank` | No | $1.0$ | $[1, 1, 0.05]$ | $[0, 0, 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{0}$ / $\mathbf{0}$ | No | `meshes/scotch_yoke/crank.glb` |
| `block` | No | $0.3$ | $[1, 1, 0.005]$ | $[0.35, 0, 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{0}$ / $\mathbf{0}$ | No | `meshes/scotch_yoke/block.glb` |
| `yoke` | No | $1.5$ | $[1, 1, 0.1]$ | $[0.35, 0, 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{0}$ / $\mathbf{0}$ | No | `meshes/scotch_yoke/yoke.glb` |

> **Note:** `crank` is balanced about its pivot (CM at `[0, 0, 0]`), so its kinetic energy at constant $\omega$ is strictly constant ($\frac{1}{2} I_{\text{crank}}\omega^2$). This model defines **0 attachment points**.

### Joints

| Name | Type | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{q}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | $\mathbf{q}_j$ (local $j$) | Constraints Removed |
|---|---|---|---|---|---|---|---|---|
| `crank_pivot` | `revolute` | `ground` | `crank` | $[0, 0, 0]$ | $[0, 0, 0]$ | $[0, 0, 0]$ | $[0, 0, 0]$ | 2 |
| `crank_pin` | `revolute` | `crank` | `block` | $[0.35, 0, 0]$ | $[0, 0, 0]$ | $[0, 0, 0]$ | $[0, 0, 0]$ | 2 |
| `yoke_guide` | `prismatic` | `ground` | `yoke` | $[-0.65, 0, 0]$ | $[0.35, 0, 0]$ | $[0, 0, 0]$ | $[1, 0, 0]$ | 2 |
| `slot_slide` | `prismatic` | `yoke` | `block` | $[0, -1, 0]$ | $[0, 0, 0]$ | $[0, 0, 0]$ | $[0, 1, 0]$ | 2 |

Notice the sliding axes defined by $\mathbf{q} - \mathbf{p}$:

- **`yoke_guide`:** $\mathbf{q}_i - \mathbf{p}_i = [1, 0, 0]$ on `ground` and $\mathbf{q}_j - \mathbf{p}_j = [1, 0, 0]$ on `yoke` — pure horizontal translation along $X$ with $\phi_{\text{yoke}} \equiv 0$.
- **`slot_slide`:** $\mathbf{q}_i - \mathbf{p}_i = [0, 1, 0]$ on `yoke` and $\mathbf{q}_j - \mathbf{p}_j = [0, 1, 0]$ on `block` — pure vertical translation of `block` relative to `yoke` with $\phi_{\text{block}} \equiv \phi_{\text{yoke}} \equiv 0$.

### Degrees-of-Freedom Accounting

Matches `sim.validate` (`valid = True`, 0 errors, 0 warnings):

| Contribution | Count | Calculation |
|---|---|---|
| Planar generalized coordinates | $+12$ | $4\text{ bodies} \times 3\text{ planar coordinates}$ |
| Ground lock constraints | $-3$ | $1\text{ fixed body} \times 3$ |
| Joint constraints | $-8$ | $2\text{ revolute} \times 2 + 2\text{ prismatic} \times 2$ |
| Motion driver constraint | $-1$ | `crank_drive` on `crank.phi` |
| **Net Degrees of Freedom** | **$0$** | $12 - 12 = 0$ (fully determined kinematic system) |

### Kinematic Topology

```mermaid
flowchart LR
    G["ground (fixed)"]
    C["crank<br/>r = 0.35 m<br/>Driver: phi = 4*t"]
    B["block<br/>m = 0.3 kg<br/>(circular translation, phi = 0)"]
    Y["yoke<br/>m = 1.5 kg<br/>(horizontal SHM along X)"]

    G -- "crank_pivot (Revolute)" --> C
    C -- "crank_pin (Revolute, r=0.35 m)" --> B
    G -- "yoke_guide (Prismatic, X-axis)" --> Y
    Y -- "slot_slide (Prismatic, Y-axis)" --> B
```

---

## 3. Forces, Drivers, Sensors, Plots & Analysis Elements

### Motion Drivers

| Name | Target Body | Coordinate | Expression | Constant Rate |
|---|---|---|---|---|
| `crank_drive` | `crank` | `phi` | `4*t` | $\omega = 4.0\text{ rad/s}$ (period $T = \frac{2\pi}{4} \approx 1.5708\text{ s}$; $3.5\text{ s} \approx 2.23$ revolutions) |

- **Forces / Spring-Dampers / POIs / Colliders / Signal Blocks / Scripts:** None (135 body and driver signals recorded automatically).

---

## 4. Governing Equations & Mechanics

With crank radius $r = 0.35\text{ m}$ and driven angle $\phi_{\text{crank}}(t) = \omega t = 4t$, the four joint constraints yield exact closed-form kinematics for every body:

### Exact Simple Harmonic Kinematics

- **Sliding block (`block`):** Follows the crank pin in circular translation ($\phi_{\text{block}} = 0$ because `slot_slide` locks its angle to the non-rotating yoke):

$$
x_{\text{block}}(t) = r \cos(\omega t), \qquad y_{\text{block}}(t) = r \sin(\omega t)
$$

$$
\dot{x}_{\text{block}}(t) = -r\omega \sin(\omega t), \qquad \dot{y}_{\text{block}}(t) = r\omega \cos(\omega t)
$$

- **Reciprocating yoke (`yoke`):** Shares $x$ with `block` while constrained to $y_{\text{yoke}} = 0$, $\phi_{\text{yoke}} = 0$:

$$
x_{\text{yoke}}(t) = r \cos(\omega t) = 0.35 \cos(4t)\text{ m}
$$

$$
\dot{x}_{\text{yoke}}(t) = -r\omega \sin(\omega t) = -1.40 \sin(4t)\text{ m/s}
$$

$$
\ddot{x}_{\text{yoke}}(t) = -r\omega^2 \cos(\omega t) = -5.60 \cos(4t)\text{ m/s}^2
$$

### Exact Kinetic Energy & Inverse-Dynamics Driver Torque

Summing the kinetic energies of all three moving bodies (with $I_{\text{crank}} = 0.05\text{ kg}\cdot\text{m}^2$, $m_{\text{block}} = 0.3\text{ kg}$, $m_{\text{yoke}} = 1.5\text{ kg}$, and $r\omega = 1.4\text{ m/s}$):

$$
T_{\text{crank}} = \frac{1}{2} I_{\text{crank}} \omega^2 = \frac{1}{2}(0.05)(4)^2 = 0.400\text{ J}
$$

$$
T_{\text{block}} = \frac{1}{2} m_{\text{block}} (r\omega)^2 = \frac{1}{2}(0.3)(1.4)^2 = 0.294\text{ J}
$$

$$
T_{\text{yoke}}(t) = \frac{1}{2} m_{\text{yoke}} (r\omega)^2 \sin^2(\omega t) = 1.470 \sin^2(4t)\text{ J}
$$

Total kinetic energy is therefore $T(t) = 0.694 + 1.470 \sin^2(4t)\text{ J}$. Because gravity and friction are absent, power balance $\tau_{\text{drv}}(t)\,\omega = \frac{dT}{dt}$ yields the exact **second-harmonic** torque required from `crank_drive`:

$$
\tau_{\text{drv}}(t) = \frac{1}{\omega} \frac{dT_{\text{yoke}}}{dt} = m_{\text{yoke}} r^2 \omega^2 \sin(\omega t)\cos(\omega t) = \frac{1}{2} m_{\text{yoke}} r^2 \omega^2 \sin(2\omega t) = 1.470 \sin(8t)\text{ N}\cdot\text{m}
$$

Notice that the torque oscillates at **twice** the crank frequency ($8\text{ rad/s}$) with peak amplitude $\pm 1.470\text{ N}\cdot\text{m}$, delivering positive power as the yoke accelerates toward mid-stroke and absorbing power (regenerating) as the yoke decelerates toward each dead center.

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Example:** Load `assets/examples/models/scotch_yoke.msim` via **File → Open Example → Models → Scotch Yoke**.
2. **Inspect the Viewport:** Identify the rotating `crank` at the origin, the square sliding `block` mounted on the crank pin at $x = 0.35\text{ m}$, and the slotted `yoke` straddling the block.
3. **Inspect Diagram & Properties:**
   - Open the **Diagram** panel to see the closed four-body loop (`ground → crank → block ← yoke ← ground`) combining two revolute and two prismatic joints.
   - Select `yoke_guide` and `slot_slide` in **Properties** to verify their perpendicular prismatic sliding vectors (`[1, 0, 0]` vs. `[0, 1, 0]`).
4. **Validate & Run:** Click **Validate** to verify `DOF = 0` and zero initial position error, then click **Run** (`3.5 s`, $\Delta t = 0.01\text{ s}$).
5. **Inspect Sinusoidal Signals:**
   - Plot `yoke.position.x` and `yoke.velocity.x` to confirm pure cosine/sine waveforms of amplitudes $0.35\text{ m}$ and $1.40\text{ m/s}$.
   - Overlay `crank_drive.driver_effort.value` to confirm the exact double-frequency $\pm 1.47\text{ N·m}$ inertial torque wave and compare its integral against the **Energy** panel's kinetic energy curve.

---

## 6. Verified Simulation Results

Verified via headless `msim-editor` execution (`state = finished`, `350/350` steps, `351` samples, `0` invalid samples, `135` recorded signals, `0` failures/warnings).

### Constraint & Energy Verification

- **Initial constraint residual:** position $= 0$, velocity $= 2.1147 \times 10^{-20}$.
- **Final-step max constraint residual:** position $= 1.3553 \times 10^{-18}$, velocity $= 1.4966 \times 10^{-17}$ (machine precision!).
- **Energy balance:**
  - Kinetic energy: $0.6940 \to 2.1368\text{ J}$ (exact analytical values: $T(0) = 0.6940\text{ J}$, $T(3.5) = 0.694 + 1.47\sin^2(14) = 2.1365\text{ J}$).
  - Potential & Elastic energy: $0\text{ J}$.
  - External Work done by `crank_drive`: $0 \to 1.4421\text{ J}$ (matching $\Delta\text{KE} = 1.4428\text{ J}$ with balance drift $0.000784\text{ J}$).

### Verified Signal Summary

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `crank.position.phi` | rad | $0$ | $14.0000$ | $0$ | $14.0000$ | $7.0000$ | $8.0887$ |
| `crank.velocity.phi` | rad/s | $4.0000$ | $4.0000$ | $4.0000$ | $4.0000$ | $4.0000$ | $4.0000$ |
| `block.position.x` | m | $0.3500$ | $0.0479$ | $-0.3500$ | $0.3500$ | $0.0253$ | $0.2487$ |
| `block.position.y` | m | $0$ | $0.3467$ | $-0.3500$ | $0.3500$ | $0.0220$ | $0.2463$ |
| `block.velocity.x` | m/s | $0$ | $-1.3869$ | $-1.3999$ | $1.4000$ | $-0.0880$ | $0.9851$ |
| `block.velocity.y` | m/s | $1.4000$ | $0.1914$ | $-1.3998$ | $1.4000$ | $0.1010$ | $0.9947$ |
| `yoke.position.x` | m | $0.3500$ | $0.0476$ | $-0.3500$ | $0.3500$ | $0.0252$ | $0.2487$ |
| `yoke.velocity.x` | m/s | $-0.0011$ | $-1.3870$ | $-1.3999$ | $1.4000$ | $-0.0881$ | $0.9852$ |
| `crank_drive.driver_effort.value` | N·m | $0.0023$ | $0.3960$ | $-1.4700$ | $1.4699$ | $0.1033$ | $1.0429$ |

Note also the RMS check: for a pure sine wave of amplitude $1.47\text{ N·m}$, $\text{RMS} = 1.47/\sqrt{2} = 1.0394\text{ N·m}$, closely matching the finite-window value $1.0429\text{ N·m}$. Both `block.position.phi` and `yoke.position.phi` remain identically $0$.

---

## 7. Experiments to Try

1. **Add a Viscous Load on the Yoke:** Attach a linear spring-damper between `ground` and `yoke` along $X$ with $k = 0$ and $c = 5\text{ N·s/m}$ (simulating a hydraulic damper load). Re-run and inspect `crank_drive.driver_effort.value`—notice that the mean driver torque shifts from near zero to a strictly positive average value supplying the dissipated power $P_{\text{avg}} = \frac{1}{2} c r^2 \omega^2$.
2. **Smooth Start-Up Ramp Profile:** Replace `crank_drive` expression `4*t` with a smooth ramp such as `4*t - 0.5*sin(4*t)` or a polynomial ramp. Observe how the initial velocity jump ($1.4\text{ m/s}$ on `block` at $t = 0$) vanishes and compare the transient start-up torque.
3. **Compare Harmonic Purity with Crank-Slider:** Open `crankslider.msim` alongside `scotch_yoke.msim` and compare the velocity and acceleration waveforms of the translating output body (`yoke.velocity.x` vs. `link3.velocity.x`). Observe the symmetry of the Scotch yoke versus the skewed peak acceleration of the slider-crank caused by finite connecting-rod obliquity.
