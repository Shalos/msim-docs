# Cardan Shaft

Zero-gravity 3D dynamic **Cardan (Hooke) universal-joint driveline** transmitting rotation across a $30^\circ$ shaft bend, demonstrating non-uniform angular velocity fluctuation, inertia-coupled energy exchange, and non-redundant bearing design using dual perpendicular distance constraints.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/models/cardan_shaft.msim` |
| **Category** | Mechanism Models (`models`) |
| **Mode / Up-Axis** | Spatial 3D / Y-up (zero gravity) |
| **Analysis Type** | Dynamic (`dynamic`) |
| **Bodies / Joints / Forces** | 3 bodies (1 ground + 2 shafts), 4 joints (1 revolute, 1 universal, 2 distance), 0 forces |
| **Verified Constraints / DOF** | 18 coordinates, 17 constraint equations, **1 DOF** |
| **Duration / Step Size** | $t_{\text{end}} = 4.0\text{ s}$, $\Delta t = 0.01\text{ s}$ (400 steps) |
| **Gravity** | $[0, 0, 0]\text{ m/s}^2$ |
| **Solver & Stabilization** | Baumgarte enabled ($\alpha = 1$, $\beta = 1$), `kinematic_tolerance = 1e-4` |
| **Units** | MKS ($\text{m}$, $\text{s}$, $\text{N}$; angle display: degrees) |
| **Tags** | `spatial`, `dynamic`, `universal`, `distance`, `shaft` |

---

## 1. Physical Overview & Learning Objectives

A single **Cardan (Hooke) universal joint** connecting two shafts angled at $\gamma = 30^\circ$ is famously **not a constant-velocity (CV) joint**: as the shafts spin, the kinematic velocity ratio $\omega_2/\omega_1$ oscillates twice per revolution between $\cos\gamma = 0.8660$ and $1/\cos\gamma = 1.1547$.

In this zero-gravity, torque-free **dynamic** model, neither shaft is driven at constant speed—instead, both shafts coast freely under their own rotational inertias ($I_{1,xx} = 0.01$, $I_{2,xx} = 0.02\text{ kg}\cdot\text{m}^2$). Because total kinetic energy $T = \frac{1}{2}I_{1,xx}\omega_1^2 + \frac{1}{2}I_{2,xx}\omega_2^2 = 0.3125\text{ J}$ must remain strictly constant, **both** the input shaft and the output shaft continuously speed up and slow down out of phase with each other twice every revolution!

Just as instructive is the **constraint topology**: rather than supporting the output shaft with a second 5-constraint revolute bearing (which would overconstrain the shaft axially and conflict with the universal joint's 3D pin), the model supports `shaft2`'s far end with **two perpendicular distance joints** (1 constraint each), achieving an exact, full-rank, **zero-redundancy 1-DOF system**.

**What you will learn:**

- The exact Cardan/Hooke angular velocity transmission law and how it couples with kinetic energy conservation in a free-coasting driveline.
- How to avoid **redundant constraints** in 3D closed loops by replacing an overconstraining second revolute bearing with two perpendicular 1-DOF `distance` joints.
- How `msim-core` preserves kinetic energy to machine-grade precision (`3.64e-13 J`) over 400 steps of nonlinear 3D rotational dynamics.

> **Theory cross-reference:** See [Lecture 3: Spatial Constraint Primitives & Joints](../../../technical/msim-core/03-spatial-constraints.md) for the universal (`dot1` + spherical) and distance constraint Jacobians, and [Lecture 6: DAE Solvers, Stabilization & Schur Reduction](../../../technical/msim-core/06-dae-solvers-and-stabilization.md) on why rank-deficient redundant constraints must be avoided.

---

## 2. Model Anatomy (Bodies, Attachment Points & Joints)

### Mechanism Topology

```mermaid
flowchart LR
    G["ground (fixed)"]
    S1["shaft1 (input, along +X, Ixx = 0.01)"]
    S2["shaft2 (output, tilted 30° in X-Y, Ixx = 0.02)"]

    G -- "jnt1 (Revolute, 5 eq)" --> S1
    S1 -- "jnt2 (Universal, 4 eq)" --> S2
    G -- "jnt3 (Distance L=1, 1 eq)" --> S2
    G -- "jnt4 (Distance L=1, 1 eq)" --> S2
```

### Bodies

| Body | Ground | Mass $m$ (kg) | Principal Inertia $[I_{xx}, I_{yy}, I_{zz}]$ (kg·m²) | Initial Pos $[x, y, z]$ (m) | Initial Orientation Quat $[w, x, y, z]$ | Initial Velocity $\mathbf{v}$ / $\boldsymbol{\omega}'$ (rad/s) | Gravity | Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | 1.0 | $[1, 1, 1]$ | $[0, 0, 0]$ | $[1, 0, 0, 0]$ (identity) | $\mathbf{0}$ / $\mathbf{0}$ | Yes | `meshes/cardan_shaft/ground.glb` |
| `shaft1` | No | 1.0 | $[0.01, 0.1, 0.1]$ | $[-0.5, 0, 0]$ | $[1, 0, 0, 0]$ (identity) | $\mathbf{0}$ / $[5, 0, 0]$ | No | `meshes/cardan_shaft/shaft1.glb` |
| `shaft2` | No | 1.0 | $[0.02, 0.1, 0.1]$ | $[0.433, 0.25, 0]$ | $[0.9659, 0, 0, 0.2588]$ ($+30.00^\circ$ about $Z$) | $\mathbf{0}$ / $[4.33, 0, 0]$ | No | `meshes/cardan_shaft/shaft2.glb` |

> **Geometry check:** Both shafts have length $1.0\text{ m}$ (`[-0.5, 0, 0]` to `[+0.5, 0, 0]` in local coordinates) and meet at the universal joint center at the world origin $(0, 0, 0)$. Tilting `shaft2` by $\gamma = 30^\circ$ about $+Z$ places its COM at $[0.5\cos 30^\circ,\; 0.5\sin 30^\circ,\; 0] = [0.4330,\; 0.2500,\; 0]$ and its far tip (`pj = [0.5, 0, 0]`) at $[0.8660,\; 0.5000,\; 0]$.

### Attachment Points

None (`0` attachment points, `0` POIs).

### Joints

| Joint | Type | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{q}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | $\mathbf{q}_j$ (local $j$) | Length $L$ | Constraints Removed |
|---|---|---|---|---|---|---|---|---|---|
| `jnt1` | `revolute` | `ground` | `shaft1` | $[-1, 0, 0]$ | $[-2, 0, 0]$ | $[-0.5, 0, 0]$ | $[-1.5, 0, 0]$ | 0 | 5 |
| `jnt2` | `universal` | `shaft1` | `shaft2` | $[0.5, 0, 0]$ | $[0.5, 0, -1]$ | $[-0.5, 0, 0]$ | $[-0.5, -1, 0]$ | 0 | 4 |
| `jnt3` | `distance` | `ground` | `shaft2` | $[0.866, 0.5, -1]$ | $[0, 0, 0]$ | $[0.5, 0, 0]$ | $[0, 0, 0]$ | 1.0 | 1 |
| `jnt4` | `distance` | `ground` | `shaft2` | $[0.366, 1.366, 0]$ | $[0, 0, 0]$ | $[0.5, 0, 0]$ | $[0, 0, 0]$ | 1.0 | 1 |

> **Why two distance joints instead of a second revolute bearing?** At the universal joint `jnt2`, the origin end of `shaft2` is already pinned in all 3 Cartesian directions. To hold `shaft2` along its $30^\circ$ axis without adding redundant constraints, only **2 lateral constraints** at its far tip $[0.866, 0.5, 0]$ are needed: `jnt3` anchors $1\text{ m}$ away along $-Z$ (at $[0.866, 0.5, -1]$), and `jnt4` anchors $1\text{ m}$ away perpendicular to the shaft in the $X$-$Y$ plane (at $[0.866 - \sin 30^\circ,\; 0.5 + \cos 30^\circ,\; 0] = [0.366, 1.366, 0]$). Together they remove exactly the 2 transverse tip translations with full Jacobian rank!

### Grübler–Kutzbach DOF Accounting (`sim.validate`)

$$
\begin{aligned}
n_{\text{coord}} &= 3 \times 6 = 18, \\
n_{\text{constr}} &= \underbrace{6}_{\text{ground}} + \underbrace{5}_{\text{revolute}} + \underbrace{4}_{\text{universal}} + \underbrace{1}_{\text{distance}} + \underbrace{1}_{\text{distance}} = 17, \\
\text{DOF} &= 18 - 17 = 1.
\end{aligned}
$$

Verified initial errors: `initial_constraint_error = 1.1102e-16`, `initial_velocity_error = 0`.

---

## 3. Forces, Drivers, Parameters & Control/Analysis Elements

- **Force Elements / Spring-Dampers / Drivers / Colliders / Parameters / Signal Blocks:** None (`0`). The system coasts purely under initial angular momentum and constraint reactions.

---

## 4. Governing Equations & Mechanics

### Universal Joint Orthogonality & Cardan Velocity Ratio

The universal joint `jnt2` combines 3 spherical point-coincidence equations at $(0,0,0)$ with 1 **dot-1 orthogonality constraint** keeping `shaft1`'s yoke pin $\mathbf{h}_1$ (initially along $-Z$) perpendicular to `shaft2`'s yoke pin $\mathbf{h}_2$ (initially along local $-Y$):

$$
\Phi^{\text{dot1}} = \mathbf{h}_1^T \mathbf{h}_2 = \big(\mathbf{A}_1 \mathbf{h}'_1\big)^T \big(\mathbf{A}_2 \mathbf{h}'_2\big) = 0.
$$

Evaluating this orthogonality condition for shaft bend angle $\gamma = 30^\circ$ relates the spin angle $\theta_1$ of `shaft1` and $\theta_2$ of `shaft2` via $\tan\theta_2 = \cos\gamma\,\tan\theta_1$. Differentiating with respect to time gives the classic **Cardan angular velocity ratio**:

$$
\frac{\omega_2}{\omega_1} = \frac{\cos\gamma}{1 - \sin^2\gamma\,\sin^2\theta_1}.
$$

- At $\theta_1 = 0, \pi, 2\pi, \dots$: $\omega_2 / \omega_1 = \cos 30^\circ = \frac{\sqrt{3}}{2} \approx 0.866025$, matching the initial condition $\omega_2(0) = 5.0 \cos 30^\circ = 4.3301\text{ rad/s}$.
- At $\theta_1 = \frac{\pi}{2}, \frac{3\pi}{2}, \dots$: $\omega_2 / \omega_1 = \frac{1}{\cos 30^\circ} = \frac{2}{\sqrt{3}} \approx 1.154701$.

### Exact Analytical Prediction of Both Shaft Speed Bounds

Because there are no external forces or torques, total kinetic energy is strictly conserved throughout the motion:

$$
T = \frac{1}{2} I_{1,xx}\omega_1^2 + \frac{1}{2} I_{2,xx}\omega_2^2 = \frac{1}{2}(0.01)(5.0)^2 + \frac{1}{2}(0.02)(4.330127)^2 = 0.1250 + 0.1875 = 0.3125\text{ J}.
$$

Substituting $\omega_2 = R(\theta_1)\,\omega_1$ yields exact closed-form bounds for the free-coasting shaft speeds:

1. **At $\theta_1 = 0, \pi$ ($R = \cos 30^\circ$):** $\omega_1$ hits its **maximum** and $\omega_2$ hits its **minimum**:
   $$
   \omega_{1,\max} = 5.0000\text{ rad/s}, \qquad \omega_{2,\min} = 4.3301\text{ rad/s}.
   $$
2. **At $\theta_1 = \pi/2, 3\pi/2$ ($R = \sec 30^\circ = 2/\sqrt{3}$):** $\omega_1$ hits its **minimum** and $\omega_2$ hits its **maximum**:
   $$
   \frac{1}{2}\!\left(0.01 + 0.02\cdot\frac{4}{3}\right)\omega_{1,\min}^2 = 0.3125 \quad \Longrightarrow \quad \omega_{1,\min} = \sqrt{\frac{0.625}{0.036667}} = 4.1286\text{ rad/s},
   $$
   $$
   \omega_{2,\max} = \frac{4.1286}{\cos 30^\circ} = 4.7673\text{ rad/s}.
   $$

Every single digit matches the verified 3D simulation output below (`4.1286`, `5.0000`, `4.3301`, `4.7673` rad/s)!

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the model:** Choose **File → Open example... → Mechanism Models → Cardan Shaft**, or run:
   ```bash
   msim-editor --open assets/examples/models/cardan_shaft.msim
   ```
2. **Inspect the joint layout:** Enable **Joint Overlays** in the **Viewport** to visualize the revolute bearing on `shaft1`, the universal cross joint at the origin, and the two orthogonal $1\text{ m}$ distance rods stabilizing the far tip of `shaft2`.
3. **Validate & Run:** Click **Validate** (confirming 18 coordinates, 17 constraints, `DOF = 1`), then press **F5** to simulate $4.0\text{ s}$ (400 steps).
4. **Plot the out-of-phase Cardan pulsation:** Open **Plots** and overlay `shaft1.velocity.wx` and `shaft2.velocity.wx` on the same axes. Watch the two curves oscillate $180^\circ$ out of phase at twice the shaft spin frequency ($f_{\text{pulsation}} \approx 2 \times \frac{4.55}{2\pi} \approx 1.45\text{ Hz}$), trading kinetic energy back and forth through the universal joint's internal cross torque while total energy stays flat at $0.3125\text{ J}$.

---

## 6. Verified Simulation Results

Headless verification (`msim-editor --headless`) completed **400 / 400 steps** ($4.0\text{ s}$, 401 samples, 206 recorded signals, 0 invalid samples) with final-step constraint residuals of $\max|\mathbf{\Phi}| = 5.9721 \times 10^{-12}$ and $\max|\dot{\mathbf{\Phi}}| = 6.5410 \times 10^{-13}$.

### Energy Summary (`analysis.energy`)

| Quantity | Start ($t = 0\text{ s}$) | End ($t = 4\text{ s}$) | Notes |
|---|---|---|---|
| Kinetic Energy (KE) | $0.3125\text{ J}$ | $0.3125\text{ J}$ | Exact match to analytical $\frac{1}{2}(0.01)(25) + \frac{1}{2}(0.02)(18.75)$ |
| Potential / Elastic Energy | $0\text{ J}$ | $0\text{ J}$ | Zero gravity |
| Total Mechanical Energy | $0.3125\text{ J}$ | $0.3125\text{ J}$ | Conserved to `balance_drift = 3.6449e-13 J` |

### Key Verified Signals (`analysis.signal`)

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `shaft1.position.x` | m | $-0.5000$ | $-0.5000$ | $-0.5000$ | $-0.5000$ | $-0.5000$ | 0.5000 |
| `shaft1.velocity.wx` | rad/s | 5.0000 | 4.7031 | **4.1286** | **5.0000** | 4.5486 | 4.5589 |
| `shaft2.position.x` | m | 0.4330 | 0.4330 | 0.4330 | 0.4330 | 0.4330 | 0.4330 |
| `shaft2.position.y` | m | 0.2500 | 0.2500 | 0.2500 | 0.2500 | 0.2500 | 0.2500 |
| `shaft2.velocity.wx` | rad/s | **4.3301** | 4.4934 | **4.3301** | **4.7673** | 4.5645 | 4.5671 |
| `shaft2.velocity.wy` | rad/s | 0.0000 | $-9.24 \times 10^{-13}$ | $-1.17 \times 10^{-12}$ | $1.46 \times 10^{-12}$ | $2.87 \times 10^{-14}$ | $7.27 \times 10^{-13}$ |
| `shaft2.velocity.wz` | rad/s | 0.0000 | $-2.42 \times 10^{-13}$ | $-1.33 \times 10^{-12}$ | $1.40 \times 10^{-12}$ | $-1.97 \times 10^{-14}$ | $6.79 \times 10^{-13}$ |

---

## 7. Experiments to Try

1. **Turn `shaft1` into a heavy flywheel ($I_{1,xx} \gg I_{2,xx}$):** Increase `shaft1`'s $I_{xx}$ from `0.01` to `10.0 kg·m²` and re-run. Because the flywheel now dominates the kinetic energy budget, `shaft1.velocity.wx` stays nearly constant at $5.0\text{ rad/s}$ while `shaft2.velocity.wx` swings across the full kinematic Cardan envelope from $5\cos 30^\circ = 4.330\text{ rad/s}$ all the way up to $5/\cos 30^\circ = 5.774\text{ rad/s}$!
2. **See what happens with redundant constraints:** Delete `jnt3` and `jnt4` and replace them with a `revolute` joint between `ground` and `shaft2` along the $30^\circ$ axis. Click **Validate** to observe how the constraint count jumps from 17 to 20 ($\text{DOF} = -2$, overconstrained) and why the dual-distance bearing trick is essential in full-rank DAE solvers.
3. **Measure the $2\times$ pulsation frequency with FFT:** Run the simulation for $10\text{ s}$ and open `shaft2.velocity.wx` in the **Spectrum** panel to confirm a crisp spectral spike at twice the mean shaft rotation frequency ($\approx 1.45\text{ Hz}$).

---

**Related Examples:** [Universal Joint](../joints/universal_joint.md) · [Distance Joint](../joints/distance_joint.md) · [Spatial Slider-Crank](spatial_slidercrank.md) · [Spatial RSSR Linkage](spatial_rssr.md) · [Back to Catalog](../index.md)
