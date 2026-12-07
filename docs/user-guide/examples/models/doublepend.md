# Double Pendulum

Planar kinematic two-link open-chain pendulum driven by two synchronized constant-rate angular motion drivers, serving as a clean analytical verification case for open-chain kinematics, exact kinetic energy conservation, and zero-effort rigid-body sweep.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/models/doublepend.msim` |
| **Category** | Mechanism Models (`models`) |
| **Mode / Up-Axis** | Planar 2D / Y-up (motion in XY plane, rotation about Z) |
| **Analysis Type** | Kinematic (`kinematic`) |
| **Bodies / Joints / Drivers** | 3 bodies (1 ground + 2 moving), 2 joints, 2 motion drivers |
| **Verified Constraints / DOF** | 9 coordinates, 9 constraint equations, **0 DOF** |
| **Duration / Step Size** | $t_{\text{end}} = 4.0\text{ s}$, $\Delta t = 0.01\text{ s}$ (400 steps) |
| **Gravity** | $[0, 0, 0]\text{ m/s}^2$ |
| **Solver & Stabilization** | Baumgarte enabled ($\alpha = 10$, $\beta = 10$), `kinematic_tolerance = 1e-4` |
| **Units** | MKS ($\text{m}$, $\text{s}$, $\text{N}$; angle display: degrees) |
| **Tags** | `planar`, `kinematic`, `revolute`, `driver` |

---

## 1. Physical Overview & Learning Objectives

An unconstrained planar double pendulum has **2 degrees of freedom**—one orientation angle for each serial link. In this kinematic benchmark, **two absolute coordinate drivers** (`drv1` on `link1.phi` and `drv2` on `link2.phi`) are applied with identical profiles $\phi_1(t) = \phi_2(t) = 3.14\,t$.

Because both links are commanded to turn at the exact same constant angular speed $\omega = 3.14\text{ rad/s}$ in zero gravity, the serial chain sweeps around the ground pivot like a single rigid straight rod. That symmetry yields closed-form analytical trajectories, constant kinetic energy, and identically zero driving torques—making it an ideal sanity check before introducing independent or counter-rotating driver expressions.

**What you will learn:**

- How an open kinematic serial chain (`ground → link1 → link2`) accumulates degrees of freedom and how multiple motion drivers bring $\text{DOF}$ to $0$.
- The crucial difference in `msim` between **absolute world-angle drivers** ($\phi_k(t)$ measured in the ground frame) and relative joint angles ($\phi_2 - \phi_1$).
- Why uniform zero-gravity rigid rotation requires zero driver torque (`driver_effort ≈ 0`) while still generating non-zero radial centripetal forces in the revolute joints.

> **Theory cross-reference:** See [Lecture 2: Planar Kinematic Constraints](../../../technical/msim-core/02-planar-constraints.md) and [Lecture 4: Kinematic Analysis & Inverse Dynamics](../../../technical/msim-core/04-kinematic-analysis.md).

---

## 2. Model Anatomy (Bodies, Attachment Points & Joints)

### Mechanism Topology

```mermaid
flowchart LR
    G["ground (fixed)"]
    L1["link1 (COM at r = 0.5 m)"]
    L2["link2 (COM at r = 1.5 m)"]
    D1["drv1: phi = 3.14*t"]
    D2["drv2: phi = 3.14*t"]

    G -- "jnt1 (Revolute, 2 eq)" --> L1
    L1 -- "jnt2 (Revolute, 2 eq)" --> L2
    D1 -. "1 driver eq" .-> L1
    D2 -. "1 driver eq" .-> L2
```

### Bodies

| Body | Ground | Mass $m$ (kg) | Planar Inertia $I_{zz}$ (kg·m²) | Initial Position $[x, y, z]$ (m) | Initial Angle $\phi$ | Initial Velocity $\mathbf{v}$ / $\omega$ | Gravity | Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | 1.0 | 1.0 | $[0, 0, 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0}$ / $0$ | Yes | `meshes/doublepend/ground.glb` |
| `link1` | No | 1.0 | 0.001 | $[0.5, 0, 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0}$ / $0$ | No | `meshes/doublepend/link1.glb` |
| `link2` | No | 1.0 | 0.001 | $[1.5, 0, 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0}$ / $0$ | No | `meshes/doublepend/link2.glb` |

> **Geometry note:** `jnt2` attaches at `pi = [0, 0, 0]` on `link1` (at `link1`'s center of mass, $r_1 = 0.5\text{ m}$ from the origin) and at `pj = [-1, 0, 0]` on `link2`. Consequently, the distance from `jnt1` to `jnt2` is $L_{12} = 0.5\text{ m}$, and the distance from `jnt2` to `link2`'s COM is $d_2 = 1.0\text{ m}$, placing `link2`'s COM at $r_2 = 0.5 + 1.0 = 1.5\text{ m}$ along $+x$ at $t = 0$.

### Attachment Points

None (`0` attachment points, `0` POIs).

### Joints

| Joint | Type | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{q}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | $\mathbf{q}_j$ (local $j$) | Constraints Removed |
|---|---|---|---|---|---|---|---|---|
| `jnt1` | `revolute` | `ground` | `link1` | $[0, 0, 0]$ | $[0, 0, 0]$ | $[-0.5, 0, 0]$ | $[0, 0, 0]$ | 2 |
| `jnt2` | `revolute` | `link1` | `link2` | $[0, 0, 0]$ | $[0, 0, 0]$ | $[-1, 0, 0]$ | $[0, 0, 0]$ | 2 |

### Grübler–Kutzbach DOF Accounting (`sim.validate`)

$$
\begin{aligned}
n_{\text{coord}} &= 3 \times 3 = 9, \\
n_{\text{constr}} &= \underbrace{3}_{\text{ground}} + \underbrace{2 \times 2}_{\text{2 revolutes}} + \underbrace{2}_{\text{drv1, drv2}} = 9, \\
\text{DOF} &= 9 - 9 = 0.
\end{aligned}
$$

Verified initial errors: `initial_constraint_error = 0`, `initial_velocity_error = 4.4409e-16`.

---

## 3. Forces, Drivers, Parameters & Control/Analysis Elements

- **Motion Drivers (2):**

  | Name | Target Body | Coordinate | Expression |
  |---|---|---|---|
  | `drv1` | `link1` | `phi` | `3.14*t` |
  | `drv2` | `link2` | `phi` | `3.14*t` |

- **Force Elements / Spring-Dampers / Colliders:** None (`0`).
- **User Parameters / Bindings / Signal Blocks / Plots / States:** None (`0`).

---

## 4. Governing Equations & Mechanics

For general absolute link angles $\phi_1(t)$ and $\phi_2(t)$, the two revolute joints enforce the forward kinematics:

$$
\mathbf{r}_1(t) = \begin{bmatrix} r_1 \cos\phi_1(t) \\ r_1 \sin\phi_1(t) \end{bmatrix}, \qquad
\mathbf{r}_2(t) = \mathbf{r}_1(t) + \begin{bmatrix} d_2 \cos\phi_2(t) \\ d_2 \sin\phi_2(t) \end{bmatrix},
$$

with $r_1 = 0.5\text{ m}$ and $d_2 = 1.0\text{ m}$. Differentiating with respect to time gives the exact velocities:

$$
\dot{\mathbf{r}}_1 = \begin{bmatrix} -r_1\dot{\phi}_1\sin\phi_1 \\ r_1\dot{\phi}_1\cos\phi_1 \end{bmatrix}, \qquad
\dot{\mathbf{r}}_2 = \dot{\mathbf{r}}_1 + \begin{bmatrix} -d_2\dot{\phi}_2\sin\phi_2 \\ d_2\dot{\phi}_2\cos\phi_2 \end{bmatrix}.
$$

With the synchronized drivers $\phi_1(t) = \phi_2(t) = \omega t$ where $\omega = 3.14\text{ rad/s}$:

1. **Circular orbits:** `link1` orbits at radius $0.5\text{ m}$ with constant speed $v_1 = 0.5(3.14) = 1.57\text{ m/s}$, and `link2` orbits collinearly at radius $1.5\text{ m}$ with constant speed $v_2 = 1.5(3.14) = 4.71\text{ m/s}$.
2. **Exact constant kinetic energy:**
   $$
   T = \frac{1}{2}m_1 v_1^2 + \frac{1}{2}I_{zz,1}\omega^2 + \frac{1}{2}m_2 v_2^2 + \frac{1}{2}I_{zz,2}\omega^2 = \frac{1}{2}(1)(1.57^2 + 4.71^2) + (0.001)(3.14^2) = 12.3344\text{ J}.
   $$
3. **Zero driver torque & zero external work:** Because $\ddot{\phi}_1 = \ddot{\phi}_2 = 0$ and the relative angle $\phi_2 - \phi_1 \equiv 0$ never changes, both links experience purely centripetal accelerations directed along the rod toward the origin. All radial inertial loads are carried entirely by tension in `jnt1` and `jnt2`, leaving both driver torques $\tau_1 = \tau_2 = 0\text{ N}\cdot\text{m}$.
4. **End-of-run phase:** At $t = 4\text{ s}$, $\phi(4) = 3.14 \times 4 = 12.56\text{ rad}$, which is $4\pi - 0.00637\text{ rad}$ (just $0.365^\circ$ shy of two complete revolutions), giving $y_1(4) \approx -0.0032\text{ m}$ and $y_2(4) \approx -0.0096\text{ m}$.

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the model:** Choose **File → Open example... → Mechanism Models → Double Pendulum**, or run:
   ```bash
   msim-editor --open assets/examples/models/doublepend.msim
   ```
2. **Inspect drivers:** Select `drv1` and `drv2` in the **Scene** tree and verify both use `3.14*t` on coordinate `phi`.
3. **Run the simulation:** Press **F5** to complete 400 steps ($4.0\text{ s}$). Watch the two links sweep smoothly through nearly two counterclockwise revolutions.
4. **Verify exact analytics in Plots:**
   - Plot `link1.position.x` vs. `link1.position.y` and `link2.position.x` vs. `link2.position.y` as X-Y curves to see concentric circles of radii $0.5\text{ m}$ and $1.5\text{ m}$.
   - Plot `drv1.driver_effort.value` and `drv2.driver_effort.value` to verify machine-zero torques ($\sim 10^{-15}\text{ N}\cdot\text{m}$).

---

## 6. Verified Simulation Results

Headless verification (`msim-editor --headless`) completed **400 / 400 steps** ($4.0\text{ s}$, 401 samples, 103 recorded signals, 0 invalid samples) with machine-precision constraint residuals of $\max|\mathbf{\Phi}| = 1.1102 \times 10^{-16}$ and $\max|\dot{\mathbf{\Phi}}| = 4.4409 \times 10^{-16}$.

### Energy Summary (`analysis.energy`)

| Quantity | Start ($t = 0\text{ s}$) | End ($t = 4\text{ s}$) | Notes |
|---|---|---|---|
| Kinetic Energy (KE) | $12.3344\text{ J}$ | $12.3344\text{ J}$ | Exact match to analytical $12.3344\text{ J}$ |
| Potential / Elastic Energy | $0\text{ J}$ | $0\text{ J}$ | Zero gravity |
| External Work (Drivers) | $0\text{ J}$ | $1.5626 \times 10^{-16}\text{ J}$ | Zero tangential work (`balance_drift = 5.3291e-15 J`) |

### Key Verified Signals (`analysis.signal`)

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `link1.position.x` | m | 0.5000 | 0.5000 | $-0.5000$ | 0.5000 | 0.0010 | 0.3539 |
| `link1.position.y` | m | 0.0000 | $-0.0032$ | $-0.5000$ | 0.5000 | $-3.17 \times 10^{-6}$ | 0.3532 |
| `link1.velocity.y` | m/s | 1.5700 | 1.5700 | $-1.5700$ | 1.5700 | 0.0031 | 1.1113 |
| `link1.velocity.phi` | rad/s | 3.1400 | 3.1400 | 3.1400 | 3.1400 | 3.1400 | 3.1400 |
| `link2.position.x` | m | 1.5000 | 1.5000 | $-1.5000$ | 1.5000 | 0.0030 | 1.0617 |
| `link2.position.y` | m | 0.0000 | $-0.0096$ | $-1.5000$ | 1.5000 | $-9.50 \times 10^{-6}$ | 1.0596 |
| `link2.velocity.y` | m/s | 4.7100 | 4.7099 | $-4.7100$ | 4.7100 | 0.0094 | 3.3338 |
| `drv1.driver_effort.value` | N·m | 0.0000 | 0.0000 | $-1.78 \times 10^{-15}$ | $1.33 \times 10^{-15}$ | $-1.45 \times 10^{-17}$ | $4.17 \times 10^{-16}$ |
| `drv2.driver_effort.value` | N·m | 0.0000 | 0.0000 | $-2.66 \times 10^{-15}$ | $2.66 \times 10^{-15}$ | $-2.54 \times 10^{-17}$ | $7.04 \times 10^{-16}$ |

---

## 7. Experiments to Try

1. **Create an epitrochoid path with counter-rotation:** Change `drv2` to `-3.14*t` (or `6.28*t`), attach a **Point of Interest** with a **Trail** at `link2` local `[1, 0, 0]`, and run. Notice how non-zero relative angular velocity immediately produces nonzero oscillating driver efforts (`drv1.driver_effort.value`, `drv2.driver_effort.value`) due to Coriolis and centripetal coupling between the two links!
2. **Convert to a chaotic dynamic double pendulum:** Delete `drv1` and `drv2`, switch **Simulation Settings → Analysis Type** from `kinematic` to `dynamic`, enable a Gravity Force (`[0, -9.81, 0]`), and check `Use Gravity` on `link1` and `link2`. Validate that $\text{DOF} = 2$ and run to watch classic nonlinear chaotic swinging from the horizontal initial pose.
3. **Inspect exact $2\pi$ periodicity:** Replace `3.14*t` with `pi*t` in both drivers so $t = 4\text{ s}$ completes exactly two full revolutions ($4\pi\text{ rad}$), driving $y_1(4)$ and $y_2(4)$ from $-0.0032/-0.0096\text{ m}$ down to machine zero.

---

**Related Examples:** [Dynamic Pendulum](dynpend.md) · [Crank-Slider](crankslider.md) · [Constant-Speed Crank](../drivers/constant_speed_crank.md) · [Smooth Step Positioning](../drivers/smooth_step_positioning.md) · [Back to Catalog](../index.md)
