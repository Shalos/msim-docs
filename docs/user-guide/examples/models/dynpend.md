# Dynamic Pendulum

Single-link planar compound pendulum released from rest at the horizontal position under gravity, serving as the quintessential 1-DOF nonlinear dynamics and energy-conservation benchmark.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/models/dynpend.msim` |
| **Category** | Mechanism Models (`models`) |
| **Mode / Up-Axis** | Planar 2D / Y-up (motion in XY plane, rotation about Z) |
| **Analysis Type** | Dynamic (`dynamic`) |
| **Bodies / Joints / Forces** | 2 bodies (1 ground + 1 moving), 1 revolute joint, 1 gravity force |
| **Verified Constraints / DOF** | 6 coordinates, 5 constraint equations, **1 DOF** |
| **Duration / Step Size** | $t_{\text{end}} = 5.0\text{ s}$, $\Delta t = 0.01\text{ s}$ (500 steps) |
| **Gravity** | Gravity Force entity `gravity`: $[0, -9.81, 0]\text{ m/s}^2$ (`settings.gravity = [0, 0, 0]`) |
| **Solver & Stabilization** | Baumgarte enabled ($\alpha = 10$, $\beta = 10$), `kinematic_tolerance = 1e-4` |
| **Units** | MKS ($\text{m}$, $\text{s}$, $\text{N}$; angle display: degrees) |
| **Tags** | `planar`, `dynamic`, `revolute`, `gravity` |

---

## 1. Physical Overview & Learning Objectives

A planar rigid pendulum released from horizontal ($\theta_0 = 90^\circ$) is the clearest possible introduction to **constrained multibody dynamics**: instead of eliminating coordinates analytically into a single angle $\theta$, `msim-core` keeps all 3 Cartesian coordinates $(x, y, \phi)$ of the swinging body and enforces the revolute pin via 2 algebraic constraints and 2 Lagrange multipliers (the horizontal and vertical pin reaction forces).

Because the release angle is $90^\circ$, the small-angle approximation ($\sin\theta \approx \theta$) breaks down substantially—the true oscillation period is **18% longer** than the linearized value—yet both the exact peak angular speed and exact elliptic-integral period can be checked to 5 significant digits against the simulation output.

**What you will learn:**

- How a single planar revolute joint reduces a 3-DOF free rigid body to 1 rotational DOF using Cartesian coordinates and Lagrange multipliers.
- How parallel-axis inertia $I_O = I_{zz} + mL^2$ governs a physical (compound) pendulum.
- How to verify numerical integration accuracy via energy conservation ($\text{KE} + \text{PE} = 0\text{ J}$) and large-angle analytical bounds.

> **Theory cross-reference:** See [Lecture 2: Planar Kinematic Constraints](../../../technical/msim-core/02-planar-constraints.md) and [Lecture 5: Multibody Dynamics, Quasi-Velocities & Forces](../../../technical/msim-core/05-dynamics-and-forces.md).

---

## 2. Model Anatomy (Bodies, Attachment Points & Joints)

### Mechanism Topology

```mermaid
flowchart LR
    G["ground (fixed)"]
    L1["link1 (m = 5 kg, L = 1.0 m, Izz = 0.1 kg·m²)"]
    GR["gravity: [0, -9.81, 0]"]

    G -- "jnt1 (Revolute, 2 eq)" --> L1
    GR -. "weight = -49.05 N" .-> L1
```

### Bodies

| Body | Ground | Mass $m$ (kg) | Planar Inertia $I_{zz}$ (kg·m²) | Initial Position $[x, y, z]$ (m) | Initial Angle $\phi$ | Initial Velocity $\mathbf{v}$ / $\omega$ | Gravity | Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | 1.0 | 1.0 | $[0, 0, 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0}$ / $0$ | Yes | `meshes/dynpend/ground.glb` |
| `link1` | No | 5.0 | 0.1 | $[1, 0, 0]$ | $-1.5708\text{ rad}$ ($-90^\circ$) | $\mathbf{0}$ / $0$ | Yes | `meshes/dynpend/link1.glb` |

> **Frame orientation check:** The revolute pin `jnt1` sits at local $\mathbf{p}_j = [0, -1, 0]$ on `link1`. Rotating $[0, -1]^T$ by $\phi(0) = -\pi/2$ maps it to $[-1, 0]^T$ in world coordinates, so the joint location in world space is $[1, 0]^T + [-1, 0]^T = [0, 0]^T$, matching `ground`'s origin (`pi = [0, 0, 0]`). Thus the COM is $L = 1.0\text{ m}$ horizontally to the right ($+x$) at $t = 0$, swings down through bottom dead center at $\phi = -\pi$ ($-180^\circ$, COM at $(0, -1)$), and reaches its opposite horizontal peak at $\phi = -3\pi/2 = -4.7124\text{ rad}$ ($-270^\circ$, COM at $(-1, 0)$).

### Attachment Points

None (`0` attachment points, `0` POIs).

### Joints

| Joint | Type | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{q}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | $\mathbf{q}_j$ (local $j$) | Constraints Removed |
|---|---|---|---|---|---|---|---|---|
| `jnt1` | `revolute` | `ground` | `link1` | $[0, 0, 0]$ | $[0, 0, 0]$ | $[0, -1, 0]$ | $[0, 0, 0]$ | 2 |

### Grübler–Kutzbach DOF Accounting (`sim.validate`)

$$
\begin{aligned}
n_{\text{coord}} &= 2 \times 3 = 6, \\
n_{\text{constr}} &= \underbrace{3}_{\text{ground}} + \underbrace{2}_{\text{jnt1}} = 5, \\
\text{DOF} &= 6 - 5 = 1.
\end{aligned}
$$

Verified initial errors: `initial_constraint_error = 6.1232e-17`, `initial_velocity_error = 0`.

---

## 3. Forces, Drivers, Parameters & Control/Analysis Elements

- **Force Elements (1):**
  - `gravity`: type `gravity`, enabled, acceleration $\mathbf{g} = [0, -9.81, 0]\text{ m/s}^2$.
- **Motion Drivers / Spring-Dampers / Colliders / Parameters / Signal Blocks:** None (`0`).

---

## 4. Governing Equations & Mechanics

Define the angle $\theta(t)$ measured from the downward vertical ($\theta = \phi + \pi$, so $\theta(0) = +\pi/2$). By the parallel-axis theorem, the rotational inertia of `link1` about the ground pivot $O$ is:

$$
I_O = I_{zz} + m L^2 = 0.1 + 5.0(1.0)^2 = 5.1\text{ kg}\cdot\text{m}^2.
$$

The reduced equation of motion for this compound pendulum is:

$$
I_O \ddot{\theta} + m g L \sin\theta = 0 \quad \Longrightarrow \quad \ddot{\theta} + \omega_0^2 \sin\theta = 0, \qquad \omega_0 = \sqrt{\frac{m g L}{I_O}} = \sqrt{\frac{49.05}{5.1}} \approx 3.1012\text{ rad/s}.
$$

### Exact Large-Amplitude Analytical Benchmarks

1. **Peak angular & linear speed at bottom dead center ($\theta = 0$, $y = -1\text{ m}$):**
   By conservation of energy ($T + V = 0$):
   $$
   \frac{1}{2} I_O \omega_{\max}^2 = m g L \quad \Longrightarrow \quad \omega_{\max} = \sqrt{\frac{2 m g L}{I_O}} = \sqrt{\frac{98.1}{5.1}} \approx 4.3858\text{ rad/s}.
   $$
   Since $L = 1.0\text{ m}$, the peak horizontal COM speed at bottom dead center is identically $v_{x,\max} = L\omega_{\max} = 4.3858\text{ m/s}$.
2. **Exact nonlinear period vs. small-angle period:**
   - Small-angle linearized period: $T_0 = 2\pi / \omega_0 \approx 2.0260\text{ s}$.
   - Exact period for release from $\theta_0 = \pi/2$ using the complete elliptic integral of the first kind $K(k)$ with modulus $k = \sin(\theta_0/2) = 1/\sqrt{2}$ ($K(1/\sqrt{2}) \approx 1.854075$):
     $$
     T_{\text{exact}} = \frac{4}{\omega_0}\, K\!\left(\frac{1}{\sqrt{2}}\right) \approx 2.3914\text{ s}.
     $$
   Over the $5.0\text{ s}$ simulation ($5.0 / 2.3914 \approx 2.091$ full oscillations), the pendulum completes two full swings and begins its third downward stroke, ending at $\phi(5) = -1.7973\text{ rad}$ ($y = -0.2245\text{ m}$).
3. **Peak pin tension at bottom dead center:**
   At $\theta = 0$, the vertical revolute reaction must balance both weight and centripetal acceleration:
   $$
   R_{y,\max} = m g + m L \omega_{\max}^2 = 49.05 + 5(1.0)(19.235) \approx 145.2\text{ N} \quad (\approx 2.96\,mg).
   $$

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the model:** Choose **File → Open example... → Mechanism Models → Dynamic Pendulum**, or run:
   ```bash
   msim-editor --open assets/examples/models/dynpend.msim
   ```
2. **Inspect body properties:** Click `link1` in the **Scene** tree to review $m = 5\text{ kg}$, $I_{zz} = 0.1\text{ kg}\cdot\text{m}^2$, initial position $[1, 0, 0]$, and angle $-90^\circ$.
3. **Run the simulation:** Press **F5** to simulate $5.0\text{ s}$ (500 steps).
4. **Verify analytical predictions in Plots:**
   - Plot `link1.velocity.phi` and confirm peak values of $\pm 4.3858\text{ rad/s}$ and peak-to-peak period $T \approx 2.391\text{ s}$.
   - Plot `link1.position.phi` vs. `link1.velocity.phi` (X-Y mode) to see a closed, undamped nonlinear pendulum orbit (slightly pinched relative to a pure ellipse due to the $90^\circ$ release).
   - Inspect **Energy** (`KE`, `PE`, `Mechanical`) to confirm total mechanical energy stays fixed at $0\text{ J}$ to within $10^{-7}\text{ J}$.

---

## 6. Verified Simulation Results

Headless verification (`msim-editor --headless`) completed **500 / 500 steps** ($5.0\text{ s}$, 501 samples, 62 recorded signals, 0 invalid samples) with final-step constraint residuals of $\max|\mathbf{\Phi}| = 7.7758 \times 10^{-12}$ and $\max|\dot{\mathbf{\Phi}}| = 1.2222 \times 10^{-10}$.

### Energy Summary (`analysis.energy`)

| Quantity | Start ($t = 0\text{ s}$) | End ($t = 5\text{ s}$) | Notes |
|---|---|---|---|
| Kinetic Energy (KE) | $0.0000\text{ J}$ | $11.0131\text{ J}$ | Exchanges up to $49.05\text{ J}$ at bottom dead center |
| Potential Energy (PE) | $0.0000\text{ J}$ | $-11.0131\text{ J}$ | Reference $y = 0$ at pivot height |
| Total Mechanical Energy | $0.0000\text{ J}$ | $2.4683 \times 10^{-9}\text{ J}$ | Conserved to `balance_drift = 7.1121e-08 J` |

### Key Verified Signals (`analysis.signal`)

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `link1.position.x` | m | 1.0000 | 0.9745 | $-1.0000$ | 1.0000 | 0.0451 | 0.8254 |
| `link1.position.y` | m | 0.0000 | $-0.2245$ | $-1.0000$ | 0.0000 | $-0.4397$ | 0.5645 |
| `link1.position.phi` | rad | $-1.5708$ | $-1.7973$ | $-4.7123$ | $-1.5708$ | $-3.0739$ | 3.2801 |
| `link1.velocity.x` | m/s | 0.0000 | $-0.4666$ | $-4.3858$ | 4.3850 | $-0.0056$ | 2.2441 |
| `link1.velocity.y` | m/s | 0.0000 | $-2.0251$ | $-2.7210$ | 2.7209 | $-0.0468$ | 1.8498 |
| `link1.velocity.phi` | rad/s | 0.0000 | $-2.0782$ | $-4.3858$ | 4.3855 | $-0.0473$ | 2.9083 |

---

## 7. Experiments to Try

1. **Trigger continuous over-the-top rotation (separatrix crossing):** Give `link1` an initial angular velocity $\omega_z = 4.5\text{ rad/s}$ and consistent COM velocity $v_y = 4.5\text{ m/s}$ (exceeding the separatrix threshold $\omega_{\text{sep}} = \sqrt{2mgL/I_O} \approx 4.386\text{ rad/s}$), then watch the pendulum transition from libration (swinging) to continuous whirling!
2. **Test the effect of rotational inertia $I_{zz}$:** Increase `link1`'s $I_{zz}$ from $0.1$ to $5.0\text{ kg}\cdot\text{m}^2$ (nearly doubling $I_O$ from $5.1$ to $10.0\text{ kg}\cdot\text{m}^2$) and verify that the period stretches by $\sqrt{10.0/5.1} \approx 1.40\times$ while $\omega_{\max}$ drops to $\approx 3.13\text{ rad/s}$.
3. **Compare small-angle vs. large-angle period:** Move `link1` to a $10^\circ$ release pose ($x = \sin 10^\circ \approx 0.1736\text{ m}$, $y = -\cos 10^\circ \approx -0.9848\text{ m}$, $\phi = -170^\circ$) and confirm that the period drops from $2.391\text{ s}$ to within $0.2\%$ of the linearized period $2.026\text{ s}$.

---

**Related Examples:** [Revolute Joint](../joints/revolute_joint.md) · [Spatial Pendulum](spatial_pendulum.md) · [2D Spring Pendulum](spring_pendulum2d.md) · [Phase Portrait & Saved Plots](../diagrams/phase_portrait_and_plots.md) · [Back to Catalog](../index.md)
