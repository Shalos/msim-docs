# Constant-Speed Crank

| Property | Value |
|---|---|
| **Example File** | `msim-gui/assets/examples/drivers/constant_speed_crank.msim` |
| **Category** | Motion Drivers (`drivers`) |
| **Mode & Up-Axis** | Planar (2D XY, Z out-of-plane), Y-up |
| **Analysis Type** | Kinematic |
| **Verified Topology** | 2 bodies (`ground`, `crank`), 1 revolute joint, 1 driver, 6 coordinates, 6 constraints, **0 DOF** |
| **Duration & Step Size** | $t_{\text{end}} = 3.5\text{ s}$, $\Delta t = 0.01\text{ s}$ (350 steps, 351 samples) |
| **Gravity** | Disabled (`settings.gravity = [0, 0, 0]`, `crank.gravity = false`) |
| **Units & Display** | MKS (`m`, `s`, `N`; angles displayed in `degrees`) |
| **Key Features** | Symbolic motion driver (`omega*t`), user parameter (`omega`), kinematic 0-DOF validation |

---

## 1. Physical Overview & Engineering Objectives

The **Constant-Speed Crank** is the foundational motion-driver example in `msim-gui`. A rigid crank link rotates at a constant angular velocity $\omega$ around a fixed clevis pedestal in the horizontal/vertical $XY$ plane, without gravity or external loads.

This example teaches three core workflows:

1. **Zero-DOF Kinematic Formulation:** Combining a planar revolute joint (2 constraints) and a rotational motion driver (1 constraint) with a grounded pedestal (3 constraints) completely determines all 6 planar coordinates of the 2-body system ($\text{DOF} = 0$).
2. **Parameterized Driver Expressions:** Rather than hard-coding `4*t` into the driver, the expression `omega*t` references a document-level user parameter (`omega = 4`) that you can edit in **Model > Parameters** or sweep programmatically.
3. **Analytic Verification of Kinematic Outputs:** Because circular motion at constant angular speed has an exact closed-form trajectory, velocity, kinetic energy, and inverse-dynamic torque, you can verify every plotted curve directly against hand calculations.

For background on building bodies, joints, and user parameters, see [Modeling Basics](../../modeling-basics.md) and [Node Diagram & Signal Blocks](../../diagram-and-blocks.md). For the underlying Newton–Raphson kinematic solver and driver constraint Jacobian, see [Kinematic Analysis](../../../technical/msim-core/04-kinematic-analysis.md) and [Planar Constraints](../../../technical/msim-core/02-planar-constraints.md).

---

## 2. Mechanical Plant Anatomy

### Rigid Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Angle $\phi$ | Initial Velocity ($\mathbf{v}$, $\boldsymbol{\omega}$) | Gravity Enabled | Visual Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | $1.0$ | $[1.0,\; 1.0,\; 1.0]$ | $[0,\; 0,\; 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0},\; \mathbf{0}$ | Yes | `meshes/clevis_pedestal.glb` |
| `crank` | No | $1.0$ | $[1.0,\; 1.0,\; 0.02]$ | $[0.25,\; 0,\; 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0},\; \mathbf{0}$ | No | `meshes/crank_link_05m.glb` |

> **Geometry Note:** The crank center of mass lies $r = 0.25\text{ m}$ to the right of the origin along $+X$, placing the pivot at the local tail $(-0.25, 0)$ of the $0.5\text{ m}$ link. Only $I_{zz} = 0.02\text{ kg}\cdot\text{m}^2$ participates in planar motion.

### Kinematic Joints

| Name | Type | Body $i$ | Body $j$ | Local Point $\mathbf{p}_i$ (m) | Local Point $\mathbf{p}_j$ (m) | Constraints Removed |
|---|---|---|---|---|---|---|
| `crank_pivot` | `revolute` | `ground` | `crank` | $[0,\; 0,\; 0]$ | $[-0.25,\; 0,\; 0]$ | $2$ (planar translation) |

### Degree-of-Freedom Accounting (`sim.validate`)

| Quantity | Count | Details |
|---|---|---|
| Generalized coordinates $n_c$ | $6$ | $2\text{ bodies} \times 3\text{ planar coordinates } (x, y, \phi)$ |
| Ground constraints | $3$ | Fixes `ground` $(x_1, y_1, \phi_1) = (0, 0, 0)$ |
| Joint constraints | $2$ | `crank_pivot` revolute joint ($x_2 - r\cos\phi_2 = 0,\; y_2 - r\sin\phi_2 = 0$) |
| Driver constraints | $1$ | `speed_driver` prescribes $\phi_2(t)$ |
| **Total constraints $m$** | **$6$** | $3 + 2 + 1 = 6$ |
| **Net DOF ($n_c - m$)** | **$0$** | Exact kinematic closure; initial position & velocity errors $= 0$ |

---

## 3. Motion Profile & Parameterization

### User Parameters

| Parameter | Default Value | Units (implied) | Referenced By |
|---|---|---|---|
| `omega` | `4.0` | $\text{rad/s}$ | `speed_driver` expression (`omega*t`) |

No explicit field bindings are needed because `Driver.expression` resolves document parameters directly from `settings.parameters` at runtime.

### Motion Driver Specification

| Driver Name | Target Body | Driven Coordinate | Symbolic Expression | 1st Derivative $\dot{f}(t)$ | 2nd Derivative $\ddot{f}(t)$ |
|---|---|---|---|---|---|
| `speed_driver` | `crank` | `phi` | `omega*t` | $\omega = 4.0\text{ rad/s}$ | $0\text{ rad/s}^2$ |

`msim-core` differentiates the symbolic driver expression analytically to obtain both the velocity right-hand side $\boldsymbol{\nu}(t) = -\mathbf{\Phi}_t$ and the acceleration right-hand side $\boldsymbol{\gamma}(\mathbf{q}, \dot{\mathbf{q}}, t)$.

### Kinematic vs. Dynamic Driver Effort

Even though `analysis` is set to `kinematic`, the solver evaluates the reaction effort required to maintain the prescribed motion. Because this crank rotates at constant angular velocity ($\ddot{\phi} = 0$) with gravity disabled (`crank.gravity = false`), the net torque required about the pivot is identically zero ($\tau = 0\text{ N}\cdot\text{m}$) throughout the run—only radial centripetal reaction forces act through `crank_pivot`.

---

## 4. Governing Equations

Let the crank's planar generalized coordinates be $\mathbf{q}_2 = [x_2,\; y_2,\; \phi_2]^T$ with pivot-to-CG offset $r = 0.25\text{ m}$. Fixing `ground` at the origin, the three active kinematic constraint equations are:

$$
\mathbf{\Phi}(\mathbf{q}_2, t) = \begin{bmatrix} x_2 - r\cos\phi_2 \\ y_2 - r\sin\phi_2 \\ \phi_2 - \omega t \end{bmatrix} = \mathbf{0}
$$

The constraint Jacobian with respect to $\mathbf{q}_2$ is nonsingular for all angles $\phi_2$:

$$
\mathbf{\Phi}_{\mathbf{q}_2} = \begin{bmatrix} 1 & 0 & r\sin\phi_2 \\ 0 & 1 & -r\cos\phi_2 \\ 0 & 0 & 1 \end{bmatrix}, \qquad \det(\mathbf{\Phi}_{\mathbf{q}_2}) = 1
$$

Solving the position, velocity ($\mathbf{\Phi}_{\mathbf{q}_2}\dot{\mathbf{q}}_2 = -\mathbf{\Phi}_t$), and acceleration ($\mathbf{\Phi}_{\mathbf{q}_2}\ddot{\mathbf{q}}_2 = \boldsymbol{\gamma}$) equations yields the exact analytical trajectory:

$$
\phi_2(t) = \omega t, \qquad \dot{\phi}_2(t) = \omega, \qquad \ddot{\phi}_2(t) = 0
$$

$$
x_2(t) = r\cos(\omega t), \qquad y_2(t) = r\sin(\omega t)
$$

$$
\dot{x}_2(t) = -r\omega\sin(\omega t), \qquad \dot{y}_2(t) = r\omega\cos(\omega t)
$$

By the parallel-axis theorem, the crank's rotational inertia about the pivot is $I_O = I_{zz} + m r^2 = 0.02 + 1.0(0.25)^2 = 0.0825\text{ kg}\cdot\text{m}^2$, giving a constant kinetic energy and zero required driver torque:

$$
T = \frac{1}{2}m\left(\dot{x}_2^2 + \dot{y}_2^2\right) + \frac{1}{2}I_{zz}\dot{\phi}_2^2 = \frac{1}{2}I_O\omega^2 = \frac{1}{2}(0.0825)(4^2) = 0.66\text{ J}
$$

$$
\tau_{\text{drv}}(t) = I_O \ddot{\phi}_2(t) = 0\text{ N}\cdot\text{m}
$$

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Example:** Choose **File > Examples > Drivers > Constant-Speed Crank** (`drivers/constant_speed_crank.msim`).
2. **Inspect the Parameter:** In the **Model** tree, select **Parameters** (or open **Model > Parameters**) and verify `omega = 4.0`.
3. **Inspect the Driver:** Select `speed_driver` in the **Model** tree. In **Properties**, confirm **Target Body** is `crank`, **Coordinate** is `phi`, and **Expression** is `omega*t`.
4. **Inspect the Diagram:** Switch to the **Diagram** tab to see the minimal kinematic chain: `ground` (compact ground symbol) $\to$ `crank_pivot` $\to$ `crank` $\leftarrow$ `speed_driver`.
5. **Validate & Run:** Click **Validate** (confirm **0 DOF**, 0 errors, 0 warnings) and click **Play** (`Space`). The crank rotates counterclockwise at $4\text{ rad/s}$ ($\approx 229.2^\circ/\text{s}$), completing $14/(2\pi) \approx 2.228$ revolutions in $3.5\text{ s}$.
6. **Plot Signals:** Open the **Plot** panel and plot:
   - `crank.position.x` and `crank.position.y` (exact cosine and sine waves of amplitude $0.25\text{ m}$),
   - `crank.position.phi` vs. `speed_driver.driver_target.value` (overlapping straight line from $0$ to $14\text{ rad}$),
   - `crank.velocity.phi` (flat line at $4\text{ rad/s}$) and `speed_driver.driver_effort.value` (flat zero).

---

## 6. Verified Simulation Results

Verified via headless execution (`msim-editor --headless`) with `dt = 0.01 s`, `end_time = 3.5 s`, Baumgarte `alpha = 10`, `beta = 10`, `kinematic_tolerance = 1e-4`:

- **Run Status:** `finished`, `350 / 350` steps (`351` samples, `0` invalid samples, `69` signals recorded).
- **Final-Step Max Constraint Residual:** position $= 0$, velocity $= 0$.
- **Energy Summary:**
  - Kinetic Energy: $0.66 \to 0.66\text{ J}$ (matches exact analytical $\frac{1}{2}I_O\omega^2 = 0.66\text{ J}$)
  - Potential / Elastic / Dissipated / External Work: $0\text{ J}$
  - Energy Balance Drift: $1.1102 \times 10^{-16}\text{ J}$ (machine epsilon)

| Signal | Unit | Start | End ($t = 3.5\text{ s}$) | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `crank.position.x` | `length` (m) | $0.25$ | $0.0342$ | $-0.25$ | $0.25$ | $0.0180$ | $0.1776$ |
| `crank.position.y` | `length` (m) | $0$ | $0.2477$ | $-0.25$ | $0.25$ | $0.0157$ | $0.1759$ |
| `crank.position.phi` | `angle` (rad) | $0$ | $14.0$ | $0$ | $14.0$ | $7.0$ | $8.0887$ |
| `crank.velocity.x` | `velocity` (m/s) | $0$ | $-0.9906$ | $-0.9999$ | $1.0$ | $-0.0629$ | $0.7037$ |
| `crank.velocity.y` | `velocity` (m/s) | $1.0$ | $0.1367$ | $-0.9999$ | $1.0$ | $0.0722$ | $0.7105$ |
| `crank.velocity.phi` | `angular_velocity` (rad/s) | $4.0$ | $4.0$ | $4.0$ | $4.0$ | $4.0$ | $4.0$ |
| `speed_driver.driver_target.value` | `angle` (rad) | $0$ | $14.0$ | $0$ | $14.0$ | $7.0$ | $8.0887$ |
| `speed_driver.driver_effort.value` | `torque` ($\text{N}\cdot\text{m}$) | $0$ | $0$ | $0$ | $0$ | $0$ | $0$ |

> **Analytical Check:** At $t = 3.5\text{ s}$, $\phi = 14\text{ rad}$, $x = 0.25\cos(14) = 0.03418\text{ m}$, $y = 0.25\sin(14) = 0.24765\text{ m}$, and the tangential CG speed is $r\omega = 0.25 \times 4 = 1.0\text{ m/s}$—matching every simulated entry to four decimal places.

---

## 7. Experiments to Try

1. **Speed Sweep via User Parameters:** Change `omega` in **Model > Parameters** from `4.0` to `8.0` (doubling speed) or `-2.0` (reversing rotation). Re-run and verify that `crank.velocity.y` at $t = 0$ scales linearly to $r\omega$, while kinetic energy scales quadratically as $\omega^2$ ($4\times$ at $\omega = 8$).
2. **Add Angular Acceleration to Reveal Driver Torque:** Edit `speed_driver` **Expression** from `omega*t` to `0.5*omega*t^2` (constant angular acceleration $\alpha = \omega = 4\text{ rad/s}^2$). Re-run and plot `speed_driver.driver_effort.value`—it jumps from $0$ to a constant $I_O \alpha = 0.0825 \times 4 = 0.33\text{ N}\cdot\text{m}$.
3. **Add Gravity and Switch to Dynamic Analysis:** Switch **Simulation Settings > Analysis** to `dynamic`, enable `crank.gravity`, and add a Gravity force `[0, -9.81, 0]`. Re-run and plot `speed_driver.driver_effort.value`—you will see a sinusoidal gravity holding torque $\tau(t) = m g r \cos(\omega t) = 2.4525\cos(4t)\text{ N}\cdot\text{m}$ required to hold the crank at constant speed against its own weight.
