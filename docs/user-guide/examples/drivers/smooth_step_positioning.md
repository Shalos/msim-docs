# Smooth Step Positioning

| Property | Value |
|---|---|
| **Example File** | `msim-gui/assets/examples/drivers/smooth_step_positioning.msim` |
| **Category** | Motion Drivers (`drivers`) |
| **Mode & Up-Axis** | Planar (2D XY, Z out-of-plane), Y-up |
| **Analysis Type** | Dynamic (0-DOF inverse dynamics via Lagrange multiplier) |
| **Verified Topology** | 2 bodies (`ground`, `robot_arm`), 1 revolute joint, 1 gravity force, 1 driver, 6 coordinates, 6 constraints, **0 DOF** |
| **Duration & Step Size** | $t_{\text{end}} = 3.5\text{ s}$, $\Delta t = 0.01\text{ s}$ (350 steps, 351 samples) |
| **Gravity** | Active via `gravity` Force entity: $\mathbf{g} = [0,\; -9.81,\; 0]\text{ m/s}^2$ |
| **Units & Display** | MKS (`m`, `s`, `N`; angles displayed in `degrees`) |
| **Key Features** | Smooth rational S-curve `(pi/2)*(t^3 / (t^3 + 0.5))`, dynamic driver effort torque under gravity, work-energy balance |

---

## 1. Physical Overview & Engineering Objectives

In robotics and industrial automation, commanding a sudden step in joint angle produces infinite acceleration and destructive torque spikes. **Smooth Step Positioning** lifts a $2\text{ kg}$ planar robotic arm from hanging straight down ($\phi = 0^\circ$) toward a horizontal pose ($\phi \to 90^\circ$) under gravity using a $C^\infty$-smooth S-curve motion profile.

Because the model runs in **dynamic** analysis mode with **0 DOF**, the DAE solver integrates the constrained equations of motion while simultaneously solving for the exact joint reaction forces and the **driver effort torque** needed to overcome both rotational inertia and gravity at every instant.

This example teaches:

1. **Zero-DOF Dynamic (Inverse-Dynamic) Analysis:** How `analysis = dynamic` combines a prescribed motion driver with gravitational loading to compute real actuator torque profiles (`position_profile.driver_effort.value`) and mechanical work (`External Work`).
2. **Jerk-Smooth Trajectory Design:** Why the cubic rational transition $\frac{t^3}{t^3 + c}$ starts cleanly from rest with $\phi(0) = \dot{\phi}(0) = \ddot{\phi}(0) = 0$ (zero initial constraint error and zero initial velocity jump).
3. **Separating Inertial vs. Static-Holding Torque:** Seeing how dynamic acceleration torque dominates early in the lift while gravitational holding torque $m g l \sin\phi$ dominates as the arm approaches horizontal.

For the underlying DAE formulation and Lagrange multiplier recovery, see [Dynamics & Forces](../../../technical/msim-core/05-dynamics-and-forces.md) and [DAE Solvers & Stabilization](../../../technical/msim-core/06-dae-solvers-and-stabilization.md).

---

## 2. Mechanical Plant Anatomy

### Rigid Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Angle $\phi$ | Initial Velocity ($\mathbf{v}$, $\boldsymbol{\omega}$) | Gravity Enabled | Visual Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | $1.0$ | $[1.0,\; 1.0,\; 1.0]$ | $[0,\; 0,\; 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0},\; \mathbf{0}$ | Yes | `meshes/clevis_pedestal.glb` |
| `robot_arm` | No | $2.0$ | $[1.0,\; 1.0,\; 0.2]$ | $[0,\; -0.5,\; 0]$ | $0\text{ rad}$ ($0^\circ$) | $\mathbf{0},\; \mathbf{0}$ | Yes | `meshes/pendulum_arm_1m.glb` |

> **Pivot Inertia:** With CG located $l = 0.5\text{ m}$ below the shoulder pivot, the arm's effective moment of inertia about `shoulder_pivot` is:
> $$I_O = I_{zz} + m l^2 = 0.2 + 2.0(0.5)^2 = 0.70\text{ kg}\cdot\text{m}^2$$

### Kinematic Joints & Force Elements

| Entity | Category | Type | Connection / Parameters |
|---|---|---|---|
| `shoulder_pivot` | Joint | `revolute` | `ground` at $\mathbf{p}_i = [0, 0, 0]$ $\leftrightarrow$ `robot_arm` at $\mathbf{p}_j = [0, 0.5, 0]$ |
| `gravity` | Force | `gravity` | Enabled; uniform acceleration $\mathbf{g} = [0, -9.81, 0]\text{ m/s}^2$ (`settings.gravity = [0, 0, 0]`) |

### Degree-of-Freedom Accounting (`sim.validate`)

| Quantity | Count | Details |
|---|---|---|
| Generalized coordinates $n_c$ | $6$ | $2\text{ bodies} \times 3\text{ planar coordinates } (x, y, \phi)$ |
| Ground constraints | $3$ | Fixes `ground` |
| Joint constraints | $2$ | `shoulder_pivot` revolute joint |
| Driver constraints | $1$ | `position_profile` prescribes `robot_arm.phi` |
| **Total constraints $m$** | **$6$** | $3 + 2 + 1 = 6$ |
| **Net DOF ($n_c - m$)** | **$0$** | Motion fully prescribed; dynamic solver computes required reaction & driver forces |

---

## 3. Motion Profile & Inverse-Dynamic Effort

### Motion Driver Specification

| Driver Name | Target Body | Driven Coordinate | Symbolic Expression |
|---|---|---|---|
| `position_profile` | `robot_arm` | `phi` | `(pi/2)*(t^3 / (t^3 + 0.5))` |

Let $c = 0.5\text{ s}^3$. The prescribed angle and its exact analytical first and second time derivatives are:

$$
\phi_d(t) = \frac{\pi}{2}\,\frac{t^3}{t^3 + c}
$$

$$
\dot{\phi}_d(t) = \frac{\pi}{2}\,\frac{3 c\, t^2}{(t^3 + c)^2} = \frac{3\pi\, t^2}{4(t^3 + 0.5)^2}
$$

$$
\ddot{\phi}_d(t) = \frac{\pi}{2}\,\frac{6 c\, t\,(c - 2t^3)}{(t^3 + c)^3} = \frac{3\pi\, t\,(0.5 - 2t^3)}{2(t^3 + 0.5)^3}
$$

Key kinematic milestones of this profile:

- **Smooth start ($t = 0$):** $\phi_d(0) = 0$, $\dot{\phi}_d(0) = 0$, $\ddot{\phi}_d(0) = 0$ — zero position jump, zero velocity impulse, and zero initial torque spike!
- **Peak angular speed:** Occurs where $\ddot{\phi}_d(t) = 0$, i.e., $t_{\text{peak}} = (c/2)^{1/3} = 0.25^{1/3} \approx 0.6300\text{ s}$, yielding:
  $$\dot{\phi}_{\max} = \frac{3\pi (0.25)^{2/3}}{4(0.75)^2} \approx 1.6623\text{ rad/s}$$
- **End of run ($t = 3.5\text{ s}$):** $\phi_d(3.5) = \frac{\pi}{2}\frac{42.875}{43.375} \approx 1.5527\text{ rad}$ ($88.96^\circ$), asymptotic to $\pi/2 = 90^\circ$ as $t \to \infty$.

### Kinematic vs. Dynamic Effort Comparison

Unlike a kinematic-only study with gravity disabled, running this model in `dynamic` mode with gravity active integrates the full DAE system with Baumgarte stabilization ($\alpha = 10$, $\beta = 10$). The signal `position_profile.driver_effort.value` reports the negated Lagrange multiplier $\tau_{\text{drv}} = -\lambda_{\text{drv}}$ corresponding to the shoulder motor torque required to execute $\phi_d(t)$ against both arm inertia and gravity, while `analysis.energy` accumulates the motor's mechanical work in `External Work`.

---

## 4. Governing Equations

In generalized planar coordinates, the constrained dynamic equations of motion are:

$$
\begin{bmatrix} \mathbf{M} & \mathbf{\Phi}_{\mathbf{q}}^T \\ \mathbf{\Phi}_{\mathbf{q}} & \mathbf{0} \end{bmatrix} \begin{bmatrix} \ddot{\mathbf{q}} \\ \boldsymbol{\lambda} \end{bmatrix} = \begin{bmatrix} \mathbf{Q}_e \\ \boldsymbol{\gamma} - 2\alpha\dot{\mathbf{\Phi}} - \beta^2\mathbf{\Phi} \end{bmatrix}
$$

Eliminating the revolute joint constraints reduces the rotational equation of motion about `shoulder_pivot` to the exact single-axis inverse-dynamics relation:

$$
\tau_{\text{drv}}(t) = I_O\,\ddot{\phi}_d(t) + m g l \sin\phi_d(t)
$$

with $I_O = 0.70\text{ kg}\cdot\text{m}^2$ and peak static gravity torque $m g l = 2.0 \times 9.81 \times 0.5 = 9.81\text{ N}\cdot\text{m}$.

Evaluating at $t = 3.5\text{ s}$ ($\phi_d = 1.5527\text{ rad}$, $\ddot{\phi}_d = -0.01723\text{ rad/s}^2$):

$$
\tau_{\text{drv}}(3.5) = 0.70(-0.01723) + 9.81\sin(1.5527) = -0.0121 + 9.8084 = 9.7963\text{ N}\cdot\text{m}
$$

By the work-energy theorem, the net mechanical work supplied by the driver equals the rise in total mechanical energy:

$$
W_{\text{ext}} = \int_0^{t_{\text{end}}} \tau_{\text{drv}}(t)\,\dot{\phi}_d(t)\,dt = \Delta T + \Delta V = \left[T(t_{\text{end}}) + m g y(t_{\text{end}})\right] - \left[0 + m g (-l)\right]
$$

At $t = 3.5\text{ s}$, $\Delta V = -0.1776 - (-9.81) = 9.6324\text{ J}$ and $\Delta T = 8.24 \times 10^{-5}\text{ J}$, so $W_{\text{ext}} = 9.6325\text{ J}$.

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Example:** Choose **File > Examples > Drivers > Smooth Step Positioning** (`drivers/smooth_step_positioning.msim`).
2. **Verify Dynamic Mode & Gravity:**
   - Open **Simulation Settings** and note `analysis = dynamic`, `step_size = 0.01 s`, `end_time = 3.5 s`, Baumgarte `alpha = 10`, `beta = 10`.
   - Select `gravity` in the **Model** tree to verify `[0, -9.81, 0]`.
3. **Inspect the Motion Profile:** Select `position_profile` and inspect its expression `(pi/2)*(t^3 / (t^3 + 0.5))`.
4. **Validate & Run:** Click **Validate** (confirm **0 DOF** and `initial_constraint_error = 0`) and press **Play** (`Space`). Watch the arm lift smoothly from vertical down to nearly horizontal.
5. **Inspect Effort & Energy:**
   - Plot `robot_arm.position.phi` vs. `position_profile.driver_target.value` (exact tracking).
   - Plot `robot_arm.velocity.phi` to observe the bell-shaped velocity pulse peaking at $1.6623\text{ rad/s}$ near $t = 0.63\text{ s}$.
   - Plot `position_profile.driver_effort.value` to inspect the smooth torque ramp rising to $9.7963\text{ N}\cdot\text{m}$ as gravity takes over.
   - Check **Analysis > Energy** to verify that `External Work` ($9.6325\text{ J}$) matches the arm's gain in potential + kinetic energy.

---

## 6. Verified Simulation Results

Verified via headless execution (`msim-editor --headless`) with `dt = 0.01 s`, `end_time = 3.5 s`, Baumgarte `alpha = 10`, `beta = 10`:

- **Run Status:** `finished`, `350 / 350` steps (`351` samples, `0` invalid samples, `69` signals recorded).
- **Final-Step Max Constraint Residual:** position $= 1.2212 \times 10^{-14}$, velocity $= 2.9348 \times 10^{-13}$.
- **Energy Summary:**
  - Kinetic Energy: $0 \to 8.2377 \times 10^{-5}\text{ J}$
  - Potential Energy: $-9.81 \to -0.1776\text{ J}$
  - Total Mechanical Energy: $-9.81 \to -0.1775\text{ J}$
  - External Work (by driver): $0 \to 9.6325\text{ J}$
  - Energy Balance Drift: $0.000205\text{ J}$

| Signal | Unit | Start | End ($t = 3.5\text{ s}$) | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `robot_arm.position.x` | `length` (m) | $0$ | $0.4999$ | $0$ | $0.4999$ | $0.4028$ | $0.4350$ |
| `robot_arm.position.y` | `length` (m) | $-0.5$ | $-0.0091$ | $-0.5$ | $-0.0091$ | $-0.1666$ | $0.2466$ |
| `robot_arm.position.phi` | `angle` (rad) | $0$ | $1.5527$ | $0$ | $1.5527$ | $1.1481$ | $1.2620$ |
| `robot_arm.velocity.x` | `velocity` (m/s) | $0$ | $0.0001$ | $0$ | $0.7429$ | $0.1424$ | $0.2687$ |
| `robot_arm.velocity.y` | `velocity` (m/s) | $0$ | $0.0077$ | $0$ | $0.5259$ | $0.1399$ | $0.2163$ |
| `robot_arm.velocity.phi` | `angular_velocity` (rad/s) | $0$ | $0.0153$ | $0$ | $1.6623$ | $0.4424$ | $0.6899$ |
| `position_profile.driver_target.value` | `angle` (rad) | $0$ | $1.5527$ | $0$ | $1.5527$ | $1.1481$ | $1.2620$ |
| `position_profile.driver_effort.value` | `torque` ($\text{N}\cdot\text{m}$) | $0$ | $9.7963$ | $0$ | $9.7963$ | $7.9065$ | $8.3131$ |

---

## 7. Experiments to Try

1. **Aggressive Slew Speed (Inertial Torque Spike):** Change the denominator constant `0.5` in `position_profile` to `0.05` (`(pi/2)*(t^3 / (t^3 + 0.05))`). Re-run and inspect `driver_effort.value`—a sharp inertial torque overshoot appears above $9.81\text{ N}\cdot\text{m}$ during the rapid early acceleration before settling back to the $9.81\text{ N}\cdot\text{m}$ gravity holding torque.
2. **Lift Past Horizontal to Overhead ($180^\circ$):** Change `pi/2` to `pi` (`pi*(t^3 / (t^3 + 0.5))`). Watch `driver_effort.value` climb to its gravity peak near $\phi = 90^\circ$ and then drop back toward $0\text{ N}\cdot\text{m}$ as the arm approaches vertical overhead ($\sin\pi = 0$), while `External Work` doubles to $\approx 19.62\text{ J}$.
3. **Parameterize Payload Mass:** Add a user parameter `m_arm = 2.0` in **Model > Parameters**, bind `robot_arm.mass` to `m_arm` in the Diagram, and sweep `m_arm` from `1.0` to `4.0 kg` to quantify how motor torque and total lifting work scale with payload.
