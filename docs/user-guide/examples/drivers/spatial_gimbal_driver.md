# Spatial Gimbal Driver

| Property | Value |
|---|---|
| **Example File** | `msim-gui/assets/examples/drivers/spatial_gimbal_driver.msim` |
| **Category** | Motion Drivers (`drivers`) |
| **Mode & Up-Axis** | Spatial (3D), Y-up |
| **Analysis Type** | Dynamic (0-DOF 3D inverse dynamics) |
| **Verified Topology** | 2 bodies (`ground`, `gimbal_rotor`), 1 spatial revolute joint, 1 gravity force, 1 Euler-parameter driver, 12 coordinates, 12 constraints, **0 DOF** |
| **Duration & Step Size** | $t_{\text{end}} = 4.0\text{ s}$, $\Delta t = 0.01\text{ s}$ (400 steps, 401 samples) |
| **Gravity** | Active via `gravity` Force entity: $\mathbf{g} = [0,\; -9.81,\; 0]\text{ m/s}^2$ |
| **Units & Display** | MKS (`m`, `s`, `N`; angles displayed in `degrees`) |
| **Key Features** | 3D Euler-parameter (`e1`) motion driver, unit-quaternion kinematics, generalized effort vs. physical torque |

---

## 1. Physical Overview & Engineering Objectives

In 3D spatial multibody dynamics, `msim-core` represents every rigid body's orientation with singularity-free **Euler parameters** (a unit quaternion $\mathbf{p} = [e_0, e_1, e_2, e_3]^T$) rather than Euler angles. The **Spatial Gimbal Driver** demonstrates how to drive a 3D revolute gimbal directly through one of its Euler parameter coordinates (`e1`) along a smooth oscillatory trajectory.

This example teaches:

1. **Euler-Parameter Kinematics ($e_1 = u_x\sin(\theta/2)$):** How to translate any desired physical rotation profile $\theta(t)$ about a known unit axis $\mathbf{u}$ into an exact Euler-parameter driver expression.
2. **Spatial 0-DOF Closure:** Combining a 3D ground constraint (6 equations), a 3D revolute joint (5 equations), and 1 Euler-parameter driver (1 equation) yields $12 - 12 = 0\text{ DOF}$ in `msim-core`'s 6-quasi-velocity-per-body spatial formulation (where $\dot{\mathbf{p}} = \frac{1}{2}\mathbf{L}^T\boldsymbol{\omega}'$ preserves unit quaternion norm kinematically without adding an explicit $\mathbf{p}^T\mathbf{p} - 1 = 0$ constraint row).
3. **Interpreting Generalized Euler-Parameter Effort:** Understanding why `gimbal_e1_drive.driver_effort.value` is a dimensionless generalized driver effort $Q_{e_1} = -\lambda_{e_1}$ conjugate to $e_1$ rather than physical torque in $\text{N}\cdot\text{m}$, and how to convert between them via $\tau_x = \frac{1}{2}e_0\,Q_{e_1} = -\frac{1}{2}e_0\,\lambda_{e_1}$.

For the full 3D quaternion kinematics and spatial revolute constraint equations, see [Rigid Body Kinematics](../../../technical/msim-core/01-rigid-body-kinematics.md) and [Spatial Constraints](../../../technical/msim-core/03-spatial-constraints.md).

---

## 2. Mechanical Plant Anatomy

### Rigid Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ ($\text{kg}\cdot\text{m}^2$) | Initial Pos $[x, y, z]$ (m) | Initial Orientation Quat $[e_0, e_1, e_2, e_3]$ | Initial Velocity ($\mathbf{v}$, $\boldsymbol{\omega}$) | Gravity Enabled | Visual Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | $1.0$ | $[1.0,\; 1.0,\; 1.0]$ | $[0,\; 0,\; 0]$ | $[1,\; 0,\; 0,\; 0]$ (identity) | $\mathbf{0},\; \mathbf{0}$ | Yes | `meshes/spatial_gimbal_base.glb` |
| `gimbal_rotor` | No | $1.2$ | $[0.04,\; 0.03,\; 0.05]$ | $[0,\; 0,\; 0]$ | $[1,\; 0,\; 0,\; 0]$ (identity) | $\mathbf{0},\; \mathbf{0}$ | Yes | `meshes/spatial_gimbal_rotor.glb` |

> **Balanced Rotor:** Because the rotor's center of mass coincides with the trunnion axis at $[0, 0, 0]$, gravity exerts zero moment on `gimbal_rotor` (potential energy remains identically $0\text{ J}$ throughout the run). Only the principal inertia about the $+X$ trunnion axis, $I_{xx} = 0.04\text{ kg}\cdot\text{m}^2$, resists rotation.

### Kinematic Joints & Force Elements

| Entity | Category | Type | Configuration |
|---|---|---|---|
| `trunnion_axis` | Joint | `revolute` (spatial) | `ground` $\leftrightarrow$ `gimbal_rotor`, $\mathbf{p}_i = \mathbf{p}_j = [0, 0, 0]$, axis $\mathbf{q}_i = \mathbf{q}_j = [1, 0, 0]$ ($+X$ axis) |
| `gravity` | Force | `gravity` | Enabled; $\mathbf{g} = [0, -9.81, 0]\text{ m/s}^2$ (`settings.gravity = [0, 0, 0]`) |

### Degree-of-Freedom Accounting (`sim.validate`)

| Quantity | Count | Details |
|---|---|---|
| Independent spatial coordinates | $12$ | $2\text{ bodies} \times 6\text{ spatial DOF}$ (3 translation + 3 independent orientation) |
| Ground constraints | $6$ | Fixes `ground` in 3D space |
| Joint constraints | $5$ | Spatial `trunnion_axis` revolute joint removes 3 translational + 2 rotational DOF |
| Driver constraints | $1$ | `gimbal_e1_drive` prescribes `gimbal_rotor.e1` |
| **Total constraints** | **$12$** | $6 + 5 + 1 = 12$ |
| **Net DOF** | **$0$** | Motion fully determined; dynamic solver computes generalized constraint forces |

*(Internally, `msim-core` stores 7 position coordinates $[x, y, z, e_0, e_1, e_2, e_3]^T$ and **6 body-frame quasi-velocities** $[\dot{x}, \dot{y}, \dot{z}, \omega'_x, \omega'_y, \omega'_z]^T$ per spatial body—with 6 columns per body in $\mathbf{C}_{\mathbf{q}}$—and integrates $\dot{\mathbf{p}} = \frac{1}{2}\mathbf{L}^T\boldsymbol{\omega}'$ directly so unit quaternion norm is preserved kinematically without adding an explicit $\mathbf{p}^T\mathbf{p} - 1 = 0$ constraint row.)*

---

## 3. Motion Profile & Euler-Parameter Kinematics

### Motion Driver Specification

| Driver Name | Target Body | Driven Coordinate | Symbolic Expression |
|---|---|---|---|
| `gimbal_e1_drive` | `gimbal_rotor` | `e1` | `sin(0.5*(0.75*(1 - cos(2.0*t))))` |

### Understanding $e_1 = u_x \sin(\theta/2)$

For a rigid body rotating by angle $\theta(t)$ about a fixed unit axis $\mathbf{u} = [u_x, u_y, u_z]^T$, its unit quaternion (Euler parameters) is:

$$
\mathbf{p}(t) = \begin{bmatrix} e_0 \\ e_1 \\ e_2 \\ e_3 \end{bmatrix} = \begin{bmatrix} \cos(\theta/2) \\ u_x \sin(\theta/2) \\ u_y \sin(\theta/2) \\ u_z \sin(\theta/2) \end{bmatrix}
$$

Because `trunnion_axis` aligns the rotation axis strictly along $+X$ ($\mathbf{u} = [1, 0, 0]^T$), we have $e_2(t) = e_3(t) = 0$, $e_0(t) = \cos(\theta(t)/2)$, and:

$$
e_1(t) = \sin\!\left(\frac{\theta(t)}{2}\right)
$$

Comparing directly against the driver expression reveals the underlying physical gimbal angle profile:

$$
\theta(t) = 0.75\left(1 - \cos(2.0\,t)\right) \in [0,\; 1.5]\text{ rad} \quad \left(0^\circ \text{ to } 85.94^\circ\right)
$$

### Analytical 1st & 2nd Derivatives

For the physical angle $\theta(t)$:

$$
\omega_x(t) = \dot{\theta}(t) = 1.5\sin(2t) \in [-1.5,\; +1.5]\text{ rad/s}, \qquad \alpha_x(t) = \ddot{\theta}(t) = 3.0\cos(2t) \in [-3.0,\; +3.0]\text{ rad/s}^2
$$

And for the driven Euler parameter $e_1(t) = \sin(\theta(t)/2)$:

$$
\dot{e}_1(t) = \frac{1}{2}\cos\!\left(\frac{\theta(t)}{2}\right)\dot{\theta}(t) = \frac{3}{4}\sin(2t)\cos\!\left(0.375(1 - \cos 2t)\right)
$$

$$
\ddot{e}_1(t) = \frac{1}{2}\cos\!\left(\frac{\theta(t)}{2}\right)\ddot{\theta}(t) - \frac{1}{4}\sin\!\left(\frac{\theta(t)}{2}\right)\dot{\theta}(t)^2
$$

Because $\theta(0) = 0$ and $\dot{\theta}(0) = 0$, both $e_1(0) = 0$ and $\dot{e}_1(0) = 0$, guaranteeing zero initial position and velocity constraint error. Moreover, because $|\theta(t)| \le 1.5\text{ rad} < \pi$, $\cos(\theta/2) \ge \cos(0.75) \approx 0.7317 > 0$ everywhere—keeping the driver Jacobian $\partial e_1/\partial\theta = \frac{1}{2}\cos(\theta/2)$ strictly bounded away from zero!

> **Caution on Driving Single Euler Parameters:** Driving $e_1 = \sin(\theta/2)$ becomes singular if $\theta$ reaches $\pm \pi$ ($180^\circ$), where $\cos(\theta/2) = 0$ and $\partial e_1/\partial\theta = 0$. Keep single-component quaternion drives strictly within $|\theta| < \pi$.

---

## 4. Governing Equations & Generalized Effort

For pure rotation about the body/world $+X$ axis with CG at the trunnion pivot, Euler's rotational equation of motion is:

$$
\tau_x(t) = I_{xx}\ddot{\theta}(t) = 0.04 \times 3.0\cos(2t) = 0.12\cos(2t)\text{ N}\cdot\text{m}
$$

How does this physical torque relate to the reported generalized driver effort $Q_{e_1} = -\lambda_{e_1}$ (`gimbal_e1_drive.driver_effort.value`, matching `msim-core`'s $+\mathbf{\Phi}_{\mathbf{q}}^T\boldsymbol{\lambda}$ sign convention)? By the principle of virtual work:

$$
\delta W = \tau_x\,\delta\theta = Q_{e_1}\,\delta e_1 = -\lambda_{e_1}\,\delta e_1
$$

Substituting $\delta e_1 = \frac{1}{2}\cos(\theta/2)\,\delta\theta = \frac{1}{2}e_0\,\delta\theta$ yields $\tau_x = \frac{1}{2}e_0\,Q_{e_1} = -\frac{1}{2}e_0\,\lambda_{e_1}$, or inversely:

$$
Q_{e_1}(t) = -\lambda_{e_1}(t) = \frac{2\,\tau_x(t)}{e_0(t)} = \frac{2\,I_{xx}\,\ddot{\theta}(t)}{\cos(\theta(t)/2)}
$$

Checking two exact instants against the verified simulation:

- **At $t = 0\text{ s}$:** $\theta = 0$, $\cos(0) = 1$, $\ddot{\theta}(0) = +3.0\text{ rad/s}^2$:
  $$Q_{e_1}(0) = \frac{2(0.04)(3.0)}{1.0} = +0.24$$
- **At $t = \pi/2 \approx 1.571\text{ s}$:** $\theta = 1.5\text{ rad}$, $\cos(0.75) = 0.73169$, $\ddot{\theta}(\pi/2) = -3.0\text{ rad/s}^2$:
  $$Q_{e_1}(\pi/2) = \frac{2(0.04)(-3.0)}{0.73169} = -0.3280$$

Notice why $|Q_{e_1}|$ is larger at peak deflection ($0.328$) than at $\theta = 0$ ($0.24$) even though the physical torque amplitude $|\tau_x| = 0.12\text{ N}\cdot\text{m}$ is symmetric: the $1/\cos(\theta/2)$ Jacobian factor amplifies the generalized coordinate effort as $\theta$ increases!

The instantaneous rotational kinetic energy equals the cumulative external work done by the gimbal drive:

$$
T(t) = \frac{1}{2}I_{xx}\omega_x(t)^2 = 0.02\left(1.5\sin 2t\right)^2 = 0.045\sin^2(2t)\text{ J}
$$

At $t = 4.0\text{ s}$, $\omega_x(4) = 1.5\sin(8) = 1.4840\text{ rad/s}$, giving $T(4) = 0.02(1.4840)^2 = 0.0440\text{ J}$.

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Example:** Choose **File > Examples > Drivers > Spatial Gimbal Driver** (`drivers/spatial_gimbal_driver.msim`).
2. **Inspect 3D Settings:** In **Simulation Settings**, verify `dimension = spatial`, `analysis = dynamic`, `dt = 0.01 s`, `end_time = 4.0 s`, and gentler spatial Baumgarte gains (`alpha = 1`, `beta = 1`).
3. **Inspect Joint & Quaternion Driver:**
   - Select `trunnion_axis` and confirm $\mathbf{q}_i = \mathbf{q}_j = [1, 0, 0]$.
   - Select `gimbal_e1_drive` and confirm **Coordinate** is `e1` with **Expression** `sin(0.5*(0.75*(1 - cos(2.0*t))))`.
4. **Validate & Run:** Click **Validate** (confirm **0 DOF**, 12 coordinates, 12 constraints) and press **Play** (`Space`). Orbit the 3D viewport to see the rotor smoothly pitch between $0^\circ$ and $85.94^\circ$ about the $+X$ trunnion axis.
5. **Inspect Quaternion & Angular Velocity Plots:** Plot:
   - `gimbal_rotor.position.e1` vs. `gimbal_e1_drive.driver_target.value` (exact overlap over $[0, 0.6816]$),
   - `gimbal_rotor.velocity.wx` (clean sinusoid $\pm 1.5\text{ rad/s}$, with `wy` and `wz` identically $0$),
   - `gimbal_e1_drive.driver_effort.value` (asymmetric generalized effort ranging from $-0.328$ to $+0.24$).

---

## 6. Verified Simulation Results

Verified via headless execution (`msim-editor --headless`) with `dt = 0.01 s`, `end_time = 4.0 s`, Baumgarte `alpha = 1`, `beta = 1`:

- **Run Status:** `finished`, `400 / 400` steps (`401` samples, `0` invalid samples, `128` signals recorded).
- **Final-Step Max Constraint Residual:** position $= 4.6851 \times 10^{-14}$, velocity $= 4.2188 \times 10^{-15}$.
- **Energy Summary:**
  - Kinetic Energy: $0 \to 0.0440\text{ J}$ (matches exact $0.04404\text{ J}$)
  - Potential / Elastic / Dissipated Energy: $0\text{ J}$
  - External Work: $0 \to 0.0440\text{ J}$
  - Energy Balance Drift: $5.9999 \times 10^{-6}\text{ J}$

| Signal | Unit | Start | End ($t = 4.0\text{ s}$) | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `gimbal_rotor.position.x, y, z` | `length` (m) | $0$ | $0$ | $0$ | $0$ | $0$ | $0$ |
| `gimbal_rotor.position.e1` | `none` | $0$ | $0.4165$ | $0$ | $0.6816$ | $0.3110$ | $0.3913$ |
| `gimbal_rotor.velocity.wx` | `angular_velocity` (rad/s) | $0$ | $1.4840$ | $-1.5$ | $1.5$ | $0.2161$ | $1.0701$ |
| `gimbal_rotor.velocity.wy, wz` | `angular_velocity` (rad/s) | $0$ | $0$ | $0$ | $0$ | $0$ | $0$ |
| `gimbal_e1_drive.driver_target.value` | `none` | $0$ | $0.4165$ | $0$ | $0.6816$ | $0.3110$ | $0.3913$ |
| `gimbal_e1_drive.driver_effort.value` | `none` | $0.24$ | $-0.0384$ | $-0.3280$ | $0.24$ | $0.0134$ | $0.1908$ |

---

## 7. Experiments to Try

1. **Recover Physical Torque Using an Expression Signal Block:** In the **Diagram** tab, tap `gimbal_rotor.position.e0` (`u1`) and `gimbal_e1_drive.driver_effort.value` (`u2`) into an `expression` block with formula `0.5*u1*u2`. Run and plot the block output—the asymmetric generalized effort $[-0.328, +0.24]$ collapses into the exact symmetric physical torque $0.12\cos(2t)\text{ N}\cdot\text{m}$!
2. **Test Near the Quaternion Singularity ($\theta \to \pi$):** Increase the amplitude factor `0.75` to `1.4` (so $\theta_{\max} = 2.8\text{ rad} \approx 160.4^\circ$ and $e_{1,\max} = \sin(1.4) \approx 0.985$). Observe how $Q_{e_1}$ grows steeply near peak deflection because $\cos(1.4) \approx 0.170$ becomes small.
3. **Introduce Mass Imbalance Under Gravity:** Offset `gimbal_rotor` initial position to `[0, -0.1, 0]` and shift `trunnion_axis` local `pj` to `[0, 0.1, 0]` (keeping the pivot at the world origin). Re-run and observe the gravitational pendulum torque superimposed onto the inertial gimbal effort, along with oscillating potential energy.
