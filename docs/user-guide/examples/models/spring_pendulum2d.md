# 2D Spring Pendulum

A planar elastic pendulum in which a rigid bob hangs from a single linear spring-damper with **no kinematic joints**—leaving all three planar degrees of freedom ($x, y, \phi$) free to couple into swinging, radial stretching, and rocking motion.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/models/spring_pendulum2d.msim` |
| **Category** | Mechanism Models |
| **Mode & Up-Axis** | Planar 2D (`Y-up`, $XY$ plane, $Z$ out-of-plane) |
| **Analysis Type** | Dynamic |
| **Verified Topology** | 2 bodies (1 ground, 1 moving) · 0 joints · 3 constraints · **3 DOF** |
| **Force Elements** | 1 linear spring-damper (`spring`) · 1 gravity (`[0, -9.8, 0]` m/s²) |
| **Time Settings** | Duration $t_{\text{end}} = 5.0\text{ s}$ · Step size $\Delta t = 0.01\text{ s}$ (500 steps) |
| **Solver & Stabilization** | Baumgarte stabilization enabled ($\alpha = 10$, $\beta = 10$), `kinematic_tolerance = 0.0001` |
| **Units** | MKS (`m`, `s`, `N`; angles displayed in degrees) |
| **Key Features** | Zero-joint compliant suspension, offset spring attachment torque, nonlinear 3-DOF mode coupling (swing, bounce, and bob pitch), light viscous damping |

---

## 1. Physical Overview & Learning Objectives

Unlike a rigid pendulum constrained by a revolute joint, the **2D Spring Pendulum** replaces the rigid rod entirely with an extensible linear spring-damper (`spring`). Furthermore, the spring attaches $0.1\text{ m}$ **above** the bob's center of mass (`pj = [0, 0.1, 0]`) rather than at the CM itself.

When released from rest at an offset position $(x, y) = (0.3, -0.6)\text{ m}$ with upright orientation $\phi = 0$, the line of action of the spring force does not pass through the bob's center of mass. This eccentricity generates a restoring torque that couples all three planar coordinates:

- **Pendular swing** (horizontal arc under gravity and spring tension),
- **Radial spring oscillation** (stretching and contracting along the spring axis), and
- **Rigid-body pitching/rocking** ($\phi$ rotation of the bob about its center of mass).

### Learning Objectives

- Distinguish between **kinematic constraints** (joints that remove DOF) and **compliant force elements** (spring-dampers that leave DOF intact and generate generalized forces; see [Dynamics and Applied Forces](../../../technical/msim-core/05-dynamics-and-forces.md)).
- Understand how an off-center point of force application ($\mathbf{s}'_j = [0, 0.1]^T$) produces generalized rotational torque via $\tau = (\mathbf{A}\mathbf{s}'_j) \times \mathbf{F}$ (see [Rigid-Body Kinematics](../../../technical/msim-core/01-rigid-body-kinematics.md)).
- Observe multi-mode energy exchange and slow viscous energy dissipation in a lightly damped nonlinear oscillator.

---

## 2. Model Anatomy (Bodies, Attachment Points & Joints)

### Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ (kg·m²) | Initial Position $[x, y, z]$ (m) | Initial Angle $\phi$ / Quat | Initial Velocity $\mathbf{v}$ / $\boldsymbol{\omega}$ | Gravity | Visual Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | $1.0$ | $[1, 1, 1]$ | $[0, 0, 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{0}$ / $\mathbf{0}$ | Yes | `meshes/spring_pendulum2d/ground.glb` |
| `bob` | No | $1.0$ | $[1, 1, 0.01]$ | $[0.3, -0.6, 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{0}$ / $\mathbf{0}$ | Yes | `meshes/spring_pendulum2d/bob.glb` |

> **Note:** In planar 2D mode, only $I_{zz} = 0.01\text{ kg}\cdot\text{m}^2$ participates in rotational inertia. There are **0 joints** and **0 attachment point entities**; the spring connects directly using local body vectors.

### Degrees-of-Freedom Accounting

Matches `sim.validate` (`valid = True`, 0 errors, 0 warnings):

| Contribution | Count | Calculation |
|---|---|---|
| Planar generalized coordinates | $+6$ | $2\text{ bodies} \times 3\text{ planar coordinates } (x, y, \phi)$ |
| Ground lock constraints | $-3$ | $1\text{ fixed body} \times 3$ |
| Joint constraints | $0$ | $0\text{ joints}$ |
| Motion drivers | $0$ | None |
| **Net Degrees of Freedom** | **$3$** | $6 - 3 = 3$ ($x_{\text{bob}}$, $y_{\text{bob}}$, $\phi_{\text{bob}}$) |

### Kinematic & Force Topology

```mermaid
flowchart TD
    G["ground (fixed)<br/>anchor p_i = [0, 0] m"]
    B["bob (unconstrained 3-DOF body)<br/>m = 1 kg, I_zz = 0.01 kg·m²<br/>r_0 = [0.3, -0.6] m, phi_0 = 0"]

    G -. "spring: k = 100 N/m, c = 0.2 N·s/m, l_0 = 0.5 m<br/>p_j = [0, 0.1] m (offset above CM)" .- B
```

---

## 3. Forces, Drivers, Sensors, Plots & Analysis Elements

### Linear Spring-Dampers

| Name | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | Stiffness $k$ (N/m) | Damping $c$ (N·s/m) | Free Length $l_0$ (m) | Actuator Force (N) | Enabled |
|---|---|---|---|---|---|---|---|---|---|
| `spring` | `ground` | `bob` | $[0, 0, 0]$ | $[0, 0.1, 0]$ | $100$ | $0.2$ | $0.5$ | $0$ | Yes |

### Gravity & Other Elements

- **Gravity force (`gravity`):** Enabled, $\mathbf{g} = [0, -9.8, 0]\text{ m/s}^2$.
- **Motion Drivers / POIs / Colliders / Signal Blocks / Scripts:** None (55 body and spring-damper signals recorded automatically).

---

## 4. Governing Equations & Mechanics

Let the bob's planar generalized coordinates be $\mathbf{q} = [x, y, \phi]^T$, with offset vector $\mathbf{s}'_j = [0, d]^T$ where $d = 0.1\text{ m}$. The global position of the spring attachment point $P$ on the bob is:

$$
\mathbf{r}_P = \begin{bmatrix} x \\ y \end{bmatrix} + \mathbf{A}(\phi) \begin{bmatrix} 0 \\ d \end{bmatrix} = \begin{bmatrix} x - d\sin\phi \\ y + d\cos\phi \end{bmatrix}
$$

With the ground anchor at the origin $\mathbf{0}$, the spring vector is $\mathbf{d} = \mathbf{r}_P$, its instantaneous length is $l = \|\mathbf{d}\|$, and its unit vector from ground to the bob attachment is $\hat{\mathbf{u}} = \mathbf{d} / l$. The stretch rate along the spring is:

$$
\dot{l} = \hat{\mathbf{u}}^T \dot{\mathbf{r}}_P = \hat{\mathbf{u}}^T \begin{bmatrix} \dot{x} - d\dot{\phi}\cos\phi \\ \dot{y} - d\dot{\phi}\sin\phi \end{bmatrix}
$$

Using `msim`'s sign convention (negative scalar force $F_s$ denotes tension pulling the two anchors together):

$$
F_s = -k(l - l_0) - c\dot{l}
$$

The world-frame spring force acting on the bob at $P$ is $\mathbf{F}_P = F_s \hat{\mathbf{u}}$. Newton-Euler equations for the unconstrained 3-DOF bob are therefore:

$$
m \ddot{x} = F_s \frac{x - d\sin\phi}{l}
$$

$$
m \ddot{y} = F_s \frac{y + d\cos\phi}{l} - m g
$$

$$
I_{zz} \ddot{\phi} = \bigl( \mathbf{A}(\phi)\mathbf{s}'_j \bigr) \times \mathbf{F}_P = (-d\sin\phi) F_{P,y} - (d\cos\phi) F_{P,x}
$$

### Initial State, Static Equilibrium & Characteristic Modes

- **Initial spring length ($t = 0$):** $\mathbf{r}_P(0) = [0.3, -0.6 + 0.1]^T = [0.3, -0.5]^T$, giving:

$$
l(0) = \sqrt{0.3^2 + (-0.5)^2} = \sqrt{0.34} \approx 0.5831\text{ m}
$$

  This produces an initial tension of $F_s(0) = -100(0.5831 - 0.5) = -8.3095\text{ N}$ and initial elastic energy $V_e(0) = \frac{1}{2}(100)(0.0831)^2 = 0.3452\text{ J}$, while gravitational PE is $V_g(0) = (1)(9.8)(-0.6) = -5.8800\text{ J}$.
- **Static equilibrium:** Hanging vertically ($\phi = 0, x = 0$), the spring stretches to $l_{\text{eq}} = l_0 + mg/k = 0.5 + 9.8/100 = 0.598\text{ m}$, placing the bob's CM at $y_{\text{eq}} = -(l_{\text{eq}} + d) = -0.698\text{ m}$.
- **Coupled modal frequencies:**
  - Radial spring frequency: $\omega_r = \sqrt{k / m} = \sqrt{100 / 1} = 10.0\text{ rad/s}$ ($f_r \approx 1.59\text{ Hz}$).
  - Pendular swing frequency: $\omega_p \approx \sqrt{g / (l_{\text{eq}} + d)} = \sqrt{9.8 / 0.698} \approx 3.75\text{ rad/s}$ ($f_p \approx 0.60\text{ Hz}$).
  - Bob rocking frequency under static tension $T_{\text{eq}} = mg = 9.8\text{ N}$: $\omega_{\text{rock}} \approx \sqrt{T_{\text{eq}} d / I_{zz}} = \sqrt{0.98 / 0.01} \approx 9.90\text{ rad/s}$. Because $\omega_{\text{rock}} \approx \omega_r$, strong internal resonance transfers energy between radial stretch and bob rotation!

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Example:** Load `assets/examples/models/spring_pendulum2d.msim` via **File → Open Example → Models → 2D Spring Pendulum**.
2. **Inspect the Geometry:** In the 3D Viewport (planar XY view), observe the bob suspended to the lower-right of the ground anchor. Zoom in on the spring endpoint to see that it meets the top of the bob (`pj = [0, 0.1, 0]`) rather than its center of mass.
3. **Inspect the Diagram & Properties:**
   - Open **Diagram** to confirm there are **no joint edges**—only the compliant `spring` connector between `ground` and `bob`.
   - Select `bob` in **Properties** and verify $m = 1\text{ kg}$, $I_{zz} = 0.01\text{ kg}\cdot\text{m}^2$, and initial position $[0.3, -0.6, 0]$.
4. **Validate & Run:** Click **Validate** to confirm `DOF = 3` (only the 3 ground constraints are present). Click **Run** to simulate $5.0\text{ s}$ ($\Delta t = 0.01\text{ s}$).
5. **Visualize Trajectory & Plots:**
   - Enable a body motion trail on `bob` (see [Visuals and Rendering](../../visuals-and-rendering.md)) to trace its looping elastic Lissajous-like trajectory rather than a circular arc.
   - Plot `bob.position.x`, `bob.position.y`, `bob.position.phi`, and `spring.spring_damper.length` together to see the slow $0.60\text{ Hz}$ swing modulated by the fast $\approx 1.6\text{ Hz}$ radial/pitch oscillations.

---

## 6. Verified Simulation Results

Verified via headless `msim-editor` execution (`state = finished`, `500/500` steps, `501` samples, `0` invalid samples, `55` recorded signals, `0` failures/warnings).

### Constraint & Energy Verification

- **Initial constraint residual:** position $= 0$, velocity $= 0$.
- **Final-step max constraint residual:** position $= 0$, velocity $= 0$ (no moving-body constraints to drift).
- **Energy balance:**
  - Kinetic energy: $0 \to 0.5653\text{ J}$.
  - Gravitational PE: $-5.8800 \to -6.6435\text{ J}$.
  - Elastic PE: $0.3452 \to 0.4999\text{ J}$.
  - Total Mechanical Energy: $-5.5348 \to -5.5783\text{ J}$ ($\Delta E_{\text{mech}} = -0.0435\text{ J}$).
  - Viscous Dissipated Energy: $0 \to 0.0435\text{ J}$ (exact match to mechanical energy loss!).
  - External Work: $0\text{ J}$ · Balance drift: $5.6624 \times 10^{-6}\text{ J}$ (machine-tight energy accounting).

### Verified Signal Summary

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `bob.position.x` | m | $0.3000$ | $0.1680$ | $-0.3039$ | $0.3000$ | $-0.0115$ | $0.2007$ |
| `bob.position.y` | m | $-0.6000$ | $-0.6779$ | $-0.7229$ | $-0.6000$ | $-0.6637$ | $0.6650$ |
| `bob.position.phi` | rad | $0$ | $0.0777$ | $-0.9960$ | $0.9583$ | $-0.0100$ | $0.4941$ |
| `bob.velocity.x` | m/s | $0$ | $0.8693$ | $-1.0367$ | $1.0530$ | $-0.0255$ | $0.7393$ |
| `bob.velocity.y` | m/s | $0$ | $0.3003$ | $-0.4934$ | $0.4449$ | $-0.0152$ | $0.2870$ |
| `bob.velocity.phi` | rad/s | $0$ | $-5.3362$ | $-8.0666$ | $8.4259$ | $0.0101$ | $4.2880$ |
| `spring.spring_damper.length` | m | $0.5831$ | $0.6000$ | $0.5602$ | $0.6380$ | $0.6026$ | $0.6029$ |
| `spring.spring_damper.force` | N | $-8.3095$ | $-10.0080$ | $-13.8042$ | $-6.0151$ | $-10.2639$ | $10.4378$ |

Notice that `bob.position.phi` swings vigorously between $-0.996\text{ rad}$ ($-57.1^\circ$) and $+0.958\text{ rad}$ ($+54.9^\circ$) with angular speeds exceeding $8\text{ rad/s}$, confirming strong excitation of the rocking mode by the offset attachment.

---

## 7. Experiments to Try

1. **Decouple Bob Rotation (Point-Mass Limit):** Change `spring` attachment `pj` from `[0, 0.1, 0]` to `[0, 0, 0]` (at the bob's center of mass). Re-run and inspect `bob.position.phi` and `bob.velocity.phi`—they remain identically $0$ because the spring line of action always passes through the CM, converting the system into a pure 2-DOF elastic point-mass pendulum.
2. **2:1 Autoparametric Resonance:** Keep `pj = [0, 0, 0]`, set damping $c = 0$, and tune spring stiffness $k$ so that $\omega_r = 2 \omega_p$ (around $k \approx 4 m g / l_{\text{eq}} \approx 60\text{–}70\text{ N/m}$ with appropriate $l_0$). Simulate for $15\text{ s}$ and watch periodic beating where energy completely exchanges back and forth between vertical bouncing and horizontal swinging.
3. **High-Damping Settling Test:** Increase `spring` damping $c$ from $0.2$ to $5.0\text{ N·s/m}$ and extend `end_time` to $10\text{ s}$. Observe how rapidly radial stretching damps out (leaving a smooth near-circular pendulum swing, since the damper only acts along the radial spring direction and cannot directly damp tangential swing!).
