# Spatial RSSR Linkage

A three-dimensional dynamic **Revolute–Spherical–Spherical–Revolute (RSSR)** spatial four-bar linkage coupling two **orthogonal** ground shafts ($Z$-axis input crank to $Y$-axis output rocker), driven by an applied world-frame motor torque and stabilized with rotational viscous drag.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/models/spatial_rssr.msim` |
| **Category** | Mechanism Models |
| **Mode & Up-Axis** | Spatial 3D (`Y-up`) |
| **Analysis Type** | Dynamic |
| **Verified Topology** | 4 bodies (1 ground, 3 moving) · 4 joints (2 revolute, 2 spherical) · 22 constraints · **2 DOF** (1 gross + 1 coupler spin) |
| **Force Elements** | 4 total (`gravity`, `crank_motor` applied torque, `crank_damping` & `coupler_damping` rotational drag) |
| **Time Settings** | Duration $t_{\text{end}} = 3.0\text{ s}$ · Step size $\Delta t = 0.005\text{ s}$ (600 steps) |
| **Solver & Stabilization** | Baumgarte stabilization enabled ($\alpha = 1$, $\beta = 1$), `kinematic_tolerance = 0.0001` |
| **Units** | MKS (`m`, `s`, `N`; angles displayed in degrees) |
| **Key Features** | 3D skew/orthogonal shaft coupling, spatial RSSR loop with passive coupler spin DOF, world-frame `applied_torque` motor + rotational `drag` damping |

---

## 1. Physical Overview & Learning Objectives

The **spatial RSSR linkage** is the fundamental 3D generalization of the planar four-bar linkage. It transmits rotary motion between two non-parallel (here, **orthogonal**) axes fixed in ground:

- The input `crank` ($r_c = 0.25\text{ m}$) pivots about the world **$Z$-axis** at $[0, 0, 0]$ (`crank_revolute`).
- The output `rocker` ($r_r = 0.50\text{ m}$) pivots about a vertical axis parallel to the world **$Y$-axis** at $[1, 0, 0]$ (`rocker_revolute`).
- A spatial `coupler` link ($L = 1.0\text{ m}$) bridges the two moving arms via two spherical (ball-and-socket) joints (`crank_ball` and `rocker_ball`).

A constant world-frame motor torque (`crank_motor`, $1.4\text{ N·m}$ about $+Z$) drives the crank against gravity and rotational drag (`crank_damping` and `coupler_damping`). Because both ends of the coupler are spherical joints, the linkage possesses **2 degrees of freedom**: 1 functional input–output mechanism DOF plus 1 classic **passive (idle) spin DOF** of the coupler about the line joining its two ball centers.

### Learning Objectives

- Understand spatial closed-loop mobility and why an RSSR linkage has **2 DOF** (1 functional DOF + 1 passive coupler-axis spin DOF; see [Spatial Constraints](../../../technical/msim-core/03-spatial-constraints.md)).
- Combine spatial `revolute` (5 constraints) and `spherical` (3 constraints) joints with Euler-parameter (quaternion) body orientations (see [Rigid-Body Kinematics](../../../technical/msim-core/01-rigid-body-kinematics.md)).
- Apply non-conservative force elements (`applied_torque` and rotational `drag`) in a dynamic spatial DAE simulation (see [Dynamics and Applied Forces](../../../technical/msim-core/05-dynamics-and-forces.md) and [DAE Solvers and Stabilization](../../../technical/msim-core/06-dae-solvers-and-stabilization.md)).

---

## 2. Model Anatomy (Bodies, Attachment Points & Joints)

### Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ (kg·m²) | Initial Position $[x, y, z]$ (m) | Initial Orientation Quat $[w, x, y, z]$ | Initial Vel $\mathbf{v}$ / $\boldsymbol{\omega}$ | Gravity | Visual Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | $1.0$ | $[1, 1, 1]$ | $[0, 0, 0]$ | $[1, 0, 0, 0]$ ($0^\circ$) | $\mathbf{0}$ / $\mathbf{0}$ | Yes | `meshes/spatial_rssr/ground.glb` |
| `crank` | No | $1.0$ | $[0.02, 0.04, 0.04]$ | $[0, 0.125, 0]$ | $[0.7071, 0, 0, 0.7071]$ ($90.00^\circ$ about $[0, 0, 1]$) | $\mathbf{0}$ / $\mathbf{0}$ | Yes | `meshes/spatial_rssr/crank.glb` |
| `coupler` | No | $1.2$ | $[0.02, 0.12, 0.12]$ | $[0.4219, 0.125, 0.2375]$ | $[0.7011, -0.656, -0.0917, -0.264]$ ($90.96^\circ$ about $[-0.92, -0.129, -0.37]$) | $\mathbf{0}$ / $\mathbf{0}$ | Yes | `meshes/spatial_rssr/coupler.glb` |
| `rocker` | No | $1.0$ | $[0.03, 0.05, 0.03]$ | $[0.9219, 0, 0.2375]$ | $[0.5863, 0, -0.8101, 0]$ ($108.21^\circ$ about $[0, -1, 0]$) | $\mathbf{0}$ / $\mathbf{0}$ | Yes | `meshes/spatial_rssr/rocker.glb` |

> **Note:** At $t = 0$, the crank is rotated $+90^\circ$ about $+Z$ so its local $+x$ axis points vertically upward ($+Y$), placing `crank_ball` at $[0, 0.25, 0]$ and `rocker_ball` at $[0.8438, 0, 0.4750]$ (distance $\| [0.8438, -0.25, 0.4750] \| = 1.000\text{ m}$). This model defines **0 attachment points**.

### Joints

| Name | Type | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{q}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | $\mathbf{q}_j$ (local $j$) | Constraints Removed |
|---|---|---|---|---|---|---|---|---|
| `crank_revolute` | `revolute` | `ground` | `crank` | $[0, 0, 0]$ | $[0, 0, 1]$ | $[-0.125, 0, 0]$ | $[-0.125, 0, 1]$ | 5 |
| `crank_ball` | `spherical` | `crank` | `coupler` | $[0.125, 0, 0]$ | $[0, 0, 0]$ | $[-0.5, 0, 0]$ | $[0, 0, 0]$ | 3 |
| `rocker_ball` | `spherical` | `coupler` | `rocker` | $[0.5, 0, 0]$ | $[0, 0, 0]$ | $[0.25, 0, 0]$ | $[0, 0, 0]$ | 3 |
| `rocker_revolute` | `revolute` | `ground` | `rocker` | $[1, 0, 0]$ | $[1, 1, 0]$ | $[-0.25, 0, 0]$ | $[-0.25, 1, 0]$ | 5 |

The joint anchors directly establish the mechanism dimensions:

- **Ground axis offset:** $d = 1.0\text{ m}$ along $+X$, orthogonal axes ($Z$ at origin vs. $Y$ at $x = 1\text{ m}$).
- **Crank length:** $r_c = 0.25\text{ m}$ (`[-0.125, 0, 0]` to `[0.125, 0, 0]`).
- **Coupler length:** $L = 1.00\text{ m}$ (`[-0.5, 0, 0]` to `[0.5, 0, 0]`).
- **Rocker length:** $r_r = 0.50\text{ m}$ (`[-0.25, 0, 0]` to `[0.25, 0, 0]`).

### Degrees-of-Freedom Accounting

Matches `sim.validate` (`valid = True`, 0 errors, 0 warnings):

| Contribution | Count | Calculation |
|---|---|---|
| Spatial generalized coordinates | $+24$ | $4\text{ bodies} \times 6\text{ spatial DOF}$ |
| Ground lock constraints | $-6$ | $1\text{ fixed body} \times 6$ |
| Revolute joint constraints | $-10$ | $2\text{ spatial revolute} \times 5\text{ equations}$ |
| Spherical joint constraints | $-6$ | $2\text{ spherical} \times 3\text{ equations}$ |
| Motion drivers | $0$ | None |
| **Net Degrees of Freedom** | **$2$** | $24 - 22 = 2$ (1 functional mechanism DOF + 1 coupler axial spin DOF) |

### Kinematic & Force Topology

```mermaid
flowchart LR
    G["ground (fixed)<br/>Crank axis: Z at [0,0,0]<br/>Rocker axis: Y at [1,0,0]"]
    C["crank<br/>r_c = 0.25 m<br/>Motor: +1.4 N·m (Z)<br/>Rot. drag: 0.25"]
    P["coupler<br/>L = 1.0 m<br/>Rot. drag: 0.12<br/>(+1 passive spin DOF)"]
    R["rocker<br/>r_r = 0.50 m<br/>(swings in XZ plane)"]

    G -- "crank_revolute (Revolute, Z-axis, -5)" --> C
    C -- "crank_ball (Spherical, -3)" --> P
    P -- "rocker_ball (Spherical, -3)" --> R
    R -- "rocker_revolute (Revolute, Y-axis, -5)" --> G
```

---

## 3. Forces, Drivers, Sensors, Plots & Analysis Elements

### Force Elements

| Name | Type | Target Body | Frame / Scope | Parameters | Enabled |
|---|---|---|---|---|---|
| `gravity` | `gravity` | All bodies | World | $\mathbf{g} = [0, -9.81, 0]\text{ m/s}^2$ | Yes |
| `crank_motor` | `applied_torque` | `crank` | World | $\boldsymbol{\tau} = [0, 0, 1.4]\text{ N}\cdot\text{m}$ | Yes |
| `crank_damping` | `drag` | `crank` | World (`fluid_velocity = [0,0,0]`) | `rotational_linear_drag` $= 0.25\text{ N}\cdot\text{m}\cdot\text{s/rad}$ (all other drag coeffs $= 0$) | Yes |
| `coupler_damping` | `drag` | `coupler` | World (`fluid_velocity = [0,0,0]`) | `rotational_linear_drag` $= 0.12\text{ N}\cdot\text{m}\cdot\text{s/rad}$ (all other drag coeffs $= 0$) | Yes |

- **Motion Drivers / Spring-Dampers / POIs / Colliders / Signal Blocks / Scripts:** None (273 spatial body signals recorded automatically).

---

## 4. Governing Equations & Mechanics

### Spatial RSSR Input–Output Closure Equation

Because `crank_revolute` restricts the crank pin $A$ to a circle of radius $r_c = 0.25\text{ m}$ in the $XY$ plane, and `rocker_revolute` restricts the rocker ball $B$ to a circle of radius $r_r = 0.50\text{ m}$ in the $XZ$ plane centered at $[d, 0, 0]$ ($d = 1.0\text{ m}$):

$$
\mathbf{r}_A(\theta_c) = \begin{bmatrix} r_c \cos\theta_c \\ r_c \sin\theta_c \\ 0 \end{bmatrix}, \qquad
\mathbf{r}_B(\theta_r) = \begin{bmatrix} d + r_r \cos\theta_r \\ 0 \\ r_r \sin\theta_r \end{bmatrix}
$$

The rigid coupler of length $L = 1.0\text{ m}$ connecting spherical joints $A$ and $B$ enforces the exact spatial distance identity $\|\mathbf{r}_B(\theta_r) - \mathbf{r}_A(\theta_c)\|^2 = L^2$. Expanding this yields the classical **Freudenstein-type spatial RSSR input–output relation**:

$$
(d + r_r\cos\theta_r - r_c\cos\theta_c)^2 + (r_c\sin\theta_c)^2 + (r_r\sin\theta_r)^2 = L^2
$$

Simplifying using $\cos^2 + \sin^2 = 1$:

$$
d^2 + r_c^2 + r_r^2 - L^2 + 2 d r_r \cos\theta_r - 2 d r_c \cos\theta_c - 2 r_c r_r \cos\theta_c \cos\theta_r = 0
$$

Substituting $d = 1.0$, $r_c = 0.25$, $r_r = 0.50$, and $L = 1.0$ gives $d^2 + r_c^2 + r_r^2 - L^2 = 0.3125$, so:

$$
\cos\theta_r = \frac{0.50 \cos\theta_c - 0.3125}{1.0 - 0.25 \cos\theta_c}
$$

- At $\theta_c = 0$ ($x_A = +0.25$): $\cos\theta_r = \frac{0.1875}{0.75} = +0.25 \implies \theta_r \approx 75.5^\circ$ (rocker CM $x = 1 + 0.25(0.25) = 1.0625\text{ m}$).
- At $\theta_c = \pi$ ($x_A = -0.25$): $\cos\theta_r = \frac{-0.8125}{1.25} = -0.65 \implies \theta_r \approx 130.5^\circ$ (rocker CM $x = 1 + 0.25(-0.65) = 0.8375\text{ m}$).

Both limits match the simulated `rocker.position.x` range (`0.8375 m` to `1.0625 m`) to four significant figures!

### Spatial DAE Dynamics & Passive Spin Damping

In `msim-core`, the 3D bodies are integrated in Cartesian position + Euler-parameter coordinates via the constrained Newton-Euler index-1 DAE with Baumgarte stabilization ($\alpha = \beta = 1$):

$$
\begin{bmatrix} \mathbf{M} & \mathbf{\Phi}_{\mathbf{q}}^T \\ \mathbf{\Phi}_{\mathbf{q}} & \mathbf{0} \end{bmatrix}
\begin{bmatrix} \ddot{\mathbf{q}} \\ \boldsymbol{\lambda} \end{bmatrix}
=
\begin{bmatrix} \mathbf{Q}_e(\mathbf{q}, \dot{\mathbf{q}}) \\ \boldsymbol{\gamma} - 2\alpha\dot{\mathbf{\Phi}} - \beta^2\mathbf{\Phi} \end{bmatrix}
$$

Here $\mathbf{Q}_e$ combines gravity ($-9.81\text{ m/s}^2$ along $Y$), the constant world-frame motor torque $\boldsymbol{\tau}_{\text{motor}} = [0, 0, 1.4]^T\text{ N}\cdot\text{m}$ on `crank`, and linear rotational viscous drag torques $\boldsymbol{\tau}_{\text{drag}} = -c_{\text{rot}} \boldsymbol{\omega}$ on both `crank` ($c_{\text{rot}} = 0.25$) and `coupler` ($c_{\text{rot}} = 0.12$). Damping the coupler is practical modeling hygiene for spatial RSSR linkages: it suppresses free spinning along the coupler's idle longitudinal axis (`coupler.velocity.wx` remains bounded around $10^{-5}\text{ rad/s}$).

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Example:** Load `assets/examples/models/spatial_rssr.msim` via **File → Open Example → Models → Spatial RSSR Linkage**.
2. **Orbit the 3D Viewport:** Rotate the camera in 3D to see the two orthogonal revolute axes: `crank` rotates in the vertical $XY$ plane around the world $Z$-axis, while `rocker` swings horizontally in the $XZ$ plane around the vertical $Y$-axis at $x = 1\text{ m}$.
3. **Inspect Diagram & Force Elements:**
   - Open the **Diagram** panel to see the closed four-body spatial loop plus the four force elements (`gravity`, `crank_motor`, `crank_damping`, `coupler_damping`).
   - Select `crank_motor` and `coupler_damping` in **Properties** to inspect the world-frame torque vector `[0, 0, 1.4]` and rotational drag coefficients.
4. **Validate & Run:** Click **Validate** to verify `DOF = 2` (24 coordinates minus 22 constraints) and near-zero assembly error (`5.55e-17`). Click **Run** (`3.0 s`, $\Delta t = 0.005\text{ s}$).
5. **Inspect Spatial Coupling in Plots:**
   - Plot `crank.velocity.wz` (input shaft spin about $Z$) alongside `rocker.velocity.wy` (output shaft oscillation about $Y$) to observe orthogonal-axis motion transmission.
   - Plot `rocker.position.x` and `rocker.position.z` to verify the rocker sweeps strictly in the horizontal plane (`rocker.position.y = 0`) between $x = 0.8375\text{ m}$ and $x = 1.0625\text{ m}$.

---

## 6. Verified Simulation Results

Verified via headless `msim-editor` execution (`state = finished`, `600/600` steps, `601` samples, `0` invalid samples, `273` recorded signals, `0` failures/warnings).

### Constraint & Energy Verification

- **Initial constraint residual:** position $= 5.5511 \times 10^{-17}$, velocity $= 0$.
- **Final-step max constraint residual:** position $= 2.8500 \times 10^{-11}$, velocity $= 1.6374 \times 10^{-11}$.
- **Energy ledger:**
  - Kinetic energy: $0 \to 0.0150\text{ J}$.
  - Gravitational PE: $2.6978 \to -1.9500\text{ J}$ (as the crank and coupler descend from their elevated initial pose under gravity).
  - Total Mechanical Energy: $2.6978 \to -1.9350\text{ J}$.
  - > **Note on Energy Accounting:** The energy analyzer's `Dissipated` (`0 J`) and `External Work` (`2.35e-10 J`) channels tally spring-damper dissipation and kinematic driver work, whereas this model applies external work and dissipation through general `applied_torque` (`crank_motor`) and `drag` (`crank_damping`, `coupler_damping`) force elements. Consequently, the net non-conservative work of the motor and rotational drag appears directly as the mechanical energy change and `balance_drift = 5.384086 J`.

### Verified Signal Summary

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `crank.position.x` | m | $0$ | $0.0864$ | $-0.1250$ | $0.1250$ | $0.0472$ | $0.0833$ |
| `crank.position.y` | m | $0.1250$ | $-0.0904$ | $-0.1250$ | $0.1250$ | $-0.0278$ | $0.0932$ |
| `crank.velocity.wz` | rad/s | $0$ | $0.4628$ | $-3.2707$ | $9.1122$ | $1.2997$ | $3.6320$ |
| `coupler.position.x` | m | $0.4219$ | $0.5964$ | $0.2125$ | $0.6875$ | $0.5229$ | $0.5398$ |
| `coupler.position.y` | m | $0.1250$ | $-0.0904$ | $-0.1250$ | $0.1250$ | $-0.0278$ | $0.0932$ |
| `coupler.position.z` | m | $0.2375$ | $0.2498$ | $0.1900$ | $0.2500$ | $0.2395$ | $0.2399$ |
| `coupler.velocity.wx` | rad/s | $0$ | $-7.57 \times 10^{-8}$ | $-6.12 \times 10^{-5}$ | $3.97 \times 10^{-7}$ | $-7.43 \times 10^{-6}$ | $1.79 \times 10^{-5}$ |
| `coupler.velocity.wy` | rad/s | $0$ | $0.0819$ | $-2.1898$ | $1.5498$ | $-0.1456$ | $0.6892$ |
| `coupler.velocity.wz` | rad/s | $0$ | $0.0092$ | $-0.8813$ | $0.5102$ | $-0.0038$ | $0.2250$ |
| `rocker.position.x` | m | $0.9219$ | $1.0100$ | $0.8375$ | $1.0625$ | $0.9757$ | $0.9779$ |
| `rocker.position.z` | m | $0.2375$ | $0.2498$ | $0.1900$ | $0.2500$ | $0.2395$ | $0.2399$ |
| `rocker.velocity.wy` | rad/s | $0$ | $0.2064$ | $-1.3160$ | $3.5152$ | $0.1192$ | $1.1396$ |

Confirm the exact spatial constraints: `crank.position.z`, `crank.velocity.wx`, and `crank.velocity.wy` stay at machine zero ($\sim 10^{-32}$), while `rocker.position.y`, `rocker.velocity.wx`, and `rocker.velocity.wz` remain at machine zero ($\sim 10^{-30}$). At the default motor torque of $1.4\text{ N·m}$, gravity pulls the elevated crank–coupler assembly downward (peaking `crank.velocity.wz` at $+9.11\text{ rad/s}$) before the torque balances gravitational load and drag into a damped rocking/settling response.

---

## 7. Experiments to Try

1. **Continuous Full-Rotation Crank Drive:** Increase `crank_motor` torque from `[0, 0, 1.4]` to `[0, 0, 4.0]` N·m and run for $5.0\text{ s}$. Verify that the motor overcomes the peak gravitational torque of the crank and coupler ($\approx 2.7\text{ N·m}$), driving `crank` into continuous rotation while `rocker` oscillates periodically back and forth between $x = 0.8375\text{ m}$ and $x = 1.0625\text{ m}$.
2. **Observe the Passive Coupler Spin DOF:** Disable `coupler_damping` and assign an initial axial spin to `coupler` along its centerline (or replace `crank_ball` with a `universal` joint to eliminate the passive spin DOF altogether—dropping `DOF` from $2$ to $1$). Compare `coupler.velocity.wx` before and after.
3. **Zero-Gravity Pure Kinematic-Like Power Transmission:** Disable `gravity` while keeping `crank_motor = [0, 0, 1.4]` and `crank_damping = 0.25`. Observe `crank.velocity.wz` converge toward the steady-state terminal speed $\omega_{\text{ss}} \approx \tau / c_{\text{rot}} = 1.4 / 0.25 = 5.6\text{ rad/s}$ modulated slightly by the periodic inertia of the oscillating rocker.
