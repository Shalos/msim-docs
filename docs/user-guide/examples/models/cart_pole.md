# Cart-Pole

The classic planar **inverted pendulum on a cart** benchmark: an uncontrolled slender pole released $12^\circ$ off vertical on a translating cart tethered by a linear rail centering spring-damper, showcasing strong nonlinear inertial coupling and unstable-equilibrium fall dynamics.

| Property | Value |
|---|---|
| **Example File** | `assets/examples/models/cart_pole.msim` |
| **Category** | Mechanism Models |
| **Mode & Up-Axis** | Planar 2D (`Y-up`, $XY$ plane, $Z$ out-of-plane) |
| **Analysis Type** | Dynamic |
| **Verified Topology** | 3 bodies (1 ground, 2 moving) · 2 joints (1 prismatic, 1 revolute) · 7 constraints · **2 DOF** |
| **Force Elements** | 1 linear spring-damper (`centering_spring`) · 1 gravity (`[0, -9.81, 0]` m/s²) |
| **Time Settings** | Duration $t_{\text{end}} = 4.0\text{ s}$ · Step size $\Delta t = 0.005\text{ s}$ (800 steps) |
| **Solver & Stabilization** | Baumgarte stabilization enabled ($\alpha = 10$, $\beta = 10$), `kinematic_tolerance = 0.0001` |
| **Units** | MKS (`m`, `s`, `N`; angles displayed in degrees) |
| **Key Features** | Underactuated 2-DOF nonlinear coupling, reaction recoil of cart during pole fall, indirect pole damping via cart rail damper, fine $\Delta t = 0.005\text{ s}$ integration |

---

## 1. Physical Overview & Learning Objectives

The **cart-pole** (inverted pendulum on a cart) is one of the most celebrated systems in multibody dynamics and nonlinear control theory. A rigid slender pole (`pole`, mass $m = 0.6\text{ kg}$, total length $L = 0.8\text{ m}$, CM at $\ell = 0.4\text{ m}$ from the pivot) is hinged to a horizontally translating `cart` ($M = 2.0\text{ kg}$), which slides along a horizontal rail (`rail_guide`) and is tethered to ground by a light `centering_spring` ($k = 6\text{ N/m}$, $c = 0.6\text{ N·s/m}$).

In this open-loop dynamic example, the pole begins perturbed $\phi_0 = -12^\circ$ clockwise from the upright unstable equilibrium with zero initial velocity. As gravity topples the pole to the right, horizontal reaction forces push the cart sharply to the left; the pole then swings rapidly through the bottom dead center ($\phi = -180^\circ$) and sweeps nearly all the way back to upright ($\phi_{\min} = -5.907\text{ rad} \approx -338.4^\circ$) while the cart's rail damper continuously drains energy out of the coupled system.

### Learning Objectives

- Model a 2-DOF serial **prismatic + revolute** planar chain with exact slender-rod mass properties (see [Planar Constraints](../../../technical/msim-core/02-planar-constraints.md)).
- Derive the nonlinear coupled Euler-Lagrange equations of a cart-pole with rail compliance and interpret inertial recoil terms ($-m\ell\ddot{\phi}\cos\phi$ and $+m\ell\dot{\phi}^2\sin\phi$; see [Dynamics and Applied Forces](../../../technical/msim-core/05-dynamics-and-forces.md)).
- Observe indirect damping of an undamped pivot joint through dynamic coupling to a damped rail coordinate, and see how this plant serves as the foundation for closed-loop stabilization examples.

---

## 2. Model Anatomy (Bodies, Attachment Points & Joints)

### Bodies

| Name | Ground | Mass (kg) | Inertia $[I_{xx}, I_{yy}, I_{zz}]$ (kg·m²) | Initial Position $[x, y, z]$ (m) | Initial Angle $\phi$ / Quat | Initial Velocity $\mathbf{v}$ / $\boldsymbol{\omega}$ | Gravity | Visual Mesh |
|---|---|---|---|---|---|---|---|---|
| `ground` | Yes | $1.0$ | $[1, 1, 1]$ | $[0, 0, 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{0}$ / $\mathbf{0}$ | Yes | `meshes/cart_pole/ground.glb` |
| `cart` | No | $2.0$ | $[1, 1, 0.05]$ | $[0, 0, 0]$ | $\phi = 0\text{ rad}$ ($0^\circ$), $q = [1, 0, 0, 0]$ | $\mathbf{0}$ / $\mathbf{0}$ | Yes | `meshes/cart_pole/cart.glb` |
| `pole` | No | $0.6$ | $[1, 1, 0.032]$ | $[0.0832, 0.3913, 0]$ | $\phi = -0.2094\text{ rad}$ ($-12^\circ$), $q = [0.9945, 0, 0, -0.1045]$ | $\mathbf{0}$ / $\mathbf{0}$ | Yes | `meshes/cart_pole/pole.glb` |

> **Geometry Check:** For a uniform slender rod of mass $m = 0.6\text{ kg}$ and total length $L = 0.8\text{ m}$ ($\ell = L/2 = 0.4\text{ m}$), $I_{zz} = \frac{1}{12} m L^2 = \frac{1}{12}(0.6)(0.8)^2 = 0.032\text{ kg}\cdot\text{m}^2$, matching the model exactly. At $\phi_0 = -12^\circ = -0.20944\text{ rad}$, the pole CM starts at $x_p = -\ell\sin\phi_0 = +0.0832\text{ m}$ and $y_p = \ell\cos\phi_0 = +0.3913\text{ m}$. This model defines **0 attachment points**.

### Joints

| Name | Type | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{q}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | $\mathbf{q}_j$ (local $j$) | Constraints Removed |
|---|---|---|---|---|---|---|---|---|
| `rail_guide` | `prismatic` | `ground` | `cart` | $[-1, 0, 0]$ | $[0, 0, 0]$ | $[0, 0, 0]$ | $[1, 0, 0]$ | 2 |
| `pole_pivot` | `revolute` | `cart` | `pole` | $[0, 0, 0]$ | $[0, 0, 0]$ | $[0, -0.4, 0]$ | $[0, 0, 0]$ | 2 |

### Degrees-of-Freedom Accounting

Matches `sim.validate` (`valid = True`, 0 errors, 0 warnings):

| Contribution | Count | Calculation |
|---|---|---|
| Planar generalized coordinates | $+9$ | $3\text{ bodies} \times 3\text{ planar coordinates}$ |
| Ground lock constraints | $-3$ | $1\text{ fixed body} \times 3$ |
| Joint constraints | $-4$ | $1\text{ prismatic} \times 2 + 1\text{ revolute} \times 2$ |
| Motion drivers | $0$ | None |
| **Net Degrees of Freedom** | **$2$** | $9 - 7 = 2$ (cart displacement $x$ and pole angle $\phi$) |

### Kinematic & Force Topology

```mermaid
flowchart LR
    G["ground (fixed)<br/>spring anchor [-0.85, 0] m"]
    C["cart<br/>M = 2.0 kg<br/>(translates along X)"]
    P["pole<br/>m = 0.6 kg, I_zz = 0.032 kg·m²<br/>l = 0.4 m, phi_0 = -12 deg"]

    G -- "rail_guide (Prismatic, X-axis)" --> C
    G -. "centering_spring: k=6 N/m, c=0.6 N·s/m, l_0=0.85 m" .- C
    C -- "pole_pivot (Revolute at p_j=[0,-0.4])" --> P
```

---

## 3. Forces, Drivers, Sensors, Plots & Analysis Elements

### Linear Spring-Dampers

| Name | Body $i$ | Body $j$ | $\mathbf{p}_i$ (local $i$) | $\mathbf{p}_j$ (local $j$) | Stiffness $k$ (N/m) | Damping $c$ (N·s/m) | Free Length $l_0$ (m) | Actuator Force (N) | Enabled |
|---|---|---|---|---|---|---|---|---|---|
| `centering_spring` | `ground` | `cart` | $[-0.85, 0, 0]$ | $[0, 0, 0]$ | $6.0$ | $0.6$ | $0.85$ | $0$ | Yes |

Because `cart` starts at $x = 0$, the initial spring length equals its free length ($0.85\text{ m}$), so initial spring force and elastic energy are both identically $0$.

### Gravity & Other Elements

- **Gravity force (`gravity`):** Enabled, $\mathbf{g} = [0, -9.81, 0]\text{ m/s}^2$.
- **Motion Drivers / POIs / Colliders / Signal Blocks / Scripts:** None (94 signals recorded automatically).

---

## 4. Governing Equations & Mechanics

Choosing the two independent generalized coordinates as cart position $x(t) = x_{\text{cart}}$ and pole angle $\phi(t) = \phi_{\text{pole}}$ (measured counterclockwise from upright $+y$, so $\phi = 0$ is upright and $\phi = -\pi$ is hanging straight down), the pole center-of-mass kinematics are:

$$
x_p = x - \ell \sin\phi, \qquad y_p = \ell \cos\phi
$$

$$
\dot{x}_p = \dot{x} - \ell\dot{\phi}\cos\phi, \qquad \dot{y}_p = -\ell\dot{\phi}\sin\phi
$$

The system kinetic energy $T$, potential energy $V$, and Rayleigh dissipation function $\mathcal{F}$ are:

$$
T = \frac{1}{2}(M + m)\dot{x}^2 - m\ell \dot{x}\dot{\phi}\cos\phi + \frac{1}{2}(I_p + m\ell^2)\dot{\phi}^2
$$

$$
V = m g \ell \cos\phi + \frac{1}{2} k x^2, \qquad \mathcal{F} = \frac{1}{2} c \dot{x}^2
$$

Applying Lagrange's equations $\frac{d}{dt}\left(\frac{\partial L}{\partial \dot{q}_i}\right) - \frac{\partial L}{\partial q_i} + \frac{\partial \mathcal{F}}{\partial \dot{q}_i} = 0$ yields the exact coupled 2-DOF equations of motion:

$$
(M + m)\ddot{x} - m\ell\ddot{\phi}\cos\phi + m\ell\dot{\phi}^2\sin\phi + c\dot{x} + k x = 0
$$

$$
(I_p + m\ell^2)\ddot{\phi} - m\ell\ddot{x}\cos\phi - m g \ell \sin\phi = 0
$$

### Physical Interpretation of the Coupling Terms

- **Initial instability ($t = 0$):** With $\phi(0) = -0.2094\text{ rad} < 0$ and zero initial velocities, $m g \ell \sin\phi(0) < 0$, driving $\ddot{\phi}(0) < 0$ (the pole falls clockwise to the right). Simultaneously, the off-diagonal mass term $-m\ell\ddot{\phi}\cos\phi$ forces $\ddot{x}(0) < 0$: the cart recoils to the **left** to conserve horizontal momentum until the centering spring pulls it back.
- **Effective inertia at the pivot:** $I_p + m\ell^2 = 0.032 + 0.6(0.4)^2 = 0.128\text{ kg}\cdot\text{m}^2$.
- **Initial potential energy:** $V(0) = m g \ell \cos(-12^\circ) = (0.6)(9.81)(0.4)(0.97815) = 2.3030\text{ J}$, matching the simulation's initial PE exactly. Because the pivot itself has no friction, all $0.3211\text{ J}$ of energy lost during the 4-second run is extracted exclusively by `centering_spring`'s damper ($c = 0.6\text{ N·s/m}$) acting on the cart's recoil motion!

---

## 5. GUI Inspection & Simulation Walkthrough

1. **Open the Example:** Load `assets/examples/models/cart_pole.msim` via **File → Open Example → Models → Cart-Pole**.
2. **Inspect the Initial Pose:** In the **Viewport**, observe the pole leaning $12^\circ$ to the right above the centered cart, with `centering_spring` extending to the left anchor at $[-0.85, 0, 0]$.
3. **Inspect Diagram & Settings:**
   - Open **Diagram** to inspect the serial chain `ground —[rail_guide]— cart —[pole_pivot]— pole` and the parallel `centering_spring`.
   - Open **Simulation Settings** and note the tighter time step $\Delta t = 0.005\text{ s}$ (800 steps over $4.0\text{ s}$) chosen to capture the rapid swing-through angular velocity ($|\dot{\phi}| > 9\text{ rad/s}$) accurately.
4. **Validate & Run:** Click **Validate** (`DOF = 2`, zero initial residuals), then press **Run**.
5. **Analyze Coupling & Energy Dissipation:**
   - Plot `cart.position.x` and `pole.position.phi` side-by-side to see the cart kick left as the pole accelerates downward, reverse sharply at bottom dead center, and oscillate out of phase with the pole.
   - Plot `pole.velocity.phi` to observe the sharp peak ($-9.33\text{ rad/s}$) as the pole passes through the lowest point ($y_p = -0.4\text{ m}$).
   - Inspect the **Energy** panel to watch gravitational potential energy ($2.303\text{ J}$) trade against kinetic and elastic energy while `Dissipated` climbs to $0.3211\text{ J}$.

---

## 6. Verified Simulation Results

Verified via headless `msim-editor` execution (`state = finished`, `800/800` steps, `801` samples, `0` invalid samples, `94` recorded signals, `0` failures/warnings).

### Constraint & Energy Verification

- **Initial constraint residual:** position $= 0$, velocity $= 0$.
- **Final-step max constraint residual:** position $= 2.9232 \times 10^{-12}$, velocity $= 2.1606 \times 10^{-11}$.
- **Energy balance:**
  - Kinetic energy: $0 \to 0.0112\text{ J}$.
  - Gravitational PE: $2.3030 \to 1.9039\text{ J}$.
  - Elastic PE: $0 \to 0.0668\text{ J}$.
  - Total Mechanical Energy: $2.3030 \to 1.9818\text{ J}$ ($\Delta E_{\text{mech}} = -0.3212\text{ J}$).
  - Viscous Dissipated Energy: $0 \to 0.3211\text{ J}$ (exact match to mechanical loss!).
  - External Work: $0 \to 1.4828 \times 10^{-9}\text{ J}$ · Balance drift: $1.0919 \times 10^{-5}\text{ J}$.

### Verified Signal Summary

| Signal | Unit | Start | End | Min | Max | Mean | RMS |
|---|---|---|---|---|---|---|---|
| `cart.position.x` | m | $0$ | $0.1492$ | $-0.1802$ | $0.1746$ | $0.0015$ | $0.1005$ |
| `cart.velocity.x` | m/s | $0$ | $-0.0484$ | $-0.9611$ | $1.0326$ | $0.0372$ | $0.3656$ |
| `pole.position.x` | m | $0.0832$ | $-0.0854$ | $-0.3562$ | $0.3377$ | $0.0042$ | $0.1993$ |
| `pole.position.y` | m | $0.3913$ | $0.3239$ | $-0.4000$ | $0.3913$ | $0.1154$ | $0.2837$ |
| `pole.position.phi` | rad | $-0.2094$ | $-5.6564$ | $-5.9069$ | $-0.2094$ | $-3.0424$ | $3.6779$ |
| `pole.velocity.phi` | rad/s | $0$ | $-0.4369$ | $-9.3264$ | $9.1953$ | $-1.3603$ | $4.9477$ |
| `centering_spring.spring_damper.length` | m | $0.8500$ | $0.9992$ | $0.6698$ | $1.0246$ | $0.8515$ | $0.8574$ |
| `centering_spring.spring_damper.force` | N | $0$ | $-0.8664$ | $-1.1844$ | $1.2430$ | $-0.0311$ | $0.6570$ |

Notice that `pole.position.phi` reaches a minimum of $-5.9069\text{ rad}$ ($-338.4^\circ$), swinging nearly full circle on its first downward sweep before reversing direction because the rail damper removed $0.32\text{ J}$—just enough to prevent the pole from cresting top dead center ($-2\pi = -6.283\text{ rad}$).

---

## 7. Experiments to Try

1. **Zero-Damping Full-Circle Threshold:** Set `centering_spring` damping $c = 0$ and re-run. Without energy dissipation, notice how closely the pole climbs back toward its initial height $y_p = 0.3913\text{ m}$ on the opposite side (trading a small portion of energy into cart-spring oscillation) while total mechanical energy stays strictly constant at $2.3030\text{ J}$.
2. **Stiff Rail vs. Free-Sliding Rail:** Increase `centering_spring` stiffness $k$ to $500\text{ N/m}$ (nearly locking the cart in place), then try $k = 0, c = 0$ (free-sliding cart conserving horizontal momentum). Compare peak `pole.velocity.phi` in both limits—when the cart is free to recoil, the pole swings faster around an instantaneous center closer to its own CM.
3. **Add Closed-Loop Balance Control:** Open the **Diagram** panel and explore adding a state-feedback controller (or inspect the control-system examples in the Controls category) driving a horizontal force on `cart` as a function of $x, \dot{x}, \phi, \dot{\phi}$ to stabilize the pole at $\phi = 0^\circ$ instead of letting it fall.
