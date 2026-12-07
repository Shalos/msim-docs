# Forces, Springs, Dampers & Penalty Contact

Beyond rigid kinematic constraints, real mechanical systems experience weight, elastic compliance, damping, external actuation, aerodynamic drag, friction, and physical impacts. `msim-gui` provides a dedicated **`SpringDamper`** component, a unified **`Force`** component covering **7 multibody force elements**, and a **`Collider`** component with **7 geometric shapes** and penalty-based contact response.

---

## 1. Multibody Force Elements

Dynamic models integrate all enabled forces directly into the generalized force vector $\mathbf{Q}(\mathbf{q}, \dot{\mathbf{q}}, t)$. Kinematic models also evaluate body weights, `SpringDamper` loads, and constant body loads during inverse dynamics so joint reactions and driver efforts reflect realistic operating loads.

### Summary of All Force Elements

| Element | Component & `type` | Bodies | Frame / Axis | Binding Mode | Primary Use |
|---|---|---|---|---|---|
| **Gravity** | `Force` (`gravity`) | Global (all bodies with `Body.gravity = true`) | World | `start` | Overrides/sums with other Gravity entities to replace `SimSettings.gravity`. |
| **Linear Spring-Damper** | `SpringDamper` | `body_i`, `body_j` | Point-to-point line of action | `run` *(all 4 params)* | Axial spring, viscous damper, and actuator force between two points. |
| **Applied Force** | `Force` (`applied_force`) | `body_i`, optional `body_j` | `world` or `local` (`body_i`) | `start` | Time-modulated force vector $\mathbf{F}_0\,f(t)$ at a point on `body_i`. |
| **Applied Torque** | `Force` (`applied_torque`) | `body_i`, optional `body_j` | `world` or `local` (`body_i`) | `start` | Time-modulated pure moment $\mathbf{T}_0\,f(t)$. |
| **Torsional Spring-Damper** | `Force` (`torsional_spring_damper`) | `body_i`, `body_j` | Local `axis_i` (2D: $+Z$) | `start` | Rotational compliance, damping, and preload torque between two bodies. |
| **6-DOF Compliant Bushing** | `Force` (`bushing`) | `body_i`, `body_j` | `body_i` frame at `point_i`/`point_j` | `start` | Anisotropic 3-axis translational + 3-axis rotational elastic mount. |
| **Aerodynamic Drag** | `Force` (`drag`) | `body_i` | World `fluid_velocity` + body velocity | `start` | Linear & quadratic translational and rotational fluid drag. |
| **Coulomb & Viscous Friction** | `Force` (`friction`) | `body_i`, optional `body_j` (unset = ground) | Local `axis_i` (rotational or translational) | `start` | Smoothly regularized dry Coulomb + viscous sliding or bearing friction. |

---

### Gravity (`Force` with `type: gravity`)

By default, every non-ground body with `Body.gravity = true` experiences weight $\mathbf{W} = m\mathbf{g}$ using `SimSettings.gravity` (`[0, -9.81, 0]` by default).

If you add one or more `Force` entities with `type: gravity` to the scene, all **enabled** Gravity force entities are **summed** and **supersede `SimSettings.gravity`**. This lets you toggle gravity fields cleanly, bind `acceleration` to a model parameter, or click the Viewport's bottom-right **Gravity HUD** to jump directly to the active Gravity entity.

---

### Linear Spring-Damper (`SpringDamper`)

A `SpringDamper` acts along the line connecting attachment point `point_i` (or local `pi`) on `body_i` and `point_j` (or local `pj`) on `body_j`. Let $\mathbf{d} = \mathbf{r}_{P_j} - \mathbf{r}_{P_i}$ be the vector from point $i$ to point $j$, $l = \|\mathbf{d}\|$ the current length, $\hat{\mathbf{u}} = \mathbf{d}/l$ the unit direction, and $\dot{l}$ the separation rate. The scalar axial force is:

$$
F_s = k\,(l_0 - l) - c\,\dot{l} + F_{\text{act}}
$$

The vector force $\mathbf{F} = F_s\,\hat{\mathbf{u}}$ acts on `body_j` at $P_j$ and $-\mathbf{F}$ acts on `body_i` at $P_i$ (with $F_s = 0$ at $l = 0$), so a positive $F_s$ pushes the two attachment points apart (while stretching beyond $l_0$ makes $F_s < 0$, pulling them together):

- `stiffness` ($k \ge 0$): spring constant,
- `free_length` ($l_0 \ge 0$): unloaded natural length,
- `damping` ($c \ge 0$): viscous damping coefficient,
- `actuator_force` ($F_{\text{act}}$): constant or live-actuated axial force (**positive pushes the two points apart**),
- `enabled`: switches the element in or out without deleting it.

All four parameters (`free_length`, `stiffness`, `damping`, `actuator_force`) are **`run`-bindable**, meaning you can update them mid-run via parameters, Lua scripts (`sim.set_spring`), or **Actuator** signal blocks (`spring_actuator_force`, `spring_stiffness`, `spring_damping`). The recorded signal `<name>.spring_damper.force` and `<name>.spring_damper.length` can be plotted directly or wired into control blocks.

---

### Applied Force (`applied_force`) & Applied Torque (`applied_torque`)

Use `applied_force` and `applied_torque` when you need time-varying external loads or action–reaction pairs between two bodies:

- **Base Vector & Symbolic Time Scale:** Specify the vector `force` (or `torque`) and a symbolic scalar multiplier `expression` $f(t)$ (default `"1"`, supporting `t`, `pi`, `e`, all math functions, `step(...)`, and user parameters). The effective load is $\mathbf{F}(t) = \mathbf{F}_0\,f(t)$ or $\mathbf{T}(t) = \mathbf{T}_0\,f(t)$.
- **Reference Frame (`frame`):**
  - `world`: fixed orientation in the global coordinate system.
  - `local`: follower load expressed in `body_i`'s body-fixed frame (rotates as `body_i` rotates).
- **Application Point & Reaction Body:** For `applied_force`, specify `point_i`/`pi` on `body_i` (an off-center force automatically induces the corresponding moment $\mathbf{r} \times \mathbf{F}$). Optionally set `body_j` (and `point_j`/`pj`) to apply an equal and opposite reaction load to `body_j`.

> **Tip:** Need a live closed-loop force or torque computed from sensor signals? Either wire an **Actuator** signal block to a body's `force_x/y/z` or `torque_x/y/z`, or call `sim.add_force` / `sim.add_torque` in a Lua script's `on_fixed_update`.

---

### Torsional Spring-Damper (`torsional_spring_damper`)

Applies a compliant restoring torque and viscous damping about unit local axis $\hat{\mathbf{a}}$ (`axis_i` on `body_i`, always $+Z$ in planar models) between `body_i` and `body_j`, using relative angle $\theta = \theta_j - \theta_i$ (evaluated with midpoint prediction $\theta_{\text{pred}} = \theta + \frac{1}{2}h\,\dot{\theta}$):

$$
\tau = k_\theta\,(\theta_0 - \theta) - c_\theta\,\dot{\theta} + \tau_{\text{act}}
$$

Fields: `axis_i`, `free_angle` ($\theta_0$, radians), `stiffness` ($k_\theta \ge 0$), `damping` ($c_\theta \ge 0$), and `actuator_torque` ($\tau_{\text{act}}$). Equal and opposite torques $+\tau\,\hat{\mathbf{a}}$ act on `body_j` and $-\tau\,\hat{\mathbf{a}}$ act on `body_i`.

---

### 6-DOF Compliant Bushing (`bushing`)

A `bushing` couples `body_i` and `body_j` elastically across all 6 degrees of freedom (3 in planar mode: $x, y, \theta_z$) at points `point_i`/`pi` and `point_j`/`pj`. Relative translational deflection $\Delta\mathbf{r}$, velocity $\Delta\mathbf{v}$, angular misalignment $\Delta\boldsymbol{\theta}$, and angular velocity $\Delta\boldsymbol{\omega}$ are projected into **`body_i`'s local frame**, allowing anisotropic mounts (such as rubber engine mounts or suspension bushings):

- `translational_stiffness`: $[k_x, k_y, k_z] \ge 0$ (planar uses $x, y$)
- `translational_damping`: $[c_x, c_y, c_z] \ge 0$ (planar uses $x, y$)
- `rotational_stiffness`: $[k_{rx}, k_{ry}, k_{rz}] \ge 0$ (planar uses $z$)
- `rotational_damping`: $[c_{rx}, c_{ry}, c_{rz}] \ge 0$ (planar uses $z$)

---

### Aerodynamic Drag (`drag`)

Models linear and quadratic fluid resistance on `body_i` at application point `point_i`/`pi` moving through an ambient fluid with world-frame wind/current velocity `fluid_velocity` ($\mathbf{v}_f$). Letting $\mathbf{v}_{\text{rel}} = \mathbf{v}_{P_i} - \mathbf{v}_f$:

$$
\mathbf{F}_{\text{drag}} = -c_1\,\mathbf{v}_{\text{rel}} - c_2\,\|\mathbf{v}_{\text{rel}}\|\,\mathbf{v}_{\text{rel}}, \qquad
\mathbf{T}_{\text{drag}} = -c_{\omega 1}\,\boldsymbol{\omega} - c_{\omega 2}\,\|\boldsymbol{\omega}\|\,\boldsymbol{\omega}
$$

Fields: `fluid_velocity`, `linear_drag` ($c_1$), `quadratic_drag` ($c_2$), `rotational_linear_drag` ($c_{\omega 1}$), `rotational_quadratic_drag` ($c_{\omega 2}$).

---

### Coulomb & Viscous Friction (`friction`)

Models sliding (`rotational: false`) or rotational (`rotational: true`) friction along/about local `axis_i` between `body_i` and `body_j` (leave `body_j` unset to act against `Ground`). To remain smooth and well-conditioned for the RK4 integrator without chattering near zero velocity, the dry Coulomb term uses a hyperbolic tangent regularization controlled by `transition_speed` ($v_\varepsilon > 0$, default `0.01`):

$$
F_f = -F_c\,\tanh\!\left(\frac{v_{\text{rel}}}{v_\varepsilon}\right) - c_v\,v_{\text{rel}}
$$

where $F_c$ is `coulomb_force` (force if translational, torque if rotational) and $c_v$ is `viscous_damping`. Smaller $v_\varepsilon$ sharpens the stick–slip transition but increases numerical stiffness—reduce `step_size` accordingly if you use very small $v_\varepsilon$.

---

## 2. Colliders & Penalty Contact

Add a **`Collider`** component to a body entity—or to a child entity beneath a body—to enable geometric overlap detection, Lua collision callbacks, and penalty-based impact forces. A collider moves rigidly with the nearest ancestor (or self) carrying a `Body`; a collider with no `Body` ancestor (or parented to `Ground`) is static.

### All 7 Collider Shapes

| # | `shape` | `size` Meaning (before entity `scale`) | Notes |
|---|---|---|---|
| 1 | `sphere` | `[radius, —, —]` (`x > 0`) | Single contact point per pair; fast and smooth. |
| 2 | `box` | `[half_x, half_y, half_z]` (half-extents $> 0$) | Up to 4 contact points on flat faces. |
| 3 | `capsule` | `[radius, half_height, —]` (`y` = cylindrical half-height along $+Y$) | `half_height = 0` degenerates to a sphere. |
| 4 | `cylinder` | `[radius, half_height, —]` (axis along $+Y$) | Flat end caps + curved side wall. |
| 5 | `plane` | *(infinite plane)* | Static surface passing through entity origin with normal facing $+Y$ (rotated by entity/collider `rotation`). |
| 6 | `convex_hull` | *(from `mesh` asset)* | Convex hull of up to 256 vertices extracted from a `.gltf`/`.glb` or primitive asset. |
| 7 | `mesh` | *(from `mesh` asset)* | Triangle surface mesh (surface-only, non-solid). |

> **Untested Shape Pairs:** `mesh`–`mesh`, `mesh`–`plane`, and `plane`–`plane` pairs are not tested by the narrow-phase collision detector. For moving rigid bodies colliding with complex geometry, use `convex_hull` or compound primitive child colliders.

Every collider also has local `offset` and quaternion `rotation` relative to its entity, plus `enabled` to toggle it out of the collision world.

---

### Collision Filtering: Layers, Masks & Jointed Bodies

- **`layer` (`0..15`):** Assigns the collider to one of 16 collision layers.
- **`mask` (`0..65535`):** 16-bit bitmask where bit $i$ (value $2^i$) allows collision with layer $i$ (default `65535` = all layers). Two shapes are tested **only if both** include each other's layer in their `mask`.
- **`collide_connected` (`bool`, default `false`):** By default, two bodies linked directly by a `Joint` do not collide. Set `collide_connected = true` on **both** colliders to enable self-collision across a joint (for example, mechanical end-stops).
- Two static colliders are never tested against each other.

---

### Sensor vs. Penalty Contact Response

Set `Collider.response` to choose how contacts behave:

- **`none` (Sensor / Trigger):** Detects overlaps and fires Lua `on_collision_begin` / `on_collision_end` callbacks and contact event logs without exerting any physical force.
- **`penalty` (Dynamic Models Only):** Applies a normal spring-damper contact force whenever **both** touching colliders have `response: penalty`.

#### Penalty Contact Law & Series Combination

When collider $A$ (stiffness $k_a$, damping $c_a$) and collider $B$ (stiffness $k_b$, damping $c_b$) penetrate by depth $\delta > 0$ at approach rate $\dot{\delta}$ at each contact point, their parameters combine **in series**:

$$
k_{\text{eff}} = \frac{k_a\,k_b}{k_a + k_b}, \qquad
c_{\text{eff}} = \frac{c_a\,c_b}{c_a + c_b}, \qquad
F_n = \max\!\left(0,\; k_{\text{eff}}\,\delta + c_{\text{eff}}\,\dot{\delta}\right)
$$

Notice three crucial properties of this formulation:
1. **Zero on Either Side Means Zero Force:** Because $k_a$ and $k_b$ act in series, setting `stiffness = 0` on *either* collider yields $k_{\text{eff}} = 0$ (no spring force). Always assign positive stiffness to **both** colliding objects (including the static floor plane!).
2. **Unilateral (No Adhesion):** The $\max(0, \dots)$ clamp guarantees a contact pushes bodies apart and **never pulls** during rebound.
3. **No Separate Restitution or Tangential Contact Friction Parameters:**
   - **Rebound / Restitution:** Bounce height emerges naturally from `stiffness`, `damping`, body mass, and `step_size`. Even with `damping = 0`, discrete-step penalty contact loses roughly **2% to 14%** of impact energy as $\sqrt{k/m}\,\Delta t$ increases from `0.02` to `0.2`.
   - **Tangential Friction:** Penalty contact exerts normal force only (bodies slide freely across contact planes). To model surface or joint friction, pair your mechanism with a `Force` element of `type: friction` or a custom Lua contact script.
4. **Discrete-Step Detection (No CCD):** Overlaps are detected at discrete simulation steps. A fast-moving thin collider that travels more than its thickness in one `step_size` can tunnel through another collider. Reduce `step_size` or thicken thin walls/floors.

#### Numerical Stability Bounds (Checked by `sim.validate`)

Explicit RK4 integration of stiff contacts requires keeping the contact natural frequency and damping rate well resolved by `step_size` ($\Delta t$):

$$
\sqrt{\frac{k}{m}}\,\Delta t \le 0.2 \qquad \text{and} \qquad \frac{c\,\Delta t}{m} \le 0.1
$$

If either inequality is exceeded, `sim.validate` emits a warning and calculates the largest safe `stiffness` or `damping` for your current step size and mass.

> **Energy Diagnostics Note:** The `system.energy.*` channels track rigid-body kinetic/potential energy, `SpringDamper` elastic energy, damper dissipation, and driver work—they do not currently integrate penalty contact energy, so total mechanical energy balance stays flat *between* impacts and steps during impact.

---

### Visualizing Contacts & Inspecting Contact Events

Turn on **View > Colliders** and **View > Contacts** (or toggle `Colliders` and `Contacts` in the Viewport floating toolbar's **Overlays** menu) to inspect collision geometry as wireframes and watch contact points and normal arrows live during simulation or Timeline playback.

![Viewport during a bouncing-ball impact showing collider wireframes, contact point marker, and contact normal arrow](../assets/images/gui/contacts.png)

Every simulation run records a bounded log of contact begin and end events (timestamp, step, entity pair, world position, normal, penetration depth, max depth, and approach speed). You can:
- Inspect events via Console/agent commands (`physics.events`, `physics.contacts`).
- React to impacts in Lua scripts via `on_collision_begin(other, contact)` and `on_collision_end(other, contact)` (see [Scripting, AI Agents & Standalone Export](scripting-and-automation.md)).
- Save and reload the full contact event log automatically in `.msimres` version 2+ results files.

---

**Next:** Build visual control loops, signal processing pipelines, and organized diagram hierarchies in [Node Diagram, Signal Blocks & Controls](diagram-and-blocks.md).
