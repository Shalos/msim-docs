# Modeling Basics: Bodies, Attachment Points, Joints & Drivers

A model in `msim-gui` is an Entity-Component-System (ECS) document combined with document-level `SimSettings`. Every physical element—rigid bodies, attachment points, joints, motion drivers, forces, sensors, and signal blocks—is an **entity** whose behavior is defined by its **components**.

This chapter teaches the practical workflow for setting up simulation modes, rigid bodies, attachment points, all 7 kinematic joint types, symbolic motion drivers, and pre-run validation.

---

## 1. Coordinate Modes, Units & Analysis Types

Before adding entities, configure **Settings** (click **Settings** at the top of the **Model** tree, or start via **File > New from template**).

### Planar (2D) vs. Spatial (3D)

| Mode | Coordinate System | Coordinates per Moving Body | Orientation Representation |
|---|---|---|---|
| **Planar (`planar`)** | Motion in the **X–Y plane**, rotation about **+Z** (`[x, y, 0]`). | **3** ($x, y, \phi$) | Angle $\phi$ in radians from $+X$ toward $+Y$ (displayed in degrees or radians per `angle_display`). |
| **Spatial (`spatial`)** | Full 3D right-handed coordinates. Default gravity is **Y-up** (`[0, -9.81, 0]`), and you can equally set **Z-up** gravity (e.g. `[0, 0, -9.81]`) for Z-up models. | **6** (3 translation + 3 rotational DOF, represented internally by 4 Euler parameters $[e_0, e_1, e_2, e_3]$ plus 1 unit-norm constraint). | Unit quaternion `[w, x, y, z]` (displayed as Euler angles or quaternion in Properties). |

### Kinematic vs. Dynamic Analysis

- **Kinematic (`kinematic`)** *(Planar models only)*: Every degree of freedom must be prescribed ($\text{DOF} = 0$) by joints and motion drivers. `msim-core` solves the nonlinear position constraints $\mathbf{\Phi}(\mathbf{q}, t) = \mathbf{0}$ via Newton-Raphson at each step (to `kinematic_tolerance`, default `1e-4`), followed by linear velocity, acceleration, and inverse-dynamics solves so you still obtain **joint reaction forces** and **driver efforts** from body masses, inertias, gravity, and spring-dampers.
  > **Note:** Spatial kinematic analysis is not currently available in `msim-core` (`sim.validate` reports an error if `spatial` + `kinematic` is selected). Use **Spatial Dynamic**—even for fully driven 0-DOF spatial mechanisms, dynamic mode solves the constrained motion and computes reaction forces and driver efforts.
- **Dynamic (`dynamic`)** *(Planar and Spatial)*: Integrates the constrained differential-algebraic equations of motion forward in time using fixed-step RK4 with optional Baumgarte constraint stabilization (`stabilization`, `alpha`, `beta`). Systems with $\text{DOF} > 0$ move freely under gravity, forces, springs, contacts, and actuators; systems with $\text{DOF} = 0$ track their drivers dynamically and report driving efforts.

### Consistent Units Convention

Numbers in `msim-gui` carry **no automatic unit conversion**. Choose one consistent unit system and stick to it across all lengths, masses, inertias, forces, and stiffnesses.

In **Settings**, selecting a **Unit preset** populates the display labels (`length_unit`, `time_unit`, `force_unit`) and updates the default gravity magnitude:

| Preset | Length | Time | Force | Default Gravity Magnitude |
|---|---|---|---|---|
| `mks` *(default)* | `m` | `s` | `N` | `9.81` |
| `mmgs` | `mm` | `s` | `mN` | `9810` |
| `ips` | `in` | `s` | `lbf` | `386` |
| `fps` | `ft` | `s` | `lbf` | `32.174` |
| `custom` | user-defined | user-defined | user-defined | user-defined |

> **Warning:** Changing the unit preset updates only the display labels and gravity magnitude—existing numeric field values are **not** scaled. Switching a model from `mks` to `mmgs` leaves a `0.25` length at `0.25` (now interpreted as `0.25 mm`).

---

## 2. Creating Rigid Bodies

Click the **`+`** button in the **Model** tree (or **Model > Add**) to create entities. Every valid model must have **exactly one** body with `Body.ground = true` (`Ground`), which remains stationary in the world frame and anchors the mechanism.

![The Model tree '+' create menu showing entity and joint creation options for a planar model](../assets/images/gui/hierarchy-create.png)

### Key `Body` & `Transform` Fields

- **Center of Mass & Initial Pose (`Transform`):** A body's `Transform.position` and `Transform.rotation` define the initial world position and orientation of its **center of mass (body origin)**. Gravity acts at this origin, and inertia is taken about its principal axes.
- **Exact Planar Start Angle (`use_angle`, `angle`):** In planar models, quaternion-to-angle conversion wraps to $(-\pi, \pi]$. Enable `use_angle` and set `angle` (`start`-bindable) to specify an exact start angle in radians across any number of full turns.
- **Mass & Principal Inertia (`mass`, `inertia`):**
  - `mass` $> 0$ (`start`-bindable).
  - `inertia` $= [I_{xx}, I_{yy}, I_{zz}] > 0$ (`start`-bindable) about the body's local axes. Planar models use $I_{zz}$ only.
- **Initial Velocities (`linear_velocity`, `angular_velocity`):** Dynamic models only (`start`-bindable). `linear_velocity` is expressed in the **world frame**; `angular_velocity` is about $+Z$ in planar models and in the **body-local frame** $\boldsymbol{\omega}'$ in spatial models.
- **Constant Body Loads (`force`, `torque`, `gravity`):** World-frame constant force and torque applied at the body origin (`run`-bindable, so they can be updated live by parameters or actuator blocks), plus a `gravity` boolean toggling whether weight $m\mathbf{g}$ acts on the body.

> **Order Matters:** Inside the **Bodies** folder of the **Model** tree, drag rows to control entity order. The tree order is the exact order in which `msim-core` assigns body indices, builds coordinate vectors $\mathbf{q}$, and orders rows/columns in the **Matrices** panel.

---

## 3. Attachment Points

Joints, spring-dampers, forces, and sensors all need local coordinates on the bodies they connect. While you can type local vectors (`pi`, `qi`, `pj`, `qj`) manually, **`AttachmentPoint`** entities are the cleanest, least error-prone way to anchor connections.

### Why Use Attachment Points?

1. **Single Source of Truth:** Place an `AttachmentPoint` as a child (or descendant) of a `Body` via **Right-click Body > Create child > Attachment point**, or select a body in the **Diagram** and click **Add point**. Move the attachment point visually with the 3D Translate/Rotate gizmo and every joint, spring, force, or sensor linked to it moves automatically.
2. **Built-in Joint Axis Definition:** Every `AttachmentPoint` stores an `axis` vector (default `[0, 0, 1]`) in its own local frame (rotated by its relative orientation to the parent body). When a joint attaches to that point, `msim-gui` computes:
   - Joint anchor $\mathbf{p}$ = relative position of the attachment point on the body (including body scale), and
   - Axis reference point $\mathbf{q} = \mathbf{p} - \mathbf{a}$, so the joint axis vector $\mathbf{s} = \mathbf{p} - \mathbf{q} = \mathbf{a}$ points cleanly along `axis`.
3. **One-Drag Diagram Wiring:** Every attachment point appears as a named pin right below its parent body's `frame` port in the **Diagram**. Dragging a joint's `base` or `follower` port onto an attachment point sets **both** `body_i`/`body_j` and `point_i`/`point_j` in one atomic undoable step. When `point_i` is set, typed `pi`/`qi` fields grey out in Properties so there is never ambiguity.
4. **Bit-for-Bit Equivalence:** An `AttachmentPoint` produces the exact same underlying vectors in `msim-core` as typing the equivalent `pi`/`qi` numbers directly.

![Diagram showing the bob body's attachment point 'eye' as a dedicated port beneath its frame port, cleanly anchoring the pivot joint](../assets/images/gui/nodes-blocks.png)

> **Validation Rule:** An `AttachmentPoint` must be a child or descendant of the body referenced by the joint/force/sensor. Reparenting it away from that body triggers a validation error.

---

## 4. All 7 Kinematic Joint Types

`msim-gui` exposes all **7 joint types** implemented in `msim-core`. Each joint connects a **Base body** (`body_i`) and a **Follower body** (`body_j`) using either attachment points (`point_i`, `point_j`) or local body coordinates (`pi`, `qi`, `pj`, `qj`, where the joint axis points from $\mathbf{q}$ to $\mathbf{p}$, i.e., $\mathbf{s} = \mathbf{p} - \mathbf{q}$).

![Properties panel showing the Bodies and Points groups for a prismatic joint in a planar slider-crank model](../assets/images/gui/inspector.png)

| # | Joint Type (`type`) | Availability | Constraints Removed (2D / 3D) | Remaining Relative DOF (2D / 3D) | Required Geometry (`point_i`/`point_j` or Typed Vectors) | Simplified Shape Glyph |
|---|---|---|---|---|---|---|
| 1 | **Revolute** (`revolute`) | Planar & Spatial | **2** / **5** | **1** rot / **1** rot | Planar: `pi`, `pj` (hinge pin about $Z$). Spatial: `pi`, `qi`, `pj`, `qj` (coincident pin + coaxial hinge axes). | Disc (2D) or cylinder along axis (3D) |
| 2 | **Prismatic** (`prismatic`) | Planar & Spatial | **2** / **5** | **1** trans / **1** trans | Planar & Spatial: `pi`, `qi`, `pj`, `qj` (collinear slide rail + locked relative rotation). | Slide rail + sliding block |
| 3 | **Fixed** (`fixed`) | Planar & Spatial | **3** / **6** | **0** / **0** | Locks `body_i` rigidly to `body_j` at its initial pose (`body_j` must be the `Ground` body). | Cube |
| 4 | **Spherical** (`spherical`) | Spatial only | — / **3** | — / **3** rot | `pi`, `pj` (ball-and-socket coincidence; no axis needed). | Ball |
| 5 | **Cylindrical** (`cylindrical`) | Spatial only | — / **4** | — / **2** (1 trans + 1 rot) | `pi`, `qi`, `pj`, `qj` (coaxial translation + rotation along axis). | Cylinder on a rod |
| 6 | **Distance** (`distance`) | Spatial only | — / **1** | — / **5** | `pi`, `pj` + `length` $\ge 0$ (`start`-bindable; constant Euclidean distance between points). | Rod with two end balls |
| 7 | **Universal** (`universal`) | Spatial only | — / **4** | — / **2** rot | `pi`, `qi`, `pj`, `qj` (coincident center + perpendicular cross-pin axes $\mathbf{s}_i \perp \mathbf{s}_j$). | Cross / Cardan spider |

### Practical Assembly Tips for Joints

- **Assemble at $t = 0$:** Make sure the initial world positions of `pi` on `body_i` and `pj` on `body_j` coincide (for revolute, spherical, universal), lie along the rail axis (for prismatic, cylindrical), or sit `length` apart (for distance). If a joint is pulled apart at $t = 0$, the Viewport highlights the gap with a **red separation line** and `sim.validate` reports the exact residual error.
- **Avoid Zero-Length Axes:** For joints that use axes (`prismatic`, `cylindrical`, `universal`, and spatial `revolute`), ensure $\mathbf{p}_i \neq \mathbf{q}_i$ and $\mathbf{p}_j \neq \mathbf{q}_j$. Because `msim-core` scales constraint rows by $\|\mathbf{p} - \mathbf{q}\|$, unit-length axes (`axis = [0, 0, 1]`, `[1, 0, 0]`, etc.) give the best numerical conditioning.
- **See Dedicated Examples:** Every joint type has a focused example model in the [Example Library Catalog](examples/index.md).

---

## 5. Motion Drivers & Symbolic Expressions

A **`Driver`** component prescribes a single generalized coordinate of a body as a symbolic function of time $f(t)$, removing **1 DOF**:

- **Planar coordinates (`coordinate`):** `x`, `y`, `phi` (rotation about $+Z$ in radians).
- **Spatial coordinates (`coordinate`):** `x`, `y`, `z`, or Euler parameters `e1`, `e2`, `e3` (for example, driving $e_3(t) = \sin(\theta(t)/2)$ for a pure Z-axis rotation $\theta(t)$).

### Expression Syntax & Auto-Differentiation

Type $f(t)$ directly into the **Motion $f(t)$** (`expression`) field (up to 4096 bytes). **`msim-core` symbolically differentiates your expression** to compute $\dot{f}(t)$ and $\ddot{f}(t)$ automatically—you never have to type velocity or acceleration formulas by hand!

Supported tokens:
- **Variable & Constants:** `t` (simulation time), `pi`, `e`, and any named numeric parameter defined on the **Parameters** page (such as `omega`, `amp`, `f`).
- **Operators:** `+`, `-`, `*`, `/`, `^`, parentheses `(...)`.
- **Functions:** `sin`, `cos`, `tan`, `asin`, `acos`, `atan`, `atan2`, `sinh`, `cosh`, `tanh`, `exp`, `log`, `log10`, `sqrt`, `abs`, `pow`, `min`, `max`, `step(x)` (`1` for $x \ge 0$, `0` for $x < 0$).

Examples:

```text
omega*t
0.05*sin(2*pi*f*t)
0.2*step(t - 1)
```

While you type in **Properties**, the editor evaluates the expression live and displays either a syntax error or the exact values of $f(0)$, $f'(0)$, and $f''(0)$. You can also test any expression at any time $t$ in the Console:

```json
expression.evaluate {"expression": "omega*t", "t": 0.25}
```

### Kinematic vs. Dynamic Driver Effort

In both **Kinematic** and **Dynamic** simulations, a driver enforces $q_k(t) = f(t)$ through a Lagrange multiplier $\lambda$. The recorded signal `<driver>.driver_effort.value` reports the generalized force or torque required to sustain that motion against gravity, inertia, friction, and spring loads.

> **Consistency Tip:** Match the body's initial pose (`Transform` / `angle`) to $f(0)$ and its initial velocity (`linear_velocity` / `angular_velocity`) to $f'(0)$. Otherwise `sim.validate` warns of an initial mismatch, and in dynamic mode Baumgarte stabilization will snap the body onto the trajectory during the opening steps.

---

## 6. Model Validation & DOF Counting

Run **Model > Validate** (or execute `sim.validate` in the Console, or click the toolbar status chip) at any time before simulating.

### How `msim-gui` Counts Degrees of Freedom

$$
\text{DOF} = n_c - n_m
$$

where:
- $n_c = 3 N_{\text{bodies}}$ in **Planar** mode or $6 N_{\text{bodies}}$ in **Spatial** mode (counting `Ground`), and
- $n_m$ is the total number of scalar constraint equations: ground lock (3 planar / 6 spatial) + sum of joint constraints + number of drivers.

### Common Validation Messages & Fixes

| Validation Message | Meaning & How to Fix |
|---|---|
| `no entity is set` (on `body_i`, `body_j`, or `body`) | Select the missing body reference in Properties or wire the port in the Diagram. |
| `the model does not start assembled: '<joint>' is violated by ...` | The world positions of `pi` and `pj` do not satisfy the joint at $t = 0$. Adjust body transforms or attachment point offsets so the red separation line disappears. |
| `the start velocities do not fit the joints and drivers` | Initial body velocities disagree with $\mathbf{C}_q \dot{\mathbf{q}} + \mathbf{C}_t = \mathbf{0}$. Compute consistent start velocities (or accept brief Baumgarte settling in dynamic mode). |
| `more constraint equations (M) than coordinates (N)` | Over-constrained mechanism: redundant joints or conflicting drivers. Remove the duplicate constraint or switch to a joint with fewer constraint equations (e.g., spherical + distance instead of two revolutes). |
| `a kinematic analysis needs as many constraint equations as coordinates` | Kinematic mode requires $\text{DOF} = 0$. Add drivers for remaining free coordinates or switch **Settings > Analysis** to `dynamic`. |
| `a spatial kinematic analysis is not available` | Change **Settings > Analysis** to `dynamic` (or switch to `planar` if the mechanism is 2D). |

---

**Next:** Add realistic compliance, loads, friction, aerodynamic drag, and collision contact in [Forces, Springs & Penalty Contact](forces-and-contact.md).
