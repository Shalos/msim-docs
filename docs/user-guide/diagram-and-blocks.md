# Node Diagram, Signal Blocks, Vectors & Closed-Loop Control

The **Diagram** tab behind the 3D Viewport transforms your multibody assembly into an interactive schematic and Simulink-style signal-flow canvas. You can wire rigid bodies to joints and forces, expose and bind user parameters, process vector sensor signals through **33 signal block kinds**, close real-time feedback loops via **Actuator** blocks, and fold complex subsystems into collapsible **Groups**.

---

## 1. Working in the Diagram

Switch to the **Diagram** tab (or split it side-by-side with the Viewport). Every mechanism element appears as a color-coded node with typed ports:

- **Bodies:** `frame` port plus one named pin per child `AttachmentPoint`, plus optional exposed bindable fields and right-edge **signal ports**.
- **Joints:** `base` (`body_i`/`point_i`) and `follower` (`body_j`/`point_j`) ports.
- **Spring-Dampers & Forces:** `end_i` / `end_j` (or action/reaction body) ports.
- **Drivers & Sensors:** `body` port.
- **Ground Symbols:** Rather than cluttering the canvas with long wires back to one giant `Ground` node, every connection to `Ground` renders as a crisp electrical-style **ground symbol** right beside the port (hover to see every ground connection; drag to reconnect).

![Diagram of a planar slider-crank showing bodies, joints, links, and compact ground symbols](../assets/images/gui/nodes.png)

### Essential Diagram Interactions

| Action | How To Do It |
|---|---|
| **Connect ports** | Drag from any port to a compatible target port. Compatible ports highlight with a ring while incompatible ports dim; an invalid drop explains why. |
| **Quick-Connect Menu** | Drag from a port and drop onto **empty canvas**—a contextual menu offers valid new elements (e.g., a new body through a joint, a spring-damper, driver, or signal block) created and wired in one undoable step. |
| **Disconnect a link** | Click the small handle on the link (or beside the port). |
| **Create elements** | Click **Add** on the Diagram toolbar, press **`Shift+A`**, or drag any item from the **Library** panel onto the canvas (with a ghost preview). |
| **Box select / Duplicate / Delete** | Drag on empty canvas to box-select; press **`Ctrl+D`** to duplicate or **`Del`** to remove. |
| **Auto-layout & Fit** | Click **Auto layout** (**Model > Arrange diagram**) to arrange mechanism chains left-to-right and signal flows beneath them; press **`F`** (or **Fit**) to frame all nodes. Manually positioned nodes remember their coordinates in `NodeLayout`. |

### Folded vs. Expanded Signal Ports & Compact Symbols

Every body, ground, joint, driver, enabled spring-damper, and sensor offers **signal ports** on its right edge corresponding to every recorded simulation channel (such as `position`, `position.phi`, `velocity.x`, `joint_force_j.fx`, `spring_damper.force`).

- **Folded Sources (Zero Clutter):** Click a node's trailing **`signals`** row (or check signals in **Properties > Signals**) to reveal specific ports, or drag directly from a signal port onto a block's input. `msim-gui` automatically creates a `source` block behind the scenes (`<entity>_<quantity>`) and folds it cleanly into the wire—no extra box cluttering the canvas. Removing the last wire reading that folded source deletes it automatically in the same undo step. Right-click a link and choose **Show as node** if you ever want to expand it into a standalone `source` node.
- **Compact Block Symbols:** Simple arithmetic blocks (`constant`, `gain`, `bias`, `sum`, `product`, `divide`, `abs`, `min`, `max`, `combine`) draw as compact engineering symbols (triangles for gains, circles with `+`/`-` signs for sums, boxes for constants) instead of full titled boxes.

![Diagram of a PD-controlled pendulum showing folded signal ports leaving the bob, compact math block symbols, attachment point 'eye', exposed field 'mass', and actuated 'torque.z' pin](../assets/images/gui/nodes-blocks.png)

---

## 2. User Parameters & Field Bindings

Document-level **Parameters** let one named number drive multiple fields, symbolic expressions, and signal blocks simultaneously—ideal for parametric sweeps, shared spring rates, or live control tuning.

1. Open **Parameters** in the **Model** tree (or **Model > Parameters**) to add, rename, edit, or inspect where each parameter is used.
2. **Bind a Field in the Diagram:** Select a node, click **Fields** on the Diagram toolbar, and expose any bindable field as an input pin on the node. All parameters appear on the left edge; drag a parameter's output onto the field's pin to bind it (it now displays `= <parameter>`). You can also inspect or **Unbind** fields in **Properties > Bound fields**.
3. **Safe Refactoring:** Renaming a parameter (`settings.rename_parameter`) automatically updates every binding, `parameter` block, `actuator` target, driver expression, and `expression` block in one atomic undo step. (Lua script files keep literal string names and must be updated manually.)
4. **`start` vs. `run` Bindings:**
   - **`run`-bindable fields** (`SpringDamper` `free_length`/`stiffness`/`damping`/`actuator_force`, `Body.force`, `Body.torque`, plus `Driver` expressions and `parameter` blocks) respond immediately whenever `sim.set_parameter` or a `parameter` actuator updates the parameter mid-run.
   - **`start`-bindable fields** (body `mass`, `inertia`, initial velocities, start `angle`, `Joint.length`, and `Force` component parameters) read the parameter when the run starts and hold that value until **Reset**.

---

## 3. Diagram Groups

As control systems and multi-link assemblies grow, **Diagram Groups** let you organize related nodes into clean hierarchical subsystems without affecting simulation physics or exported runtimes.

- **Create a Group:** Box-select two or more nodes and press **`Ctrl+G`** (or right-click **Group**), then enter a group name.
- **Collapse & Expand:** An expanded group renders as a labeled frame around its member nodes. Click the **chevron** in the group header (or double-click a collapsed group) to fold it into a single compact node.
- **Synthesized Boundary Ports:** When collapsed, the group automatically exposes every wire crossing its boundary—ground symbols, mechanical attachment ports, and incoming/outgoing signals. Dropping a wire onto a collapsed group's physical port connects directly to the underlying member port.
- **Editing Membership:** Drag a group header to move all members together; **`Shift`-drag** any node into or out of an expanded group frame to add or remove it; press **`Ctrl+Shift+G`** (or right-click **Ungroup**) to dissolve the group.
- **Model Tree Navigation:** Whenever groups exist, a **Diagram groups** section appears in the **Model** tree (and member entities display a `GROUP` badge). Clicking a group row selects all its members and frames them in the Diagram.

![Diagram with the 'pendulum' group collapsed into a single node with synthesized ground and signal boundary ports, beside the expanded 'signals' group](../assets/images/gui/diagram-groups.png)

![The same diagram with both 'pendulum' and 'signals' groups expanded as labeled frames around their member nodes](../assets/images/gui/diagram-group-expanded.png)

![Model tree showing the Diagram groups folder and GROUP badges on member entities](../assets/images/gui/tree-groups.png)

---

## 4. Complete Reference: All 33 Signal Block Kinds

During a simulation, `msim-gui` evaluates the signal block graph in topological order **once at $t = 0$ and once after every simulation step** (immediately after Lua `on_fixed_update` scripts). Every block output is automatically recorded as `block.<name>.value` (or `block.<name>.value1` .. `value<n>` for vectors) so you can plot, export, or FFT any internal signal.

Blocks marked **[Delay]** output their stored state $x_n$ before updating $x_{n+1}$, so they legitimately **break algebraic feedback loops**.

| Category | `BlockKind` | Inputs | Output Width | Parameters & Behavior |
|---|---|---|---|---|
| **Sources** | `source` | `0` | `1` or property width | Reads `source` entity's `quantity` (`<prop>.<var>` scalar or whole `<prop>` vector). Usually created automatically as a folded signal port. |
| | `constant` | `0` | `1` | Outputs constant scalar `value` *(compact symbol)*. |
| | `parameter` | `0` | `1` | Outputs live value of `SimSettings.parameters[parameter]`. |
| | `step` | `0` | `1` | `initial` for $t < \text{delay\_time}$, then `amplitude`. |
| | `ramp` | `0` | `1` | `initial` for $t < \text{delay\_time}$, then $\text{initial} + \text{gain}\cdot(t - \text{delay\_time})$. |
| | `sine` | `0` | `1` | $\text{bias} + \text{amplitude}\cdot\sin(2\pi\,\text{frequency}\,t + \text{phase})$. |
| | `pulse` | `0` | `1` | Periodic square wave controlled by `frequency`, `duty_cycle` $\in [0, 1]$, `delay_time`, `amplitude`, and `bias`. |
| | `clock` | `0` | `1` | Current simulation time $t$. |
| **Math** | `gain` | `1` | $w(u_1)$ | $\text{gain}\cdot u_1$ *(compact symbol)*. |
| | `bias` | `1` | $w(u_1)$ | $u_1 + \text{bias}$ *(compact symbol)*. |
| | `sum` | `1..8` | $\max w(u_k)$ | Signed sum left-to-right using `signs` (`+`/`-` per input; empty = all `+`) *(compact symbol)*. |
| | `product` | `1..8` | $\max w(u_k)$ | Element-wise product of inputs *(compact symbol)*. |
| | `divide` | `2` | $\max w(u_1, u_2)$ | $u_1 / u_2$ (warns once per run on zero divisor) *(compact symbol)*. |
| | `abs` | `1` | $w(u_1)$ | $|u_1|$ *(compact symbol)*. |
| | `min` | `1..8` | $\max w(u_k)$ | Element-wise minimum across inputs *(compact symbol)*. |
| | `max` | `1..8` | $\max w(u_k)$ | Element-wise maximum across inputs *(compact symbol)*. |
| | `expression` | `1..8` | $\max w(u_k)$ | Symbolic formula (`expression`) of `u1..u8`, `t`, and model parameters. |
| | `combine` | `1..8` | $\sum w(u_k) \le 16$ | Concatenates inputs side-by-side into one vector signal *(compact symbol)*. |
| **Nonlinear & Routing** | `saturation` | `1` | $w(u_1)$ | Clamps $u_1$ to `[lower, upper]`. |
| | `dead_zone` | `1` | $w(u_1)$ | $u_1 - \text{clamp}(u_1, \text{lower}, \text{upper})$. |
| | `relay` | `1` | $w(u_1)$ | Hysteresis relay switching between `output_low` and `output_high` across thresholds `[lower, upper]`. |
| | `switch` | `3` | $\max w(u_k)$ | Outputs $u_1$ if $u_2 \ge \text{threshold}$, otherwise $u_3$. |
| **Control & Dynamics** | `derivative` | `1` | $w(u_1)$ | Backward difference $(u_n - u_{n-1})/h$ (`0` at step 0; does **not** break loops). |
| | `integrator` **[Delay]** | `1` | $w(u_1)$ | Outputs $x_n$ ($x_0 = \text{initial}$), updates $x_{n+1} = x_n + h\,u_n$; optionally clamped to `[lower, upper]` when `limited = true`. |
| | `low_pass` **[Delay]** | `1` | $w(u_1)$ | First-order filter: outputs $x_n$ ($x_0 = \text{initial}$), updates $x_{n+1} = x_n + \frac{h}{T + h}(u_n - x_n)$ with `time_constant` $T > 0$. |
| | `pid` | `1` | $w(u_1)$ | PID controller with `kp`, `ki`, `kd`, derivative filter `time_constant` ($0$ = unfiltered), initial integral `initial`, output clamp `[lower, upper]`, and anti-windup. |
| | `rate_limiter` | `1` | $w(u_1)$ | Limits output slew rate to `[lower, upper]` units/second starting from `initial`. |
| **Discrete & Delay** | `unit_delay` **[Delay]** | `1` | $w(u_1)$ | One-step delay ($y_n = u_{n-1}$, $y_0 = \text{initial}$). |
| | `time_delay` **[Delay]** | `1` | $w(u_1)$ | Continuous transport delay of `delay_time` seconds via linear interpolation over a ring buffer (up to 65,536 samples), starting from `initial`. |
| | `zoh` | `1` | $w(u_1)$ | Zero-order hold sampling $u_1$ every `sample_time` ($> 0$) seconds. |
| **Scripting** | `script` | `0..8` | `output_width` (`1..16`) | Sandboxed Lua signal block (`script_code` inline up to 16 KiB, or `script_asset` file) defining `step(t, dt, u, state)` and optional `init(state)`. |
| **Outputs** | `scope` | `1..8` ($\le 16$ total scalars) | *(none)* | Displays live rolling plots over the last `span` seconds (`0` = full run) both as a miniature in-node preview (64 pts/curve) and in an optional bottom-dock **Scope** tab. |
| | `actuator` | `1` (width 1) | *(none)* | Writes scalar $u_1$ (zero-order held until next step) into the physical model's `target` and `target_quantity`. |

---

### All 10 Actuator Target Quantities

An **`actuator`** block closes the loop from your signal diagram back into the physics engine. Drag its right-edge target port onto a body, spring-damper, or parameter node, or choose `target` and `target_quantity` in Properties:

| # | `target_quantity` | Target Entity | Scope & Behavior |
|---|---|---|---|
| 1 | `force_x` | Moving `Body` | Adds world-frame $F_x$ to body force (dynamic only; multiple actuators on one body sum). |
| 2 | `force_y` | Moving `Body` | Adds world-frame $F_y$ to body force (dynamic only). |
| 3 | `force_z` | Moving `Body` | Adds world-frame $F_z$ to body force (spatial dynamic only). |
| 4 | `torque_x` | Moving `Body` | Adds world-frame $T_x$ to body torque (spatial dynamic only). |
| 5 | `torque_y` | Moving `Body` | Adds world-frame $T_y$ to body torque (spatial dynamic only). |
| 6 | `torque_z` | Moving `Body` | Adds world-frame $T_z$ to body torque (planar & spatial dynamic). |
| 7 | `spring_actuator_force` | `SpringDamper` | Sets `SpringDamper.actuator_force` (positive pushes points apart). |
| 8 | `spring_stiffness` | `SpringDamper` | Sets `SpringDamper.stiffness` (must remain $\ge 0$; negative or non-finite values stop the run cleanly with an error). |
| 9 | `spring_damping` | `SpringDamper` | Sets `SpringDamper.damping` (must remain $\ge 0$). |
| 10 | `parameter` | *(uses `parameter` name)* | Updates a document parameter via `sim.set_parameter`, propagating to all `run`-bound fields and drivers. *(Validation warns if drivers reference an actuated parameter because step jumps create instantaneous target discontinuities.)* |

> **Validation Rules for Actuators:** Force/torque actuators are refused in kinematic models; targeting `Ground` is refused; and wiring two actuators to the same spring-damper property or the same parameter (or both a spring-damper property and a parameter bound to it) is rejected to prevent silent overwrite conflicts. Because actuators write after each step, they act as a **zero-order hold** (identical to Lua forces, roughly half a step of phase lag—choose `step_size` small compared to your closed-loop bandwidth).

---

## 5. Vector Signals, Element Extraction & Algebraic Loops

### Vector Signals & Scalar Expansion

Any signal link can carry a vector of **1 to 16** numbers—for example, dragging a body's whole `position` port (`[x, y, phi]` in 2D, width 3) or concatenating signals with a `combine` block.

- **Visual Cue:** Vector links render as **doubled parallel lines** stamped with a width pill (e.g., `3`).
- **Automatic Width Inference & Scalar Expansion:** Downstream blocks operate element-by-element automatically without manual width declarations. Combining a width-3 vector with a width-1 scalar broadcasts (expands) the scalar across all 3 elements; mismatched non-unit widths (such as width 2 + width 3) are flagged immediately by validation.
- **Element Extraction (`Block.elements`):** To peel off a single component from a vector signal, open the block's **Outputs** checklist in Properties to reveal per-element pins (`out[1]`, `out[2]`, `out[3]`) and drag from that pin—or pick a single 1-based element on the receiving block's **Inputs** row instead of *all values*.

![Diagram demonstrating vector signal ports (doubled outline and pill '3'), element extraction, and a combine block feeding a scope](../assets/images/gui/diagram-vectors.png)

![Properties panel of a vector gain block showing its 3-element input and Outputs element-port checkboxes](../assets/images/gui/properties-signals.png)

### Algebraic Loop Rules

Signal graphs must be acyclic unless every feedback loop passes through at least one **delaying block**: `integrator`, `low_pass`, `unit_delay`, or `time_delay`. Note that feedback passing *through the physical mechanism* (Sensor $\to$ PID/Gain $\to$ Actuator $\to$ Body dynamics $\to$ next-step Sensor) naturally introduces a one-step physical delay and is **not** an algebraic loop. If you wire a pure zero-delay algebraic loop between blocks, `sim.validate` flags the exact cycle before running.

### Live Scope Tabs

Double-click a `scope` block (or toggle it from its context menu / Properties) to open a live **Scope** tab in the bottom dock (up to **8** Scope tabs simultaneously). Each tab streams its connected curves—expanding vector inputs into separate traces—over the trailing `span` seconds while the simulation runs.

![Live Scope tab displaying pendulum angle and closed-loop control torque u](../assets/images/gui/scope.png)

---

**Next:** Configure the solver, scrub recordings, inspect Pose States, plots, FFT spectra, and computational matrices in [Simulation, Playback & Analysis](simulation-and-analysis.md).
