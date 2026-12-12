# Node Diagram, Signal Blocks, Vectors & Closed-Loop Control

The **Diagram** tab behind the 3D Viewport transforms your multibody assembly into an interactive schematic and Simulink-style signal-flow canvas. You can wire rigid bodies to joints and forces, expose and bind user parameters, process vector sensor signals through **37 signal block kinds**, close real-time feedback loops via **Actuator** blocks, stream live signals to files, TCP/UDP sockets, MQTT brokers, or ROS 2 topics, and fold complex subsystems into collapsible **Groups**.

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

## 4. Complete Reference: All 37 Signal Block Kinds

During a simulation, `msim-gui` evaluates the signal block graph in topological order **once at $t = 0$ and once after every simulation step** (immediately after Lua `on_fixed_update` scripts). Every signal-producing block output is automatically recorded as `block.<name>.value` (or `block.<name>.value1` .. `value<n>` for vectors) so you can plot, export, or FFT any internal signal. Output sink blocks (`scope`, `actuator`, `file_output`, `socket_output`, `mqtt_output`, and `ros2_output`) have no downstream signal output and cannot be wired as inputs to other blocks.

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
| **Outputs** | `scope` | `1..8` ($\le 16$ total scalars) | *(none)* | Displays live rolling plots over the last `span` seconds (`0` = full run) both as a miniature in-node preview (64 pts/curve) and in an optional bottom-dock **Scope** tab, backed by a 2048-sample live `ScopeRing`. |
| | `actuator` | `1` (width 1) | *(none)* | Writes scalar $u_1$ (zero-order held until next step) into the physical model's `target` and `target_quantity`. |
| | `file_output` | `1..8` ($\le 64$ total scalars) | *(none)* | Streams combined input channels to disk in `csv`, `tsv`, `json_object`, `json_array`, `binary_f64`, or `binary_f32` (`"MSIM"` v1) format. |
| | `socket_output` | `1..8` ($\le 64$ total scalars) | *(none)* | Streams formatted packets non-blockingly over `udp` (including IPv4 broadcast) or `tcp_client` (default port `9000`). |
| | `mqtt_output` | `1..8` ($\le 64$ total scalars) | *(none)* | Publishes formatted payloads to an OASIS MQTT 3.1.1 broker (default port `1883`, QoS `0`/`1`, optional `retain` and credentials). |
| | `ros2_output` | `1..8` ($\le 64$ total scalars) | *(none)* | Publishes typed ROS 2 messages (8 standard schemas) over native `rosbridge` WebSocket or `udp_json` (default port `9090`). |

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

### Live Scope Tabs & Zero-Allocation `ScopeRing`

Double-click a `scope` block (or toggle it from its context menu / Properties) to open a live **Scope** tab in the bottom dock (up to **8** Scope tabs simultaneously). Each tab streams its connected curves—expanding vector inputs into separate traces—over the trailing `span` seconds while the simulation runs.

Every `scope` block also maintains a pre-allocated, **2048-sample circular `ScopeRing`** updated on every simulation step with zero heap allocations. Whenever full time-history recording is toggled **OFF** (for example, during long **Infinite Play** runs or live HIL streaming), both bottom-dock **Scope** tabs and miniature in-node **Diagram** scope previews automatically fall back to the live `ScopeRing`—displaying `(live)` or `(live, last span)` in the Scope header—so you keep real-time waveform visibility with $O(1)$ memory usage.

![Live Scope tab displaying pendulum angle and closed-loop control torque u](../assets/images/gui/scope.png)

---

## 6. External Output Sinks (File, Socket, MQTT & ROS 2)

In addition to `scope` and `actuator`, `msim-gui` provides **4 external output sink blocks** for real-time logging, hardware-in-the-loop (HIL) co-simulation, IoT telemetry, and robotics integration—implemented natively inside `mse_engine` with **zero third-party networking libraries, zero background threads, and zero per-step heap allocations**. All four sinks work identically in `msim-editor`, standalone `msim-runtime` programs, and embedded `msim_sdk` C/C++ applications (see [External Output Sinks & C/C++ SDK](../technical/msim-gui/external-io-and-sdk.md) for wire-level architecture details).

### Adding, Drawing & Diagnosing Sinks in the Diagram

- **Library > Outputs:** Drag **File Output** (`file_output`), **TCP/UDP Output** (`socket_output`), **MQTT Output** (`mqtt_output`), or **ROS 2 Output** (`ros2_output`) directly from the **Outputs** category of the **Library** panel onto the Diagram.
- **Custom Diagram Vector Symbols:** Each external sink renders an unmistakable vector glyph and live target readout right inside its Diagram node:
  - **File Output:** Folded-corner document page with an outgoing arrow and the configured `file_path`.
  - **TCP/UDP Output:** Circular network node with concentric outgoing wave arcs and `<TCP|UDP> <host>:<port>`.
  - **MQTT Output:** Broadcast antenna mast with symmetric radiating signal waves and `MQTT <topic>`.
  - **ROS 2 Output:** Iconic 3×3 ROS node dot grid with `<ROS 2|ROS 2 UDP> <normalized_topic>`.
- **Red Input-Fault Pin Diagnostics:** Each sink accepts **`1..8` inputs** combining scalar and vector links up to a maximum of **`64` total scalar channels** (you can also pick a single 1-based component from a vector via `Block.elements`). If the combined channel count exceeds `64`, validation highlights **every input pin** on the sink node in red; an out-of-range element picker highlights the offending input pin individually.

### Shared Configuration & Safety Rules

Every external output sink exposes a shared set of **Output** fields in **Properties**:

| Field | Default | Meaning & Behavior |
|---|---|---|
| **Field names (`output_fields`)** | `""` | Optional comma-separated channel name overrides (whitespace trimmed). Unspecified channels inherit inferred labels from wired inputs (e.g., `pos.x`, `pos.y`, `gain1`, or `ch1`), and duplicates are deduplicated deterministically (`x`, `x_2`, `x_3`). |
| **Output interval (`output_interval`)** | `0.0` s | Minimum simulation-time spacing between emitted samples (`0.0` = emit at $t = 0$ and every step). Uses a $10^{-12}$ s tolerance so exact multiples of `step_size` never drift. |
| **On error (`on_error`)** | `warn_drop` | **`warn_drop`:** Logs one warning and drops remaining samples for the rest of the run (UDP keeps attempting subsequent datagrams; TCP/MQTT/rosbridge closes the broken connection cleanly until the next Start/Reset). **`fail_run`:** Closes all outputs and halts the simulation cleanly in state `Failed`. |

- **Immediate Flush & Close:** As soon as a run reaches `Finished` or `Failed` (or is stopped/reset), `msim-gui` flushes and closes every file and sends graceful MQTT `DISCONNECT` or ROS 2 `unadvertise` + WebSocket Close frames immediately—no need to press **Stop** before reading an output file.
- **Sandbox Safety (`--sandbox-dir`):** Relative `file_path` values resolve against the project directory (or `output_base_dir` in `msim_sdk`). When `--sandbox-dir DIR` (or SDK `sandbox_dir`) is active, any path resolving outside the sandbox (after symlink resolution) is **always a hard error** that fails the run, **regardless of `on_error`**.
- **Safe-by-Default Export Gating:** Exported standalone programs and `msim_sdk` models disable external I/O by default unless explicitly opted in via the **Export** tab (`allow_external_outputs`), `--allow-external-outputs`, or `msim_options`.

---

### File Output (`file_output`)

Streams combined channels directly to a local file in binary mode (deterministic LF `\n` line endings across Windows and Linux, parent directories created automatically):

- **Formats (`output_format`):**
  - **`csv`** / **`tsv`** — RFC 4180-quoted headers (when `write_header = true`), optional leading `time` column (`include_time = true`), shortest round-trip decimal numbers (`nan`/`inf`/`-inf` for non-finite values).
  - **`json_object`** — Newline-delimited JSON objects: `{"t":0.01,"step":1,"signals":{"x":1.0,"y":0.5}}` (or `{"step":...,"signals":{...}}` when `include_time = false`).
  - **`json_array`** — Newline-delimited JSON arrays: `{"t":0.01,"step":1,"values":[1.0,0.5]}` (or `[1.0,0.5]` when `include_time = false`).
  - **`binary_f64`** / **`binary_f32`** — Compact, unpadded **little-endian `"MSIM"` v1** binary frames (total size $16 + (8\text{ if timed}) + N\times(4\text{ or }8)$ bytes):

| Byte Offset | Size | Field | Encoding |
|---:|---:|---|---|
| `0` | 4 B | `magic` | ASCII `'M','S','I','M'` |
| `4` | 1 B | `version` | `1` |
| `5` | 1 B | `flags` | Bit 0 (`0x01`): `1` = `float32`, `0` = `float64`; Bit 1 (`0x02`): `1` = `time` field present |
| `6` | 2 B | `channel_count` | `uint16` little-endian (`1..64`) |
| `8` | 8 B | `step` | `uint64` little-endian simulation step index |
| `16` | 0 or 8 B | `time` | Optional IEEE-754 `double` little-endian (when `flags & 0x02`) |
| `16` or `24` | $4N$ or $8N$ B | `values` | $N$ IEEE-754 `float` (`binary_f32`) or `double` (`binary_f64`) values |

- **File Lifecycle Options:** Enable **Append** (`file_append`) to append across runs without duplicating the CSV/TSV header when the file already contains data; enable **Flush each step** (`flush_each_step`) when tailing live output from another process.

---

### TCP/UDP Socket Output (`socket_output`)

Streams any of the 6 wire formats (`csv`, `tsv`, `json_object`, `json_array`, `binary_f64`, `binary_f32`) directly over native OS sockets:

- **Transport (`socket_protocol`), Host & Port:** Choose **`udp`** (default) or **`tcp_client`**, set `host` (default `127.0.0.1`), and set `port` (`0` resolves to default port **`9000`**).
- **Text Delimiter (`delimiter`):** Appended to text formats (`csv`/`tsv`/`json_*`; ignored for binary). Supports `\n`, `\r`, `\t`, and `\\` escape sequences (default `\n`).
- **UDP Broadcast & Size Guard:** Setting `host` to `255.255.255.255` or a subnet broadcast ending in `.255` automatically enables `SO_BROADCAST`. Datagrams larger than **65,000 bytes** are safely rejected without fragmentation.
- **Zero-Stall Real-Time Design:** TCP enables `TCP_NODELAY` for low latency and uses a bounded connect timeout (`25 ms` under `warn_drop`, `500 ms` under `fail_run`). Every steady-state simulation step uses a **non-blocking send with `0 ms` wait**—if a peer stalls or disconnects, the simulation thread never blocks.

---

### MQTT 3.1.1 Output (`mqtt_output`)

Publishes any of the 6 wire formats directly to an **OASIS MQTT 3.1.1** broker (no external client library required):

- **Broker & Topic:** Configure `host` (default `127.0.0.1`), `port` (`0` resolves to default port **`1883`**), `client_id` (default `"msim"`), and `topic` (default `"msim/signals"`). Validation rejects MQTT wildcards (`+` and `#`) in publish topics.
- **Delivery & Keep-Alive:** Supports **`qos`** `0` (at most once) and `1` (at least once, with automatic packet ID tracking and non-blocking `PUBACK` draining), **`retain`** flag, automatic `PINGREQ` keep-alive (60 s interval), and a clean `DISCONNECT` packet on run finish.
- **Masked Credentials:** Optional `username` and `password` fields authenticate during `CONNECT` (password is transmitted only when `username` is non-empty per MQTT 3.1.1 §3.1.2.9). In **Properties**, `password` renders as a masked password input and is redacted (`"***"`) in UI telemetry; neither credentials nor passwords ever appear in `sim.status` targets or error logs. *(Note: like other `.msim` fields, saved passwords are stored in plain text inside `.msim` files—avoid committing broker credentials to shared repositories.)*

---

### ROS 2 Output (`ros2_output`)

Publishes typed ROS 2 messages without requiring a local ROS 2 or DDS installation:

- **Transports (`ros2_transport`):**
  - **`rosbridge`** *(default, default port `9090`)* — Native RFC 6455 WebSocket client speaking the **rosbridge v2 JSON** protocol (`advertise` on start, masked WebSocket `publish` frames per sample, `unadvertise` + WebSocket Close on finish).
  - **`udp_json`** *(default port `9090`)* — Connectionless JSON UDP datagrams (`{"topic":"<topic>","type":"<ros2_type>","t":<time>,"msg":<msg>}`) with zero handshake overhead.
- **Topic & Header Frame:** Topics without a leading `/` are normalized automatically (e.g., `msim/signals` $\to$ `/msim/signals`). `frame_id` (default `"world"`) populates `header.frame_id` alongside the split simulation timestamp `{sec, nanosec}` on stamped messages (`JointState`, `Imu`).
- **All 8 Supported ROS 2 Message Schemas (`ros2_message_type`):**

| Schema (`ros2_message_type`) | Full ROS 2 Message Type | Expected Channels | Input Channel Ordering |
|---|---|---:|---|
| `float64_multi_array` | `std_msgs/msg/Float64MultiArray` | 1–64 (variable) | `[v0, v1, ...]` |
| `float64` | `std_msgs/msg/Float64` | 1 | `[data]` |
| `vector3` | `geometry_msgs/msg/Vector3` | 3 | `[x, y, z]` |
| `twist` | `geometry_msgs/msg/Twist` | 6 | `[vx, vy, vz, wx, wy, wz]` |
| `wrench` | `geometry_msgs/msg/Wrench` | 6 | `[fx, fy, fz, tx, ty, tz]` |
| `pose` | `geometry_msgs/msg/Pose` | 7 | `[x, y, z, qw, qx, qy, qz]` *(scalar-first quaternion matching spatial `Body.position`)* |
| `joint_state` | `sensor_msgs/msg/JointState` | 1–64 (variable) | Positions `[q0, q1, ...]` paired with resolved channel/`output_fields` names + `header` |
| `imu` | `sensor_msgs/msg/Imu` | 10 | `[qw, qx, qy, qz, wx, wy, wz, ax, ay, az]` *(scalar-first quaternion)* + `header` |

> **Fixed-Width Channel Warnings:** If you wire a different number of channels to a fixed-width schema (such as 3 channels to `pose`), scene validation warns you ahead of time: missing channels are zero-padded and extra channels are ignored, while non-finite values serialize as `0` so ROS 2 message deserializers never fail.

---

**Next:** Configure the solver, run in Infinite Play or burst-recording mode, scrub recordings, inspect Pose States, plots, FFT spectra, and computational matrices in [Simulation, Playback & Analysis](simulation-and-analysis.md).
