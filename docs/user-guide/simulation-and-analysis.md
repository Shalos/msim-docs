# Simulation, Playback, Plots, FFT Spectrum & Matrices

Once your mechanism and signal diagram pass validation, `msim-gui` gives you a complete laboratory for running deterministic simulations, scrubbing 3D motion recordings, managing reusable start states, plotting time-series and phase portraits, computing FFT frequency spectra, and inspecting the underlying DAE matrices.

---

## 1. Solver Settings & Running a Simulation

Click **Solver** in the **Model** tree (or **Model > Solver**) to configure the document's numerical integration parameters in `SimSettings`:

| Field | Default | Meaning & Practical Tuning |
|---|---|---|
| **Step size (`step_size`)** | `0.01` | Fixed simulation time step $\Delta t$ (seconds) and recording interval. Halve `step_size` when simulating stiff springs, sharp Coulomb friction (`transition_speed`), high-frequency oscillations, or penalty contacts. |
| **End time (`end_time`)** | `10.0` | Simulation stop time $t_{\text{end}}$. Total recorded states $= \lfloor t_{\text{end}} / \Delta t \rfloor + 1$. |
| **Baumgarte stabilization (`stabilization`)** | `true` | Dynamic models only. Adds constraint feedback $\ddot{\mathbf{\Phi}} + 2\alpha\dot{\mathbf{\Phi}} + \beta^2\mathbf{\Phi} = \mathbf{0}$ inside the fixed-step **RK4** DAE integrator to prevent numerical constraint drift. |
| **Velocity gain (`alpha`)** | `10.0` | Baumgarte velocity damping gain $\alpha \ge 0$. Typical critically damped rule of thumb: $\alpha = \beta \approx 5$ to $20$ (keep $\alpha\Delta t$ modest, e.g., $< 0.5$, to avoid RK4 stiffness). |
| **Position gain (`beta`)** | `10.0` | Baumgarte position stiffness gain $\beta \ge 0$. |
| **Position tolerance (`kinematic_tolerance`)** | `1e-4` | Planar kinematic models only. Maximum Newton-Raphson coordinate update $\|\Delta\mathbf{q}\|$ accepted at each kinematic step. |

### Run Lifecycle & Isolated Execution

- **Play / Pause (`F5`):** Runs the simulation in real time (scaled by the toolbar's **Speed** factor) or pauses an active run.
- **Step (`F10`):** Advances exactly one `step_size` increment—ideal for debugging impacts, controllers, or sudden solver failures.
- **Reset (`Ctrl+Shift+F5`):** Restores $t = 0$ (using the active Start State) with the model as originally started.
- **Stop (`Shift+F5`):** Ends the active run while keeping all recorded samples available for playback and plotting.

![Active simulation paused at t = 0.65 s (step 130 of 400): toolbar Paused chip, Status Bar time and step readout, and live-updating Plot panel](../assets/images/gui/run.png)

A simulation always executes on an **isolated copy** of the scene document—your authoring poses are never mutated by running or scrubbing playback. If you edit the model during or after a run, the toolbar displays a **`Results out of date`** chip (`stale = true` in API responses) so you know the active plots belong to the previous version; pressing **Play** after stopping starts a fresh run from the edited document.

When executing headless or scripted runs via `sim.run`, each command call enforces a safety compute budget (default **100,000 steps** or **10 s** wall time), returning `budget_reached` so long runs can be continued cleanly without freezing a client.

### Diagnosing a Failed Run

If the solver hits a singular configuration (a dead-point lockup, redundant constraints, an unreachable driver target, an overly stiff spring/contact, or a Lua script error), the run stops immediately in state **`Failed`**. The viewport freezes at the last valid step, the toolbar shows the red **Failed** chip, and the Status Bar + Console report the exact step, time, and cause.

![Toolbar and Status Bar showing the Failed state with diagnostic error details](../assets/images/gui/run-failed.png)

---

## 2. Infinite Play, Dynamic Recording & Live `ScopeRing`

By default, simulations run from $t = 0$ to `end_time` while recording every frame and contact event into RAM. For long-running interactive experiments—such as **hardware-in-the-loop (HIL)** co-simulation, live **parameter tuning**, or continuous **ROS 2 / MQTT / Socket** telemetry streaming—`msim-gui` decouples run duration from sample recording.

### Infinite Play (`run/infinite`)

Click the **Infinite Play** ($\infty$) button on the main toolbar (or **Simulate > Infinite Play**) before starting or at any time during an active run:

- **Continuous Execution:** The simulation continues past `end_time` indefinitely until you press **Stop** (`Shift+F5`) or **Pause** (`F5`). While infinite mode is active, `total_steps` reports `0` and the Status Bar displays `step <N> (inf)`.
- **Live Mid-Run Switching:** Turning **Infinite Play** off mid-run causes the simulation to stop at `end_time` (or transition immediately to **`Finished`**—flushing and closing any active external outputs—if the current step is already at or beyond `end_time`). Turning it on does not reopen a run that has already reached `Finished`.
- **No Pre-Thinning:** Unlike finite runs (which automatically increase `record_every` at start if needed to fit all steps within memory), infinite runs preserve your configured sample cadence and instead rely on dynamic recording and auto-pause protection below.

### Dynamic Recording Toggle (`run/record`) & Burst Capture

Click the **Record** button on the main toolbar (or **Simulate > Record Results**) before starting or mid-run to control whether time-history frames and contact events are stored:

| Toolbar Color | Status Bar | Meaning |
|---|---|---|
| **Red** | *(none)* | **Recording ON:** Time-history frames and `ContactLog` events are appended on every recorded step. |
| **Amber** | **`Rec full`** | **Recording auto-paused (infinite mode):** The recording memory limit or contact log capacity filled; recording paused automatically (`recording_full: true`) while physics, scripts, scopes, and external output sinks continue running uninterrupted. Click **Record** to retry or stop/reset to clear. *(In finite mode, exceeding the recording buffer fails the run cleanly.)* |
| **Muted** | **`No rec`** | **Recording OFF:** Physics, Jolt collision detection, Lua scripts, signal blocks, `ScopeRing`, and external outputs keep running with **$O(1)$ memory** and **zero per-step heap allocations**. |

- **Deferred `ContactLog` Allocation:** Starting a run with recording **OFF** skips both initial frame recording and the 30 MiB `ContactLog` reservation (`262,144 × 120`-byte events), reserving it lazily only if you toggle recording **ON** later.
- **Burst Segment Recording:** Toggling **Record** OFF $\to$ ON $\to$ OFF mid-run appends each new burst onto the existing `SimRecording` without discarding earlier segments—ideal for running an assembly continuously and capturing only interesting transients.

### Live `ScopeRing` & Multi-Segment Binary-Search Lookup

- **Live Plotting With Recording OFF:** Every `scope` block updates an internal pre-allocated **2048-sample `ScopeRing`** on every step with zero allocations. Whenever recording is toggled OFF (or the recording is empty), both bottom-dock **Scope** tabs and in-node **Diagram** scope previews automatically switch to the live `ScopeRing` (displaying `(live)` or `(live, last span)` in the Scope header) so waveforms stay alive without consuming unbounded RAM.
- **Seamless Burst Playback & Queries:** Because burst recording produces monotonically increasing but non-contiguous timestamps, both Timeline playback scrubbing (`sampleAtTime`) and `results.sample {"time": ...}` use **tolerance-safe binary search** over recorded timestamps rather than assuming uniform sample spacing—scrubbing and time queries stay exact across multi-segment recordings.

### Automation, Hermetic Dry Runs & Live Output Telemetry

All infinite-play, recording, and external-output options are directly scriptable via Console, `msimctl`, JSON-RPC, and MCP:

```json
// Toggle Infinite Play and turn off recording (live mid-run or as session defaults before start)
{"jsonrpc":"2.0","id":1,"method":"sim.set_options","params":{"infinite":true,"record":false}}

// Query effective options without changing them
{"jsonrpc":"2.0","id":2,"method":"sim.set_options","params":{}}

// Run a hermetic dry run: zero disk/network I/O while computing exact formatted byte counts
{"jsonrpc":"2.0","id":3,"method":"sim.run","params":{"infinite":true,"record":false,"external_outputs":false,"max_steps":1000}}

// Inspect live status, recording flags, and external output telemetry
{"jsonrpc":"2.0","id":4,"method":"sim.status","params":{}}
```

- **Session Defaults Reset on Load:** Session defaults (`infinite = false`, `record = true`) reset automatically whenever a new scene is opened so options never leak across models.
- **Budgeted Infinite `sim.run`:** Calling `sim.run` with `"infinite": true` still respects `max_steps` and `max_seconds` budgets and returns cleanly with `"budget_reached": true`.
- **Hermetic Dry Runs (`"external_outputs": false`):** Passing `"external_outputs": false` to `sim.start` or `sim.run` prevents any file writes or network connections while still executing every formatter into its scratch buffer—letting CI pipelines verify payload schemas and exact wire byte counts deterministically.
- **Live `"outputs"` Telemetry in `sim.status`:** Whenever external output blocks exist in an active run, `sim.status` populates an `"outputs"` array where each entry reports `name`, `kind`, `enabled`, `connected`, `target` (credentials redacted), `format` (wire format or ROS 2 message type), `channels`, `sent`, `bytes`, `dropped`, and `last_error`.

---

## 3. Timeline, Playback, Pose States, Sensors & Trails

### Timeline & Playback Controls

The slim 32 px **Timeline** bar directly underneath the Viewport controls playback of any completed or loaded recording:

- **Transport buttons:** Jump to First sample, Step Back, Play/Pause playback, Step Forward, Jump to Last sample, Stop playback.
- **Scrub bar & Readout:** Drag smoothly across all recorded frames with live sample index and timestamp display.
- **Speed, Loop & Trails:** Adjust playback speed factor, toggle looping, and toggle **3D Motion Trails** directly on the strip.

### Pose States (`States` Panel & `.msimstate`)

Switch to the **States** tab behind the Viewport to capture, edit, preview, and reuse full-system initial conditions (positions, orientations, and velocities):

- **Master-Detail Snapshot Manager:** Every model has a pinned, non-deletable **`Model definition`** entry plus up to **64 named snapshots** captured either from the authoring model or from any recorded playback frame (for example, capturing a settled equilibrium pose at $t = 5\,\text{s}$ and starting subsequent control experiments from there).
- **Per-Body Pose & Velocity Table:** Edit individual non-ground body positions, orientations (unwrapped planar angle or 3D quaternion), and velocities directly inside a snapshot.
- **Live Assembly Check:** Continuously evaluates and displays position constraint residual $\|\mathbf{C}\|$ and velocity residual $\|\mathbf{C}_q\dot{\mathbf{q}} + \mathbf{C}_t\|$ so you can confirm a hand-edited snapshot is validly assembled before running.
- **Non-Destructive Preview & Thumbnails:** Click a snapshot to preview it in the Viewport without altering your authoring model, inspect on-demand 3D thumbnails (up to 16 cached at 256×144), or select it as the active **Start State** for future runs.
- **Portable `.msimstate` Files:** Export any snapshot to a standalone `.msimstate` JSON file (`state.export`) or import one into another model (`state.import`, matching bodies cleanly and reporting any unmatched names).

### Points of Interest (`Sensors` Panel) & 3D Motion Trails

Attach a **`PointOfInterest`** entity to any `Body` (either via an `AttachmentPoint` or a local `position` offset) to track world-frame kinematics at an arbitrary point—such as a linkage coupler point, tool tip, or passenger seat.

- **Sensors Panel (`points`):** Displays a live table of world position, velocity, and acceleration for every `PointOfInterest` at the current simulation or playback sample. Clicking any row selects that sensor entity. Export either the current frame's snapshot (**Table as CSV**) or the complete time history of the selected sensor (**History of the selected point as CSV**). You can also evaluate any point on any body post-hoc without re-running via `analysis.point`.
- **3D Motion Trails:** Enable **Trails** on the Timeline or in Viewport **Overlays** to draw 3D path ribbons behind every `PointOfInterest` during live runs and playback (configurable trail length from `2` to `5000` samples, default `200`).

![Sensors (Points of Interest) table at sample 130 displaying world position, velocity, and acceleration](../assets/images/gui/points.png)

---

## 4. Plots Panel: Time-Series, Phase Portraits & Derived Expressions

`msim-gui` provides **4 independent ImPlot panels** (**Plot 1** through **Plot 4** in the bottom dock; open extra tabs via **Results > New plot** or **View**). Every simulation channel follows the consistent naming scheme `<object>.<property>.<variable>` (plus `time`, `block.<name>.value`, and `system.energy.*`).

![Plot 1 displaying an X–Y phase portrait of slider position x versus crank angle phi alongside an analytical closed-form expression curve](../assets/images/gui/plot.png)

### Key Plotting Capabilities

- **Up to 16 Curves per Plot:** Pick any recorded signal for the **X axis** (default `time`) and add up to 16 **Y curves**—plots track live runs in real time as samples arrive.
- **X–Y Phase Portraits:** Set the X axis to a state variable (such as `crank.position.phi` or `bob.position.phi`) and the Y axis to another coordinate or velocity (`slider.position.x` or `bob.velocity.phi`) to visualize limit cycles, orbits, and mechanism input–output curves.
- **Derived `{signal}` Expressions:** Write arbitrary algebraic formulas over recorded signals using curly braces—for instance:
  ```text
  {slider.position.x} - 0.1*cos({crank.position.phi})
  ```
  or custom kinetic/potential energy expressions and tracking errors—evaluated live on every sample without re-running the simulation.
- **Interactive Inspection & Hold:** Click anywhere on a plot to snap the cursor to the nearest sample and inspect exact numeric values for all curves. Toggle **Grid**, **Equal axes**, **Log X / Log Y**, **Auto-fit**, and **Hold** (retains up to **8** held curves across reruns so you can overlay parameter sweeps directly).
- **Energy Balance Verification:** Plot `system.energy.kinetic`, `system.energy.potential`, `system.energy.elastic`, `system.energy.mechanical`, `system.energy.dissipated`, `system.energy.external_work`, and `system.energy.balance`—for a conservative or damped mechanism without contacts, `balance` stays constant up to RK4 truncation error, serving as an immediate numerical sanity check.
- **Saved Plots & Export:** All plot definitions save automatically inside your `.msim` model (`editor.plots`). Click **CSV** to export the exact plotted columns, or **PNG** to capture a publication-ready plot image. Use **File > Save results...** / **Load results...** to archive and reload complete `.msimres` recordings independently of the model.

---

## 5. Frequency Analysis (`Spectrum` Panel)

Switch to the **Spectrum** tab in the bottom dock to inspect the frequency content of any recorded signal or `{signal}` expression.

![Spectrum panel showing the single-sided FFT amplitude spectrum of slider position with a prominent peak at 1 Hz on a logarithmic axis](../assets/images/gui/spectrum.png)

- **Single-Sided Amplitude & Cosine Phase FFT:** Properly scaled with coherent gain compensation so a pure sine wave of amplitude $A$ reports an amplitude peak of exactly $A$.
- **Time Range Selection:** Specify `[from, to]` seconds to analyze steady-state behavior after transients die out (leaving `to <= from` analyzes the entire recording).
- **5 Windowing Functions:** Choose `rectangular`, `hann`, `hamming`, `blackman`, or `flat_top` (use `flat_top` or an integer number of periods for accurate peak amplitude estimation, and `hann`/`blackman` for reduced spectral leakage).
- **Diagnostics & Display:** Toggle **Remove DC mean**, switch linear or logarithmic axes, and read sample count, sampling rate $f_s = 1/\Delta t$, frequency bin resolution $\Delta f = 1/(t_{\text{to}} - t_{\text{from}})$, and dominant peak frequency/amplitude directly from the header. Spectrum settings are saved inside `.msim` (`editor.spectrum`).

---

## 6. Computational Matrices (`Matrices` Panel)

The **Matrices** tab behind the Viewport opens a direct window into `msim-core`'s linear algebra at $t = 0$ or at **any recorded playback sample**—invaluable for diagnosing redundant constraints, near-singular configurations, mass conditioning, and constraint reactions.

### The 6 Inspectable Tables

1. **`Jacobian (Cq)`** — Kinematic constraint Jacobian $\mathbf{C}_q$ ($m \times n$).
2. **`Mass Matrix (M)`** — Generalized mass/inertia matrix $\mathbf{M}$ ($n \times n$).
3. **`System Matrix (A)`** — Augmented saddle-point DAE matrix $\begin{bmatrix} \mathbf{M} & \mathbf{C}_q^T \\ \mathbf{C}_q & \mathbf{0} \end{bmatrix}$.
4. **`Forces (Q)`** — Generalized applied force vector $\mathbf{Q}$.
5. **`Constraint RHS`** — Constraint velocity/acceleration right-hand side ($\gamma$ / $-\mathbf{C}_t$).
6. **`System RHS & Sol`** — Full linear system right-hand side and solution vector $[\ddot{\mathbf{q}};\,\boldsymbol{\lambda}]$.

### Visual Heatmaps, SVD Diagnostics & Matrix Signal Plotting

- **4 Color Modes:** Switch between **`Activity`** (highlights non-zero structural sparsity and magnitude), **`Value`** (signed heatmap with per-column scaling on heterogeneous tables), **`Delta`** (step-to-step change), and **`Sparsity`** (binary non-zero pattern). Pan, zoom, and navigate large systems with the built-in minimap.
- **SVD & Conditioning Readout:** Displays matrix dimensions, numerical rank, singular values ($\sigma_{\max}, \sigma_{\min}$), condition number $\kappa = \sigma_{\max}/\sigma_{\min}$, and Frobenius/infinity norms—immediately revealing rank-deficient constraint Jacobians at dead points or redundant joints.
- **Bidirectional Selection & Multi-Cell Plotting:** Clicking any row or column highlights its corresponding body, joint, or driver in the **Model** tree (and vice versa). Select up to **16 individual matrix entries** across tables to plot their evolution over time in the dedicated **`Matrix Signals`** window, or export any matrix snapshot to **CSV**.

---

**Next:** Customize 3D CAD meshes, materials, HDRI environments, mechanism visuals, and Vulkan graphics quality in [Visuals, Assets & Rendering](visuals-and-rendering.md).
