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

## 2. Timeline, Playback, Pose States, Sensors & Trails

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

## 3. Plots Panel: Time-Series, Phase Portraits & Derived Expressions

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

## 4. Frequency Analysis (`Spectrum` Panel)

Switch to the **Spectrum** tab in the bottom dock to inspect the frequency content of any recorded signal or `{signal}` expression.

![Spectrum panel showing the single-sided FFT amplitude spectrum of slider position with a prominent peak at 1 Hz on a logarithmic axis](../assets/images/gui/spectrum.png)

- **Single-Sided Amplitude & Cosine Phase FFT:** Properly scaled with coherent gain compensation so a pure sine wave of amplitude $A$ reports an amplitude peak of exactly $A$.
- **Time Range Selection:** Specify `[from, to]` seconds to analyze steady-state behavior after transients die out (leaving `to <= from` analyzes the entire recording).
- **5 Windowing Functions:** Choose `rectangular`, `hann`, `hamming`, `blackman`, or `flat_top` (use `flat_top` or an integer number of periods for accurate peak amplitude estimation, and `hann`/`blackman` for reduced spectral leakage).
- **Diagnostics & Display:** Toggle **Remove DC mean**, switch linear or logarithmic axes, and read sample count, sampling rate $f_s = 1/\Delta t$, frequency bin resolution $\Delta f = 1/(t_{\text{to}} - t_{\text{from}})$, and dominant peak frequency/amplitude directly from the header. Spectrum settings are saved inside `.msim` (`editor.spectrum`).

---

## 5. Computational Matrices (`Matrices` Panel)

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
