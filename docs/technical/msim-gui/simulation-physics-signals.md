# Physics (Jolt), Simulation Bridge, Force System & Signal Blocks

The headless simulation branch (`physics <- sim <- analysis`) bridges `mse::Scene` to `msim-core` (`v0.7.1`) and Jolt Physics (`v5.6.0`), executes zero-allocation time-stepping with multi-layer external wrenches and closed-loop signal blocks, and provides post-hoc spectral, energy, and matrix-rank diagnostics.

---

## 1. `mse::physics` — Jolt Collision World & Spatial Queries (`msim-gui/engine/include/mse/physics/`)

Jolt Physics is strictly encapsulated inside `engine/src/physics/*.cpp`—no `JPH::` symbol ever appears in a public header. Furthermore, `msim-gui` uses Jolt **exclusively as a collision geometry, narrow-phase GJK/EPA manifold, and spatial-query library**; all rigid-body integration and kinematic constraint solving remain 100% inside `msim-core`.

### 1.1 Shape Construction & Double-to-Single Precision Localization (`physicsworld.h`)

`PhysicsWorld::Create` scans enabled `ColliderComponent` entities in canonical scene order, attaching each shape to its nearest ancestor `BodyComponent` (or treating it as static if attached to ground or outside any body). Supported `ColliderShape` types are `SPHERE`, `BOX`, `CAPSULE`, `CYLINDER`, `CONVEX_HULL` (capped at 256 vertices), `MESH` (triangle BVH), and infinite `PLANE`.

Because `mse::Scene` and `msim-core` operate in IEEE 754 `double` across arbitrary unit systems (`mm`, `in`, `m`, large world offsets) while Jolt is built with `DOUBLE_PRECISION=OFF` and `CROSS_PLATFORM_DETERMINISTIC=ON` for cross-compiler bit reproducibility, `PhysicsWorld` performs **pair-local power-of-two localization**:

1. **Shape Normalization:** Every Jolt shape is normalized to characteristic scale $\sim 1$ by dividing its dimensions by a power of two ($2^k$), preserving exact mantissa bits.
2. **Mesh Quantization:** Triangle-mesh collider vertices are quantized to **21 bits per AABB axis** before BVH construction.
3. **Pair-Local Narrow Phase:** For every candidate overlapping pair $(A, B)$, `PhysicsWorld` transforms both shapes into a local frame centered on the smaller shape in that shape's power-of-two length unit (representing infinite planes by their nearest point to the dynamic shape).
4. **Accuracy & Scale Guard:** This achieves $\sim 10^{-6}$ relative geometric accuracy regardless of world origin or unit preset. If two overlapping AABBs differ in characteristic scale by more than $2^{20}$, `PhysicsWorld` reports an explicit scale-ratio error rather than silently losing precision.

### 1.2 Deterministic Broad-Phase, Pair Filtering & Zero-Alloc Contact Tracking

- **Broad Phase:** `PhysicsWorld` replaces Jolt's multithreaded broad phase with a single-threaded, deterministic **sorted X-axis sweep-and-prune** whose sorted endpoint arrays persist across steps; infinite `PLANE` colliders are tested directly against all dynamic shapes.
- **Pair Filtering:** Candidate pairs are rejected when:
  - Both colliders are static;
  - Both colliders belong to the same rigid body;
  - Collision layer/mask bits fail the symmetric check `(maskA & (1u << layerB)) && (maskB & (1u << layerA))`;
  - The two bodies are connected by a joint and *not* both marked `collide_connected`;
  - Neither shape is convex (`mesh-mesh`, `mesh-plane`, and `plane-plane` pairs are unsupported and emit a validation warning).
- **Zero-Alloc `Update()` & `ContactLog` (`contact.h`):** `PhysicsWorld::Update()` performs **zero heap allocation**, emitting up to **4 contact points per pair** ordered deterministically by `(colliderA, colliderB)` (identical across GCC and Clang). Transitions are recorded into a pre-reserved `ContactLog` (default 262,144 events, maximum 4,194,304) as 120-byte `ContactEvent` structs tagged `BEGIN`, `PERSIST`, or `END`.
- **Spatial Queries:** `CastRay`, `Overlap` (sphere, box, capsule, cylinder), and `Sweep` return up to **256 hits** deterministically sorted by distance and then collider index.
- **Validation & Debug Visualization:** `collidercheck.h` validates shapes and unsupported pairs prior to simulation; `debuglines.h` generates bounded collider wireframes and contact-normal markers (capped at 200,000 lines globally, 60,000 in the editor viewport).
- **Compile-Time Limits (`PhysicsLimits`):** 4,096 colliders, 4,096 touching pairs per step, 100,000 convex-hull vertices, and 1,000,000 mesh triangles.

---

## 2. `mse::sim` — The `msim-core` Simulation Bridge (`msim-gui/engine/include/mse/sim/`)

Only two translation units in the entire repository—`engine/src/sim/modelbuild.cpp` and `engine/src/sim/jacobian.cpp`—include `"msim/..."` headers.

### 2.1 Pre-Run Validation & DOF Accounting (`modelcheck.h`)

Before constructing a solver environment, `checkModel` verifies structural and mathematical preconditions:

- Exactly one `BodyComponent` with `Ground = true`;
- Spatial kinematic analysis is rejected (matching `msim-core`'s kinematic scope);
- Constraint equation count versus rigid-body DOF is computed and explained;
- Ground fixed joint, non-zero joint axes, absence of duplicate drivers on the same body coordinate, finite start expressions, and planar bodies lying in the $XY$ plane are checked;
- Initial assembly ($t=0$) position constraint residual $\|\mathbf{\Phi}\|$ and velocity residual $\|\mathbf{\Phi}_q \dot{\mathbf{q}} + \mathbf{\Phi}_t\|$ are evaluated, emitting a warning whenever either exceeds $10^{-6}$.

### 2.2 `SimModel` Translation & `CoutCapture` (`modelbuild.h`, `modelplan.h`)

`SimModel::Create` plans the canonical entity ordering via internal `modelplan.h` and instantiates either `msim::planar::SimEnvironment` (2D) or `msim::spatial::SimEnvironment` (3D):

- **Canonical Ordering:** Ground is always mapped to `msim-core` **body 0**. Remaining bodies, constraints (ground fixed joint $\to$ scene joints $\to$ motion drivers), spring-dampers, and points of interest follow depth-first scene order (`Scene::GetEntitiesInOrder()`). Because floating-point summation in linear solves depends on index order, a scene authored in the same order as a native `msim-core` test model reproduces its numerical output bit-for-bit.
- **Analytical Driver Callbacks:** Every `DriverComponent` expression is compiled once into `mse::Expression` (bound to current `SimSettings` parameters) and passed to `msim-core`'s context-pointer driver joints, supplying exact $(f(t), \dot{f}(t), \ddot{f}(t))$ with zero heap allocation per evaluation.
- **Stdout Interception (`CoutCapture`):** Because `msim-core` writes solver diagnostics to `std::cout` whereas `msim-editor` reserves `stdout` exclusively for JSON-RPC/MCP framing, every `msim-core` call runs under `CoutCapture`—a stack-allocated `std::streambuf` interceptor with a fixed 240-character buffer that converts any emitted diagnostic into a clean `SimModel::GetError()` failure.
- **Live Mid-Run Mutation:** During a dynamic run, scripts, signal blocks, and parameter updates can mutate external wrenches, spring-dampers (`SetSpringDamper`), driver expressions (`SetDriverExpression`), and parameters (`SetParameter` + `setRunParameter`).

### 2.3 Layered Additive External Wrench Architecture (`ApplyTotalForce`)

To keep raw `msim-core` dynamics untouched unless an extra subsystem actually acts on a body, `SimModel` starts from each body's **base constant load** (`SetBodyLoad`: constant `Body.force`/`Body.torque` plus weight $m\,\mathbf{g}$ from `resolveSceneGravity` when `Body.gravity == true`) and stacks **five strictly ordered additive external force layers** on top of it (`ApplyTotalForce`):

1. **Layer 1 — Contact Penalty Forces (`SetContactForce`):** World-frame force and body-origin torque generated by `contactresponse.h`.
2. **Layer 2 — Lua Script Forces (`SetScriptForce`):** Forces/torques applied by entity scripts during `on_fixed_update`.
3. **Layer 3 — Signal Block Actuator Forces (`SetBlockForce`):** Forces/torques driven by `BlockKind::ACTUATOR` blocks.
4. **Layer 4 — Multibody Force Element Wrenches (`SetElementForce`):** Forces/torques evaluated by `ForceSystem` from `ForceComponent` entities.
5. **Layer 5 — Runtime / SDK Host External Forces (`SetExternalForce` / `SetExternalTorque` / `SetExternalWrench`):** External host-injected wrenches (`ClearExternalForce`, `ClearExternalForces`, `GetExternalForce`, `GetExternalTorque`) exposed through `RuntimePlayer` and the C99/C++ `msim_sdk` API (`msim_set_body_force`, `msim_set_body_torque`, `msim_clear_body_forces`). Rejects ground (`body == 0`), out-of-range body indices, kinematic models, and non-finite inputs; masks planar wrenches to $(F_x, F_y, 0)$ and $(0, 0, T_z)$; cleared automatically on `SimModel::Begin()`.

Each additive layer is summed **only if touched** on that body (`constant load + contact + script + block + element + external`). Consequently, a model without contacts, scripts, actuators, `ForceComponent` elements, or SDK external wrenches submits the exact same IEEE 754 bit pattern to `msim-core` as an unmodified standalone `msim-core` model.

### 2.4 Penalty Contact Response & RK4 Lookahead (`contactresponse.h`)

For dynamic models where both colliding `ColliderComponent`s specify `response = penalty`, `contactresponse.h` computes series-combined stiffness and damping:

$$
k = \frac{k_a k_b}{k_a + k_b}, \qquad c = \frac{c_a c_b}{c_a + c_b}
$$

For each contact point with penetration depth $d > 0$ and closing normal velocity $v$ (positive when approaching), the normal contact force applied over step size $h$ is:

$$
F = \max\Big(0,\; k\,(d + 0.85\,h\,v) + c\,v\Big)
$$

**Why the $0.85\,h\,v$ lookahead term exists:** External wrenches passed into `msim-core` act as a **zero-order hold** across the four stages of the RK4 integrator. Without lookahead, a pure spring $k\,d$ evaluated at the start of a step under-predicts resistance during compression and over-predicts pushback during rebound, injecting artificial net energy on every bounce. Adding $0.85\,h\,v$ projects penetration depth forward into the RK4 step, preventing artificial energy gain while preserving explicit stability.

`contactresponse.h` emits stability warnings whenever $\sqrt{k / m}\,h > 0.2$ or $(c / m)\,h > 0.1$. The penalty model intentionally omits friction, explicit restitution coefficients, and continuous collision detection (CCD).

### 2.5 Multibody `ForceSystem` (`forcerun.h`)

`ForceSystem` evaluates all enabled non-gravity `ForceComponent` entities with **zero heap allocation per step**, writing net wrenches via `SetElementForce` and recording each element's 6-DOF wrench $(F_x, F_y, F_z, T_x, T_y, T_z)$ into `.msimres` v5 frames:

| `ForceType` | Mechanical Formulation & Implementation Details |
|---|---|
| `APPLIED_FORCE` / `APPLIED_TORQUE` | Constant or parameter-bound 3D force/torque expressed in `ForceFrame::WORLD` or `ForceFrame::LOCAL` (transformed via current body orientation; applied at optional offset generating $\mathbf{r} \times \mathbf{F}$ moment). |
| `TORSIONAL_SPRING_DAMPER` | Axial restoring torque $T = -k(\theta - \theta_0) - c\,\dot{\theta}$ between two bodies with **continuous unwrapped 3D relative-angle tracking** across $\pm\pi$ boundaries. |
| `BUSHING` | 6-DOF compliant Kelvin-Voigt element (3 translational + 3 rotational stiffness/damping axes) resolved in the `body_i` local frame. |
| `DRAG` | Linear plus quadratic translational and rotational aerodynamic/fluid drag opposing body velocity. |
| `FRICTION` | Regularized Coulomb friction $\propto \tanh(v / v_\varepsilon)$ combined with linear viscous damping to avoid stiff discontinuous sign flips at $v = 0$. |

`ForceSystem::EvaluateInitialWrenches` is shared directly with `SimJacobianModel` so initial ($t = 0$) matrix inspections include the exact same force-element wrenches as a live run.

### 2.6 `SimRunner`, `Bindings`, `SimRecording` & Zero-Alloc Step Loop (`simrunner.h`, `bindings.h`, `recording.h`, `stateops.h`)

`SimRunner` operates exclusively on `Scene::Clone()` prepared via `prepareStartScene` (`stateops.h`, applying any active `SimStateSnapshot` and `START`+`RUN` parameter bindings from `bindings.h`). Its finite-state machine transitions across `IDLE`, `PAUSED`, `RUNNING`, `FINISHED`, and `FAILED`, enforcing caps of `MaxStepsPerCall = 1,000,000`, `MaxStepsPerAdvance = 2,000`, `MaxRunSteps = 4,000,000,000`, and playback speed $[0.001, 1000.0]$.

```mermaid
sequenceDiagram
    participant SR as SimRunner::StepOnce()
    participant SM as SimModel (msim-core)
    participant PW as PhysicsWorld (Jolt)
    participant FS as ForceSystem
    participant SCR as Hook 1: ScriptRun (Lua)
    participant BLK as Hook 2: BlockRun (Signals)
    participant REC as SimRecording

    SR->>SM: Step() [RK4 / NR + CoutCapture]
    SR->>PW: Update(body poses) [zero-alloc GJK/EPA]
    PW-->>SR: Contact events (logged only if IsRecording) + penalty forces
    SR->>SM: SetContactForce(...) [Layer 1]
    SR->>FS: Evaluate(state) [zero-alloc]
    FS->>SM: SetElementForce(...) [Layer 4]
    SR->>SCR: OnStep() [collision callbacks -> on_fixed_update -> entity flush]
    SCR->>SM: SetScriptForce(...) [Layer 2] / setRunParameter(...)
    SR->>BLK: OnStep() [37-block eval -> ScopeRing -> Actuate() -> EmitOutputs()]
    BLK->>SM: SetBlockForce(...) [Layer 3] / SetSpringDamper(...) / setRunParameter(...)
    Note over SM: ApplyTotalForce() sums base load + touched Layers 1..5 (incl. SDK Layer 5)
    SR->>REC: If IsRecording(): Record() [lazy WriteFrame; else O(1) memory]
    Note over SR,BLK: On FINISHED / FAILED (or SetInfinite(false) past EndTime): FinishHooks() -> OnRunFinish()
```

- **Lazy Frame Reuse:** If `WriteFrame` was already evaluated during `BlockRun` (for source blocks requiring constraint forces or accelerations) and no hook subsequently mutated loads or parameters, `Record()` reuses that frame without recomputing `msim-core` results.
- **Zero-Allocation Guarantee:** `StepOnce()` performs zero heap allocations on the steady-state path—including all four external output sinks and `ScopeRing` updates—verified continuously by `simalloc_test` (the sole exception is when an actuated parameter dynamically changes and forces driver expressions to recompile).
- **Infinite Play Mode (`SimStartOptions::Infinite`, `IsInfinite()`, `SetInfinite()`):**
  - When infinite play is active, `GetTotalSteps()` returns `0` while `mEndSteps = min(countSteps(EndTime, StepSize), MaxRunSteps)` is retained internally.
  - Starting in infinite mode does not fail if `EndTime / StepSize > MaxRunSteps`, and preserves the caller's `RecordEvery` stride instead of pre-thinning in advance.
  - `StepOnce()` continues stepping past `EndTime` until stopped or `SetInfinite(false)` is called. Toggling `SetInfinite(false)` mid-run while `RUNNING` or `PAUSED` with `GetStepCount() >= mEndSteps` immediately transitions to `SimState::FINISHED`, resets `mAccumulator = 0.0`, and fires `FinishHooks()` (`SimRunHooks::OnRunFinish`, idempotently guarded by `mHooksFinished` so external output sinks flush and close immediately). Toggling `false -> true` does not reopen an already `FINISHED` run.
- **Dynamic Recording Toggle (`SimStartOptions::Record`, `IsRecording()`, `IsRecordingFull()`, `SetRecording()`):**
  - **Deferred `ContactLog` Reservation:** `BeginRecording` defers `ContactLog::Reserve` (30 MiB for default 262,144 × 120-byte events, guarded by `mContactLogReserved`) until recording is active—either at start or lazily on the first `SetRecording(true)` call. Starting with `Record == false` also skips step-0 `Record()`.
  - **$O(1)$ Memory Streaming:** While `Record == false`, Jolt narrow-phase collision detection, penalty forces, `ForceSystem`, `ScriptRun`, and `BlockRun` (including live `ScopeRing` updates and external output sinks) execute normally with **$O(1)$ memory and zero heap allocations per step**, skipping all `SimRecording` and `ContactLog` appends.
  - **Burst Capture & Auto-Pause on Full Buffer:** Toggling recording `OFF -> ON` mid-run appends new frames onto the existing `SimRecording` without discarding previously recorded burst segments. If `SimRecording::Append` (default **256 MiB** budget, range 64 KiB – 1 GiB) or `ContactLog::Append` fills in **infinite mode**, `SimRunner` sets `mRecordingEnabled = false`, `mRecordingFull = true`, logs a warning, and **continues running** without failing (in **finite mode**, buffer exhaustion transitions to `SimState::FAILED` and invokes `FinishHooks()`). In finite mode, `SimRunner` still auto-computes an evenly spaced `RecordEvery` stride up front when a full run would exceed `MemoryLimit`.
- **Tolerance-Safe Binary-Search Time Lookup:** Because toggling recording off and on mid-run produces monotonic but non-contiguous timestamps in `SimRecording`, time-to-sample queries use binary search rather than uniform-stride index arithmetic:
  - `sampleAtTime()` (`editor/src/playback.cpp`) performs an upper-bound binary search using tolerance $\text{tol} = 10^{-9} \cdot \max(\Delta t_{\text{sample}}, 10^{-12})$ to return the last sample satisfying $t_i \le t + \text{tol}$.
  - `results.sample` with `"time"` (`editor/src/simcommands.cpp`) performs a lower-bound binary search and selects the nearest timestamp between `lo - 1` and `lo` (picking `lo` on exact ties).

### 2.7 Standalone System Matrix & SVD Inspector (`jacobian.h`)

`SimJacobianModel` builds `msim-core`'s planar or spatial `systemdata` directly from `planModel` *without* rejecting overconstrained, redundant, or rank-deficient mechanisms. It evaluates all **six `SimMatrixKind` tables** at any simulation frame or initial configuration:

| `SimMatrixKind` | Dimensions | Mathematical Contents |
|---|---|---|
| `JACOBIAN` | $J \times B$ | Constraint Jacobian $\mathbf{\Phi}_q$ (denoted $\mathbf{C}_q$ in `msim-core`) |
| `MASS` | $B \times B$ | Generalized mass/inertia matrix $\mathbf{M}$ |
| `AUGMENTED` | $(B+J) \times (B+J)$ | Augmented KKT system matrix $\mathbf{A} = \begin{bmatrix}\mathbf{M} & \mathbf{C}_q^T \\ \mathbf{C}_q & \mathbf{0}\end{bmatrix}$ |
| `FORCES` | $B \times 4$ | Generalized force & acceleration columns $[\mathbf{Q}_e,\; \mathbf{Q}_c,\; \mathbf{Q}_{\text{net}},\; \ddot{\mathbf{q}}]$ |
| `CONSTRAINT_RHS` | $J \times 6$ | Constraint equations & multipliers $[\mathbf{C},\; -\mathbf{C}_t,\; \dot{\mathbf{C}},\; \boldsymbol{\gamma},\; \mathbf{Q}_{d,\text{stab}},\; \boldsymbol{\lambda}]$ |
| `SYSTEM_RHS` | $(B+J) \times 3$ | Linear solve diagnostics $[\text{RHS},\; \text{Sol},\; \text{Res} = \mathbf{A}\mathbf{x} - \mathbf{b}]$ |

Helper routines provide `EvaluateMatrixCellSeries` (extracting time-histories of arbitrary matrix entries across a recording) and `ComputeMatrixMetrics`, which runs a **bounded one-sided Jacobi SVD** (capped at `MaxJacobianSvdDim = 128`, `MaxJacobiSweeps = 30`) to report singular values, numerical rank, and condition number, alongside diagonal spectra for $\mathbf{M}$ and $O(N)$ residual norms.

---

## 3. `mse::analysis` — Signals, FFT Spectra & Signal Blocks (`msim-gui/engine/include/mse/analysis/`)

`analysis` operates purely on `SimRecording` (for post-processing) and via `SimRunHooks` (for live closed-loop `BlockRun`).

### 3.1 `SignalCatalogue`, Energy Balance & CSV Export (`signals.h`)

- **Canonical Signal Naming:** `SignalCatalogue` indexes every recorded channel under `<object>.<property>.<variable>` (plus `time`, `system.energy.*`, and `block.<name>.value` / `block.<name>.value1` … `block.<name>.value<n>` for vector blocks; bracketed `<name>[<e>]` notation is used only for plot and scope display labels).
- **Post-Hoc Point Kinematics (`evaluatePoint`):** Evaluates position, velocity, and acceleration of any arbitrary body-fixed point directly from recorded body states without re-running the simulation.
- **System Energy Audit (`computeEnergy`):** Computes kinetic energy, gravitational potential energy, elastic spring energy, total mechanical energy, trapezoidal-integrated dissipated and external work, and the resulting energy balance drift.
- **Derived Expressions & Export:** Evaluates user-defined algebraic combinations of recorded channels via `Expression::Evaluate(t, values)` and exports RFC-4180 CSV files capped at **256 MiB**.

### 3.2 Arbitrary-Length Spectral Analysis (`spectrum.h`)

`fourierTransform` computes exact discrete Fourier transforms for **any** sample count $N$:

- Uses radix-2 Cooley-Tukey FFT when $N$ is a power of two;
- Falls back transparently to **Bluestein's chirp-z algorithm** for non-power-of-two lengths, avoiding zero-padding leakage artifacts.

`computeSpectrum` supports five analysis windows (`rectangular`, `hann`, `hamming`, `blackman`, `flat_top`) and returns coherent-gain-normalized single-sided amplitude and cosine-phase spectra.

### 3.3 Signal Block Compilation, Vector Width Lattice (`E1`–`E7`), `ScopeRing` & Execution (`blockplan.h`, `blockrun.h`)

`msim-gui` includes **37 `BlockKind`s** grouped across six functional roles:

| Category | `BlockKind` Values (37 total) |
|---|---|
| **Sources & Generators (8)** | `SOURCE`, `CONSTANT`, `PARAMETER`, `STEP`, `RAMP`, `SINE`, `PULSE`, `CLOCK` |
| **Algebraic & Routing (13)** | `GAIN`, `BIAS`, `SUM`, `PRODUCT`, `DIVIDE`, `ABS`, `MIN`, `MAX`, `SATURATION`, `DEAD_ZONE`, `COMBINE`, `SWITCH`, `EXPRESSION` |
| **Dynamic / Stateful / Discrete (9)** | `DERIVATIVE`, `INTEGRATOR`, `LOW_PASS`, `PID`, `RATE_LIMITER`, `RELAY`, `UNIT_DELAY`, `TIME_DELAY`, `ZOH` |
| **Embedded Script (1)** | `SCRIPT` (evaluated via pure-virtual `BlockScriptEvaluator` $\to$ `LuaBlockScriptEvaluator`) |
| **Internal Sinks & Feedback (2)** | `SCOPE` (plotting/inspection sink + live `ScopeRing`), `ACTUATOR` (writes back into `SimModel`) |
| **External Output Sinks (4)** | `FILE_OUTPUT` (`file_output`), `SOCKET_OUTPUT` (`socket_output`), `MQTT_OUTPUT` (`mqtt_output`), `ROS2_OUTPUT` (`ros2_output`) |

#### Topological Compilation, Delaying Cuts & External Output Sink Planning (`buildBlockPlan`)

`buildBlockPlan` validates at most `MaxBlocks = 1024` blocks and executes **Kahn's topological sort** (breaking ties deterministically by scene order). Incoming edges to the four **delaying blocks**—`INTEGRATOR`, `LOW_PASS`, `UNIT_DELAY`, and `TIME_DELAY`—are cut during dependency ordering so closed-loop feedback diagrams compile cleanly. Any remaining cycle is rejected as an algebraic loop with the exact cycle members reported.

Each `SOURCE` block resolves its channel(s) to one of eight `BlockSourceKind`s: `FRAME`, `NEGATED_FRAME`, `POSITION` (direct dynamic state read without `WriteFrame`), `VELOCITY`, `POINT` (body-local POI), `SPRING` (elastic energy or dissipated power), `DRIVER_TARGET` ($f, f', f''$), or `FORCE_MAGNITUDE` (Euclidean norm of a recorded `ForceComponent`).

All four external output sinks (`isExternalOutputBlock(kind) == true`) have `hasBlockOutput(kind) == false`, so `PlannedBlock::Width == 0` and `PlannedBlock::Channel == -1` (they are never recorded as `block.<name>.value` channels in `.msimres` and cannot feed downstream blocks). Each accepts `1..8` inputs combining up to `MaxOutputChannels = 64` scalar channels; `inferBlockWidths` enforces the 64-channel cap and gathers qualified channel labels for `resolveOutputChannels`.

#### Vector Signal Width Inference Lattice (`E1`–`E7`)

Vector signal widths ($1 \dots 16$, where `MaxSignalWidth = 16`) are **never stored in `.msim` files**; instead, `inferBlockWidths` (`mse/scene/blockwidths.h`) computes them deterministically from wiring topology via a monotone fixed-point worklist over the 19-element lattice:

$$
\text{UnknownWidth}\;(0) \;<\; 1 \;<\; 2 \;<\; \dots \;<\; 16 \;<\; \text{OverflowWidth}\;(17) \;<\; \text{InvalidWidth}\;(18)
$$

Because every node's width can rise monotonically at most 18 times, the worklist is guaranteed to terminate in at most $18 \times (\text{blocks} + \text{links})$ steps. An iterative **Tarjan SCC** pass then resolves pure delaying feedback loops whose external inputs are absent to width `1` and detects unbounded width growth through `COMBINE` cycles. Validation surfaces seven distinct width/indexing diagnostics (in addition to the `MaxOutputChannels = 64` cap on external output sinks):

| Error Code | Source | Trigger Condition |
|---|---|---|
| **E1** | `blockwidths.h` | Incompatible non-scalar input widths connected to the same multi-input block (scalar width `1` broadcasts cleanly to any vector width $w$; two distinct widths $w_1 \neq w_2$ with $w_1, w_2 > 1$ fail). |
| **E2** | `blockwidths.h` | A `Block.elements` 1-based element index exceeds the producing block's inferred width. |
| **E3** | `blockwidths.h` | A `COMBINE` block's summed output width exceeds `MaxSignalWidth` (`16`) outside a feedback loop. |
| **E4** | `blockwidths.h` | An `ACTUATOR` block receives a vector signal (width $> 1$). |
| **E5** | `blockwidths.h` | A `SCOPE` block's total summed input element count exceeds `MaxScopeValues` (`16`). |
| **E6** | `blockwidths.h` | A feedback loop passes through a `COMBINE` block, causing unbounded width growth. |
| **E7** | `blockrules.h` | Malformed `Block.elements` key or non-integer / out-of-range element index. |

#### Zero-Allocation Execution, `ScopeRing`, External Sinks & Actuator Feedback (`BlockRun`)

`BlockRun` pre-allocates all output buffers and internal block states (`mOutputs`, `mStates`, `mPidStates`, `mRelayOn`, `mZohSampleIndex`, and circular `mDelayRings` capped at `MaxDelaySamples = 65536`) once at simulation start. Each element $i$ of a vector block reads input $k$ at flat index `InputValues[k] + i * InputSteps[k]`, where `InputSteps[k] == 0` implements zero-cost scalar broadcast or single-element extraction and `InputSteps[k] == 1` steps across a vector input.

- **Actuator Feedback (`BlockRun::Actuate()`):** After evaluating all blocks in topological order, `Actuate()` closes the loop by writing scalar actuator outputs across the **10 `ActuatorQuantity` targets** back into `SimModel`:
  - **Body Wrenches (6):** `FORCE_X`, `FORCE_Y`, `FORCE_Z`, `TORQUE_X`, `TORQUE_Y`, `TORQUE_Z` $\to$ `SimModel::SetBlockForce` (world frame, Layer 3).
  - **Spring-Damper Parameters (3):** `SPRING_ACTUATOR_FORCE`, `SPRING_STIFFNESS`, `SPRING_DAMPING` $\to$ `SimModel::SetSpringDamper`.
  - **Scene Parameters (1):** `PARAMETER` $\to$ `setRunParameter` (range-checked, propagating live to `RUN`-bound fields and driver expressions).
- **Live Zero-Alloc `ScopeRing` (`mse::ScopeRing`, `blockrun.h/.cpp`):** In `BlockRun::OnPrepare`, `BlockRun` reserves one circular `ScopeRing` of `Capacity = 2048` samples (`Times[2048]` + flat `Values[2048 * Width]`, plus shared `mScopeScratch`) for every `BlockKind::SCOPE` block. `OnRunBegin` resets `Head = 0` and `Count = 0` via `Clear()` without deallocating. At the end of every `BlockRun::Pass()`, `Push(t, values)` appends the latest sample (padding missing channels with `NaN`) and increments `WriteCount` with **0 heap allocations**, regardless of whether `SimRunner::IsRecording()` is enabled. Editor Scope panels and diagram scope previews query `BlockRun::FindScopeRing(blockId)` and linearize oldest-to-newest via `CopyOrdered()` (cached by `WriteCount`) whenever recording is off or empty.
- **External Output Sink Emission (`BlockRun::EmitOutputs` & `OnRunFinish`):** `OnPrepare` pre-reserves per-sink formatting scratch buffers (`TextBuf`, `PacketBuf`, `WireBuf`) so CSV/TSV/JSON/Binary, UDP/TCP, MQTT 3.1.1, and ROS 2 emission execute with **0 heap allocations per step**. Rate decimation skips samples when `output_interval > 0` and $(t - t_{\text{last}}) < \text{output\_interval} - 10^{-12}$; dry-run mode (`EnableExternalOutputs == false`) still formats into scratch buffers for exact byte-count telemetry without touching disk or sockets. `SimRunHooks::OnRunFinish()` (idempotent across `FINISHED`, `FAILED`, `OnRunEnd`, and `~BlockRun()`) flushes files and performs graceful MQTT `DISCONNECT` / rosbridge `unadvertise` + WebSocket Close teardown immediately upon run completion.

For complete wire-format specifications, `NetSocket` transport behavior, MQTT 3.1.1 and ROS 2 schemas, and `msim_sdk` host integration, see [External Output Sinks & C/C++ SDK](external-io-and-sdk.md).

---

**Next:** [Lua 5.4 Scripting & Deterministic Sandbox](scripting-and-sandbox.md) | **Previous:** [Core, Scene ECS, Assets & File Formats](engine-core-scene-assets.md)
