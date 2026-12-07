# Ecosystem Architecture & Cross-Repository Connection Map

The **msim** ecosystem is architected as a clean, strictly layered C++20 stack spanning three independent public repositories:

1. **[`msim-mathlib`](mathlib/index.md)** (`v0.6.1`) — zero-dependency, column-major linear algebra, 2D/3D rotation conversions, dense direct solvers, fixed-step RK4 integration, and composite quadrature (`namespace ml`).
2. **[`msim-core`](msim-core/index.md)** (`v0.7.1`) — headless 2D planar and 3D spatial constrained multibody dynamics and kinematics kernel built directly on `msim-mathlib` (`namespace msim`, `msim::planar`, `msim::spatial`).
3. **[`msim-gui`](msim-gui/index.md)** (`v0.1.0`) — interactive Vulkan PBR desktop editor, ECS scene and file formats, Jolt narrow-phase penalty collision, signal-block dataflow engine, deterministic Lua 5.4 sandbox, JSON-RPC / MCP agent interface, and self-contained standalone simulator runtime (`namespace mse`, `mse::protocol`, `mse::editor`, `mse::runtime`).

Each layer can be built, tested, and consumed independently, while sharing a unified **bit-for-bit IEEE-754 determinism** and **zero-allocation hot-path** engineering contract.

---

## Repository & Target Summary

| Repository | Version | Primary CMake Target(s) | C++ Namespace(s) | Python Module | Role |
|---|---|---|---|---|---|
| `msim-mathlib` | `v0.6.1` | `mathlib::mathlib` (`STATIC`) | `ml` | `mathlib_py` | Column-major static/dynamic matrices, rotations & Shepperd Euler parameters, scaled-partial-pivoting LU, paired-column Cholesky, RK4, quadrature |
| `msim-core` | `v0.7.1` | `msim-core::msim-core` (`STATIC`) | `msim`, `msim::planar`, `msim::spatial` | `msim_core_py` | Rigid bodies, 2D/3D kinematic joints & motion drivers, linear spring-dampers, Baumgarte-stabilized DAE RK4 solver, Schur-complement KKT solver, 2D Newton–Raphson kinematics |
| `msim-gui` | `v0.1.0` | `mse_engine`, `mse_protocol`, `mse_corejson`, `mse_editorlib`, `mse_runtimelib` (`STATIC`); `msim-editor`, `msim-runtime`, `msimctl` (`EXECUTABLE`) | `mse`, `mse::protocol`, `mse::editor`, `mse::runtime` | — | EnTT scene & reflection, `.msim`/`.msimb`/`.msimres`/`.msimpak` formats, Jolt contact, `ForceSystem`, 33 signal blocks, Lua 5.4 sandbox, Vulkan/NVRHI PBR renderer, 18-panel editor, JSON-RPC/MCP server, standalone exporter |

---

## Full-Stack Architecture Diagram

The diagram below traces every CMake library boundary, executable, third-party integration point, and external client interface across all three repositories.

```mermaid
flowchart TB
    subgraph L1["Repository 1: msim-mathlib (v0.6.1, namespace ml)"]
        ML["mathlib::mathlib\nStaticMatrix, DynamicMatrix, Rotation\nLU, Cholesky, RK4, Quadrature"]
        MLPY["mathlib_py\n(optional pybind11 + NumPy)"]
        ML --> MLPY
    end

    subgraph L2["Repository 2: msim-core (v0.7.1, namespace msim)"]
        CORE["msim-core::msim-core\n2D & 3D SimEnvironment, Constraints,\nDrivers, SpringDampers, schurSolve"]
        COREPY["msim_core_py\n(optional pybind11 + NumPy)"]
        CORE --> COREPY
    end

    ML -->|"FetchContent (v0.6.1)\nPUBLIC link"| CORE

    subgraph L3["Repository 3: msim-gui (v0.1.0)"]
        subgraph ENG["mse_engine (namespace mse)"]
            direction TB
            DATA["Data & Simulation Branch\ncore -> scene -> asset -> physics (Jolt)\n-> sim (modelbuild, jacobian, ForceSystem)\n-> analysis (signals, FFT, BlockRun)\n-> script (Lua 5.4 sandbox)"]
            REND["Rendering & App Branch\ncore -> scene -> asset\n-> render (Vulkan / NVRHI PBR, FrameGraph)\n-> app (GLFW, Dear ImGui, Theme)"]
        end

        PROTO["mse_protocol (namespace mse::protocol)\nLineFramer, Base64, AF_UNIX sockets"]
        CJSON["mse_corejson (namespace mse)\nStandalone JSON helpers"]

        EDLIB["mse_editorlib (namespace mse::editor)\nEditorSession, CommandRegistry, UndoStack,\n18 Panels, Diagram, ImPlot, RpcServer,\nMcpServer, TransportHub, Exporter"]
        RTLIB["mse_runtimelib (namespace mse::runtime)\nRuntimePlayer, PlayerLayer,\nPackReader / PackFileSource"]

        EDBIN["msim-editor\n(Desktop & Headless GUI)"]
        RTBIN["msim-runtime\n(Standalone Exported Player)"]
        CTLBIN["msimctl\n(Lightweight Socket CLI)"]
    end

    CLIENTS["External Automation\nAI Agents (MCP 2025-06-18)\nJSON-RPC 2.0 Scripts (stdio / AF_UNIX)"]

    CORE -->|"FetchContent (v0.7.1)\nPRIVATE link (only modelbuild.cpp & jacobian.cpp)"| DATA
    DATA --> EDLIB
    REND --> EDLIB
    PROTO --> EDLIB
    CORE -->|"PUBLIC link"| EDLIB
    EDLIB --> EDBIN

    DATA --> RTLIB
    REND --> RTLIB
    RTLIB --> RTBIN

    PROTO --> CTLBIN
    CJSON --> CTLBIN

    CTLBIN -->|"AF_UNIX JSON-RPC"| EDBIN
    CLIENTS -->|"stdio / MCP / AF_UNIX"| EDBIN
    EDBIN -.->|"Byte-for-byte copy +\n[.msimpak][32B trailer]"| RTBIN
```

---

## CMake `FetchContent` Wiring & Build-Time Contracts

All three repositories require **CMake $\ge 3.28$** and **C++20** (`CMAKE_CXX_STANDARD 20`, `CMAKE_CXX_STANDARD_REQUIRED ON`). `msim-mathlib` and `msim-core` default `CMAKE_BUILD_TYPE` to `Release` (`-O3 -DNDEBUG`) when configured top-level without an explicit build type and leave `CMAKE_CXX_EXTENSIONS` at its CMake default; `msim-gui` does not force a default `CMAKE_BUILD_TYPE` (relying on its `CMakePresets.json` presets or an explicit build type) and sets `CMAKE_CXX_EXTENSIONS OFF`.

### Dependency Pinning and Local Overrides

`msim-gui` pins `msim-core` at `GIT_TAG v0.7.1` via `FetchContent`, and `msim-core` in turn pins `msim-mathlib` at `GIT_TAG v0.6.1`. Both `msim-mathlib` and `msim-core` export installable CMake packages whose version files use `COMPATIBILITY SameMinorVersion` to match `0.x` semantic versioning (`msim-gui` is an application repository and does not install a CMake package).

When developing across local checkouts of all three repositories without network fetches, standard CMake `FetchContent` source overrides redirect the build graph cleanly:

```bash
cmake -S msim-gui -B build \
  -DFETCHCONTENT_SOURCE_DIR_MSIM_CORE=/path/to/msim-core \
  -DFETCHCONTENT_SOURCE_DIR_MATHLIB=/path/to/msim-mathlib
```

### Compiler Discipline & Reproducibility

Every repository enforces a shared set of compiler and floating-point rules:

- **No `-ffast-math` and no architecture-specific `-march=*` flags:** Performance comes from contiguous column-major memory layouts, zero-allocation loops, and sparse structural patterns rather than algebraic reassociation. Third-party Jolt Physics even has its `INTERFACE_COMPILE_OPTIONS` cleared in `msim-gui` so no floating-point flags can leak into `mse_engine`.
- **Private warning flags:** Each target enables strict warnings internally (`/W4 /permissive-` on MSVC/`clang-cl`; `-Wall -Wextra -Wpedantic -Wshadow -Wconversion` on GCC/Clang, with optional `*_WARNINGS_AS_ERRORS`) without exporting them to downstream consumers.
- **No C++ exceptions on simulation paths:** Neither `msim-mathlib` (save `StaticMatrix::at`), `msim-core`, nor `msim-gui` project code throws C++ exceptions during stepping. Errors are communicated via sentinel values, status structs, or `std::optional` / `bool` returns; exceptions from third-party libraries (such as `nlohmann/json`) are caught at wrapper boundaries.
- **Fixed-width integer types:** Public interfaces standardize on `<cstdint>` (`uint32_t`, `int32_t`, `uint64_t`) across all three layers.

---

## Strict Isolation & Layering Boundaries

Automated boundary tests in both `msim-core` (`tests/boundary/`) and `msim-gui` (`tests/boundary/`, `tests/unit/runtime_link`) statically and at link time enforce clean architectural firewalls:

| Boundary | Enforced Invariant | Architectural Payoff |
|---|---|---|
| **Headless `msim-core`** | Zero dependency on Vulkan, OpenGL, GLFW, raylib, X11, Wayland, ImGui, or wall-clock timers (`<chrono>`, `clock()`). Private `src/constants.h` keeps `PI` out of public headers. | `msim-core` embeds cleanly into headless servers, Python notebooks, C++ tools, and `msim-gui` without windowing or macro conflicts. |
| **Data vs. Render split in `mse_engine`** | `physics`, `sim`, `analysis`, and `script` never include `render` or `app`; `render` and `app` never include `physics`, `sim`, `analysis`, or `script`. | Simulation, collision, signal blocks, FFT analysis, and Lua scripting run 100% headlessly without a GPU or Vulkan loader. |
| **`msim-core` firewall inside `mse_engine`** | Only `engine/src/sim/modelbuild.cpp` and `engine/src/sim/jacobian.cpp` include `"msim/..."` headers; no `mse/sim/*.h` header exposes any `msim` type. Every `msim-core` call runs under `CoutCapture` (240-byte `std::streambuf` interceptor). | Prevents `msim-core`'s `std::cout` diagnostics from corrupting `msim-editor`'s stdout JSON-RPC/MCP stream and decouples GUI components from solver internals. |
| **Jolt Physics firewall** | Only `engine/src/physics/*.cpp` includes Jolt headers; no `JPH::` type leaks into `mse/physics/*.h`. Only shapes, GJK/EPA narrow phase, and queries are used (never Jolt's solver or job system). | Multibody dynamics remain 100% governed by `msim-core`'s DAE solver while Jolt provides deterministic narrow-phase contact geometry. |
| **Lua 5.4 firewall** | Only `engine/src/script/*.cpp` includes Lua C headers. `analysis` calls script blocks through the pure-virtual `BlockScriptEvaluator` interface. `io`, `os`, `package`, and `debug` C libraries are never even compiled or linked. | Guarantees a deterministic, memory- and instruction-bounded sandbox where Lua `longjmp` errors can never unwind past live C++ destructors. |
| **Runtime vs. Editor firewall** | `mse_runtimelib` links `mse_engine` only — no `editor/`, no `mse_protocol`, no `implot`, no Lucide icons, and zero filesystem scene reads (all assets come exclusively through `PackFileSource`). | Exported standalone simulators remain compact (~8.33 MB stripped on Linux GCC 15 Release) and execute bit-for-bit identically to `msim-editor`. |

---

## End-to-End Dataflow Trace of a Simulation Step

To see how all three repositories cooperate at runtime, trace a complete lifecycle from an interactive edit or agent command through a single dynamic simulation step and back onto the screen.

```mermaid
sequenceDiagram
    participant User as Editor UI / msimctl / MCP
    participant Cmd as CommandRegistry & UndoStack
    participant Scene as EnTT Scene (Document)
    participant Runner as mse::SimRunner (Scene::Clone)
    participant Build as modelbuild.cpp (mse::SimModel)
    participant Core as msim-core (SimEnvironment)
    participant Math as msim-mathlib (RK4, LU, Cholesky)
    participant Hooks as PhysicsWorld (Jolt) / ForceSystem / Lua / BlockRun
    participant Rec as SimRecording & ResultsCache
    participant View as ImPlot / Matrices / Vulkan Viewport

    User->>Cmd: Edit property or invoke sim.run
    Cmd->>Scene: Apply SceneEdit (records UndoStack, bumps ModelSerial)
    Cmd->>Runner: startScriptedRun(Scene)
    Runner->>Build: prepareStartScene() + applyBindings() -> SimModel::Create()
    Build->>Core: Populate bodies, joints, drivers, SDAs -> SimBegin()
    Note over Core: recordCqPattern() + recordFreeSystem() (resting fixed-body elimination)

    loop Each Simulation Step (SimRunner::StepOnce — zero heap allocations)
        Runner->>Build: SimModel::Step() (under CoutCapture)
        Build->>Core: SimEnvironment::Step()
        loop Substeps n = max(1, round(stepSize / 0.001))
            Core->>Math: mRK4.Step(odefun, t_k, h, Y)
            loop 4 RK4 Stages (K1, K2, K3, K4)
                Core->>Core: Assemble C, Cq, Qd (Baumgarte), Qe
                Core->>Math: schurSolve(W = Cq M^-1 Cq^T) via ml::LU (J<12) or ml::Cholesky (J>=12)
                Math-->>Core: Initial solve + 1-step augmented iterative refinement (fallback: full KKT ml::LU)
            end
        end
        Core-->>Build: Updated state (q, qd, Y, t)
        Runner->>Hooks: 1. UpdateContacts() — Jolt narrow-phase + penalty law
        Hooks->>Build: SetContactForce()
        Runner->>Hooks: 2. UpdateForces() — ForceSystem (drag, bushing, friction, torsion)
        Hooks->>Build: SetElementForce()
        Runner->>Hooks: 3. SimRunHooks::OnStep() — ScriptRun (Lua) then BlockRun (33 blocks + actuators)
        Hooks->>Build: SetScriptForce() / SetBlockForce() / setRunParameter()
        Note over Build: ApplyTotalForce() sums touched layers -> msim::Simulation::SetBodyForce()
        Runner->>Rec: SimModel::WriteFrame() via EvaluateResults() -> SimRecording
    end

    Rec->>View: ResultsCache memoizes signals, POI kinematics, FFT & matrix tables
    View->>User: FrameGraph PBR render + mechanism shapes/wires + ImPlot curves
```

### Step-by-Step Breakdown

1. **Authoring & Command Dispatch (`mse::editor`)**
   Every UI click, gizmo drag, property edit, or remote JSON-RPC / MCP call executes a registered command in `CommandRegistry` (~185 commands). Mutations are applied as primitive `SceneEdit` records on the EnTT-backed `Scene` and pushed to `UndoStack`, advancing `StateSerial`, `DocumentSerial`, and `ModelSerial` (which marks any prior results stale).

2. **Model Compilation (`engine/src/sim/modelbuild.cpp`)**
   Starting a run invokes `startScriptedRun`, which clones the document (`Scene::Clone()`) so the authored scene is never mutated, applies the active start state (`prepareStartScene`) and parameter bindings (`applyBindings`), and translates the ECS components into either `msim::planar::SimEnvironment` (2D) or `msim::spatial::SimEnvironment` (3D). Ground is always placed at body index `0`. Symbolic driver expressions (`mse::Expression`) compile to allocation-free postfix bytecode with forward-mode automatic differentiation for $(f, f', f'')$ and bind to `msim-core`'s context-pointer driver callbacks. Calling `SimBegin()` records the sparse column-run pattern of the constraint Jacobian (`recordCqPattern`) and identifies resting fixed bodies (`recordFreeSystem`) for exact elimination.

3. **Core DAE Step (`msim-core` + `msim-mathlib`)**
   `SimRunner::StepOnce()` advances `SimModel::Step()` under `CoutCapture`. Inside `msim-core`, each macro step subdivides into $n = \max(1, \operatorname{round}(\Delta t / 0.001))$ substeps of size $h = \Delta t / n$ with drift-free timestamps $t_k = t_{\text{start}} + k h$. Each substep calls `ml::RK4::Step`, executing four evaluations of the constrained equations of motion:

   $$
   \begin{bmatrix}
   \mathbf{M} & \mathbf{C_q}^T \\
   \mathbf{C_q} & \mathbf{0}
   \end{bmatrix}
   \begin{bmatrix}
   \ddot{\mathbf{q}} \\
   \boldsymbol{\lambda}
   \end{bmatrix}
   =
   \begin{bmatrix}
   \mathbf{Q_e} \\
   \boldsymbol{\gamma}^*
   \end{bmatrix}
   $$

   where $\boldsymbol{\gamma}^* = \boldsymbol{\gamma} - 2\alpha\dot{\mathbf{C}} - \beta^2\mathbf{C}$ applies Baumgarte stabilization. Whenever the diagonal mass matrix $\mathbf{M}$ is finite and nonzero, `msim::schurSolve` reduces the $(B + J) \times (B + J)$ saddle-point KKT system to the $J \times J$ Schur complement $\mathbf{W} = \mathbf{C_q}\mathbf{M}^{-1}\mathbf{C_q}^T$, dispatching by constraint count $J$ to `ml::LU` ($J < 12$) or lower-triangular `ml::Cholesky` ($J \ge 12$), followed by one step of augmented iterative refinement reusing the same factorization. If any mass is zero or $\mathbf{W}$ fails the `1e-12` pivot check, it falls back seamlessly to factoring the full augmented KKT matrix via `ml::LU`.

4. **Post-Step Extensions & Four-Layer External Forces (`mse::physics`, `mse::sim`, `mse::script`, `mse::analysis`)**
   After the core DAE substep loop completes, `SimRunner::StepOnce()` runs the coupled subsystems in fixed deterministic order:
   - **Jolt Narrow-Phase Collision & Penalty Contact (`UpdateContacts`):** Updates normalized double-to-single localized collider poses in `PhysicsWorld`, logs `BEGIN`/`END` contact events, and computes series-stiffness penalty forces with $0.85\,h\,v$ depth lookahead (`SetContactForce`).
   - **Multibody Force Elements (`UpdateForces`):** Evaluates enabled `ForceComponent` wrenches — applied forces/torques, torsional spring-dampers, 6-DOF bushings, aerodynamic drag, and regularized Coulomb/viscous friction (`SetElementForce`).
   - **Run Hooks (`SimRunHooks::OnStep`):** Runs `ScriptRun` first (Lua 5.4 `on_collision_begin`/`end`, `on_fixed_update(dt)`, `SetScriptForce`), then `BlockRun` second (33 signal block kinds in Kahn topological order, actuating forces via `SetBlockForce`, spring-dampers via `SetSpringDamper`, or parameters via `setRunParameter`).
   - **Additive Force Composition (`ApplyTotalForce`):** Sums only layers that have been touched onto each body's constant load + gravity and writes the net wrench into `msim-core` via `msim::Simulation::SetBodyForce`. Models without extra layers skip untouched additions completely and step **bit-for-bit identically** to standalone `msim-core`.

5. **Recording, Caching & Rendering (`SimRecording`, `ResultsCache`, `SceneRenderer`)**
   `SimModel::WriteFrame()` queries `msim::Simulation::EvaluateResults()` and packs positions, velocities, accelerations, forces, multipliers, constraint residuals, joint reactions, spring-damper telemetry, force-element wrenches, and signal-block outputs into a block-allocated `SimRecording` (exportable as `.msimres` v1–v5 with per-section CRC-32). The editor's `ResultsCache` memoizes evaluated signal curves, point-of-interest kinematics, FFT spectra, and all six `SimMatrixKind` inspection tables, while the Vulkan/NVRHI `SceneRenderer` draws the live or playback scene copy through its declarative `FrameGraph`.

---

## Where to Go Next

- **[`msim-mathlib` Internals](mathlib/index.md)** — CMake build, Python bindings, [Matrices & Rotations](mathlib/matrices-and-rotations.md), and [Linear Solvers, RK4 & Quadrature](mathlib/solvers-and-integrators.md).
- **[`msim-core` Theory & Engine Course](msim-core/index.md)** — Seven-lecture graduate multibody dynamics manual deriving every equation in `msim-core` from first principles, including [Lecture 6: DAE Solvers & Schur Reduction](msim-core/06-dae-solvers-and-stabilization.md) and [Lecture 7: C++ & Python API](msim-core/07-software-architecture-and-api.md).
- **[`msim-gui` Architecture](msim-gui/index.md)** — Deep dive into `mse_engine`, [Physics, Simulation Bridge & Signal Blocks](msim-gui/simulation-physics-signals.md), Lua sandboxing, Vulkan PBR rendering, and [Editor, Agent Protocol & Standalone Runtime](msim-gui/editor-protocol-runtime.md).
- **[`msim-gui` User Guide](../user-guide/index.md)** — Practical handbook for building, analyzing, scripting, and exporting simulations, plus the [43-Model Example Library](../user-guide/examples/index.md).
