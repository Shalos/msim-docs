# Lecture 7: `msim-core` Software Architecture, Public C++ & Python APIs, Built-in Models & Implementation Notes

*Part of the [`msim-core` Theory & Engine Course](index.md) · Previous: [Lecture 6: DAE Solvers, Stabilization & Schur Reduction](06-dae-solvers-and-stabilization.md) · Next Part: [`msim-gui` Architecture](../msim-gui/index.md)*

---

## 1. Architecture Overview & Source Map

Having derived the complete mathematical foundation of `msim-core` across Lectures 1–6, this final lecture serves as the **software engineering reference** for `msim-core` (`v0.7.1`, built on `msim-mathlib` `v0.6.1`).

`msim-core` is designed as a **strictly headless, deterministic C++20 static library** (`msim-core::msim-core`):

- **Zero UI, graphics, or wall-clock dependencies:** Automated boundary checks (`tests/boundary/`, `tools/check_boundary.{sh,py}`, `tools/check_symbols.{sh,py}`, `tests/cpp/determinism.cpp`) enforce that no header or object file touches raylib, Vulkan, OpenGL, X11, Wayland, ImGui, or `<chrono>` / wall-clock timers.
- **No C++ exceptions in the solver core:** Invalid inputs and singular solves report diagnostics to `std::cout` and leave the solver state safe (Python bindings translate validation checks into standard Python exceptions).
- **Zero-allocation warm stepping:** After `SimBegin()` sizes matrices and records sparsity/elimination patterns, warm calls to `Step()` perform **0 heap allocations** (enforced by `test_allocations`).
- **Stateless function-pointer joint dispatch:** Joints do not use virtual inheritance per constraint row; each `JointData<double>` carries a stateless `CalcMatrices` function pointer (or `CalcContextMatrices` for context-aware drivers), avoiding vtable indirection and keeping joint arrays flat in `std::vector`.

### 1.1 Complete Header & Source Map

| Layer | Repository-Relative Path | Key Symbols & Responsibilities |
|---|---|---|
| **Public Common API** | `msim-core/include/msim/simulation.h` | Abstract `msim::Simulation` interface (stepping, state views, `SetBodyForce`, `SetStabilization`, `EvaluateResults`) |
| | `msim-core/include/msim/results.h` | `msim::Results` diagnostic snapshot struct (velocities, accelerations, reactions, constraint errors, SDA states) |
| | `msim-core/include/msim/models.h` | Built-in model builders, `getModelNames()`, `createModel(name)` |
| **Public 2D (`msim::planar`)** | `msim-core/include/msim/2D/body2d.h` | `planar::body<T>` (pose, velocity, mass, inertia, constant force/torque) |
| | `msim-core/include/msim/2D/gencoordinates2d.h` | `planar::Coordinate` ($3n_b$ `q`, `qd`, `qdd`, rotation matrix $\mathbf{A}$, derivative $\mathbf{B}$, bit-exact `cos`/`sin` cache) |
| | `msim-core/include/msim/2D/jointdata2d.h` | `planar::JointData<T>` (`Bodyi`, `Bodyj`, `Pi..Qj`, `CalcMatrices`, driver union & `Context`) |
| | `msim-core/include/msim/2D/systemdata2d.h` | `planar::systemdata` (`Bodies`, `Joints`, `SpringDampers`, `BodyDOF`, `JointDOF`, `Solver`) |
| | `msim-core/include/msim/2D/IntertialSpaceData2d.h` | `planar::IntertialSpaceData` (`C`, `Cq`, `Qd`, `Ct`, `Ctt`, `AugMat`, `Qe`, `ANS`, `Y`, `coord`) |
| | `msim-core/include/msim/2D/springdamper2d.h` | `planar::SpringDamper<T>` (`AddForces`, `Evaluate`) |
| | `msim-core/include/msim/2D/constraints/` | `constraints2d.h`, `fixed2d.h`, `revolute2d.h`, `prismatic2d.h`, `driver2d.h` (`X/Y/RzDriverJoint`) |
| | `msim-core/include/msim/2D/simenvironment2d.h` | `planar::SimEnvironment : public Simulation` (model builders, `KinSolver`, `DynSolver`, workspaces) |
| **Public 3D (`msim::spatial`)** | `msim-core/include/msim/3D/Body.h` | `spatial::body<T>` (`Position`, `ErulerP`, `Velocity`, `AngularVelocity`, `Mass`, `Inertia`, `Forces`, `Torques`) |
| | `msim-core/include/msim/3D/gencoordinate.h` | `spatial::Coordinate` ($7n_b$ `q`, $6n_b$ `qd`/`qdd`, $\mathbf{A}(\mathbf{p})$) |
| | `msim-core/include/msim/3D/jointdata.h` | `spatial::JointData<T>` (adds `double L` for `distance` joint) |
| | `msim-core/include/msim/3D/systemdata.h` | `spatial::systemdata` (`BodyDOF` $= 7n_b$, `BodyDOFd` $= 6n_b$, `JointDOF`) |
| | `msim-core/include/msim/3D/IntertialSpaceData.h` | `spatial::IntertialSpaceData` ($13n_b$ `Y`, $J \times 6n_b$ `Cq`, $(6n_b + J)$ KKT matrices) |
| | `msim-core/include/msim/3D/springdamper.h` | `spatial::SpringDamper<T>` (`AddForces`, `Evaluate`) |
| | `msim-core/include/msim/3D/constraints/` | `constraints.h`, `primitives.h`, `fixed.h`, `spherical.h`, `revolute.h`, `cylindrical.h`, `prismatic.h`, `distance.h`, `universal.h`, `driver.h` (`X/Y/Z`, `E1/E2/E3`) |
| | `msim-core/include/msim/3D/simenvironment.h` | `spatial::SimEnvironment : public Simulation` |
| **Private Engine Internals** | `msim-core/src/constants.h` | Private `PI` macro (kept out of public headers to avoid conflicts with consumer libraries) |
| | `msim-core/src/schursolve.h`, `schursolve.cpp` | `recordCqPattern`, `schurSolve`, `schurSolveWith`, `recordFreeSystem`, `solveFreeSystem`, `solveFreeNewton`, `solveAugmented` |
| | `msim-core/src/evaluateresults.h` | `constraintForces`, `heldBodyReactions` (shared by 2D and 3D `EvaluateResults()`) |
| | `msim-core/src/models.cpp` | All 9 built-in benchmark models + registry |
| | `msim-core/src/2D/*.cpp`, `src/3D/*.cpp` | `systemdata*.cpp`, `simenvironment*.cpp`, `simresults*.cpp` |
| **CLI & Python Bindings** | `msim-core/examples/runmodel.cpp` | Headless CLI runner (`runmodel [model] [steps]`) |
| | `msim-core/python/` | `bindings.cpp`, `CMakeLists.txt`, `pyproject.toml` (`msim_core_py` via `pybind11`) |

### 1.2 Architecture & Data-Flow Diagram

```mermaid
flowchart LR
    subgraph Consumers["Callers & Wrappers"]
        CPP["C++ Application /<br/>msim-gui Bridge"]
        CLI["examples/runmodel.cpp"]
        PY["msim_core_py<br/>(pybind11 + NumPy)"]
    end

    subgraph Interface["Public Interface (include/msim/)"]
        SIM["msim::Simulation<br/>(SimBegin, Step, SetBodyForce,<br/>SetStabilization, EvaluateResults)"]
        MOD["msim::createModel /<br/>getModelNames"]
        RES["msim::Results<br/>(Qd, Qdd, Lambda,<br/>JointForces, Errors)"]
    end

    subgraph Engines["Concrete Environments"]
        P2D["msim::planar::SimEnvironment<br/>(3 DOF/body; Kin & Dyn)"]
        S3D["msim::spatial::SimEnvironment<br/>(7 pos / 6 vel; Dyn)"]
    end

    subgraph State["Owned Model & Solver State"]
        SD["systemdata<br/>(Bodies, Joints, SDAs)"]
        ISD["IntertialSpaceData<br/>(q, qd, Y, C, Cq, Qd, AugMat)"]
        RSTATE["Lazy ResultsState<br/>(Private ISData & Workspaces)"]
    end

    subgraph Numerics["Private Solver Core & mathlib"]
        SCHUR["src/schursolve.cpp<br/>(Pattern + C12 + Schur + Refinement)"]
        EVAL["src/evaluateresults.h<br/>(constraintForces + heldBodyReactions)"]
        ML["msim-mathlib v0.6.1<br/>(ml::RK4, ml::LU, ml::Cholesky,<br/>StaticMatrix, DynamicMatrix)"]
    end

    CPP & CLI & PY --> SIM
    CPP & CLI & PY --> MOD
    MOD --> P2D & S3D
    SIM --> P2D & S3D
    P2D & S3D --> SD & ISD & RSTATE
    P2D & S3D --> SCHUR --> ML
    RSTATE --> EVAL --> RES
    SIM -.-> RES
```

---

## 2. `Simulation` Lifecycle & Execution Flow

### 2.1 Step-by-Step Interactive API (No Built-in Batch `Run()`)

A deliberate architectural choice of `msim::Simulation` (`include/msim/simulation.h`) is that it provides a **step-by-step interactive API** (`SimBegin()` followed by repeated `Step()` calls) and intentionally omits any batch `Run(duration)` method. Both headless batch tools (such as `examples/runmodel.cpp`) and real-time interactive hosts (such as `msim-gui` or closed-loop Python controllers) share the exact same stepping loop:

1. **Construct & Reserve:** Instantiate `msim::planar::SimEnvironment` or `msim::spatial::SimEnvironment` (or obtain a `std::unique_ptr<msim::Simulation>` from `msim::createModel(name)`). When building programmatically, call `ReserveSystemData(numBodies, numJoints, numSpringDampers)` *before* creating elements so `std::vector` never reallocates and invalidates returned references.
2. **Select Solver Mode:** Call `SetSolver(true)` for RK4 forward dynamics, or `SetSolver(false)` for 2D Newton–Raphson kinematics. *(Note: 3D supports dynamic mode only; see Open Bug B24 in Section 6.)*
3. **Populate Entities:**
   - Bodies: `CreateBody<body_t>()` or `addBody(body)`. Each body is assigned sequential `ID = 0, 1, ...` automatically.
   - Joints: `CreateJoint<JointData, JointType>(bodyi, bodyj)` (2-body) or `CreateJoint<JointData, fixed>(bodyi)` (1-body), or `addJointData(...)`.
   - Drivers: `CreateDriver<JointData, DriverType>(bodyi, Ft, Fdt, Fddt)` (plain function pointers) or the context-aware overload `CreateDriver<JointData, DriverType>(bodyi, Ft, Fdt, Fddt, void* context)` (`v0.7.0`, non-owning `context` pointer that must outlive the simulation).
   - Force elements: `CreateSpringDamper<body_t>(bodyi, bodyj)` or `addSpringDamper(...)`.
4. **Configure Runtime Controls (Optional):**
   - `SetStepSize(dt)` — default `0.010` s, valid on $(0, 4294967.0]$ s. Changing `dt` mid-run rebases `mStartTime = mISData.CurrentTime` and resets `mSubstepCount = 0`.
   - `SetStabilization(alpha, beta)` — defaults `(10.0, 10.0)` in 2D and `(1.0, 1.0)` in 3D; `(0.0, 0.0)` disables Baumgarte terms.
   - `SetKinematicTolerance(tol)` *(2D concrete class only)* — default `0.0001` on $\|\Delta\mathbf{q}\|_\infty$, valid on $(0, 5)$.
5. **Initialize (`SimBegin()`):**
   - Allocates `mISData` matrices (20 heap allocations in 2D, 19 in 3D) and copies initial body poses/velocities into `coord.q`, `coord.qd`, and `Y`.
   - Precomputes `Cq` sparsity runs via `msim::recordCqPattern` and identifies resting `fixed` bodies via `msim::recordFreeSystem` (C12).
   - Resets `mStartTime = 0.0`, `mSubstepCount = 0`, and invalidates any previous `ResultsState`.
6. **Advance (`Step()` loop):**
   - **Dynamic mode (2D & 3D):** Runs $n = \max(1, \operatorname{round}(\Delta t / 0.001))$ fixed-step RK4 substeps of size $h = \Delta t / n$, updates `CurrentTime`, and unpacks `Y` back into `coord.q`/`coord.qd`.
   - **2D Kinematic mode:** Checks `JointDOF == BodyDOF`, then solves $\mathbf{C}_q \Delta\mathbf{q} = -\mathbf{C}$ via Newton–Raphson at each substep end time (up to 102 iterations, stopping when $\|\Delta\mathbf{q}\|_\infty \le \text{mKinematicTolerance}$). Remember: `KinSolver` solves **positions only**; velocities, accelerations, and reactions are evaluated on demand by `EvaluateResults()`.
   - Between steps, external forces/controllers may call `SetBodyForce(id, force, torque)` to replace a body's constant wrench from the next evaluation onward.
7. **Inspect State & Diagnostics (`EvaluateResults()`):**
   - Lightweight state getters (`getTime()`, `GetBodyWorldPosition(id)`, `GetBodyWorldRotation(id)`, `GetJointWorldPosition(jnum)`, `GetQ()`, `GetQd()`, `GetY()`) read directly from `mISData` with zero overhead.
   - Calling `EvaluateResults()` returns `const msim::Results&`, lazily allocating a **completely separate** `ResultsState` (its own `IntertialSpaceData` and linear-solver workspaces). Consequently, whether or not you call `EvaluateResults()`, future calls to `Step()` remain **bit-for-bit identical**.

### 2.2 `msim::Results` Field Reference (`include/msim/results.h`)

Let $k$ be the velocity coordinates per body ($k = 3$ in 2D, $k = 6$ in 3D), $B = k \cdot n_b$, $J = \text{JointDOF}$, $n_J = \text{getNumJoints()}$, and $n_{\text{SDA}}$ the number of spring–dampers.

| Field | Dimensions | Dynamic Mode (`DynResults`) | 2D Kinematic Mode (`KinResults`) |
|---|---|---|---|
| `Valid` | `bool` | `true` after `SimBegin()` *(see B44)* | `true` if $J = B$ and `Cq` nonsingular |
| `Time` | `double` | Current simulation time $t$ | Current simulation time $t$ |
| `Qd` | $B \times 1$ | Current state velocity $\mathbf{v}$ | Solved from $\mathbf{C}_q \dot{\mathbf{q}} = -\mathbf{C}_t$ |
| `Qdd` | $B \times 1$ | RHS acceleration $\dot{\mathbf{v}}$ at $(t, \mathbf{Y})$ | Solved from $\mathbf{C}_q \ddot{\mathbf{q}} = \boldsymbol{\gamma}$ |
| `AppliedForces` | $B \times 1$ | $\mathbf{Q}_e$ (bodies + SDAs; 3D includes $-\tilde{\boldsymbol{\omega}}'\mathbf{J}'\boldsymbol{\omega}'$ for $i \ge 1$) | $\mathbf{Q}_e$ (bodies + SDAs) |
| `ConstraintForces` | $B \times 1$ | $-\mathbf{C}_q^T \boldsymbol{\lambda}$ (with C12 held-body recovery); satisfies $\mathbf{M}\dot{\mathbf{v}} = \mathbf{Q}_e + \mathbf{Q}_c$ | $-\mathbf{C}_q^T \boldsymbol{\lambda}$ |
| `Lambda` | $J \times 1$ | KKT multipliers $\boldsymbol{\lambda}$ + held-body reactions | Inverse dynamics $\mathbf{C}_q^T \boldsymbol{\lambda} = \mathbf{Q}_e - \mathbf{M}\ddot{\mathbf{q}}$ |
| `ConstraintError` | $J \times 1$ | Position residual $\mathbf{C}(\mathbf{q}, t)$ | Position residual $\mathbf{C}(\mathbf{q}, t)$ |
| `ConstraintVelocityError` | $J \times 1$ | Velocity residual $\mathbf{C}_q \mathbf{v} + \mathbf{C}_t$ | Velocity residual $\mathbf{C}_q \dot{\mathbf{q}} + \mathbf{C}_t$ |
| `JointRows` | $(n_J + 1) \times 1$ | Row offsets: joint $j$ owns `[JointRows(j), JointRows(j+1))` | Same |
| `JointForces` | $n_J \times 2k$ | Row $j$: reaction wrench on `Bodyi` (cols $0..k-1$) and `Bodyj` (cols $k..2k-1$) | Same |
| `SpringDamperLength` | $n_{\text{SDA}} \times 1$ | Current length $L = \|\mathbf{d}\|_2$ | Same |
| `SpringDamperRate` | $n_{\text{SDA}} \times 1$ | Axial rate $\dot{L} = \mathbf{u}^T \dot{\mathbf{d}}$ | Same |
| `SpringDamperForce` | $n_{\text{SDA}} \times 1$ | $s = k(L_0 - L) - c\dot{L} + f$ (positive pushes apart) | Same |

### 2.3 Minimal C++20 Usage Example

```cpp
#include <iostream>
#include "msim/models.h"
#include "msim/2D/simenvironment2d.h"

int main()
{
    // 1. Run a built-in 3D model through the polymorphic msim::Simulation interface
    auto sim = msim::createModel("quarter_car");
    sim->SimBegin();
    for (int i = 0; i < 100; ++i)
        sim->Step();

    const msim::Results& res = sim->EvaluateResults();
    if (res.Valid)
    {
        auto bodyPos = sim->GetBodyWorldPosition(1);
        std::cout << "t = " << res.Time << " s, sprung z = " << bodyPos(2)
                  << " m, susp force = " << res.SpringDamperForce(0) << " N\n";
    }

    // 2. Build a custom 2D spring-pendulum model programmatically
    msim::planar::SimEnvironment env;
    env.SetSolver(true);                // RK4 dynamic solver
    env.ReserveSystemData(2, 1, 1);     // 2 bodies, 1 joint, 1 spring-damper

    auto& ground = env.CreateBody<msim::planar::body>();
    auto& bob = env.CreateBody<msim::planar::body>();
    bob.Position = ml::StaticMatrix<2, 1>(0.3, -0.6);
    bob.Mass = 1.0;
    bob.Inertia = 0.01;
    bob.Forces = ml::StaticMatrix<2, 1>(0.0, -9.8); // gravity weight

    env.CreateJoint<msim::planar::JointData, msim::planar::fixed>(ground);

    auto& sda = env.CreateSpringDamper<msim::planar::body>(ground, bob);
    sda.Pi = ml::StaticMatrix<2, 1>(0.0, 0.0);
    sda.Pj = ml::StaticMatrix<2, 1>(0.0, 0.1);
    sda.FreeLength = 0.5;
    sda.Stiffness = 100.0;
    sda.Damping = 0.2;

    env.SetStabilization(10.0, 10.0);
    env.SimBegin();
    for (int i = 0; i < 50; ++i)
        env.Step();
    return 0;
}
```

---

## 3. Built-in Benchmark Models & CLI Runner

`msim-core` ships with **9 built-in benchmark models** defined in `msim-core/src/models.cpp` (declared in `msim-core/include/msim/models.h`). `msim::getModelNames()` returns their names in the exact registry order below, and `msim::createModel(name)` constructs and populates the corresponding `SimEnvironment` **without** calling `SimBegin()`.

| # | Model Name | Builder Function | Dim / Mode | Bodies ($n_b$) | Joints / Drivers / SDAs | Verified Physical Parameters (`src/models.cpp`) |
|---|---|---|---|---|---|---|
| 1 | `dynpend` | `ModelDynPend` | 2D Dynamic | 2 (`ground`, `link1`) | `fixed`, `revolute` (`Pj = (0, -1)`) | `link1`: pos `(1, 0)`, $\phi = 0$, $m = 5$, $J = 0.1$, **`Forces = (0, 0)`** *(see engineering note below)* |
| 2 | `crankslider_c7` | `ModelCrankSliderC7` | 2D Dynamic | 4 (`ground`, `link1..3`) | `fixed`, 4× `revolute` (closed 4-bar loop) | `link1`: `(0.5, 0.866)`, $60.019^\circ$, $m=1, J=0.3, F_y=-9.8$; `link2`: `(2.825, 2.533)`, $24.248^\circ$, $m=2.25, J=2, F_y=-22.05$; `link3`: `(3.574, 1.687)`, $57.554^\circ$, $m=2, J=1.35, F_y=-19.6$ |
| 3 | `crankslider` | `ModelCrankSlider` | 2D Kinematic | 4 (`ground`, `link1..3`) | `fixed`, 3× `revolute`, `prismatic`, `RzDriverJoint(link1)` | Driven crank $\phi_1(t) = 5t$; $J = B = 12$ (zero-DOF kinematic closure) |
| 4 | `doublepend` | `ModelDoublePend` | 2D Kinematic | 3 (`ground`, `link1..2`) | `fixed`, 2× `revolute`, 2× `RzDriverJoint` | Both links driven at $\phi(t) = 3.14\,t$; $J = B = 9$ |
| 5 | `spatial_pendulum` | `ModelSpatialPendulumDynamic` | 3D Dynamic | 2 (`ground`, `Pendulum`) | `fixed`, `spherical` (`Pj = (0, -0.15, 0)`) | `Pendulum`: pos `(0, 0.15, 0)`, $m = 2$, $I = (0.015067, 0.000333, 0.015267)$, $F = (0, 0, -19.6)$ |
| 6 | `spatial_slidercrank` | `modelSpatialSliderCrank` | 3D Dynamic | 4 (`ground`, `crank`, `rod`, `slider`) | `fixed`, `revolute`, `spherical`, `universal`, `prismatic` | 1-DOF free mechanism under $g = -9.8\hat{y}$; crank $\omega'_x = 2\pi$, rod $L = 5$, $\omega'_y = 0.8\pi$, slider $m = 5$ along $y = -1, z = 0$ |
| 7 | `cardan_shaft` | `modelCardanShaft` | 3D Dynamic | 3 (`ground`, `shaft1`, `shaft2`) | `fixed`, `revolute`, `universal`, 2× `distance` ($L = 1$) | $30^\circ$ shaft bend ($\beta = \pi/6$), zero gravity; `shaft1` $\omega'_x = 5$, `shaft2` $\omega'_x = 5\cos\beta$ (verifies Hooke joint velocity ratio) |
| 8 | `quarter_car` | `modelQuarterCar` | 3D Dynamic | 3 (`ground`, `body`, `wheel`) | `fixed`, 2× `prismatic` ($z$), 2× `SpringDamper` | $g = -9.8\hat{z}$; sprung $m = 250$, wheel $m = 35$; suspension $L_0 = 0.5, k = 16000, c = 1000$; tire $L_0 = 0.3, k = 160000, c = 0$; released $+0.05\text{ m}$ above static equilibrium |
| 9 | `spring_pendulum2d` | `modelSpringPendulum2D` | 2D Dynamic | 2 (`ground`, `bob`) | `fixed`, 1× `planar::SpringDamper` (`Pj = (0, 0.1)`) | `bob`: pos `(0.3, -0.6)`, $m = 1, J = 0.01, F = (0, -9.8)$; SDA $L_0 = 0.5, k = 100, c = 0.2$ |

> **Verified Fact on `ModelDynPend` (`msim-core/src/models.cpp:169-221`):** Although casually referred to as a "dynamic pendulum," `ModelDynPend` actually sets `link1.Position = (1.0, 0.0)`, `link1.Forces = (0.0, 0.0)` (zero gravity!), and `jnt1.Pj = (0.0, -1.0)`. Consequently, `link1` starts with an initial position constraint violation $\mathbf{C}_0 = [-1, 1]^T$, and its motion over `runmodel dynpend 100` (ending near `(0.1455, 0.9889, 0)`) is driven entirely by Baumgarte pull-back ($\alpha = \beta = 10$) and the residual kinetic energy gained during constraint closure!

### 3.1 Headless CLI Runner (`msim-core/examples/runmodel.cpp`)

The `runmodel` executable provides a quick smoke-test and regression-inspection tool:

```bash
runmodel [model_name] [steps]
# Defaults: model_name = "dynpend", steps = 100
runmodel quarter_car 200
```

It invokes `msim::createModel(name)`, calls `sim->SimBegin()`, loops `sim->Step()` `steps` times, and prints the final time and every body's world position with 17 significant digits (`std::setprecision(17)`).

---

## 4. CMake Build, Dependency Pinning & Verification Gates

`msim-core` (`CMakeLists.txt`, `cmake/msim-coreConfig.cmake.in`) requires **CMake $\ge 3.28$** and a **C++20** compiler:

- **Dependency pinning:** Fetches `msim-mathlib` at `GIT_TAG v0.6.1` via `FetchContent` (overridable for offline/monorepo builds with `-DFETCHCONTENT_SOURCE_DIR_MATHLIB=<path>`). Links `PUBLIC mathlib::mathlib`.
- **Installation:** Exports `msim-core::msim-core`, installs all 32 public headers (3 common + 12 in `2D/` + 17 in `3D/`) via `FILE_SET HEADERS BASE_DIRS include` (private `src/constants.h`, `src/schursolve.h`, `src/evaluateresults.h` are never installed), and generates `msim-coreConfig.cmake` (`find_dependency(mathlib 0.6)` with `SameMinorVersion` compatibility).
- **Private compiler warnings (never propagated to consumers):** `/W4 /permissive-` on MSVC/`clang-cl`; `-Wall -Wextra -Wpedantic -Wshadow -Wconversion` on GCC/Clang.

| CMake Option | Default | Purpose |
|---|---|---|
| `MSIM_CORE_BUILD_TESTS` | `ON` (top-level) | Unit, invariant, constraint finite-difference, Schur, allocation, and boundary tests |
| `MSIM_CORE_BUILD_EXAMPLES` | `ON` (top-level) | Builds the `runmodel` CLI executable |
| `MSIM_CORE_INSTALL` | `ON` (top-level) | Enables install rules and sets `MATHLIB_INSTALL ON` |
| `MSIM_CORE_WARNINGS_AS_ERRORS` | `OFF` | Adds `/WX` or `-Werror` |
| `MSIM_CORE_BUILD_PYTHON` | `OFF` | Builds `msim_core_py` (`pip install msim-core/python` sets this automatically) |
| `MSIM_CORE_REGRESSION` | `OFF` | Enables bit-for-bit SHA-256 trajectory regression suite (`tests/scenarios`) |
| `MSIM_CORE_BUILD_BENCHMARKS` | `OFF` | Builds Google Benchmark performance suite (`benchmarks/`) |

---

## 5. Python Bindings (`msim_core_py`)

The `msim-core/python/` directory packages `msim-core` as the Python extension module **`msim_core_py`** (distribution `msim-core-py`), built with `pybind11 >= 3.0`, `scikit-build-core >= 0.10`, Python $\ge 3.10$, and `numpy >= 2.0`:

```bash
pip install ./msim-core/python
```

### 5.1 Design Highlights & Safety Guarantees

- **Exception translation:** Unlike the C++ library (which prints to `std::cout`), `msim_core_py` validates indices, dimensions, and solver preconditions up front and raises standard Python exceptions (`ValueError`, `IndexError`, `TypeError`, `RuntimeError`, `BufferError`). Any remaining C++ `std::cout` output during `sim_begin`, `step`, or `evaluate_results` is redirected to Python `sys.stdout` via `py::scoped_ostream_redirect`.
- **Zero-copy read-only NumPy views (`q`, `qd`, `Y`):** Accessing `sim.q`, `sim.qd`, or `sim.Y` exposes the underlying C++ `DynamicMatrix<double>` buffer directly as a read-only 1D `float64` NumPy array with zero copy. A `py::capsule` tracks active view leases so calling `sim.sim_begin()` while a NumPy view is still alive safely raises `BufferError` instead of dangling.
- **Two driver modes:**
  1. **Built-in C++ profile pools:** `linear(rate, offset=0.0)`, `constant(value)`, and `sine(amplitude, omega, phase=0.0)` lease from 16 static C++ function-pointer slots per pool (inspectable via `free_driver_slots(kind)` and automatically released on garbage collection).
  2. **Arbitrary Python callables:** Passing a 3-tuple `(F, F_dot, F_ddot)` of Python callables routes through `msim-core`'s C++ `void* context` driver overload (`CreateDriver(..., context)`), allowing arbitrary analytical or interpolated motion profiles in Python!
- **Direct constraint & force inspection:** Both `Model2D` and `Model3D` expose `constraint_residual(q, t)`, `constraint_matrices(q, qd, t)` (returning `dict(C, Cq, gamma, Ct, Ctt)`), and `spring_damper_forces(q, qd)`—invaluable for numerical Jacobian verification, linearization, and teaching.

### 5.2 Exposed Python API Summary

| Symbol | Key Methods & Properties |
|---|---|
| Module functions | `model_names()`, `create_model(name)`, `linear(rate, offset=0.0)`, `constant(value)`, `sine(amplitude, omega, phase=0.0)`, `free_driver_slots(kind)` |
| `Simulation` | `sim_begin()`, `step(n=1)`, `body_position(id)`, `body_rotation(id)`, `joint_position(jnum)`, `body_angle(id)` (2D), `body_euler_parameters(id)` (3D), `evaluate_results() -> dict` (snake_case copies of `msim::Results`; note C++ `Results::Lambda` maps to key `"multipliers"`), `set_body_force(body, force, torque=(0,0,0))`, `set_stabilization(alpha, beta)`, `set_kinematic_tolerance(tol)` (2D); properties: `step_size`, `time`, `num_bodies`, `num_joints`, `dimension`, `begun`, `name`, `stabilization`, `kinematic_tolerance` (2D), `q`, `qd`, `Y` |
| `Model2D(dynamic=False)` | `set_solver(dynamic)`, `add_body(...)`, `add_fixed`, `add_revolute`, `add_prismatic`, `add_driver(kind, body, profile)` (`'x'`, `'y'`, `'rz'`), `add_spring_damper`, `constraint_residual`, `constraint_matrices`, `spring_damper_forces` |
| `Model3D()` *(dynamic-only)* | `add_body(...)`, `add_fixed`, `add_spherical`, `add_revolute`, `add_cylindrical`, `add_prismatic`, `add_distance`, `add_universal`, `add_driver(kind, body, profile)` (`'x'`, `'y'`, `'z'`, `'e1'`, `'e2'`, `'e3'`), `add_spring_damper`, `constraint_residual`, `constraint_matrices`, `spring_damper_forces` |

### 5.3 Runnable Python Examples

#### Example A: Running a Built-in Model & Inspecting Diagnostics

```python
import numpy as np
import msim_core_py as msim

print("Available models:", msim.model_names())

sim = msim.create_model("cardan_shaft")
sim.sim_begin()
sim.step(100)  # advance 100 * 0.010 s = 1.0 s

res = sim.evaluate_results()
assert res["valid"]
print(f"t = {res['time']:.3f} s")
print("Max |C|:", np.max(np.abs(res["constraint_error"])))
print("Shaft 1 w'_x:", res["qd"][9], "  Shaft 2 w'_x:", res["qd"][15])
```

#### Example B: Custom 2D Model with a Python Callable Driver & Jacobian Inspection

```python
import math
import numpy as np
import msim_core_py as msim

m = msim.Model2D(dynamic=False)
ground = m.add_body(position=(0.0, 0.0))
crank = m.add_body(position=(0.5, 0.0), angle=0.0)

m.add_fixed(ground)
m.add_revolute(ground, crank, p_i=(0.0, 0.0), p_j=(-0.5, 0.0))

# Smooth cosine-ramped angle driver using Python callables (F, F', F'')
omega = 2.0 * math.pi
m.add_driver(
    "rz",
    crank,
    (
        lambda t: 0.5 * (1.0 - math.cos(omega * t)),
        lambda t: 0.5 * omega * math.sin(omega * t),
        lambda t: 0.5 * omega * omega * math.cos(omega * t),
    ),
)

m.sim_begin()
m.step(25)  # t = 0.25 s
mats = m.constraint_matrices(np.array(m.q), np.zeros_like(m.qd), m.time)
print("Crank angle:", m.body_angle(crank), "  Jacobian shape:", mats["Cq"].shape)
```

---

## 6. Known Implementation Notes and Edge Cases

Every serious numerical code benefits from transparent documentation of its verified limitations and open issues. The items below are tracked directly in `msim-core/docs/bugs.md` and confirmed against the `v0.7.1` source code—keep them in mind when modeling or contributing patches:

1. **Unfinished 3D Kinematic Solver (`B24`):**
   - `msim::spatial::SimEnvironment::KinSolver` and `NRALGSPAT` (`src/3D/simenvironment.cpp`) are incomplete and **cannot be executed**: `NRALGSPAT` computes a $6 n_b$ update vector, and `KinSolver` attempts to add it directly to the $7 n_b$ Euler-parameter vector `coord.q`.
   - Accordingly, `spatial::SimEnvironment` intentionally exposes no `SetKinematicTolerance`, `EvaluateResults()` returns `Valid = false` for 3D kinematic models, and Python `Model3D.set_solver(False)` raises `ValueError`.
   - *Practical workaround:* Run 3D motion-prescribed mechanisms in **dynamic mode** (`SetSolver(true)`) using 3D translational (`X/Y/ZDriverJoint`) or Euler-parameter (`E1/E2/E3DriverJoint`) drivers, keeping $|e_k| < 1$.

2. **3D Body-0 Torque Coordinate Frame & Missing Gyroscopic Term (`B43`):**
   - In `odefunspat` (`src/3D/simenvironment.cpp:151-167`), the loop transforming `body.Torques` from world to body coordinates and subtracting the gyroscopic torque $-\tilde{\boldsymbol{\omega}}'_i \mathbf{J}'_i \boldsymbol{\omega}'_i$ begins at `idx = 1` instead of `idx = 0`.
   - Consequently, for body `0`, `body.Torques` is interpreted directly in **body coordinates** and its gyroscopic term is omitted. (3D `SpringDamper` moments are added *after* this loop and are accurate for body `0`.)
   - *Practical workaround:* Follow the standard convention of assigning a stationary `fixed` ground body to ID `0` (as in all built-in models and `msim-gui`).

3. **2D Prismatic Joint Normal Rotation Uses `3.14` (`C13`):**
   - `msim::planar::prismatic` (`include/msim/2D/constraints/prismatic2d.h:56-64`) constructs the slide-line normal by rotating $\mathbf{Q}_i - \mathbf{P}_i$ through `90.0 * 3.14 / 180.0 = 1.57` rad instead of $\pi/2 \approx 1.5707963$ rad ($0.0456^\circ$ short of $90^\circ$).
   - This introduces a lateral drift of $\approx 7.96 \times 10^{-4}$ units per unit slide travel. Note that `Cq` and `Qd` are exact derivatives of `C` even with `1.57` (verified by `test_constraints` finite differences).

4. **Silent Failure on Singular Dynamic LU Fallback (`B44`):**
   - If both `schurSolve` and the full augmented `ml::LU::Factor(..., 1e-12, err)` fail (`err == -1`, e.g., mechanism lock-up or redundant constraints with zero mass), the dynamic solver prints `"Error in LU decomposition"` to `std::cout`, zeroes `ANS` (producing zero accelerations for that stage), advances simulation time normally, and `EvaluateResults()` still reports `Valid = true`.
   - *Contributor/user guidance:* Monitor `Results::ConstraintError` and `Results::Qdd` (or redirect `stdout` in tests) when exploring near-singular linkages.

5. **Resting Fixed-Body Elimination & Duplicate Fixed Joints (`C12`):**
   - `recordFreeSystem` eliminates a body from the linear solve if and only if it is attached to at least one `fixed` joint **and** all its initial velocity components are exact `0.0`.
   - Fixed bodies starting with *nonzero* velocity remain in the KKT solve so Baumgarte stabilization pulls them back to their reference pose.
   - If multiple `fixed` joints are attached to the same resting body, `msim::heldBodyReactions` assigns the full static equilibrium reaction to the body's **first** `fixed` joint and leaves subsequent duplicate fixed joints at zero reaction.

6. **Minor Historical Naming & Default Precision Details:**
   - **Default 2D inertia literal (`body2d.h:20`):** `planar::body<T>::Inertia` defaults to `.001f` (a single-precision `float` promoted to `double`, $\approx 0.0010000000474974513$). Always set `Inertia` explicitly in double precision for analytical models.
   - **Historical spellings preserved for API stability:** `IntertialSpaceData` (extra `t` in `Intertial`), and `spatial::body::ErulerP` (extra `r` in `ErulerP`).
   - **Unused legacy symbols:** `JointType` enum in `jointdata2d.h`/`jointdata.h` (dispatch uses `CalcMatrices`), `F0_ISDATA` member in `SimEnvironment` (retained for layout parity), and `spatial::Coordinate::GetRotationMatrixDerivative` (unimplemented 2D stub with zero callers).

---

## 7. Course Wrap-Up & Where to Go Next

Across these seven lectures, you have traced a complete multibody dynamics engine from first principles to production C++20 code:

- **Kinematics & Parameterization** ([Lectures 1–4](index.md)): planar coordinates, 3D Euler parameters, dot-product constraint primitives, Newton–Raphson closure, velocity/acceleration analysis, and inverse dynamics.
- **Constrained Dynamics & Numerics** ([Lectures 5–6](05-dynamics-and-forces.md)): virtual work, 6-quasi-velocity Newton–Euler equations, energy-conserving Spring–Damper–Actuators, Baumgarte stabilization, sparsity-aware Cholesky Schur complement with iterative refinement, C12 fixed-body elimination, and zero-allocation RK4 integration.
- **Software Architecture & APIs** (Lecture 7): headless C++20 kernel, `Simulation` & `Results`, 9 benchmark models, and `msim_core_py`.

To see how `msim-core` is embedded inside a full interactive engineering workbench—with EnTT scenes, Jolt collision & penalty contact, signal-block control diagrams, deterministic Lua scripting, Vulkan PBR rendering, AI agent protocols, and standalone export—continue to the **[`msim-gui` Architecture Manual](../msim-gui/index.md)**, or dive straight into hands-on modeling in the **[`msim-gui` User Guide & 43-Example Library](../../user-guide/index.md)**.

---

*Previous: [Lecture 6: DAE Solvers, Stabilization & Schur Reduction](06-dae-solvers-and-stabilization.md) · Next Part: [`msim-gui` Architecture](../msim-gui/index.md) · [Course Index](index.md)*
