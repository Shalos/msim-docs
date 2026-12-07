# Lecture 4: Kinematic Analysis & Inverse Dynamics

> **Learning Objectives**
>
> By the end of this lecture, you will be able to:
> 1. Formulate the four-stage kinematic analysis pipeline (Position $\to$ Velocity $\to$ Acceleration $\to$ Inverse Dynamics) for zero-DOF ($J = B$) mechanisms.
> 2. Derive the multivariable **Newton–Raphson** position solver, analyze its quadratic convergence, and diagnose assembly-branch ambiguity and kinematic singularities ($\det\mathbf{C}_{\mathbf{q}} \to 0$).
> 3. Show how velocity ($\mathbf{C}_{\mathbf{q}}\dot{\mathbf{q}} = -\mathbf{C}_t$) and acceleration ($\mathbf{C}_{\mathbf{q}}\ddot{\mathbf{q}} = \boldsymbol{\gamma}$) reuse the exact same LU factorization of $\mathbf{C}_{\mathbf{q}}$.
> 4. Derive **inverse dynamics** ($\mathbf{C}_{\mathbf{q}}^T\boldsymbol{\lambda} = \mathbf{Q}_e - \mathbf{M}\ddot{\mathbf{q}}$) to recover internal joint reaction forces and motor driving torques directly from kinematic motion, and trace `KinResults` in `msim-core/src/2D/simresults2d.cpp`.
> 5. Understand the exact geometric reason behind Open Bug **B24** in `msim::spatial::SimEnvironment::KinSolver` and how 3D kinematic Newton updates differ from 2D.

---

## 1. Zero-DOF Mechanisms & the Kinematic Pipeline

When a mechanism's physical joints and prescribed motion drivers supply as many independent constraint equations as generalized coordinates ($J = B$, so mobility $M = B - J = 0$), the mechanism's motion is **completely determined by geometry and the driver functions $F(t)$ alone** — completely independent of body masses, inertias, or applied forces!

Because positions no longer require integrating differential equations of motion, we can solve directly at any sequence of time instants $t_1, t_2, \dots, t_N$ through a four-stage algebraic cascade:

```mermaid
flowchart LR
    P["Stage 1: Position<br/>Nonlinear Newton-Raphson<br/>C(q, t) = 0"] --> V["Stage 2: Velocity<br/>Linear LU Solve<br/>Cq * qd = -Ct"]
    V --> A["Stage 3: Acceleration<br/>Reuse LU Factors of Cq<br/>Cq * qdd = gamma(q, qd, t)"]
    A --> ID["Stage 4: Inverse Dynamics<br/>Factor & Solve Cq^T<br/>Cq^T * lambda = Qe - M*qdd"]
```

Notice the striking computational efficiency:
- **Stage 1 (Position)** is the *only* nonlinear stage.
- **Stage 2 (Velocity)** and **Stage 3 (Acceleration)** are **linear** systems sharing the *exact same* $B\times B$ matrix $\mathbf{C}_{\mathbf{q}}(\mathbf{q}, t)$, so a single LU factorization solves both!
- **Stage 4 (Inverse Dynamics)** introduces masses $\mathbf{M}$, gravity/applied loads, and spring-dampers $\mathbf{Q}_e$ *after* the motion is already known, solving a single linear system with $\mathbf{C}_{\mathbf{q}}^T$ to reveal the exact pin loads and motor torques required to drive the prescribed motion.

---

## 2. Stage 1: Position Analysis via Multivariable Newton–Raphson

At a target instant $t$, we seek the generalized coordinate vector $\mathbf{q}^* \in \mathbb{R}^B$ satisfying the $B$ nonlinear constraint equations:

$$
\mathbf{C}(\mathbf{q}^*, t) = \mathbf{0}
$$

### 2.1 Derivation from First-Order Taylor Expansion

Given a current iterate $\mathbf{q}^{(k)}$ near $\mathbf{q}^*$, expand $\mathbf{C}(\mathbf{q}^{(k)} + \Delta\mathbf{q}^{(k)}, t)$ in a multivariable Taylor series about $\mathbf{q}^{(k)}$:

$$
\mathbf{C}\!\left(\mathbf{q}^{(k)} + \Delta\mathbf{q}^{(k)}, t\right)
= \mathbf{C}\!\left(\mathbf{q}^{(k)}, t\right)
+ \mathbf{C}_{\mathbf{q}}\!\left(\mathbf{q}^{(k)}, t\right)\Delta\mathbf{q}^{(k)}
+ \mathcal{O}\!\left(\|\Delta\mathbf{q}^{(k)}\|^2\right)
$$

Setting the linear approximation to zero gives the **Newton–Raphson linear system** for the coordinate correction $\Delta\mathbf{q}^{(k)}$:

$$
\mathbf{C}_{\mathbf{q}}\!\left(\mathbf{q}^{(k)}, t\right)\Delta\mathbf{q}^{(k)} = -\mathbf{C}\!\left(\mathbf{q}^{(k)}, t\right)
$$

$$
\mathbf{q}^{(k+1)} = \mathbf{q}^{(k)} + \Delta\mathbf{q}^{(k)}
$$

The loop repeats until the infinity-norm step size falls below a specified tolerance $\varepsilon$:

$$
\|\Delta\mathbf{q}^{(k)}\|_\infty = \max_{0 \le r < B} |\Delta q_r^{(k)}| \le \varepsilon
$$

*(Note: The 2011 thesis prose Eqs. 3.77–3.78 omitted the minus sign on $\mathbf{C}$, though its MATLAB code `q = Cq\(-C) + q` included it correctly.)*

### 2.2 Quadratic Convergence, Initial Guesses & Singularities

Three theoretical properties govern Newton–Raphson behavior in real mechanisms:

1. **Local Quadratic Convergence:** If $\mathbf{C}$ is twice continuously differentiable and $\mathbf{C}_{\mathbf{q}}(\mathbf{q}^*, t)$ is nonsingular, then for $\mathbf{q}^{(0)}$ sufficiently close to $\mathbf{q}^*$, the error $\mathbf{e}^{(k)} = \mathbf{q}^{(k)} - \mathbf{q}^*$ satisfies $\|\mathbf{e}^{(k+1)}\| \le K \|\mathbf{e}^{(k)}\|^2$. Roughly speaking, the number of accurate decimal digits **doubles on every iteration** (e.g., $10^{-2} \to 10^{-4} \to 10^{-8} \to 10^{-16}$ in 3–4 iterations!).
2. **Initial-Guess Sensitivity & Assembly Modes:** Nonlinear linkage equations possess multiple valid geometric roots (for example, the "elbow-up" vs. "elbow-down" assembly configurations of a four-bar linkage or crank-slider). Newton–Raphson converges to whichever branch lies in the basin of attraction of $\mathbf{q}^{(0)}$. During a time-stepping simulation, using the converged configuration at $t_{k-1}$ as the initial guess $\mathbf{q}^{(0)}$ at $t_k = t_{k-1} + h$ with a small substep $h = 0.001\,\text{s}$ keeps the mechanism smoothly on the same physical branch and typically converges in 2–4 iterations.
3. **Kinematic Singularities ($\det\mathbf{C}_{\mathbf{q}} \to 0$):** At geometric **dead centers**, **lock-up positions** (where a linkage reaches its kinematic stroke limit and cannot advance further), or **bifurcation points** (where two assembly branches intersect), $\mathbf{C}_{\mathbf{q}}$ loses rank. Near a singularity, $\Delta\mathbf{q} = -\mathbf{C}_{\mathbf{q}}^{-1}\mathbf{C}$ explodes, causing Newton–Raphson to oscillate or diverge; at an exact singularity, scaled partial pivoting LU detects a zero/tiny pivot below `1e-12` and aborts the solve.

### 2.3 Theory-to-Code: `msim::planar::SimEnvironment::KinSolver` & `nralg`

In `msim-core/src/2D/simenvironment2d.cpp`, kinematic position analysis is executed by `KinSolver(double timeStep)` calling the helper lambda `nralg(...)`:

1. **Squareness Guard (`simenvironment2d.cpp:297-301`):** Checks `mSystemData.JointDOF == mSystemData.BodyDOF`. If not square, prints `"Error: a kinematic model needs as many constraint equations as coordinates"` to `std::cout` and returns without advancing time.
2. **Exact Substepping Clock (`simenvironment2d.cpp:304-307, 326-327`):** Matches `DynSolver`'s substepping cadence:
   $$
   n = \max\!\left(1,\; \operatorname{round}\!\left(\frac{\text{timeStep}}{0.001}\right)\right), \qquad h = \frac{\text{timeStep}}{n}
   $$
   At each substep $i = 0 \dots n - 1$, increments `mSubstepCount++` and sets `mISData.CurrentTime = mStartTime + mSubstepCount * h`. Solving strictly at substep **end times** guarantees no timestamp is solved twice (Fix C4) and prevents floating-point drift from repeated `+ h` addition (Fix C5).
3. **Newton–Raphson Loop (`simenvironment2d.cpp:328-346`):**
   - Initializes `delta = 5.0f` and `count = 0`.
   - Loops `while (delta > mKinematicTolerance)`:
     - Default `mKinematicTolerance = 0.0001`, configurable at runtime via `SetKinematicTolerance(tol)` for $0 < \text{tol} < 5$.
     - Calls `nralg(...)`: resets `dex = 0`, evaluates every joint's `CalcMatrices`, and solves $\mathbf{C}_{\mathbf{q}}\Delta\mathbf{q} = -\mathbf{C}$.
     - **C12 Static Elimination:** If `mFreeCols.getRows() < mSystemData.BodyDOF` (resting fixed bodies exist), `nralg` delegates to `msim::solveFreeNewton`, factoring only the reduced $B'\times B'$ submatrix of moving bodies and setting $\Delta\mathbf{q} = +0.0$ for held bodies.
     - Otherwise, factors `ISData0.Cq` with `ml::LU::Factor(..., 1e-12, err)` (Gaussian elimination with scaled partial pivoting) and solves `LUSolver.Solve(negC, delta)`. If singular (`err == -1`), prints `"Error in LU decomposition"` and zeroes `delta` (stopping the loop cleanly without NaNs).
     - Applies `mISData.coord.q += mDelta` and updates `delta = mDelta.fabsmax()`.
     - **Iteration Cap:** `if (count > 100)` prints `"count exceeded\n"` and breaks (permitting up to **102** iterations: `count = 0, 1, ..., 101`).

> **Important API Subtlety:** `KinSolver` solves **positions $\mathbf{q}$ only** during `Step()`! Calling `GetQd()` directly after `Step()` in kinematic mode returns the initial velocities stored at `SimBegin()`. To obtain the exact kinematic velocities $\dot{\mathbf{q}}$, accelerations $\ddot{\mathbf{q}}$, and inverse-dynamics reaction forces $\boldsymbol{\lambda}$ at the current timestamp, call `EvaluateResults()`.

---

## 3. Stages 2 & 3: Velocity and Acceleration Analysis

Once Stage 1 has converged to $\mathbf{q}(t)$ satisfying $\mathbf{C}(\mathbf{q}, t) = \mathbf{0}$, differentiating the constraints produces two square $B\times B$ **linear** systems sharing the exact same Jacobian $\mathbf{C}_{\mathbf{q}}(\mathbf{q}, t)$:

### 3.1 Velocity Analysis

$$
\mathbf{C}_{\mathbf{q}}(\mathbf{q}, t)\,\dot{\mathbf{q}} = -\mathbf{C}_t(\mathbf{q}, t)
$$

Because every scleronomic joint (fixed, revolute, prismatic) has $\mathbf{C}_t = \mathbf{0}$, the right-hand side $-\mathbf{C}_t$ is zero everywhere *except* on the driving constraint rows, where $-C_t = +\dot{F}(t)$. Thus the driver velocities literally act as the forcing vector that propagates linearly through $\mathbf{C}_{\mathbf{q}}^{-1}$ to determine every link's linear and angular velocity!

### 3.2 Acceleration Analysis

With both $\mathbf{q}$ and $\dot{\mathbf{q}}$ now known, every joint's velocity-quadratic centripetal and Coriolis terms can be evaluated to assemble $\boldsymbol{\gamma}(\mathbf{q}, \dot{\mathbf{q}}, t)$ (`ISData.Qd`). The accelerations follow immediately from:

$$
\mathbf{C}_{\mathbf{q}}(\mathbf{q}, t)\,\ddot{\mathbf{q}} = \boldsymbol{\gamma}(\mathbf{q}, \dot{\mathbf{q}}, t)
$$

Notice two key differences from the dynamic DAE solver (Lecture 6):

- **No Baumgarte stabilization terms** ($-2\alpha\dot{\mathbf{C}} - \beta^2\mathbf{C}$) are added to $\boldsymbol{\gamma}$, because $\mathbf{q}$ and $\dot{\mathbf{q}}$ are not integrated numerically — they already satisfy $\mathbf{C} = \mathbf{0}$ and $\dot{\mathbf{C}} = \mathbf{0}$ directly!
- **Factorization Reuse:** Because $\mathbf{C}_{\mathbf{q}}(\mathbf{q}, t)$ depends only on positions $\mathbf{q}$ (and not on $\dot{\mathbf{q}}$), the LU factors computed for the velocity solve are **reused directly** for the acceleration back-substitution in $\mathcal{O}(B^2)$ time!

---

## 4. Stage 4: Inverse Dynamics & Reaction Force Recovery

A major practical engineering question in mechanism design is:

> *"Suppose we drive a slider-crank at $5\,\text{rad/s}$ or steer a suspension rack along a prescribed profile. What motor torque is required, and what peak bearing loads must the pin joints survive?"*

This is the **inverse dynamics problem**. From Newton–Euler mechanics with Lagrange multipliers (derived rigorously in Lecture 5), the equations of motion of any constrained multibody system are:

$$
\mathbf{M}\ddot{\mathbf{q}} + \mathbf{C}_{\mathbf{q}}^T\boldsymbol{\lambda} = \mathbf{Q}_e
$$

In **forward dynamics** (Lectures 5–6), applied forces $\mathbf{Q}_e$ are given and both $\ddot{\mathbf{q}}$ and $\boldsymbol{\lambda}$ are unknown. In **inverse dynamics** for a kinematically driven ($J = B$) mechanism, $\mathbf{q}$, $\dot{\mathbf{q}}$, and $\ddot{\mathbf{q}}$ are *already known* from Stages 1–3! Moving the known inertial force vector $\mathbf{M}\ddot{\mathbf{q}}$ to the right-hand side leaves a **square $B\times B$ linear system** for the unknown Lagrange multipliers $\boldsymbol{\lambda} \in \mathbb{R}^B$:

$$
\mathbf{C}_{\mathbf{q}}^T\,\boldsymbol{\lambda} = \mathbf{Q}_e(\mathbf{q}, \dot{\mathbf{q}}) - \mathbf{M}\ddot{\mathbf{q}}
$$

### 4.1 Physical Interpretation of $\boldsymbol{\lambda}$ and $-\mathbf{C}_{\mathbf{q}}^T\boldsymbol{\lambda}$

Once $\boldsymbol{\lambda}$ is computed, the generalized constraint forces exerted **on** the bodies are $\mathbf{Q}_c = -\mathbf{C}_{\mathbf{q}}^T\boldsymbol{\lambda}$:

- **Physical Joints (e.g., Revolute, Prismatic, Fixed):** The slice of $-\mathbf{C}_{\mathbf{q}}^T\boldsymbol{\lambda}$ contributed by joint $m$'s rows yields the exact world-frame reaction forces and centroidal moments transmitted by that joint onto `Bodyi` and `Bodyj` (stored in `Results::JointForces`).
- **Driving Constraints (e.g., `RzDriverJoint` on crank body $i$):** Because the driver row has `1` in column `3*i + 2` ($\phi_i$) and zeros elsewhere, its contribution to $\mathbf{Q}_c = -\mathbf{C}_{\mathbf{q}}^T\boldsymbol{\lambda}$ is simply $-\lambda_{\text{drv}}$ on body $i$'s torque coordinate! Therefore, **$-\lambda_{\text{drv}}$ is the exact motor torque (or linear actuator force for `X/YDriverJoint`) required to produce the prescribed trajectory $F(t)$** against inertia $\mathbf{M}\ddot{\mathbf{q}}$, gravity, external loads, and spring-dampers!

### 4.2 Theory-to-Code: `KinResults()` in `msim-core/src/2D/simresults2d.cpp`

Inverse dynamics was proposed as future work in Chapter 6 of the 2011 thesis and is fully implemented in `msim::planar::SimEnvironment::EvaluateResults()` (`src/2D/simresults2d.cpp:98-180`). Crucially, `EvaluateResults()` allocates its own private `ResultsState` copy of `IntertialSpaceData` and solver workspaces, guaranteeing that calling `EvaluateResults()` never alters the main simulation state or future steps.

| Step in `KinResults()` | Exact Source Lines (`simresults2d.cpp`) | Mathematical Operation |
|---|---|---|
| 1. Guard & copy state | `103–111` | Checks `J == B`; copies `mISData.coord.q` and `CurrentTime` into private `rs.ISData` |
| 2. Evaluate $\mathbf{C}, \mathbf{C}_{\mathbf{q}}, \mathbf{C}_t$ | `114–116` | Resets `dex = 0`; runs all `joint.CalcMatrices` at `q` |
| 3. Velocity analysis | `120–130` | `LUSolver.Factor(is.Cq, 1e-12, err)` $\to$ `LUSolver.Solve(-Ct, Out.Qd)`; copies `Out.Qd` into `is.coord.qd` |
| 4. Acceleration analysis | `133–141` | Re-runs `joint.CalcMatrices` with `is.coord.qd` to get $\boldsymbol{\gamma}$ (`is.Qd`); reuses `LUSolver` to solve `LUSolver.Solve(is.Qd, Out.Qdd)`; records `ConstraintError` ($\mathbf{C}$) and `ConstraintVelocityError` ($\mathbf{C}_{\mathbf{q}}\dot{\mathbf{q}} + \mathbf{C}_t$) |
| 5. Assemble $\mathbf{Q}_e - \mathbf{M}\ddot{\mathbf{q}}$ | `144–161` | Sums body `Forces`/`Torque` and all `SpringDampers` into `is.Qe` (`Out.AppliedForces`); forms $Q_{e,i} - M_{ii}\ddot{q}_i$ |
| 6. Inverse dynamics solve | `162–176` | Explicitly transposes `is.Cq` into `rs.CqT`, calls `LUSolver.Factor(rs.CqT, 1e-12, err)`, and solves $\mathbf{C}_{\mathbf{q}}^T\boldsymbol{\lambda} = \mathbf{Q}_e - \mathbf{M}\ddot{\mathbf{q}}$ into `Out.Lambda` |
| 7. Per-joint reactions & SDAs | `177–179` | Calls `msim::constraintForces` (`Out.ConstraintForces`, `Out.JointForces` $n_J\times 6$) and `SpringDamperResults()`; sets `Out.Valid = true` |

*(Note: Unlike `KinSolver`, `KinResults` keeps the full $B\times B$ matrix including ground's `fixed` joint rows so that ground reaction forces and moments are recovered directly alongside every moving joint's reactions!)*

---

## 5. Status of 3D Kinematic Analysis (Open Bug B24)

> **Open Bug B24 (`msim-core/docs/bugs.md`, `msim-core/src/3D/simenvironment.cpp:7-27, 328-359`):**
> `msim::spatial::SimEnvironment` is currently **dynamic-only**. Its 3D kinematic solver (`KinSolver` / `NRALGSPAT`) is unfinished and **cannot be run**.

Understanding *why* B24 occurs is an illuminating lesson in 3D rotational geometry:

1. In `msim::spatial`, the position vector `coord.q` has dimension **$7 n_b$** ($[\mathbf{R}_i, \mathbf{p}_i]$ per body), while the constraint Jacobian `Cq` differentiates with respect to the **$6 n_b$** quasi-velocities $[\dot{\mathbf{R}}_i, \boldsymbol{\omega}'_i]$ (`JointDOF` $= 6 n_b$ for a 0-DOF spatial mechanism).
2. Therefore, solving $\mathbf{C}_{\mathbf{q}}\Delta\mathbf{v} = -\mathbf{C}$ inside `NRALGSPAT` produces a **$6 n_b \times 1$** vector of infinitesimal translations and body-frame rotation increments $[\Delta\mathbf{R}_i^T, \Delta\boldsymbol{\pi}'^T_i]^T$.
3. The unfinished `KinSolver` (`src/3D/simenvironment.cpp:346`) then attempts `mISData.coord.q += deltamatrix` — trying to add a $6 n_b$ vector directly to a $7 n_b$ vector (triggering a dimension assertion in Debug and out-of-bounds memory corruption in Release)!

**How a Proper 3D Kinematic Newton Step Works:** Because $SO(3)$ is a curved manifold (represented by the unit sphere $S^3$), a 3D Newton update cannot simply add $\Delta\boldsymbol{\pi}'_i \in \mathbb{R}^3$ to $\mathbf{p}_i \in \mathbb{R}^4$. Two mathematically valid approaches exist:

- **Lie-Group / Manifold Update (6-DOF Jacobian):** Keep the compact $6 n_b \times 6 n_b$ quasi-velocity Jacobian $\mathbf{C}_{\mathbf{q}}$, solve for $[\Delta\mathbf{R}_i, \Delta\boldsymbol{\pi}'_i]$, update $\mathbf{R}_i \leftarrow \mathbf{R}_i + \Delta\mathbf{R}_i$, and update Euler parameters on $S^3$ via the quaternion exponential map $\mathbf{p}_i \leftarrow \mathbf{p}_i \otimes \exp(\frac{1}{2}\Delta\boldsymbol{\pi}'_i)$ (or normalize $\mathbf{p}_i + \frac{1}{2}\mathbf{L}_i^T\Delta\boldsymbol{\pi}'_i$).
- **Ambient 7-Coordinate Update (Thesis `KinematicSim3D.m`):** Form the $7 n_b \times 7 n_b$ Euler-parameter Jacobian using $\mathbf{B}(\mathbf{p}_i, \mathbf{s}'_i) = 2(\mathbf{G}_i\bar{\mathbf{s}}'_i + \mathbf{s}'_i\mathbf{p}_i^T)$ plus $n_b$ explicit normalization rows $\mathbf{p}_i^T\mathbf{p}_i - 1 = 0$, so $\Delta\mathbf{q} \in \mathbb{R}^{7 n_b}$ adds directly to $\mathbf{q}$.

Because B24 is unresolved in v0.7.1, `spatial::SimEnvironment` intentionally omits `SetKinematicTolerance`, `EvaluateResults()` returns `Valid = false` with `"Error: EvaluateResults() has no 3-D kinematic analysis"`, and the Python binding `Model3D.set_solver(False)` raises `ValueError`. To run kinematically driven 3D mechanisms in `msim-core` today, use the **3D dynamic solver** with `X/Y/ZDriverJoint` or `E1/E2/E3DriverJoint` constraints — which enforces the exact driven trajectory while also solving full 3D dynamics and reactions!

---

## 6. Historical Validation & Built-In Kinematic Benchmarks

### 6.1 Validation Studies from the 2011 Thesis

Chapter 5 of John Dye's 2011 thesis validated the 2D kinematic formulation on two engineering benchmarks:

1. **Planar Four-Bar / Quick-Return Mechanism:** An input crank driven at constant $0.5\,\text{rev/s}$ over $5\,\text{s}$, tracking a coupler point offset above the middle link. Output-link $x(t)$ and $y(t)$ displacement histories matched **MSC Adams** identically across the full 5-second window.
2. **Formula SAE Ackermann Steering Linkage:** A 5-body rack-and-pinion suspension steering geometry extracted directly from a SolidWorks CAD sketch (translating rack, left/right tie rods, and left/right wheel uprights). Driving the rack horizontally via a translational driver produced inner and outer wheel steer angles confirming progressive Ackermann steering geometry.

### 6.2 Built-In 2D Kinematic Models in `msim-core`

Two built-in 2D kinematic benchmarks ship in `msim-core/src/models.cpp` (selectable via `msim::createModel` or `runmodel`):

| Model Name | Bodies ($n_b$) | Coordinates ($B$) | Constraints ($J$) | Driver Law | GUI Example Guide |
|---|---|---|---|---|---|
| `crankslider` (`ModelCrankSlider`) | 4 (`ground`, `link1..3`) | 12 | `fixed` (3) + 3× `revolute` (6) + `prismatic` (2) + `RzDriverJoint` (1) = **12** | $\phi_1(t) = 5t$ | [Crank-Slider](../../user-guide/examples/models/crankslider.md) |
| `doublepend` (`ModelDoublePend`) | 3 (`ground`, `link1..2`) | 9 | `fixed` (3) + 2× `revolute` (4) + 2× `RzDriverJoint` (2) = **9** | $\phi_1(t) = \phi_2(t) = 3.14 t$ | [Double Pendulum](../../user-guide/examples/models/doublepend.md) |

---

**Previous:** [Lecture 3: Spatial Constraint Primitives, 3D Joints & Drivers](03-spatial-constraints.md) | **Next Lecture:** [Lecture 5: Multibody Dynamics, Quasi-Velocities & Forces](05-dynamics-and-forces.md)
