# Computational Multibody Dynamics & `msim-core` Reference

> **Course Overview:** This seven-lecture monograph serves simultaneously as a graduate-level textbook in **Computational Multibody Dynamics** and the definitive engineering reference for the C++20 `msim-core` (v0.7.1) simulation engine. Every mathematical equation is derived from first principles and cross-referenced directly to the exact classes, matrix blocks, and sign conventions implemented in `msim-core` and `msim-mathlib` (v0.6.1).

---

## 1. Course Syllabus & Roadmap

This course develops the complete mathematical and numerical pipeline required to formulate, assemble, stabilize, and integrate constrained planar (2D) and spatial (3D) rigid-body mechanical systems using **Cartesian maximal coordinates**.

```mermaid
flowchart LR
    L1["Lecture 1<br/>Rigid-Body Kinematics<br/>& Euler Parameters"] --> L2["Lecture 2<br/>Planar Constraints<br/>(2D Joints & Drivers)"]
    L1 --> L3["Lecture 3<br/>Spatial Primitives<br/>(3D Joints & Drivers)"]
    L2 --> L4["Lecture 4<br/>Kinematic Analysis<br/>& Inverse Dynamics"]
    L3 --> L4
    L2 --> L5["Lecture 5<br/>Multibody Dynamics,<br/>Quasi-Velocities & Forces"]
    L3 --> L5
    L5 --> L6["Lecture 6<br/>DAE Solvers, Stabilization<br/>& Schur Reduction"]
    L4 --> L7["Lecture 7<br/>Software Architecture,<br/>C++ & Python API"]
    L6 --> L7
```

| Lecture | Title | Core Topics | Primary `msim-core` Source Files |
|---|---|---|---|
| **Syllabus** | [Course Syllabus, Lineage & Notation](index.md) | Academic lineage, thesis-to-C++ evolution, nomenclature, sign conventions | `msim-core/include/msim/simulation.h` |
| **Lecture 1** | [Rigid-Body Kinematics & Euler Parameters](01-rigid-body-kinematics.md) | Maximal coordinates, planar $\mathbf{A}(\phi),\mathbf{B}(\phi)$, Euler parameters $\mathbf{p}$, $\mathbf{G},\mathbf{L}$, quasi-velocities $\boldsymbol{\omega}'$, point kinematics | `msim/2D/gencoordinates2d.h`, `msim/3D/gencoordinate.h`, `mathlib/Rotation.h` |
| **Lecture 2** | [Planar Kinematic Constraints (2D)](02-planar-constraints.md) | Holonomic constraints, Jacobian $\mathbf{C}_{\mathbf{q}}$, $\boldsymbol{\gamma}$, Grübler–Kutzbach DOF, 2D fixed, revolute, prismatic, drivers, slider-crank worked example | `msim/2D/constraints/{fixed2d,revolute2d,prismatic2d,driver2d}.h` |
| **Lecture 3** | [Spatial Constraint Primitives & Joints (3D)](03-spatial-constraints.md) | 3D modular primitives (`spherical`, `perpendicular1`, `perpendicular2`), quasi-velocity Jacobians, all 7 spatial joints & 6 drivers | `msim/3D/constraints/{primitives,fixed,spherical,revolute,cylindrical,prismatic,distance,universal,driver}.h` |
| **Lecture 4** | [Kinematic Analysis & Inverse Dynamics](04-kinematic-analysis.md) | Zero-DOF mechanisms, Newton–Raphson position solver, velocity & acceleration solves, inverse dynamics reaction recovery, 3D status (B24) | `src/2D/simenvironment2d.cpp`, `src/2D/simresults2d.cpp`, `src/3D/simenvironment.cpp` |
| **Lecture 5** | [Multibody Dynamics, Quasi-Velocities & Forces](05-dynamics-and-forces.md) | Virtual work, Newton–Euler equations, Lagrange multipliers, diagonal constant mass matrix, gyroscopic torque, 2D/3D spring-damper-actuators | `msim/2D/{body2d,springdamper2d}.h`, `msim/3D/{Body,springdamper}.h` |
| **Lecture 6** | [DAE Solvers, Stabilization & Schur Reduction](06-dae-solvers-and-stabilization.md) | Index-3 to Index-1 DAE reduction, Baumgarte stabilization, pattern-aware Schur complement, iterative refinement, C12 fixed-body elimination, RK4 | `src/schursolve.{h,cpp}`, `src/2D/simenvironment2d.cpp`, `src/3D/simenvironment.cpp` |
| **Lecture 7** | [Software Architecture, C++ & Python API](07-software-architecture-and-api.md) | Headless engine invariants, `msim::Simulation`, `msim::Results`, built-in benchmark models, CMake build, `msim_core_py` bindings | `include/msim/{simulation,results,models}.h`, `python/bindings.cpp` |

### Prerequisites & How to Read This Course

To get the most out of these lectures, readers should be comfortable with:

- **Linear algebra:** Matrix block multiplication, orthogonality ($\mathbf{A}^T\mathbf{A}=\mathbf{I}$), cross products as skew-symmetric operators, rank, and LU/Cholesky factorization (see the [`msim-mathlib` reference](../mathlib/index.md)).
- **Classical mechanics:** Rigid-body kinematics in moving frames, Newton–Euler equations, principle of virtual work, and degrees of freedom.
- **Numerical methods:** Newton–Raphson root-finding for nonlinear systems and explicit Runge–Kutta ODE integration.

Each lecture follows a consistent two-track structure:

1. **First-Principles Derivation:** Equations are derived step-by-step with geometric intuition, sign checks, and worked examples.
2. **Theory-to-Code Mapping:** Every matrix block, sign, coordinate slot, and edge case is mapped directly to the C++20 implementation in `msim-core`, including transparent notes on known numerical subtleties and open issues tracked in `msim-core/docs/bugs.md`.

---

## 2. Historical & Academic Lineage

The mathematical architecture of `msim-core` stands firmly in the **Cartesian coordinate computational multibody dynamics tradition** pioneered by Parviz E. Nikravesh (*Computer-Aided Analysis of Mechanical Systems*, 1988; *Planar Multibody Dynamics*, 2008), Edward J. Haug (*Computer-Aided Kinematics and Dynamics of Mechanical Systems*, 1989), Ahmed A. Shabana (*Computational Dynamics*, 2010), and Hamid M. Lankarani (Wichita State University).

### The 2011 M.S. Thesis Origin (`MotionSim`)

The project originated in **John Dye's May 2011 Master of Science thesis** at Wichita State University:

> John Dye, *Development and Application of Computational Dynamic and Kinematic Constrained Multi-Body System Simulations in Matlab*, M.S. Thesis, Department of Mechanical Engineering, Wichita State University, May 2011. Advised by Dr. Hamid M. Lankarani (Committee: Dr. Hamid M. Lankarani, Dr. Brian Driessen, Dr. Gerardo Olivares).

The thesis developed **`MotionSim`**, an open, modular MATLAB environment spanning over 40 `.m` files with four distinct solvers (planar/spatial $\times$ kinematic/dynamic), Excel-driven CAD geometry import, Baumgarte constraint stabilization, Spring–Damper–Actuator (SDA) force elements, and a MATLAB GUIDE 3D post-processor. It validated the formulation against MSC Adams on planar four-bar mechanisms (kinematic and dynamic), analyzed a 5-body Formula SAE Ackermann steering linkage imported from SolidWorks, simulated a spatial 3D crank-slider, and demonstrated multiphysics extensibility by coupling a 20-node Euler–Bernoulli finite-element beam to a swinging pendulum.

### Architectural Evolution: 2011 MATLAB Thesis $\to$ Modern C++20 `msim-core` (v0.7.1)

While `msim-core` preserves the clean Cartesian constraint geometry of the thesis and Nikravesh/Lankarani theory, the modern C++20 engine introduces several foundational mathematical and algorithmic upgrades:

| Dimension | 2011 MATLAB Thesis (`MotionSim`) | Modern C++20 `msim-core` (v0.7.1) & `msim-mathlib` (v0.6.1) |
|---|---|---|
| **Spatial Velocity Formulation** | Dual representation: 7-coord Euler-parameter velocities $[\dot{\mathbf{R}}, \dot{\mathbf{p}}]$ with explicit $\mathbf{p}^T\mathbf{p}-1=0$ in kinematics; hybrid 7-pos / 6-vel $[\dot{\mathbf{R}}, \boldsymbol{\omega}']$ in dynamics (omitting $-\tilde{\boldsymbol{\omega}}'\mathbf{I}'\boldsymbol{\omega}'$ in MATLAB `RKCalcDyn3D.m`) | Unified **7-position / 6-quasi-velocity** Newton–Euler formulation (`BodyDOF = 7 n_b`, `BodyDOFd = 6 n_b`): strictly **constant diagonal** mass matrix $\mathbf{M} = \operatorname{diag}(m,m,m,I_{xx},I_{yy},I_{zz})$, explicit gyroscopic torque $-\tilde{\boldsymbol{\omega}}'\mathbf{I}'\boldsymbol{\omega}'$ on the RHS, and $\dot{\mathbf{p}} = \frac{1}{2}\mathbf{L}^T\boldsymbol{\omega}'$ directly preserving $\|\mathbf{p}\|=1$ without $\mathbf{I}^* = 4\mathbf{L}^T\mathbf{I}'\mathbf{L}$ or normalization Lagrange multipliers |
| **Linear Algebra & DAE Solve** | Full $(B+J)\times(B+J)$ augmented solve via MATLAB backslash (`MATRIX \ RHS`) | Pattern-aware **Schur complement** $\mathbf{W} = \mathbf{C}_{\mathbf{q}}\mathbf{M}^{-1}\mathbf{C}_{\mathbf{q}}^T$ ($J\times J$) with size-dispatched `ml::LU` ($J < 12$) / lower-triangular `ml::Cholesky` ($J \ge 12$), one-step iterative refinement, augmented LU fallback, and **C12 static elimination** of resting fixed bodies |
| **Time Integration** | Adaptive Dormand–Prince RK4(5) (`ode45`) with post-run re-evaluation | Deterministic, **zero-allocation** fixed-step classical 4th-order Runge–Kutta (`ml::RK4::Step`), substepped to $h \approx 0.001\,\text{s}$ via an exact integer counter (`mSubstepCount`) |
| **3D Rotation Conversions** | `Amat_angles.m` ($\mathbf{R}_x\mathbf{R}_y\mathbf{R}_z$) and single-branch `Amat_Euler.m` (singular at $e_0 = 0$) | **Shepperd's 4-branch method** in `ml::toEulerParameters` (singularity-free at half-turns, $e_0 \ge 0$) and standardized $\mathbf{R}_z(a_2)\mathbf{R}_y(a_1)\mathbf{R}_x(a_0)$ convention in `ml::toRotationMatrix` / `ml::ToEulerAngles` |
| **Joint & Driver Library** | 2D: fixed, revolute, prismatic, drivers. 3D: fixed, spherical, revolute, cylindrical, prismatic, distance, drivers (inconsistent $e_k$ driver Jacobian) | Adds full **3D universal (Hooke/Cardan) joint** (`universal.h`), fixes 3D prismatic roll-locking (`prismatic.h`), fixes 3D Euler-parameter driver Jacobian $\frac{1}{2}(\mathbf{L}^T)_{k,:}$ and $\gamma$ (`driver.h`), adds context-pointer drivers, and adds energy-conserving 2D/3D SDA elements |
| **Inverse Dynamics & Diagnostics** | Kinematic solver computed positions, velocities, accelerations only (no reaction forces) | `EvaluateResults()` computes full dynamic diagnostics **and** 2D kinematic **inverse dynamics** ($\mathbf{C}_{\mathbf{q}}^T\boldsymbol{\lambda} = \mathbf{Q}_e - \mathbf{M}\ddot{\mathbf{q}}$) on a private workspace without perturbing simulation state |
| **Memory & Determinism** | High-level MATLAB scripts; dynamic allocations per step | Strict headless C++20 static library with **0 heap allocations per warm `Step()`**, zero graphics/wall-clock dependencies, and bit-exact SHA-256 regression baselines |

> **Why the Quasi-Velocity Upgrade Matters:** Many textbooks formulate spatial dynamics strictly in terms of Euler-parameter velocities $\dot{\mathbf{p}}_i$, which produces a state-dependent $4\times 4$ rotational inertia block $\mathbf{I}^*_i = 4\mathbf{L}_i^T \mathbf{I}'_i \mathbf{L}_i$ (also written $\mathbf{J}^*_i$, singular along $\mathbf{p}_i$!), a velocity-quadratic term $8\dot{\mathbf{L}}_i^T\mathbf{I}'_i\dot{\mathbf{L}}_i\mathbf{p}_i$, and an extra constraint row $\mathbf{p}_i^T\mathbf{p}_i - 1 = 0$ per body. By using body-fixed angular velocities $\boldsymbol{\omega}'_i \in \mathbb{R}^3$ as quasi-velocities while integrating $\dot{\mathbf{p}}_i = \frac{1}{2}\mathbf{L}_i^T\boldsymbol{\omega}'_i$, `msim-core` keeps $\mathbf{M}$ **strictly diagonal and constant** — which in turn unlocks the ultra-fast $\mathcal{O}(B)$ inversion $\mathbf{M}^{-1}$ required by the Schur-complement DAE solver in Lecture 6!

---

## 3. Master Nomenclature & Sign-Convention Reference

Consistent notation is the bedrock of multibody dynamics. In `msim-core`, two sets of symbols appear side by side: classical textbook notation (Nikravesh / Haug / Lankarani / Dye thesis) and the C++ member names inside `IntertialSpaceData` *(preserving the historical spelling in the codebase)*. The table below serves as a permanent Rosetta Stone across all seven lectures.

### 3.1 Coordinate Frames & Primed Vector Convention

Every rigid body $i \in \{0, 1, \dots, n_b - 1\}$ carries a **body-fixed (local) right-handed coordinate frame** $(\xi_i, \eta_i)$ in 2D or $(\xi_i, \eta_i, \zeta_i)$ in 3D, with its origin at the body's **center of mass (CG)** and its axes aligned with the body's **principal axes of inertia**.

- **Primed vectors ($\mathbf{s}'_i, \boldsymbol{\omega}'_i, \mathbf{I}'_i, \mathbf{n}'_i$):** Components expressed in **body $i$'s local frame**. A point fixed in rigid body $i$ has a *constant* local vector $\mathbf{s}'_i$ ($\dot{\mathbf{s}}'_i = \mathbf{0}$).
- **Unprimed vectors ($\mathbf{r}_i, \mathbf{R}_i, \mathbf{s}_i, \boldsymbol{\omega}_i, \mathbf{F}_i$):** Components expressed in the **global (inertial) frame** $(X, Y)$ or $(X, Y, Z)$.
- **Local-to-global transformation:** For any vector attached to body $i$,
  $$
  \mathbf{s}_i = \mathbf{A}_i \mathbf{s}'_i, \qquad \mathbf{s}'_i = \mathbf{A}_i^T \mathbf{s}_i
  $$
  where $\mathbf{A}_i$ is the orthogonal rotation matrix ($\mathbf{A}_i^T \mathbf{A}_i = \mathbf{I}$, $\det\mathbf{A}_i = +1$).

### 3.2 Complete Symbol & Code Mapping Table

| Mathematical Symbol | Dimensions | Definition / Meaning | `msim-core` Code Identifier |
|---|---|---|---|
| $n_b, n_J$ | scalar | Number of rigid bodies and number of joints/drivers | `Bodies.size()`, `Joints.size()` |
| $B$ | scalar | Number of velocity coordinates ($3n_b$ in 2D; $6n_b$ in 3D) | `BodyDOF` (2D), `BodyDOFd` (3D) |
| $B_{\text{pos}}$ | scalar | Number of position coordinates ($3n_b$ in 2D; $7n_b$ in 3D) | `BodyDOF` (2D and 3D) |
| $J$ (or $n_c$) | scalar | Total number of scalar constraint equations | `JointDOF` |
| $\mathbf{R}_i$ | $2\times 1$ or $3\times 1$ | Global position of body $i$'s CG | `coord.GetPosition(i)` |
| $\phi_i$ (thesis: $\theta_i$) | scalar | Planar rotation angle of body $i$ about $+Z$ (CCW positive, rad) | `coord.GetRotation(i)` (2D) |
| $\mathbf{p}_i = [e_0, \mathbf{e}^T]^T$ | $4\times 1$ | Unit Euler parameters (quaternion) of body $i$, $\mathbf{p}_i^T\mathbf{p}_i = 1$ | `coord.GetRotation(i)` (3D), `body.ErulerP` |
| $\mathbf{q}$ | $3n_b$ or $7n_b$ | System generalized position vector | `ISData.coord.q` |
| $\dot{\mathbf{q}}$ or $\mathbf{v}$ | $3n_b$ or $6n_b$ | System velocity / quasi-velocity vector ($[\dot{\mathbf{R}}_i, \dot{\phi}_i]$ or $[\dot{\mathbf{R}}_i, \boldsymbol{\omega}'_i]$) | `ISData.coord.qd` |
| $\ddot{\mathbf{q}}$ or $\dot{\mathbf{v}}$ | $3n_b$ or $6n_b$ | System acceleration vector ($[\ddot{\mathbf{R}}_i, \ddot{\phi}_i]$ or $[\ddot{\mathbf{R}}_i, \dot{\boldsymbol{\omega}}'_i]$) | `ISData.ANS(0..B-1)`, `Results::Qdd` |
| $\mathbf{Y}$ | $6n_b$ or $13n_b$ | First-order RK4 state vector $[\mathbf{q}^T, \dot{\mathbf{q}}^T]^T$ or $[\mathbf{q}^T, \mathbf{v}^T]^T$ | `ISData.Y` |
| $\mathbf{A}_i$ | $2\times 2$ or $3\times 3$ | Local-to-global rotation matrix of body $i$ | `coord.GetRotationMatrix(i)` |
| $\mathbf{B}_i = \mathbf{A}_{\phi,i}$ | $2\times 2$ | Planar derivative $\partial \mathbf{A}_i / \partial \phi_i$ | `coord.GetRotationMatrixDerivative(i)` (2D) |
| $\tilde{\mathbf{a}}$ | $3\times 3$ | 3D skew-symmetric matrix such that $\tilde{\mathbf{a}}\mathbf{b} = \mathbf{a}\times\mathbf{b}$ | `a.skewSymmetric3()` (`ml::StaticMatrix`) |
| $\bar{\mathbf{a}}$ | $4\times 4$ | 4D skew-symmetric matrix (thesis Eq. 2.2) | *(thesis MATLAB `Skew4.m` only)* |
| $\mathbf{G}_i, \mathbf{L}_i$ | $3\times 4$ | Euler-parameter transformation matrices ($\mathbf{A}_i = \mathbf{G}_i\mathbf{L}_i^T$) | `L` inline in `odefunspat` (`src/3D/simenvironment.cpp`) |
| $\boldsymbol{\omega}_i, \boldsymbol{\omega}'_i$ | $3\times 1$ | Global and body-fixed angular velocity vectors ($\boldsymbol{\omega}_i = \mathbf{A}_i\boldsymbol{\omega}'_i$) | `coord.Getw(i)` ($\boldsymbol{\omega}'_i$) |
| $\mathbf{s}'_i$ (or $\mathbf{P}_i, \mathbf{Q}_i$) | $2\times 1$ or $3\times 1$ | Local point/attachment vector on body $i$ | `JointInfo.Pi`, `Qi`, `Pj`, `Qj` |
| $\mathbf{C}(\mathbf{q}, t)$ (or $\mathbf{\Phi}$) | $J\times 1$ | Holonomic constraint position residual vector ($\mathbf{C} = \mathbf{0}$) | `ISData.C` |
| $\mathbf{C}_{\mathbf{q}}$ (or $\mathbf{\Phi}_{\mathbf{q}}$) | $J\times B$ | Constraint Jacobian matrix (w.r.t. $\mathbf{q}$ in 2D, quasi-displacements in 3D) | `ISData.Cq` |
| $\mathbf{C}_t, \mathbf{C}_{tt}$ | $J\times 1$ | First and second explicit partial time derivatives ($\partial\mathbf{C}/\partial t$, $\partial^2\mathbf{C}/\partial t^2$) | `ISData.Ct`, `ISData.Ctt` |
| $\boldsymbol{\nu}$ | $J\times 1$ | Right-hand side of velocity constraint: $\mathbf{C}_{\mathbf{q}}\dot{\mathbf{q}} = \boldsymbol{\nu} \equiv -\mathbf{C}_t$ | `-ISData.Ct` |
| $\boldsymbol{\gamma}$ (or $\mathbf{Q}_d$) | $J\times 1$ | Right-hand side of acceleration constraint: $\mathbf{C}_{\mathbf{q}}\ddot{\mathbf{q}} = \boldsymbol{\gamma}$ | `ISData.Qd` |
| $\boldsymbol{\gamma}^*$ | $J\times 1$ | Baumgarte-stabilized acceleration RHS: $\boldsymbol{\gamma} - 2\alpha(\mathbf{C}_{\mathbf{q}}\dot{\mathbf{q}}+\mathbf{C}_t) - \beta^2\mathbf{C}$ | `ISData.Qe(B..B+J-1)` |
| $\mathbf{M}$ | $B\times B$ | Constant diagonal generalized mass/inertia matrix | `ISData.AugMat(0..B-1, 0..B-1)` |
| $\mathbf{I}'_i$ (also $\mathbf{J}'_i$); $I_i$ / $J_i$ | $3\times 3$ (3D); scalar (2D) | Body $i$ principal rotational inertia tensor $\operatorname{diag}(I_{xx},I_{yy},I_{zz})$ in body frame (also denoted $\mathbf{J}'_i$ in Lecture 5) or planar centroidal moment of inertia | `body.Inertia` |
| $\mathbf{Q}_e$ | $B\times 1$ | Generalized applied force vector (body forces/torques + SDAs + 3D gyroscopic) | `ISData.Qe(0..B-1)` |
| $\boldsymbol{\lambda}$ | $J\times 1$ | Lagrange multiplier vector | `ISData.ANS(B..B+J-1)`, `Results::Lambda` |
| $\mathbf{Q}_c$ | $B\times 1$ | Generalized constraint reaction forces: $\mathbf{Q}_c = -\mathbf{C}_{\mathbf{q}}^T\boldsymbol{\lambda}$ | `Results::ConstraintForces` |
| $\alpha, \beta$ | scalars | Baumgarte velocity and position stabilization gains ($\ddot{e}+2\alpha\dot{e}+\beta^2 e=0$) | `mAlpha`, `mBeta` (`SetStabilization`) |
| $\mathbf{W}, \mathbf{R}$ | $J\times J$, $J\times 1$ | Schur complement $\mathbf{W} = \mathbf{C}_{\mathbf{q}}\mathbf{M}^{-1}\mathbf{C}_{\mathbf{q}}^T$ and RHS $\mathbf{R} = \mathbf{C}_{\mathbf{q}}\mathbf{M}^{-1}\mathbf{Q}_e - \boldsymbol{\gamma}^*$ | `W`, `R` in `src/schursolve.cpp` |

### 3.3 Fundamental Sign & Indexing Conventions in `msim-core`

Before deriving a single equation, internalize these five conventions that remain invariant throughout `msim-core`:

1. **Zero-based body and matrix indexing:** Bodies are indexed $i \in \{0, 1, \dots, n_b - 1\}$ (unlike MATLAB's 1-based indexing in the 2011 thesis). Ground is simply an ordinary rigid body (by convention `ID = 0`) restrained by a `fixed` joint.
2. **Column-major matrix storage:** Both `ml::StaticMatrix<M, N, T>` and `ml::DynamicMatrix<T>` store elements column-by-column (`mData[row + col * M]`). Every 1-argument index `A(k)` or `A[k]` accesses column-major flat storage directly.
3. **Lagrange multiplier sign convention:** The constrained equations of motion are always written as
   $$
   \mathbf{M}\ddot{\mathbf{q}} + \mathbf{C}_{\mathbf{q}}^T\boldsymbol{\lambda} = \mathbf{Q}_e
   $$
   so the constraint reaction forces acting **on** the bodies are $\mathbf{Q}_c = -\mathbf{C}_{\mathbf{q}}^T\boldsymbol{\lambda}$. For a revolute or spherical joint written as $\mathbf{C} = \mathbf{R}_i + \mathbf{A}_i\mathbf{P}_i - \mathbf{R}_j - \mathbf{A}_j\mathbf{P}_j = \mathbf{0}$, body $i$ receives $-\boldsymbol{\lambda}$ and body $j$ receives $+\boldsymbol{\lambda}$; therefore $\boldsymbol{\lambda}$ equals the world-frame force exerted **by body $i$ onto body $j$**.
4. **Explicit time-derivative sign convention:** `ISData.Ct` stores $+\mathbf{C}_t = \partial\mathbf{C}/\partial t$ (e.g., $-\dot{F}(t)$ for $C = q - F(t)$), so the velocity equation is $\mathbf{C}_{\mathbf{q}}\dot{\mathbf{q}} + \mathbf{C}_t = \mathbf{0} \iff \mathbf{C}_{\mathbf{q}}\dot{\mathbf{q}} = -\mathbf{C}_t$. Meanwhile `ISData.Qd` stores $\boldsymbol{\gamma}$ on the **right-hand side** of $\mathbf{C}_{\mathbf{q}}\ddot{\mathbf{q}} = \boldsymbol{\gamma}$ (so for a driver $q - F(t) = 0$, `Ctt` $= -\ddot{F}(t)$ while `Qd` $= +\ddot{F}(t)$).
5. **Explicit gravity handling:** `msim-core` does **not** hold a global gravity vector; gravitational weight $(0, -m_i g)$ or $(0, 0, -m_i g)$ is supplied directly in each body's `Forces` vector.

---

**Next Lecture:** [Lecture 1: Rigid-Body Kinematics, Coordinate Frames & Euler Parameters](01-rigid-body-kinematics.md)
