# Lecture 6: DAE Index Reduction, Baumgarte Stabilization, Schur Complement & RK4 Integration

*Part of the [`msim-core` Theory & Engine Course](index.md) · Previous: [Lecture 5: Multibody Dynamics, Quasi-Velocities & Force Elements](05-dynamics-and-forces.md) · Next: [Lecture 7: Software Architecture, C++ & Python API](07-software-architecture-and-api.md)*

---

## 1. Learning Objectives & Context

In [Lecture 5](05-dynamics-and-forces.md), we derived the constrained equations of motion $\mathbf{M}\dot{\mathbf{v}} + \mathbf{C}_q^T \boldsymbol{\lambda} = \mathbf{Q}_e$ subject to algebraic position constraints $\mathbf{C}(\mathbf{q}, t) = \mathbf{0}$. Turning this system into a fast, accurate, deterministic numerical simulation requires solving three fundamental challenges of computational multibody dynamics:

1. **Differential–Algebraic Equation (DAE) Index & Drift:** Constrained mechanics is an **Index-3 DAE**, not an ordinary differential equation. Differentiating constraints twice reduces it to Index 1—making it solvable by standard ODE integrators—but introduces catastrophic **constraint drift** unless stabilized.
2. **Saddle-Point Linear Algebra:** At every Runge–Kutta stage (four times per substep), we must solve a $(B + J) \times (B + J)$ indefinite KKT system for $(\dot{\mathbf{v}}, \boldsymbol{\lambda})$ quickly, accurately, and without heap allocations.
3. **Time Integration & Stability:** We must march the state vector $\mathbf{Y} = [\mathbf{q}; \mathbf{v}]$ forward in time deterministically while controlling numerical stiffness, Baumgarte eigenvalues, and 3D Euler-parameter norm drift.

By the end of this lecture, you will understand every mathematical derivation and algorithmic detail inside `msim-core`'s dynamic solvers (`src/schursolve.h/.cpp`, `src/2D/simenvironment2d.cpp`, `src/3D/simenvironment.cpp`) and its `msim-mathlib` numerical foundation ([`ml::LU`, `ml::Cholesky`, `ml::RK4`](../mathlib/solvers-and-integrators.md)).

---

## 2. The Index-3 DAE Problem & Constraint Drift

### 2.1 Why Constrained Multibody Dynamics Is an Index-3 DAE

Write the constrained multibody system in unified notation (where $\mathbf{v} = \dot{\mathbf{q}} \in \mathbb{R}^{3n_b}$ in 2D, and $\mathbf{v} = [\dot{\mathbf{R}}_i; \boldsymbol{\omega}'_i] \in \mathbb{R}^{6n_b}$ with $\dot{\mathbf{q}} = \mathbf{H}(\mathbf{q})\mathbf{v}$ in 3D):

$$
\begin{aligned}
\dot{\mathbf{q}} &= \mathbf{H}(\mathbf{q})\,\mathbf{v} \\
\mathbf{M}\,\dot{\mathbf{v}} + \mathbf{C}_q^T \boldsymbol{\lambda} &= \mathbf{Q}_e(\mathbf{q}, \mathbf{v}, t) \\
\mathbf{C}(\mathbf{q}, t) &= \mathbf{0}
\end{aligned}
$$

Notice that the Lagrange multipliers $\boldsymbol{\lambda}$ appear **algebraically**—there is no differential equation for $\dot{\boldsymbol{\lambda}}$, and $\boldsymbol{\lambda}$ does not even appear in the algebraic equation $\mathbf{C}(\mathbf{q}, t) = \mathbf{0}$!

In DAE theory, the **differential index** is the minimum number of time differentiations of the algebraic equations required to obtain an explicit ODE for *all* variables (including $\dot{\boldsymbol{\lambda}}$):

| Differentiation Level | Constraint Equation | DAE Index | Algebraic Appearance of $\boldsymbol{\lambda}$ |
|---|---|---|---|
| **Level 0 (Position)** | $\mathbf{C}(\mathbf{q}, t) = \mathbf{0}$ | **Index 3** | Absent (depends only on $\mathbf{q}$) |
| **Level 1 (Velocity)** | $\dot{\mathbf{C}} = \mathbf{C}_q \mathbf{v} + \mathbf{C}_t = \mathbf{0}$ | **Index 2** | Absent (depends on $\mathbf{q}, \mathbf{v}$) |
| **Level 2 (Acceleration)** | $\ddot{\mathbf{C}} = \mathbf{C}_q \dot{\mathbf{v}} - \boldsymbol{\gamma} = \mathbf{0}$ | **Index 1** | Appears implicitly via $\dot{\mathbf{v}} = \mathbf{M}^{-1}(\mathbf{Q}_e - \mathbf{C}_q^T \boldsymbol{\lambda})$! |
| **Level 3 (Jerk)** | $\dddot{\mathbf{C}} = \mathbf{0}$ | **Index 0 (ODE)** | Explicit ODE for $\dot{\boldsymbol{\lambda}}$ |

Because Level 2 makes $(\dot{\mathbf{v}}, \boldsymbol{\lambda})$ uniquely solvable as a linear system at every state $(\mathbf{q}, \mathbf{v}, t)$ (whenever $\mathbf{C}_q$ has full row rank), replacing $\mathbf{C} = \mathbf{0}$ with $\mathbf{C}_q \dot{\mathbf{v}} = \boldsymbol{\gamma}$ achieves **Index-3 $\to$ Index-1 reduction**, converting the DAE into an explicit ODE $\dot{\mathbf{Y}} = \mathbf{f}(t, \mathbf{Y})$ ready for Runge–Kutta integration.

### 2.2 Why Pure Index-1 Integration Exhibits Quadratic Constraint Drift

Reducing Index 3 to Index 1 has a dangerous mathematical side effect: **differentiation discards integration constants**. The equation $\ddot{\mathbf{C}} = \mathbf{0}$ does not enforce $\mathbf{C}(t) = \mathbf{0}$; its general solution is:

$$
\ddot{\mathbf{C}}(t) = \mathbf{0} \implies \mathbf{C}(t) = \mathbf{C}_0 + \dot{\mathbf{C}}_0\,t
$$

In exact arithmetic with perfectly consistent initial conditions ($\mathbf{C}_0 = \mathbf{0}, \dot{\mathbf{C}}_0 = \mathbf{0}$), the trajectory would remain on the constraint manifold forever. In floating-point arithmetic, however, every numerical integration step introduces tiny local truncation and round-off errors:

1. A single small velocity residual $\dot{\mathbf{C}}_0 \neq \mathbf{0}$ grows **linearly** in position error: $\mathbf{C}(t) = \dot{\mathbf{C}}_0 t$.
2. Even worse, systematic acceleration truncation error $\ddot{\mathbf{C}} \approx \boldsymbol{\epsilon}_a$ (for instance, centripetal acceleration error on a fast-spinning crank) integrates twice into **quadratic drift**:
   $$
   \mathbf{C}(t) \approx \mathbf{C}_0 + \dot{\mathbf{C}}_0\,t + \frac{1}{2}\boldsymbol{\epsilon}_a\,t^2
   $$

Physically, the constraint manifold $\mathcal{M} = \{(\mathbf{q}, \mathbf{v}) : \mathbf{C} = \mathbf{0},\; \dot{\mathbf{C}} = \mathbf{0}\}$ is **neutrally unstable** (double eigenvalue at $s = 0$): once a joint drifts apart by even $10^{-10}\text{ m}$, the pure Index-1 solver has *zero restoring force* to pull it back, and joints visibly separate over multi-second simulations.

---

## 3. Baumgarte Constraint Stabilization

### 3.1 Derivation of the Stabilized Error ODE

In 1972, J. Baumgarte proposed borrowing an elementary idea from feedback control theory (Thesis Ch. 4.2.1, Eq. 4.21): instead of letting the constraint violation $\mathbf{e}(t) \equiv \mathbf{C}(\mathbf{q}(t), t)$ obey the neutrally unstable ODE $\ddot{\mathbf{e}} = \mathbf{0}$, force it to obey an **asymptotically stable damped second-order linear ODE**:

$$
\ddot{\mathbf{e}} + 2\alpha\,\dot{\mathbf{e}} + \beta^2\,\mathbf{e} = \mathbf{0}
$$

where $\alpha \ge 0$ and $\beta \ge 0$ are scalar stabilization gains. Substituting $\mathbf{e} = \mathbf{C}$, $\dot{\mathbf{e}} = \mathbf{C}_q \mathbf{v} + \mathbf{C}_t$, and $\ddot{\mathbf{e}} = \mathbf{C}_q \dot{\mathbf{v}} - \boldsymbol{\gamma}$ gives:

$$
\left(\mathbf{C}_q \dot{\mathbf{v}} - \boldsymbol{\gamma}\right) + 2\alpha\left(\mathbf{C}_q \mathbf{v} + \mathbf{C}_t\right) + \beta^2\,\mathbf{C} = \mathbf{0}
$$

Moving all known state-dependent terms to the right-hand side defines the **Baumgarte-stabilized acceleration RHS** $\boldsymbol{\gamma}^*$:

$$
\mathbf{C}_q \dot{\mathbf{v}} = \boldsymbol{\gamma}^* \equiv \boldsymbol{\gamma} - 2\alpha\left(\mathbf{C}_q \mathbf{v} + \mathbf{C}_t\right) - \beta^2\,\mathbf{C}
$$

Look at what this feedback law does physically: it attaches a virtual proportional-derivative (PD) controller directly in constraint space—a restoring "spring" $-\beta^2 \mathbf{C}$ pulling drifted joints back together, and a "damper" $-2\alpha \dot{\mathbf{C}}$ dissipating constraint separation velocity—*without changing the exact solution* whenever $\mathbf{C} = \mathbf{0}$ and $\dot{\mathbf{C}} = \mathbf{0}$.

### 3.2 Characteristic Roots, Critical Damping & Tuning Trade-Offs

The homogeneous error equation $\ddot{e} + 2\alpha \dot{e} + \beta^2 e = 0$ has the characteristic polynomial:

$$
s^2 + 2\alpha s + \beta^2 = 0 \implies s_{1,2} = -\alpha \pm \sqrt{\alpha^2 - \beta^2}
$$

Identifying the natural frequency $\omega_n = \beta$ and damping ratio $\zeta = \alpha / \beta$ reveals three regimes:

- **Underdamped ($0 < \alpha < \beta$):** Complex conjugate roots $s = -\alpha \pm i\sqrt{\beta^2 - \alpha^2}$; constraint error rings oscillatorily as it decays.
- **Overdamped ($\alpha > \beta > 0$):** Two distinct negative real roots; the slower root $-\alpha + \sqrt{\alpha^2 - \beta^2}$ retards convergence.
- **Critically damped ($\alpha = \beta > 0$, $\zeta = 1$):** Repeated real root $s_{1,2} = -\alpha$, producing the **fastest non-oscillatory decay** of any initial position or velocity error:
  $$
  \mathbf{e}(t) = \left[\mathbf{e}_0 + \left(\dot{\mathbf{e}}_0 + \alpha\,\mathbf{e}_0\right)t\right] e^{-\alpha t}
  $$
  with characteristic relaxation time $\tau = 1/\alpha$.

#### The Fundamental Tuning Trade-Off (Drift Suppression vs. Numerical Stiffness)

Why not simply set $\alpha = \beta = 10{,}000$ to crush constraint error instantaneously?

1. **Explicit Integrator Stability Limit:** Baumgarte's feedback inserts real eigenvalues $s = -\alpha$ directly into the system ODE Jacobian. For classical explicit RK4 with substep $h$, real-axis stability requires $|h s| \le 2.785$ (Section 5.4). At the default substep $h = 0.001\text{ s}$, any $\alpha > 2785\text{ s}^{-1}$ is **immediately unstable**, and even $\alpha > 200$ begins distorting RK4 phase/energy accuracy.
2. **Artificial Energy Injection:** Because Baumgarte stabilization modifies accelerations through constraint reactions $\boldsymbol{\lambda}$, aggressive gains on an initially unassembled or stiffly oscillating mechanism can pump noticeable artificial kinetic energy into the physical degrees of freedom.
3. **Practical Choice:** Critically damped gains $\alpha = \beta \in [1, 50]\text{ s}^{-1}$ balance drift control ($\tau \in [0.02, 1.0]\text{ s}$) against RK4 stability ($\alpha h \in [0.001, 0.05] \ll 2.785$).

### 3.3 Exact `msim-core` Defaults & Implementation

| Setting | 2D (`msim::planar::SimEnvironment`) | 3D (`msim::spatial::SimEnvironment`) |
|---|---|---|
| Default $(\alpha, \beta)$ | **`(10.0, 10.0)`** ($\tau = 0.1\text{ s}$) | **`(1.0, 1.0)`** ($\tau = 1.0\text{ s}$, matching Thesis Ch. 4.2.1) |
| Runtime configuration | `SetStabilization(double alpha, double beta)` | Same (`Simulation` base interface) |
| Validation rule | Requires finite $\alpha \ge 0, \beta \ge 0$; invalid input prints an error and changes neither | Same |
| Disabling stabilization | `SetStabilization(0.0, 0.0)` | Same |
| Coordinate / velocity projection | **None** (Baumgarte is the sole drift control) | **None** |

In both `odefun` (`msim-core/src/2D/simenvironment2d.cpp:128-133`) and `odefunspat` (`msim-core/src/3D/simenvironment.cpp`), $\boldsymbol{\gamma}^*$ is assembled **allocation-free** using two pre-sized $J\times 1$ workspace vectors `mCvelerror` and `mBaumgarte`:

1. Compute $\dot{\mathbf{C}} = \mathbf{C}_q \mathbf{v} + \mathbf{C}_t$ into `mCvelerror`.
2. Scale `mCvelerror` by $-2\alpha$, compute $+\beta^2 \mathbf{C}$ in `mBaumgarte`, and subtract `mBaumgarte` from `mCvelerror` (yielding $-2\alpha\dot{\mathbf{C}} - \beta^2\mathbf{C}$).
3. Add `mCvelerror` into `ISData.Qd` ($\boldsymbol{\gamma} \leftarrow \boldsymbol{\gamma}^*$) and copy into the bottom $J$ entries of `ISData.Qe`.

---

## 4. Schur Complement KKT Linear Solver (`src/schursolve.h/.cpp`)

Replacing $\boldsymbol{\gamma}$ by $\boldsymbol{\gamma}^*$ yields the $(B + J) \times (B + J)$ **saddle-point KKT system** solved at every RK4 stage:

$$
\begin{bmatrix}
\mathbf{M} & \mathbf{C}_q^T \\
\mathbf{C}_q & \mathbf{0}
\end{bmatrix}
\begin{bmatrix}
\dot{\mathbf{v}} \\
\boldsymbol{\lambda}
\end{bmatrix}
=
\begin{bmatrix}
\mathbf{Q}_e \\
\boldsymbol{\gamma}^*
\end{bmatrix}
$$

The 2011 MATLAB thesis (`RKCalcDyn2D/3D.m`) formed this full $(B + J) \times (B + J)$ matrix and solved it directly with MATLAB's backslash operator (`MATRIX \ RHS`), costing $O\!\left(\frac{2}{3}(B + J)^3\right)$ flops and requiring pivoting across the zero lower-right block. Modern `msim-core` exploits the **strictly diagonal mass matrix $\mathbf{M}$** from [Lecture 5](05-dynamics-and-forces.md) via block Gaussian elimination—the **Schur complement reduction** implemented in `msim-core/src/schursolve.h` and `msim-core/src/schursolve.cpp`.

### 4.1 Algebraic Derivation & SPD Theorem

Because $\mathbf{M} = \operatorname{diag}(m_0, m_1, \dots, m_{B-1})$ is diagonal, whenever every $m_j$ is finite and nonzero, $\mathbf{M}^{-1} = \operatorname{diag}(m_0^{-1}, \dots, m_{B-1}^{-1})$ is immediate ($B$ scalar divisions).

1. **Special case — unconstrained system ($J = 0$):** No linear system is factored at all (`schursolve.cpp:112-117`):
   $$
   \dot{v}_j = \frac{Q_{e, j}}{m_j}, \qquad j = 0, \dots, B - 1
   $$

2. **Constrained system ($J > 0$):** Solve the first block row for $\dot{\mathbf{v}}$:
   $$
   \dot{\mathbf{v}} = \mathbf{M}^{-1}\left(\mathbf{Q}_e - \mathbf{C}_q^T \boldsymbol{\lambda}\right)
   $$
   Substitute $\dot{\mathbf{v}}$ into the second block row $\mathbf{C}_q \dot{\mathbf{v}} = \boldsymbol{\gamma}^*$:
   $$
   \mathbf{C}_q \mathbf{M}^{-1} \mathbf{Q}_e - \left(\mathbf{C}_q \mathbf{M}^{-1} \mathbf{C}_q^T\right) \boldsymbol{\lambda} = \boldsymbol{\gamma}^*
   $$
   Rearranging produces the $J \times J$ **Schur complement system**:
   $$
   \mathbf{W}\,\boldsymbol{\lambda} = \mathbf{R}, \qquad
   \mathbf{W} \equiv \mathbf{C}_q \mathbf{M}^{-1} \mathbf{C}_q^T \in \mathbb{R}^{J \times J}, \qquad
   \mathbf{R} \equiv \mathbf{C}_q \mathbf{M}^{-1} \mathbf{Q}_e - \boldsymbol{\gamma}^* \in \mathbb{R}^J
   $$
   Once $\boldsymbol{\lambda}$ is found, back-substitution recovers $\dot{\mathbf{v}} = \mathbf{M}^{-1}(\mathbf{Q}_e - \mathbf{C}_q^T \boldsymbol{\lambda})$ in $O(\mathrm{nnz}(\mathbf{C}_q))$ time.

#### Theorem (Symmetric Positive Definiteness of $\mathbf{W}$)

*If every diagonal mass/inertia entry satisfies $m_j > 0$ and the constraint Jacobian $\mathbf{C}_q \in \mathbb{R}^{J \times B}$ has full row rank ($\operatorname{rank}(\mathbf{C}_q) = J$), then $\mathbf{W} = \mathbf{C}_q \mathbf{M}^{-1} \mathbf{C}_q^T$ is **Symmetric Positive Definite (SPD)**.*

**Proof:**
1. **Symmetry:** $\mathbf{W}^T = (\mathbf{C}_q \mathbf{M}^{-1} \mathbf{C}_q^T)^T = \mathbf{C}_q (\mathbf{M}^{-1})^T \mathbf{C}_q^T = \mathbf{C}_q \mathbf{M}^{-1} \mathbf{C}_q^T = \mathbf{W}$.
2. **Positive Definiteness:** Since $m_j > 0$, $\mathbf{M}^{-1/2} = \operatorname{diag}(m_0^{-1/2}, \dots, m_{B-1}^{-1/2})$ is real and invertible. For any nonzero vector $\mathbf{x} \in \mathbb{R}^J$:
   $$
   \mathbf{x}^T \mathbf{W} \mathbf{x} = \mathbf{x}^T \mathbf{C}_q \mathbf{M}^{-1/2} \mathbf{M}^{-1/2} \mathbf{C}_q^T \mathbf{x} = \left\|\mathbf{M}^{-1/2} \mathbf{C}_q^T \mathbf{x}\right\|_2^2 \ge 0
   $$
   Equality holds if and only if $\mathbf{C}_q^T \mathbf{x} = \mathbf{0}$. Because $\mathbf{C}_q$ has full row rank, $\ker(\mathbf{C}_q^T) = \{\mathbf{0}\}$, so $\mathbf{x}^T \mathbf{W} \mathbf{x} > 0$ for all $\mathbf{x} \neq \mathbf{0}$. $\square$

The payoff is huge: instead of LU-factoring an indefinite $(B + J)\times(B + J)$ matrix in $\frac{2}{3}(B + J)^3$ flops, we can **Cholesky-factor** ($\mathbf{W} = \mathbf{L}\mathbf{L}^T$) an SPD $J \times J$ matrix in $\frac{1}{3}J^3$ flops—for a typical mechanism with $B \approx J$, a **16× reduction in factorization flops**!

### 4.2 Column-Major Assembly, Sparsity Pattern & Size-Based Dispatch

Because `ml::DynamicMatrix<double>` stores entries in **column-major order**, `msim-core` assembles $\mathbf{W}$ as a sum of rank-1 outer products over the columns $j = 0, \dots, B - 1$ of $\mathbf{C}_q$:

$$
\mathbf{W} = \sum_{j=0}^{B-1} \frac{1}{m_j}\,(\mathbf{C}_q)_{:,j}\,(\mathbf{C}_q)_{:,j}^T, \qquad
\mathbf{R} = -\boldsymbol{\gamma}^* + \sum_{j=0}^{B-1} \frac{Q_{e,j}}{m_j}\,(\mathbf{C}_q)_{:,j}
$$

Each column $(\mathbf{C}_q)_{:,j}$ is contiguous in memory! Furthermore, every joint touches at most two bodies (`Bodyi` and `Bodyj`), so most entries of $(\mathbf{C}_q)_{:,j}$ are structural zeros. At `SimBegin()`, `msim::recordCqPattern` (`src/schursolve.h:140-163`) scans the joint topology once and records merged ascending row runs `[begin, end)` for every column $j$ in two compact `uint32_t` arrays:

- `Start` ($(B + 1) \times 1$): column $j$'s runs sit at indices $p \in [\text{Start}(j), \text{Start}(j + 1))$.
- `Ranges` ($2 n_{\text{runs}} \times 1$): run $p$ spans constraint rows $[\text{Ranges}(2p), \text{Ranges}(2p + 1))$.

#### Exact Compile-Time Dispatch Thresholds (`src/schursolve.h:45-85`)

`msim::schurSolve` dispatches statically to explicit template instantiations `schurSolveWith<SchurBuild, Factorization>` using three **benchmark-calibrated compile-time thresholds**:

| Constraint Rows $J$ | Threshold Constant | Assembly Build (`SchurBuild`) | Factorization (`tol = 1e-12`) | Empirical Rationale (`src/schursolve.h`) |
|---|---|---|---|---|
| $J < 6$ | `PatternFrom = 6` | `SchurBuild::Full` (all $J$ rows, skipping `cqj[i] == 0.0`) | `ml::LU` (full square $\mathbf{W}$) | Below 6 rows, pattern loop overhead costs 2–3% per step on small models. |
| $6 \le J < 12$ | `CholeskyFrom = 12` | `SchurBuild::Pattern` (outer $i$ over pattern; inner $k \in [0, J)$) | `ml::LU` (full square $\mathbf{W}$) | Cholesky's `sqrt` critical path is slower than LU on tiny matrices ($J = 5$: 114 ns vs. 96 ns). |
| $12 \le J < 24$ | `PatternInnerFrom = 24` | `SchurBuild::Pattern` (outer $i$ over pattern; inner $k \ge i$ only) | `ml::Cholesky` (lower triangle only) | Cholesky pulls ahead ($J = 23$: 1571 ns vs. 1719 ns); only lower triangle $k \ge i$ assembled. |
| $J \ge 24$ | — | `SchurBuild::PatternInner` (both $i$ and $k$ over pattern) | `ml::Cholesky` (lower triangle only) | Exploits chain sparsity in $\mathbf{W}$ and $\mathbf{R}$ ($J = 103$: 49.9 µs vs. 77.7 µs). |

> **Bit-Identical Non-Finite Guard (`schursolve.cpp`):** In `PatternInner`, if the column multiplier $v = C_q(i,j)/m_j$ or $u = Q_e(j)/m_j$ is `NaN` or `Inf`, the inner loop falls back to iterating all $J$ rows so IEEE-754 `0.0 * NaN = NaN` matches the full build bit-for-bit.

```mermaid
flowchart TD
    A["Stage KKT System<br/>M, Cq, Qe, gamma*"] --> D{"C12 Resting Fixed<br/>Bodies Eliminated?<br/>(FreeCols < BodyDOF)"}
    D -- Yes --> E["solveFreeSystem:<br/>Gather reduced Cq', M', Qe'<br/>(active size B' + J')"]
    D -- No --> F["Full Active System<br/>(active size B + J)"]
    E --> B{"Active constraint rows<br/>J_act == 0?"}
    F --> B
    B -- Yes --> C["Direct Divide:<br/>qdd[j] = Qe[j] / m[j]<br/>(0.0 for C12 held bodies)"]
    B -- No --> H{"schurSolve(J_act):<br/>Check finite nonzero m_j<br/>& dispatch on J_act"}
    H -- "J_act < 6" --> H1["Full + ml::LU"]
    H -- "6 <= J_act < 12" --> H2["Pattern + ml::LU"]
    H -- "12 <= J_act < 24" --> H3["Pattern (lower) + ml::Cholesky"]
    H -- "J_act >= 24" --> H4["PatternInner (lower) + ml::Cholesky"]
    H1 & H2 & H3 & H4 --> I{"Factor ok<br/>(tol = 1e-12)?"}
    I -- Yes --> J["Initial solve + 1-Step<br/>Augmented Iterative Refinement"]
    J --> K["Scatter to ANS<br/>(0.0 for C12 held bodies)"]
    I -- "No (zero/indefinite mass<br/>or singular W)" --> L["Augmented LU Fallback:<br/>Fill Cq, Cq^T in AugMat<br/>ml::LU::Factor(tol = 1e-12)"]
    L --> M{"LU ok?"}
    M -- Yes --> K
    M -- No --> N["Print error &<br/>ANS.Zero() (see B44)"]
```

### 4.3 Conditioning & One-Step Augmented Iterative Refinement

A classic subtlety of normal-equation / Schur-complement methods is **condition-number squaring**:

$$
\kappa(\mathbf{W}) = \kappa\!\left(\mathbf{C}_q \mathbf{M}^{-1} \mathbf{C}_q^T\right) \le \kappa(\mathbf{C}_q)^2 \cdot \frac{\max_j m_j}{\min_j m_j}
$$

For example, in the built-in 2D four-bar model `crankslider_c7`, the unreduced Schur complement reaches $\kappa(\mathbf{W}) \in [4 \times 10^5,\, 2.5 \times 10^6]$, whereas the original augmented KKT matrix has $\kappa \in [400,\, 2300]$. Without refinement, solving $\mathbf{W}\boldsymbol{\lambda} = \mathbf{R}$ alone can lose 3–4 digits of precision relative to direct augmented LU.

`msim-core` eliminates this accuracy gap at almost zero cost by performing **exactly one step of iterative refinement on the full augmented system**, reusing the already-computed `LU` or `Cholesky` factors of $\mathbf{W}$ (`src/schursolve.cpp:124-174`):

1. **Initial Schur solution:**
   $$
   \boldsymbol{\lambda}^{(0)} = \mathbf{W}^{-1} \mathbf{R}, \qquad
   \dot{\mathbf{v}}^{(0)} = \mathbf{M}^{-1}\left(\mathbf{Q}_e - \mathbf{C}_q^T \boldsymbol{\lambda}^{(0)}\right)
   $$
2. **Compute both augmented KKT residuals** (in the same pass):
   $$
   \mathbf{r}_1 = \mathbf{Q}_e - \mathbf{M}\dot{\mathbf{v}}^{(0)} - \mathbf{C}_q^T \boldsymbol{\lambda}^{(0)}, \qquad
   \mathbf{r}_2 = \mathbf{C}_q \dot{\mathbf{v}}^{(0)} - \boldsymbol{\gamma}^*
   $$
3. **Solve the Schur correction system using the existing factor of $\mathbf{W}$:**
   $$
   \delta\boldsymbol{\lambda} = \mathbf{W}^{-1}\left(\mathbf{C}_q \mathbf{M}^{-1}\mathbf{r}_1 + \mathbf{r}_2\right), \qquad
   \delta\dot{\mathbf{v}} = \mathbf{M}^{-1}\left(\mathbf{r}_1 - \mathbf{C}_q^T \delta\boldsymbol{\lambda}\right)
   $$
4. **Update solution:**
   $$
   \dot{\mathbf{v}} = \dot{\mathbf{v}}^{(0)} + \delta\dot{\mathbf{v}}, \qquad
   \boldsymbol{\lambda} = \boldsymbol{\lambda}^{(0)} + \delta\boldsymbol{\lambda}
   $$

Verified by `msim-core`'s `test_schur` suite, this single cheap triangular back-solve restores componentwise backward error within $2(n + 2)u$ (near IEEE-754 machine epsilon $u \approx 1.11 \times 10^{-16}$) whenever $\kappa(\mathbf{W}) u \le 10^{-6}$.

### 4.4 Elimination of Resting Fixed Bodies (C12 Optimization)

Almost every mechanical model includes at least one stationary ground body attached to a `fixed` joint (`planar::fixed` or `spatial::fixed`). Keeping a stationary ground body inside the KKT system wastes rows and columns, injects tiny $10^{-24}\text{–}10^{-35}$ round-off velocities into ground, and—when a ground body has a default mass/inertia orders of magnitude different from moving links—inflates $\kappa(\mathbf{W})$.

At `SimBegin()`, `msim::recordFreeSystem` (`src/schursolve.h:165-274`, `src/schursolve.cpp:196-267`) identifies every body $b$ that satisfies **both** conditions:

1. At least one joint has `joint.CalcMatrices == fixed<double>().CalcMatrices` and `joint.Bodyi == b`, **and**
2. Every initial velocity component of body $b$ is **exact `0.0`**.

All such bodies and all of their fixed joints' constraint rows are excluded from `mFreeCols` ($B' \times 1$) and `mFreeRows` ($J' \times 1$):

- **Dynamic solves (`msim::solveFreeSystem`):** Gathers the reduced Jacobian $\mathbf{C}'_q = \mathbf{C}_q(\text{FreeRows}, \text{FreeCols})$, reduced masses, and reduced RHS, runs `schurSolve` (using $J'$ for threshold dispatch!) with augmented LU fallback, and writes exact `+0.0` into `ANS` for every eliminated coordinate and fixed-joint multiplier.
- **2D Kinematic solves (`msim::solveFreeNewton`):** Gathers $\mathbf{C}'_q$ and $-\mathbf{C}'$, factors/solves the smaller $J'\times B'$ Newton step, and sets `+0.0` updates on held bodies.
- **Exact reaction recovery (`msim::heldBodyReactions`, `src/evaluateresults.h:101-128`):** When `EvaluateResults()` runs, the eliminated fixed body's exact reaction force is recovered analytically from static equilibrium:
  $$
  \mathbf{0} = \mathbf{Q}_{e,b} + \mathbf{F}_{\text{other joints}, b} - \boldsymbol{\lambda}_{\text{fix}, b} \implies \boldsymbol{\lambda}_{\text{fix}, b} = \mathbf{Q}_{e,b} + \mathbf{F}_{\text{other joints}, b}
  $$
  and assigned to body $b$'s first `fixed` joint.

**Measured impact:** Ground bodies remain bit-for-bit stationary, duplicate `fixed` joints on the same resting ground body become harmless instead of singular, and conditioning improves dramatically—in `crankslider_c7`, $\kappa(\mathbf{W})$ drops from **$4.2 \times 10^5$ down to $235$**!

> **Nonzero-Velocity Edge Case:** If a body attached to a `fixed` joint starts with *nonzero* initial velocity, `recordFreeSystem` deliberately **keeps** it in the active solve so Baumgarte stabilization pulls it smoothly back to its initial reference pose.

### 4.5 Augmented LU Fallback (`solveAugmented`)

`msim-core` never adds artificial Tikhonov regularization ($\epsilon\mathbf{I}$) to $\mathbf{W}$. Instead, if `schurSolve` declines (returns `false`) for any reason—a zero or non-finite mass/inertia entry, a negative mass making $\mathbf{W}$ indefinite on the Cholesky path, or a singular/near-singular pivot below `tol = 1e-12`—the solver transparently falls back to factoring the full $(B + J) \times (B + J)$ (or $(B' + J') \times (B' + J')$) augmented matrix `AugMat` with `ml::LU::Factor(..., 1e-12, err)` (scaled partial pivoting, [Chapra & Canale Fig. 10.2](../mathlib/solvers-and-integrators.md)):

- The off-diagonal blocks `AugMat(B + i, j) = AugMat(j, B + i) = Cq(i, j)` are populated only on this fallback path (avoiding unnecessary writes on the fast Schur path).
- If full augmented LU also fails (`err == -1`, truly singular/lock-up configuration), the solver prints `"Error in LU decomposition"` to `std::cout` and zeroes `ANS` (see [Open Bug B44](07-software-architecture-and-api.md#6-known-implementation-notes-and-edge-cases)).

---

## 5. Explicit RK4 Time Integration, Substepping & Numerical Stability

### 5.1 First-Order State-Space Conversion

With the KKT solver returning $\dot{\mathbf{v}}(\mathbf{q}, \mathbf{v}, t)$ at any state, the second-order constrained dynamics become a first-order explicit ODE $\dot{\mathbf{Y}} = \mathbf{f}(t, \mathbf{Y})$:

- **2D Planar (`msim::planar`, $\mathbf{Y} \in \mathbb{R}^{6n_b}$):**
  $$
  \mathbf{Y} = \begin{bmatrix} \mathbf{q} \\ \dot{\mathbf{q}} \end{bmatrix}, \qquad
  \dot{\mathbf{Y}} = \begin{bmatrix} \dot{\mathbf{q}} \\ \ddot{\mathbf{q}} \end{bmatrix}
  $$
- **3D Spatial (`msim::spatial`, $\mathbf{Y} \in \mathbb{R}^{13n_b}$):**
  $$
  \mathbf{Y} = \begin{bmatrix} \mathbf{q} \\ \mathbf{v} \end{bmatrix}, \qquad
  \dot{\mathbf{Y}} =
  \begin{bmatrix}
  \left\{\dot{\mathbf{R}}_i,\; \frac{1}{2}\mathbf{L}_i(\mathbf{p}_i)^T \boldsymbol{\omega}'_i\right\}_{i=0}^{n_b - 1} \\
  \left\{\ddot{\mathbf{R}}_i,\; \dot{\boldsymbol{\omega}}'_i\right\}_{i=0}^{n_b - 1}
  \end{bmatrix}
  $$

### 5.2 Classical RK4 (`ml::RK4::Step`) & Fixed Substepping

Over each internal substep $h$, `msim-core` advances $\mathbf{Y}$ using the classical 4th-order Runge–Kutta integrator `ml::RK4::Step` (`msim-mathlib/include/mathlib/RK4.h:24-44`):

$$
\begin{aligned}
\mathbf{K}_1 &= \mathbf{f}\!\left(t,\; \mathbf{Y}\right) \\
\mathbf{K}_2 &= \mathbf{f}\!\left(t + \tfrac{1}{2}h,\; \mathbf{Y} + \tfrac{1}{2}h\,\mathbf{K}_1\right) \\
\mathbf{K}_3 &= \mathbf{f}\!\left(t + \tfrac{1}{2}h,\; \mathbf{Y} + \tfrac{1}{2}h\,\mathbf{K}_2\right) \\
\mathbf{K}_4 &= \mathbf{f}\!\left(t + h,\; \mathbf{Y} + h\,\mathbf{K}_3\right) \\
\mathbf{Y}_{n+1} &= \mathbf{Y}_n + \frac{h}{6}\left(\mathbf{K}_1 + 2\mathbf{K}_2 + 2\mathbf{K}_3 + \mathbf{K}_4\right)
\end{aligned}
$$

Each call to `Simulation::Step()` advances by $\Delta t = \text{GetStepSize()}$ (default `0.010` s, valid on $(0, 4294967.0]$ s) by dividing $\Delta t$ into $n$ equal substeps of size $h$:

$$
n = \max\!\left(1,\; \operatorname{round}\!\left(\frac{\Delta t}{0.001}\right)\right), \qquad h = \frac{\Delta t}{n}
$$

At the default step size $\Delta t = 0.010\text{ s}$, every `Step()` executes $n = 10$ RK4 substeps of $h = 0.001\text{ s}$ (40 RHS/KKT evaluations per step). Two subtle engineering invariants keep time stepping exact:

- **Drift-free integer clock (C5):** Rather than accumulating `time += h` (which drifts over thousands of steps in IEEE-754 binary floating point), `SimEnvironment` tracks a 64-bit integer counter `mSubstepCount` relative to `mStartTime` and computes $t_k = \text{mStartTime} + k \cdot h$.
- **Post-substep state unpack (C6):** Because RK4's 4th stage leaves stage-4 input $\mathbf{Y} + h\mathbf{K}_3$ inside `coord.q`/`coord.qd`, `DynSolver` explicitly unpacks the final updated `mISData.Y` back into `coord.q` and `coord.qd` after the substep loop finishes.
- **Zero-allocation warm steps:** All RK4 stage buffers (`mK1..mK4`, `mYTemp`), Schur workspaces, and solver factorizations are pre-allocated once; every warm `Step()` performs **0 heap allocations** (enforced by `test_allocations`).

### 5.3 Quaternion Norm Drift Analysis (No Post-Step Renormalization)

In [Lecture 5](05-dynamics-and-forces.md), we noted that `msim::spatial` does **not** append $\mathbf{p}_i^T \mathbf{p}_i - 1 = 0$ to the KKT matrix, nor does `msim-core` (`v0.7.1`) renormalize $\mathbf{p}_i \leftarrow \mathbf{p}_i / \|\mathbf{p}_i\|_2$ after each RK4 substep. Why does this work so well—and where are its limits?

1. **Continuous exactness:** Along the exact differential equation $\dot{\mathbf{p}}_i = \frac{1}{2}\mathbf{L}_i(\mathbf{p}_i)^T \boldsymbol{\omega}'_i$, the norm squared is an exact analytical invariant:
   $$
   \frac{d}{dt}\left(\mathbf{p}_i^T \mathbf{p}_i\right) = 2\mathbf{p}_i^T \dot{\mathbf{p}}_i = \mathbf{p}_i^T \mathbf{L}_i^T \boldsymbol{\omega}'_i = \underbrace{\left(\mathbf{L}_i \mathbf{p}_i\right)^T}_{\mathbf{0}^T} \boldsymbol{\omega}'_i = 0
   $$
2. **Discrete RK4 truncation behavior:** Classical RK4 is not a Lie-group or quadratic-invariant-preserving integrator. For constant angular velocity magnitude $\omega = \|\boldsymbol{\omega}'_i\|_2$, the exact solution is a rotation on the 4-sphere $S^3$ with eigenvalue $\pm i\omega/2$. The RK4 stability amplification factor $R(z) = 1 + z + \frac{z^2}{2} + \frac{z^3}{6} + \frac{z^4}{24}$ evaluated at $z = i\frac{\omega h}{2}$ satisfies:
   $$
   |R(i\theta)|^2 = 1 - \frac{\theta^6}{72} + \frac{\theta^8}{576}, \qquad \theta = \frac{\omega h}{2}
   $$
   Notice the astonishing sixth-order accuracy in norm preservation! At $\omega = 10\text{ rad/s}$ and $h = 0.001\text{ s}$, $\theta = 0.005$, so the norm-squared drift per substep is only $\theta^6 / 72 \approx 2.2 \times 10^{-16}$—at the level of IEEE-754 double-precision round-off! Across multi-second 3D chains in `msim-core`'s `test_chains` suite at $h = 0.001\text{ s}$, $|\|\mathbf{p}_i\|^2 - 1|$ stays well below **$10^{-8}$**.
3. **Engineering caution:** Because there is no post-step renormalization in `v0.7.1`, simulations combining very high spin rates ($\omega \gtrsim 200\text{ rad/s}$) with large substeps or very long durations should reduce `SetStepSize` (or monitor $\|\mathbf{p}_i\|_2 - 1$ via `GetBodyEulerParameters(id)`) to ensure $\mathbf{A}(\mathbf{p}_i)$ remains orthogonal.

### 5.4 RK4 Stability, Stiffness & Comparison with Thesis `ode45`

Applying RK4 to a linear test mode $\dot{y} = \mu y$ yields $y_{n+1} = R(\mu h)\,y_n$, which is stable when $|R(\mu h)| \le 1$:

- **Purely oscillatory mode ($\mu = \pm i\omega_n$, undamped spring–mass):** Stable for:
  $$
  \omega_n\,h \le 2\sqrt{2} \approx 2.828
  $$
  *Worked check (`quarter_car` built-in model):* The stiffest mode is the unsprung wheel ($m_w = 35\text{ kg}$) on the tire spring ($k_t = 160{,}000\text{ N/m}$) plus suspension ($k_s = 16{,}000\text{ N/m}$):
  $$
  \omega_{\max} \approx \sqrt{\frac{k_t + k_s}{m_w}} = \sqrt{\frac{176{,}000}{35}} \approx 70.9\text{ rad/s} \implies \omega_{\max}\,h \approx 0.071 \ll 2.828
  $$
  So `quarter_car` is comfortably stable and accurate at $h = 0.001\text{ s}$!
- **Purely damped / Baumgarte mode ($\mu = -\alpha$):** Stable for:
  $$
  \alpha\,h \le 2.785
  $$
  At $h = 0.001\text{ s}$, even $\alpha = 10$ gives $\alpha h = 0.01 \ll 2.785$.

> **Why Fixed-Step RK4 Instead of the Thesis's Adaptive `ode45`?**
> John Dye's 2011 MATLAB thesis used MATLAB's adaptive Dormand–Prince RK4(5) solver (`ode45`). Modern `msim-core` deliberately chose **deterministic fixed-step RK4** (`ml::RK4::Step`) for three engineering reasons:
> 1. **Real-time interactive stepping:** Predictable, bounded wall-clock cost per `Step()` for `msim-gui`'s real-time loop and closed-loop signal-block controllers.
> 2. **Zero-allocation execution:** Fixed substep buffers eliminate dynamic trajectory resizing during stepping.
> 3. **Bit-for-bit determinism:** Identical step sequences enable SHA-256 regression testing (`tests/scenarios`) across builds.
>
> As seen in the thesis's 2D FEM beam-pendulum study ([Lecture 5](05-dynamics-and-forces.md#64-multiphysics-extensibility-2d-fem-flexible-beam-and-pendulum-coupling)), any explicit Runge–Kutta method—fixed or adaptive—will struggle on severely stiff systems ($\omega_{\max} \gg 10^3\text{ rad/s}$), where smaller step sizes (e.g., `SetStepSize(0.0001)` giving $h = 10^{-4}\text{ s}$) or future implicit DAE integrators (BDF / HHT-$\alpha$ / Generalized-$\alpha$) are required.

---

## 6. Theory-to-Code Cross-Reference

| Theoretical Concept | Formula / Parameter | `msim-core` / `msim-mathlib` Location |
|---|---|---|
| Baumgarte stabilization | $\boldsymbol{\gamma}^* = \boldsymbol{\gamma} - 2\alpha(\mathbf{C}_q\mathbf{v} + \mathbf{C}_t) - \beta^2\mathbf{C}$ (2D: `10, 10`; 3D: `1, 1`) | `msim-core/src/2D/simenvironment2d.cpp` (`odefun`), `src/3D/simenvironment.cpp` (`odefunspat`), `include/msim/simulation.h` |
| Schur complement reduction | $\mathbf{W} = \mathbf{C}_q\mathbf{M}^{-1}\mathbf{C}_q^T$, $\mathbf{R} = \mathbf{C}_q\mathbf{M}^{-1}\mathbf{Q}_e - \boldsymbol{\gamma}^*$ | `msim-core/src/schursolve.h`, `src/schursolve.cpp` (`schurSolve`, `schurSolveWith`) |
| Structural sparsity pattern | Column-wise merged row runs `Start`, `Ranges` | `msim-core/src/schursolve.h` (`recordCqPattern`, `forEachCqRun`) |
| Dispatch thresholds | `PatternFrom = 6`, `CholeskyFrom = 12`, `PatternInnerFrom = 24` | `msim-core/src/schursolve.h:45-58` |
| 1-step augmented iterative refinement | $\delta\boldsymbol{\lambda} = \mathbf{W}^{-1}(\mathbf{C}_q\mathbf{M}^{-1}\mathbf{r}_1 + \mathbf{r}_2)$ | `msim-core/src/schursolve.cpp:124-174` |
| Resting fixed-body elimination (C12) | Omit resting `fixed` bodies; recover reactions statically | `msim-core/src/schursolve.h/.cpp` (`recordFreeSystem`, `solveFreeSystem`, `solveFreeNewton`), `src/evaluateresults.h` (`heldBodyReactions`) |
| Augmented LU fallback | Full `AugMat` with `ml::LU::Factor(..., 1e-12, err)` | `msim-core/src/schursolve.cpp:269-295` (`solveAugmented`) |
| Linear factorizations | Scaled partial pivoting LU & right-looking SPD Cholesky | `msim-mathlib/include/mathlib/LU.h`, `Cholesky.h` |
| Fixed-step RK4 & substepping | `ml::RK4::Step`, $n = \max(1, \operatorname{round}(\Delta t / 0.001))$, integer clock | `msim-mathlib/include/mathlib/RK4.h`, `msim-core/src/2D/simenvironment2d.cpp`, `src/3D/simenvironment.cpp` |

---

## 7. Review Exercises

1. **Drift Quantification:** A planar pendulum of length $L = 1\text{ m}$ swings with constant numerical centripetal acceleration bias $\epsilon_a = 10^{-4}\text{ m/s}^2$ and zero stabilization ($\alpha = \beta = 0$). Assuming $\mathbf{C}_0 = \mathbf{0}, \dot{\mathbf{C}}_0 = \mathbf{0}$, how far has the pin joint separated after $t = 10\text{ s}$? Now set $\alpha = \beta = 10\text{ s}^{-1}$ and compute the steady-state offset $e_{\text{ss}}$ from $\ddot{e} + 2\alpha\dot{e} + \beta^2 e = \epsilon_a$.
2. **Schur Flop Comparison:** For a 10-body 3D spatial chain connected by 9 spherical joints plus 1 resting fixed ground body ($B' = 54$, $J' = 27$), compare the approximate cubic factorization cost $\frac{2}{3}(B' + J')^3$ of full augmented LU against $\frac{1}{3}J'^3$ of Cholesky Schur complement.
3. **Iterative Refinement Algebra:** Show that if $\dot{\mathbf{v}}^{(0)}$ and $\boldsymbol{\lambda}^{(0)}$ are updated by $\delta\dot{\mathbf{v}} = \mathbf{M}^{-1}(\mathbf{r}_1 - \mathbf{C}_q^T\delta\boldsymbol{\lambda})$ and $\delta\boldsymbol{\lambda} = \mathbf{W}^{-1}(\mathbf{C}_q\mathbf{M}^{-1}\mathbf{r}_1 + \mathbf{r}_2)$, then in exact arithmetic $(\dot{\mathbf{v}}^{(0)} + \delta\dot{\mathbf{v}},\, \boldsymbol{\lambda}^{(0)} + \delta\boldsymbol{\lambda})$ satisfies the original KKT system identically.
4. **RK4 Stability Budget:** Suppose you model a stiff contact spring with $k = 10^7\text{ N/m}$ on a $m = 1\text{ kg}$ body using `msim-core`. Compute $\omega_n = \sqrt{k/m}$ and determine the maximum safe `SetStepSize` (recall $h = \Delta t / \max(1, \operatorname{round}(\Delta t / 0.001))$) that satisfies $\omega_n h < 2.828$.

---

*Previous: [Lecture 5: Multibody Dynamics, Quasi-Velocities & Force Elements](05-dynamics-and-forces.md) · Next: [Lecture 7: Software Architecture, C++ & Python API](07-software-architecture-and-api.md) · [Course Index](index.md)*
