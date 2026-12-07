# Linear Solvers, RK4 & Quadrature

This page walks through the four compiled numerical algorithms in `msim-mathlib` (`namespace ml`):

- **`ml::LU`** (`include/mathlib/LU.h`, `src/LU.cpp`) — Gaussian elimination with scaled partial pivoting
- **`ml::Cholesky`** (`include/mathlib/Cholesky.h`, `src/Cholesky.cpp`) — right-looking paired-column $\mathbf{L}\mathbf{L}^T$ factorization for SPD matrices
- **`ml::RK4`** (`include/mathlib/RK4.h`, `src/RK4.cpp`) — allocation-free classical 4th-order Runge–Kutta integrator
- **Composite Quadrature** (`include/mathlib/Quadrature.h`, `src/Quadrature.cpp`) — `trapezoid`, `simpson`, and $p$-point `gaussLegendre` ($p = 1 \dots 5$)

It also explains how `msim-core`'s `schurSolve` dispatches across `ml::LU` and `ml::Cholesky` at every RK4 stage.

---

## Dense LU Decomposition (`ml::LU`)

`ml::LU` computes the factorization

$$
\mathbf{P}\mathbf{A} = \mathbf{L}\mathbf{U}
$$

for a general square $n \times n$ matrix $\mathbf{A}$, where $\mathbf{P}$ is a row permutation matrix, $\mathbf{L}$ is unit lower triangular ($L_{ii} = 1$), and $\mathbf{U}$ is upper triangular. The algorithm follows Chapra & Canale (*Numerical Methods for Engineers*, Fig. 10.2) while optimizing memory layout for column-major storage with **bit-for-bit IEEE-754 equivalence**.

### Public Interface & Workspace Reuse

```cpp
namespace ml {
class LU {
public:
    LU();
    void ludecomp(DynamicMatrix<double>& A, DynamicMatrix<double>& B, DynamicMatrix<double>& X);
    void Factor(const DynamicMatrix<double>& A, double tol, double& err);
    void Solve(const DynamicMatrix<double>& B, DynamicMatrix<double>& X);
    double Determinant();
    void Inverse(DynamicMatrix<double>& X);
    void GetL(DynamicMatrix<double>& L);
    void GetU(DynamicMatrix<double>& U);
    uint32_t GetPivot(uint32_t i);
};
}
```

- **Owned Reusable Buffers:** `mA` ($n \times n$, packed $\mathbf{L}$ and $\mathbf{U}$ with rows physically in pivot order), `mRow` ($n \times 1$, mapping pivot row $i$ to original row `mRow(i)`), `mScale` ($n \times 1$, row scales physically swapped with `mA`), `mFullUpdate` ($n \times 1$, zero-skipping safety flags), plus `mB` and `mX` ($n \times 1$).
- **Zero-Allocation Reuse:** When `Factor()` is called repeatedly with the same matrix dimension $n$, all six internal buffers are reused in place with zero heap allocations.

### Algorithm Walkthrough & Complexity

| Operation | Floating-Point Cost | Memory Access Pattern |
|---|---|---|
| `Factor(A, tol, err)` | $\frac{2}{3}n^3 + O(n^2)$ flops | Column-major contiguous elimination (`col[i] -= colk[i] * akj`) |
| `Solve(B, X)` ($m$ RHS columns) | $2 m n^2$ flops | Permutes each column $c$ into contiguous `mB`, writes directly into column $c$ of `X` |
| `Determinant()` | $n$ multiplications + $O(n)$ cycle walk | $O(1)$ extra memory |
| `Inverse(X)` | $\approx 2 n^3$ flops ($n$ unit-vector solves) | Reuses `mB` and `mX` |

1. **Row Scaling:** Scans column-by-column ($j = 0 \dots n-1$) to compute row scale factors $s_i = \max_{0 \le j < n} |A_{ij}|$ in exact ascending $j$ order. Scaling makes pivot selection invariant to row-wise unit rescaling (e.g., mixing meter-scale translational constraints with radian-scale rotational constraints).
2. **Scaled Partial Pivoting (`LU::pivot`):**
   - At elimination step $k$, initializes $p = k$ and $\text{big} = |a_{kk} / s_k|$.
   - Scans candidates $i = k+1 \dots n-1$, computing $|a_{ik} / s_i|$ once per candidate and updating $(p, \text{big})$ on strict improvement (`dummy > big`).
   - If $p \ne k$, **physically swaps** all $n$ columns of rows $p$ and $k$ in `mA`, alongside `mRow(p) <-> mRow(k)` and `mScale(p) <-> mScale(k)`. Physical swaps eliminate logical row indirection during the $O(n^3)$ elimination loop.
   - Returns `big` so `decompose` tests singularity without dividing again.
3. **Singularity Check (NaN-Safe & Zero-Safe):**
   - Step $k$ fails (`err = -1`, aborting early) if:

     ```cpp
     if (!(big >= tol) || a(k, k) == 0.0)
     ```

   - Writing `!(big >= tol)` instead of `big < tol` guarantees that `NaN` (for example from a zero row yielding $0/0$) is flagged as singular. The explicit `a(k, k) == 0.0` check ensures exact zero pivots still fail even when `tol == 0.0`.
   - After the elimination loop finishes $k = 0 \dots n-2$, the final diagonal entry $k = n - 1$ receives the identical test: `!(std::fabs(a(n-1, n-1) / scale(n-1)) >= tol) || a(n-1, n-1) == 0.0`.
4. **Column-Oriented Elimination (`LU::decompose`):**
   - Scales the multiplier column: `colk[i] = colk[i] / akk` for $i = k+1 \dots n-1$ (stored in the strict lower triangle of `mA`).
   - For each trailing column $j = k+1 \dots n-1$, reads `akj = col[k]` and updates contiguously down column $j$:

     ```cpp
     for (uint32_t i = k + 1; i < n; i++)
         col[i] = col[i] - colk[i] * akj;
     ```

5. **Bit-Exact Zero-Skipping (`SkipZerosFrom = 24`):**
   For $n \ge 24$, `LU::decomposeSkippingZeros` exploits structural zeros common in multibody chains without changing a single IEEE-754 bit:
   - During the initial scale scan, marks `fullUpdate(j) = 1` if any entry in column $j$ is `-0.0` (`d == 0.0 && std::signbit(d)`) or `NaN`.
   - At step $k$, checks `finiteFactors = all(|colk[i]| <= DBL_MAX)`.
   - Skips updating column $j$ **if and only if** `akj == 0.0 && finiteFactors && fullUpdate(j) == 0`.
   - **IEEE-754 Exactness Proof:** When every multiplier $f_i$ is finite and $a_{kj} = \pm 0$, every product $f_i \cdot a_{kj}$ is $\pm 0$. In IEEE-754 round-to-nearest-even, $x - (\pm 0) \equiv x$ bit-for-bit for every value of $x$ *except* (a) $x = -0.0$ with a $-0.0$ product (which flips $-0.0 - (-0.0) = +0.0$), or (b) a signaling `NaN` (which subtraction quiets). Because subtraction never creates `-0.0` from non-`-0.0` inputs, every `NaN` generated by elimination is already quiet, and row swaps keep elements within their own column, a column with `fullUpdate(j) == 0` never acquires `-0.0` or a signaling `NaN` during elimination. Meanwhile, if any $f_i$ is infinite or `NaN`, $\infty \cdot 0 = \text{NaN}$, so `!finiteFactors` forces the full update. Below $n = 24$, the check overhead outweighs the savings, so `decompose` runs directly.

6. **Multi-RHS In-Place `Solve(B, X)` vs. Legacy `ludecomp`:**
   - `Solve(B, X)` accepts any $n \times m$ right-hand side `B` and allows **`&X == &B`** (in-place solve). For each column $c$, it gathers `b[i] = B(mRow(i), c)` into `mB` first, then runs `substitutePermuted` writing directly into column $c$ of `X`:
     - Forward pass ($\mathbf{L}\mathbf{y} = \mathbf{P}\mathbf{b}$ in place on `b`): `sum = b[i]; for (j = 0..i-1) sum += -d[i + j*n] * b[j]; b[i] = sum;`
     - Back pass ($\mathbf{U}\mathbf{x} = \mathbf{y}$ into `x`): `x[r] = (b[r] - sum) / d[r + r*n];` for $r = n-1$ down to $0$.
   - `ludecomp(A, B, X)` is the legacy one-shot interface retained for backward compatibility: it hardcodes `tol = 0.01`, allocates fresh temporaries, overwrites `B`, and copies row-permuted `L\U` back into `A` on success (or prints `"Error in LU decomposition"` leaving `A`, `B`, `X` untouched on failure).

7. **O(1)-Memory Cycle-Counting `Determinant()`:**
   Because $\det(\mathbf{L}) = 1$ and $\det(\mathbf{P}\mathbf{A}) = \det(\mathbf{P})\det(\mathbf{A}) = \prod_{i=0}^{n-1} U_{ii}$, the determinant is:

   $$
   \det(\mathbf{A}) = (-1)^{n - c} \prod_{i=0}^{n-1} U_{ii}
   $$

   where $c$ is the number of disjoint cycles in the permutation `mRow`. Rather than allocating a visited-flag array, `Determinant()` counts each cycle uniquely at its smallest index $i$: starting from `j = mRow(i)`, it walks `while (j > i) j = mRow(j);` and increments `cycles` if `j == i`. Returns `quiet_NaN()` if unfactored or singular.

8. **Partial Factor Inspection (`GetL`, `GetU`, `GetPivot`):** Both `GetL` and `GetU` remain callable even after `err == -1`, enabling inspection of partial factors up to the failing pivot.

---

## Symmetric Positive Definite Cholesky (`ml::Cholesky`)

Added in `v0.6.0` specifically to accelerate `msim-core`'s SPD Schur complement $\mathbf{W} = \mathbf{C_q}\mathbf{M}^{-1}\mathbf{C_q}^T$, `ml::Cholesky` computes:

$$
\mathbf{A} = \mathbf{L}\mathbf{L}^T
$$

reading **only the lower triangle** ($i \ge j$) of $\mathbf{A}$. The strict upper triangle of $\mathbf{A}$ is never read or written.

### Public Interface & Complexity

```cpp
namespace ml {
class Cholesky {
public:
    Cholesky();
    void Factor(const DynamicMatrix<double>& A, double tol, double& err);
    void Solve(const DynamicMatrix<double>& B, DynamicMatrix<double>& X);
    double Determinant();
    void GetL(DynamicMatrix<double>& L);
};
}
```

- **Factorization Cost:** $\frac{1}{3}n^3 + O(n^2)$ flops (half the arithmetic of `ml::LU`) plus $n$ square roots, with no pivoting required because SPD matrices have unconditionally bounded element growth ($\|L\|_F^2 = \operatorname{tr}(\mathbf{A})$).
- **Solve Cost:** $2 m n^2$ flops for $m$ right-hand sides, with **zero divisions** on the solve critical path.
- **Workspace Reuse:** Reuses `mL` ($n \times n$), `mScale`, `mFullUpdate`, `mInvDiag`, and `mB` ($n \times 1$) whenever $n$ is unchanged.

### Exact Algorithmic Details

1. **Mirrored Row Scaling (Lower-Triangle Only):**
   Computes the exact symmetric row infinity norms $s_k = \max_{0 \le j < n} |A_{kj}|$ while touching only the lower triangle: as it scans column $j$ for $i = j \dots n-1$, it updates both `scale(i)` and `scale(j)` with $|a_{ij}|$.
2. **Pivot & SPD Test (`rootColumn`):**
   At column $k$, inspects the updated diagonal $p = L_{kk}$ and rejects (`return false`, setting `err = -1` and leaving $p$ unrooted in the partial factor) if:

   ```cpp
   if (!(p > 0.0) || !(p / scale(k) >= tol))
       return false;
   ```

   This single test catches zero, negative (indefinite), sub-tolerance (near-singular), and `NaN` pivots. On success, sets $L_{kk} = \sqrt{p}$ and divides subdiagonal entries $L_{ik} \leftarrow L_{ik} / L_{kk}$ for $i = k+1 \dots n-1$, recording whether all factors in column $k$ are finite (`std::fabs(colk[i]) <= DBL_MAX`).
3. **2-Column Paired Right-Looking Elimination (`k += 2`) with Rollback:**
   To halve trailing-matrix memory traffic while keeping every element's floating-point rounding order identical to single-step right-looking Cholesky, the outer loop pairs steps $k$ and $k + 1$:
   1. Calls `rootColumn` on column $k$ (returns `err = -1` on failure).
   2. Updates column $k + 1$ alone from column $k$ (honoring zero-skipping).
   3. Calls `rootColumn` on column $k + 1$. **Exact Rollback Guarantee:** if step $k + 1$ fails, the code first completes step $k$'s pending updates on columns $j = k+2 \dots n-1$ before returning `err = -1`, guaranteeing that `GetL()` yields the exact same partial factor as single-step right-looking Cholesky.
   4. For each trailing column $j = k+2 \dots n-1$, checks independent zero-skip predicates `first` (step $k$) and `second` (step $k+1$). When both apply, updates column $j$ in a single contiguous sweep:

      ```cpp
      for (uint32_t i = j; i < n; i++)
          col[i] = (col[i] - colk[i] * ljk) - colk1[i] * ljk1;
      ```

      Explicit parentheses ensure each product and each subtraction rounds individually in exact $k$-then-$(k+1)$ order.
   5. If $n$ is odd, runs a final `rootColumn` at $k = n - 1$.
4. **Bit-Exact Zero-Skipping (`SkipZerosFrom = 24`):**
   Uses the same IEEE-754 safety proof as `ml::LU`: for $n \ge 24$, `fullUpdate(j)` flags any `-0.0` or `NaN` in column $j$'s lower triangle, and step $k$ skips updating column $j$ whenever `l(j, k) == 0.0 && finite && fullUpdate(j) == 0`.
5. **Precomputed Diagonal Reciprocals (`mInvDiag`):**
   Immediately after a successful `decompose`, `Factor()` computes `mInvDiag(k) = 1.0 / L(k, k)` once per factorization. Because `msim-core`'s iterative refinement calls `Solve()` **twice** per factorization, replacing $2n$ serial floating-point divisions per solve with multiplications removes division latency from the critical path.
6. **Hybrid Forward Solve (`ColumnSolveFrom = 24`) & Contiguous Back Solve:**
   `Solve(B, X)` supports multi-column `B` and in-place `&X == &B`:
   - **Forward solve $\mathbf{L}\mathbf{y} = \mathbf{b}$:**
     - For $n < 24$: row-wise inner dot product (low loop overhead on small vectors).
     - For $n \ge 24$: column-wise SAXPY (`b[i] = b[i] - colj[i] * y` down contiguous column $j$ of $\mathbf{L}$). Both paths perform the exact same subtractions in ascending $j$ order per row.
   - **Backward solve $\mathbf{L}^T\mathbf{x} = \mathbf{y}$:** Walks $i = n-1$ down to $0$. Because row $i$ of $\mathbf{L}^T$ *is* contiguous column $i$ of $\mathbf{L}$, `s = s - coli[j] * x[j]` streams contiguously at every dimension $n$.
7. **`Determinant()`:** Computes $\det(\mathbf{A}) = \prod_{k=0}^{n-1} L_{kk}^2$ (returns `quiet_NaN()` if unfactored or non-SPD).

---

## How `msim-core`'s `schurSolve` Leverages `ml::LU` and `ml::Cholesky`

At every RK4 stage, `msim-core` (`msim-core/src/schursolve.h`, `msim-core/src/schursolve.cpp`) solves the $(B + J) \times (B + J)$ saddle-point KKT system for $B$ velocity coordinates ($3 n_b$ in 2D, $6 n_b$ in 3D) and $J$ scalar constraints:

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

Because $\mathbf{M} = \operatorname{diag}(m_0, \dots, m_{B-1})$ is diagonal, whenever every $m_j$ is finite and nonzero, block elimination reduces the system to the $J \times J$ Schur complement:

$$
\mathbf{W}\boldsymbol{\lambda} = \mathbf{R}, \qquad
\mathbf{W} = \mathbf{C_q}\mathbf{M}^{-1}\mathbf{C_q}^T, \qquad
\mathbf{R} = \mathbf{C_q}\mathbf{M}^{-1}\mathbf{Q_e} - \boldsymbol{\gamma}^*
$$

For positive masses/inertias and full-row-rank $\mathbf{C_q}$, $\mathbf{W}$ is symmetric positive definite. `msim::schurSolve` dispatches statically by constraint count $J$ (measured after eliminating resting fixed bodies):

| Constraint Rows $J$ | Assembly of $\mathbf{W}$ | Factorization (`tol = 1e-12`) | Why This Threshold? |
|---|---|---|---|
| $J < 6$ (`PatternFrom = 6`) | Full dense assembly (skipping zero `Cq` entries) | `ml::LU` (full $\mathbf{W}$) | Sparse pattern bookkeeping costs more than full scans on tiny systems |
| $6 \le J < 12$ (`CholeskyFrom = 12`) | Sparsity-pattern outer loop | `ml::LU` (full $\mathbf{W}$) | Below $J = 12$, `Cholesky`'s serial `std::sqrt` latency makes `LU` slightly faster |
| $12 \le J < 24$ (`PatternInnerFrom = 24`) | Pattern outer loop, **lower triangle only** ($k \ge i$) | `ml::Cholesky` (lower triangle) | `Cholesky` halves both assembly and factorization flops |
| $J \ge 24$ | Pattern outer & inner loops, **lower triangle only** | `ml::Cholesky` (lower triangle, zero-skipping & column forward solve both active!) | Exploits chain sparsity in $\mathbf{W}$ and hits both `SkipZerosFrom = 24` and `ColumnSolveFrom = 24` |

### Iterative Refinement & Augmented Fallback

Because $\kappa(\mathbf{W})$ can scale as $\kappa(\mathbf{C_q})^2 \cdot (\max m / \min m)$, `schurSolve` calls `Solver.Solve` **twice** against the same `ml::LU` or `ml::Cholesky` factorization:

1. Solve $\mathbf{W}\boldsymbol{\lambda}^{(0)} = \mathbf{R}$ and recover $\ddot{\mathbf{q}}^{(0)} = \mathbf{M}^{-1}(\mathbf{Q_e} - \mathbf{C_q}^T \boldsymbol{\lambda}^{(0)})$.
2. Compute the full augmented residuals $\mathbf{r}_1 = \mathbf{Q_e} - \mathbf{M}\ddot{\mathbf{q}}^{(0)} - \mathbf{C_q}^T\boldsymbol{\lambda}^{(0)}$ and $\mathbf{r}_2 = \mathbf{C_q}\ddot{\mathbf{q}}^{(0)} - \boldsymbol{\gamma}^*$.
3. Solve $\mathbf{W}\,\delta\boldsymbol{\lambda} = \mathbf{C_q}\mathbf{M}^{-1}\mathbf{r}_1 + \mathbf{r}_2$ reusing the existing factors, recover $\delta\ddot{\mathbf{q}} = \mathbf{M}^{-1}(\mathbf{r}_1 - \mathbf{C_q}^T\delta\boldsymbol{\lambda})$, and update $\ddot{\mathbf{q}} = \ddot{\mathbf{q}}^{(0)} + \delta\ddot{\mathbf{q}}$, $\boldsymbol{\lambda} = \boldsymbol{\lambda}^{(0)} + \delta\boldsymbol{\lambda}$.

If any mass is zero/non-finite or `Factor` returns `err == -1` (singular or indefinite $\mathbf{W}$ within `1e-12`), `msim-core` falls back automatically to factoring the full $(B + J) \times (B + J)$ `AugMat` with `ml::LU::Factor(AugMat, 1e-12, err)` and `Solve(Qe, ANS)`. For 2D kinematic Newton–Raphson analysis (`msim::planar::SimEnvironment`), `ml::LU::Factor(Cq, 1e-12, err)` + `Solve(negC, delta)` solves the constraint Jacobian directly at each Newton iteration. See [Lecture 6: DAE Solvers & Schur Reduction](../msim-core/06-dae-solvers-and-stabilization.md) for the complete derivation.

---

## Classical 4th-Order Runge–Kutta (`ml::RK4`)

`ml::RK4` (`include/mathlib/RK4.h`, `src/RK4.cpp`) integrates first-order ODE systems

$$
\frac{d\mathbf{Y}}{dt} = \mathbf{f}(t, \mathbf{Y}), \qquad \mathbf{Y} \in \mathbb{R}^{n \times 1}
$$

with classical fixed-step RK4 (local truncation error $O(h^5)$, global error $O(h^4)$, four evaluations of $\mathbf{f}$ per step).

### Interface & Preallocated Workspace

```cpp
namespace ml {
class RK4 {
public:
    RK4();
    explicit RK4(uint32_t n);
    void Resize(uint32_t n);

    template <typename F>
    void Step(F&& f, double t, double h, DynamicMatrix<double>& Y);

    template <typename F>
    void Integrate(F&& f, double t0, double t1, double h, DynamicMatrix<double>& Y);
};
}
```

- **Zero Per-Step Allocation:** `RK4` owns five $n \times 1$ scratch vectors (`mK1`, `mK2`, `mK3`, `mK4`, `mYTemp`). `Step()` resizes them only when `Y.getRows() * Y.getCols() != mN`.
- **Callable Contract:** `f(double t, const DynamicMatrix<double>& Yin, DynamicMatrix<double>& dYdt)` must write all $n$ components of `dYdt`.

### Exact `Step` Arithmetic

To match `msim`'s original inline ODE4 loop bit-for-bit, `Step(f, t, h, Y)` evaluates the stages in the exact order:

$$
\begin{aligned}
\mathbf{K}_1 &= \mathbf{f}(t,\; \mathbf{Y}) \\
\mathbf{K}_2 &= \mathbf{f}\!\left(t + \tfrac{1}{2}h,\; \mathbf{Y} + \tfrac{1}{2}h\,\mathbf{K}_1\right) \\
\mathbf{K}_3 &= \mathbf{f}\!\left(t + \tfrac{1}{2}h,\; \mathbf{Y} + \tfrac{1}{2}h\,\mathbf{K}_2\right) \\
\mathbf{K}_4 &= \mathbf{f}\!\left(t + h,\; \mathbf{Y} + h\,\mathbf{K}_3\right) \\
\mathbf{Y}_{k+1} &= \mathbf{Y}_k + \frac{h}{6}\big(\mathbf{K}_1 + 2\mathbf{K}_2 + 2\mathbf{K}_3 + \mathbf{K}_4\big)
\end{aligned}
$$

Specifically, `c = 0.5 * h` is reused for stages 2 and 3, `w = h / 6.0` multiplies the parenthesized left-to-right sum `mK1(i) + 2.0 * mK2(i) + 2.0 * mK3(i) + mK4(i)`, and `Y(i) += ...` updates `Y` in place.

### Drift-Free `Integrate(f, t0, t1, h, Y)`

Long integrations that accumulate `t += h` suffer from floating-point timestamp drift and spurious tiny sliver steps at the endpoint (e.g., $(0.3 - 0.0)/0.1 = 3.0000000000000004$). `RK4::Integrate` eliminates both pitfalls cleanly:

1. **Input Guard:** Rejects `!(h > 0.0) || !(t1 >= t0)` (catching negative, zero, or `NaN` arguments), printing an error and leaving `Y` unchanged.
2. **$2^{53}$ Exact-Integer Guard:** Computes `steps = (t1 - t0) / h` and rejects `!(steps < 9007199254740992.0)` ($2^{53}$). Below $2^{53}$, every `uint64_t` step index `k` converts exactly to IEEE-754 `double`, so `t0 + static_cast<double>(k) * h` has zero cumulative rounding drift.
3. **Remainder Merge (`1e-9 * h`):** Sets `count = static_cast<uint64_t>(std::ceil(steps))`. If `count > 1` and the trailing sliver satisfies

   $$
   t_1 - \big(t_0 + (\text{count} - 1) h\big) \le 10^{-9} h
   $$

   it decrements `count` so the floating-point rounding remainder merges cleanly into the final step rather than executing a near-zero extra step.
4. **Execution:** Runs `count - 1` full steps at timestamps `t0 + k * h`, followed by one final step of exact length `t1 - t` from `t = t0 + (count - 1) * h`. When `t1 == t0`, `count == 0` and `Integrate` is a no-op.

---

## Composite Numerical Quadrature (`Quadrature.h` / `Quadrature.cpp`)

`include/mathlib/Quadrature.h` provides three composite quadrature rules over $n$ uniform panels of $[a, b]$:

- **Signed Intervals:** $b < a$ evaluates the signed integral $-\int_b^a f(x)\,dx$; $a == b$ returns `0.0` immediately without invoking `f`.
- **Error Sentinels:** Invalid $n$ or $p$ print `"Error in ..."` to `std::cout` and return `quiet_NaN()` (or set `x = w = nullptr` in `getGaussLegendre`).

### Rule Comparison

| Function | Preconditions | Evaluations of $f$ | Exact Polynomial Degree | Asymptotic Error | Formula ($h = \frac{b-a}{n}$) |
|---|---|---|---|---|---|
| `trapezoid(f, a, b, n)` | $n \ge 1$ | $n + 1$ | $1$ | $O(h^2)$ | $h\!\left[\frac{f(a)+f(b)}{2} + \sum_{k=1}^{n-1} f(a + k h)\right]$ |
| `simpson(f, a, b, n)` | $n \ge 2$, $n$ even | $n + 1$ | $3$ | $O(h^4)$ | $\frac{h}{3}\!\left[f(a) + f(b) + 4\sum_{k\text{ odd}} f(a+kh) + 2\sum_{k\text{ even}} f(a+kh)\right]$ |
| `gaussLegendre(f, a, b, n, p)` | $n \ge 1$, $p \in \{1..5\}$ | $n \cdot p$ | $2p - 1$ | $O(h^{2p})$ | $\frac{h}{2}\sum_{k=0}^{n-1}\sum_{i=0}^{p-1} w_i\, f\!\left(a + (k+\tfrac{1}{2})h + \tfrac{h}{2}x_i\right)$ |

### Gauss–Legendre Reference Tables (`getGaussLegendre`)

`getGaussLegendre(uint32_t p, const double*& x, const double*& w)` returns pointers to static tables of ascending nodes $x_i$ and weights $w_i$ on $[-1, 1]$, evaluated analytically to 50 digits and rounded to the nearest IEEE-754 `double` (17 significant digits):

| $p$ | Exact Degree | Analytical Nodes $x_i$ on $[-1, 1]$ | Analytical Weights $w_i$ |
|---|---|---|---|
| $1$ | $1$ | $0$ | $2$ |
| $2$ | $3$ | $\pm\frac{1}{\sqrt{3}}$ | $1,\; 1$ |
| $3$ | $5$ | $-\sqrt{\frac{3}{5}},\; 0,\; +\sqrt{\frac{3}{5}}$ | $\frac{5}{9},\; \frac{8}{9},\; \frac{5}{9}$ |
| $4$ | $7$ | $\pm\sqrt{\frac{3}{7} \pm \frac{2}{7}\sqrt{\frac{6}{5}}}$ | $\frac{18 \mp \sqrt{30}}{36}$ |
| $5$ | $9$ | $0,\; \pm\frac{1}{3}\sqrt{5 \mp 2\sqrt{\frac{10}{7}}}$ | $\frac{128}{225},\; \frac{322 \pm 13\sqrt{70}}{900}$ |

Each panel $k \in \{0, \dots, n-1\}$ maps $[-1, 1]$ affinely onto $[a + kh, a + (k+1)h]$ using midpoint $\text{mid} = a + (k + 0.5)h$ and half-width $\text{half} = 0.5 h$, accumulating the panel sum before multiplying the total by $\text{half}$.

---

## Cross-References

- **[`msim-mathlib` Overview & Build](index.md)** — Build flags, CMake packaging, and Python `mathlib_py` bindings.
- **[Matrices & Rotations](matrices-and-rotations.md)** — Column-major storage layout and matrix containers underlying `LU`, `Cholesky`, and `RK4`.
- **[Lecture 4: Kinematic Analysis & Inverse Dynamics](../msim-core/04-kinematic-analysis.md)** — Newton–Raphson kinematics built on `ml::LU`.
- **[Lecture 6: DAE Solvers, Stabilization & Schur Reduction](../msim-core/06-dae-solvers-and-stabilization.md)** — Complete derivation of `schurSolve`, Baumgarte stabilization, and resting fixed-body elimination in `msim-core`.
