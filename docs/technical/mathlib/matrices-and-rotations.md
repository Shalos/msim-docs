# Matrices & Rotations

This page provides a code-level and mathematical walkthrough of the five header-only core math modules in `msim-mathlib` (`namespace ml`):

- `msim-mathlib/include/mathlib/coremath.h`
- `msim-mathlib/include/mathlib/StaticMatrix.h`
- `msim-mathlib/include/mathlib/DynamicMatrix.h`
- `msim-mathlib/include/mathlib/DynamicMatrixPS.h`
- `msim-mathlib/include/mathlib/Rotation.h`

---

## Umbrella Header (`coremath.h`)

`include/mathlib/coremath.h` is a pure convenience header that brings all matrix and rotation templates into scope:

```cpp
#pragma once
#include "mathlib/Rotation.h"
#include "mathlib/StaticMatrix.h"
#include "mathlib/DynamicMatrix.h"
#include "mathlib/DynamicMatrixPS.h"
```

Since `v0.1.0`, `coremath.h` deliberately does **not** define a `PI` macro. Avoiding global preprocessor macros in public headers prevents collisions with third-party graphics and windowing libraries (such as raylib or platform headers) in downstream applications.

---

## Column-Major Memory Layout

Every matrix container in `msim-mathlib` stores its $M \times N$ entries in **contiguous column-major order** (Fortran / LAPACK / NumPy `order='F'` convention). Element $(i, j)$ with $0 \le i < M$ and $0 \le j < N$ resides at linear offset:

$$
\text{index}(i, j) = i + j M
$$

For a $3 \times 3$ matrix $\mathbf{A}$:

$$
\mathbf{A} =
\begin{bmatrix}
a_{00} & a_{01} & a_{02} \\
a_{10} & a_{11} & a_{12} \\
a_{20} & a_{21} & a_{22}
\end{bmatrix}
\quad\Longleftrightarrow\quad
\texttt{mData} = \big[\,\underbrace{a_{00},\; a_{10},\; a_{20}}_{\text{column } 0},\; \underbrace{a_{01},\; a_{11},\; a_{21}}_{\text{column } 1},\; \underbrace{a_{02},\; a_{12},\; a_{22}}_{\text{column } 2}\,\big]
$$

This layout has three direct engineering payoffs across the entire stack:

1. **Contiguous Column Sweeps:** Walking down any column $j$ (`col = data + j * M; col[i]`) accesses consecutive doubles in memory, allowing SIMD auto-vectorization without gather/scatter instructions in `DynamicMatrix::Multiply`, `LU::decompose`, `Cholesky::decompose`, and `msim-core`'s `schurSolve`.
2. **Zero-Copy Matrix Columns:** Column $c$ of an $n \times m$ right-hand-side matrix `B` is simply the contiguous slice `B.data() + c * n`, exploited directly in `LU::Solve` and `Cholesky::Solve`.
3. **Zero-Copy NumPy Interop:** `mathlib_py` exposes `StaticMatrix*` and `DynamicMatrix` buffers straight to NumPy with Fortran strides (`order='F'`).

---

## Fixed-Size Matrices (`StaticMatrix.h`)

### Template Signature, Storage & Type Traits

```cpp
template <uint32_t M, uint32_t N, typename T = double>
class StaticMatrix;
```

- **Inline Storage:** `T mData[N * M]` stored directly inside the object with zero heap allocation.
- **Dimension Type:** `M` and `N` are `uint32_t` (standardized in `v0.4.0`).
- **Trivially Copyable:** Copy construction and copy assignment are explicitly defaulted (`= default`), making `StaticMatrix<M, N, T>` trivially copyable for trivial `T` (verified by `static_assert` in `tests/compile/instantiate.cpp`).
- **Zero-Initializing Default Constructor:** `StaticMatrix()` value-initializes `mData{0}`.
- **Convenience Column-Vector Constructors:** Compile-time checked via `static_assert`:
  - `StaticMatrix(T v1, T v2)` — valid only when `M == 2 && N == 1`
  - `StaticMatrix(T v1, T v2, T v3)` — valid only when `M == 3 && N == 1`
  - `StaticMatrix(T v1, T v2, T v3, T v4)` — valid only when `M == 4 && N == 1`

### Element Access & C++20 Scalar Conversion

| Member | Bounds Checking | Semantics |
|---|---|---|
| `operator()(uint32_t i, uint32_t j)` (`const` & mutable) | Debug `assert(i < M && j < N)` | Returns `mData[i + j * M]` |
| `at(uint32_t i, uint32_t j)` (`const` & mutable) | **Every build** | Throws `std::out_of_range("Index out of range")` if `i >= M \|\| j >= N` (the sole throwing API in `msim-mathlib`) |
| `operator()(uint32_t i)`, `operator[](uint32_t i)` (`const` & mutable) | Unchecked | Linear storage-order access `mData[i]` |
| `GetRows() const`, `GetCols() const` | — | Compile-time constants `M`, `N` |
| `data()`, `data() const` | — | Contiguous column-major buffer pointer |
| `operator T() const requires(M == 1 && N == 1)` | Compile-time C++20 `requires` | Implicitly extracts `mData[0]` **exclusively** for $1 \times 1$ matrices (e.g., dot products such as `double d = v.Tr() * w;`) |

### Arithmetic, Const-Qualification & Unsigned-Safe Negation

!!! note "Const-Qualification Convention"
    To preserve full source compatibility with the original `msim` codebase, member arithmetic operators (`*`, `+`, `-`, unary `-`), `Transpose()`, `Tr()`, `fabsmax()`, and `print()` are **non-`const`** member functions on `StaticMatrix`. The `const`-qualified members are `operator()`, `at()`, `operator[]`, `GetRows()`, `GetCols()`, `data()`, `skewSymmetric()`, `skewSymmetric3()`, `operator T()`, and the free scalar-left product `operator*(const T&, const StaticMatrix<M, N, T>&)`.

Key operations:

- **Matrix multiplication (`operator*`):** Enforces `static_assert(M1 == N)` and computes `StaticMatrix<M, N1, T>` via the reference $i$-$j$-$k$ inner loop (`res(i, j) += (*this)(i, k) * other(k, j)`).
- **Addition & Subtraction (`operator+`, `operator-`):** Enforces `static_assert(M1 == M && N1 == N)`.
- **Unary Negation (`operator-()`):** Uses `if constexpr (std::is_unsigned_v<T>)` to compute `T(0) - x` for unsigned integer types (silencing MSVC warning C4146) while keeping `-x` for floating-point types so IEEE-754 signed zeros (`+0.0 <-> -0.0`) flip cleanly.
- **`Transpose()` vs. `Tr()`:** `Transpose()` transposes any $M \times N$ matrix into `StaticMatrix<N, M, T>`. `Tr()` is a lightweight shorthand for $M \times 1$ column vectors, copying column `0` into `StaticMatrix<1, M, T>`.
- **`Zero()` & `static eye()`:** `Zero()` clears all `M * N` entries in linear storage order; `eye()` sets `res(i, i) = 1` for $0 \le i < \min(M, N)$.

### NaN-Preserving `fabsmax()`

`double fabsmax()` returns $\max_{i,j} |a_{ij}|$ while preserving IEEE-754 `NaN` propagation without inserting branches into the hot scan:

1. **First pass (branchless):** Iterates over all elements, tracking `max` via `if (a > max) max = a` and accumulating `sum += a` where `a = std::fabs(x)`. Because summing non-negative floating-point numbers can overflow to $+\infty$ but can **never** produce `NaN` unless at least one summand is itself `NaN`, `std::isnan(sum)` is an exact, branchless detector for whether any element is `NaN`.
2. **Second pass (only if `std::isnan(sum)`):** Scans in deterministic row-major order $(i, j)$ and returns `std::fabs(first NaN)`.

### 2D and 3D Skew-Symmetric Operators

Multibody kinematics relies constantly on cross-product matrix operators:

- **2D Perpendicular Operator — `skewSymmetric()`:** For a $2 \times 1$ vector $\mathbf{v} = [a,\; b]^T$, returns the $+90^\circ$ counterclockwise rotated $2 \times 1$ vector (equivalent to $\hat{\mathbf{z}} \times \mathbf{v}$):

$$
\tilde{\mathbf{v}}_{2\text{D}} = \begin{bmatrix} -b \\ a \end{bmatrix}
$$

- **3D Skew-Symmetric Matrix — `skewSymmetric3()`:** For a $3 \times 1$ vector $\mathbf{v} = [v_0,\; v_1,\; v_2]^T$ (reading `mData[0..2]`), constructs the $3 \times 3$ matrix $\tilde{\mathbf{v}}$ satisfying $\tilde{\mathbf{v}}\mathbf{w} = \mathbf{v} \times \mathbf{w}$ and $\tilde{\mathbf{v}}^T = -\tilde{\mathbf{v}}$:

$$
\tilde{\mathbf{v}} =
\begin{bmatrix}
0 & -v_2 & v_1 \\
v_2 & 0 & -v_0 \\
-v_1 & v_0 & 0
\end{bmatrix}
$$

---

## Heap-Backed Matrices (`DynamicMatrix.h`)

### Ownership, Allocation & Bounds

```cpp
template <typename T = double>
class DynamicMatrix;
```

- **Backing Storage:** `std::unique_ptr<T[]> mData`, `uint32_t mRows = 0`, `uint32_t mCols = 0` (`protected` so `DynamicMatrixPS` can derive from it).
- **Move-Only Semantics:** Copy construction and copy assignment are intentionally absent so accidental heap copies cannot slip into tight inner loops. Moving transfers ownership and resets the source object to $0 \times 0$.
- **Overflow-Safe Zero-Initialized Construction:** `DynamicMatrix(uint32_t rows, uint32_t cols)` validates `static_cast<uint64_t>(rows) * cols <= UINT32_MAX` (both via `assert` and a runtime check that prints an error and leaves the matrix $0 \times 0$ on overflow), then allocates `std::make_unique<T[]>(rows * cols)`, which value-initializes every element to zero.
- **Accessors:** `operator()(i, j)` (`mData[i + j * mRows]`), `operator()(i)` (asserts `i < mRows * mCols`), `operator[](i)` (unchecked), `size()`, `getRows()`, `getCols()`, `data()`.

### Allocating Operators vs. Allocation-Free ("Into") API

`DynamicMatrix<T>` retains standard allocating operators (`*`, `+`, `-`, `+=`, unary `-`, plus `DynamicMatrix * StaticMatrix<M, N, T>` and free left scalar `*`) for setup code, and since `v0.5.0` provides an **allocation-free "into" API** producing **bit-for-bit identical** IEEE-754 results with zero heap allocations:

| Method | Preconditions | Aliasing Allowed? | Loop Order / Implementation |
|---|---|---|---|
| `Multiply(const DynamicMatrix<T>& other, DynamicMatrix<T>& res)` | `mCols == other.mRows`, `res` is `mRows x other.mCols` | **No** (`&res != this && &res != &other`) | Column-major `j-k-i` SAXPY accumulation |
| `Add(const DynamicMatrix<T>& other, DynamicMatrix<T>& res)` | All three have identical `(mRows, mCols)` | **Yes** | Contiguous linear pass `0 .. mRows*mCols - 1` |
| `Subtract(const DynamicMatrix<T>& other, DynamicMatrix<T>& res)` | All three have identical `(mRows, mCols)` | **Yes** | Contiguous linear pass `0 .. mRows*mCols - 1` |
| `Scale(T scalar, DynamicMatrix<T>& res)` | Same shape (`res[k] = scalar * mData[k]`) | **Yes** | Contiguous linear pass |
| `Negate(DynamicMatrix<T>& res)` | Same shape (unsigned-safe via `if constexpr`) | **Yes** | Contiguous linear pass |

On any dimension mismatch or disallowed aliasing, these methods print `"Error in DynamicMatrix <name>: ..."` to `std::cout` and leave `res` untouched.

#### Why the `j-k-i` Loop in `Multiply` Is Both Fast and Bit-Exact

Naively writing matrix multiplication in `i-j-k` order strides by `mRows` across `this` on every inner iteration. Instead, `DynamicMatrix::Multiply` uses column-major `j-k-i` order:

```cpp
for (uint32_t j = 0; j < other.mCols; j++)
{
    T* r = res.mData.get() + j * mRows;
    for (uint32_t i = 0; i < mRows; i++)
        r[i] = T(0);
    for (uint32_t k = 0; k < mCols; k++)
    {
        const T* a = mData.get() + k * mRows;
        T b = other(k, j);
        for (uint32_t i = 0; i < mRows; i++)
            r[i] += a[i] * b;
    }
}
```

For each fixed output entry $(i, j)$, the sequence of additions runs for $k = 0, 1, \dots, \text{mCols} - 1$ starting from `0` — the **exact same order of floating-point operations** as the reference `i-j-k` operator — while the innermost `i` loop streams contiguously through both column `a` and output column `r`, enabling compiler SIMD vectorization.

Similarly, `DynamicMatrix::Zero()` clears `mData[0 .. mRows * mCols - 1]` linearly (replacing row-by-row clearing in `v0.5.0` for a measured ~7.7× speedup at $n = 11 \dots 23$), and `fabsmax()` uses the identical two-pass NaN-preserving algorithm as `StaticMatrix`.

---

## Row-Permuted & Scaled Matrices (`DynamicMatrixPS.h`)

```cpp
template <typename T>
class DynamicMatrixPS : public DynamicMatrix<T>;
```

`DynamicMatrixPS<T>` augments `DynamicMatrix<T>` with two $n \times 1$ side vectors:

- `DynamicMatrix<uint32_t> mP` — logical row permutation (`mP(i)` maps logical row $i$ to physical storage row `mP(i)`).
- `DynamicMatrix<T> mS` — per-row scaling factors initialized to `1.0f`.

Key operations:

- `operator()(i, j)` indexes `mData[mP(i) + j * mRows]` transparently through `mP`.
- `SwapRow(i, j)` swaps only the integer indices `mP(i)` and `mP(j)` without touching `mData`.
- `useMat(const DynamicMatrix<T>& A)` copies `A` into `*this` and resets `mP(i) = i`, `mS(i) = 1.0f`, reusing existing storage without reallocating whenever dimensions match (`A` must not alias `*this`).
- `SetScale(i, scale)`, `GetScale(i)`, and `GetPivot(i)`.

`DynamicMatrixPS` was originally created to back `ml::LU`. In `v0.5.0`, `ml::LU` switched to physically swapping rows inside a plain `DynamicMatrix<double>` so elimination walks contiguous columns without per-element `mP` indirection. `DynamicMatrixPS` remains in `msim-mathlib` (and in `mathlib_py`) for public API compatibility.

---

## 2D & 3D Rotation Conversions (`Rotation.h`)

`include/mathlib/Rotation.h` provides eight templated rotation conversion functions in `namespace ml`. All trigonometric and root functions are `std::`-qualified.

### Summary Table

| Signature | Mapping | Notes |
|---|---|---|
| `toRotationMatrix(const T& angle)` | $\theta \mapsto \mathbf{A}(\theta) \in \mathrm{SO}(2)$ | Always returns `StaticMatrix<2, 2>` (`double`) |
| `toRotationMatrixDeriv(const T& angle)` | $\theta \mapsto \frac{d\mathbf{A}}{d\theta} \in \mathbb{R}^{2\times 2}$ | Analytic tangent derivative for 2D constraint Jacobians |
| `toEulerAngles(const StaticMatrix<2, 2, T>& R)` | $\mathbf{R} \mapsto \theta \in [-\pi, \pi]$ | Uses `std::atan2(R(1, 0), R(0, 0))` |
| `toRotationMatrix(const StaticMatrix<3, 1, T>& angle)` | $[\alpha_x, \alpha_y, \alpha_z]^T \mapsto \mathbf{R} \in \mathrm{SO}(3)$ | **Intrinsic ZYX / Extrinsic XYZ:** $\mathbf{R}_z(\alpha_z)\mathbf{R}_y(\alpha_y)\mathbf{R}_x(\alpha_x)$ |
| `toRotationMatrix(const StaticMatrix<4, 1, T>& p)` | $[e_0, e_1, e_2, e_3]^T \mapsto \mathbf{A}(\mathbf{p}) \in \mathrm{SO}(3)$ | Scalar-first Euler-parameter Rodrigues formula |
| `toEulerParameters(const StaticMatrix<3, 3, T>& R)` | $\mathbf{R} \mapsto [e_0, e_1, e_2, e_3]^T$ ($e_0 \ge 0$) | Shepperd's 4-branch singularity-free extraction |
| `toEulerParameters(const StaticMatrix<3, 1, T>& angle)` | $[\alpha_x, \alpha_y, \alpha_z]^T \mapsto [e_0, e_1, e_2, e_3]^T$ | Composes `toEulerParameters(toRotationMatrix(angle))` |
| `ToEulerAngles(const StaticMatrix<3, 3, T>& R)` | $\mathbf{R} \mapsto [\alpha_x, \alpha_y, \alpha_z]^T$ | Note capital `T`; gimbal-lock-safe inverse of ZYX `toRotationMatrix` |

---

### 2D Planar Rotations

For a counterclockwise planar angle $\theta$:

$$
\mathbf{A}(\theta) =
\begin{bmatrix}
\cos\theta & -\sin\theta \\
\sin\theta & \cos\theta
\end{bmatrix},
\qquad
\mathbf{A}_\theta(\theta) = \frac{d\mathbf{A}}{d\theta} =
\begin{bmatrix}
-\sin\theta & -\cos\theta \\
\cos\theta & -\sin\theta
\end{bmatrix}
$$

Stored in column-major order, `toRotationMatrix(angle)` writes `[cos, sin, -sin, cos]` directly into `res[0..3]`. The inverse `toEulerAngles(R)` recovers $\theta = \operatorname{atan2}(R_{1,0}, R_{0,0}) \in [-\pi, \pi]$.

---

### 3D Euler Angles: Intrinsic ZYX (`Rz * Ry * Rx`)

Given an angle vector `angle` $= [\alpha_0, \alpha_1, \alpha_2]^T = [\alpha_x, \alpha_y, \alpha_z]^T$ (roll about $x$, pitch about $y$, yaw about $z$), `toRotationMatrix(const StaticMatrix<3, 1, T>&)` evaluates:

$$
\mathbf{R} = \mathbf{R}_z(\alpha_2)\,\mathbf{R}_y(\alpha_1)\,\mathbf{R}_x(\alpha_0) =
\begin{bmatrix}
c_2 c_1 & c_2 s_1 s_0 - s_2 c_0 & c_2 s_1 c_0 + s_2 s_0 \\
s_2 c_1 & s_2 s_1 s_0 + c_2 c_0 & s_2 s_1 c_0 - c_2 s_0 \\
-s_1 & c_1 s_0 & c_1 c_0
\end{bmatrix}
$$

where $c_k = \cos(\alpha_k)$ and $s_k = \sin(\alpha_k)$.

!!! warning "Convention Difference vs. 2011 Thesis Appendix"
    In John Dye's 2011 M.S. thesis MATLAB appendix (`Amat_angles.m`), Euler angles were composed in the reverse order $\mathbf{R}_x \mathbf{R}_y \mathbf{R}_z$. Both `msim-mathlib` and `msim-core` use **intrinsic ZYX** ($\mathbf{R}_z \mathbf{R}_y \mathbf{R}_x$) consistently across `toRotationMatrix`, `toEulerParameters`, and `ToEulerAngles`.

#### Gimbal-Lock-Safe Extraction (`ToEulerAngles`)

Notice the capitalization: 3D extraction is named **`ToEulerAngles`** (capital `T`), while 2D extraction is **`toEulerAngles`** (lowercase `t`).

From column 0 of $\mathbf{R}$, `ToEulerAngles` computes:

$$
\alpha_2 = \operatorname{atan2}(R_{1,0},\; R_{0,0}), \qquad
\alpha_1 = \operatorname{atan2}\!\left(-R_{2,0},\; \sqrt{R_{0,0}^2 + R_{1,0}^2}\right) \in \left[-\frac{\pi}{2}, \frac{\pi}{2}\right]
$$

Instead of naively reading $\alpha_0 = \operatorname{atan2}(R_{2,1}, R_{2,2})$ (which becomes $\operatorname{atan2}(0, 0)$ at gimbal lock $\cos\alpha_1 = 0$), `ToEulerAngles` left-multiplies $\mathbf{R}$ by $\mathbf{R}_z(-\alpha_2)$ so that $\mathbf{R}_z(-\alpha_2)\mathbf{R} = \mathbf{R}_y(\alpha_1)\mathbf{R}_x(\alpha_0)$. Reading entries $(1, 1)$ and $(1, 2)$ of that product gives $\cos\alpha_0 = c_2 R_{1,1} - s_2 R_{0,1}$ and $\sin\alpha_0 = s_2 R_{0,2} - c_2 R_{1,2}$ (independent of $\cos\alpha_1$!):

$$
\alpha_0 = \operatorname{atan2}\!\big(s_2 R_{0,2} - c_2 R_{1,2},\;\; c_2 R_{1,1} - s_2 R_{0,1}\big)
$$

where $c_2 = \cos\alpha_2$ and $s_2 = \sin\alpha_2$. Even at exact gimbal lock ($\alpha_1 = \pm\pi/2$), where only $\alpha_0 \mp \alpha_2$ is uniquely defined, this choice of $\alpha_0$ matches the computed $\alpha_2$ and reproduces $\mathbf{R}$ accurately to machine precision.

---

### 3D Euler Parameters (Unit Quaternions)

`msim-mathlib` and `msim-core` parameterize 3D rigid-body orientations with **scalar-first Euler parameters** (unit quaternions):

$$
\mathbf{p} = \begin{bmatrix} e_0 \\ \mathbf{e} \end{bmatrix} = \begin{bmatrix} e_0 \\ e_1 \\ e_2 \\ e_3 \end{bmatrix}, \qquad e_0^2 + e_1^2 + e_2^2 + e_3^2 = 1
$$

#### Euler Parameters to Rotation Matrix (Rodrigues Formula)

`toRotationMatrix(const StaticMatrix<4, 1, T>& EulerParams)` computes the orthogonal direction-cosine matrix (matching Nikravesh 1988 and Thesis Eq. 3.10):

$$
\mathbf{A}(\mathbf{p}) = (2 e_0^2 - 1)\mathbf{I}_3 + 2\mathbf{e}\mathbf{e}^T + 2 e_0 \tilde{\mathbf{e}}
$$

In `Rotation.h`, this is written directly in matrix algebra using `StaticMatrix<3, 3, T>::eye()`, `EPIndep.Tr()`, and `EPIndep.skewSymmetric3()`. (The literals `2.0f` and `1.0f` in the first term are exact binary powers of two and promote without loss when `T = double`.)

#### Rotation Matrix to Euler Parameters (Shepperd's 4-Branch Method)

A naive inversion using $e_0 = \frac{1}{2}\sqrt{1 + \operatorname{tr}(\mathbf{R})}$ and dividing off-diagonal differences by $4 e_0$ fails catastrophically near $180^\circ$ half-turns, where $\operatorname{tr}(\mathbf{R}) \to -1$ and $e_0 \to 0$.

Since `v0.2.0`, `toEulerParameters(const StaticMatrix<3, 3, T>& R)` implements **Shepperd's four-branch algorithm**. From $\mathbf{A}(\mathbf{p})$, the four squared components satisfy:

$$
\begin{aligned}
4 e_0^2 &= 1 + \operatorname{tr}(\mathbf{R}) \\
4 e_1^2 &= 1 + 2 R_{0,0} - \operatorname{tr}(\mathbf{R}) \\
4 e_2^2 &= 1 + 2 R_{1,1} - \operatorname{tr}(\mathbf{R}) \\
4 e_3^2 &= 1 + 2 R_{2,2} - \operatorname{tr}(\mathbf{R})
\end{aligned}
$$

Because $e_0^2 + e_1^2 + e_2^2 + e_3^2 = 1$, at least one component has $e_k^2 \ge \frac{1}{4}$, meaning $\max_k |4 e_k| \ge 2$ for every valid rotation matrix $\mathbf{R} \in \mathrm{SO}(3)$. Comparing $\{\operatorname{tr}(\mathbf{R}),\; R_{0,0},\; R_{1,1},\; R_{2,2}\}$ identifies the largest component cleanly without evaluating all four square roots:

| Branch Condition | Root Component | Remaining Components |
|---|---|---|
| $\operatorname{tr}(\mathbf{R}) \ge R_{0,0}, R_{1,1}, R_{2,2}$ | $q_0 = \frac{1}{2}\sqrt{1 + \operatorname{tr}(\mathbf{R})}$ | $q_1 = \frac{R_{2,1}-R_{1,2}}{4q_0},\;\; q_2 = \frac{R_{0,2}-R_{2,0}}{4q_0},\;\; q_3 = \frac{R_{1,0}-R_{0,1}}{4q_0}$ |
| $R_{0,0} \ge R_{1,1}, R_{2,2}$ | $q_1 = \frac{1}{2}\sqrt{1 + 2 R_{0,0} - \operatorname{tr}(\mathbf{R})}$ | $q_0 = \frac{R_{2,1}-R_{1,2}}{4q_1},\;\; q_2 = \frac{R_{0,1}+R_{1,0}}{4q_1},\;\; q_3 = \frac{R_{0,2}+R_{2,0}}{4q_1}$ |
| $R_{1,1} \ge R_{2,2}$ | $q_2 = \frac{1}{2}\sqrt{1 + 2 R_{1,1} - \operatorname{tr}(\mathbf{R})}$ | $q_0 = \frac{R_{0,2}-R_{2,0}}{4q_2},\;\; q_1 = \frac{R_{0,1}+R_{1,0}}{4q_2},\;\; q_3 = \frac{R_{1,2}+R_{2,1}}{4q_2}$ |
| Otherwise ($R_{2,2}$ largest) | $q_3 = \frac{1}{2}\sqrt{1 + 2 R_{2,2} - \operatorname{tr}(\mathbf{R})}$ | $q_0 = \frac{R_{1,0}-R_{0,1}}{4q_3},\;\; q_1 = \frac{R_{0,2}+R_{2,0}}{4q_3},\;\; q_2 = \frac{R_{1,2}+R_{2,1}}{4q_3}$ |

Finally, because $\mathbf{p}$ and $-\mathbf{p}$ encode the identical physical rotation in $\mathrm{SO}(3)$, `toEulerParameters` canonicalizes the sign hemisphere to $e_0 \ge 0$: if $q_0 < 0$, it returns `{-q0, -q1, -q2, -q3}`.

---

## Cross-References

- **[`msim-mathlib` Overview & Build](index.md)** — CMake setup, Python bindings, and `msim-core` usage map.
- **[Linear Solvers, RK4 & Quadrature](solvers-and-integrators.md)** — Next page: `ml::LU`, `ml::Cholesky`, `ml::RK4`, and quadrature.
- **[Lecture 1: Rigid-Body Kinematics & Euler Parameters](../msim-core/01-rigid-body-kinematics.md)** — Derivation of the $\mathbf{E}$, $\mathbf{G}$, and $\mathbf{L}$ Euler-parameter kinematic identity matrices in `msim-core`.
- **[Lecture 2: Planar Constraints](../msim-core/02-planar-constraints.md)** & **[Lecture 3: Spatial Constraints](../msim-core/03-spatial-constraints.md)** — How `toRotationMatrix`, `skewSymmetric`, and `skewSymmetric3` enter every joint Jacobian.
