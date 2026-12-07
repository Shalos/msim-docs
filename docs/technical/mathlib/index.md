# `msim-mathlib` Overview, Build & Python Bindings

**`msim-mathlib`** (CMake project `mathlib`, version **`0.6.1`**, C++ namespace **`ml`**) is the foundational numerical linear algebra, rotation, ODE integration, and quadrature library at the bottom of the msim stack.

Originally extracted from the monolithic `msim` simulator without altering a single floating-point operation, `msim-mathlib` provides every matrix primitive, rotation conversion, direct linear solver, and Runge–Kutta step used by `msim-core`, while remaining completely self-contained with **zero external C++ library dependencies**.

---

## Design Philosophy & Determinism Contract

Every design decision in `msim-mathlib` serves real-time and reproducible multibody dynamics:

1. **Bit-for-Bit IEEE-754 Determinism:** Every optimization introduced across releases `0.1.0` through `0.6.1` — including physical row pivoting, column-major elimination, bit-exact zero-skipping, two-column paired Cholesky elimination, and allocation-free matrix arithmetic — is mathematically proven and regression-tested to preserve **bit-for-bit identical IEEE-754 output** with its reference arithmetic order.
2. **Column-Major Storage Everywhere:** Both `StaticMatrix<M, N, T>` and `DynamicMatrix<T>` store entries contiguously down columns (`data[i + j * rows]`), matching Fortran, LAPACK, and NumPy `order='F'`. Column-oriented elimination loops and `j-k-i` matrix multiplication scan contiguous memory so optimizing compilers auto-vectorize cleanly.
3. **No `-ffast-math` and No `-march=*`:** The build system deliberately adds neither `-ffast-math` nor CPU-specific `-march=*` flags. Performance comes from cache-friendly contiguous scans and workspace reuse rather than non-associative floating-point reordering.
4. **Zero-Allocation Hot Paths:** `ml::LU`, `ml::Cholesky`, and `ml::RK4` own their internal scratch matrices and reuse them automatically whenever the system dimension $n$ stays unchanged. `DynamicMatrix<T>` provides allocation-free `Multiply`, `Add`, `Subtract`, `Scale`, and `Negate` methods alongside its convenience operators.
5. **Exception-Free C++ Contract:** Library routines throw **no C++ exceptions** (with the sole explicit exception of `StaticMatrix::at(i, j)`, which throws `std::out_of_range("Index out of range")` in every build):
   - Compile-time dimension checks use `static_assert` (paired with `if constexpr` where needed for MSVC compatibility).
   - Runtime preconditions on indices and dynamic shapes use `assert` (stripped under `-DNDEBUG`).
   - Runtime numerical or argument failures (singular pivots, non-SPD matrices, non-positive RK4 step sizes, invalid quadrature orders) print `"Error in ..."` to `std::cout`, leave output matrices unmodified, and report failure via explicit API sentinels (`err = -1`, `std::numeric_limits<double>::quiet_NaN()`, or `nullptr`).
6. **Strict Portability & Warning Hygiene:** Public headers require C++20 and fixed-width integer dimensions (`uint32_t` from `<cstdint>`). Private warning flags are enforced internally across GCC, Clang, AppleClang, MSVC, and `clang-cl`, and are never exported to downstream targets.

---

## Library Layout

`msim-mathlib` compiles into a single static library (`mathlib`, alias `mathlib::mathlib`) exposing **9 public headers** (`FILE_SET HEADERS`, `BASE_DIRS include`) and **4 compiled translation units**:

| Public Header | Compiled Source | Contents | Detailed Page |
|---|---|---|---|
| `msim-mathlib/include/mathlib/coremath.h` | *(header-only)* | Umbrella include for `Rotation.h`, `StaticMatrix.h`, `DynamicMatrix.h`, `DynamicMatrixPS.h` (deliberately omits `PI`) | [Matrices & Rotations](matrices-and-rotations.md) |
| `msim-mathlib/include/mathlib/StaticMatrix.h` | *(header-only)* | Trivially-copyable fixed-size `ml::StaticMatrix<M, N, T>`, 2D/3D skew operators, NaN-aware `fabsmax()`, C++20 $1\times 1$ scalar conversion | [Matrices & Rotations](matrices-and-rotations.md) |
| `msim-mathlib/include/mathlib/DynamicMatrix.h` | *(header-only)* | Move-only heap-backed `ml::DynamicMatrix<T>`, allocating operators, and allocation-free `Multiply`/`Add`/`Subtract`/`Scale`/`Negate` | [Matrices & Rotations](matrices-and-rotations.md) |
| `msim-mathlib/include/mathlib/DynamicMatrixPS.h` | *(header-only)* | Row-permuted/scaled `ml::DynamicMatrixPS<T>` subclass retained for legacy API and Python compatibility | [Matrices & Rotations](matrices-and-rotations.md) |
| `msim-mathlib/include/mathlib/Rotation.h` | *(header-only)* | 2D rotation matrix & derivative, intrinsic ZYX 3D Euler angles, Euler-parameter Rodrigues formula, Shepperd's 4-branch quaternion extraction, gimbal-lock-safe `ToEulerAngles` | [Matrices & Rotations](matrices-and-rotations.md) |
| `msim-mathlib/include/mathlib/LU.h` | `msim-mathlib/src/LU.cpp` | `ml::LU` — scaled partial pivoting $\mathbf{P}\mathbf{A} = \mathbf{L}\mathbf{U}$, physical row swaps, bit-exact zero-skipping, `Solve`, `Inverse`, `Determinant`, `GetL`/`GetU` | [Solvers & Integrators](solvers-and-integrators.md) |
| `msim-mathlib/include/mathlib/Cholesky.h` | `msim-mathlib/src/Cholesky.cpp` | `ml::Cholesky` — lower-triangle SPD $\mathbf{L}\mathbf{L}^T$, paired 2-column elimination with rollback, bit-exact zero-skipping, precomputed diagonal reciprocals | [Solvers & Integrators](solvers-and-integrators.md) |
| `msim-mathlib/include/mathlib/RK4.h` | `msim-mathlib/src/RK4.cpp` | `ml::RK4` — allocation-free classical 4th-order Runge–Kutta `Step` and drift-free `Integrate` | [Solvers & Integrators](solvers-and-integrators.md) |
| `msim-mathlib/include/mathlib/Quadrature.h` | `msim-mathlib/src/Quadrature.cpp` | Composite `trapezoid`, `simpson`, `gaussLegendre` ($p = 1 \dots 5$), and `getGaussLegendre` node/weight tables | [Solvers & Integrators](solvers-and-integrators.md) |

---

## CMake Build System & Packaging

Source: `msim-mathlib/CMakeLists.txt`, `msim-mathlib/cmake/mathlibConfig.cmake.in`.

### Requirements & Compiler Flags

- **CMake:** $\ge 3.28$
- **C++ Standard:** `CMAKE_CXX_STANDARD 20`, `CMAKE_CXX_STANDARD_REQUIRED ON`, `target_compile_features(mathlib PUBLIC cxx_std_20)`
- **Default Build Type:** When `PROJECT_IS_TOP_LEVEL` and neither `CMAKE_BUILD_TYPE` nor `CMAKE_CONFIGURATION_TYPES` is set, CMake forces `Release` (`-O3 -DNDEBUG`).
- **Private Warning Flags** (applied only to `mathlib`'s own targets, never exported):
  - MSVC / `clang-cl`: `/W4 /permissive-` (plus `/WX` when `MATHLIB_WARNINGS_AS_ERRORS=ON`)
  - GCC / Clang / AppleClang: `-Wall -Wextra -Wpedantic -Wshadow -Wconversion` (plus `-Werror` when `MATHLIB_WARNINGS_AS_ERRORS=ON`)

### CMake Options

| Option | Default | Effect |
|---|---|---|
| `MATHLIB_BUILD_TESTS` | `${PROJECT_IS_TOP_LEVEL}` | Builds `tests/compile` (`mathlib_compile_check` OBJECT library), compiling each of the 9 public headers standalone and instantiating all templates (`instantiate.cpp`) under `MATHLIB_WARNING_OPTIONS`. |
| `MATHLIB_INSTALL` | `${PROJECT_IS_TOP_LEVEL}` | Installs headers, static library, and CMake config files (`mathlibTargets.cmake`, `mathlibConfig.cmake`, `mathlibConfigVersion.cmake` with `COMPATIBILITY SameMinorVersion`). |
| `MATHLIB_WARNINGS_AS_ERRORS` | `OFF` | Appends `-Werror` (GCC/Clang) or `/WX` (MSVC/`clang-cl`) to `mathlib` targets. |
| `MATHLIB_BUILD_PYTHON` | `OFF` | Enables `POSITION_INDEPENDENT_CODE ON` on `mathlib` and builds the pybind11 extension module `mathlib_py` in `python/`. |
| `MATHLIB_BUILD_BENCHMARKS` | `OFF` | Builds the Google Benchmark executable `mathlib_bench` in `benchmarks/` (and optionally `mathlib_bench_original` when `MATHLIB_BENCH_ORIGINAL_DIR` is provided). |

### Consuming `msim-mathlib` in CMake

Downstream projects (including `msim-core`) consume `mathlib::mathlib` via either `find_package(mathlib 0.6 CONFIG REQUIRED)` or `FetchContent`:

```cmake
include(FetchContent)
FetchContent_Declare(
    mathlib
    GIT_REPOSITORY https://github.com/Shalos/msim-mathlib.git
    GIT_TAG        v0.6.1
)
FetchContent_MakeAvailable(mathlib)

target_link_libraries(my_target PRIVATE mathlib::mathlib)
```

Because `mathlib` links zero external libraries, `mathlib::mathlib` pulls in no transitive third-party dependencies.

---

## Python Bindings (`mathlib_py`)

Sources: `msim-mathlib/python/bindings.cpp`, `msim-mathlib/python/CMakeLists.txt`, `msim-mathlib/python/pyproject.toml`.

The optional Python package **`mathlib-py`** (importable as **`mathlib_py`**, exposing `mathlib_py.__version__ == "0.6.1"`) wraps the C++20 library using `pybind11 >= 3.0`, `scikit-build-core >= 0.10`, Python `>= 3.10`, and `numpy >= 2.0`.

```bash
pip install ./msim-mathlib/python
```

### Bound Symbols

| Category | Exposed Python Symbols |
|---|---|
| **Static Matrices (`double`)** | 11 concrete classes: `StaticMatrix1x1`, `1x2`, `1x3`, `1x4`, `2x1`, `2x2`, `3x1`, `3x3`, `3x4`, `4x1`, `4x3` |
| **Dynamic Matrices** | `DynamicMatrix` (`double`), `DynamicMatrixUInt32` (`uint32_t`), `DynamicMatrixPS` (`double`) |
| **Solvers & Integrator** | `LU`, `Cholesky`, `RK4` |
| **Rotations** | `toRotationMatrix` (3 overloads: 2D angle, 3D Euler angles, 4D Euler parameters), `toRotationMatrixDeriv`, `toEulerAngles`, `toEulerParameters` (2 overloads), `ToEulerAngles` |
| **Quadrature** | `trapezoid`, `simpson`, `gaussLegendre`, `getGaussLegendre` |
| **Exceptions & Metadata** | `SingularMatrixError` (subclass of `ValueError`), `__version__` |

### Zero-Copy NumPy Interop & Safety Guarantees

- **Column-Major Buffer Protocol (`order='F'`):** `StaticMatrix*`, `DynamicMatrix`, and `DynamicMatrixUInt32` implement the Python buffer protocol exposing writable Fortran-order (`order='F'`) views directly over the C++ backing array with zero copies; constructing a matrix from a NumPy array copies its values into the C++ buffer. `DynamicMatrixPS` deliberately omits the buffer protocol because its rows live in permuted storage order and `useMat` may reallocate.
- **Exception Translation:** Unlike the C++ API (which relies on `assert` and `err = -1` / `NaN` sentinels), `mathlib_py` checks all bounds, shapes, `uint32_t` size overflows, and numerical error sentinels up front and translates them into standard Python exceptions (`SingularMatrixError`, `ValueError`, `IndexError`, `TypeError`, `RuntimeError`, `BufferError`).
- **Dual Overloads on Solvers:** `LU.Solve`, `LU.Inverse`, `LU.GetL`, `LU.GetU`, `Cholesky.Solve`, and `Cholesky.GetL` support both C++-style in-place output arguments and Pythonic returning overloads.
- **Safe `RK4` Stage Views (`workspaceLease` & `BusyGuard`):** When `RK4.Step` or `RK4.Integrate` invokes a Python right-hand side `f(t, Y, dYdt)`, `RK4Binding` passes zero-copy 1D NumPy views (`Y` read-only, `dYdt` writable) attached to a reference-counted `py::capsule` (`workspaceLease`). If user code retains a reference to a stage view and later triggers a workspace reallocation (via `Resize` or passing a different-sized `Y`), the binding raises `BufferError` instead of dangling a pointer. Re-entrant calls back into the same `RK4` instance from inside `f` are caught by `BusyGuard` and raise `RuntimeError`.

---

## How `msim-core` Consumes `msim-mathlib`

`msim-core` (`v0.7.1`) fetches `msim-mathlib` at `GIT_TAG v0.6.1` and links it `PUBLIC` (`target_link_libraries(msim-core PUBLIC mathlib::mathlib)`) because its own public headers expose `mathlib/coremath.h`, `mathlib/LU.h`, `mathlib/Cholesky.h`, and `mathlib/RK4.h`. When `MSIM_CORE_INSTALL=ON`, it also sets `MATHLIB_INSTALL=ON` so both packages install together.

| `msim-mathlib` Component | Usage inside `msim-core` |
|---|---|
| `ml::StaticMatrix<M, N>` | Per-body kinematics & dynamics (`<2, 1>`, `<2, 2>` in 2D; `<3, 1>`, `<4, 1>`, `<3, 3>`, `<3, 4>`, `<4, 3>` in 3D) and per-joint Jacobian sub-blocks |
| `ml::DynamicMatrix<double>` | System state vectors (`q`, `qd`, `qdd`, ODE vector `Y`), constraints (`C`, `Cq`, `Qd`, `Qe`), augmented KKT matrix `AugMat`, Schur complement `W`, and multipliers `Lambda` |
| `ml::DynamicMatrix<uint32_t>` | Sparse Jacobian column-run index tables (`Start`, `Ranges`) and free-body/free-row elimination maps (`FreeCols`, `FreeRows`, `FreeStart`, `FreeRanges`) |
| `ml::LU` | Schur complement solver for small constrained systems ($J < 12$, `tol = 1e-12`), full augmented KKT fallback (`solveAugmented`), 2D kinematic Newton–Raphson (`Factor`/`Solve` at `1e-12`), and legacy 3D `ludecomp` |
| `ml::Cholesky` | Primary SPD Schur complement solver for $\mathbf{W} = \mathbf{C_q}\mathbf{M}^{-1}\mathbf{C_q}^T$ when $J \ge 12$ (`tol = 1e-12`), reused across two solves per RK4 stage (initial + iterative refinement) |
| `ml::RK4` | Fixed-step dynamic integrator member `mRK4` inside both `msim::planar::SimEnvironment` and `msim::spatial::SimEnvironment` (`mRK4.Step(F, time, h, mISData.Y)`) |
| `ml::toRotationMatrix` | Called directly by `planar::prismatic` and `spatial::prismatic`; body orientations inline the identical rotation formulas (with bit-equality trig caching in 2D) |
| `ml::DynamicMatrixPS`, `Quadrature.h` | Not called by `msim-core`'s stepping loops; provided as general-purpose `mathlib` utilities and legacy compatibility |

---

## Verification, Benchmarks & Known Notes

- **Automated Verification:** Continuous builds across GCC, Clang, MSVC, and `clang-cl` run standalone header compilation checks (`tests/compile`), ~2,300 `pytest` and property-based `Hypothesis` tests covering mathematical invariants and edge cases (`NaN`, `-0.0`, singular matrices, half-turn rotations, gimbal lock), Address/Undefined/Leak Sanitizers, and `clang-format` checks.
- **Benchmarks (`benchmarks/`):** Google Benchmark harnesses (`matrix.cpp`, `lu.cpp`, `integration.cpp`) paired with statistical comparison (`compare.py`: alternating rounds, bootstrap confidence intervals, Mann–Whitney U test) benchmark representative multibody Schur-complement sizes ($J = 2, 5, 8, 11, 13, 17, 23, 43, 66, 103$, dense and banded chains).
- **Logged Performance Note (B41):** One non-numerical performance note remains logged in `docs/bugs.md`: `quadSimpson<gaussian>/1024` measured $1.13\times$ slower in `0.5.0` vs `0.4.0` despite unchanged quadrature code (attributed to binary code alignment; unused in `msim-core` stepping).

---

## Next Pages

- **[Matrices & Rotations](matrices-and-rotations.md)** — Deep code-level walkthrough of `coremath.h`, `StaticMatrix`, `DynamicMatrix`, `DynamicMatrixPS`, and `Rotation.h`.
- **[Linear Solvers, RK4 & Quadrature](solvers-and-integrators.md)** — Algorithmic and IEEE-754 analysis of `ml::LU`, `ml::Cholesky`, `ml::RK4`, and composite quadrature rules.
- **[Ecosystem Architecture](../index.md)** — Return to the cross-repository map.
- **[`msim-core` Theory & Engine Course](../msim-core/index.md)** — See how `msim-core` builds multibody DAE solvers atop `msim-mathlib`.
