# `msim-gui` Architecture: Targets, Layering & Isolation Boundaries

`msim-gui` (`v0.1.0`, C++20, CMake $\ge 3.28$) is the interactive authoring environment, simulation orchestrator, Vulkan PBR visualizer, agent automation host, and standalone runtime packager built atop **`msim-core` (`v0.7.1`)** and **`msim-mathlib` (`v0.6.1`)**.

The codebase is engineered around two foundational principles:

1. **Strict Acyclic Layering & Hard Library Isolation:** Heavy third-party engines (`msim-core`, Jolt Physics, Lua 5.4, Vulkan/NVRHI) are sealed behind narrow internal boundaries so that simulation, collision, signal processing, and scripting remain 100% headless-testable without a GPU or window system, while the exported standalone runtime ships with zero editor, protocol, or plotting code.
2. **Deterministic, Bounded, Zero-Allocation Execution:** Simulation stepping allocates zero heap memory, every reader validates sizes against compile-time bounds before allocation, and editor runs and standalone exported executables produce bit-for-bit identical numerical recordings (verified by SHA-256 checksums over `.msimres`).

---

## 1. CMake Target Graph

`msim-gui` builds **five static libraries**, **one shared library (`msim_sdk`)**, **three executables**, and a **build-time notices generator**, plus dedicated unit, end-to-end, render, window, fuzz, and static boundary-check test suites. Top-level `CMakeLists.txt` enables `CMAKE_POSITION_INDEPENDENT_CODE ON` (`-fPIC`) globally so static engine and third-party archives link cleanly into the shared `msim_sdk` library.

```mermaid
graph TD
    subgraph Executables
        ED_EXE["msim-editor<br/>(editor/app/main.cpp)"]
        CTL_EXE["msimctl<br/>(msimctl/main.cpp)"]
        RT_EXE["msim-runtime<br/>(runtime/app/main.cpp)"]
    end

    subgraph SharedLibraries["Embeddable Shared SDK"]
        SDK_LIB["msim_sdk (SHARED)<br/>(runtime/src/msim_sdk.cpp)<br/>C99/C++17+ ABI, -fPIC, hidden visibility"]
    end

    subgraph ProjectLibraries["Project Static Libraries"]
        ED_LIB["mse_editorlib<br/>(mse::editor)"]
        PROTO_LIB["mse_protocol<br/>(mse::protocol)"]
        JSON_LIB["mse_corejson<br/>(mse)"]
        RT_LIB["mse_runtimelib<br/>(mse::runtime)"]
        ENG_LIB["mse_engine<br/>(mse)"]
    end

    subgraph ThirdParty["Pinned Core & Third-Party Libraries"]
        CORE["msim-core v0.7.1"]
        MATH["msim-mathlib v0.6.1"]
        JOLT["Jolt Physics v5.6.0"]
        LUA["Lua v5.4.9 (plain C)"]
        GPU["NVRHI + Vulkan-Headers + GLFW<br/>+ Dear ImGui"]
        DATA["EnTT + GLM + nlohmann/json<br/>+ stb + cgltf"]
        IMPLOT["ImPlot v1.1"]
    end

    ED_EXE --> ED_LIB
    ED_EXE -. "post-build copy<br/>(export.runtime)" .-> RT_EXE
    ED_EXE -. "post-build stage sdk/<br/>(export.library)" .-> SDK_LIB
    CTL_EXE --> PROTO_LIB
    CTL_EXE --> JSON_LIB
    RT_EXE --> RT_LIB
    SDK_LIB --> RT_LIB

    ED_LIB --> ENG_LIB
    ED_LIB --> PROTO_LIB
    ED_LIB --> IMPLOT
    ED_LIB --> CORE

    RT_LIB --> ENG_LIB

    ENG_LIB --> CORE
    CORE --> MATH
    ENG_LIB --> JOLT
    ENG_LIB --> LUA
    ENG_LIB --> GPU
    ENG_LIB --> DATA
```

> **Note:** Notice that `mse_runtimelib`, `msim-runtime`, and `msim_sdk` have **no link path** to `mse_editorlib`, `mse_protocol`, or `ImPlot`, and `msimctl` has **no link path** to `mse_engine`, Vulkan, or GLFW. `msim-editor` never links `msim-runtime` or `msim_sdk`; instead, CMake copies `msim-runtime` and stages `sdk/` (`include/msim_sdk.h`, `include/msim_sdk.hpp`, and `lib/msim_sdk.*`) next to `msim-editor` post-build so `export.runtime` and `export.library` can bundle them directly. See [External Output Sinks & C/C++ SDK](external-io-and-sdk.md) for the full `msim_sdk` ABI and staging details.

### Exact CMake Target Matrix

| Target | Type | Source Directory | Namespace | Public Links | Private Links | Embedded Assets & Notes |
|---|---|---|---|---|---|---|
| `mse_engine` | `STATIC` | `msim-gui/engine/` | `mse` | `nvrhi`, `imgui`, `nlohmann_json`, `entt`, `glm` | `nvrhi_vk`, `Vulkan::Headers`, `glfw`, `stb`, `cgltf`, `${CMAKE_DL_LIBS}`, `msim-core::msim-core`, `Jolt`, `lua`, `ws2_32` (Win32) | Embeds `Inter-Regular.ttf`, `LiberationMono-Regular.ttf` (`uifonts`), and 27 GLSL shaders compiled to SPIR-V via build-time `glslang` (`engineshaders`). `ws2_32` backs zero-dependency `NetSocket` on Windows. |
| `mse_protocol` | `STATIC` | `msim-gui/protocol/` | `mse::protocol` | C++20 stdlib + POSIX | `ws2_32`, `advapi32` (Win32) | Streaming line framing (`LineFramer`), Base64 codec, Unix domain sockets (`ListenSocket`, `LineClient`). Zero engine, JSON, or graphics dependency. |
| `mse_corejson` | `STATIC` | `msim-gui/protocol/` (compiles `engine/src/core/json.cpp`) | `mse` | `nlohmann_json` | — | Standalone hardened JSON helpers so `msimctl` avoids linking `mse_engine`. |
| `mse_editorlib` | `STATIC` | `msim-gui/editor/` | `mse::editor` | `mse_engine`, `mse_protocol`, `msim-core::msim-core`, `implot` | — | 19 `PanelId`s (incl. docked `Export` tab), 190 registered commands, `libraryexporter.cpp` (`export.library`). Embeds `Inter-SemiBold.ttf`, `lucide.ttf` (`editorfonts`), embedded agent documentation (`agentdocuments`), and `THIRD-PARTY-NOTICES.txt` (`exportnotices`). |
| `msim-editor` | `EXECUTABLE` | `msim-gui/editor/app/main.cpp` | — | — | `mse_editorlib` | Thin entry point calling `editorMain()`. Depends on `msim-runtime` (copied beside `msim-editor` for `export.runtime`) and `msim_sdk` (staged under `sdk/` beside `msim-editor` for `export.library`). |
| `mse_runtimelib` | `STATIC` | `msim-gui/runtime/` | `mse::runtime` | `mse_engine` | — | `RuntimePlayer`, `PlayerLayer` (interactive playback HUD & non-destructive scrubbing), `runtimeapp` (windowed & headless real-time modes). Embeds `THIRD-PARTY-NOTICES.txt` (`runtimenotices`). **Strictly zero editor, protocol, or ImPlot symbols.** |
| `msim_sdk` | `SHARED` | `msim-gui/runtime/src/msim_sdk.cpp` | C99 ABI + `msim` (`msim_sdk.hpp`) | — *(public include dir: `runtime/include/mse/runtime`)* | `mse_runtimelib` | Built with global `-fPIC`, `C_VISIBILITY_PRESET=hidden`, `CXX_VISIBILITY_PRESET=hidden`, `VISIBILITY_INLINES_HIDDEN=ON`, and `-Wl,--exclude-libs,ALL` on Linux / non-Apple Unix. Exposes 46 `MSIM_SDK_API` C99 functions; stages `sdk/include/{msim_sdk.h,msim_sdk.hpp}` and `sdk/lib/{msim_sdk.dll,msim_sdk.lib \| libmsim_sdk.so}` beside `msim-editor`. |
| `msim-runtime` | `EXECUTABLE` | `msim-gui/runtime/app/main.cpp` | — | — | `mse_runtimelib` | Windowed player (playback HUD, scrubbing) and headless real-time console runner. Emits `msim-runtime.map` (`/MAP` or `-Wl,-Map`); supports `MSE_RUNTIME_STRIP` (default `ON` in Release: `-s`) and `MSE_RUNTIME_STATIC_STDLIB` (default `OFF`: `-static-libstdc++ -static-libgcc`). |
| `msimctl` | `EXECUTABLE` | `msim-gui/msimctl/main.cpp` | — | — | `mse_protocol`, `mse_corejson` (`shell32` on Win32) | Lightweight CLI socket controller; zero dependency on `mse_engine`, `mse_editorlib`, Vulkan, or GLFW. |
| `mse_notices` | Custom Target | Top-level `CMakeLists.txt` | — | — | — | Runs `cmake/msenotices.cmake` against `docs/third-party.md` to generate `<build>/generated/THIRD-PARTY-NOTICES.txt`. |

### Build Options & CMake Presets

`msim-gui/CMakePresets.json` (version 6) provides six `Ninja`-based presets: `windows-release`, `windows-debug`, `windows-tests`, `linux-release`, `linux-debug`, and `linux-tests`. Key CMake configuration flags include:

| CMake Option | Default | Purpose |
|---|---|---|
| `MSE_BUILD_TESTS` | `ON` (top-level) | Builds unit, integration, and boundary verification suites. |
| `MSE_WARNINGS_AS_ERRORS` | `OFF` | Enables `-Wall -Wextra -Wpedantic -Wshadow -Wconversion` as build errors on project targets. |
| `MSE_ENABLE_VALIDATION` | `OFF` | Enables NVRHI/Vulkan runtime validation wrappers by default. |
| `MSE_WINDOW_TESTS` | `OFF` | Enables interactive GLFW windowed test targets. |
| `MSE_GPU_TESTS` | `OFF` | Enables GPU render parity and visual regression tests. |
| `MSE_SANITIZE` | `""` | Selects sanitizer instrumentation (`address,undefined`, `address`, `undefined`, `thread`). |
| `MSE_TEST_TIMEOUT_SCALE` | `1` | Multiplies CTest timeouts for sanitized or slow CI environments. |
| `MSE_BUILD_FUZZERS` | `OFF` | Builds libFuzzer targets (Clang + sanitizer) for parsers (`.msim`, `.msimb`, `.msimpak`, `.msimres`, glTF, expressions). |

---

## 2. Pinned Core Dependencies, Third-Party Submodules & Embedded Assets

### Core Multibody Dependencies (`FetchContent`)

`msim-gui` fetches its multibody solver stack via CMake `FetchContent` in top-level `CMakeLists.txt`:

- **`msim-core`** pinned at **`v0.7.1`**
- **`msim-mathlib`** (transitively fetched by `msim-core`) pinned at **`v0.6.1`**

During local development across repositories, either dependency can be redirected with `-DFETCHCONTENT_SOURCE_DIR_MSIM_CORE=<dir>` and `-DFETCHCONTENT_SOURCE_DIR_MATHLIB=<dir>`.

### Third-Party Submodules (`msim-gui/external/`)

All 13 third-party dependencies reside unmodified under `msim-gui/external/`, are compiled with compiler warnings suppressed (`-w` / `/w`), and expose headers as `SYSTEM` includes so project warning flags remain strict:

| Library | Version / Pin | License | Role & Build Hardening | Linked in `msim-runtime`? |
|---|---|---|---|---|
| **GLFW** | `3.5.1` | zlib/libpng | Window creation, OS input, Vulkan surface (X11/Wayland/Win32; windowed mode only). | Yes |
| **NVRHI** | commit `bf0bbd9` | MIT | Graphics RHI over Vulkan + validation wrapper (`NVRHI_WITH_VULKAN=ON`, `NVRHI_WITH_VALIDATION=ON`, `NVRHI_FETCH_VULKAN_HEADERS=OFF`). | Yes |
| **Vulkan-Headers** | `v1.4.352` | Apache-2.0 OR MIT | Vulkan C and C++ (`vulkan.hpp`) headers; no installed Vulkan SDK required to build. | Yes |
| **glslang** | `16.6.0` | BSD-3-Clause / MIT / Apache-2.0 | Build-time GLSL $\to$ SPIR-V compiler (`glslang-standalone`). | **No** (build-time only) |
| **GLM** | `1.0.3` | MIT | Double-precision scene math (`dvec3`, `dvec4`, `dquat`, `dmat4`) and single-precision GPU math. | Yes |
| **EnTT** | `v3.16.0` | MIT | Entity-Component-System registry backing `mse::Scene`. | Yes |
| **nlohmann/json** | `v3.12.0` | MIT | `ordered_json` (`mse::Json`) preserving deterministic key insertion order for `.msim`, commands, JSON-RPC, and MCP. | Yes |
| **stb** | commit `965c80b` | MIT / Public Domain | `stb_image` (PNG/JPEG decode) and `stb_image_write` (PNG encode) compiled via `external/src/stb_impl.c`. | Yes |
| **cgltf** | `v1.15` | MIT | glTF 2.0 / GLB parser compiled via `external/src/cgltf_impl.c`. | Yes |
| **Dear ImGui** | `v1.93.0-docking` | MIT | Docking GUI; uses custom `ImGuiPlatform` and `ImGuiRenderer` (no stock ImGui backends compiled). | Yes |
| **ImPlot** | `v1.1` | MIT | 2D scientific time-history plots and FFT spectrum charts. | **No** (editor only) |
| **Jolt Physics** | `v5.6.0` (`e77f175`) | MIT | Collision shapes, convex hulls, triangle-mesh BVHs, GJK/EPA narrow-phase manifolds, and ray/overlap/sweep queries. Built with `CROSS_PLATFORM_DETERMINISTIC=ON`, `DOUBLE_PRECISION=OFF`, `CPP_RTTI_ENABLED=ON`, `CPP_EXCEPTIONS_ENABLED=OFF`, SIMD ISA flags (`USE_SSE4_1`..`USE_FMADD`) `OFF`, and `INTERFACE_COMPILE_OPTIONS` cleared so no floating-point flags leak into `mse_engine`. | Yes |
| **Lua** | `v5.4.9` (`312b9ef`) | MIT | Compiled as **plain C** (27 `.c` files; `lua.c`, `linit.c`, `liolib.c`, `loslib.c`, `loadlib.c`, and `ldblib.c` are omitted so `io`, `os`, `package`, and `debug` are never even linked). Deterministic hash seed `-Dluai_makeseed(L)=0x6d736531u` (or `/FI lua_seed_override.h` on MSVC); `LUA_USE_POSIX` on Unix (`_setjmp`/`_longjmp`). Only public headers (`lua.h`, `luaconf.h`, `lualib.h`, `lauxlib.h`) are exposed. | Yes |

### Embedded Fonts, Shaders & Default Environment Assets

- **Engine UI Fonts (`mse_engine`):** `Inter-Regular.ttf` (4.1, SIL OFL 1.1) and `LiberationMono-Regular.ttf` (2.1.5, SIL OFL 1.1) are compiled directly into `mse_engine` so both editor and standalone runtimes render identical typography without external font files.
- **Editor UI Fonts (`mse_editorlib`):** `Inter-SemiBold.ttf` (4.1) and `lucide.ttf` (1.68.0, ISC/MIT) are embedded exclusively in `mse_editorlib`.
- **Compiled Shaders (`mse_engine`):** All 27 GLSL shaders are compiled at build time into SPIR-V byte arrays (`engineshaders`), removing any runtime dependency on `glslang`.
- **Environment Panorama:** `msim-gui/assets/hdri/kloofendal_48d_partly_cloudy_puresky_1k.hdr` (CC0 1.0, Poly Haven) ships as the default sky/IBL panorama.

---

## 3. Strict Acyclic Module Layering

Inside `mse_engine`, source modules form a strict directed acyclic graph (DAG) split into two independent branches sharing a common data foundation (`core`, `scene`, `asset`). A module may include headers **only** from modules upstream of it.

```mermaid
graph LR
    subgraph Foundation["Shared Data Foundation"]
        CORE["core<br/>(log, json, expr,<br/>FileSource, pack, NetSocket)"]
        SCENE["scene<br/>(EnTT ECS, 22 comps,<br/>reflection, .msim/.msimb)"]
        ASSET["asset<br/>(glTF, meshes,<br/>images, HDRI, cache)"]
        CORE --> SCENE --> ASSET
    end

    subgraph SimBranch["Simulation & Analysis Branch (100% Headless)"]
        PHYS["physics<br/>(Jolt shapes,<br/>GJK/EPA, queries)"]
        SIM["sim<br/>(msim-core bridge, 5 force layers,<br/>ForceSystem, SimRunner)"]
        ANAL["analysis<br/>(SignalCatalogue, FFT, 37 blocks,<br/>ScopeRing, outputformat, mqtt/ros2)"]
        SCRIPT["script<br/>(Lua 5.4 sandbox,<br/>C-trampoline, ScriptRun)"]
        ASSET --> PHYS --> SIM --> ANAL --> SCRIPT
    end

    subgraph RenderBranch["Rendering & Window Branch (GPU / App)"]
        RENDER["render<br/>(Vulkan/NVRHI, PBR,<br/>FrameGraph, MechanismShapes)"]
        APP["app<br/>(Application loop,<br/>ImGuiPlatform, Theme)"]
        ASSET --> RENDER --> APP
    end

    subgraph Consumers["Application Layers (Mutually Isolated)"]
        EDITOR["editor (mse_editorlib)<br/>Session, 190 Commands, 19 Panels<br/>(incl. Export), Diagram, RPC/MCP, libraryexporter"]
        RUNTIME["runtime (mse_runtimelib + msim_sdk)<br/>PackReader, RuntimePlayer, Playback HUD/Scrub,<br/>Headless Real-Time, C99/C++ SDK"]
    end

    SCRIPT --> EDITOR
    APP --> EDITOR
    SCRIPT --> RUNTIME
    APP --> RUNTIME
```

Arrows in the diagram indicate dependency direction (`A --> B` means `B` depends on `A`). Notice the complete horizontal wall between the **Simulation & Analysis Branch** and the **Rendering & Window Branch**:

- `physics`, `sim`, `analysis`, and `script` **never** include anything from `render` or `app`.
- `render` and `app` **never** include anything from `physics`, `sim`, `analysis`, or `script`.

This split guarantees that every multibody solver test, Jolt collision test, signal-block and external I/O sink test, FFT test, and Lua determinism test compiles and runs completely headless with zero Vulkan or GLFW initialization.

### Module Responsibilities at a Glance

- **`core`:** Logging, hardened JSON, forward-mode AD `Expression`, `.msimpak` pack I/O, virtual `FileSource`, and the zero-dependency non-blocking `NetSocket` (`netsocket.h/.cpp`) transport layer (zero background threads, zero leaked OS socket headers).
- **`analysis`:** `SignalCatalogue`, energy audit, arbitrary-length FFT (`spectrum`), **37 `BlockKind`s** (including the 4 external output sinks), pre-allocated `ScopeRing`, wire serialization (`outputformat`), native OASIS MQTT 3.1.1 (`mqttclient`), and native RFC 6455 rosbridge / UDP JSON ROS 2 (`ros2client`).
- **`editor`:** `EditorSession`, `UndoStack`, **19 `PanelId`s** (including the docked `Export` tab alongside `Model` and `Library`), **190 registered commands** (including `export.library` and `sim.set_options`), `libraryexporter` (C/C++ wrapper + CMake SDK generation), Node Diagram, ImPlot, and JSON-RPC / MCP servers.
- **`runtime`:** `PackReader` / `PackFileSource`, `RuntimePlayer`, `PlayerLayer` (top-left status HUD, interactive bottom playback controls HUD, non-destructive timeline scrubbing), headless real-time console runner (`--no-window` / `visualization: false`), and the shared C99/C++17+ **`msim_sdk`** library.

---

## 4. Hard Isolation Boundaries & Automated Enforcement

Architectural boundaries in `msim-gui` are not merely conventions—they are mechanically verified in CI by `tests/boundary` and `tests/unit/runtime_link`:

| Boundary | Exact Allowed Surface | Enforced Invariants |
|---|---|---|
| **`msim-core` Isolation** | Only `engine/src/sim/modelbuild.cpp` and `engine/src/sim/jacobian.cpp` may `#include "msim/..."`. | No public header under `engine/include/mse/sim/` exposes any `msim::` type. Because `msim-core` prints diagnostics to `std::cout` while `msim-editor` reserves `stdout` for JSON-RPC/MCP, every `msim-core` call runs under `CoutCapture` (a fixed 240-character `std::streambuf` interceptor). |
| **Jolt Physics Isolation** | Only `engine/src/physics/` may include Jolt headers. | No `JPH::` type leaks into `engine/include/mse/physics/*.h`. Jolt is used strictly for collision shapes, narrow-phase GJK/EPA contact manifolds, and spatial queries—never Jolt's dynamics solver, broad phase, or thread job system. |
| **Lua 5.4 Isolation** | Only `engine/src/script/` may include `lua.h`, `lauxlib.h`, or `lualib.h`. | `engine/include/mse/analysis/blockrun.h` defines a pure-virtual `BlockScriptEvaluator` interface, implemented downstream by `LuaBlockScriptEvaluator` (`engine/include/mse/script/blockscript.h`). Thus `analysis` executes `BlockKind::SCRIPT` signal blocks without depending on `script` or Lua. |
| **Runtime vs. Editor Isolation** | `runtime/` links `mse_engine` only; `editor/` and `engine/` include nothing from `mse/runtime/`. | Static symbol and link checks (`runtime_boundary`, `runtime_link`) verify zero editor, protocol, ImPlot, or Lucide symbols in `msim-runtime`. Furthermore, static source scans guarantee `runtime/` never opens a scene file by filesystem path—every asset, script, and `.msimb` comes exclusively through `PackFileSource`. `msim_sdk` enforces hidden C/C++ visibility plus `-Wl,--exclude-libs,ALL` (Linux / non-Apple Unix) so only its 46 `extern "C"` ABI functions are exported. |

### Shared Engine Abstractions for Editor/Runtime Parity

Everything required by both `msim-editor` and `msim-runtime` lives inside `mse_engine` so behavior cannot drift between authoring and exported binaries:

- **Simulation startup:** `prepareStartScene` (`mse/sim/stateops.h`) and `startScriptedRun` (`mse/script/scriptrun.h`) attach `ScriptRun` and `BlockRun` (with `LuaBlockScriptEvaluator`) identically in both programs.
- **Viewport & visualization:** `OrbitCamera` + `makeModelCamera`, `buildMechanismOverlay`, `buildMechanismShapes`, `SceneRenderer`, `RenderQuality`, and `ThemeColors`/`applyTheme`.
- **Asset I/O:** `FileSource` (`DirectoryFileSource` in editor, `PackFileSource` in runtime) feeds the exact same `AssetRegistry`, glTF importer, and Lua `require` loader.

---

## 5. Core Engineering Invariants

Every module across `engine/`, `protocol/`, `editor/`, `msimctl/`, and `runtime/` obeys five strict C++20 engineering invariants:

1. **No Exceptions Thrown by Project Code:** Project functions report runtime errors via `bool`, `std::optional`, null handles, or explicit status/report structs (`ModelReport`, `PackError`, `ResultsLoadResult`, `CommandOutcome`). Programmer logic violations use `MSE_ASSERT`. Exceptions from third-party libraries (such as `nlohmann/json`) are caught and converted at thin wrapper boundaries.
2. **Fixed-Width Integer Types (`<cstdint>`):** Code uses `uint32_t`, `int32_t`, `uint64_t`, `int64_t`, and `uint8_t` consistently (avoiding bare `int`, `long`, `unsigned`, or `size_t` except where mandated by external C/C++ signatures).
3. **Double Precision Throughout the Model:** `mse::Vec3` (`glm::dvec3`), `mse::Vec4` (`glm::dvec4`), `mse::Quat` (`glm::dquat`), and `mse::Mat4` (`glm::dmat4`) preserve full IEEE 754 `double` fidelity from `.msim` files through reflection and scene transforms into `msim-core`. Single-precision `float` buffers are used only inside GPU vertex/image uploads and localized Jolt collision shapes.
4. **Explicitly Bounded Containers & Hardened Parsers:** Every per-frame, per-command, per-file, and per-step buffer enforces a compile-time or configurable ceiling (e.g., 64 MiB scene file, 65,536 pack entries, 4096 colliders, 1024 blocks, 128 JSON nesting depth, 10,000 JSON object members). Every binary reader validates counts and offsets against remaining bytes *before* allocating memory.
5. **Zero Per-Step Heap Allocation:** `SimRunner::StepOnce()`—including `msim-core` integration, Jolt narrow-phase collision detection, penalty contact response, `ForceSystem` evaluation, and signal block execution—performs **zero dynamic heap allocations** per step (continuously verified by `simalloc_test`).

---

## 6. End-to-End Cross-Repository Connection Map

The following diagram traces how data and equations flow from `msim-mathlib` through `msim-core` into `msim-gui`'s engine, editor, and exported standalone runtime:

```mermaid
flowchart TD
    ML["1. msim-mathlib (v0.6.1, namespace ml)<br/>Dense/fixed vectors & matrices, Euler parameters,<br/>LU, Cholesky & RK4 solvers"]
    MC["2. msim-core (v0.7.1, namespace msim::planar / msim::spatial)<br/>body, JointData, 7 joint types, 7 driver coordinates,<br/>SpringDamper, 2D kinematic NR, 2D/3D dynamic RK4 + Baumgarte"]

    MB["3a. engine/src/sim/modelbuild.cpp (mse::SimModel)<br/>Scene + Bindings + Gravity -> SimEnvironment<br/>Expression (f,f',f'') C-callbacks | CoutCapture<br/>5 additive external force layers | Frame extraction"]
    JM["3b. engine/src/sim/jacobian.cpp (mse::SimJacobianModel)<br/>Builds systemdata directly from planModel<br/>Evaluates Cq, M, KKT A, Q, RHS, Sol, Res<br/>even on singular/overconstrained models"]

    ENG["4. msim-gui/engine (mse_engine)<br/>SimRunner (infinite/record) + PhysicsWorld (Jolt) + ForceSystem<br/>+ ScriptRun (Lua 5.4) + BlockRun (37 blocks, ScopeRing, File/Socket/MQTT/ROS 2)<br/>Analysis (SignalCatalogue, FFT) | Render (Vulkan/NVRHI PBR)"]

    ED["5a. msim-gui/editor (msim-editor)<br/>EditorSession + UndoStack + 190 Commands<br/>19 Panels (incl. Export) + Node Diagram + ImPlot + Gizmo<br/>TransportHub (stdio/Unix sock/MCP) + Pack/Runtime/SDK Exporters"]
    RT["5b. msim-gui/runtime (msim-runtime & msim_sdk)<br/>PackReader + PackFileSource + RuntimePlayer<br/>Playback HUD/Scrub | Headless Real-Time | C99/C++ msim_sdk<br/>Self-contained [msim-runtime][.msimpak][32B trailer]"]

    ML --> MC
    MC --> MB
    MC --> JM
    MB --> ENG
    JM --> ENG
    ENG --> ED
    ENG --> RT
```

For the mathematical formulation of the underlying solvers and matrix assemblies, see the [`msim-mathlib` Technical Manual](../mathlib/index.md) and the [`msim-core` Theory & Engine Course](../msim-core/index.md).

---

## 7. `msim-gui` Architecture Manual Roadmap

| Page | Modules Covered | Key Topics |
|---|---|---|
| **1. Targets, Layering & Boundaries** *(this page)* | Repository-wide | CMake target graph (incl. `msim_sdk`), 13 submodules, module DAG, isolation boundaries, engineering invariants. |
| **[2. Core, Scene ECS, Assets & Formats](engine-core-scene-assets.md)** | `core`, `scene`, `asset` | `FileSource`, `NetSocket`, `Expression` AD, EnTT ECS, 22 components (37 `BlockKind`s & output fields), reflection table, glTF hardening, `.msim`/`.msimb`/`.msimres`/`.msimpak` (optional v1 `PackInfo` fields)/`.msimstate`. |
| **[3. Physics, Simulation Bridge & Signal Blocks](simulation-physics-signals.md)** | `physics`, `sim`, `analysis` | Jolt localization & contacts, `SimModel`, 5 additive external wrench layers & `ForceSystem`, $0.85\,h\,v$ penalty contact, infinite play & dynamic recording, `SimJacobianModel`, `SignalCatalogue`, FFT, 37 blocks, `ScopeRing`, vector width lattice `E1`–`E7`. |
| **[4. Lua Scripting & Deterministic Sandbox](scripting-and-sandbox.md)** | `script` | Plain-C Lua 5.4 hardening, Three-Phase C-Trampoline, registry-driven API, instruction/memory budgets, deterministic `ScriptRun` & `LuaBlockScriptEvaluator`. |
| **[5. Vulkan PBR Rendering Pipeline](rendering-pipeline.md)** | `render`, `app` | Vulkan 1.3 via NVRHI, Frame Graph passes (shadows, GTAO, PBR/IBL, MSAA, ACES/AgX, FXAA), dual GPU/CPU shading math, quality presets, `MechanismShapes`. |
| **[6. External Output Sinks & C/C++ SDK](external-io-and-sdk.md)** | `core`, `analysis`, `runtime`, `editor` | `NetSocket`, CSV/TSV/JSON/Binary framing, native MQTT 3.1.1 & ROS 2 clients, `msim_sdk` C99/C++17+ shared library, `export.library` C/C++ CMake generator. |
| **[7. Editor, Agent Protocol & Standalone Runtime](editor-protocol-runtime.md)** | `editor`, `protocol`, `msimctl`, `runtime` | `EditorSession`, 190 commands, `UndoStack`, 19 panels (incl. docked `Export` tab), custom Node Graph, JSON-RPC/Unix sockets/MCP `2025-06-18`, `.msimpak` exporter, `msim-runtime` playback HUD & headless real-time mode. |
