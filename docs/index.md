# msim Multibody Simulation Documentation

Welcome to the complete documentation for the **msim** multibody simulation ecosystem—spanning the low-level numerical linear algebra library (`msim-mathlib`), the 2D/3D constrained multibody physics kernel (`msim-core`), and the interactive Vulkan desktop editor, visual signal-block environment, Lua scripting sandbox, and standalone simulator runtime (`msim-gui`).

> **Offline PDF Manuals:** Printable, fully typeset PDF editions of both Part I (*Technical Manual & Multibody Dynamics Course*) and Part II (*GUI User Guide & 43-Example Manual*) are available on the [Releases page](https://github.com/Shalos/msim-docs/releases/latest).

![msim-gui Workspace Overview](assets/images/gui/window.png)

---

## Two Manuals in One Repository

This documentation is organized into two complementary manuals:

### Part I — Technical Reference & Theory Manual

Designed for engineers, researchers, students, and contributors who want to understand *why* the equations work and *how* the C++ code implements them.

- **[Ecosystem Architecture](technical/index.md)** — Repository dependency graph, CMake/FetchContent pins, data flow from UI click to Schur-complement solve, and strict isolation boundaries.
- **[`msim-mathlib` Internals](technical/mathlib/index.md)** — Column-major static and dynamic matrices, Rodrigues/Shepperd Euler-parameter rotations, scaled-partial-pivoting LU, paired-column Cholesky, allocation-free RK4, quadrature, and Python bindings.
- **[`msim-core` Theory & Engine Course](technical/msim-core/index.md)** — Taught as a seven-lecture graduate multibody dynamics course grounded in John Dye's 2011 Wichita State University M.S. thesis (*Development and Application of Computational Dynamic and Kinematic Constrained Multi-Body System Simulations in Matlab*, advised by Dr. Hamid M. Lankarani) and mapped line-by-line to the modern C++20 `msim-core` solver.
- **[`msim-gui` Architecture](technical/msim-gui/index.md)** — Layered `mse_engine` modules, EnTT reflection, `.msim`/`.msimb`/`.msimres`/`.msimpak` formats, Jolt collision & penalty contact, signal-block vector width inference, external output sinks (File, TCP/UDP, MQTT 3.1.1, ROS 2), infinite play & live `ScopeRing`, deterministic Lua 5.4 C-trampoline, Vulkan/NVRHI PBR rendering pipeline, command/undo architecture, JSON-RPC/MCP agent protocol, C99/C++ `msim_sdk`, and self-contained runtime export.

### Part II — `msim-gui` User Guide & 43-Example Manual

Designed for mechanical engineers, controls engineers, educators, and AI-agent operators building and analyzing simulations in `msim-gui`.

- **[User Guide Overview](user-guide/index.md)** — Guided walkthrough of every GUI panel, component, solver option, plotting/FFT tool, scripting workflow, agent interface (`msimctl` and MCP), and standalone simulator export.
- **[Complete 43-Example Library](user-guide/examples/index.md)** — One dedicated, thorough nuts-and-bolts page for every built-in example model across all six categories:
  - **Mechanism Models** (13 planar & spatial mechanisms)
  - **Joints** (7 focused joint demonstrations)
  - **Forces & Contact** (9 force elements & penalty collision models)
  - **Motion Drivers** (4 kinematic & dynamic driver models)
  - **Control Systems** (5 closed-loop PID, digital, skyhook, and Lua controllers)
  - **Diagrams & Analysis** (5 signal-block, grouping, plotting, FFT, sensor, and Lua analytics demonstrations)

---

## Source Repositories

| Repository | Version Documented | Public Repository |
|---|---|---|
| `msim-mathlib` | `v0.6.1` | [github.com/Shalos/msim-mathlib](https://github.com/Shalos/msim-mathlib) |
| `msim-core` | `v0.7.1` | [github.com/Shalos/msim-core](https://github.com/Shalos/msim-core) |
| `msim-gui` | `v0.1.0` | [github.com/Shalos/msim-gui](https://github.com/Shalos/msim-gui) |
