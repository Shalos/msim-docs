# msim Documentation

Official technical reference, first-principles multibody dynamics course, and GUI user manual for the **msim** multibody simulation ecosystem.

- **Read Online (Live MkDocs Site):** [https://shalos.github.io/msim-docs/](https://shalos.github.io/msim-docs/)
- **Download Rendered PDF Manuals:** [Latest GitHub Release (Part I Technical Manual + Part II GUI User Guide)](https://github.com/Shalos/msim-docs/releases/latest)

| Repository | Purpose | Public Link |
|---|---|---|
| **msim-mathlib** | Column-major C++20 linear algebra, rotations, LU/Cholesky, RK4, and quadrature | [github.com/Shalos/msim-mathlib](https://github.com/Shalos/msim-mathlib) |
| **msim-core** | 2D planar & 3D spatial constrained multibody kinematics and dynamics solver | [github.com/Shalos/msim-core](https://github.com/Shalos/msim-core) |
| **msim-gui** | Interactive Vulkan 3D multibody editor, node diagram, signal blocks, Lua scripting, MCP agent interface, and standalone runtime exporter | [github.com/Shalos/msim-gui](https://github.com/Shalos/msim-gui) |
| **msim-docs** | This documentation repository (GitHub-browsable Markdown + MkDocs site) | [github.com/Shalos/msim-docs](https://github.com/Shalos/msim-docs) |

## Structure of This Manual

1. **[Part I — Technical Reference & Architecture Manual](docs/technical/index.md)**
   - **Ecosystem Architecture**: How `msim-mathlib`, `msim-core`, and `msim-gui` fit together from CMake targets to runtime stepping.
   - **[`msim-mathlib`](docs/technical/mathlib/index.md)**: Matrix storage, rotations/Euler parameters, pivoted LU, lower-triangle Cholesky, RK4, and quadrature internals.
   - **[`msim-core` Theory & Engine Course](docs/technical/msim-core/index.md)**: A seven-lecture graduate-level course deriving planar and spatial multibody kinematics, Euler parameters, holonomic constraints, Newton–Euler quasi-velocity dynamics, Baumgarte stabilization, and Schur-complement DAE solvers from first principles—rooted in John Dye's 2011 Wichita State University M.S. thesis and mapped directly to the modern C++20 codebase.
   - **[`msim-gui` Architecture](docs/technical/msim-gui/index.md)**: Layered engine modules, EnTT reflection, Jolt penalty contact, zero-allocation simulation bridge, infinite play & live `ScopeRing`, signal-block vector width inference, external output sinks (File, TCP/UDP, MQTT 3.1.1, ROS 2), sandboxed Lua 5.4 C-trampoline, Vulkan/NVRHI PBR renderer, JSON-RPC/MCP agent protocol, C99/C++ `msim_sdk`, and standalone runtime packs.
2. **[Part II — `msim-gui` User Guide & 43-Example Manual](docs/user-guide/index.md)**
   - **Feature Guides**: Installation, workspace navigation, modeling bodies/joints/drivers, forces & penalty contact, node diagram & 37 signal blocks (including File/Socket/MQTT/ROS 2 output sinks), infinite play & dynamic recording, playback/plots/FFT/matrices, rendering & glTF assets, Lua scripting, AI agent automation (`msimctl` / MCP), standalone runtime HUD/real-time export, and C/C++ `msim_sdk` embedding.
   - **[Complete 43-Example Library](docs/user-guide/examples/index.md)**: Dedicated nuts-and-bolts reference page for every single example shipped in `msim-gui/assets/examples/` across all six categories (Mechanism Models, Joints, Forces & Contact, Motion Drivers, Control Systems, and Diagrams & Analysis).

## Viewing Locally with MkDocs

```bash
pip install mkdocs
mkdocs serve
```

Then open `http://127.0.0.1:8000` in your browser. To verify a strict production build:

```bash
mkdocs build --strict
```

Every page is also written in standard GitHub-flavored Markdown with LaTeX math (`$...$` / `$$...$$`) and Mermaid diagrams so it can be read directly on GitHub without building.

## License

MIT License — see [LICENSE](LICENSE).
