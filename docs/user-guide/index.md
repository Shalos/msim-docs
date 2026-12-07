# `msim-gui` User Guide

**`msim-gui`** (`msim-editor`) is the interactive multibody modeling, simulation, control-design, and visualization desktop environment built on top of the **`msim-core`** physics engine and **`msim-mathlib`** linear algebra library. Whether you are analyzing a classical planar four-bar linkage, simulating a 3D spatial mechanism with penalty collision contact, designing a closed-loop PID controller in a Simulink-style signal diagram, or packaging a deterministic simulation into a standalone executable, this User Guide walks you through every tool and workflow.

![The msim-editor workspace displaying a planar slider-crank mechanism with a return spring and sensor: menu bar, responsive toolbar, Model tree, 3D Viewport, Properties panel, Timeline, Console, and Status Bar](../assets/images/gui/window.png)

---

## What You Can Do with `msim-gui`

- **Build Planar (2D) and Spatial (3D) Mechanisms:** Assemble rigid bodies, attachment points, all **7 kinematic joint types** (revolute, prismatic, fixed, spherical, cylindrical, distance, universal), symbolic time-varying motion drivers, and document-level user parameters with live field bindings.
- **Model Realistic Forces & Collisions:** Combine gravity fields, translational and torsional spring-dampers, world- or body-frame applied forces and torques, 6-DOF compliant bushings, linear/quadratic aerodynamic drag, smooth Coulomb/viscous friction, and penalty-based collision contact across 7 collider shapes.
- **Design Closed-Loop Control Systems Visually:** Wire physical mechanism ports directly to **33 signal block kinds** (waveforms, math operators, vector combiners, integrators, low-pass filters, PID controllers, rate limiters, relays, switches, zero-order holds, transport delays, inline Lua blocks, live scopes, and 10 actuator target quantities) in the **Diagram** node editor with collapsible **Groups**.
- **Simulate Deterministically & Inspect Everything:** Run fixed-step dynamic DAE simulations (RK4 with Baumgarte stabilization) or planar kinematic analyses with full playback scrubbing, pose snapshots (**States**), 3D motion trails, live **Plots** (time-series, X–Y phase portraits, derived signal expressions), single-sided **FFT Spectrum** analysis, **Sensors** tables, and computational **Matrices** (constraint Jacobian $\mathbf{C}_q$, mass matrix $\mathbf{M}$, SVD rank and condition-number diagnostics).
- **Render with Real-Time Vulkan PBR:** Import glTF 2.0 (`.gltf`/`.glb`) CAD meshes with metallic-roughness PBR materials and HDRI Image-Based Lighting, or work cleanly with procedural mechanism **Shapes** and **Wires** and configurable graphics presets (`low` to `ultra`).
- **Script, Automate & Export:** Extend simulations with sandboxed **Lua 5.4** scripts (`Script` components or inline signal blocks), drive the entire editor headlessly via JSON-RPC (`--stdio`), Unix socket (`msimctl`), or **Model Context Protocol (`--mcp`)** for AI agents, and export bit-for-bit identical standalone executables via `msim-runtime`.

---

## Who This Guide Is For

- **Mechanical & Mechatronics Engineers** building, validating, and analyzing 2D/3D mechanisms, suspensions, actuators, and dynamic loads.
- **Controls Engineers & Researchers** prototyping continuous, discrete-time, or Lua-scripted feedback controllers directly on nonlinear multibody plants.
- **Students & Educators** learning constrained multibody kinematics and dynamics alongside the companion [Multibody Dynamics Theory Course](../technical/msim-core/index.md).
- **Automation & AI Tooling Developers** driving `msim-editor` headlessly from CI pipelines, batch sweeps, Lua automation scripts, or MCP agents.

---

## Five-Minute Quick-Start Workflow

Follow this five-step loop to see the entire editor in action immediately after launching `msim-editor`:

```mermaid
flowchart LR
    A["1. Open Example\n(File > Open or Library)"] --> B["2. Validate Model\n(Status Bar / Model > Validate)"]
    B --> C["3. Run Simulation\n(Play F5 or Step F10)"]
    C --> D["4. Inspect Motion\n(Viewport, Diagram, Timeline)"]
    D --> E["5. Analyze Data\n(Plots, Spectrum, Sensors, Matrices)"]
```

1. **Open an Example Model:** Launch `msim-editor` and click **File > Open** to load one of the 43 bundled examples in `assets/examples/` (for example, `assets/examples/models/crankslider.msim` or `assets/examples/controls/pid_pendulum_control.msim`), or launch directly from a terminal with `msim-editor --open assets/examples/models/crankslider.msim`.
2. **Check Pre-Run Validation:** Glance at the **Status Bar** at the bottom of the window. Before running, it displays the system's net degrees of freedom (DOF) or flags any validation issue. Click the toolbar's status chip (or choose **Model > Validate**) to inspect warnings or assembly checks.
3. **Run the Simulation:** Press **F5** (or click **Play** on the main toolbar). The simulation runs on an isolated copy of the document so your authoring pose is never overwritten. Use **Step (F10)** to advance one time step at a time, **Pause (F5)** to freeze mid-run, or **Reset (Ctrl+Shift+F5)** to return to $t = 0$.
4. **Inspect in Viewport & Diagram:**
   - In the **Viewport** tab, orbit with right-drag (`Alt`+left-drag), pan with middle-drag, zoom with the scroll wheel, and press `1`, `3`, `7`, or `F` to frame the mechanism. Switch between **Meshes**, **Shapes**, **Wires**, and **Shapes and wires** from the floating toolbar.
   - Switch to the **Diagram** tab behind the viewport to see the mechanism's physical connectivity, ground symbols, exposed parameters, and signal block wiring.
   - Scrub back and forth through the completed recording using the **Timeline** strip directly underneath the viewport.
5. **Analyze Results:** Open **Plot 1** in the bottom dock to graph any recorded signal (or `{signal}` expression) against time or another coordinate, switch to **Spectrum** for FFT frequency peaks, check **Sensors** for `PointOfInterest` kinematics, or open **Matrices** to inspect the constraint Jacobian and mass matrix at any recorded sample.

---

## Roadmap of the User Guide

| Chapter | Topics Covered |
|---|---|
| **[1. Getting Started & Workspace](getting-started.md)** | Windows x64 release zip & Linux source builds, launching `msim-editor`, menus, responsive toolbar, all 18 dockable panels + Scope tabs, status bar, preferences, and 3D Viewport navigation & gizmos. |
| **[2. Modeling Basics](modeling-basics.md)** | Planar vs. Spatial modes, Kinematic vs. Dynamic analysis, rigid bodies, attachment points, all 7 joint types, symbolic motion drivers, DOF accounting, and pre-run validation. |
| **[3. Forces, Springs & Penalty Contact](forces-and-contact.md)** | Gravity, linear spring-dampers, applied forces & torques, torsional spring-dampers, 6-DOF bushings, aerodynamic drag, Coulomb/viscous friction, and all 7 collider shapes with penalty contact. |
| **[4. Node Diagram, Signal Blocks & Controls](diagram-and-blocks.md)** | Diagram editing, folded vs. expanded signal ports, parameters & bindings, collapsible Diagram Groups, all 33 signal block kinds, 10 actuator targets, vector signals, algebraic loops, and live Scope tabs. |
| **[5. Simulation, Playback & Analysis](simulation-and-analysis.md)** | Solver settings (RK4, Baumgarte stabilization, tolerances), playback & Timeline, Pose States (`.msimstate`), Sensors & 3D trails, Plots & phase portraits, FFT Spectrum, and Matrices (Jacobian/SVD). |
| **[6. Visuals, Assets & Rendering](visuals-and-rendering.md)** | Importing glTF 2.0 meshes & PBR materials, procedural primitives, HDRI sky & IBL lighting, lights & shadows, `Visual` simplified shape overrides, Graphics Quality presets, and headless screenshots. |
| **[7. Scripting, AI Agents & Export](scripting-and-automation.md)** | Sandboxed Lua 5.4 `Script` components, inline Lua blocks & editor automation, JSON-RPC (`--stdio`), `msimctl` CLI, Model Context Protocol (`--mcp`), `--sandbox-dir`, and standalone `msim-runtime` export. |
| **[8. Quick Reference & Tutorials](reference.md)** | Complete CLI flags & exit codes (`msim-editor`, `msim-runtime`, `msimctl`), all 22 ECS components + `SimSettings`, file formats (`.msim`, `.msimb`, `.msimres`, `.msimpak`, `.msimstate`), and all 8 built-in E2E tutorials. |

---

## Explore the 43-Example Library

`msim-gui` ships with **43 ready-to-run models** organized across six categories: **Mechanism Models (13)**, **Joints (7)**, **Forces & Contact (9)**, **Motion Drivers (4)**, **Control Systems (5)**, and **Diagrams & Analysis (5)**.

Browse the complete catalog with detailed anatomy, governing equations, GUI inspection walkthroughs, and suggested experiments in the **[Example Library Catalog](examples/index.md)**.

> **Looking for the underlying math or C++ architecture?**
> See **[Part I — Technical Manual](../technical/index.md)** for the full graduate-level [Multibody Dynamics Theory Course](../technical/msim-core/index.md) and the [`msim-gui` Software Architecture Manual](../technical/msim-gui/index.md).
