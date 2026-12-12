# Getting Started & Workspace Navigation

This chapter covers installing or building `msim-gui`, launching `msim-editor`, loading bundled examples, and navigating the workspace panels, toolbar, preferences, and 3D viewport controls.

---

## 1. Installation

### Windows x64 (Pre-Built Release Zip)

The fastest way to start on Windows is downloading the pre-built release archive (`msim-gui-v0.1.0-windows-x64.zip`) from the project's **GitHub Releases** page:

1. Download and extract the zip archive to any writable folder.
2. Keep the extracted files together in the same directory. The archive contains:
   - `msim-editor.exe` — the desktop GUI editor and headless automation host.
   - `msim-runtime.exe` — the standalone simulation player (**must remain beside `msim-editor.exe`** so **File > Export...** can build self-contained executables).
   - `msimctl.exe` — the command-line remote control client.
   - Visual C++ 2022 redistributable DLLs (`msvcp140.dll`, `vcruntime140.dll`, `vcruntime140_1.dll`).
   - `assets/examples/` — all 43 categorized example models plus `catalog.json`.
   - `assets/hdri/` — bundled HDRI sky panorama and license notice.
   - `LICENSE` and `THIRD-PARTY-NOTICES.txt`.
3. Double-click `msim-editor.exe` (or run it from PowerShell / Command Prompt).

> **Runtime Requirement:** Windows requires a **Vulkan 1.3** capable graphics driver (`vulkan-1.dll`). No Vulkan SDK installation is needed.

To build from source on Windows instead, install Visual Studio 2022 (MSVC x64), CMake 3.28+, Ninja, Python 3, and Git, then run:

```bash
cmake --preset windows-release
cmake --build --preset windows-release
```

### Linux x86\_64 (Build from Source)

On Linux x86\_64, `msim-gui` builds cleanly from source without requiring the Vulkan SDK—the Vulkan headers, GLSL shader compiler, and third-party libraries are vendored as Git submodules under `external/`, and `msim-core` is fetched automatically at its pinned tag.

**Prerequisites:** CMake $\ge 3.28$, Ninja, GCC 15 or Clang 21 (C++20), Python 3, Git, and the X11/Wayland development headers required by GLFW. On Ubuntu 26.04:

```bash
sudo apt install g++ cmake ninja-build git pkg-config python3 \
  libx11-dev libxrandr-dev libxinerama-dev libxcursor-dev libxi-dev \
  libwayland-dev libwayland-bin libxkbcommon-dev
```

At runtime, Linux needs a Vulkan loader (`libvulkan.so.1`) and any Vulkan 1.3 driver. If you are running on a headless server or VM without a hardware GPU, Mesa's CPU rasterizer **lavapipe** (`mesa-vulkan-drivers`) is fully supported.

Clone and build:

```bash
git clone --recursive https://github.com/Shalos/msim-gui.git
cd msim-gui
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Release -DMSE_WARNINGS_AS_ERRORS=ON
cmake --build build
```

If you cloned without `--recursive`, fetch submodules with `git submodule update --init --recursive`. A clean first build typically takes 1–3 minutes and outputs:

- `build/editor/msim-editor` (with `msim-runtime` and the `sdk/` `msim_sdk` headers/library staged beside it automatically)
- `build/runtime/msim-runtime`
- `build/msimctl/msimctl`

---

## 2. Launching `msim-editor` & Opening Files

You can launch the editor empty, open an existing model, or import a 3D glTF file directly from the command line:

```bash
# Open the interactive editor window
msim-editor

# Open a JSON model (.msim) or compiled binary model (.msimb)
msim-editor --open assets/examples/models/crankslider.msim

# Import a glTF 2.0 (.gltf or .glb) scene into a fresh document
msim-editor --open my_assembly.glb

# Render a headless PNG screenshot without opening a window
msim-editor --headless --open assets/examples/models/crankslider.msim \
  --frames 3 --screenshot crank.png
```

Inside the GUI:

- **File > Open (`Ctrl+O`)** opens `.msim` (JSON text) and `.msimb` (compiled binary) models, or imports `.gltf`/`.glb` files.
- **File > Recent** remembers your last 10 opened documents.
- **File > New from template** starts a fresh model pre-configured for **Planar Dynamic**, **Planar Kinematic**, or **Spatial Dynamic** analysis, complete with the required `Ground` body.
- To browse the **43 built-in examples**, open any file under `assets/examples/` (see the [Example Library Catalog](examples/index.md) for a guided index of all 43 models) or use the **Library** panel docked beside the **Model** tree to drag-and-drop signal blocks, forces, and mechanism elements onto the Diagram.

---

## 3. Workspace Layout

`msim-editor` uses a dark, high-contrast engineering theme (accent `#2B74D6`) arranged in a dockable three-column workspace that adapts smoothly across window sizes (1280×720, 1600×900, 1920×1080) and UI scales.

![Default msim-editor layout showing menus, single-row toolbar, Model tree, Viewport, Properties, Timeline, bottom dock Console, and Status Bar](../assets/images/gui/window.png)

### Menu Bar

| Menu | Key Actions |
|---|---|
| **File** | New (`Ctrl+N`), New from template, Open (`Ctrl+O`), Open example..., Recent (10), Save (`Ctrl+S`), Save as (`Ctrl+Shift+S`), Compile (`.msimb`), **Export...** (focuses the docked **Export** tab for standalone programs, C/C++ libraries, or `.msimpak` packs), Save/Load results (`.msimres`), Quit (`Ctrl+Q`). |
| **Edit** | Undo (`Ctrl+Z`), Redo (`Ctrl+Y` / `Ctrl+Shift+Z`), Rename (`F2`), Duplicate (`Ctrl+D`), Delete (`Del`), Select nothing, **Preferences** (Interface size `0.75..2.0`, Graphics), Command Palette (`Ctrl+Shift+P`). |
| **View** | Show/hide individual panels (including **View > Export**), **Reset layout**, Mechanism display modes (`Meshes`, `Shapes`, `Wires`, `Shapes and wires`), Overlays (`Colliders`, `Contacts`, etc.). |
| **Model** | Add entity, jump to `Settings` / `Solver` / `Parameters`, **Validate**, Arrange diagram (auto-layout). |
| **Simulate** | Start, Run/Pause (`F5`), Step (`F10`), Reset (`Ctrl+Shift+F5`), Stop (`Shift+F5`), **Infinite Play**, **Record Results**. |
| **Results** | New plot, Play recording, Spectrum, Sensors table, Clear results. |
| **Help** | Keyboard shortcuts reference, About. |

### Responsive Main Toolbar

The 40 px main toolbar stays on a single horizontal row at every interface scale (`0.75` to `2.0`). From left to right it contains:

1. **Document:** New, Open, Save.
2. **History:** Undo, Redo.
3. **Viewport Tools:** Select (`Q`), Move (`W`), Rotate (`E`), Scale (`R`), World/Local axes (`L`), Snap (`Shift+S`).
4. **Simulation Controls:** Play/Pause (`F5`), Step (`F10`), Stop (`Shift+F5`), Reset (`Ctrl+Shift+F5`), **Infinite Play** (`run/infinite`, infinity icon — runs continuously past `end_time`), **Record** (`run/record`, circle-dot icon — toggles time-history recording with three visual states: **red** when recording is active, **amber** when auto-paused because the buffer filled in infinite mode, and **muted** when recording is off), and real-time Speed multiplier.
5. **Status Chip:** Shows `Ready`, `Model has errors` (clickable to open the full issues list and jump to offending entities), `Running`, `Paused`, `Playback`, `Finished`, or `Failed`. If you edit the model after a run, a `Results out of date` indicator appears beside it.
6. **Command Palette (`Ctrl+Shift+P`):** Fuzzy search for every command in the editor.

When the window narrows, groups fold cleanly into the trailing overflow (`...`) menu in a deterministic order (**Command Palette → Viewport Tools → Undo/Redo → File → Reset/Infinite/Record/Speed**). **Play/Pause**, **Step**, **Stop**, and the **Status Chip** remain pinned on the bar so simulation controls never jump around during a run.

### Three-Column Dock Space & All 19 Panels (+ Scope Tabs)

You can rearrange, split, float, or tab any panel freely, and restore the factory arrangement anytime via **View > Reset layout**.

| # | Panel Title (`PanelId`) | Default Location | Default Open | Primary Role |
|---|---|---|---|---|
| 1 | **Model** (`hierarchy`) | Left column (19%) | Yes | Document rows (`Settings`, `Solver`, `Parameters`), standalone `Ground`, and virtual folders (`Bodies`, `Joints`, `Forces`, `Drivers`, `Sensors`, `Signals`, `Scripts`, `Scene`, `Diagram groups`). Search (`Ctrl+F`), multi-select, drag reorder/re-parent, inline rename (`F2`), validation & group badges. |
| 2 | **Library** (`library`) | Tabbed with Model | Yes | Searchable 9-category palette (`Control & Dynamics`, `Discrete & Delay`, `Sources`, `Math`, `Nonlinear & Routing`, `Scripting`, `Outputs`, `Forces`, `Mechanism`) with double-click or drag-and-drop onto the Diagram. |
| 3 | **Export** (`export`) | Tabbed with Model & Library | Yes | Docked 3-target exporter (**Program**, **C/C++**, **Pack**) with 5 collapsible sections, sticky pre-flight scene summary, and in-app path picker; focus anytime via **File > Export...** or **View > Export**. |
| 4 | **Viewport** (`viewport`) | Center top | Yes | Real-time Vulkan PBR 3D viewport, picking, gizmos, overlays, mechanism modes, collider/contact visuals, trails, Gravity HUD, and live simulation/playback display. |
| 5 | **Diagram** (`nodes`) | Tab behind Viewport | Yes | Interactive physical & signal connection graph with drag-to-connect, ground symbols, folded signal ports, vector links, custom sink symbols, auto-layout, and collapsible Groups (`Ctrl+G`). |
| 6 | **Matrices** (`jacobian`) | Tab behind Viewport | Yes | Inspects 6 computational tables (`Jacobian (Cq)`, `Mass Matrix (M)`, `System Matrix (A)`, `Forces (Q)`, `Constraint RHS`, `System RHS & Sol`), heatmaps, SVD/rank diagnostics, multi-cell plotting, and CSV export. |
| 7 | **States** (`states`) | Tab behind Viewport | Yes | Simulation pose snapshot manager (up to 64 snapshots + `Model definition`), pose/velocity editor, live assembly check, 3D thumbnails, and `.msimstate` import/export. |
| 8 | **Timeline** (`timeline`) | Center middle (32 px) | Yes | Playback transport (first, step back, play/pause, step forward, last, stop), scrub bar, sample/time readout, speed, loop, and POI trail toggle. |
| 9 | **Properties** (`inspector`) | Right column (24%) | Yes | Reflection-driven inspector for selected entities (including multi-select editing) and document pages (`Settings`, `Solver`, `Parameters`). |
| 10 | **Console** (`console`) | Bottom dock (36%) | Yes | Filterable log viewer + interactive JSON command prompt (`<command> <json>`) with 64-line history. |
| 11–14 | **Plot 1..4** (`plot1`..`plot4`) | Bottom dock | Plot 1 only | Up to 4 independent ImPlot panels supporting time-series, phase portraits, `{signal}` expressions, hold curves, cursor readout, CSV and PNG export. |
| 15 | **Spectrum** (`spectrum`) | Bottom dock | Yes | Single-sided amplitude & phase FFT over any signal/expression and time window, with 5 windowing functions. |
| 16 | **Sensors** (`points`) | Bottom dock | Yes | Live kinematics table (position, velocity, acceleration) for all `PointOfInterest` entities + CSV export. |
| 17 | **History** (`history`) | Bottom dock | Yes | Interactive undo/redo stack (up to 256 steps / 64 MiB); click any entry to jump directly to that state. |
| 18 | **Assets** (`assets`) | Bottom dock | Yes | Project directory browser grouped by type (glTF, images, HDRI, Lua scripts); import, hot-reload, and drag-and-drop onto Viewport, Model tree, or Properties. |
| 19 | **Graphics** (`graphics`) | Floating (`Edit > Preferences > Graphics`) | No | Graphics quality presets (`low`, `medium`, `high`, `ultra`) and individual overrides for shadows, AO, anti-aliasing, resolution scale, frame cap, and VSync. |
| + | **Scope: `<name>`** (`scope1`..`scope8`) | Bottom dock (after Plots) | On demand | Up to 8 live rolling-window plot tabs opened from `scope` signal blocks (backed by a live 2048-sample `ScopeRing` even when recording is off). |

![The Model tree '+' create menu displaying planar entity and joint creation options](../assets/images/gui/hierarchy-create.png)

![The Properties panel displaying grouped fields, labels, and consistent unit suffixes for a prismatic joint](../assets/images/gui/inspector.png)

### Status Bar

The 24 px bar along the bottom edge summarizes session state at a glance:

- **Document name** (marked with an indicator when unsaved modifications exist).
- **Selection count**.
- **Pre-run DOF / Validation summary** (before a run) or **active simulation time & step** (`step <N> / <total>` in finite mode, or `step <N> (inf)` when **Infinite Play** is active) or **failure reason** (if a run failed).
- **Recording indicator** (shown during an active run whenever recording is off): an amber **`Rec full`** chip if recording auto-paused when the memory buffer filled in infinite mode, or neutral **`No rec`** when recording is toggled off.
- **Last UI command error** (if any).
- **Frame time** in milliseconds.

---

## 4. Preferences & Persistence

Editor preferences are stored outside your model files in `%APPDATA%\msim-editor` on Windows and `$XDG_CONFIG_HOME/msim-editor` (or `~/.config/msim-editor`) on Linux as `preferences.json` and `layout.ini`. You can override the directory with `--config-dir DIR` or `MSE_CONFIG_DIR`, or disable config I/O with `--no-config`.

- **Interface Size:** Choose **Edit > Preferences > Interface size** (scale `0.75` to `2.0`), or adjust font size via Console command `ui.set_options {"font_size": 18}` (`10` to `32`, default `14`).
- **Graphics Quality:** Choose **Edit > Preferences > Graphics** to switch presets (`low`, `medium`, `high`, `ultra`) or tune shadows, SSAO, FXAA/MSAA, resolution scale, frame cap, and VSync (see [Visuals, Assets & Rendering](visuals-and-rendering.md)).
- **Recent Files & Layout:** Automatically remembered across sessions; use **View > Reset layout** if a panel is ever misplaced.

---

## 5. 3D Viewport Controls & Gizmos

### Camera Navigation & Shortcuts

| Action | Mouse / Keyboard Shortcut |
|---|---|
| Select entity / drag gizmo | **Left-click** / **Left-drag** on gizmo handle |
| Orbit camera around target | **Right-drag** or **`Alt` + Left-drag** |
| Pan camera | **Middle-drag** |
| Zoom in / out | **Mouse Wheel** |
| Frame selected entity (or whole scene) | **`F`** |
| Snap to Front (XY), Right (YZ), Top (XZ) | **`1`**, **`3`**, **`7`** (hold **`Ctrl`** for opposite view) |
| Toggle Perspective / Orthographic | **`5`** |

### Transform Gizmos

Transform gizmos operate in double precision and automatically hide during active simulation, playback, or pose state preview so you never accidentally edit a live playback pose:

- **`Q`** — Select tool (no gizmo).
- **`W`** — **Translate** gizmo (axis arrows & planar handles).
- **`E`** — **Rotate** gizmo (axis rings).
- **`R`** — **Scale** gizmo.
- **`L`** — Toggle **World** vs. **Local** coordinate axes.
- **`Shift+S`** — Toggle **Snap** (defaults: `0.1` length units, `15°` rotation, `0.1` scale).

### Floating Viewport Toolbar, Overlays & Gravity HUD

At the top-left of the Viewport sits a compact floating toolbar controlling:

- **View:** Preset axis views (`XY`, `YZ`, `XZ`), projection toggle, and Focus.
- **Mechanism Display Mode:**
  - **Meshes** *(default)* — Draws full glTF/primitive `Mesh` components on bodies that have them, falling back to lit simplified shapes for meshless bodies and mechanism elements (optional translucent overlay via `mesh_shapes_opacity`).
  - **Shapes** — Suppresses body meshes and renders every body, joint, spring-damper, and sensor as clean, shaded, shadow-casting geometric shapes.
  - **Wires** — Lightweight stick-and-glyph wireframe view showing center-of-mass links, joint axes, and spring coils.
  - **Shapes and wires (`Both`)** — Renders simplified shapes and wireframe glyphs together.
  - *Assembly hint:* When a joint is not yet assembled (its two attachment points do not coincide at $t=0$), the viewport draws a **red line** highlighting the separation gap.
- **Overlays:** Toggle `Grid`, `Axes`, `Glyphs`, `Scene glyphs` (lights/cameras), `Links`, `Outline`, `Gizmo`, `Colliders`, `Contacts`, and `Trails` (`2..5000` samples, default `200`).
- **Debug Views:** Inspect `Final`, `Ambient Occlusion`, `Normals`, `Shadow Cascades`, or `Entity IDs`.

In the top-right corner, **status chips** clarify whether the viewport is showing the editable document, a live simulation, a recorded playback, or a Pose State preview. In the bottom-right corner, the **Gravity HUD** draws a camera-projected arrow showing the active world gravity direction (or a dot/`×` when gravity points out of or into the screen); clicking the Gravity HUD selects the active `Gravity` force entity (or `Settings` if using default gravity).

---

**Next:** Learn how to assemble bodies, attachment points, joints, and motion drivers in [Modeling Basics](modeling-basics.md).
