# Quick Reference: CLI Flags, Components, File Formats & Tutorials

This chapter collects every command-line option, exit status, ECS component, file format, and built-in end-to-end tutorial in one concise reference.

---

## 1. Command-Line Interface Reference

### `msim-editor` Flags

| Flag | Default / Values | Description |
|---|---|---|
| `--open FILE` | — | Open a model (`.msim`, `.msimb`) or import a glTF (`.gltf`, `.glb`) into an empty document. |
| `--headless` | `false` | Run without a window (offscreen rendering); requires `--frames`, `--stdio`, `--listen`, `--mcp`, or `--script`. |
| `--frames N` | `0` | Exit after rendering `N` frames (`0` = until closed). With `--stdio`/`--script`, draws `N` frames afterward. |
| `--screenshot FILE` | — | Save the last rendered frame as PNG (requires `--frames`). |
| `--width N`, `--height N` | `1600`, `900` | Window or offscreen frame dimensions in pixels. |
| `--stdio` | `false` | Serve newline-delimited JSON-RPC 2.0 on `stdin`/`stdout` (mutually exclusive with `--mcp` and `--script`). |
| `--listen PATH` | — | Serve JSON-RPC 2.0 on a Unix domain socket (`default` = per-user socket); combinable with `--stdio`/`--mcp` and windowed mode. |
| `--mcp` | `false` | Serve Model Context Protocol (`2025-06-18`) on `stdin`/`stdout`. |
| `--mcp-all-tools` | `false` | Expose every command as its own MCP tool instead of the compact 18-tool set (requires `--mcp`). |
| `--sandbox-dir DIR` | — | Restrict all command file paths and scene asset/script reads (symlinks resolved) to `DIR`. |
| `--script FILE [-- ARGS]` | — | Run a Lua editor automation script headlessly and exit (`editor.args()` receives `ARGS`). |
| `--script-instructions N` | `1,000,000,000` | Instruction budget for `--script` (minimum `1000`). |
| `--script-seconds S` | `600` | Wall-clock time limit for `--script` (`1..3600`). |
| `--uuid-seed N` | `0` (random) | Seed UUID generation for reproducible IDs and byte-identical saved files. |
| `--fixed-log-clock` | `false` | Deterministic log timestamps (line index in ms) for reproducible screenshots. |
| `--print-docs NAME` | — | Print generated Markdown reference (`commands`, `components`, or `lua-api`) and exit. |
| `--config-dir DIR` | `$MSE_CONFIG_DIR` / XDG | Override preferences directory (`preferences.json`, `layout.ini`). Headless uses none unless specified. |
| `--no-config` | `false` | Disable reading and writing user preferences. |
| `--validation` | `false` | Request Vulkan validation layer (`MSE_VK_VALIDATION=0|1` overrides). |
| `--version`, `--help` | — | Print version (`msim-editor 0.1.0 (msim-core v0.7.1)`) or usage and exit. |

**`msim-editor` Exit Codes:** `0` success, `1` failure (device/frame/screenshot/script), `2` invalid CLI usage, `3` Vulkan validation error (with `--validation`).

---

### `msim-runtime` (and Exported Program) Flags

| Flag | Default / Values | Description |
|---|---|---|
| `[FILE]` / `--pack FILE` | appended pack | Play an explicit `.msimpak` or another exported program's pack (refused if binary already has an appended pack). |
| `--headless` | `false` | Offscreen rendering at fixed $1/60\,\text{s}$ frame step (requires `--frames`, `--verify`, `--info`, or `--licenses`). |
| `--frames N` | `0` (max `10,000,000`) | Stop after `N` frames. |
| `--screenshot FILE` | — | Save last frame as PNG (requires `--frames`). |
| `--verify` | `false` | Headless, GPU-free simulation to `end_time`; prints state, steps, time, samples, contacts, and `results_sha256`. Always forces `loop=off`, `infinite=off`, `record=on`, and `allow_external_outputs=off`. |
| `--save-results FILE` | — | With `--verify`, save full `.msimres` recording. |
| `--verify-seconds S` | `3600` (max `604800`) | Wall-clock timeout for `--verify`. |
| `--width N`, `--height N` | pack's size (`16..16384`) | Override window or offscreen dimensions. |
| `--hud` / `--no-hud` | pack's setting | Show or hide the top-left status HUD on startup (mutually exclusive). |
| `--window` / `--no-window` | pack's `visualization` | Force 3D visualization window or headless real-time console runner (zero GPU/window, `SIGINT`/`SIGTERM` shutdown; mutually exclusive). |
| `--controls` / `--no-controls` | pack's `controls` | Show or hide the interactive bottom playback controls HUD (mutually exclusive). |
| `--loop` / `--no-loop` | pack's `loop` | Auto-restart at `end_time` or stop at `end_time` (mutually exclusive; always off with `--verify`). |
| `--infinite` / `--no-infinite` | pack's `infinite` | Run continuously past `end_time` or stop at `end_time` (mutually exclusive; always off with `--verify`). |
| `--record` / `--no-record` | pack's `record` | Record frames/contacts or run with $O(1)$ memory while physics, blocks, and external outputs keep running (mutually exclusive; always on with `--verify`). |
| `--fullscreen` | pack's `fullscreen` | Open borderless fullscreen on the primary monitor. |
| `--no-vsync` | pack's `vsync` & quality | Disable vertical sync. |
| `--paused` | pack's `start_paused` | Start windowed playback paused at $t = 0$. |
| `--speed X` | pack's `speed` (`0.001..1000.0`) | Override real-time playback speed factor at start. |
| `--steps N` | `0` | Headless: advance `N` simulation steps before frame 0 (starts paused). |
| `--camera yaw,pitch,dist,tx,ty,tz[,fov][,orthographic\|perspective]` | pack / auto | Override free orbit camera (matches `view.get`). |
| `--mechanism MODE` | pack's setting | `auto`, `off`, `meshes`, `shapes`, `wires`, `both` (legacy `on` = `wires`). |
| `--quality PRESET` | pack's setting | `low`, `medium`, `high`, `ultra`. |
| `--inject FILE` | — | Deterministic headless input script (`<frame> key_down/key_up/mouse_move/mouse_down/mouse_up/scroll ...`; max 1 MiB, 100k lines). |
| `--stats FILE` | — | Write headless timing statistics JSON. |
| `--allow-external-outputs` / `--no-external-outputs` | pack's setting (default off) | Enable or disable File/Socket/MQTT/ROS 2 output sinks (mutually exclusive; always off with `--verify`). |
| `--info` | `false` | Print pack manifest/entries and verify every CRC-32 without GPU. |
| `--licenses`, `--version`, `--help`, `--validation` | — | Print third-party notices, version (`msim-runtime 0.1.0 (msim-core v0.7.1)`), help, or enable Vulkan validation. |

**`msim-runtime` Exit Codes:** `0` ok, `1` run/frame/write/validation failure, `2` usage, `3` missing pack/file, `4` truncated pack, `5` corrupt/bad checksum, `6` unsupported pack version, `7` not a pack, `8` limit exceeded, `9` I/O error.

---

### `msimctl` Subcommands & Options

- **Subcommands:** `call <method> [JSON | key=value ...]`, `list [group]`, `describe <method>`, `batch <file.jsonl | ->`, `describe-scene`, `describe-results [object]`, `screenshot <target> <file>`, `wait-for-run`, `events [--after N] [--kinds a,b] [--follow]`, `docs [name]`, `serve [editor options]`, `wait-ready`, `stop`.
- **Options:** `--socket PATH` (default `$MSIMCTL_SOCKET` or per-user socket), `--timeout SECONDS` (default `60`), `--json`, `--keep-going` (for `batch`), `--max-width N` (for `screenshot`), `--editor PATH` (for `serve`; default `$MSIM_EDITOR` or sibling binary), `--version`, `--help`.
- **Exit Codes:** `0` ok, `1` editor command error / run failed, `2` wrong CLI usage, `3` connection failure, `4` timeout.

---

## 2. All 22 ECS Components & `SimSettings`

Every entity in `msim-gui` carries the 4 core components (`Id`, `Name`, `Hierarchy`, `Transform`) plus any combination of rendering, multibody, control, and scripting components.

| # | Component | Inspector Title | Category | Key Purpose |
|---|---|---|---|---|
| 1 | `Id` | Identity | Core *(always)* | Immutable UUID (`uuid`) used by all entity references. |
| 2 | `Name` | Name | Core *(always)* | Display name (`name`, $\le 256$ bytes). |
| 3 | `Hierarchy` | Identity | Core *(always)* | Parent entity link (`parent`). |
| 4 | `Transform` | Transform | Core *(always)* | Local `position`, quaternion `rotation` `[w,x,y,z]`, and `scale`. |
| 5 | `Mesh` | Mesh | Rendering | glTF (`.gltf`/`.glb`) or `primitive:*` mesh, `submesh`, `visible`. |
| 6 | `Material` | Material | Rendering | glTF metallic-roughness PBR properties, transparency, and 5 texture maps. |
| 7 | `Light` | Light | Rendering | `directional`, `point`, or `spot` light with shadows and soft-shadow source size. |
| 8 | `Camera` | Camera | Rendering | `perspective` or `orthographic` scene camera (`primary` flag). |
| 9 | `Environment` | Environment | Rendering | HDRI panorama IBL, exposure, ACES/AgX tonemapper, SSAO, directional `shadow_distance`. |
| 10 | `Visual` | Shape | Rendering | Simplified mechanism shape override (`auto`/`custom`/`hidden`, color, thickness, opacity). |
| 11 | `NodeLayout` | Diagram position | Editor | Manual Diagram coordinates (`x`, `y`, `placed`), `exposed` field pins, and visible `ports`. |
| 12 | `Body` | Body | Multibody | Rigid body (`ground`, `mass`, `inertia`, initial velocities, loads, `gravity`, planar `angle`). |
| 13 | `Joint` | Joint | Multibody | Kinematic constraint (`revolute`, `prismatic`, `fixed`, `spherical`, `cylindrical`, `distance`, `universal`). |
| 14 | `AttachmentPoint` | Attachment point | Multibody | Named local anchor on a body with joint `axis` vector. |
| 15 | `Driver` | Driver | Multibody | Symbolic time-varying coordinate motion prescription $f(t)$ (`x`, `y`, `z`, `phi`, `e1`, `e2`, `e3`). |
| 16 | `SpringDamper` | Spring-damper | Multibody | Point-to-point linear spring, damper, and actuator (`run`-bindable). |
| 17 | `Force` | Force | Multibody | 7 force types (`gravity`, `applied_force`, `applied_torque`, `torsional_spring_damper`, `bushing`, `drag`, `friction`). |
| 18 | `PointOfInterest` | Sensor | Multibody | Body-fixed kinematic sensor reporting position, velocity, acceleration, and 3D trails. |
| 19 | `Collider` | Collider | Physics | Collision shape (7 shapes), layer/mask filtering, sensor (`none`) or `penalty` response. |
| 20 | `Bindings` | Bound fields | Parameters | Maps `"<Component>.<field>[.<x\|y\|z>]"` to document parameter names. |
| 21 | `Script` | Script | Scripting | Sandboxed Lua 5.4 lifecycle script (`asset`, `fields`, `enabled`). |
| 22 | `Block` | Signal block | Control | Signal processing, closed-loop control, and external I/O output block (all **37** `BlockKind` values, including `file_output`, `socket_output`, `mqtt_output`, `ros2_output` with **22** `"Output"` fields). |
| — | **`SimSettings`** | Settings / Solver / Parameters | Document-level | `dimension`, `analysis`, `step_size`, `end_time`, Baumgarte `stabilization`/`alpha`/`beta`, `kinematic_tolerance`, `gravity`, unit labels, `angle_display`, and `parameters`. |

---

## 3. File Formats Quick Reference

| Extension | Format | Versions & Bounds | Purpose & Determinism Guarantee |
|---|---|---|---|
| **`.msim`** | Deterministic JSON text | Format 1 (max 64 MiB, 1M entities) | Human-readable, Git-friendly scene document (`SimSettings`, entities in scene order, optional `states`, optional `editor` data). Save → load → save is byte-identical. |
| **`.msimb`** | Binary compiled model | Format 1 (CRC-32 header + payload) | Compact, integrity-checked binary mirror of `.msim` (**File > Compile...**). |
| **`.msimres`** | Binary results recording | v1 (base), v2 (+contacts), v3 (+blocks), v4 (+vectors) | Full self-contained simulation recording with per-section CRC-32. `results.checksum` and `msim-runtime --verify` hash these exact bytes (SHA-256). |
| **`.msimpak`** | Binary runtime pack | Pack v1 (CRC-32 per entry, max 65,536 entries) | Cooked `.msimb` (no editor data) + `.msimpak/info.json` (`PackInfo` including 11 optional fields: `visualization`, `controls`, `loop`, `start_paused`, `speed`, `allow_external_outputs`, `allow_camera_control`, `fullscreen`, `vsync`, `infinite`, `record`) + notices + referenced project assets. Deterministic SHA-256 regardless of project path. |
| **Exported Program** | `msim-runtime` + `.msimpak` + 32-byte `MSIMEXE\0` trailer | Trailer v1 | Self-contained executable written alongside `<name>.manifest.json` and `<name>.NOTICES.txt`. |
| **C/C++ Library Bundle** | Directory + `manifest.json` (`msim-library-export`) | Format `msim-library-export` v1 | Generated by `export.library`: typed `<id>_model.h`/`.hpp`, embedded or external `.msimpak`, bundled `msim_sdk` headers/shared library, `CMakeLists.txt` (`msim::sdk`, `msim::<id>`), runnable C/C++ examples, `README.md`, `THIRD-PARTY-NOTICES.txt`, and `manifest.json`. |
| **`.msimstate`** | Standalone JSON snapshot | Format 1 (max 16 MiB) | Portable pose + velocity snapshot exported/imported via the **States** panel (`state.export` / `state.import`). |
| **`.csv`** | Comma-separated text | — (max 256 MiB) | Export-only tabular output from Plots, Sensors, Matrices, `file_output`, or `results.export_csv` for external tools (Python, MATLAB, Excel). |

---

## 4. Workspace Panels & Key Automation Commands

- **19 Dockable Panels (+ Scope Tabs):** `hierarchy` (Model), `library` (Library), `export` (Export — docked in the left column alongside Model & Library; opened via **File > Export...** or **View > Export**), `viewport`, `nodes` (Diagram), `jacobian` (Matrices), `states`, `timeline`, `inspector` (Properties), `console`, `plot1`..`plot4`, `spectrum`, `points` (Sensors), `history`, `assets`, and `graphics` — plus up to 8 live `scope1`..`scope8` tabs backed by 2048-sample `ScopeRing` buffers.
- **Selected Automation Commands (190 total JSON-RPC commands; run `msim-editor --print-docs commands` for the full list):**
  - **`sim.set_options`:** Sets or queries `infinite` and `record` (both as session defaults before start and live mid-run), returning `{"infinite", "recording", "recording_full"}`.
  - **`sim.start` / `sim.run` / `sim.status`:** Accept optional `infinite`, `record`, and `external_outputs` (`false` runs hermetic dry-runs with zero disk/socket I/O while reporting exact wire bytes); `sim.status` returns `infinite`, `recording`, `recording_full`, and the live `"outputs"` array (`name`, `kind`, `enabled`, `connected`, `target`, `format`, `channels`, `sent`, `bytes`, `dropped`, `last_error`).
  - **`export.library`:** Exports a portable C99/C++17+ library + CMake project (`path`, `identifier`, `linkage`, `cxx_standard`, `embed_pack`, `generate_cmake`, `generate_cpp_wrapper`, `generate_example`, `bundle_sdk`, `sdk_dir`, plus all `ExportOptions` / `PackInfo` fields).

---

## 5. Built-in End-to-End Tutorials & Learning Path

The `msim-gui` repository includes **8 end-to-end tested walkthrough tutorials** under `msim-gui/docs/tutorials/`. Follow them in this recommended progression:

| Step | Tutorial (`msim-gui/docs/tutorials/`) | What You Build & Learn |
|---|---|---|
| **1** | `planar-slider-crank.md` | Planar dynamic slider-crank (`omega = 2*pi`, 400 steps, 0 DOF), symbolic driver `omega*t`, X–Y phase portrait (`slider.position.x` vs. `crank.position.phi`), analytical expression overlay, cursor readout, CSV export. |
| **2** | `spatial-pendulum.md` | 3D conical pendulum on a `spherical` joint (3 DOF, $30^\circ$ cone, $\Omega = \sqrt{g/(L\cos\theta)}$), body-local angular velocity, quaternion/Euler display, energy balance drift $< 10^{-10}$, XZ top view. |
| **3** | `spring-damper-frequency.md` | Planar mass-spring-damper on a `prismatic` rail (1 DOF, $m=2, k=800, c=2$), 10 s run at 1 ms step, Hann-windowed FFT peak verification ($f_n = 3.183\,\text{Hz}$), energy dissipation check. |
| **4** | `contact-script.md` | Spatial bouncing ball on a static `plane` collider with `penalty` response ($k=20000$ in series), `bounce_logger.lua` using `on_collision_begin`/`on_collision_end` to count bounces and update a parameter, collider/contact overlays. |
| **5** | `pendulum-blocks.md` | Zero-code PD + gravity-compensation pendulum controller built entirely from signal blocks (`constant`, `sum`, `gain`, `expression`, `actuator` on `torque_z`, `scope`), folded signal ports, compact symbols, bit-for-bit match against Lua. |
| **6** | `vector-groups.md` | Double pendulum wired with vector signal ports (`upper.position` width 3 $\to$ `gain`), element extraction (`out[3]`), `combine` block, collapsible Diagram **Groups**, and `.msimres` v4 recording. |
| **7** | `shapes-graphics.md` | Double pendulum showcasing `Visual` overrides (thickened bar, custom red box, hidden element), `shapes` vs. `wires` display modes, Graphics quality presets (`low` $\to$ custom MSAA 4× $\to$ `high`), and exporting with `ultra` quality. |
| **8** | `coming-from-motionsim.md` | Side-by-side migration guide from legacy MATLAB MotionSim to `msim-editor`, documenting menu mappings and intentional engineering fixes (mmgs gravity `9810`, UUID references, along-line actuator force, corrected 2D point velocity $\boldsymbol{\omega}\times\mathbf{r}$, coherent-gain single-sided FFT, kinematic inverse-dynamics masses). |

### Continue to the 43-Example Library

Ready to inspect concrete models across mechanisms, joints, forces, motion drivers, controllers, and diagrams? Explore the full **[43-Example Library Catalog](examples/index.md)**.
