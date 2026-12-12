# Editor Session, Commands, Node Graph, Agent Protocol & Standalone Runtime

Above `mse_engine`, `msim-gui` bifurcates into two mutually isolated application tiers:

1. **The Authoring & Automation Suite (`mse_editorlib` / `msim-editor` + `mse_protocol` + `msimctl`):** Command-driven document editing, undo/redo, **19** dockable panels, a custom double-precision Node Graph, interactive plots/FFT/matrix inspection, JSON-RPC 2.0 + MCP `2025-06-18` automation, and pack/executable/C/C++ library export.
2. **The Standalone Runtime & Embeddable SDK (`mse_runtimelib` / `msim-runtime` + `msim_sdk`):** A lean, editor-free executable and C99/C++17+ shared library that load `.msimpak` archives—standalone, appended to the executable, or embedded in memory—and execute simulations bit-for-bit identically to the editor.

---

## 1. `EditorSession`, `CommandRegistry` & `UndoStack` (`msim-gui/editor/include/mse/editor/`)

All editor logic compiles into the static library `mse_editorlib` (`namespace mse::editor`), making the entire editor testable in-process; `msim-editor` (`editor/app/main.cpp`) is a thin wrapper calling `editorMain()`.

### 1.1 `EditorSession` (`session.h`)

`EditorSession` is the single root owner of editor state:

- **Document & Assets:** Active `Scene`, document filesystem path, `AssetRegistry`, selection set + `SelectionSerial`, cached `BlockWidths`, and `UndoStack`.
- **Simulation & Results:** Active `SimRunner`, `ScriptRun`, `ScriptCache`, session run defaults (`mSimInfinite = false`, `mSimRecord = true`, reset on `ReplaceScene()`), latest `SimRecording`, `ResultsCache`, `PlaybackState` (with isolated playback scene clone), and `ColliderOverlay`.
- **Analysis & UI State:** 4 `PlotDefinition`s, `SpectrumSettings`, `UiState`, `FrameHost*`, sandbox root directory (`--sandbox-dir`), config directory, and `EventLog`.

### 1.2 Strict Command-Only Mutation Rule (`commandregistry.h`)

**Every state mutation—whether initiated by a mouse click, inspector widget, gizmo drag, Lua `editor.exec` script, `msimctl`, JSON-RPC client, or MCP agent—passes through `CommandRegistry`.**

- **190 Registered Commands (`<group>.<verb>`):** Organized across `command`, `entity`, `point`, `hierarchy`, `component`, `field`, `selection`, `body`, `settings`, `scene`, `expression`, `asset`, `sim`, `results`, `analysis`, `node`, `playback`, `plot`, `scope`, `spectrum`, `points`, `jacobian`, `state`, `physics`, `script`, `agent`, `events`, `file`, `template`, `export`, `edit`, `app`, `ui`, and `view`.
- **Notable Runtime, Streaming & SDK Commands:**
  - `sim.set_options` (`CommandEffect::SESSION`): Accepts optional `infinite` and `record` booleans, updating `EditorSession` defaults and—when a run is active—live-toggling `SimRunner::SetInfinite()` / `SetRecording()`. Calling with `{}` queries the current `{infinite, recording, recording_full}` state without modifying it.
  - `sim.start` & `sim.run`: Accept optional `infinite` (inherits session default), `record` (inherits session default; `sim.run` in infinite mode still honors `max_steps`/`max_seconds` and returns `"budget_reached": true`), and `external_outputs` (default `true`; `false` performs a hermetic zero-I/O dry-run while preserving exact byte accounting).
  - `sim.status` *(and all status-shaped `sim.*` responses)*: Reports `total_steps` (`0` while infinite play is active), `infinite`, `recording`, `recording_full`, and the live `outputs[]` array (`name`, `kind`, `enabled`, `connected`, `target`, `format`, `channels`, `sent`, `bytes`, `dropped`, `last_error`).
  - `export.library` (`CommandEffect::SESSION`): Cooks the active scene and emits a portable C/C++ wrapper library, typed headers, optional bundled `msim_sdk`, examples, and `CMakeLists.txt` (see [External Output Sinks, Networking & C/C++ `msim_sdk`](external-io-and-sdk.md)).
- **Self-Describing Schema & Effects:** Each `Command` declares JSON Schema `Params` and `Result`, a `CommandEffect` (`READ_ONLY`, `UNDOABLE`, `REPLACES_DOCUMENT`, or `SESSION`), an executable `Example`, and `bool (*Run)(CommandContext&)`.
- **Transactional Pre-Validation & Sandbox Enforcement:** Before invoking `Run`, the dispatcher validates parameters against the JSON Schema and enforces `--sandbox-dir` confinement on every `pathSchema` and `projectPathSchema` (including elements inside arrays). If a multi-edit command fails midway, `CommandRegistry` automatically rolls back all partial `SceneEdit`s and traps any unexpected third-party exception as `INTERNAL_ERROR`.
- **Structured Error Codes:** All callers receive deterministic error codes: `ErrorParse`, `ErrorInvalidRequest`, `ErrorUnknownCommand`, `ErrorInvalidParams`, `ErrorCommandFailed`, `ErrorInternal`, `ErrorUnsavedChanges`, `ErrorNoRun`, `ErrorRunFailed`, `ErrorNoResults`, `ErrorNeedsFrames`, `ErrorFile`, `ErrorOutsideSandbox`, and `ErrorPanelRemoved`.

### 1.3 Primitive-Edit `UndoStack` (`undostack.h`)

Commands never write custom undo/redo handlers; instead, every mutation emits a list of primitive `SceneEdit` records classified into **7 `EditKind`s**:

| `EditKind` | Recorded Mutation |
|---|---|
| `FIELD` | Single reflected component or `SimSettings` field (`Before` / `After` `FieldValue`). |
| `COMPONENT` | Addition or removal of a component on an entity (with serialized component JSON). |
| `ENTITIES` | Creation or destruction of an entity subtree (serialized depth-first via `entityToJson`). |
| `MOVE` | Reparenting or sibling reordering (`ParentBefore`/`ParentAfter`, `IndexBefore`/`IndexAfter`). |
| `SELECTION` | Editor entity selection vector change. |
| `EDITOR_DATA` | Mutation of opaque document editor data (`plots`, `spectrum`, `groups`, `parameter_nodes`). |
| `STATES` | Modification of `SceneStates` snapshots or active start state (`AffectsStartState` flag). |

- **Coalescing & Caps:** Continuous interactions (slider drags, gizmo transforms) attach a `MergeKey` so per-frame commands coalesce into a single undo step (keeping the initial `Before` and latest `After`). History is bounded by `DefaultUndoRecords = 256` steps and `DefaultUndoBytes = 64 MiB`.
- **Three Monotonic Serials:**
  - `StateSerial` increments on every undoable record (including selection).
  - `DocumentSerial` excludes selection changes $\to$ drives the unsaved-changes `*` indicator.
  - `ModelSerial` excludes selection, `EDITOR_DATA`, and non-start `STATES` edits $\to$ drives `AreResultsStale()`.

---

## 2. Pure-View UI Architecture, `ExportPanel`, Toolbar & Interactive Testability

- **`UiState` (`uistate.h`, `uistate.cpp`):** Holds plain ImGui-free state for all **19 `PanelId`s** (`HIERARCHY`, `INSPECTOR`, `VIEWPORT`, `ASSETS`, `CONSOLE`, `HISTORY`, `NODES`, `TIMELINE`, `PLOT_1`..`PLOT_4`, `SPECTRUM`, `POINTS`, `GRAPHICS`, `JACOBIAN`, `STATES`, `LIBRARY`, and **`EXPORT`** at index `18`), up to `MaxScopeTabs = 8` open live Scope windows (`OpenScopes`), `EditorCamera`, `GizmoSettings`, `ViewportOverlays`, `DebugView`, `RenderQuality`, `RotationDisplay`, `InspectedItem`, `FontSize`, `UiScale`, `NodeEditorView`, `JacobianView`, `StatePanelView`, `RecentFiles` (max 10), and the previous frame's named `UiItem` geometry list (`MaxUiItems = 4096`). Preferences persist to `<config>/preferences.json` and `layout.ini` (`LayoutVersion = 2`).
- **`EditorHost` (`editorhost.h`) & `FrameHost` (`framehost.h`):** Runs on a single main thread, interleaving `Application` presentation frames with incoming RPC/MCP command requests. In headless mode, Vulkan device creation is deferred lazily until a command explicitly requires rendered frames (`ui.frames`, `ui.click`, `agent.screenshot`, `view.pick`, capped at 600 frames / 60 s per call).
- **Pure-View `EditorLayer` (`editorlayer.h`):** Panels read session state exclusively through `UiContext` and never mutate the scene during ImGui submission; instead, user interactions queue commands via `UiContext::Run(...)`, which `EditorLayer` flushes sequentially after all panels finish drawing (`Flush()`). Named `UiContext::Item` bounding boxes expose interactive UI widgets to automated E2E tests and `ui.click` commands. Includes a custom widget kit (`editor/src/ui/`), a double-precision 3D `Gizmo` (`gizmo.h`), and responsive single-row `WindowBars` with overflow menus (`windowbars.cpp`).

### 2.1 Docked Export Tab (`PanelId::EXPORT` & `ExportPanel`)

**Source:** `msim-gui/editor/src/exportpanel.cpp`, `editor/src/panels.h`, `editor/src/editorlayer.cpp`

`PanelId::EXPORT` (`"export"`, `ui::Icon::EXPORT`, `OpenByDefault = true`) docks in the left dock node alongside **Model** (`HIERARCHY`) and **Library** (`LIBRARY`) in tab order `HIERARCHY`, `LIBRARY`, `EXPORT` (with `Model` selected on default layout build). It is focused by **File > Export...**, **View > Export**, or `ui.focus {"panel": "export"}`, and opens the in-app path picker via `FileDialogPurpose::EXPORT_PATH`.

- **Three Target Workflows (`export/target`):**
  1. **Program** (`export.runtime`) — auto-path `<dir>/<name>.exe` (Windows) or `<dir>/<name>` (Linux).
  2. **C/C++** (`export.library`) — auto-path `<dir>/<name>_sdk`.
  3. **Pack** (`export.pack`) — auto-path `<dir>/<name>.msimpak`.
- **Five Collapsible Narrow-Column-Safe Sections:**
  1. **Target & Output** (`export/sec/target`, open): `name`, `path` + `...` browse, `overwrite`, and *(Program only)* optional `runtime_binary`.
  2. **Execution & Real-Time** (`export/sec/execution`, open): `speed` (`1.0`), `start_paused`, `infinite`, `loop` (disabled while `infinite` is enabled), `record` (`true`, with an auto-pause note when paired with `infinite`), and `allow_external_outputs` (`false`).
  3. **Visualization** (`export/sec/visualization`, open): `visualization` (`true`; disabling hides window options for headless real-time execution), `title`, `width`/`height` (`1280` $\times$ `720`), `controls` (**defaults to `true` in `ExportPanel` UI**, contrasting with `ExportOptions::Controls = false` in CLI/JSON-RPC to keep headless/scripted pack defaults backward-compatible), `hud`, `allow_camera_control`, `fullscreen`, `vsync`, `quality` (`low`/`medium`/`high`/`ultra`), and `mechanism`.
  4. **C/C++ & CMake** (`export/sec/library`, open; **C/C++ target only**): `identifier`, `linkage` (`static`/`shared`), `cxx_standard` (`17`/`20`), `embed_pack`, `generate_cmake`, `generate_cpp_wrapper`, `generate_example`, and `bundle_sdk`.
  5. **Advanced** (`export/sec/advanced`, collapsed by default): `script_instructions` (`10000000`), `script_memory_mb` (`64`), extra `include` paths, `allow_missing`, and *(Program only)* `manifest` / `notices`.
- **Sticky Pre-Flight Footer:** Displays live scene counts (`"<N> bodies · <M> blocks · <K> outputs"`), the accent action button (`Export Program` / `Export C/C++ Lib` / `Export Pack`, resetting `overwrite = false` on success), and a wrapped result/error banner.

### 2.2 Infinite Play & Recording Toolbar / Status Bar Controls (`windowbars.cpp`)

`ToolbarGroup::RUN_EXTRA` (alongside `Reset` and `Speed`), the toolbar overflow menu, and the **Simulate** menu expose live run-mode toggles dispatching `sim.set_options`:

- **Infinite Play (`run/infinite`, `Icon::INFINITE_PLAY`):** Toggles continuous execution past `end_time` (`sim.set_options {"infinite": v}`).
- **Record Results (`run/record`, `ui::coloredIconToggle` with `Icon::RECORD`):** Displays three semantic color states: **red** (`ChipErrorBg`/`ChipErrorText`) when actively recording, **amber** (`ChipWarnBg`/`ChipWarnText`) when auto-paused due to a full recording buffer in infinite mode (`recordingFull == true`), and **muted** (`TextSecondary`) when recording is off.
- **Status Bar Indicators:** `run/steps` switches between `"step <N> / <total>"` and `"step <N> (inf)"`; whenever a run is active with recording paused, `run/record_state` shows an amber `"Rec full"` chip (when full) or neutral `"No rec"` text (when manually disabled).

---

## 3. Custom Node Graph, Diagram Groups & Analysis Panels

### 3.1 Custom Node Graph (`nodegraph.h`, `nodepanel.cpp`) & Diagram Groups (`diagramgroups.h`)

`msim-gui` implements its own double-precision Dear ImGui draw-list diagram canvas (zero third-party node-editor dependency):

- **Ports, Compact Blocks & External Output Sink Symbols:** Synthesizes typed ports (`frame`, `point/<name>`, `base`/`follower`, `end_i`/`end_j`, `body`, `target`, `field/<key>`, `value`, `in`/`in/<k>`, `out`/`out[<e>]`, `signal/<prop>[.<var>]`, `signals`), **ground symbols**, **compact block symbols** (`gain`, `bias`, `constant`, `sum`, `product`, `divide`, `abs`, `min`, `max`, `combine`), and **folded sources** (implicit `BlockKind::SOURCE` entities created and pruned atomically on direct entity-to-block wiring). All non-`scope` blocks invoke `drawBlockSymbol()`, rendering dedicated custom vector symbols and tree/inspector icons (`modelkinds.cpp`) for the four external output sinks:
  - **`FILE_OUTPUT` (`Icon::CSV`):** Folded-corner document page + outgoing arrow (`"<FORMAT> -> <filename>"`).
  - **`SOCKET_OUTPUT` (`Icon::WORLD`):** Network node circle + concentric outgoing wave arcs (`"<TCP|UDP> <host>:<port> · <format>"`).
  - **`MQTT_OUTPUT` (`Icon::SIGNALS`):** Broadcast antenna mast + symmetric radiating arcs (`"MQTT <host>:<port> · <topic>"`).
  - **`ROS2_OUTPUT` (`Icon::SOLVER`):** 3 $\times$ 3 ROS dot grid (`"ROS 2 <WS|UDP> <topic> · <schema>"`).
- **Input-Fault Pin Rendering (`nodegraph.cpp`):** When an external output sink encounters a whole-`"inputs"` validation error (such as exceeding `MaxOutputChannels = 64`), every input pin on the node receives fault highlighting (matching `scope`), while `"inputs/<k>"` faults highlight only the offending pin.
- **Deterministic Auto-Layout:**
  - `placeChain`: Breadth-first traversal from ground, 3 barycentre crossing-reduction sweeps, and scoring across 18 block-band candidate layouts by fit zoom, edge crossings, and links passing through nodes.
  - `placeFlow`: Contracts collapsed groups and runs bounded local search (up to 64 nodes / 8 rounds) targeting readable fit zoom $\ge 0.65$.
- **Diagram Groups (`diagramgroups.h`):** Stored in document editor data `groups` (max 256 groups, 4,096 members per group, non-nested); collapsing a group replaces its members with a single node exposing synthesized physical, ground, value-in, and value-out boundary ports.
- **Library Palette (`librarypanel.h`):** Searchable categorized palette emitting `mse-library` drag-and-drop payloads that insert bodies, joints, forces, drivers, sensors, signal blocks (including all 4 external output sinks under **Outputs**), or scripts onto the Diagram in a single atomic `entity.create`.

### 3.2 `ResultsCache`, Playback, `ScopeRing`, Plots, FFT, Matrices & States

- **`ResultsCache` (`playback.h`):** Memoizes `SignalCatalogue`, up to **64** evaluated signal/derived time-series (including virtual matrix signals `jacobian.<r>.<c>` and `matrix.<kind>.<r>.<c>`), POI kinematics, and a 6-slot per-`SimMatrixKind` `JacobianSnapshot` cache; invalidates automatically when the recording pointer or sample count changes.
- **Playback & Binary-Search Time Lookup (`playback.h`, `playback.cpp`):** Layered as a 6th state over `idle`/`finished`/`failed`; poses a cloned scene strictly at recorded discrete sample states (never interpolating quaternions), rendering POI motion trails (2–5,000 samples) and recomputing Jolt collision debug overlays live at the scrubbed timestamp. Because dynamic recording toggles (`Record` OFF $\to$ ON mid-run) produce non-contiguous burst timestamps in `SimRecording`, `sampleAtTime()` in `playback.cpp` performs a tolerance-safe upper-bound binary search (`tol = 1e-9 * max(samplePeriod, 1e-12)`) rather than assuming uniform index spacing; `results.sample` with `"time"` similarly uses lower-bound binary search selecting the nearest timestamp.
- **Live Zero-Alloc `ScopeRing` Fallback (`blockrun.h/.cpp`, `plotpanels.cpp`, `nodepanel.cpp`):** `BlockRun` reserves a 2,048-sample circular `mse::ScopeRing` per `BlockKind::SCOPE` block during `OnPrepare` and pushes every step with **0 heap allocations** even when `Record == false`. Whenever a run is active and recording is off (or empty), both `ScopePanel::Draw` and Diagram `NodeEditorPanel::DrawScopePreview` automatically fall back to `FindScopeRing(scope.Entity)`, caching de-interleaved per-channel buffers keyed by `ring->WriteCount` (up to `MaxScopeTabs = 8` caches in the Diagram) and labeling the scope header `(live)` or `(live, last span)`.
- **Plots & FFT (`plots.h`):** 4 configurable `PlotDefinition`s (up to 16 curves + 8 held curves each, persisted in `editor.plots`), rendered with ImPlot using `decimatePoints`—a pixel-column min/max/first/last decimator preserving exact peak envelopes while capping draw calls at **65,536 points per curve**. Includes snap cursor, CSV/PNG export, up to 8 live `ScopePanel` tabs, and `SpectrumSettings` $\to$ `mse::computeSpectrum`.
- **Matrices (`jacobianpanel.cpp`) & States (`statespanel.cpp`):** Interactive tables for all 6 `SimMatrixKind` matrices + multi-cell `Matrix Signals` plotting, and master-detail pose-state management with lazy bounded GPU preview thumbnails (`MaxStateThumbnails = 16`, $256 \times 144$, at most 1 thumbnail rendered per frame).

---

## 4. Agent Protocol (`mse_protocol`), Transports, MCP Server & `msimctl`

```mermaid
flowchart LR
    subgraph Clients["External Automation Clients"]
        CLI["msimctl CLI<br/>(mse_protocol + mse_corejson only)"]
        AGENT["AI Agent / IDE<br/>(MCP 2025-06-18 or JSON-RPC 2.0)"]
    end

    subgraph Transport["Single-Threaded TransportHub (Main Thread)"]
        SOCK["Unix Domain Socket (--listen)<br/>0600 perms | SO_PEERCRED / Win32 SID<br/>max 8 clients | 16 MiB line | 64 MiB out cap"]
        STDIO["Stdio Stream (--stdio / --mcp)<br/>LineFramer (\\n / \\r\\n)"]
    end

    subgraph Dispatch["Protocol Servers"]
        RPC["RpcServer<br/>JSON-RPC 2.0 (batches <= 1000)"]
        MCP["McpServer<br/>MCP 2025-06-18 (COMPACT 18 / ALL)<br/>msim://scene, docs/*, skills/*"]
    end

    subgraph CoreEditor["Editor Core"]
        REG["CommandRegistry (190 cmds)<br/>JSON Schema + --sandbox-dir + Rollback"]
        SESS["EditorSession + EventLog (4096 ring)"]
    end

    CLI <--> SOCK
    AGENT <--> STDIO
    AGENT <--> SOCK
    SOCK --> RPC
    STDIO --> RPC
    STDIO --> MCP
    RPC --> REG
    MCP --> REG
    REG <--> SESS
```

### 4.1 `mse_protocol` (`msim-gui/protocol/`) & `msimctl`

`mse_protocol` (`namespace mse::protocol`) has zero engine, JSON, or graphics dependencies:

- `lineframer.h` (`LineFramer`): Streaming `\n`/`\r\n` framer that discards oversized lines on the fly without allocating beyond `maxLineBytes`.
- `base64.h`: Base64 codec used for inline PNG payloads in `agent.screenshot`.
- `unixsocket.h`: Cross-platform POSIX + WinSock `AF_UNIX` sockets (`ListenSocket`, `LineClient` with 32 MiB default response cap). Creates listeners with mode `0600`, cleans up stale sockets, and verifies same-user identity via `SO_PEERCRED` (Linux) or Win32 SID checks. Default path: `$XDG_RUNTIME_DIR/msim-editor/editor.sock` (or `/tmp/msim-editor-<uid>/editor.sock`) on POSIX, `%LOCALAPPDATA%\msim-editor\editor.sock` on Windows.
- **`msimctl` (`msimctl/main.cpp`):** Links only `mse_protocol` and `mse_corejson` (no engine, Vulkan, or GLFW). Subcommands: `call`, `list`, `describe`, `batch`, `describe-scene`, `describe-results`, `screenshot`, `wait-for-run`, `events`, `docs`, `serve`, `wait-ready`, and `stop`.

### 4.2 `RpcServer`, `TransportHub`, `EventLog` & `McpServer`

- **`RpcServer` (`rpcserver.h`):** Transport-agnostic JSON-RPC 2.0 dispatcher handling requests, notifications, and batches of up to **1,000** calls.
- **`TransportHub::Pump` (`transport.h`):** Single-threaded non-blocking `poll` multiplexer executed directly on the editor's main loop (serving `--stdio`, `--mcp`, and up to 8 `--listen` Unix socket clients; 16 MiB max line, 64 pending messages/client, 64 MiB write-buffer backpressure). In windowed mode, pumping budgets **8 ms per frame** (guaranteeing at least 1 message processed per frame) so UI responsiveness never stalls.
- **`EventLog` (`eventlog.h`):** Bounded 4,096-entry ring buffer capturing `log`, `run`, `script_error`, and `document` events, consumed incrementally via `events.poll` (`after`, `next`, `more`, `dropped`).
- **`McpServer` (`mcpserver.h`):** Implements Model Context Protocol **`2025-06-18`** (also negotiating `2025-03-26` and `2024-11-05`) over line-delimited JSON-RPC 2.0 stdio (`msim-editor --mcp`):
  - Supported methods: `initialize`, `notifications/initialized`, `ping`, `tools/list`, `tools/call`, `resources/list`, `resources/read`, and `resources/templates/list`.
  - Tool exposure modes: `McpToolMode::COMPACT` (default: **18 tools**, ~15.9 KB schema footprint—`list_commands`, `describe_command`, `call`, `batch` [max 200], `describe_scene`, `describe_results`, `screenshot` [default 1024 px], `run_script`, plus high-frequency command wrappers) or `McpToolMode::ALL` (`--mcp-all-tools`, exposing every command individually).
  - Tool result text is capped at `MaxMcpTextBytes = 256 KiB` (overflowing cleanly into `structuredContent` to protect client context budgets); command failures return tool results with `isError: true` rather than protocol errors.
  - Exposes live `msim://scene` plus embedded documentation and workflow skills (`msim://docs/*`, `msim://skills/*` from `agentdocs.h`).

---

## 5. Exporter (`exporter.h`) & Standalone Runtime (`msim-gui/runtime/`)

### 5.1 Deterministic Export Pipeline (`editor/include/mse/editor/exporter.h`)

1. **`cookPack` (`export.pack`):** Strips `editor` JSON data and `NodeLayoutComponent`s, compiles the scene to `.msimb`, traces every referenced mesh/texture/HDRI via `RecordingFileSource`, statically scans Lua `require` dependency graphs (max 4,096 files, refuses symlinks, flags dynamic `require` calls), synthesizes `.msimpak/info.json` and `.msimpak/notices.txt`, and builds a deterministic `.msimpak` archive. Eleven optional v1 `PackInfo` fields—`visualization`, `controls`, `loop`, `start_paused`, `speed`, `allow_external_outputs`, `allow_camera_control`, `fullscreen`, `vsync`, `infinite`, and `record`—are omitted when equal to legacy defaults so legacy packs remain bit-for-bit SHA-256 identical.
2. **`writeExportedProgram` (`export.runtime`):** Concatenates `[msim-runtime executable][.msimpak bytes][32-byte MSIMEXE\0 trailer]` into a self-contained single-file executable, accompanied by `<name>.manifest.json` (hashes and metadata) and `<name>.NOTICES.txt`.
3. **`exportLibrary` (`export.library`):** Generates a standalone C/C++ wrapper library, typed headers, optional bundled `msim_sdk`, examples, and portable `CMakeLists.txt` (detailed in [External Output Sinks, Networking & C/C++ `msim_sdk`](external-io-and-sdk.md)).

### 5.2 Standalone Runtime (`mse_runtimelib`, `msim-runtime`, `namespace mse::runtime`)

`msim-runtime` links `mse_engine` **only** (zero editor, protocol, ImPlot, or Lucide symbols; stripped Linux GCC 15 Release footprint is ~8.33 MB linking only `libstdc++`, `libm`, `libgcc_s`, and `libc`, loading Vulkan/X11/Wayland dynamically on demand).

- **Pack Discovery Order (`runtimeapp.h`):**
  1. **Appended Pack in Self:** Inspects its own binary (`/proc/self/exe` or Win32 module path) via `findOwnPack` + `getProgramEnd` (detecting truncated self-contained exports);
  2. **Explicit Path:** `--pack FILE` or first positional argument;
  3. **Sidecar Pack:** `<program>.msimpak` next to the executable.
- **`RuntimePlayer` (`player.h/.cpp`) & `PlayerLayer` (`playerlayer.h/.cpp`):** Mounts `PackFileSource` over `PackReader`, validates `.msimpak/info.json`, loads `.msimb`, mounts `AssetRegistry` exclusively on `PackFileSource`, and launches the shared `startScriptedRun` in `ScriptContext::RUNTIME` with the pack's seed, script budgets, and external output options. `PlayerLayer` renders via the exact same `SceneRenderer`, `MechanismShapes`, `MechanismOverlay`, `OrbitCamera`, and `RenderQuality` pipeline as `msim-editor`.
- **Floating Interactive Playback Controls HUD (`##controls`, `playerlayer.cpp`):** Rendered alongside the top-left `##hud` status overlay using pure **`ImDrawList` vector glyphs** (`PLAY`, `PAUSE`, `STEP`, `RESTART`, `LOOP`, `INFINITE_PLAY`, `RECORD`—zero Lucide font or editor dependency). Provides Play/Pause (`Space`), single-step, Restart (`R`), Loop (disabled in infinite mode), Infinite Play toggle ($\infty$), Record toggle (filled red circle when on, hollow when off, `"Recording full - click to retry"` tooltip if full), speed preset cycle (`0.25x`–`4.0x`, `+`/`-`), timeline scrubber, time readout, mechanism mode cycle (`M`), and Fit Camera (`F`, hidden when `AllowCameraControl == false`).
- **Non-Destructive Scrubbing (`RuntimePlayer::SeekSample`):** Pauses a running simulation without modifying `SimRunner` state, lazily clones `mScrubScene = mScene->Clone()`, and poses it from the recorded frame (`poseScrubScene`, preserving planar Z, unit quaternions, and parented child transforms). Resuming, stepping, restarting, or stopping automatically calls `ExitScrub()`.
- **Headless Steady-Clock Real-Time Mode (`runHeadlessRealtime`, `runtimeapp.cpp`):** Activated when `!options.Headless && !effectiveVisualization` (via `PackInfo::Visualization = false` or `--no-window`). Creates **zero Vulkan device and zero GLFW window**, installs `SIGINT`/`SIGTERM` handlers setting `std::atomic<bool> HeadlessStopRequested`, runs a steady-clock pacing loop (`dt = min(0.1, elapsed)`, `1 ms` sleep), explicitly calls `player->Stop()` on exit to flush/close all File/Socket/MQTT/ROS 2 sinks, and prints per-output `sent`/`bytes`/`dropped` telemetry.
- **Safe-by-Default External Output Gating:** `PackInfo::AllowExternalOutputs` defaults to `false`, and `cookPack()` always warns when a scene contains external output sinks. At runtime, effective gating is `options.AllowExternalOutputs || (!options.NoExternalOutputs && packInfo.AllowExternalOutputs)`. **`--verify` unconditionally forces `AllowExternalOutputs = false`, `Loop = false`, `Infinite = false`, and `Record = true`** for deterministic, side-effect-free SHA-256 verification.
- **$O(1)$ Live Signal Reading (`RuntimePlayer::GetSignalValue`):** Even when recording is turned off (`--no-record`, `mRecordingEnabled == false`, zero per-step heap allocations and $O(1)$ memory), live reads call `mRunner.GetCurrentFrame()` in $O(1)$ so all `FRAME`, `NEGATED_FRAME`, `POINT`, `SPRING`, and `FORCE_MAGNITUDE` signals remain readable by both `msim-runtime` and `msim_sdk` (only history-dependent `DRIVER_TARGET` and `ENERGY` require recorded samples).
- **CLI Modes & Overrides:**

| Flag(s) | Purpose |
|---|---|
| `--verify` `[--save-results FILE]` `[--verify-seconds S]` | Runs completely headless (no Vulkan device) to completion and prints `.msimres` SHA-256—verified bit-for-bit identical to `msim-editor` by `runtime_test`. Always forces `Loop=false`, `Infinite=false`, `Record=true`, `AllowExternalOutputs=false`. |
| `--info` / `--licenses` | Prints `.msimpak/info.json` and entry manifest (verifying every CRC-32), or prints third-party notices and exits. |
| `--window` / `--no-window` | Force 3D window or headless steady-clock real-time console runner (overrides `PackInfo::Visualization`). |
| `--controls` / `--no-controls`, `--hud` / `--no-hud`, `--fullscreen`, `--no-vsync` | Override interactive playback bar, top-left status overlay, borderless fullscreen, and VSync. |
| `--infinite` / `--no-infinite`, `--record` / `--no-record`, `--loop` / `--no-loop`, `--paused`, `--speed X` | Override infinite play, sample/contact recording (O(1) memory when off), auto-looping, initial pause, and playback speed (`0.001..1000.0`). |
| `--allow-external-outputs` / `--no-external-outputs` | Override external File/Socket/MQTT/ROS 2 sink execution (mutually exclusive; always disabled under `--verify`). |
| `--headless --frames N` `[--screenshot FILE]` `[--steps K]` `[--inject FILE]` `[--stats FILE]` | Deterministic offscreen GPU rendering, scriptable per-frame input injection (up to 100,000 events / 1 MiB), and JSON timing export. |
| `--quality low\|medium\|high\|ultra`, `--mechanism auto\|off\|meshes\|shapes\|wires\|both`, `--camera ...`, `--validation` | Visual quality, mechanism schematic, free camera, and Vulkan validation overrides. |

- **Dedicated Exit Codes (`0`–`9`):** `0` (`ExitOk`), `1` (`ExitRunFailed`), `2` (`ExitUsage`), `3` (`ExitNoPack`), `4` (`ExitTruncated`), `5` (`ExitCorrupt`), `6` (`ExitVersion`), `7` (`ExitNotAPack`), `8` (`ExitLimit`), and `9` (`ExitIo`).

For the full architecture of the four external output sinks, the C99/C++17+ `msim_sdk` shared library, and the `export.library` CMake exporter, see [External Output Sinks, Networking & C/C++ `msim_sdk`](external-io-and-sdk.md).

---

**Previous:** [External Output Sinks, Networking & C/C++ `msim_sdk`](external-io-and-sdk.md) | **Up:** [`msim-gui` Architecture Index](index.md)
