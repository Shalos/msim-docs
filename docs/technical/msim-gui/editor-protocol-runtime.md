# Editor Session, Commands, Node Graph, Agent Protocol & Standalone Runtime

Above `mse_engine`, `msim-gui` bifurcates into two mutually isolated application tiers:

1. **The Authoring & Automation Suite (`mse_editorlib` / `msim-editor` + `mse_protocol` + `msimctl`):** Command-driven document editing, undo/redo, 18 dockable panels, a custom double-precision Node Graph, interactive plots/FFT/matrix inspection, JSON-RPC 2.0 + MCP `2025-06-18` automation, and pack/executable export.
2. **The Standalone Runtime (`mse_runtimelib` / `msim-runtime`):** A lean, editor-free executable that loads `.msimpak` archives—either standalone or appended directly to its own binary—and executes simulations bit-for-bit identically to the editor.

---

## 1. `EditorSession`, `CommandRegistry` & `UndoStack` (`msim-gui/editor/include/mse/editor/`)

All editor logic compiles into the static library `mse_editorlib` (`namespace mse::editor`), making the entire editor testable in-process; `msim-editor` (`editor/app/main.cpp`) is a thin wrapper calling `editorMain()`.

### 1.1 `EditorSession` (`session.h`)

`EditorSession` is the single root owner of editor state:

- **Document & Assets:** Active `Scene`, document filesystem path, `AssetRegistry`, selection set + `SelectionSerial`, cached `BlockWidths`, and `UndoStack`.
- **Simulation & Results:** Active `SimRunner`, `ScriptRun`, `ScriptCache`, latest `SimRecording`, `ResultsCache`, `PlaybackState` (with isolated playback scene clone), and `ColliderOverlay`.
- **Analysis & UI State:** 4 `PlotDefinition`s, `SpectrumSettings`, `UiState`, `FrameHost*`, sandbox root directory (`--sandbox-dir`), config directory, and `EventLog`.

### 1.2 Strict Command-Only Mutation Rule (`commandregistry.h`)

**Every state mutation—whether initiated by a mouse click, inspector widget, gizmo drag, Lua `editor.exec` script, `msimctl`, JSON-RPC client, or MCP agent—passes through `CommandRegistry`.**

- **~185 Registered Commands (`<group>.<verb>`):** Organized across `command`, `entity`, `point`, `hierarchy`, `component`, `field`, `selection`, `body`, `settings`, `scene`, `expression`, `asset`, `sim`, `results`, `analysis`, `node`, `playback`, `plot`, `scope`, `spectrum`, `points`, `jacobian`, `state`, `physics`, `script`, `agent`, `events`, `file`, `template`, `export`, `edit`, `app`, `ui`, and `view`.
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

## 2. Pure-View UI Architecture, `EditorHost` & Interactive Testability

- **`UiState` (`uistate.h`):** Holds plain ImGui-free state for all **18 `PanelId`s** (`HIERARCHY`, `INSPECTOR`, `VIEWPORT`, `ASSETS`, `CONSOLE`, `HISTORY`, `NODES`, `TIMELINE`, `PLOT_1`..`PLOT_4`, `SPECTRUM`, `POINTS`, `GRAPHICS`, `JACOBIAN`, `STATES`, `LIBRARY`), up to `MaxScopeTabs = 8` open live Scope windows (`OpenScopes`), `EditorCamera`, `GizmoSettings`, `ViewportOverlays`, `DebugView`, `RenderQuality`, `RotationDisplay`, `InspectedItem`, `FontSize`, `UiScale`, `NodeEditorView`, `JacobianView`, `StatePanelView`, `RecentFiles` (max 10), and the previous frame's named `UiItem` geometry list (`MaxUiItems = 4096`). Preferences persist to `<config>/preferences.json` and `layout.ini` (`LayoutVersion = 2`).
- **`EditorHost` (`editorhost.h`) & `FrameHost` (`framehost.h`):** Runs on a single main thread, interleaving `Application` presentation frames with incoming RPC/MCP command requests. In headless mode, Vulkan device creation is deferred lazily until a command explicitly requires rendered frames (`ui.frames`, `ui.click`, `agent.screenshot`, `view.pick`, capped at 600 frames / 60 s per call).
- **Pure-View `EditorLayer` (`editorlayer.h`):** Panels read session state exclusively through `UiContext` and never mutate the scene during ImGui submission; instead, user interactions queue commands via `UiContext::Run(...)`, which `EditorLayer` flushes sequentially after all panels finish drawing (`Flush()`). Named `UiContext::Item` bounding boxes expose interactive UI widgets to automated E2E tests and `ui.click` commands. Includes a custom widget kit (`editor/src/ui/`), a double-precision 3D `Gizmo` (`gizmo.h`), and responsive single-row `WindowBars` with overflow menus (`windowbars.cpp`).

---

## 3. Custom Node Graph, Diagram Groups & Analysis Panels

### 3.1 Custom Node Graph (`nodegraph.h`) & Diagram Groups (`diagramgroups.h`)

`msim-gui` implements its own double-precision Dear ImGui draw-list diagram canvas (zero third-party node-editor dependency):

- **Ports & Symbols:** Synthesizes typed ports (`frame`, `point/<name>`, `base`/`follower`, `end_i`/`end_j`, `body`, `target`, `field/<key>`, `value`, `in`/`in/<k>`, `out`/`out[<e>]`, `signal/<prop>[.<var>]`, `signals`), **ground symbols** (eliminating long return wires to ground), **compact block symbols** (`gain`, `bias`, `constant`, `sum`, `product`, `divide`, `abs`, `min`, `max`, `combine`), and **folded sources** (implicit `BlockKind::SOURCE` entities created and pruned atomically when users wire entity signal ports directly to downstream blocks).
- **Deterministic Auto-Layout:**
  - `placeChain`: Breadth-first traversal from ground, 3 barycentre crossing-reduction sweeps, and scoring across 18 block-band candidate layouts by fit zoom, edge crossings, and links passing through nodes.
  - `placeFlow`: Contracts collapsed groups and runs bounded local search (up to 64 nodes / 8 rounds) targeting readable fit zoom $\ge 0.65$.
- **Diagram Groups (`diagramgroups.h`):** Stored in document editor data `groups` (max 256 groups, 4,096 members per group, non-nested); collapsing a group replaces its members with a single node exposing synthesized physical, ground, value-in, and value-out boundary ports.
- **Library Palette (`librarypanel.h`):** Searchable categorized palette emitting `mse-library` drag-and-drop payloads that insert bodies, joints, forces, drivers, sensors, signal blocks, or scripts onto the Diagram in a single atomic `entity.create`.

### 3.2 `ResultsCache`, Playback, Plots, FFT, Matrices & States

- **`ResultsCache` (`playback.h`):** Memoizes `SignalCatalogue`, up to **64** evaluated signal/derived time-series (including virtual matrix signals `jacobian.<r>.<c>` and `matrix.<kind>.<r>.<c>`), POI kinematics, and a 6-slot per-`SimMatrixKind` `JacobianSnapshot` cache; invalidates automatically when the recording pointer or sample count changes.
- **Playback (`playback.h`):** Layered as a 6th state over `idle`/`finished`/`failed`; poses a cloned scene strictly at recorded discrete sample states (`sampleAtTime`—never interpolating quaternions), rendering POI motion trails (2–5,000 samples) and recomputing Jolt collision debug overlays live at the scrubbed timestamp.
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
        REG["CommandRegistry (~185 cmds)<br/>JSON Schema + --sandbox-dir + Rollback"]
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

1. **`cookPack`:** Strips `editor` JSON data and `NodeLayoutComponent`s, compiles the scene to `.msimb`, traces every referenced mesh/texture/HDRI via `RecordingFileSource`, statically scans Lua `require` dependency graphs (max 4,096 files, refuses symlinks, flags dynamic `require` calls), synthesizes `.msimpak/info.json` and `.msimpak/notices.txt`, and builds a deterministic `.msimpak` archive.
2. **`writeExportedProgram`:** Concatenates `[msim-runtime executable][.msimpak bytes][32-byte MSIMEXE\0 trailer]` into a self-contained single-file executable, accompanied by `<name>.manifest.json` (hashes and metadata) and `<name>.NOTICES.txt`.

### 5.2 Standalone Runtime (`mse_runtimelib`, `msim-runtime`, `namespace mse::runtime`)

`msim-runtime` links `mse_engine` **only** (zero editor, protocol, or ImPlot symbols; stripped Linux GCC 15 Release footprint is ~8.33 MB linking only `libstdc++`, `libm`, `libgcc_s`, and `libc`, loading Vulkan/X11/Wayland dynamically on demand).

- **Pack Discovery Order (`runtimeapp.h`):**
  1. **Appended Pack in Self:** Inspects its own binary (`/proc/self/exe` or Win32 module path) via `findOwnPack` + `getProgramEnd` (detecting truncated self-contained exports);
  2. **Explicit Path:** `--pack FILE` or first positional argument;
  3. **Sidecar Pack:** `<program>.msimpak` next to the executable.
- **`RuntimePlayer` (`player.h`) & `PlayerLayer` (`playerlayer.h`):** Mounts `PackFileSource` over `PackReader`, validates `.msimpak/info.json`, loads `.msimb`, mounts `AssetRegistry` exclusively on `PackFileSource`, and launches the shared `startScriptedRun` in `ScriptContext::RUNTIME` with the pack's seed and script budgets. `PlayerLayer` renders via the exact same `SceneRenderer`, `MechanismShapes`, `MechanismOverlay`, `OrbitCamera`, and `RenderQuality` code as `msim-editor`, plus a minimal Dear ImGui status HUD.
- **Bit-for-Bit Verification & CLI Modes:**

| Flag(s) | Purpose |
|---|---|
| `--verify` `[--save-results FILE]` `[--verify-seconds S]` | Runs the simulation completely headless (no Vulkan device) to completion and prints its `.msimres` SHA-256 identity—verified bit-for-bit identical to `msim-editor` by `runtime_test`. |
| `--info` | Prints `.msimpak/info.json` and entry manifest while verifying every entry's CRC-32 checksum. |
| `--headless --frames N` `[--screenshot FILE]` `[--steps K]` `[--inject FILE]` `[--stats FILE]` | Deterministic offscreen GPU rendering, scriptable per-frame input injection (up to 100,000 events / 1 MiB), and JSON timing export. |
| `--quality low\|medium\|high\|ultra`, `--mechanism auto\|off\|meshes\|shapes\|wires\|both`, `--camera ...`, `--paused`, `--speed X`, `--hud` / `--no-hud` | Runtime visual, camera, and playback overrides without modifying the pack. |

- **Dedicated Exit Codes (`0`–`9`):** `0` (`ExitOk`), `1` (`ExitRunFailed`), `2` (`ExitUsage`), `3` (`ExitNoPack`), `4` (`ExitTruncated`), `5` (`ExitCorrupt`), `6` (`ExitVersion`), `7` (`ExitNotAPack`), `8` (`ExitLimit`), and `9` (`ExitIo`).

---

**Previous:** [Vulkan/NVRHI PBR Rendering Pipeline & Mechanism Visualization](rendering-pipeline.md) | **Up:** [`msim-gui` Architecture Index](index.md)
