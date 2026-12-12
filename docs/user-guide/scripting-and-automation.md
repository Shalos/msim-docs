# Lua Scripting, CLI (`msimctl`), AI Agents (MCP) & Standalone Export

Beyond interactive GUI modeling, `msim-gui` is engineered from the ground up for programmatic extensibility, deterministic headless automation, AI agent collaboration, and single-file distribution.

---

## 1. Lua 5.4 Scripting

`msim-gui` embeds a deterministic, sandboxed **Lua 5.4** runtime across three execution contexts:

| Context | Where It Runs | Purpose |
|---|---|---|
| **`run`** | `Script` components & inline `script` signal blocks inside `msim-editor` | Custom controllers, contact event loggers, state machines, custom force laws, interactive keyboard/mouse controls. |
| **`runtime`** | Same scripts inside an exported `msim-runtime` executable | Runs identically—bit-for-bit—without the editor. |
| **`editor`** | `script.run` in Console or `msim-editor --headless --script FILE` | Batch parameter sweeps, procedural model generation, automated verification via `editor.exec(name, params)`. |

### `Script` Component Lifecycle Callbacks

Attach a **`Script`** component (`asset`: relative `.lua` path, `fields`: inspector property overrides, `enabled`) to any entity. Your Lua file returns a class table with optional default `properties` and lifecycle callbacks:

```lua
local Controller = {
  properties = { kp = 20.0, kd = 4.0, target = 0.0 },
}

function Controller:on_create()
  self.bounces = 0
end

function Controller:on_start()
  log.info("Controller ready on " .. self.entity:name())
end

function Controller:on_fixed_update(dt)
  local phi = sim.angle(self.entity)
  local omega = sim.angular_velocity(self.entity).z
  local tau = -self.kp * (phi - self.target) - self.kd * omega
  sim.add_torque(self.entity, vec3.new(0, 0, tau))
end

function Controller:on_collision_begin(other, contact)
  self.bounces = self.bounces + 1
  sim.set_parameter("bounces", self.bounces)
end

function Controller:on_collision_end(other, contact)
  -- called when contact pair separates
end

return Controller
```

| Callback | When Called |
|---|---|
| `on_create()` | Once at run start (and after every Reset) in scene hierarchy order. |
| `on_start()` | Once after all instances finish `on_create()`. |
| `on_collision_begin(other, contact)` | Whenever a collider on this entity (or child collider) begins touching `other`. `contact` provides `position`, `normal`, `depth`, `max_depth`, `approach_speed`, `time`, `step`. |
| `on_collision_end(other, contact)` | When that contact ends. |
| `on_fixed_update(dt)` | At every simulation state ($t = 0$ and after every step: $N + 1$ times for $N$ steps). **All physics logic belongs here** so runs remain bit-for-bit identical headless and windowed. |
| `on_update(dt)` | Once per rendered frame in windowed playback only (never called by headless stepping). Use for visual-only updates and user input polling. |
| `on_destroy()` | When the entity is destroyed or the run ends. |

### Inline Lua Signal Blocks (`Block` with `kind: script`)

For compact stateful signal processing inside the **Diagram** without creating a separate script component, drop a **`script`** block (`0..8` inputs, fixed `output_width` in `1..16`). Provide inline `script_code` (up to 16 KiB) or a `script_asset` file defining `step(t, dt, u, state)` and optional `init(state)`:

```lua
function init(state)
  state.peak = 0.0
end

function step(t, dt, u, state)
  state.peak = math.max(state.peak, math.abs(u[1]))
  return state.peak
end
```

### Editor Automation Scripts (`--script`)

Automate builds, sweeps, or regressions headlessly from the command line:

```bash
msim-editor --headless --script sweep.lua -- 0.5 1.0 2.0
```

Inside an editor script, `editor.args()` returns the trailing arguments (`{"0.5", "1.0", "2.0"}`) and `editor.exec(command, params)` invokes any editor command synchronously.

### Sandbox Rules, Determinism & Error Diagnostics

Scripts are tightly sandboxed for safety and cross-machine reproducibility:
- **Removed Libraries:** `io`, `os`, `package`, `debug` are not linked into the binary; `dofile`, `loadfile`, `string.dump`, binary `load`, and `__gc` finalizers are disabled.
- **Scoped Modules:** `require("mod.sub")` loads `.lua` files strictly inside the project directory ($\le 1\text{ MiB}$, symlinks resolved—escaping paths are rejected).
- **Resource Budgets:** Default **64 MiB** memory cap and **10,000,000 instructions/callback** (deterministic VM + C-stdlib charging so infinite loops fail cleanly at the exact same instruction on every CPU). Editor scripts also have a wall-clock timeout (`--script-seconds`, default `600`).
- **Deterministic Execution:** `table.sort` uses deterministic heap sort, `pairs` iterates string keys in deterministic order, and `math.random` is deterministically seeded per run.

If a script fails during a run, the simulation halts cleanly in state **`Failed`**. The Status Bar and Console pinpoint the exact file, line number, entity, and callback—fix the script and press **Play** to reload and re-run immediately. Use `script.validate` in the Console to syntax-check scripts before running.

![Status Bar and toolbar after a Lua script runtime failure](../assets/images/gui/run-failed.png)

![Console displaying a formatted Lua error with file, line number, entity name, and callback](../assets/images/gui/console-error.png)

### Lua API Namespace Overview (~100 Functions)

| Namespace | Highlights |
|---|---|
| **Global & Logging** | `require`, `print`, `log.info`, `log.warn`, `log.error` |
| **Math** | `vec3.new` / `Vec3` (`length`, `normalized`, `dot`, `cross`, `unpack`), `quat.new`, `quat.from_axis_angle` / `Quat` (`rotate`, `inverse`, `normalized`, `to_axis_angle`, `unpack`) |
| **Scene & Entities** | `scene.find`, `scene.find_all`, `scene.get`, `scene.entities`, `scene.roots`, `scene.settings`, `scene.create`, `scene.destroy`; `Entity:{id, name, set_name, is_valid, parent, children, set_parent, has, components, get, set, add, remove, position, rotation, script}` |
| **Simulation** | `sim.time`, `sim.step`, `sim.dt`, `sim.total_steps`, `sim.state`, `sim.pause`, `sim.finish`, `sim.position`, `sim.rotation`, `sim.angle`, `sim.velocity`, `sim.angular_velocity`, `sim.acceleration`, `sim.angular_acceleration`, `sim.q`, `sim.qd`, `sim.qdd`, `sim.add_force`, `sim.add_torque`, `sim.signal`, `sim.spring`, `sim.set_spring`, `sim.driver`, `sim.set_driver`, `sim.parameter`, `sim.set_parameter`, `sim.block_value` |
| **Results** | `results.count`, `results.names`, `results.times`, `results.signal`, `results.value`, `results.contacts` |
| **Physics Queries** | `physics.raycast`, `physics.raycast_all`, `physics.overlap_sphere`, `physics.overlap_box`, `physics.sweep_sphere`, `physics.contacts` |
| **Input** *(`run`/`runtime`)* | `input.key_down`, `input.key_pressed`, `input.key_released`, `input.mouse_down`, `input.mouse_position`, `input.mouse_delta`, `input.scroll` |
| **Editor** *(`editor` only)* | `editor.exec(name, params)`, `editor.args()` |

---

## 2. Headless Automation, `msimctl` CLI & AI Agents (MCP)

Every user action in `msim-editor` routes through a single unified command registry. Three external transports expose that exact same registry—both headlessly (`--headless`) and live alongside an open GUI window:

```mermaid
flowchart LR
    A["Shell / CI Pipeline\n(msimctl CLI)"] -->|"--listen Unix Socket"| E["msim-editor\nCommand Registry"]
    B["Batch Script / Pipe\n(JSON-RPC 2.0)"] -->|"--stdio"| E
    C["AI Coding / Simulation Agent\n(MCP 2025-06-18)"] -->|"--mcp"| E
    E --> S["Scene ECS + msim-core + Vulkan"]
```

### Transport 1: JSON-RPC 2.0 over `--stdio`

Pipe newline-delimited JSON-RPC 2.0 requests (or JSON batch arrays of up to 1000 requests) into `stdin` and read structured responses from `stdout` (all logs write exclusively to `stderr`):

```bash
msim-editor --headless --uuid-seed 1 --stdio <<'END'
{"jsonrpc":"2.0","id":1,"method":"file.open","params":{"path":"assets/examples/models/crankslider.msim"}}
{"jsonrpc":"2.0","id":2,"method":"sim.run","params":{}}
{"jsonrpc":"2.0","id":3,"method":"agent.describe_results","params":{}}
END
```

### Transport 2: Unix Domain Socket (`--listen`) + `msimctl` CLI

For interactive shell scripts, multi-step workflows, or controlling a live windowed session, `msimctl` speaks JSON-RPC 2.0 over a same-user Unix domain socket (`mode 0600`, up to 8 concurrent clients, no network exposure):

```bash
# Start a headless editor daemon listening on the default per-user socket
msimctl serve --headless --uuid-seed 1
msimctl wait-ready

# Open a model, inspect it, run it, summarize results, and capture a screenshot
msimctl call file.open path=assets/examples/models/crankslider.msim
msimctl describe-scene
msimctl call sim.run
msimctl wait-for-run --timeout 30
msimctl describe-results
msimctl screenshot viewport crank.png

# Clean shutdown
msimctl stop
```

Key `msimctl` subcommands: `serve`, `wait-ready`, `call`, `list`, `describe`, `batch`, `describe-scene`, `describe-results`, `screenshot`, `wait-for-run`, `events` (`--follow`), `docs`, and `stop`.

### Transport 3: Model Context Protocol (`--mcp`) for AI Agents

Launch `msim-editor --headless --mcp` (or without `--headless` to watch an AI agent construct and simulate models live in the 3D Viewport!). The server implements **MCP `2025-06-18`** over `stdin`/`stdout`:

- **Compact 18-Tool Set (default):** Exposes `list_commands`, `describe_command`, `call`, `batch` (up to 200 commands), `describe_scene`, `describe_results`, `screenshot` (returns inline PNG image content up to 4 MiB), `run_script`, plus high-frequency tools (`template_new`, `entity_create`, `entity_destroy`, `field_set`, `settings_set`, `sim_validate`, `sim_run`, `file_open`, `file_save`, `events_poll`). Pass `--mcp-all-tools` to expose every command individually.
- **Built-in Documentation & Skill Resources:** AI clients can read `msim://scene` (live serialized document) plus `msim://docs/commands`, `msim://docs/components`, `msim://docs/lua-api`, `msim://docs/agent-guide`, and `msim://skills/mse-build-simulation/SKILL.md` directly from the binary—zero external docs lookup required.

### Security & Determinism Flags

- **`--sandbox-dir DIR`:** Strictly fences every command file path and every scene asset/script read (after resolving symlinks) inside `DIR`. Recommended whenever connecting autonomous agents or untrusted inputs.
- **`--uuid-seed N`:** Seeds UUID generation so newly created entities and saved `.msim` files are byte-for-byte reproducible across runs.
- **`--fixed-log-clock`:** Replaces wall-clock timestamps in logs with deterministic line indices for reproducible screenshots and golden tests.

---

## 3. Exporting Standalone Simulators (`msim-runtime`)

Click **File > Export...** or **View > Export** to focus the **Export** tab docked in the left column alongside **Model** and **Library** (or invoke `export.runtime`, `export.library`, or `export.pack` programmatically). Exporting packages any validated model—along with its signal blocks, Lua scripts (including `require` dependencies), glTF meshes, textures, and HDRI panoramas—into one of three targets:

1. **Program (`export.runtime`):** Self-contained executable (`<name>.exe` on Windows, `<name>` on Linux) appending the cooked `.msimpak` archive plus a 32-byte `MSIMEXE\0` trailer directly onto a copy of `msim-runtime`, alongside `<name>.manifest.json` (versions, entry sizes, pack `SHA-256`) and `<name>.NOTICES.txt` (third-party license notices).
2. **C/C++ (`export.library`):** Portable C99/C++17+ library, typed model headers, bundled `msim_sdk` runtime shared library, CMake project, and runnable examples under `<name>_sdk/` (see Section 4 below).
3. **Pack (`export.pack`):** Deterministic CRC-32-verified `.msimpak` archive containing the cooked `.msimb` model (editor-only data such as `NodeLayout`, saved plots, and diagram groups stripped), `.msimpak/info.json`, third-party notices, and all referenced project assets under relative paths. Identical inputs always yield the exact same SHA-256 digest.

![Export configuration view showing output filename, window title and size, HUD toggle, mechanism mode, graphics quality preset, and pack options](../assets/images/gui/export.png)

### The Docked Export Tab & `PackInfo` Options

The docked **Export** tab starts with a 3-way target selector (**Program** | **C/C++** | **Pack**) followed by **5 collapsible sections** and a sticky footer displaying the live pre-flight summary (`<N> bodies · <M> blocks · <K> outputs`), primary export button, and result/error banner:

1. **Target & Output:** Scene `name`, output `path` with in-app path picker (`...`), `overwrite`, and *(Program target only)* an optional `runtime_binary` override.
2. **Execution & Real-Time:** Initial playback `speed` (`1.0`), `start_paused`, `infinite` play, `loop` (automatically disabled when `infinite` is on), `record` (with a reminder that recording auto-pauses if memory fills while an infinite run continues), and `allow_external_outputs` (default **off** for safety).
3. **Visualization:** Master `visualization` toggle (turning it **off** hides window controls and exports a GPU-free headless real-time runner). When enabled: window `title`, `width` × `height` (`1280×720`), interactive playback **`controls`** bar *(defaults **on** in the Export tab UI; defaults `false` in CLI/JSON-RPC for legacy pack compatibility)*, top-left status `hud`, `allow_camera_control`, `fullscreen`, `vsync`, 4-way `quality` preset (`low`/`medium`/`high`/`ultra`), and `mechanism` mode (`auto`/`meshes`/`shapes`/`wires`/`both`/`off`).
4. **C/C++ & CMake** *(C/C++ target only)*: Sanitized C `identifier`, `linkage` (`static`/`shared`), `cxx_standard` (`17`/`20`), `embed_pack`, `generate_cmake`, `generate_cpp_wrapper`, `generate_example`, and `bundle_sdk`.
5. **Advanced** *(collapsed by default)*: Script instruction/memory budgets (`10,000,000` / `64 MiB`), extra relative `include` paths, `allow_missing`, and *(Program target only)* `manifest` and `notices` toggles.

> **Backward-Compatible `.msimpak/info.json`:** All 11 optional execution/window fields (`visualization`, `controls`, `loop`, `start_paused`, `speed`, `allow_external_outputs`, `allow_camera_control`, `fullscreen`, `vsync`, `infinite`, `record`) are omitted from `.msimpak/info.json` whenever they equal their legacy defaults, so default pack SHA-256 hashes stay bit-for-bit identical.

### Interactive Playback Controls HUD & Hotkeys

When a windowed standalone program runs with playback controls enabled (`controls: true` in Export or `--controls` on the CLI), `msim-runtime` draws a compact bottom **Playback Controls HUD** rendered with pure vector glyphs (zero editor dependency):

- **Transport & Modes:** **Play/Pause** (`Space`), **Step** (single step), **Restart** (`R`), **Loop** (disabled while Infinite Play is active), **Infinite Play** ($\infty$), and **Record** (red filled circle when recording, muted hollow circle when off, with a *"Recording full - click to retry"* tooltip if memory filled).
- **Speed, Scrubbing & View:** **Speed cycle** (`0.25x` $\to$ `0.5x` $\to$ `1x` $\to$ `2x` $\to$ `4x`), a **non-destructive Timeline Scrubber** (pauses and previews recorded samples on a cloned scene without mutating the live simulation state—resuming returns seamlessly to live simulation), **Time Readout** (`<t>s (inf)` or `<t>/<end>s`), **Mechanism Mode** cycle (`M`), and **Fit Camera** (`F`, hidden when `allow_camera_control` is false).
- **Top-Left Status HUD (`H`):** Displays scene name, state (`running`, `paused`, `scrub`, `finished`, `failed`), time & step (including `(inf)` in infinite mode), speed factor, frame time, and `recording: off` / `recording: full` whenever recording is inactive.
- **Keyboard & Mouse Hotkeys:** `Space` (play/pause), `R` (restart), `+`/`=` and `-` (double/halve speed), `H` (toggle status HUD), `M` (cycle mechanism mode `meshes → shapes → wires → both → off`), `C` (toggle scene vs. free orbit camera), `F` (frame scene), left-drag orbit / right-or-middle-drag pan / wheel zoom (when camera control is enabled), and `Esc` (quit).

### Headless Real-Time Mode & Safe External Outputs

Exporting with **Visualization** turned off—or launching any exported program with **`--no-window`**—starts `msim-runtime`'s **Headless Real-Time Runner**:

- **Zero GPU, Zero Window:** Allocates no Vulkan device and no GLFW window, making it ideal for Linux servers, Docker containers, HIL benches, and continuous ROS 2 / MQTT / Socket telemetry daemons.
- **Wall-Clock Pacing & Clean Shutdown:** Automatically starts unpaused at the configured `speed`, steps smoothly on a steady-clock loop, catches **`SIGINT`** (`Ctrl+C`) and **`SIGTERM`** for graceful shutdown, explicitly **flushes and closes** every File, Socket, MQTT, and ROS 2 sink, and prints a final telemetry summary (`sent`, `bytes`, `dropped`) before exiting (`0` on success, `1` on simulation failure).
- **Safe-by-Default External I/O Gating:** External output sinks remain disabled in exported programs unless opted in during export (`allow_external_outputs: true`) or enabled at launch with **`--allow-external-outputs`** (pass **`--no-external-outputs`** to force them off). Verification mode (`--verify`) **always** forces external outputs off, infinite off, loop off, and recording on so `results_sha256` stays 100% deterministic and side-effect-free.

```bash
# Play interactively in a Vulkan window with the bottom controls HUD
./my_sim --controls

# Run headlessly in real time (zero GPU/window), infinite mode, O(1) memory, streaming live outputs
./my_sim --no-window --infinite --no-record --allow-external-outputs

# Headless GPU-free verification: runs to end_time and prints results_sha256
# (matches results.checksum in msim-editor bit for bit; external outputs forced off)
./my_sim --verify --save-results verified.msimres

# Inspect pack manifest and verify every entry's CRC-32 without GPU
./my_sim --info

# Override display quality, mechanism mode, or capture a headless PNG
./my_sim --quality ultra --mechanism shapes
./my_sim --headless --frames 3 --screenshot preview.png
```

---

## 4. Exporting & Embedding the C/C++ Library (`export.library` & `msim_sdk`)

To embed a validated multibody simulation directly inside your own C, C++, robotics, avionics, or co-simulation application—without spawning external processes—export a **C/C++ SDK bundle** via the **Export** tab (**C/C++** target) or the `export.library` command:

```json
{"jsonrpc":"2.0","id":1,"method":"export.library","params":{
  "path": "crankslider_sdk",
  "identifier": "crankslider",
  "linkage": "static",
  "cxx_standard": "20",
  "embed_pack": true,
  "bundle_sdk": true
}}
```

Under the hood, the exported model links against **`msim_sdk`**—a pure **C99 ABI** shared library (`msim_sdk.dll` + `msim_sdk.lib` on Windows, `libmsim_sdk.so` on Linux, `libmsim_sdk.dylib` on macOS) compiled with hidden symbol visibility so zero internal engine/Jolt/Lua/Vulkan symbols leak into your application. It exposes **46 C99 functions** (`msim_sdk.h`), a move-only exception-free **C++17+ RAII wrapper** (`msim_sdk.hpp`), O(1) latest-sample signal queries (even with recording OFF), a **5th additive external force/torque layer** (`msim_set_body_force` / `msim_set_body_torque`) stacked cleanly on top of model/script/block forces, external output sink telemetry, and an optional interactive 3D viewer (`msim_run_viewer_from_memory` / `msim_run_viewer_from_file`).

### Generated Project Layout

```text
crankslider_sdk/
├── include/
│   ├── msim_sdk.h                 # Pure C99 ABI header (only <stddef.h>, <stdint.h>)
│   ├── msim_sdk.hpp               # Header-only C++17+ RAII wrapper (namespace msim)
│   ├── crankslider_model.h        # Generated C99 factory & scene symbol constants
│   └── crankslider_model.hpp      # Generated C++ typed wrapper (namespace msim::models::crankslider)
├── lib/                           # Bundled msim_sdk runtime library (when bundle_sdk = true)
│   ├── msim_sdk.dll / msim_sdk.lib   (Windows)
│   └── libmsim_sdk.so                (Linux)
├── src/
│   ├── crankslider_model.c        # Generated C99 factory implementation
│   └── crankslider_pack_data.c    # Embedded pack byte array (when embed_pack = true)
├── data/
│   └── crankslider.msimpak        # External binary pack (when embed_pack = false)
├── examples/
│   ├── main.c                     # Runnable C99 consumer (--realtime, --fast, --viewer, --steps)
│   └── main.cpp                   # Runnable C++ consumer
├── CMakeLists.txt                 # Exports msim::sdk and msim::crankslider targets
├── README.md                      # Build instructions & pack SHA-256 summary
├── THIRD-PARTY-NOTICES.txt        # Third-party license notices
└── manifest.json                  # format: "msim-library-export", version: 1
```

### CMake Integration (`msim::sdk` & `msim::<id>`)

Add the exported folder directly to your CMake project—it defines both `msim::sdk` (imported shared runtime) and `msim::<id>` (your model library) and configures `$ORIGIN` RPATH on Linux and DLL staging on Windows automatically:

```cmake
cmake_minimum_required(VERSION 3.20)
project(my_controller LANGUAGES C CXX)

add_subdirectory(crankslider_sdk)

add_executable(my_app main.cpp)
target_link_libraries(my_app PRIVATE msim::crankslider) # transitively links msim::sdk
```

### C99 Embedding Example (`msim_sdk.h` + `<id>_model.h`)

The C99 and C++17+ snippets below illustrate a **dynamic** slider-crank model whose moving bodies are named `crank` and `slider` (exporting with `identifier: "crankslider"`). Note that the bundled kinematic example `assets/examples/models/crankslider.msim` names its bodies `link1`, `link2`, and `link3` (which would generate `MSIM_CRANKSLIDER_BODY_LINK1` / `MSIM_CRANKSLIDER_BODY_LINK3` and `pose_link3`, and kinematic models do not accept external torques).

```c
#include <stdio.h>
#include "crankslider_model.h"

int main(void)
{
    msim_options opts;
    msim_options_init(&opts);
    opts.infinite = 1;                /* run continuously past end_time */
    opts.record = 0;                  /* O(1) memory, zero recording overhead */
    opts.allow_external_outputs = 0;  /* keep File/Socket/MQTT/ROS 2 sinks off */

    char err[512] = {0};
    msim_handle* h = msim_crankslider_create(&opts, err, sizeof(err));
    if(h == NULL)
    {
        fprintf(stderr, "Failed to create model: %s\n", err);
        return 1;
    }

    if(msim_start(h) != MSIM_OK)
    {
        fprintf(stderr, "Start failed: %s\n", msim_get_error(h));
        msim_destroy(h);
        return 1;
    }

    for(int i = 0; i < 100; ++i)
    {
        /* Apply external torque via the 5th additive force layer (dynamic models) */
        msim_set_body_torque(h, MSIM_CRANKSLIDER_BODY_CRANK, 0.0, 0.0, 0.5);

        if(msim_step(h, 1u) != MSIM_OK)
        {
            fprintf(stderr, "Step failed: %s\n", msim_get_error(h));
            break;
        }

        msim_body_pose pose;
        double slider_x = 0.0;
        msim_get_body_pose(h, MSIM_CRANKSLIDER_BODY_SLIDER, &pose);
        msim_get_signal_by_name(h, "slider.position.x", &slider_x);
        if(i == 99)
        {
            printf("t=%.3f s  slider.x=%.6f  vx=%.6f\n",
                   msim_get_time(h), slider_x, pose.linear_velocity[0]);
        }
    }

    msim_destroy(h); /* stops run and flushes/closes any active outputs */
    return 0;
}
```

### C++17+ Embedding Example (`msim_sdk.hpp` + `<id>_model.hpp`)

```cpp
#include <iostream>
#include <string>
#include "crankslider_model.hpp"

int main()
{
    msim::Options opts;
    opts.Infinite = 0;
    opts.Record = 0;                  // O(1) memory; O(1) live signalValue() still works
    opts.AllowExternalOutputs = 1;    // enable any File/Socket/MQTT/ROS 2 sinks in the model
    opts.OutputBaseDir = "out";       // base directory for relative file_output paths
    opts.SandboxDir = "out";          // hard sandbox fence for file_output writes

    std::string err;
    auto model = msim::models::crankslider::Model::create(opts, &err);
    if(!model)
    {
        std::cerr << "Create failed: " << err << "\n";
        return 1;
    }

    if(!model.start())
    {
        std::cerr << "Start failed: " << model.error() << "\n";
        return 1;
    }

    // Step 200 increments and read typed body pose + live signal
    if(model.step(200))
    {
        msim_body_pose pose{};
        double sliderX = 0.0;
        model.pose_slider(pose);
        model.signalValue("slider.position.x", sliderX);
        std::cout << "t=" << model.time() << " s  slider.x=" << sliderX
                  << "  pos=(" << pose.position[0] << ", " << pose.position[1] << ")\n";
    }

    // Inspect external output sink telemetry before RAII destructor flushes & closes
    for(const msim_output_status& st : model.outputStatuses())
    {
        std::cout << "output " << st.name << " (" << st.kind << "): sent=" << st.sent
                  << " bytes=" << st.bytes << " dropped=" << st.dropped << "\n";
    }
    return 0;
}
```

> **Note on Threading & Direct Pack Loading:** Each `msim_handle*` / `msim::Model` is single-threaded (serialize concurrent calls on the same instance, and run `msim_run_viewer_*` on the main UI thread). You can also load any `.msimpak` dynamically without generated wrapper headers via `msim_create_from_file` / `msim::Model::openFile`. For the complete 46-function ABI reference, see [External Output Sinks & C/C++ SDK](../technical/msim-gui/external-io-and-sdk.md).

---

**Next:** Bookmark the complete CLI flags, 22 ECS components, 19 panels, file formats, and 8 built-in E2E tutorials in the [Quick Reference](reference.md).
