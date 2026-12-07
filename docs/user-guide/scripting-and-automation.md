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

Click **File > Export...** (or run `export.runtime` / `export.pack`) to package any validated model—along with its signal blocks, Lua scripts (including `require` dependencies), glTF meshes, textures, and HDRI panoramas—into either a portable **`.msimpak`** pack or a **self-contained executable** that anyone can run without installing `msim-editor`.

![File > Export dialog showing output filename, window title and size, HUD toggle, mechanism mode, graphics quality preset, and Pack only option](../assets/images/gui/export.png)

### What Export Produces

1. **Pack Only (`.msimpak`):** Deterministic CRC-32-verified archive containing the cooked `.msimb` model (editor-only data such as `NodeLayout`, saved plots, and diagram groups stripped), `.msimpak/info.json`, third-party notices, and all referenced project assets under relative paths. Identical inputs always yield the exact same SHA-256 hash.
2. **Standalone Executable (`export.runtime`):** Appends the `.msimpak` archive plus a 32-byte `MSIMEXE\0` trailer directly onto a copy of `msim-runtime`, and writes two companion files beside it:
   - `<name>.manifest.json` — versions, entry sizes, and the pack's `SHA-256` digest.
   - `<name>.NOTICES.txt` — third-party license notices (distribute alongside the executable).

### Running & Verifying an Exported Program

```bash
# Play interactively in a Vulkan window
./my_sim

# Headless GPU-free verification: runs to end_time and prints results_sha256
# (matches results.checksum in msim-editor bit for bit!)
./my_sim --verify --save-results verified.msimres

# Inspect pack manifest and verify every entry's CRC-32 without GPU
./my_sim --info

# Override display quality, mechanism mode, or capture a headless PNG
./my_sim --quality ultra --mechanism shapes
./my_sim --headless --frames 3 --screenshot preview.png
```

When running interactively in a window, `msim-runtime` provides built-in viewer hotkeys: **`Space`** (play/pause), **`R`** (restart), **`+`/`-`** (double/halve speed), **`H`** (toggle status HUD), **`M`** (cycle mechanism mode `meshes → shapes → wires → both → off`), **`C`** (toggle scene vs. free orbit camera), **`F`** (frame scene), and **`Esc`** (quit).

---

**Next:** Bookmark the complete CLI flags, 22 ECS components, file formats, and 8 built-in E2E tutorials in the [Quick Reference](reference.md).
