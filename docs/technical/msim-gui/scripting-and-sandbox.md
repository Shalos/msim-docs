# Lua 5.4 Scripting & Deterministic Sandbox

`mse::script` (`msim-gui/engine/include/mse/script/`) sits at the top of the headless simulation branch (`core <- scene <- asset <- physics <- sim <- analysis <- script`). It embeds **Lua `v5.4.9`** in a hardened, bit-for-bit deterministic sandbox supporting three distinct execution contexts: simulation entity scripts (`RUN`), exported standalone runtimes (`RUNTIME`), and editor automation scripts (`EDITOR`), plus inline `BlockKind::SCRIPT` signal blocks.

---

## 1. Build-Time Hardening & Header Isolation

Lua's security and determinism start at CMake configuration time:

- **Plain-C Compilation:** Lua `v5.4.9` (`312b9ef`) is compiled strictly as **plain C** from 27 source files. Six standard files—`lua.c`, `linit.c`, `liolib.c`, `loslib.c`, `loadlib.c`, and `ldblib.c`—are omitted from the build entirely, so `io`, `os`, `package`, and `debug` are **never linked** into `mse_engine` or `msim-runtime`.
- **Fixed Compile-Time Hash Seed:** Lua's internal string/table hash seed is locked at compile time via `-Dluai_makeseed(L)=0x6d736531u` (or `/FI lua_seed_override.h` on MSVC). Without this override, Lua mixes ASLR pointer addresses and `time()` into string hashing, causing nondeterministic `pairs()` iteration order across runs.
- **POSIX Signal-Safe Jumps:** On Unix platforms, `LUA_USE_POSIX` enables `_setjmp`/`_longjmp` for low-overhead protected error unwinding.
- **Strict Header Isolation:** Only `engine/src/script/*.cpp` includes `lua.h`, `lauxlib.h`, or `lualib.h` (and only Lua's four public headers are exposed). No Lua type appears anywhere in `engine/include/mse/script/*.h`.

---

## 2. The Three-Phase C-Trampoline (`engine/src/script/binding.cpp`)

Because Lua is compiled as **plain C**, any Lua runtime error—wrong argument, out-of-memory allocation failure, or exhausted instruction budget—unwinds via C `longjmp` to the nearest `lua_pcall` frame. **A C `longjmp` never invokes C++ destructors.** If a `std::string`, `std::vector`, or `mse::Json` is alive on any stack frame crossed by `longjmp`, its memory is leaked or left corrupted.

`mse::script` enforces one uncompromising invariant across the entire module:

> **Invariant:** *No C++ object with a non-trivial destructor may ever be alive on any stack frame where a Lua C API function can raise.*

### 2.1 Outer Protected Entry (`callScriptProtected`)

Every call from C++ host code into Lua (`engine/src/script/luastate.cpp`) enters through `lua_pcall` of a C trampoline with zero upvalues plus a single light userdata pointer—neither push allocates memory, so neither can raise. All potentially raising operations (pushing arguments, `lua_getfield`, `lua_call`) execute inside that protected C frame whose locals are exclusively trivially destructible (raw numbers and pointers).

### 2.2 API Call Entry: Phases A, B, and C

Every Lua-callable API function, method, and metamethod enters through a single universal C-trampoline split into three strictly separated stack phases:

```mermaid
sequenceDiagram
    participant VM as Lua 5.4 VM
    participant TR as C-Trampoline (trivially destructible locals only)
    participant AB as runApiCall() [Phase A + Phase B]
    participant HOST as ScriptHostImpl::ScriptCallStorage
    participant C as finishApiCall() [Phase C]

    VM->>TR: lua_CFunction(L)
    TR->>AB: Enter C++ frame (destructors allowed)
    Note over AB: Phase A: Non-raising Lua reads only<br/>(no lua_pushstring, no luaL_check*, no lua_tolstring on numbers)<br/>Populate ScriptCall arguments + raw-access JSON tables
    Note over AB: Phase B: Invoke bool (*Run)(ScriptCall&)<br/>Ordinary C++ making ZERO Lua calls<br/>Write outputs or error string to Host storage
    AB-->>HOST: Store typed results / error text
    AB-->>TR: Return (ALL C++ destructors run cleanly!)
    TR->>C: finishApiCall(L, host) [trivially destructible locals only]
    Note over C: Phase C: Read Host storage by pointer/ref<br/>Push Lua results (may raise OOM) OR lua_error()
    C-->>VM: Return result count or longjmp safely
```

1. **Phase A (Non-Raising Argument Extraction):** Reads and type-checks arguments against `ScriptApiFunction::Params` using **only** Lua C API calls guaranteed never to raise: `lua_gettop`, `lua_type`, `lua_typename`, `lua_toboolean`, `lua_isinteger`, `lua_tonumberx`, `lua_tointegerx`, `lua_tolstring` (**strictly** after verifying `lua_type == LUA_TSTRING`, because `lua_tolstring` on a number allocates and can raise), `lua_touserdata`, `lua_topointer`, `lua_getmetatable`, `lua_rawequal`, `lua_rawlen`, `lua_rawgeti`, `lua_rawget` (with pre-pushed key), `lua_next`, `lua_pushvalue`, `lua_pushnil`, `lua_settop`/`lua_pop`, `lua_checkstack` (returns `0` instead of raising), `lua_getstack`, and `lua_getinfo("Sl")`. Forbidden functions (`lua_pushstring`, `lua_newtable`, `lua_newuserdatauv`, `lua_getfield`, `lua_setfield`, `lua_gettable`, `lua_len`, `lua_concat`, `lua_call`, `luaL_check*`, `luaL_error`) are banned from Phase A. Plain values, string views into Lua stack strings, and raw-traversed tables (capped at `MaxScriptTableDepth = 32`, `MaxScriptTableValues = 100,000`) are stored in `ScriptCall`.
2. **Phase B (Pure C++ Implementation):** Executes `bool (*Run)(ScriptCall&)`—normal C++20 code that may freely allocate and use destructors, but makes **zero Lua API calls**. Return values or error messages are written into reusable host-owned `ScriptCallStorage` buffers. Both Phase A and Phase B live inside `runApiCall()`, which returns before Phase C begins—guaranteeing every C++ destructor has already run.
3. **Phase C (Raising Result Push / Error Raise):** `finishApiCall()` holds only trivially destructible locals and reads host storage strictly by pointer/reference without copying. Pushing strings or tables may raise an out-of-memory `longjmp`, or `lua_error` may raise a Phase B failure—and zero C++ destructors exist on the unwound stack.
4. **No Finalizer Re-entrancy:** `setmetatable` explicitly forbids `__gc` metamethods and engine userdata carry no finalizers, so garbage collection during a Phase C push can never re-enter user script code or corrupt `ScriptCallStorage`. The sole exception—`require` loading a module—executes the module chunk *after* `ScriptCallStorage` has been consumed.

---

## 3. Registry-Driven API & Context Gating (`scriptapi.h`, `api*.cpp`)

Every global function (`print`, `sim.time`), userdata method (`Vec3:length`, `Entity:get`), and metamethod (`Vec3.__add`) is declared **once** in the static `ScriptApiFunction` registry (`getScriptApi()`).

Each entry specifies:

- **Signature & Types:** `Name`, `Doc`, `Params`, `Returns` (bitmask of `ScriptValueType`: `NIL`, `BOOLEAN`, `NUMBER`, `INTEGER`, `STRING`, `TABLE`, `VEC3`, `QUAT`, `ENTITY`, `FUNCTION`, `ANY`), `Optional`, `Variadic`, and `WantsCaller` (captures calling file/line for log helpers).
- **Executable Example:** Real Lua statements executed continuously by `scriptapi_test`.
- **Context Bitmask (`Contexts`):** Controls which Lua states expose the symbol:
  - `ScriptInRun` (`1`, `"run"`): Entity `ScriptComponent` runs inside `msim-editor`.
  - `ScriptInEditor` (`2`, `"editor"`): Automation scripts invoked via `script.run` or `--script` (grants `editor.exec` and read-only scene inspection; `MutableScene` is `nullptr` so document mutations must flow through `CommandRegistry`).
  - `ScriptInRuntime` (`4`, `"runtime"`): Entity `ScriptComponent` runs inside standalone `msim-runtime`.

This single table drives runtime Phase A argument validation, context symbol registration, the `script.api` editor command, generated Lua API documentation, and automated coverage tests.

---

## 4. Deterministic Sandbox & Resource Bounds (`scripthost.h`, `luastate.cpp`)

`ScriptHost` creates an isolated sandboxed Lua state per simulation run or editor automation invocation.

### 4.1 Stripped Standard Library & Confined `require`

- **Permitted Libraries:** Only `base`, `string`, `table`, `math`, `utf8`, and `coroutine` are opened.
- **Removed Functions:** `dofile`, `loadfile`, and `string.dump` are stripped; `load` accepts UTF-8 text chunks only (rejecting binary Lua bytecode that could bypass VM safety); `setmetatable` rejects `__gc`.
- **Confined `require`:** Resolves modules strictly through the active `FileSource` (`DirectoryFileSource(root, confined=true)` in editor—resolving symlinks and refusing escapes outside the project root; `PackFileSource` in runtime) with a `MaxScriptFileBytes = 1 MiB` cap per file.

### 4.2 Memory, Instruction & C-Loop Budgets

| Bound / Mechanism | Default / Limit | Architectural Purpose |
|---|---|---|
| **Custom Allocator Cap (`MemoryBytes`)** | Default `64 MiB` (`1 MiB` – `1 GiB`) | Rejects allocations exceeding budget and returns `ScriptErrorKind::MEMORY`. |
| **VM Instruction Hook (`CallInstructions`)** | Default `10,000,000` (`1,000` – $2^{40}$), polled every `ScriptHookInterval = 1,000` ops | Deterministic execution cap returning `ScriptErrorKind::BUDGET`. Because instructions are counted rather than wall-clock timed, a runaway loop aborts at the exact same instruction on every machine. (`WallSeconds` is honored *only* in `EDITOR` context.) |
| **Hardened `xpcall` & `coroutine.wrap`** | Replaced wrappers | Prevent error handlers or nested coroutines from clearing or bypassing the instruction-budget hook. |
| **Pre-Charged C-Loop Functions** | 1 instruction per 16 bytes or per element | Prevents scripts from hiding unbounded work inside C standard library loops before the VM hook fires. |
| **`string.rep` Cap** | `MaxScriptStringBytes = 16 MiB` | Prevents single-call memory exhaustion bombs. |
| **Pattern Matching Guard** | `MaxScriptPatternBytes = 256`, worst-case backtracking $(n+1)^{q+1} \le 10^9$ | Prevents catastrophic regex/pattern backtracking DoS. |
| **Table Ops & Deterministic Sort** | `MaxScriptTableRange = 16,777,216` elements | Replaces Lua's stock `table.sort` (whose pivot selection calls C `time()`/`clock()`) with a **deterministic heap sort**. |
| **Structured Error Reporting** | `ScriptErrorKind`: `NONE`, `SYNTAX`, `LOAD`, `RUNTIME`, `ARGUMENT`, `BUDGET`, `MEMORY` | Captures file, line, entity UUID/name, callback name, and formatted diagnostic (`formatScriptError`). Max `MaxScriptLogLinesPerCall = 1,000` log lines per callback. |

### 4.3 Bit-for-Bit Determinism Proof (`scriptdeterminism_test`)

Combining five guarantees—(1) compile-time fixed Lua hash seed `0x6d736531u`, (2) per-run seeded `math.randomseed`, (3) deterministic heap sort for `table.sort`, (4) instruction-count budgets instead of wall-clock timers during runs, and (5) strict scene-order callback dispatch—ensures that scripted simulations produce **bit-for-bit identical `.msimres` SHA-256 recordings** across repeated runs, different frame/step chunkings, separate OS processes, and between `msim-editor` and `msim-runtime`.

---

## 5. Simulation Lifecycle (`scriptrun.h`), Inline Block Scripts (`blockscript.h`) & Editor Bridge

### 5.1 `ScriptRun` & Unified Startup (`startScriptedRun`)

`ScriptRun` implements `SimRunHooks` and manages up to **4,096** per-entity script instances ordered canonically by `Scene::GetEntitiesInOrder()`. Both `msim-editor` and `msim-runtime` launch simulations through the shared helper `startScriptedRun`, which always attaches **`ScriptRun` first** and **`BlockRun` (wired with `LuaBlockScriptEvaluator`) second**.

Per-run callback ordering is strictly deterministic:

1. **Startup:** `on_create()` for every scripted entity in scene order $\to$ `on_start()` in scene order.
2. **Per Fixed Simulation Step (`OnStep`):**
   - Dispatch `on_collision_begin(contact)` and `on_collision_end(contact)` for Jolt events produced on the step;
   - Invoke `on_fixed_update(dt)` in scene order;
   - Flush queued entity creations/destructions (supporting up to **16 nested creation cascades**);
   - Commit accumulated entity wrenches into `SimModel::SetScriptForce`.
3. **Per Presentation Frame:** Invoke `on_update(dt)` (for visual/UI/camera scripts) followed by deferred entity flush.
4. **Teardown:** Invoke `on_destroy()` in **reverse scene order**.

### 5.2 Inline Signal Block Scripting (`blockscript.h`) & Static Validation (`scriptcheck.h`)

- **`LuaBlockScriptEvaluator` (`blockscript.h`):** Implements `mse::analysis`'s pure-virtual `BlockScriptEvaluator` interface so `BlockKind::SCRIPT` blocks execute inside an isolated, maximally stripped sandbox exposing only `step(t, dt, u, state)` and optional `init(state)`—with zero access to `sim`, `scene`, or `editor` mutation APIs.
- **Static Checking (`scriptcheck.h`):** `checkScript`, `describeScript`, and `checkSceneScripts` syntax-check, inspect exported properties/callbacks, and validate scene scripts without launching a simulation.
- **Editor Scripting Bridge (`ScriptEditorBridge`):** In `EDITOR` context, scripts cannot mutate `Scene` directly; instead, `editor.exec(command, params)` routes every mutation through `CommandRegistry`, inheriting full JSON Schema validation, `--sandbox-dir` enforcement, and atomic `UndoStack` recording.

---

**Next:** [Vulkan/NVRHI PBR Rendering Pipeline & Mechanism Visualization](rendering-pipeline.md) | **Previous:** [Physics (Jolt), Simulation Bridge, Force System & Signal Blocks](simulation-physics-signals.md)
