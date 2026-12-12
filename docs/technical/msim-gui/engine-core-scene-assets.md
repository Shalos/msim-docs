# Core, Scene ECS, Reflection, Assets & File Formats

The bottom three layers of `mse_engine`—`core`, `scene`, and `asset`—form the **shared data foundation** consumed by both the headless simulation branch (`physics <- sim <- analysis <- script`) and the GPU presentation branch (`render <- app`). They enforce deterministic serialization, double-precision modeling, untrusted-input hardening, and unified virtualized file access across editor projects and packed standalone runtimes.

---

## 1. `mse::core` (`msim-gui/engine/include/mse/core/`)

`core` exposes no graphics, physics, or scripting types in its public headers (only `json.h` exposes `nlohmann::ordered_json`).

### 1.1 Foundational Infrastructure

| Header | Core Symbols | Architectural Role & Guarantees |
|---|---|---|
| `log.h` | `Log`, `MemoryLogSink`, `Log::SetFixedClock` | Process-wide mutex-guarded logger (locked because Vulkan validation callbacks may execute on driver threads). Supports `stderr`, file, and bounded ring-buffer sinks, plus `--fixed-log-clock` for deterministic headless test/screenshot logs. |
| `asserts.h` | `MSE_ASSERT` | Contracts for programmer invariants; runtime failures never throw exceptions. |
| `uuid.h` | `Uuid` | 128-bit unique entity/state identifiers; seedable via `--uuid-seed` for deterministic test and automation replay. |
| `frametime.h`, `args.h`, `version.h` | `FrameTimer`, `MSE_VERSION`, `MSE_MSIM_CORE_VERSION` | High-resolution frame timing, CLI parsing, and compiled version metadata. |
| `fileio.h` | Atomic whole-file write helpers | Writes to an exclusive temporary `<name>.<pid>-<n>.part` file and atomically renames it over the target so crashes never leave half-written scenes or packs. |
| `checksum.h` | `crc32`, `Sha256`, `sha256Hex` | Reflected zlib/PNG CRC-32 (polynomial `0xEDB88320`) for format integrity checks and SHA-256 for `.msimres` and `.msimpak` content identity. |
| `events.h`, `keycodes.h`, `input.h`, `layer.h`, `layerstack.h`, `window.h` | `Event`, `findKeyCode`, `Layer`, `LayerStack`, `Window` | Input event taxonomy, GLFW key-name lookup, layered application lifecycle (`OnEvent`, `OnUpdate`, `OnImGui`, `OnRender`), and GLFW + Vulkan surface window wrapper. |
| `netsocket.h` | `NetSocket`, `MaxUdpDatagramBytes` | Zero-dependency, non-blocking UDP/TCP socket wrapper (`engine/src/core/netsocket.cpp`) with opaque handle storage and zero background threads. |

### 1.2 Hardened Deterministic JSON (`json.h`)

`mse::Json` aliases `nlohmann::ordered_json` so key insertion order is preserved deterministically across save/load/save cycles, RPC responses, and diff comparisons.

- **Pre-Scan DoS Protection (`parseJson`):** Before invoking the non-throwing JSON parser, a lightweight linear pre-scan enforces maximum nesting depth $\le 128$ and maximum members per object $\le 10{,}000$, preventing stack overflow and $O(n^2)$ insertion degradation on untrusted `ordered_json` objects.
- **Exact IEEE 754 Round-Trip Formatting (`formatJson`):** Double-precision numbers are emitted using shortest exact round-trip formatting that always includes a decimal point or exponent (e.g., `3.0`, preserving signed zero `-0.0`), guaranteeing lossless numeric round-trips.
- **Safe Extraction:** External JSON payloads are read strictly via `jsonFind`, `jsonToDouble`, `jsonToInt`, `jsonToBool`, and `jsonToString`—never via unchecked operator indexing that can throw.

### 1.3 Symbolic Expression Engine & Forward-Mode AD (`expression.h`)

`mse::Expression` compiles symbolic time expressions $f(t)$ (for motion drivers) and multi-variable expressions $f(t, u_1, \dots, u_k)$ (for `BlockKind::EXPRESSION`, derived plot signals, and parameter-dependent drivers) into a compact postfix bytecode program.

- **Analytical Derivatives:** During `Evaluate()`, the VM executes **forward-mode automatic differentiation**, propagating value, first derivative, and second derivative triplets $(f, f', f'')$ through every operation with **zero heap allocation**. This feeds `msim-core`'s context-pointer driver callbacks directly with exact $\dot{f}(t)$ and $\ddot{f}(t)$ (eliminating finite-difference noise in kinematic and dynamic constraints).
- **Supported Grammar:** Binary/unary `+ - * / ^`, functions `sin`, `cos`, `tan`, `asin`, `acos`, `atan`, `atan2`, `sinh`, `cosh`, `tanh`, `exp`, `log`, `log10`, `sqrt`, `abs`, `pow`, `min`, `max`, `step`, mathematical constants `pi` and `e`, and named parameters/variables.
- **Compile-Time Bounds:** Maximum source length 4096 bytes, maximum parser nesting depth 64, and maximum evaluation stack depth 64.

### 1.4 Unified Virtual File Access (`filesource.h`)

All scene-relative file reads—`.msim`/`.msimb` documents, glTF models plus their external buffers/images, PBR textures, `.hdr` environments, Lua scripts, and Lua `require` modules—route through the single abstract interface `mse::FileSource` (`Stat`, bounded `Read`, `Describe`):

```mermaid
flowchart LR
    CALLERS["Scene Loader | AssetRegistry<br/>glTF Importer | ScriptHost (require)"] --> FS["mse::FileSource<br/>(Stat / Read / Describe)"]

    FS --> DIR_UN["DirectoryFileSource(root, confined=false)<br/>Editor assets (relative paths + optional --sandbox-dir fence)"]
    FS --> DIR_CON["DirectoryFileSource(root, confined=true)<br/>Editor Lua scripts (symlinks resolved, confined to project root)"]
    FS --> REC["RecordingFileSource(inner)<br/>Exporter proxy: records exact asset closure<br/>(up to 65,536 files / export byte cap)"]
    FS --> PACK["PackFileSource(PackReader)<br/>Standalone runtime: zero filesystem access"]
```

This single interface guarantees that `msim-runtime` never touches the host filesystem for scene data, while `Exporter::cookPack` can discover the exact transitive closure of every asset read by a model simply by wrapping a `DirectoryFileSource` inside `RecordingFileSource`.

### 1.5 Zero-Dependency Non-Blocking Sockets (`netsocket.h`)

`mse::NetSocket` (`msim-gui/engine/include/mse/core/netsocket.h`, `engine/src/core/netsocket.cpp`) provides the cross-platform transport primitive beneath the network output sinks (`socket_output`, `mqtt_output`, and `ros2_output`):

- **Zero External Libraries & Zero Header Leakage:** Links only `ws2_32` privately on Windows and zero extra libraries on POSIX/Linux/macOS. `netsocket.h` includes no OS socket headers (`winsock2.h`, `sys/socket.h`, etc.), storing an opaque `uintptr_t` handle inside a move-only RAII type.
- **Deterministic Non-Blocking Execution:** Runs synchronously on the simulation thread with **zero background threads**, no internal send/receive queues, and no exceptions. `OpenUdp()` pre-connects the UDP socket (enabling `SO_BROADCAST` for `255.255.255.255` / `*.255` hosts and enforcing `MaxUdpDatagramBytes = 65000`) so `SendUdp()` performs zero address lookups and zero heap allocations per step; `ConnectTcp()` sets `TCP_NODELAY`, suppresses `SIGPIPE`, uses bounded `select()` deadlines, and `SendTcpNonBlocking()` fails immediately on `WouldBlock` when `pollTimeoutMs == 0` so stepping never stalls. `Close()` performs a graceful TCP `shutdown()` + non-blocking drain so queued protocol teardown frames are not truncated by a `RST`.

See [External Output Sinks & C/C++ SDK](external-io-and-sdk.md) for the complete transport, framing, MQTT 3.1.1, and ROS 2 protocol specifications.

---

## 2. `mse::scene` — EnTT ECS, Reflection & Modeling Rules (`msim-gui/engine/include/mse/scene/`)

### 2.1 Coordinate Conventions & Precision

- **ECS Backend:** EnTT `v3.16.0` (`entt::registry`) wrapped by `mse::Scene` (`scene.h`).
- **World Frame:** Right-handed Cartesian coordinates with **$+Y$ up** by default.
- **Planar Convention:** Planar (`2D`) models live in the $XY$ plane and rotate about $+Z$; angles are stored internally in radians.
- **Double Precision:** `Vec3 = glm::dvec3`, `Vec4 = glm::dvec4`, `Quat = glm::dquat`, and `Mat4 = glm::dmat4`, ensuring authored model dimensions, masses, inertias, and transforms reach `msim-core` without float truncation.
- **Canonical Entity Ordering:** `Scene` maintains an explicit UUID-to-entity lookup map and ordered root/child lists. `Scene::GetEntitiesInOrder()` traverses the hierarchy depth-first, defining the canonical deterministic order used by `.msim`/`.msimb` serialization, `SimModel` construction, and `ScriptRun` execution.
- **Isolation & Bounds:** `Scene::Clone()` creates a deep isolated copy for `SimRunner` and playback so running a simulation never mutates the authored document. `Scene::DuplicateEntity()` clones subtrees while remapping internal UUID references. Scene limits cap documents at **1,000,000 entities** and **256 hierarchy levels**.

### 2.2 Complete Catalog of All 22 Components & `SimSettings` (`components.h`)

Every entity in `mse::Scene` carries the four core structural components plus any combination of 18 domain components, alongside document-level `SimSettings`, `SceneStates`, and opaque editor JSON (`plots`, `spectrum`, `groups`, `parameter_nodes`):

| Category | Components (22 total) | Key Fields & Enumerations |
|---|---|---|
| **Core (4, every entity)** | `IdComponent`, `NameComponent`, `HierarchyComponent`, `TransformComponent` | 128-bit `Uuid`, UTF-8 name, ordered `Parent`/`Children` UUIDs, local `Position` (`Vec3`), `Rotation` (`Quat`), `Scale` (`Vec3`). |
| **Visual & Rendering (6)** | `MeshComponent`, `MaterialComponent`, `LightComponent`, `CameraComponent`, `EnvironmentComponent`, `VisualComponent` | glTF/primitive asset path & submesh; metallic-roughness PBR + 5 texture slots + emissive strength + `AlphaMode` (`SOLID`, `MASK`, `BLEND`) + `DoubleSided`; `LightType` (`DIRECTIONAL`, `POINT`, `SPOT`); `CameraProjection` (`PERSPECTIVE`, `ORTHOGRAPHIC`); HDRI + exposure + `Tonemapper` (`ACES`, `AGX`) + SSAO + shadow distance; `VisualMode` (`AUTO`, `CUSTOM`, `HIDDEN`) & `VisualShape` (`BOX`, `CYLINDER`, `SPHERE`, `CAPSULE`). |
| **Multibody Mechanics (7)** | `BodyComponent`, `JointComponent`, `DriverComponent`, `SpringDamperComponent`, `ForceComponent`, `PointOfInterestComponent`, `AttachmentPointComponent` | `Body` (`Ground`, `Mass`, `Inertia`, initial velocities, constant `Force`/`Torque`, `Gravity` flag, planar exact `UseAngle`/`Angle`); 7 `JointType` values (`REVOLUTE`, `PRISMATIC`, `FIXED`, `SPHERICAL`, `CYLINDRICAL`, `DISTANCE`, `UNIVERSAL`); 7 `DriverCoordinate` values (`X`, `Y`, `Z`, `PHI`, `E1`, `E2`, `E3`); translational `SpringDamper`; 7 `ForceType` values (`GRAVITY`, `APPLIED_FORCE`, `APPLIED_TORQUE`, `TORSIONAL_SPRING_DAMPER`, `BUSHING`, `DRAG`, `FRICTION`) + `ForceFrame` (`WORLD`, `LOCAL`); `PointOfInterest` body-local probe; `AttachmentPoint` local frame & axis. |
| **Collision, Scripting, Bindings, Signals & Layout (5)** | `ColliderComponent`, `ScriptComponent`, `BindingsComponent`, `BlockComponent`, `NodeLayoutComponent` | 7 `ColliderShape` values (`SPHERE`, `BOX`, `CAPSULE`, `CYLINDER`, `CONVEX_HULL`, `MESH`, `PLANE`) & `ColliderResponse` (`NONE`, `PENALTY`); Lua script asset + exposed `PropertyList`; parameter-to-field `Bindings`; **37 `BlockKind` values** (incl. 4 external output sinks), **10 `ActuatorQuantity` values**, **5 output enums** (`BlockOutputFormat`, `BlockIoErrorPolicy`, `SocketProtocol`, `Ros2Transport`, `Ros2MessageType`), `MaxBlockInputs = 8`, `MaxSignalWidth = 16`, `MaxOutputChannels = 64`; 2D diagram coordinates (`NodeLayoutComponent`, stripped on runtime export). |
| **Document Settings** | `SimSettings` | `ModelDimension` (`PLANAR`, `SPATIAL`), `AnalysisType` (`KINEMATIC`, `DYNAMIC`), `UnitPreset` (`CUSTOM`, `IPS`, `FPS`, `MKS`, `MMGS`), `AngleUnit` (`DEGREES`, `RADIANS`), gravity vector, step size, duration, Baumgarte stabilization parameters, kinematic tolerance, and user `PropertyList` parameters. |

### 2.3 Single-Source-of-Truth Reflection (`reflection.h` / `reflection.cpp`)

Rather than duplicating component field definitions across serialization, UI inspectors, undo/redo, scripting, and validation, `engine/src/scene/reflection.cpp` defines every component and `SimSettings` field **once**.

Each field descriptor declares:

- **Identity & Grouping:** Canonical wire name, display label, UI group, and inline documentation string.
- **Type & Bounds:** `bool`, `int` (`int64_t`), `double`, `vec3`, `vec4`, `quat`, `string`, `asset`, `expression`, `enum`, `uuid`, `entity`, `entities` (`EntityList`), or `properties` (`PropertyList`), with `UnitKind` and min/max numeric constraints.
- **Applicability Metadata:** `ModeMask` (`ModePlanarKinematic = 1`, `ModePlanarDynamic = 2`, `ModeSpatialKinematic = 4`, `ModeSpatialDynamic = 8`), `PlanarUse` axis mask, conditional enable predicates (`When`, `UnlessSet`), `BodyField` (`Fixes`), `OmittedAtDefault`, and `FieldBinding` (`NONE`, `START`, `RUN`).
- **Type-Erased Accessors:** Uniform getters and setters operating on `FieldValue`.

Six distinct subsystems consume this single table:

```mermaid
flowchart TD
    REFL["engine/src/scene/reflection.cpp<br/>Single Field & Component Metadata Table"]
    REFL --> SER[".msim (JSON) & .msimb (Binary)<br/>Deterministic Serialization"]
    REFL --> CMD["CommandRegistry & UndoStack<br/>field.set / component.add / SceneEdit"]
    REFL --> VAL["scenevalidation.h & fieldbinding.h<br/>Range, Type, Mode & Binding Checks"]
    REFL --> UI["Editor Inspector Panel<br/>Auto-generated Widgets, Units & Visibility"]
    REFL --> LUA["Lua Scripting API<br/>Entity:get(comp, field) / Entity:set(...)"]
    REFL --> DOC["Component Reference Generation<br/>Schema & Documentation Parity"]
```

### 2.4 Modeling Subsystems in `mse::scene`

- **Attachment Points (`attachment.h`):** `resolveAttachmentPoint` maps an `AttachmentPointComponent` below a body entity into body-local coordinates:
  1. Relative position $P$ scaled by the body scale and any intermediate hierarchy scales.
  2. Axis vector $A$ rotated by the relative orientation (skipping quaternion multiplication when the quaternion is identity for bit-exactness).
  3. Second axis point $Q = P - A$, directly matching `msim-core`'s joint axis convention $\mathbf{s} = P - Q$.
  Because `SimModel` building, pre-run validation, `MechanismOverlay`, `MechanismShapes`, and initial camera framing all call `resolveAttachmentPoint`, visual joint glyphs are guaranteed to coincide with solver constraint geometry.
- **Gravity Resolution (`gravity.h`):** `resolveSceneGravity` sums all enabled `ForceType::GRAVITY` entities if any gravity force entities exist in the scene (yielding zero if all present gravity entities are disabled); otherwise it falls back to `SimSettings.gravity` (masking $Z$ to $0$ in planar models).
- **Parameter Bindings (`fieldbinding.h`):** Parses keys of the form `<Component>.<field>` or `<Component>.<field>.<x|y|z>` inside `BindingsComponent::Fields`, validates that the target field permits `FieldBinding::START` or `FieldBinding::RUN` and stays within reflection bounds, and evaluates bound numeric values via `getBoundValue`.
- **Signal Block Rules & Width Inference (`blockrules.h`, `blockwidths.h`, `signalports.h`):**
  - `blockrules.h` defines input arity (`getBlockInputCount`), external output classification (`isExternalOutputBlock`), output presence (`hasBlockOutput`: all kinds except `SCOPE`, `ACTUATOR`, and the 4 external output sinks), delaying-block classification (`isDelayingBlock`: `INTEGRATOR`, `LOW_PASS`, `UNIT_DELAY`, `TIME_DELAY`), `checkBlock`, `checkBlockElements` (**E7**), `checkActuators`, and `findDriversUsingParameter`.
  - `blockwidths.h` implements `inferBlockWidths`, a monotone lattice worklist (`UnknownWidth (0) < 1..16 < OverflowWidth (17) < InvalidWidth (18)`) plus iterative Tarjan strongly connected components that resolves vector signal widths ($1 \dots 16$) without persisting them in scene files, enforces the `MaxOutputChannels = 64` combined channel cap on external output sinks while gathering qualified channel labels, and diagnoses width errors **E1–E6** (detailed in [Physics, Simulation Bridge & Signal Blocks](simulation-physics-signals.md)).
  - `signalports.h` computes entity signal ports directly from scene components via `getSignalProperties` (verified identical to `SignalCatalogue`).
- **Saved Pose States (`state.h`):** `SceneStates` stores up to `MaxStateSnapshots = 64` named `SimStateSnapshot` entries (each holding up to `MaxStateBodies = 4096` non-ground `BodyStateEntry` records: `EntityId`, `Name`, `Position`, unit `Rotation`, unwrapped planar `Angle`, `LinearVelocity`, and `AngularVelocity` [body-local $\boldsymbol{\omega}'$ in 3D, $(0, 0, \omega_z)$ in 2D]) plus an optional active `StartState` UUID (nil selects the built-in `"Model definition"`).
- **Scene Validation (`scenevalidation.h`):** Validates entity/UUID referential integrity, hierarchy acyclicity, reflection ranges, bindings, block wiring, ROS 2 message channel-count compatibility, and state snapshots before persistence or execution.

### 2.5 External Signal Output Sink Schema & Validation (`BlockComponent`)

`BlockKind` defines **37** block kinds (`0..36`), where indices `33..36` are the four external output sinks: `FILE_OUTPUT` (`"file_output"`), `SOCKET_OUTPUT` (`"socket_output"`), `MQTT_OUTPUT` (`"mqtt_output"`), and `ROS2_OUTPUT` (`"ros2_output"`). They introduce **5 new enumerations** in `msim-gui/engine/include/mse/scene/components.h`:

| Enum (`uint8_t`) | Enumerators (`wire_name`) |
|---|---|
| `BlockOutputFormat` | `CSV` (`"csv"`), `TSV` (`"tsv"`), `JSON_OBJECT` (`"json_object"`), `JSON_ARRAY` (`"json_array"`), `BINARY_F64` (`"binary_f64"`), `BINARY_F32` (`"binary_f32"`) |
| `BlockIoErrorPolicy` | `WARN_DROP` (`"warn_drop"`), `FAIL_RUN` (`"fail_run"`) |
| `SocketProtocol` | `UDP` (`"udp"`), `TCP_CLIENT` (`"tcp_client"`) |
| `Ros2Transport` | `ROSBRIDGE` (`"rosbridge"`), `UDP_JSON` (`"udp_json"`) |
| `Ros2MessageType` | `FLOAT64_MULTI_ARRAY` (`"float64_multi_array"`), `FLOAT64` (`"float64"`), `VECTOR3` (`"vector3"`), `TWIST` (`"twist"`), `WRENCH` (`"wrench"`), `POSE` (`"pose"`), `JOINT_STATE` (`"joint_state"`), `IMU` (`"imu"`) |

`BlockComponent` carries **22** output fields in the `"Output"` reflection group (`engine/src/scene/reflection.cpp`), all marked `.OmitDefault()` so existing `.msim`/`.msimb` documents serialize byte-identically when external output sinks are not used:

| C++ Member | JSON Key | Type | Default | Bounds / Max Length | Applicability Mask (`kind`) |
|---|---|---|---|---|---|
| `OutputFields` | `output_fields` | `std::string` | `""` | `1024` B | All 4 (`ExternalOutputBlocks`) |
| `OutputInterval` | `output_interval` | `double` | `0.0` | `[0.0, 1e6]` (`TIME`) | All 4 (`ExternalOutputBlocks`) |
| `OutputFormat` | `output_format` | `BlockOutputFormat` | `CSV` | 6 enum values | `FILE`, `SOCKET`, `MQTT` (`FormattedOutputBlocks`) |
| `IncludeTime` | `include_time` | `bool` | `true` | — | `FILE`, `SOCKET`, `MQTT` (`FormattedOutputBlocks`) |
| `OnError` | `on_error` | `BlockIoErrorPolicy` | `WARN_DROP` | 2 enum values | All 4 (`ExternalOutputBlocks`) |
| `FilePath` | `file_path` | `std::string` | `""` | `512` B | `FILE_OUTPUT` |
| `FileAppend` | `file_append` | `bool` | `false` | — | `FILE_OUTPUT` |
| `WriteHeader` | `write_header` | `bool` | `true` | — | `FILE_OUTPUT` |
| `FlushEachStep` | `flush_each_step` | `bool` | `false` | — | `FILE_OUTPUT` |
| `Host` | `host` | `std::string` | `"127.0.0.1"` | `256` B | `SOCKET`, `MQTT`, `ROS2` (`NetworkOutputBlocks`) |
| `Port` | `port` | `int32_t` | `0` | `[0, 65535]` | `SOCKET`, `MQTT`, `ROS2` (`NetworkOutputBlocks`) |
| `SocketProto` | `socket_protocol` | `SocketProtocol` | `UDP` | 2 enum values | `SOCKET_OUTPUT` |
| `Delimiter` | `delimiter` | `std::string` | `"\\n"` | `64` B | `SOCKET_OUTPUT` |
| `Topic` | `topic` | `std::string` | `"msim/signals"` | `256` B | `MQTT`, `ROS2` (`TopicOutputBlocks`) |
| `ClientId` | `client_id` | `std::string` | `"msim"` | `128` B | `MQTT_OUTPUT` |
| `Qos` | `qos` | `int32_t` | `0` | `[0, 1]` | `MQTT_OUTPUT` |
| `Retain` | `retain` | `bool` | `false` | — | `MQTT_OUTPUT` |
| `Username` | `username` | `std::string` | `""` | `128` B | `MQTT_OUTPUT` |
| `Password` | `password` | `std::string` | `""` | `128` B | `MQTT_OUTPUT` |
| `Ros2Proto` | `ros2_transport` | `Ros2Transport` | `ROSBRIDGE` | 2 enum values | `ROS2_OUTPUT` |
| `Ros2MsgType` | `ros2_message_type` | `Ros2MessageType` | `FLOAT64_MULTI_ARRAY` | 8 enum values | `ROS2_OUTPUT` |
| `FrameId` | `frame_id` | `std::string` | `"world"` | `128` B | `ROS2_OUTPUT` |

When `port == 0`, `BlockRun::OnPrepare` resolves protocol defaults automatically (`9000` for `SOCKET_OUTPUT`, `1883` for `MQTT_OUTPUT`, `9090` for `ROS2_OUTPUT`).

**Validation Rules (`blockrules.cpp`, `blockwidths.cpp`, `scenevalidation.cpp`):**

- **Arity & Channel Cap:** Must wire `1..8` non-sink inputs (`hasBlockOutput == false` prevents wiring any sink downstream); total combined scalar channels across wired inputs (after `Block.elements` scalar selection) must satisfy $\le \text{MaxOutputChannels} = 64$ (`ERROR` on `"inputs"`).
- **Interval & Port Bounds:** `output_interval` must be finite and $\ge 0.0$ (`ERROR` on `"output_interval"`, reflection cap `1e6`); `port` on network sinks must lie in `[0, 65535]` (`ERROR` on `"port"`).
- **Empty Target Warnings:** Empty `file_path` (`FILE_OUTPUT`), empty `host` (`SOCKET_OUTPUT`, `MQTT_OUTPUT`, `ROS2_OUTPUT`), or empty `topic` (`MQTT_OUTPUT`, `ROS2_OUTPUT`) emit `WARNING` diagnostics indicating no data will be written or published.
- **MQTT Rules:** Publish `topic` containing wildcard characters `'+'` or `'#'` is rejected (`ERROR` on `"topic"`); `qos` must be `0` or `1` (`ERROR` on `"qos"`).
- **ROS 2 Channel-Count Warnings:** After width inference, `scenevalidation.cpp` checks fixed-width ROS 2 message types (`FLOAT64` = 1, `VECTOR3` = 3, `TWIST`/`WRENCH` = 6, `POSE` = 7, `IMU` = 10; `FLOAT64_MULTI_ARRAY` and `JOINT_STATE` are variable 1..64) and emits a `WARNING` on `"inputs"` if the wired channel count differs (missing channels are zero-padded and extra channels are ignored at runtime).

For full wire encoding, sandboxing, MQTT 3.1.1, and ROS 2 protocol details, see [External Output Sinks & C/C++ SDK](external-io-and-sdk.md).

---

## 3. `mse::asset` — Headless Asset Pipeline & Hardening (`msim-gui/engine/include/mse/asset/`)

`asset` converts external and procedural geometry, textures, and panoramas into GPU-ready CPU buffers without requiring a Vulkan context. Transforms and material parameters remain double-precision; vertex attributes and pixel arrays use single-precision floats or 8-bit/16-bit channels.

- **Image Decoding & Linear Mipmaps (`imagedata.h`):** `decodeImage` decodes PNG and JPEG bytes via `stb_image` after pre-checking image dimensions ($\le 8192$ per axis). Includes exact sRGB transfer functions and linear-light box-filtered `buildMipChain` so mipmap downsampling never darkens sRGB albedo textures.
- **Mesh Data & Procedural Primitives (`meshdata.h`, `meshprimitives.h`):**
  - `Vertex` is a tightly packed 64-byte structure (`position`, `normal`, `tangent + handedness`, `uv`, `color`) with automatic flat-normal and per-triangle UV tangent generation.
  - `meshprimitives.h` synthesizes eight built-in meshes addressable via `primitive:<name>`: `sphere`, `box`, `cylinder`, `capsule`, `plane`, `arrow`, `axis_triad`, and `spring_coil`.
- **Radiance HDR Panoramas (`hdrimage.h`):** Custom Radiance `.hdr` decoder and encoder supporting up to $8192 \times 4096$ linear RGB floating-point pixels (replacing `stb_image`'s HDR path for deterministic bounds enforcement).
- **Hardened glTF 2.0 / GLB Importer (`gltfimport.h`):** `importGltfFrom(FileSource&, ...)` parses `.gltf` and `.glb` via `cgltf v1.15`, supporting triangle lists, sparse accessors, metallic-roughness PBR materials (5 texture slots, emissive strength, alpha modes, double-sided), `KHR_lights_punctual`, and cameras. Every buffer offset, byte stride, accessor count, and decoded texel budget is overflow-checked against `ImportLimits` prior to allocation, and external URI references are restricted to relative paths within the active `FileSource`.
- **LRU Asset Cache (`assetregistry.h`):** `AssetRegistry` caches meshes, textures, HDRIs, and glTF scenes keyed by normalized asset path (`primitive:<name>`, `<path>`, `<gltf>#texture<N>`), reading exclusively via `FileSource`. Failed loads are memoized until `Reload()` clears them. Cache occupancy is bounded at **256 MiB** or **1024 entries**, incrementing `GetGeneration()` on every eviction or reload so `GpuCache` stays synchronized.
- **Scene Instantiation (`modelinstance.h`):** `instantiateModel` expands an imported glTF hierarchy into regular scene entities carrying `Transform`, `Mesh`, `Material`, `Light`, and `Camera` components.

---

## 4. File Formats Contract

`msim-gui` defines five versioned, integrity-checked, deterministic file formats. Every binary reader validates all counts, offsets, and bounds against the input buffer size *before* allocating heap memory.

| Extension | Format Name | Magic / Identification | Current Version | Integrity & Determinism | Key Bounds |
|---|---|---|---|---|---|
| **`.msim`** | Authoring Scene (JSON) | UTF-8 JSON (`format` / v1) | `1` | Canonical `sceneToJson` (`ordered_json`), exact round-trip doubles; byte-identical save/load/save. | `MaxSceneFileBytes = 64 MiB`, JSON depth $\le 128$, object members $\le 10{,}000$. |
| **`.msimb`** | Compiled Binary Scene | `MSIMB\r\n\x1A` | `1` | String table + tagged node tree mirroring `sceneToJson`; header & payload CRC-32. | 64 MiB file, 256 MiB decoded string text cap. |
| **`.msimres`** | Simulation Recording | `MSIMR\r\n\x1A` (+ `MSIMC\r\n\x1A` contacts) | `1`–`5` (auto-minimized) | Per-section CRC-32 (header, description, frames, contacts); `resultsChecksum` = SHA-256 of exact bytes. | 16 MiB JSON description, 16 MiB collider table, up to 1 GiB recording cap, 16,384 block values/frame. |
| **`.msimpak`** | Exported Asset & Scene Pack | `MSIMPAK\0` (+ `MSIMEXE\0` trailer) | `1` | Entries sorted by normalized name, zero timestamps/padding; header, index, per-entry CRC-32 + pack SHA-256. | 65,536 entries, 16 MiB index, 1024 B name, 4 GiB entry, 64 GiB total pack. |
| **`.msimstate`** | Standalone Pose Snapshot | JSON `format: "msim-state"` | `1` | Deterministic reflection/state JSON of `SimStateSnapshot` body poses & velocities. | Max 16 MiB file, up to 4096 bodies/snapshot. |

### 4.1 `.msim` and `.msimb` (`scenefile.h`)

Both the human-readable `.msim` and binary `.msimb` formats route through the exact same `sceneToJson` and `sceneFromJson` reflection pipelines. `.msimb` encodes the JSON tree into a deduplicated string table plus compact tagged binary nodes wrapped in header and payload CRC-32 checksums, reducing parse latency and size inside `.msimpak` packs while guaranteeing bit-identical round-trips back to `.msim`.

### 4.2 `.msimres` Recording Versions 1–5 (`resultsfile.h`)

`writeResults` emits a 48-byte little-endian header (magic `MSIMR\r\n\x1A`, version, sizes, and CRC-32 checksums for the description, frames, and header itself), followed by compact JSON `SimModelInfo`, raw IEEE 754 `double` frame blocks, and an optional contact section. Crucially, `writeResults` automatically selects the **lowest format version** capable of representing the recording so older tooling remains byte-compatible whenever newer features are unused:

| Version | Added Payload | Backwards Compatibility Rule |
|---|---|---|
| **v1** | Core multibody frames: time, $\mathbf{q}$, $\dot{\mathbf{q}}$, $\ddot{\mathbf{q}}$, applied & constraint forces, Lagrange multipliers $\boldsymbol{\lambda}$, position/velocity constraint errors, joint reaction forces on bodies $i$/$j$, and spring-damper length/rate/force. | Used whenever no contacts, signal blocks, or `ForceComponent` elements exist. |
| **v2** | Appends the contact section (`MSIMC\r\n\x1A`, collider table JSON + 120-byte `ContactEvent` array + independent CRC-32s). | Used when colliders/contacts exist without signal blocks or force elements. |
| **v3** | Appends scalar signal block outputs to every frame (`"blocks"` in description) plus optional contact section. | Used when all signal blocks have width 1 and no `ForceComponent` elements exist. |
| **v4** | Adds vector signal block widths `2..16` (`"width": n` in `"blocks"`, max 16,384 block values/frame). | Used when any signal block has width $> 1$ (without force elements). |
| **v5** | Inserts non-gravity `ForceComponent` 6-DOF wrench outputs (`forces * 6` doubles: $F_x, F_y, F_z, T_x, T_y, T_z$) immediately before block outputs in each frame; blocks (scalar/vector) and contacts are optional. | Used when non-gravity `ForceComponent` elements are present. |

### 4.3 `.msimpak` Pack Format & Appended-Executable Trailer (`pack.h`)

A `.msimpak` archive stores a deterministic, uncompressed (compression byte `0` reserved for future versions) bundle of every file needed to execute a scene without the editor.

- **Layout:** 40-byte header (`MSIMPAK\0`, version `1`, counts, index size, CRCs) $\to$ sorted index records (`PackRecordFixedBytes = 26` bytes + normalized relative UTF-8 name, rejecting absolute paths, `..`, backslashes, and Windows drive letters on all platforms) $\to$ contiguous, non-overlapping raw entry payloads.
- **Reserved Entries (`.msimpak/` prefix):** Every valid pack contains `.msimpak/scene.msimb` (`PackEntryKind::SCENE`), `.msimpak/info.json` (`PackEntryKind::INFO`), and `.msimpak/notices.txt` (`PackEntryKind::NOTICES`), plus all project assets/scripts as `PackEntryKind::FILE`.
- **`.msimpak/info.json` (`PackInfo`) Schema & Optional v1 Fields:** Version 1 packs require `format` (`"msimpak-info"`), `version` (`1`), `name`, `title`, `width` (`16..16384`), `height` (`16..16384`), `hud`, `seed`, `script_instructions`, `script_memory_mb`, `program_version`, and `msim_core_version`, alongside optional display keys `mechanism` (default `"auto"`) and `quality` (default `"high"`). In addition, v1 supports **11 optional runtime-behavior fields**—each **omitted from `info.json` whenever equal to its legacy default** so existing/default `.msimpak` packs remain **byte-for-bit identical** (preserving SHA-256 checksums):

| JSON Key | C++ `PackInfo` Field | Legacy Default (Omitted) | Range / Runtime Semantics |
|---|---|---|---|
| `visualization` | `bool Visualization` | `true` | `false`: launches headless real-time console/daemon runner (zero GLFW window, zero Vulkan device). |
| `controls` | `bool Controls` | `false` | `true`: displays the interactive bottom playback controls HUD (`##controls`). |
| `loop` | `bool Loop` | `false` | `true`: auto-restarts at `end_time` during `Advance()` (always forced `false` under `--verify`). |
| `start_paused` | `bool StartPaused` | `false` | `true`: windowed runtime starts paused at $t = 0$ (ignored in headless real-time mode). |
| `speed` | `double Speed` | `1.0` | `[0.01, 100.0]`: initial real-time playback speed multiplier. |
| `allow_external_outputs` | `bool AllowExternalOutputs` | `false` | `true`: enables File/Socket/MQTT/ROS 2 output sinks by default (always forced `false` under `--verify`). |
| `allow_camera_control` | `bool AllowCameraControl` | `true` | `false`: disables free-camera orbit/pan/zoom, `F` framing, and the HUD `Fit` button. |
| `fullscreen` | `bool Fullscreen` | `false` | `true`: opens borderless fullscreen on the primary monitor. |
| `vsync` | `bool VSync` | `true` | Composed with quality preset and CLI as `quality.VSync && info.VSync && !options.NoVsync`. |
| `infinite` | `bool Infinite` | `false` | `true`: runs continuously past `end_time` without stopping (always forced `false` under `--verify`). |
| `record` | `bool Record` | `true` | `false`: skips `SimRecording` and `ContactLog` appends for $O(1)$ memory (always forced `true` under `--verify`). |

- **Self-Contained Executable Trailer (`MSIMEXE\0`):** When exported as a standalone executable, the file layout is `[msim-runtime executable][.msimpak bytes][32-byte trailer]`. The 32-byte trailer (`makePackTrailer`, `findAppendedPack`) records the pack's starting byte offset, byte length, version `1`, and CRC-32. `getProgramEnd` parses 64-bit little-endian ELF section header tables or PE32/PE32+ section/certificate tables so `msim-runtime` can distinguish a plain unpacked executable from a truncated self-contained export (`PackError::TRUNCATED`).

---

**Next:** [Physics (Jolt), Simulation Bridge, Force System & Signal Blocks](simulation-physics-signals.md) | **Previous:** [Targets, Layering & Isolation Boundaries](index.md)
