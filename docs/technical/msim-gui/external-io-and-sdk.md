# External Output Sinks, Networking & C/C++ `msim_sdk`

`msim-gui` extends its deterministic signal-block graph with **four real-time external output sinks** (`file_output`, `socket_output`, `mqtt_output`, and `ros2_output`) and exposes the entire simulation runtime as a portable, zero-dependency **C99 / C++17+ shared library (`msim_sdk`)** paired with an automated C/C++ library and CMake exporter (`export.library`).

Because `NetSocket`, `outputformat`, `MqttClient`, `Ros2Client`, and `BlockRun` all reside inside `mse_engine` (the headless core library linked by `msim-editor`, `msim-runtime`, and `msim_sdk`), all four output sinks execute with identical framing, identical validation, **zero background threads**, and **zero per-step heap allocations** across the authoring editor, standalone executables, and embedded host applications.

### External Output Sinks in the Signal-Block System

`mse::BlockKind` (`msim-gui/engine/include/mse/scene/components.h`) defines **37** block kinds (indices `0`–`36`, fitting inside the 64-bit `EnableMask` in `reflection.cpp`). Indices `33`–`36` are the four external output sinks:

| Index | C++ Enumerator (`mse::BlockKind`) | Wire / JSON Name | Display Label | Default Port (`port == 0`) | Allowed Wire Formats |
|---:|---|---|---|---:|---|
| `33` | `FILE_OUTPUT` | `"file_output"` | File output | — | `csv`, `tsv`, `json_object`, `json_array`, `binary_f64`, `binary_f32` |
| `34` | `SOCKET_OUTPUT` | `"socket_output"` | TCP/UDP output | `9000` | `csv`, `tsv`, `json_object`, `json_array`, `binary_f64`, `binary_f32` |
| `35` | `MQTT_OUTPUT` | `"mqtt_output"` | MQTT output | `1883` | `csv`, `tsv`, `json_object`, `json_array`, `binary_f64`, `binary_f32` |
| `36` | `ROS2_OUTPUT` | `"ros2_output"` | ROS 2 output | `9090` | 8 typed ROS 2 message schemas (`ros2_message_type`) |

All four sinks share the following structural rules (`blockrules.h/.cpp`, `blockwidths.cpp`, `components.h`):

- **Sink-only topology (`hasBlockOutput == false`):** Each sink accepts **1 to 8** inputs (`MaxBlockInputs = 8`, supporting per-input 1-based scalar element selection via `Block.elements["u1".."u8"]`), combines up to **`MaxOutputChannels = 64`** total scalar channels across all wired inputs, and produces no output (`PlannedBlock::Width = 0`, `PlannedBlock::Channel = -1`; never recorded as a `block.<name>.value` signal in `.msimres`). Wiring a sink as an input to another block fails validation.
- **Non-delaying:** `isDelayingBlock()` returns `false` (external outputs never break algebraic loops).
- **Backward-compatible schema:** All **22** new `BlockComponent` fields reside in the `"Output"` inspector group and are marked `.OmitDefault()`, keeping legacy `.msim`/`.msimb` files byte-identical.
- **Error policy (`BlockIoErrorPolicy`):** Each sink configures `on_error` as either `"warn_drop"` (`WARN_DROP`, default—log once and drop samples on I/O failure) or `"fail_run"` (`FAIL_RUN`—abort the simulation immediately).
- **Hermetic dry-run accounting (`EnableExternalOutputs == false`):** When external outputs are disabled (e.g., `sim.start {"external_outputs": false}` or `--verify`), `BlockRun` opens **no files and no sockets**, yet still formats headers and per-step wire frames into its pre-reserved scratch buffers so `OutputStatus::Bytes` and `OutputStatus::Dropped` reflect exact wire traffic with zero side effects.

---

## 1. Non-Blocking Socket Layer (`mse::NetSocket`)

**Source:** `msim-gui/engine/include/mse/core/netsocket.h`, `msim-gui/engine/src/core/netsocket.cpp`

`mse::NetSocket` is a zero-dependency cross-platform UDP/TCP client wrapper built directly on **WinSock2** (`ws2_32`, linked privately on Windows in `engine/CMakeLists.txt`) and **POSIX BSD sockets** (zero additional link libraries on Linux/macOS).

### 1.1 Architectural Guarantees

- **Zero header leakage:** `netsocket.h` includes only `<cstdint>`, `<string>`, and `<string_view>`. The OS socket descriptor is stored in an opaque `uintptr_t mHandle` (`InvalidHandle = ~static_cast<uintptr_t>(0)`) paired with `bool mIsUdp`.
- **Move-only RAII & one-time init:** `NetSocket` is non-copyable, move-only, and closes its descriptor in `~NetSocket()`. On Windows, `ensureSocketsInit()` calls `WSAStartup(MAKEWORD(2, 2), &data)` exactly once under `std::call_once`.
- **Zero background threads & no exceptions:** Every operation executes synchronously and non-blockingly on the simulation thread, reporting failure via `bool` plus `std::string& error`.
- **`SIGPIPE` suppression:** Sets `SO_NOSIGPIPE` on macOS/BSD (`suppressSigpipe()`) and passes `MSG_NOSIGNAL` in `SendFlags` on Linux (`0` on Windows), preventing broken-pipe process termination if a peer closes mid-run.

### 1.2 Transport Semantics & Timeouts

| Operation | Mechanism & Guarantees |
|---|---|
| `OpenUdp(host, port, error)` | Resolves peer via `getaddrinfo(AF_UNSPEC, SOCK_DGRAM, IPPROTO_UDP)`. Detects IPv4 broadcast targets (`"255.255.255.255"` or suffix `".255"`) and enables `SO_BROADCAST = 1` on `AF_INET`. Switches to non-blocking mode (`ioctlsocket(FIONBIO, 1)` / `fcntl(O_NONBLOCK)`), then calls `connect()` on the UDP socket so subsequent `SendUdp()` calls use `send()` with **zero per-step address lookups and zero heap allocations**. |
| `SendUdp(data, size, error)` | Rejects payloads exceeding `MaxUdpDatagramBytes = 65000` (safe margin below the 65,507-byte IPv4 UDP ceiling). Issues a single non-blocking `send()`, failing on error, `WouldBlock` (`"UDP send buffer full"`), or partial datagram (`sent != size`). **Zero heap allocations on success.** |
| `ConnectTcp(host, port, timeoutMs, error)` | Resolves via `getaddrinfo(AF_UNSPEC, SOCK_STREAM, IPPROTO_TCP)`, sets `TCP_NODELAY = 1` (disables Nagle buffering for low-latency telemetry), suppresses `SIGPIPE`, enables non-blocking mode, and runs a `select()`-bounded `waitConnectReady()` deadline loop on `steady_clock` (retrying `EINTR` on POSIX and verifying `getsockopt(SOL_SOCKET, SO_ERROR)`). `BlockRun::InitOutputs()` passes **`25 ms`** under `warn_drop` and **`500 ms`** under `fail_run`. |
| `SendTcpNonBlocking(data, size, pollTimeoutMs, error)` | Transmits in chunks up to `65536` bytes (`64 KiB`), retrying `EINTR`. If `WouldBlock` occurs and `pollTimeoutMs > 0`, polls `waitWritable()` (`select()`); when **`pollTimeoutMs == 0`** (used on every steady-state simulation step), fails immediately with `"TCP send would block"` so a slow peer can never stall the solver. **Zero heap allocations on success.** |
| `RecvNonBlocking(buf, maxBytes, outRead, peerClosed, error)` | Single non-blocking `recv()` capped at `65536` bytes. Returns `true` with `outRead == 0, peerClosed == false` on `WouldBlock`; `true` with `outRead == 0, peerClosed == true` on graceful EOF; `false` on socket error. |
| `WaitReadable(timeoutMs)` | Bounded `select()` wait on `readSet` used strictly during bounded handshakes (MQTT `CONNACK`, WebSocket `101 Switching Protocols`, MQTT `DISCONNECT` drain). |
| `Close()` | For TCP sockets, calls `shutdown(SD_SEND / SHUT_WR)` and drains up to `8` $\times$ `256`-byte non-blocking `recv()` chunks before `closesocket()`/`close()`. This sends a clean TCP **`FIN`** rather than a **`RST`** (RFC 1122 §4.2.2.13), preventing the OS from discarding queued MQTT `DISCONNECT` or WebSocket `Close` frames. |

### 1.3 Backpressure & Disconnect Policy (No Auto-Reconnect, No Internal Queue)

`NetSocket` intentionally owns **no background send queue** and performs **no automatic reconnection or backoff**:

- **Connection-oriented transports (`socket_output` TCP, `mqtt_output`, `ros2_output` rosbridge):** If a peer closes or the OS send buffer fills on a step, `BlockRun` closes the socket (`OutputStatus::Connected = false`) and increments `Dropped`. Under `warn_drop`, it logs one warning and drops remaining samples until the next `Start`/`Reset`. Under `fail_run`, it closes all outputs and transitions the run to `SimState::FAILED`.
- **Connectionless transports (`socket_output` UDP, `ros2_output` `udp_json`):** A single dropped datagram increments `Dropped` and warns once (under `warn_drop`) **without closing the socket**, allowing subsequent steps to keep transmitting.

---

## 2. Wire Serialization Engine (`outputformat.h/.cpp`) & `file_output`

**Source:** `msim-gui/engine/include/mse/analysis/outputformat.h`, `engine/src/analysis/outputformat.cpp`, `engine/src/analysis/blockrun.cpp`

### 2.1 Zero-Allocation Scratch Buffers & Channel Resolution

During `BlockRun::OnPrepare`, every external output block pre-reserves three reusable byte buffers once per run (`blockrun.cpp`):

$$
\text{reserveBytes} = \max\bigl(4096,\; 128 \cdot N_{\text{ch}} + 256\bigr)
$$

- `state.TextBuf.reserve(reserveBytes)` — formatted text row/JSON document
- `state.PacketBuf.reserve(reserveBytes)` — raw binary frame or protocol payload
- `state.WireBuf.reserve(reserveBytes + 512)` — framed MQTT or RFC 6455 WebSocket packet

Floating-point numbers serialize via `std::to_chars` (shortest round-trip decimal representation) with negative zero normalized (`-0.0` $\to$ `0.0`). Unit test `tests/unit/simalloc_test.cpp` verifies **0 dynamic heap allocations per step** across 200+ steps for all four sinks (including combined infinite no-record streaming).

Channel names are resolved deterministically by `resolveOutputChannels(inferredLabels, outputFields)`:

1. Splits `Block.output_fields` by `','` and trims ASCII whitespace (`' '`, `'\t'`, `'\r'`, `'\n'`).
2. For channel $i$, selects non-empty `overrides[i]`, else non-empty `inferredLabels[i]` (`inputName` for unlabeled scalar inputs, `inputName.label` for labeled ports such as `pos.x`, or `inputName_<idx+1>` for unlabeled vectors), else `"ch<i+1>"`.
3. Deduplicates collisions via a seen-set by appending `"_2"`, `"_3"`, $\dots$ (e.g., `"x"`, `"x_2"`, `"x_3"`).

### 2.2 All Six Wire Formats (`BlockOutputFormat`)

| Format (`output_format`) | Structure & Edge Cases |
|---|---|
| `csv` | Comma-separated text (`','`), optional `"time"` first column (`include_time`), trailing `'\n'`. Header uses RFC 4180 quoting (`""` escaping when a name contains `','`, `'"'`, `'\n'`, or `'\r'`). Non-finite values emit `"nan"`, `"inf"`, `"-inf"`. |
| `tsv` | Tab-separated text (`'\t'`), identical header/quoting/non-finite rules to `csv`. |
| `json_object` | With `include_time = true`: `{"t":<time>,"step":<step>,"signals":{"<ch0>":<v0>,...}}\n`. With `include_time = false`: `{"step":<step>,"signals":{"<ch0>":<v0>,...}}\n`. Escapes `"`, `\`, `\b`, `\f`, `\n`, `\r`, `\t`, and control characters `< 0x20` as `\u00xx`. Non-finite doubles serialize as JSON `null`. |
| `json_array` | With `include_time = true`: `{"t":<time>,"step":<step>,"values":[<v0>,<v1>,...]}\n`. With `include_time = false`: `[<v0>,<v1>,...]\n`. Non-finite doubles serialize as JSON `null`. |
| `binary_f64` | Unpadded little-endian `"MSIM"` v1 binary frame with IEEE-754 `double` (`64`-bit) channel values. |
| `binary_f32` | Unpadded little-endian `"MSIM"` v1 binary frame with IEEE-754 `float` (`32`-bit) channel values (`flags & 0x01`). |

#### Exact Little-Endian `"MSIM"` v1 Binary Frame Layout (`formatBinaryFrame`)

| Byte Offset | Size (bytes) | Field | Encoding / Value |
|---:|---:|---|---|
| `0` | `4` | `magic` | ASCII `'M'`, `'S'`, `'I'`, `'M'` (`BinaryFrameMagic`) |
| `4` | `1` | `version` | `1` (`BinaryFrameVersion`) |
| `5` | `1` | `flags` | Bit `0` (`0x01`): `BinaryFlagFloat32` (`1` = `f32`, `0` = `f64`); Bit `1` (`0x02`): `BinaryFlagIncludeTime` (`1` = `time` present) |
| `6` | `2` | `channel_count` | `uint16_t` LE ($N \in [1, 64]$) |
| `8` | `8` | `step` | `uint64_t` LE (`model.GetStepCount()`) |
| `16` | `0` or `8` | `time` *(optional)* | IEEE-754 `double` LE (`std::bit_cast<uint64_t>(time)`) present iff `flags & 0x02` |
| `16` or `24` | $4N$ or $8N$ | `values` | $N$ contiguous IEEE-754 `float` LE (`binary_f32`) or `double` LE (`binary_f64`) samples |

Total frame size is:

$$
S_{\text{frame}} = 16 + 8 \cdot \mathbf{1}_{\text{include\_time}} + N \cdot \begin{cases} 4 & \text{if } \texttt{binary\_f32} \\ 8 & \text{if } \texttt{binary\_f64} \end{cases}
$$

### 2.3 Delimiters & Rate Decimation (`output_interval`)

- **Delimiter rules (`decodeEscapeDelimiter`):**
  - `file_output` keeps the formatter's trailing `'\n'`.
  - `socket_output` strips the trailing `'\n'` on text formats and appends the decoded `Block.delimiter` (recognizing `\n`, `\r`, `\t`, `\\`; default two-character string `"\\n"` $\to$ `'\n'`). Delimiters are ignored for `binary_f64`/`binary_f32`.
  - `mqtt_output` strips the trailing `'\n'` on text formats because MQTT `PUBLISH` packets frame payloads by Remaining Length.
- **Rate decimation (`BlockRun::EmitOutputs`):**
  - Always emits at $t = 0$ (`start == true`).
  - On subsequent steps, skips emission while:
    ```cpp
    !start && state.HasEmitted && block.OutputInterval > 0.0
        && (t - state.LastEmitTime) < block.OutputInterval - 1e-12
    ```
  - The `- 1e-12` tolerance prevents IEEE-754 accumulation drift from dropping exact integer multiples of $\Delta t$. When `output_interval == 0.0` (default), every step emits.

### 2.4 `file_output` Lifecycle, Flushing & Hard Sandbox Enforcement

- **Base path resolution:** Relative `file_path` resolves against `BlockOutputOptions::BaseDirectory` (the scene directory in `msim-editor`, `msim_options::output_base_dir` in `msim_sdk`, or the working directory if unset). Parent directories are created automatically with `std::filesystem::create_directories`.
- **Hard `--sandbox-dir` enforcement:** Whenever `BlockOutputOptions::SandboxDirectory` is non-empty (editor `--sandbox-dir` or SDK `sandbox_dir`), `BlockRun::InitOutputs` verifies `isPathInside(resolved, SandboxDirectory)` (`engine/src/core/filesource.cpp`, resolving symlinks as far as the path exists and rejecting `..` after non-existent components) **before** creating any directory or opening any file. A sandbox violation is **always a hard failure**, regardless of `on_error`.
- **Binary-mode `FILE*`:** Opens via `_wfopen(..., L"ab"/L"wb")` on Windows (UTF-16 safe) and `fopen(..., "ab"/"wb")` on POSIX, guaranteeing deterministic LF (`\n`) line endings and uncorrupted binary frames. `file_output` writes to a single destination file (no automatic file rotation).
- **`file_append` duplicate-header suppression:** When `file_append == true` and `write_header == true` (for `csv`/`tsv`), `BlockRun` checks whether the target file already exists with `file_size > 0`; if so, it omits the duplicate header row.
- **`flush_each_step`:** When enabled, invokes `std::fflush(state.File)` after writing the header and after every emitted sample.
- **Idempotent close on run completion (`SimRunHooks::OnRunFinish`):** `SimRunner::FinishHooks()` (`simrunner.cpp`, guarded by `mHooksFinished`) fires `OnRunFinish()` exactly once on every terminal transition (`FINISHED` or `FAILED`), in addition to `OnRunEnd()` (`Stop`/`Reset`/destructor) and `~BlockRun()`. Files are therefore flushed and closed—and network sessions cleanly disconnected—the instant a run finishes, even before `sim.stop`.

---

## 3. Native MQTT 3.1.1 Client (`mqttclient.h/.cpp`) & `mqtt_output`

**Source:** `msim-gui/engine/include/mse/analysis/mqttclient.h`, `engine/src/analysis/mqttclient.cpp`

`mse::MqttClient` implements the **OASIS MQTT Version 3.1.1** wire protocol (Protocol Name `"MQTT"`, Protocol Level `0x04`) natively over `mse::NetSocket` with zero third-party client libraries.

### 3.1 Wire Protocol & Packet State Machine

- **Protocol bounds:** Variable-length Remaining Length supports up to `MaxMqttRemainingLength = 268,435,455` bytes (`0x0FFFFFFF`, 1–4 bytes via `encodeMqttRemainingLength`). UTF-8 fields (`clientId`, `username`, `password`, `topic`) are protocol-capped at `65535` bytes and reflection-capped at `128` bytes (`256` bytes for `topic`). Default port when `port == 0` is **`1883`**.
- **Zero-allocation encoding:** `encodeMqttConnect` and `encodeMqttPublish` serialize directly into the caller's pre-reserved `std::vector<uint8_t>& out` (`state.WireBuf`).

| Packet | Fixed Header / Flags | Behavior in `MqttClient` |
|---|---|---|
| **`CONNECT`** | `0x10` | Sets `CleanSession = 1` (`flags = 0x02`) and `keepAlive = 60 s` (`blockrun.cpp`). Sets `User Name Flag (0x80)` when `!username.empty()`. Sets `Password Flag (0x40)` **only when `!username.empty() && !password.empty()`**, strictly enforcing **OASIS MQTT 3.1.1 §3.1.2.9**. |
| **`CONNACK`** | `0x20, 0x02` | Waits within the shared connect deadline (`25 ms` `warn_drop` / `500 ms` `fail_run`) for exactly 4 bytes. Requires `ack[0] == 0x20`, `ack[1] == 0x02`, and return code `ack[3] == 0x00` (Accepted). Maps return codes `1`–`5` (`unacceptable protocol version`, `client identifier rejected`, `broker unavailable`, `bad username or password`, `not authorized`) to descriptive diagnostics without ever including passwords. |
| **`PUBLISH`** | `0x30 \| (qos << 1) \| retain` | Supports **QoS 0** (at most once) and **QoS 1** (at least once; QoS 2 is not implemented) plus `retain`. For QoS 1, emits a 16-bit big-endian `packetId` from `mNextPacketId` wrapping `1..65535` $\to$ `1` (never `0`). Transmits with `SendTcpNonBlocking(..., pollTimeoutMs = 0)`. |
| **`PINGREQ`** | `0xC0, 0x00` | Inside `MqttClient::Publish()`, whenever `mKeepAliveSec > 0` and `steady_clock::now() - mLastTx >= max(1, mKeepAliveSec / 2)` (**$\ge 30\text{ s}$** at the default 60 s keep-alive), transmits a 2-byte `PINGREQ` non-blockingly after the publish frame. |
| **`PUBACK` / `PINGRESP` drain** | — | After every `Publish()`, executes up to **4** zero-wait `RecvNonBlocking()` reads into a stack `uint8_t[256]` buffer to drain broker acknowledgments and detect peer closure promptly without blocking `OnStep`. |
| **`DISCONNECT`** | `0xE0, 0x00` | On `OnRunFinish` / `OnRunEnd`, sends the 2-byte `DISCONNECT` (`pollTimeoutMs = 10 ms`), runs up to `4` $\times$ `5 ms` `WaitReadable` + `RecvNonBlocking` drains, and closes via `NetSocket::Close()` (graceful TCP `FIN`). |

### 3.2 Validation & Credential Protection

- **Wildcard rejection (`blockrules.cpp`):** Publish topics containing MQTT subscription wildcards `'+'` or `'#'` fail validation (`"MQTT publish topic must not contain wildcards '+' or '#'"`). Empty `host` or `topic` emits a validation warning.
- **Password masking & log redaction:**
  - `inspectorpanel.cpp` renders `Block.password` with `ImGuiInputTextFlags_Password`.
  - `uicontext.cpp` records the UI item text as `"***"` (or empty when unset) so automation telemetry and UI tests never expose credentials.
  - `sim.status` reports `target` strictly as `"mqtt://<host>:<port>/<topic>[?retain=1]"`—never including `username` or `password`. Error messages never echo `password`. *(Note: `.msim` scene files store `Block.password` in plain text if saved inside a model.)*
- **Dry-run accounting:** When `EnableExternalOutputs == false`, `BlockRun` still encodes `CONNECT` at start and `PUBLISH` per step (advancing `DryRunPacketId` for QoS 1) into `WireBuf` to report exact `Bytes` and `Dropped` counts.

---

## 4. Native ROS 2 Client (`ros2client.h/.cpp`) & `ros2_output`

**Source:** `msim-gui/engine/include/mse/analysis/ros2client.h`, `engine/src/analysis/ros2client.cpp`

`mse::Ros2Client` streams typed ROS 2 messages directly over `mse::NetSocket` with **zero ROS 2 SDK or DDS dependency**, zero background threads, and zero steady-state heap allocations. Default port when `port == 0` is **`9090`**. Any non-empty topic missing a leading `'/'` is normalized via `normalizeRos2Topic()` (e.g., `"msim/signals"` $\to$ `"/msim/signals"`).

### 4.1 Transports: `rosbridge` WebSocket vs. `udp_json`

1. **`rosbridge` (`Ros2Transport::ROSBRIDGE`, default, target `ws://<host>:<port><topic>`):**
   - Implements a native **RFC 6455 WebSocket** client speaking the **rosbridge v2 JSON protocol**.
   - **Self-contained handshake crypto:** Includes built-in **FIPS 180-4 SHA-1** (`sha1Digest`) and **Base64** (`encodeBase64`) to compute and verify:

     $$
     \texttt{Sec-WebSocket-Accept} = \operatorname{Base64}\!\Bigl(\operatorname{SHA1}\bigl(\texttt{Sec-WebSocket-Key} \mathbin{\Vert} \texttt{"258EAFA5-E914-47DA-95CA-C5AB0DC85B11"}\bigr)\Bigr)
     $$

   - **Handshake (`ConnectRosbridge`):** Connects TCP within `timeoutMs` (`25 ms` `warn_drop` / `500 ms` `fail_run`), generates a 16-byte nonce via LCG (`mMaskCounter = mMaskCounter * 1664525u + 1013904223u`, seed `0x5A17C391u`, skipping `0` $\to$ `0xA5A55A5Au`), sends `GET / HTTP/1.1` (`Upgrade: websocket`, `Connection: Upgrade`, `Sec-WebSocket-Version: 13`), reads response headers up to `\r\n\r\n` capped at **4096 bytes**, and validates HTTP `101` plus the case-insensitive `Sec-WebSocket-Accept` header.
   - **Client frame encoding (`encodeWebSocketFrame`):** Emits RFC 6455 masked client-to-server frames (`FIN = 1`, `MASK = 1`, 7-bit, 16-bit `126`, and 64-bit `127` payload lengths, XOR-masked with a 4-byte key). Defines opcodes `WsOpcodeText = 0x01`, `WsOpcodeClose = 0x08`, `WsOpcodePing = 0x09`, and `WsOpcodePong = 0x0A`.
   - **Session lifecycle:**
     1. **Advertise** (end of `ConnectRosbridge`): `{"op":"advertise","topic":"<topic>","type":"<ros2TypeName>"}`
     2. **Publish** (each emitted step): drains up to `4` $\times$ `128`-byte non-blocking reads to detect server closure, then transmits `{"op":"publish","topic":"<topic>","msg":<msgJson>}` with `pollTimeoutMs = 0`.
     3. **Unadvertise & Close** (`OnRunFinish` / `OnRunEnd`): sends `{"op":"unadvertise","topic":"<topic>"}` followed by an RFC 6455 Close frame (`opcode 0x08`, normal closure code **`1000`** = `0x03 0xE8`), then closes TCP cleanly.
2. **`udp_json` (`Ros2Transport::UDP_JSON`, target `udp://<host>:<port><topic>`):**
   - Sends connectionless UDP datagrams ($\le 65000$ bytes) with zero WebSocket or advertise/unadvertise overhead:
     ```json
     {"topic":"/msim/signals","type":"std_msgs/msg/Float64MultiArray","t":0.01,"msg":{...}}
     ```

### 4.2 Timestamps, Sanitization & All 8 Supported ROS 2 Message Schemas

- **Header timestamps (`appendRosHeader`, used by `JointState` and `Imu`):** Clamps non-finite or negative time to `0.0`, splits into `sec = floor(t)` and `nanosec = llround((t - sec) * 1e9)` with overflow carry (`nanosec >= 10^9` $\to$ `sec += 1, nanosec -= 10^9`), and emits `{"stamp":{"sec":s,"nanosec":ns},"frame_id":"<frame_id>"}`.
- **ROS-safe numerics & channel padding:** Non-finite doubles emit `0` (not JSON `null`) so typed ROS 2 deserializers remain valid; `-0.0` normalizes to `0.0`. For fixed-width schemas, missing channels zero-pad and extra channels are ignored, paired with a scene-level validation warning (`scenevalidation.cpp`). `sim.status` reports `outputs[].format` using `ros2TypeName(...)` (e.g., `"geometry_msgs/msg/Pose"`).

| `Ros2MessageType` | Wire Name | Full ROS 2 Type (`ros2TypeName`) | Expected Channels | Exact `msg` JSON Schema & Channel Order |
|---|---|---|---:|---|
| `FLOAT64_MULTI_ARRAY` | `"float64_multi_array"` | `std_msgs/msg/Float64MultiArray` | Variable (`1..64`) | `{"layout":{"dim":[],"data_offset":0},"data":[v0,v1,...]}` |
| `FLOAT64` | `"float64"` | `std_msgs/msg/Float64` | `1` | `{"data":v0}` |
| `VECTOR3` | `"vector3"` | `geometry_msgs/msg/Vector3` | `3` | `{"x":v0,"y":v1,"z":v2}` |
| `TWIST` | `"twist"` | `geometry_msgs/msg/Twist` | `6` | `{"linear":{"x":v0,"y":v1,"z":v2},"angular":{"x":v3,"y":v4,"z":v5}}` |
| `WRENCH` | `"wrench"` | `geometry_msgs/msg/Wrench` | `6` | `{"force":{"x":v0,"y":v1,"z":v2},"torque":{"x":v3,"y":v4,"z":v5}}` |
| `POSE` | `"pose"` | `geometry_msgs/msg/Pose` | `7` | `{"position":{"x":v0,"y":v1,"z":v2},"orientation":{"x":v4,"y":v5,"z":v6,"w":v3}}` *(scalar-first input `[x,y,z,qw,qx,qy,qz]` matching spatial `Body.position`)* |
| `JOINT_STATE` | `"joint_state"` | `sensor_msgs/msg/JointState` | Variable (`1..64`) | `{"header":...,"name":["ch0",...],"position":[v0,...],"velocity":[],"effort":[]}` *(uses resolved `output_fields` / inferred channel names)* |
| `IMU` | `"imu"` | `sensor_msgs/msg/Imu` | `10` | `{"header":...,"orientation":{"x":v1,"y":v2,"z":v3,"w":v0},"angular_velocity":{"x":v4,"y":v5,"z":v6},"linear_acceleration":{"x":v7,"y":v8,"z":v9}}` *(scalar-first input `[qw,qx,qy,qz,wx,wy,wz,ax,ay,az]`)* |

---

## 5. `msim_sdk` C99 / C++17+ Embeddable Shared Library

**Source:** `msim-gui/runtime/include/mse/runtime/msim_sdk.h`, `msim_sdk.hpp`, `runtime/src/msim_sdk.cpp`, `runtime/CMakeLists.txt`

`msim_sdk` packages the entire headless multibody engine, Jolt contact pipeline, Lua 5.4 sandbox, signal-block runtime, external I/O sinks, and optional Vulkan 3D viewer behind a stable, flat **C99 ABI** (`MSIM_SDK_ABI_VERSION 1u`) plus a header-only **C++17+ RAII wrapper** (`msim_sdk.hpp`).

```mermaid
flowchart LR
    subgraph Host["Host Application (C99 / C++17+ / Generated {id}_model)"]
        APP["User Code / HIL Harness / C++ App<br/>msim_sdk.h or msim_sdk.hpp"]
    end

    subgraph ABI["msim_sdk Shared Library (ABI v1, hidden visibility)"]
        CAPI["C99 ABI (46 functions)<br/>msim_handle | struct_size check<br/>try/catch boundary (no C++ unwind)"]
    end

    subgraph RT["mse_runtimelib (Zero Editor Dependency)"]
        PLAY["RuntimePlayer<br/>PackReader + PackFileSource<br/>O(1) GetCurrentFrame() | Optional Viewer"]
    end

    subgraph ENG["mse_engine (Headless Core)"]
        RUN["SimRunner + PhysicsWorld (Jolt)<br/>+ ScriptRun (Lua 5.4) + BlockRun<br/>5th Additive External Force Layer"]
    end

    subgraph Backends["Multibody Solver & External Sinks"]
        CORE["msim-core v0.7.1<br/>2D/3D Kinematic & Dynamic DAE"]
        IO["External Output Sinks<br/>File | UDP/TCP | MQTT 3.1.1 | ROS 2"]
    end

    APP --> CAPI
    CAPI --> PLAY
    PLAY --> RUN
    RUN --> CORE
    RUN --> IO
```

### 5.1 CMake Build, Symbol Isolation & Staging (`runtime/CMakeLists.txt`)

- **Global `-fPIC`:** Top-level `msim-gui/CMakeLists.txt` sets `CMAKE_POSITION_INDEPENDENT_CODE ON` so static engine and third-party archives (`mse_engine`, `mse_runtimelib`, `msim-core`, Jolt, Lua, NVRHI, GLFW) link cleanly into the shared `msim_sdk` binary.
- **Zero internal header leakage:** Public include path exposes only `runtime/include/mse/runtime`, allowing consumers to write `#include "msim_sdk.h"` or `#include "msim_sdk.hpp"` with no `mse/...` headers.
- **Hidden symbol visibility:** Built with `MSIM_SDK_EXPORTS` (`__declspec(dllexport)` on Windows, `__attribute__((visibility("default")))` on GCC/Clang via `MSIM_SDK_API`), `C_VISIBILITY_PRESET hidden`, `CXX_VISIBILITY_PRESET hidden`, and `VISIBILITY_INLINES_HIDDEN ON`. On Linux / non-Apple Unix (`UNIX AND NOT APPLE`), `-Wl,--exclude-libs,ALL` strips all static-archive symbols from the dynamic export table of `libmsim_sdk.so`.
- **Platform artifacts & post-build staging:** `msim-editor` depends on `msim_sdk`, which stages artifacts beside `msim-editor` after every build:
  - `<editor_dir>/sdk/include/msim_sdk.h` and `msim_sdk.hpp`
  - `<editor_dir>/sdk/lib/msim_sdk.dll` + `msim_sdk.lib` (Windows), `libmsim_sdk.so` (Linux), or `libmsim_sdk.dylib` (macOS)

### 5.2 ABI Versioning, Ownership, Exception & Threading Contract

- **ABI macros:** `#define MSIM_SDK_ABI_VERSION 1u`; `msim_sdk_version()` returns `"0.1.0"`.
- **`struct_size` validation:** `msim_options::struct_size` (populated by `msim_options_init`) and `msim_info::struct_size` (must be set by caller to `sizeof(msim_info)` before `msim_get_info`) are validated on entry to guard against ABI drift.
- **Opaque handle (`typedef struct msim_handle msim_handle;`):** Internally owns `std::unique_ptr<mse::runtime::RuntimePlayer>`, cached `SignalNames`, and `LastError`.
- **Exception safety:** Every fallible `extern "C"` entrypoint traps C++ exceptions inside `try { ... } catch (...)` and returns `MSIM_ERR_RUNTIME`, never unwinding across the C ABI.
- **Memory & string lifetimes:** `msim_create_from_memory` and `msim_run_viewer_from_memory` deep-copy `pack_bytes` inside `PackReader::OpenMemory`; caller buffers need not outlive the call. `msim_get_signal_name()` pointers remain valid until the next `msim_start`, `msim_restart`, `msim_stop`, or `msim_destroy`. `msim_get_error()` never returns `NULL` (returns `""` if no error).
- **Threading:** Each `msim_handle*` is single-threaded (no internal mutexes around `RuntimePlayer`/`SimRunner`/Lua/Jolt). Viewer calls (`msim_run_viewer_*`) must execute on the main/UI thread.

### 5.3 Enums & ABI Structs (`msim_sdk.h`)

#### `enum msim_state` (5 States)

| Enumerator | Value | Mapped `mse::SimState` |
|---|---:|---|
| `MSIM_STATE_STOPPED` | `0` | `SimState::IDLE` *(also returned for `NULL` handle)* |
| `MSIM_STATE_RUNNING` | `1` | `SimState::RUNNING` |
| `MSIM_STATE_PAUSED` | `2` | `SimState::PAUSED` |
| `MSIM_STATE_FINISHED` | `3` | `SimState::FINISHED` |
| `MSIM_STATE_FAILED` | `4` | `SimState::FAILED` |

#### `enum msim_status` (6 Status Codes)

| Enumerator | Value | Meaning |
|---|---:|---|
| `MSIM_OK` | `0` | Operation succeeded |
| `MSIM_ERR_INVALID_ARG` | `1` | `NULL` pointer, bad `struct_size`, non-finite/out-of-range numeric arg, or empty required string |
| `MSIM_ERR_LOAD` | `2` | Pack failed to open or `PackInfo`/scene failed validation |
| `MSIM_ERR_RUNTIME` | `3` | Start/step/runtime failure, parameter bound violation, viewer failure, or trapped internal exception |
| `MSIM_ERR_NOT_FOUND` | `4` | Unknown signal/parameter/body/output index, or signal/body queried with no active run |
| `MSIM_ERR_BUFFER_TOO_SMALL` | `5` | Reserved ABI status code |

#### All 4 ABI Structs

| Struct | Fields & Semantics |
|---|---|
| **`msim_options`** *(init via `msim_options_init`)* | `uint32_t struct_size` (`sizeof(msim_options)`), `uint32_t seed` (`0` = pack default), `int32_t allow_external_outputs` (`-1` pack default / `0` off / `1` on), `int32_t loop` (`-1`/`0`/`1`), `int32_t start_paused` (`-1`/`0`/`1`), `double speed` (`<= 0.0` = pack default), `const char* output_base_dir`, `const char* sandbox_dir`, `int32_t infinite` (`-1`/`0`/`1`), `int32_t record` (`-1`/`0`/`1`). |
| **`msim_info`** *(caller sets `struct_size`)* | `uint32_t struct_size`, `char name[128]`, `char title[128]`, `double step_size`, `double end_time`, `uint64_t total_steps` (`0` when infinite), `int32_t visualization`, `int32_t controls`, `int32_t loop`, `int32_t allow_external_outputs`, `double default_speed`, `uint32_t signal_count`, `uint32_t output_count`, `int32_t infinite`, `int32_t record`, `int32_t recording_full`. |
| **`msim_body_pose`** | `double position[3]` (`[x, y, z]`), `double rotation[4]` (**scalar-first** unit quaternion `[w, x, y, z]`), `double linear_velocity[3]` (`[vx, vy, vz]`), `double angular_velocity[3]` (`[wx, wy, wz]`). |
| **`msim_output_status`** | `char name[128]`, `char kind[32]`, `char target[256]`, `char format[64]`, `char last_error[256]`, `int32_t enabled`, `int32_t connected`, `uint32_t channels`, `uint64_t sent`, `uint64_t bytes`, `uint64_t dropped`. |

### 5.4 Complete C99 API Reference (All 46 Exported Functions)

| Group | Count | Exported C99 Functions |
|---|---:|---|
| **Version & Options** | `3` | `msim_sdk_version()`, `msim_sdk_abi_version()`, `msim_options_init(opts)` |
| **Creation & Destruction** | `3` | `msim_create_from_file(pack_path, opts, err, err_cap)`, `msim_create_from_memory(pack_bytes, pack_size, opts, err, err_cap)`, `msim_destroy(h)` *(flushes/closes external outputs; `NULL`-safe)* |
| **Metadata** | `1` | `msim_get_info(h, out_info)` |
| **Simulation Lifecycle** | `7` | `msim_start(h)`, `msim_restart(h)`, `msim_stop(h)`, `msim_step(h, steps)` *(auto-starts from `IDLE`)*, `msim_advance(h, seconds, out_steps)`, `msim_run_to_end(h, max_steps, max_seconds)` *(`0` = `4,000,000,000` steps / unbounded wall time)*, `msim_run_realtime(h, max_wall_seconds)` *(steady-clock loop, `dt = min(0.1, elapsed)`, `1 ms` sleep)* |
| **Playback Control** | `11` | `msim_play(h)`, `msim_pause(h)`, `msim_set_speed(h, speed)` *(clamped `[0.001, 1000.0]`)*, `msim_get_speed(h)`, `msim_set_loop(h, loop)`, `msim_is_loop(h)`, `msim_set_infinite(h, infinite)`, `msim_is_infinite(h)`, `msim_set_recording(h, record)`, `msim_is_recording(h)`, `msim_is_recording_full(h)` |
| **State Inspection** | `6` | `msim_get_state(h)`, `msim_get_time(h)`, `msim_get_end_time(h)`, `msim_get_step_count(h)`, `msim_get_total_steps(h)` *(`0` when infinite)*, `msim_get_error(h)` |
| **Signals ($O(1)$ live access)** | `5` | `msim_get_signal_count(h)`, `msim_get_signal_name(h, index)`, `msim_find_signal(h, name, out_index)`, `msim_get_signal_value(h, index, out_value)`, `msim_get_signal_by_name(h, name, out_value)` *(reads `GetCurrentFrame()` in $O(1)$ even when recording is off)* |
| **Parameters** | `2` | `msim_get_parameter(h, name, out_value)`, `msim_set_parameter(h, name, value, err, err_cap)` *(live-recompiles driver expressions and updates bound fields)* |
| **Bodies & External Wrenches** | `4` | `msim_get_body_pose(h, body_name, out_pose)`, `msim_set_body_force(h, body_name, fx, fy, fz)`, `msim_set_body_torque(h, body_name, tx, ty, tz)`, `msim_clear_body_forces(h)` |
| **External Output Telemetry** | `2` | `msim_get_output_count(h)`, `msim_get_output_status(h, index, out_status)` |
| **Interactive 3D Viewer** | `2` | `msim_run_viewer_from_file(pack_path, controls, hud, allow_external_outputs, err, err_cap)`, `msim_run_viewer_from_memory(pack_bytes, pack_size, controls, hud, allow_external_outputs, err, err_cap)` |

> **5th Additive External Force Layer (`SimModel`, `modelbuild.h/.cpp`):** `msim_set_body_force` and `msim_set_body_torque` write into a dedicated **5th external force layer** stacked strictly after the four existing layers (`constant load + contact + script + block + element + external`). Ground bodies, kinematic models, and non-finite inputs are rejected; planar models consume $(f_x, f_y, 0)$ and $(0, 0, \tau_z)$; all external wrenches clear on `SimModel::Begin()`, keeping models that never inject external wrenches bit-for-bit identical.

### 5.5 Move-Only, Exception-Free C++17+ Wrapper (`msim_sdk.hpp`)

`msim_sdk.hpp` (namespace `msim`) provides a header-only, exception-free C++17+ layer directly over `msim_sdk.h`:

- **`struct msim::Options`:** Holds `Seed`, `AllowExternalOutputs`, `Loop`, `StartPaused`, `Speed`, `OutputBaseDir`, `SandboxDir`, `Infinite`, and `Record`, with `ToC()` initializing a validated `msim_options` struct.
- **`class msim::Model`:** Move-only RAII owner of `msim_handle*` (copying deleted; destructor calls `close()` $\to$ `msim_destroy()`). Provides static factories `openFile()`, `openMemory()` (raw pointer or `std::vector<uint8_t>`), and `adopt(msim_handle*) noexcept`, automatic `struct_size` initialization in `info(msim_info&)`, `std::string_view signalName()`, `std::vector<msim_output_status> outputStatuses()`, and thin wrappers for every C99 lifecycle, playback, parameter, body, and signal method.

---

## 6. C/C++ Library Exporter (`export.library`) & Security Policy

**Source:** `msim-gui/editor/include/mse/editor/exporter.h`, `editor/src/libraryexporter.cpp`, `editor/src/exportcommands.cpp`

The `export.library` command (`CommandEffect::SESSION`, also exposed in the docked **Export** tab) cooks the active scene into a deterministic `.msimpak` and emits a standalone, cross-platform C/C++ library and CMake SDK package ready for embedding into HIL test benches, control firmware simulators, or third-party C/C++ applications.

### 6.1 Exporter Options, Identifier Sanitization & SDK Discovery

In addition to all 24 shared `ExportOptions` (name, title, playback, visualization, infinite/record, external outputs, script budgets, validation), `export.library` accepts 10 library-specific parameters:

| Parameter | Default | Semantics |
|---|---|---|
| `path` *(required)* | — | Output directory (enforces `--sandbox-dir`; refuses non-empty directory unless `overwrite: true`) |
| `identifier` | sanitized `name` | C identifier / namespace stem (`sanitizeCIdentifier`: replaces non-`[A-Za-z0-9_]` with `'_'`, prefixes leading digits with `"m_"`, appends `'_'` to 97 C/C++ reserved keywords, deduplicates collisions `_2`, `_3`, $\dots$) |
| `linkage` | `"static"` | `"static"` or `"shared"` linkage for the generated `<id>_model` wrapper target |
| `cxx_standard` | `"20"` | `"17"` or `"20"` for `CMakeLists.txt` and `examples/main.cpp` |
| `embed_pack` | `true` | `true`: hex byte array in `src/<id>_pack_data.c` (warns if $> 16\text{ MiB}$); `false`: sidecar `data/<id>.msimpak` |
| `generate_cmake` | `true` | Emit portable Windows/Linux/macOS `CMakeLists.txt` |
| `generate_cpp_wrapper` | `true` | Emit typed header-only `include/<id>_model.hpp` |
| `generate_example` | `true` | Emit `examples/main.c` (and `examples/main.cpp` when `generate_cpp_wrapper` is true) |
| `bundle_sdk` | `true` | Copy `msim_sdk` headers and platform libraries into `include/` and `lib/` |
| `sdk_dir` | auto-discover | Explicit `msim_sdk` directory; search order is `sdk_dir` $\to$ `MSE_SDK_DIR` env var $\to$ `<exe_dir>/sdk`, `<exe_dir>/../editor/sdk`, `<exe_dir>/../../editor/sdk` |

### 6.2 Generated Directory Layout & Artifacts

```text
<output_dir>/
├── include/
│   ├── msim_sdk.h                 # copied from SDK staging dir (if found)
│   ├── msim_sdk.hpp               # copied from SDK staging dir (if found)
│   ├── <id>_model.h               # generated pure C99 typed model header
│   └── <id>_model.hpp             # optional (generate_cpp_wrapper=true): typed C++ RAII wrapper
├── lib/                           # when bundle_sdk=true
│   ├── msim_sdk.dll               # Windows runtime DLL
│   ├── msim_sdk.lib               # Windows import library
│   ├── libmsim_sdk.so             # Linux shared library
│   └── libmsim_sdk.dylib          # macOS dynamic library
├── src/
│   ├── <id>_model.c               # generated C99 factory implementation
│   └── <id>_pack_data.c           # when embed_pack=true: msim_<id>_pack_data[] & msim_<id>_pack_size
├── data/
│   └── <id>.msimpak               # when embed_pack=false: external binary pack
├── examples/                      # when generate_example=true
│   ├── main.c                     # C99 consumer (--realtime, --fast, --viewer, --steps, --allow-external-outputs)
│   └── main.cpp                   # C++ consumer (when generate_cpp_wrapper=true)
├── CMakeLists.txt                 # exports msim::sdk (SHARED IMPORTED GLOBAL) and msim::<id> alias
├── README.md                      # build instructions and pack SHA-256 summary
├── THIRD-PARTY-NOTICES.txt        # embedded third-party license notices
└── manifest.json                  # {"format": "msim-library-export", "version": 1, ...}
```

- **Typed C99 Header (`include/<id>_model.h`):** Exports `<UPPER>_MODEL_API`, exact 17-digit metadata macros (`MSIM_<UPPER>_STEP_SIZE`, `END_TIME`, `DIMENSION`, `ANALYSIS`, `PACK_SHA256`, `EMBEDDED_PACK`, `VISUALIZATION`, `CONTROLS`, `ALLOW_EXTERNAL_OUTPUTS`, `INFINITE`, `RECORD`), introspected name constants for every parameter, body, sensor (`PointOfInterestComponent`), signal block, and external output block, plus factories `msim_<id>_create()`, `msim_<id>_create_from_path()`, and `msim_<id>_run_viewer()`.
- **Typed C++ Wrapper (`include/<id>_model.hpp`):** Defines `msim::models::<id>::Model` wrapping `::msim::Model`, generating strongly named `get_<param>()`, `set_<param>()`, `pose_<body>()`, and (for non-ground bodies) `set_force_<body>()` / `set_torque_<body>()`.
- **Portable `CMakeLists.txt`:** Declares `MSIM_SDK_DIR` cache variable, `BUILD_EXAMPLES` option, `msim::sdk` (`SHARED IMPORTED GLOBAL`), `<id>_model` (C99, `C_EXTENSIONS OFF`) aliased as `msim::<id>`, Windows post-build DLL/pack copies, and Linux `$ORIGIN` `BUILD_RPATH` / `INSTALL_RPATH`.
- **`manifest.json`:** Uses `"format": "msim-library-export"`, `"version": 1`, recording `name`, `identifier`, `linkage`, `cxx_standard`, `embed_pack`, `sdk_bundled`, `program_version`, `msim_core_version`, `pack_bytes`, `pack_sha256`, `total_bytes`, and `files`.

### 6.3 External Output Security & Default Policy Across Surfaces

External I/O is intentionally **safe by default** in exported artifacts while remaining ergonomic during interactive authoring:

| Execution Surface | Default External Outputs | Override Mechanism | Sandbox / Hard Restrictions |
|---|---|---|---|
| **`msim-editor` (`sim.start` / `sim.run`)** | **Enabled** (`true`) | `"external_outputs": false` for hermetic dry-runs | `--sandbox-dir` strictly fences `file_output` paths (always hard error, ignoring `on_error`) |
| **Exported `.msimpak` (`PackInfo`)** | **Disabled** (`false`, omitted at default) | `allow_external_outputs: true` in `export.*` / Export tab | `cookPack()` always emits a warning whenever external output blocks exist in the scene |
| **`msim-runtime` CLI** | Follows `PackInfo` (`false` by default) | `--allow-external-outputs` / `--no-external-outputs` | `--verify` **always forces `AllowExternalOutputs = false`** for side-effect-free hashing |
| **`msim_sdk` C99 / C++ API** | Follows `PackInfo` (`-1` in `msim_options_init`) | `msim_options::allow_external_outputs` (`-1` / `0` / `1`) | `msim_options::output_base_dir` and `sandbox_dir` enforce hard path containment |

---

**Next:** [Editor Session, Commands, Node Graph, Agent Protocol & Standalone Runtime](editor-protocol-runtime.md) | **Previous:** [Vulkan/NVRHI PBR Rendering Pipeline & Mechanism Visualization](rendering-pipeline.md) | **Up:** [`msim-gui` Architecture Index](index.md)
