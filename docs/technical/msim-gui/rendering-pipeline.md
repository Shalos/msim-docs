# Vulkan/NVRHI PBR Rendering Pipeline & Mechanism Visualization

The GPU presentation branch (`core <- scene <- asset <- render <- app`) implements a physically based Vulkan 1.3 rendering pipeline via NVIDIA's **NVRHI** abstraction, paired with an embedded SPIR-V shader library, a declarative frame graph, a double-precision C++ CPU shading reference, and shared procedural mechanism geometry consumed identically by both `msim-editor` and `msim-runtime`.

---

## 1. Device Management, Vulkan 1.3 & Application Loop

Public headers under `msim-gui/engine/include/mse/render/` expose NVRHI interfaces (`nvrhi::IDevice`, `nvrhi::ICommandList`, `nvrhi::ITexture`), keeping raw Vulkan handles strictly private inside `engine/src/render/`.

### 1.1 Dynamic Vulkan 1.3 Loading (`devicemanager.h`)

- **Zero Vulkan SDK Requirement:** `DeviceManager` dynamically loads `libvulkan.so.1` (Linux) or `vulkan-1.dll` (Windows) at runtime using `vulkan.hpp`'s dynamic dispatcher against the vendored `Vulkan-Headers v1.4.352`.
- **Required Vulkan 1.3 Features:** Dynamic rendering (`VK_KHR_dynamic_rendering`), `synchronization2`, timeline semaphores, and `shaderDemoteToHelperInvocation`.
- **Adapter Selection & Overrides:** Physical devices are prioritized automatically in order: **discrete GPU $\to$ integrated GPU $\to$ virtual GPU $\to$ CPU (e.g., Lavapipe)**. Setting the environment variable `MSE_VK_DEVICE` overrides adapter selection.
- **Validation & Synchronization:** Optional Vulkan validation layers plus the NVRHI validation wrapper activate via `MSE_VK_VALIDATION`, `MSE_REQUIRE_VALIDATION`, or CLI `--validation`. In-flight frames are capped at **2** (`Present` / `CompleteFrame`), preventing unbounded CPU-ahead-of-GPU latency. Runtime VSync toggles rebuild the swapchain cleanly between `FIFO` and `IMMEDIATE`/`MAILBOX`.

### 1.2 Build-Time Embedded Shader Library (`shaderlibrary.h`)

All **27 GLSL shaders** are compiled at build time into SPIR-V bytecode using the bundled `glslang 16.6.0` (`glslang-standalone`) and embedded as static C++ byte arrays (`engineshaders`). Neither `msim-editor` nor `msim-runtime` links `glslang` or compiles shaders at runtime.

### 1.3 Unified Windowed & Headless Frame Loop (`app/application.h`)

`mse::Application` drives both interactive GLFW windows and headless offscreen rendering through the exact same six-stage frame cycle:

1. Collect OS window events (or injected headless events);
2. Execute `Layer::OnUpdate(dt)`;
3. Execute `Layer::OnImGui()` via custom `ImGuiPlatform` (`imguiplatform.h`—including an in-memory clipboard in headless mode) and `ImGuiRenderer` (`imguirenderer.h`, replacing Dear ImGui's stock backends);
4. Clear active target, run `Layer::OnRender()`, and draw ImGui draw data;
5. Execute optional GPU readback capture (`readback.h` $\to$ PNG via `stb_image_write`);
6. `Present()` (windowed, honoring `FrameCap` and `VSync`) or `CompleteFrame()` (headless offscreen `RenderTarget` with fixed $\Delta t = 1/60\,\text{s}$ and no frame cap).

Engine UI typography (`uifont.h`) embeds `Inter-Regular.ttf` and `LiberationMono-Regular.ttf` (10–32 px via `setUiFontSize`, excluding Private Use Area `U+E000..U+F8FF` so `msim-editor` can cleanly merge `lucide.ttf` icons). `theme.h` defines the single dark theme (`ThemeColors`, accent `#2B74D6`, with WCAG contrast pairs verified by `theme_test`) and DPI-scaled `ThemeSizes`.

---

## 2. Declarative Frame Graph (`framegraph.h`, `renderpasses.h`, `scenerenderer.h`)

`SceneRenderer` structures rendering as a declarative **Frame Graph** over named virtual targets. `FrameGraph::Compile()` validates read/write resource hazards and depth-attachment consistency before `FrameGraph::Execute()` allocates/resizes targets, clears attachments, and records NVRHI command lists.

```mermaid
flowchart TD
    PRE["prepass<br/>Writes: depth (D32), normal (RGBA16F)"]
    SHAD["shadows<br/>Writes: shadow array (D32, 8 layers)<br/>4 directional cascades + 4 spot PCSS"]
    SSAO["ssao (half-res /2)<br/>Reads: depth, normal<br/>Writes: aoraw (RG32F)"]
    SBLUR["ssaoblur (4x4 bilateral)<br/>Reads: aoraw, depth<br/>Writes: ao (RGBA8)"]

    subgraph SingleSample["Standard Path (1x)"]
        SKY["sky<br/>Reads: depth -> Writes: hdr (RGBA16F)"]
        FWD["forward PBR + IBL + PCSS<br/>Reads: ao, shadows, depth RO -> Writes: hdr"]
    end

    subgraph MsaaPath["MSAA Path (2x / 4x / 8x)"]
        PRE_MS["prepass_ms<br/>Writes: depth_ms (D32 Nx)"]
        SKY_MS["sky_ms<br/>Writes: hdr_ms (RGBA16F Nx)"]
        FWD_MS["forward_ms PBR + IBL + PCSS<br/>Reads: ao, shadows, depth_ms RO -> Writes: hdr_ms"]
        RES["resolve<br/>Pre-tonemap HDR box resolve -> hdr"]
    end

    TONE["tonemap (Exposure + ACES / AgX)<br/>Reads: hdr -> Writes: ldr (RGBA8 sRGB)"]
    FXAA["fxaa (or passthrough when off / MSAA)<br/>Reads: ldr -> Writes: output"]

    subgraph EditorOverlays["Editor Picking, Overlays & Debug"]
        EID["entityid (RG32_UINT)<br/>Reads: depth RO"]
        OVL["overlay / overlayid<br/>Clip-space wires & gizmos"]
        OUT["outline<br/>Selection border from entityid -> output"]
    end

    PRE --> SSAO --> SBLUR
    PRE --> SKY --> FWD
    SHAD --> FWD
    SBLUR --> FWD

    PRE_MS --> SKY_MS --> FWD_MS --> RES
    SHAD --> FWD_MS
    SBLUR --> FWD_MS

    FWD --> TONE
    RES --> TONE
    TONE --> FXAA

    PRE --> EID --> OUT
    FXAA --> OVL --> OUT
```

> **Design Note on Hybrid MSAA:** Even when MSAA (`2x`/`4x`/`8x`) is active, the single-sampled `prepass` still runs so `ssao`, `entityid` picking, and depth-tested editor overlays share a single unified single-sample implementation, while `prepass_ms` + `sky_ms` + `forward_ms` render multisampled HDR and `resolve` performs a pre-tonemap box resolve into `hdr`.

### Complete Render Pass Reference

| Pass | Reads | Writes | Technical Details |
|---|---|---|---|
| `prepass` | — | `depth` (`D32`), `normal` (`RGBA16F`) | Single-sampled depth and view-space geometric normals for opaque + alpha-masked meshes. |
| `shadows` | — | Shadow array (`D32`, 8 layers) | First shadow-casting directional light (up to 4 texel-snapped cascades, split blend $\lambda = 0.75$, 10% inter-cascade blend) plus up to 4 spot lights (PCSS: 12 blocker taps, 16 spiral PCF taps in `high`). |
| `ssao` | `depth`, `normal` | `aoraw` (`RG32F`, half-res `/2`) | Horizon-based Ground-Truth Ambient Occlusion (GTAO via `occlusionSliceIntegral`; default 2 slices $\times$ 4 steps). |
| `ssaoblur` | `aoraw`, `depth` | `ao` (`RGBA8`, full-res) | Depth-aware $4 \times 4$ bilateral upsample applying `EnvironmentComponent::SsaoIntensity` exponent. |
| `sky` | `depth` | `hdr` (`RGBA16F`) | Environment cubemap rendered at far depth (replaced by `sky_ms` under MSAA). |
| `forward` | `ao` (opt), shadows | `hdr` (`RGBA16F`), `depth` RO | glTF metallic-roughness PBR + IBL + PCSS shadows; opaque draws sorted near-to-far, blended draws far-to-near; caps at **16 lights** and **65,536 draws**. |
| `prepass_ms`, `sky_ms`, `forward_ms`, `resolve` | `ao` (opt), shadows | `depth_ms`, `hdr_ms` $\to$ `hdr` | Multisampled depth pre-pass (`prepassdepth.frag`), far-plane sky (`fullscreenfar.vert`, `skyms.frag`), multisampled forward PBR, and pre-tonemap HDR resolve. |
| `tonemap` | `hdr` | `ldr` (`RGBA8` sRGB) | Applies exposure scale $2^{\text{stops}}$, **ACES** (Hill fit) or **AgX** (Sobotka/Wrensch), and sRGB encoding. |
| `fxaa` | `ldr` | `output` | Fast Approximate Anti-Aliasing (or direct passthrough copy when disabled or MSAA is active). |
| `entityid` *(editor)* | `depth` RO | `entityid` (`RG32_UINT`) | Encodes `entityIndex + 1` and highlight bit per pixel for GPU viewport picking and selection outlines. |
| `overlay` / `overlayid` *(editor)* | `depth` | `output` / `entityid` | Draws `OverlayBatch` clip-space triangles (both depth-tested and always-on-top passes for gizmos, wires, and axes). |
| `outline` *(editor)* | `entityid` | `output` | Draws crisp selection outlines around highlighted entity pixels. |
| `debugnormal`, `debugocclusion`, `debugcascades`, `debugids` | Respective buffers | `output` | Diagnostic views inspecting intermediate frame-graph targets directly. |

---

## 3. Image-Based Lighting (`environmentmaps.h`) & Dual GPU/CPU Shading Math (`shadingmath.h`)

### 3.1 GPU-Baked IBL Cache (`environmentmaps.h`)

`EnvironmentCache` caches up to **4** active environments (evicting entries unused for 300 frames). For each Radiance `.hdr` panorama, compute/render baking passes generate:

1. **Environment Cubemap with Mips:** HDR radiance clamped at `65504.0` (max finite IEEE 754 `half` float) to prevent NaN/Inf bloom contamination.
2. **Diffuse Irradiance Cubemap:** $32 \times 32$ per face, integrated with **512** hemisphere samples.
3. **Specular GGX Prefiltered Cubemap:** $128 \times 128 \times 5$ roughness mip levels, integrated with **96** importance samples per texel.
4. **Split-Sum Environment BRDF LUT:** Shared $64 \times 64$ 2D lookup table integrated with **2,048** Hammersley quasi-Monte Carlo samples.

The split-sum ambient IBL contribution combines diffuse irradiance and prefiltered specular radiance with GTAO occlusion:

$$
\mathbf{L}_{\text{ambient}} = \text{occlusion} \cdot \Big(\mathbf{c}_{\text{diff}} \cdot \mathbf{E}_{\text{irrad}} \cdot (1 - \mathbf{E}) + \mathbf{L}_{\text{prefilt}} \cdot \mathbf{E}\Big), \qquad \mathbf{E} = \mathbf{F}_0 \cdot \text{scale} + \text{bias}
$$

### 3.2 Dual Shader / CPU Reference Contract (`shadingmath.h`, `shadingmath.cpp`)

Every physically based lighting, occlusion, shadow-penumbra, and tonemapping shader—`shading.glsl`, `lighting.glsl`, `ibl.glsl`, `ssao.frag`, and `tonemap.frag`—has a **term-for-term double-precision C++ counterpart** in `engine/src/render/shadingmath.cpp`:

- `distributionGgx`, `visibilitySmithGgx`, `fresnelSchlick`, `evaluateBrdf`
- `integrateEnvironmentBrdf`
- `penumbraRadiusDirectional`, `penumbraRadiusSpot`
- `occlusionSliceIntegral`
- `tonemapAces`, `tonemapAgx`

Automated GPU render tests (`MSE_GPU_TESTS`) read back rendered framebuffer pixels via `readback.h` and compare them numerically against `shadingmath.cpp` ground truth, catching driver compiler regressions and shader math bugs directly without brittle golden-image drift.

---

## 4. Graphics Quality System (`renderquality.h`, `renderquality.cpp`)

`RenderQuality` strictly separates **user hardware/performance preferences** (stored in editor preferences or passed via `msim-runtime --quality`) from **authored scene aesthetics** (`EnvironmentComponent` exposure, tonemapper, SSAO radius/intensity—which quality presets never alter, only enable or disable).

| Setting | `low` | `medium` | `high` *(default)* | `ultra` | Valid Range / Bounds |
|---|---|---|---|---|---|
| **Shadows** | Off | On | On | On | `bool` |
| **Shadow Map Size** | `1024` | `1024` | `1024` | `2048` | Power of 2, `256`–`8192` |
| **Shadow Cascades** | `1` | `2` | `3` | `4` | `1`–`4` |
| **Shadow Filter** | `hard` | `soft` | `soft` | `soft_wide` | `hard`, `soft` (24 texels), `soft_wide` (48 texels) |
| **PCSS Blocker Taps** | `1` | `8` | `12` | `16` | `1`–`32` |
| **PCSS Filter Taps** | `1` | `8` | `16` | `32` | `1`–`32` |
| **Ambient Occlusion** | Off | On | On | On | `bool` |
| **GTAO Quality** | `low` (1$\times$4) | `low` (1$\times$4) | `medium` (2$\times$4) | `high` (3$\times$6) | `low`, `medium`, `high` |
| **Anti-Aliasing** | `fxaa` | `fxaa` | `fxaa` | `msaa4` | `off`, `fxaa`, `msaa2`, `msaa4`, `msaa8` |
| **Resolution Scale** | `0.75` | `1.0` | `1.0` | `1.0` | `0.25`–`2.0` (bilinear) |
| **Windowed Frame Cap** | `30` FPS | `60` FPS | `0` (uncapped) | `0` (uncapped) | `0`–`1000` FPS (`0` = uncapped) |
| **VSync** | On | On | On | On | `bool` |

When an MSAA sample count is requested on hardware that does not support that exact sample count, `raiseSampleCount(requested, supported)` selects the smallest supported count $\ge \text{requested}$ (e.g., `MSAA2` promotes to `4x` if a device advertises `{1, 4, 8}`), falling back to the largest supported count up to `8x`.

---

## 5. Shared Editor & Runtime Viewport Subsystem

Because `GpuCache`, `OrbitCamera`, `MechanismOverlay`, and `MechanismShapes` reside inside `mse_engine`, exported standalone runtimes render mechanisms identically to the editor viewport:

- **`GpuCache` (`gpucache.h`):** Uploads `AssetRegistry` meshes and textures to NVRHI GPU resources on demand, tracking `AssetRegistry::GetGeneration()`, enforcing strict sRGB format selection for color textures vs. linear formats for normal/metallic-roughness/occlusion data textures, and evicting GPU buffers unused for **300 frames**.
- **`OrbitCamera` (`orbitcamera.h`):** Unified free/orbit camera controller plus `makeModelCamera`, which automatically frames planar mechanisms in an **orthographic projection looking along $-Z$** and spatial/meshed models in a framed perspective view.
- **`MechanismOverlay` (`mechanismoverlay.h`):** Emits depth-tested and always-on-top wireframe schematics, coordinate-frame triads, joint axis glyphs, force arrows, and spring-damper zigzags into `OverlayBatch`.
- **`MechanismShapes` (`mechanismshapes.h`):** Synthesizes lit, physically shaded procedural link bars, joint pins/collars, coils, and ground wedges for bodies and constraints via `SceneRenderer::SetGeneratedDraws`:
  - Controlled by `MechanismMode`: `AUTO`, `OFF`, `MESHES`, `SHAPES`, `WIRES`, and `BOTH` (legacy `"on"` parses as `WIRES`).
  - Emits up to `MaxGeneratedDraws = 16,384` `GeneratedDraw` primitives (`BOX`, `CYLINDER`, `SPHERE`, `COIL`, `WEDGE`) scaled automatically from the model's characteristic size `computeMechanismExtent` ($E$).
  - Honors per-entity `VisualComponent` overrides (`mode`, `shape`, `size`, `offset`, `thickness`, `use_color`/`color`, `opacity`) and automatically attenuates generated link opacity via `MeshedElementOpacity` when user glTF meshes are also attached.

---

**Next:** [Editor Session, Commands, Node Graph, Agent Protocol & Standalone Runtime](editor-protocol-runtime.md) | **Previous:** [Lua 5.4 Scripting & Deterministic Sandbox](scripting-and-sandbox.md)
