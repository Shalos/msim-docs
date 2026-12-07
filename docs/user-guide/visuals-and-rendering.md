# Visuals, 3D Assets, Environments & Graphics Quality

`msim-gui` includes a physically based **Vulkan 1.3** renderer that scales seamlessly from fast stick-and-glyph wireframe diagnostics up to lit CAD assemblies with metallic-roughness PBR materials, HDRI sky lighting, soft cascaded shadows, screen-space ambient occlusion (SSAO), and MSAA—all while keeping rendering completely decoupled from physics determinism.

---

## 1. 3D Meshes, PBR Materials & the Assets Panel

### Importing glTF 2.0 Meshes & Procedural Primitives

Attach a **`Mesh`** component to a `Body` (or to a child entity beneath a `Body` to offset CAD geometry cleanly from the center of mass) and set `Mesh.asset`:

- **glTF 2.0 Assets (`.gltf` / `.glb`):** Place `.gltf` or `.glb` files inside your model's project directory and reference them by relative path (or open one directly via `msim-editor --open assembly.glb` to import it into a new document). Use `submesh` (`-1` = all submeshes, or `0..N-1` for a single part) and `visible` to toggle visibility.
- **Procedural Mesh Primitives:** Build clean geometry without external CAD files by setting `Mesh.asset` to any of the 8 built-in primitives:
  - `primitive:sphere`
  - `primitive:box`
  - `primitive:cylinder`
  - `primitive:capsule`
  - `primitive:plane`
  - `primitive:arrow`
  - `primitive:axis_triad`
  - `primitive:spring_coil`

### Metallic-Roughness PBR Materials (`Material`)

Add a **`Material`** component to control surface appearance using the standard glTF 2.0 PBR model:

- **Colour & Surface:** `base_color` (`[r, g, b, a]` linear), `metallic` (`0` dielectric to `1` metal), `roughness` (`0` mirror to `1` matte; clamped at `0.045` minimum), and `double_sided`.
- **Emission:** `emissive` (`[r, g, b]` linear) and `emissive_strength` for self-lit indicators or glowing surfaces.
- **Transparency:** `alpha_mode` (`opaque`, `mask` with `alpha_cutoff`, or `blend`).
- **5 Texture Maps:** `base_color_texture` (sRGB), `metallic_roughness_texture` (G = roughness, B = metallic, linear), `normal_texture` + `normal_scale`, `occlusion_texture` (R channel) + `occlusion_strength`, and `emissive_texture` (sRGB). Texture paths can point to `.png`/`.jpg` files relative to the model or embedded glTF textures (`<model.glb>#texture<N>`).

### Managing Project Files with the `Assets` Panel

The **Assets** panel in the bottom dock scans your model's directory and groups files by kind (**glTF**, **Images**, **HDRI**, **Lua scripts**):

- **Import & Hot-Reload:** Import new files into the project folder or reload edited meshes, textures, and HDRIs without restarting the editor.
- **Drag-and-Drop:** Drag a `.gltf`/`.glb` directly onto the Viewport or a Model tree row, or drag an image, `.hdr`, or `.lua` file straight onto the corresponding asset field in **Properties**.

---

## 2. HDRI Sky, Lighting, Shadows & Cameras

### Environment & Image-Based Lighting (`Environment`)

Add an **`Environment`** entity (under the **Scene** folder) to illuminate your scene with realistic sky reflections and post-processing:

- **HDRI Panorama (`hdri`):** Point to any equirectangular Radiance `.hdr` file (for example, the bundled `assets/hdri/kloofendal_48d_partly_cloudy_puresky_1k.hdr`). Leave empty for a clean uniform neutral-grey studio lighting environment.
- **Lighting & Sky Controls:** Adjust `intensity`, `rotation` (radians about $+Y$), `sky_visible` (toggle skybox background), `exposure` (in photographic stops, $2\times$ brightness per stop), and `tonemapper` (**`aces`** Hill's fit or **`agx`**).
- **Screen-Space Ambient Occlusion (SSAO):** Tune `ssao_enabled`, `ssao_radius`, and `ssao_intensity` to accentuate contact creases and joints under ambient light.
- **Directional Shadow Reach:** Set `shadow_distance` (`0` = automatic fit to all shadow casters; specify a manual distance when a very large floor plane stretches directional shadow cascades thin).

### Scene Lights (`Light`) & Cameras (`Camera`)

- **`Light`:** Supports `directional`, `point`, and `spot` lights with linear `color`, photometric `intensity` (lux for directional, candela for point/spot), `range`, and spot `inner_cone_angle`/`outer_cone_angle`. Directional and spot lights shine along the entity's local **`-Z` axis**.
  - *Shadow Casters:* The first shadow-casting `directional` light (with soft-shadow `source_angle`) and up to the first **4** shadow-casting `spot` lights (with `source_radius`) receive shadow maps. Point lights do not cast shadows.
- **`Camera`:** Looks along local **`-Z`** with **`+Y`** up. Configure `projection` (`perspective` with `field_of_view` or `orthographic` with `orthographic_size`), `near_plane`, `far_plane`, and `primary` (the default camera used by standalone exported runtimes when switching to the scene camera with `C`).

---

## 3. Mechanism Visualization Modes & `Visual` Overrides

You do not need to model CAD parts before testing a mechanism—`msim-gui` automatically generates shaded 3D mechanism geometry from your bodies, attachment points, joints, springs, and sensors, sized proportionally to your model's spatial extent.

Switch between the **4 mechanism display modes** from **View** or the Viewport's floating toolbar:

| Mode | What Is Drawn | Best Used For |
|---|---|---|
| **`Meshes`** *(default)* | Full glTF/primitive `Mesh` components on bodies that have them, plus lit simplified shapes for meshless bodies and mechanism elements (optional translucent shape overlay via `mesh_shapes_opacity`). | Final presentations and CAD-backed models. |
| **`Shapes`** | Suppresses body meshes and renders every body (bars, plates, mass blocks), ground anchor, joint glyph, spring coil/damper tube, and sensor as lit, shadow-casting simplified shapes. | Rapid prototyping and visually checking linkage geometry without CAD clutter. |
| **`Wires`** | Minimalist stick-and-glyph wireframe view showing body links from origin to attachment points, joint axes, spring coils, and rings. | Inspecting internal joints obscured by solid geometry or maximizing visual clarity. |
| **`Shapes and wires` (`Both`)** | Draws lit simplified shapes overlaid with wireframe links and glyphs. | Debugging joint axes and assembly alignment alongside solid silhouettes. |

![Double pendulum rendered in Shapes mode with custom Visual overrides: thickened upper bar, custom red box lower link, spring coil, and ground anchor](../assets/images/gui/shapes.png)

![The same double pendulum rendered in Wires (stick-and-glyph wireframe) mode](../assets/images/gui/wires.png)

### Customizing Simplified Shapes with the `Visual` Component

Add a **`Visual`** component to any body, joint, spring-damper, sensor, or attachment point (or use the **Simplified** shape tab in Properties) to customize its procedural shape without affecting simulation physics:

- **`mode`:** `auto` (generated geometry), `custom` (explicit `box`, `cylinder`, `sphere`, or `capsule` with `size` and body-frame `offset`), or `hidden` (hides this element only).
- **`thickness`:** Scales bar/plate/joint/coil thickness in `auto` mode while preserving exact geometric lengths.
- **`use_color` & `color`:** Override the default category color with a custom linear RGB color.
- **`opacity`:** Controls per-entity simplified-shape translucency (`0` invisible to `1` opaque). Separately, when viewing a model in `Meshes` mode, Properties also provides a contextual **`Ghost 30%`** quick action that sets the viewport overlay `mesh_shapes_opacity` to `0.3` (`view.set_overlays {"mesh_shapes_opacity": 0.3}`) so simplified element shapes (joints, sensors, attachment points) appear faintly alongside CAD meshes.

---

## 4. Graphics Quality Presets & Headless Screenshots

Open **Edit > Preferences > Graphics** to tune rendering quality. Graphics quality is an **editor preference** (stored in `preferences.json`, never inside `.msim` model files); when exporting a standalone executable, you separately choose the default quality preset bundled in the pack.

![Floating Graphics quality settings panel showing the default 'high' preset and per-setting overrides](../assets/images/gui/graphics.png)

| Setting | `low` | `medium` | `high` *(default)* | `ultra` |
|---|---|---|---|---|
| **Shadows** | Off | On | On | On |
| **Shadow Map / Cascades** | 1024 / 1 | 1024 / 2 | 1024 / 3 | 2048 / 4 |
| **Shadow Filter (blocker / taps)** | Hard (1 / 1) | Soft (8 / 8) | Soft (12 / 16) | Soft Wide (16 / 32) |
| **Ambient Occlusion (slices × steps)** | Off | Low (1×4) | Medium (2×4) | High (3×6) |
| **Anti-Aliasing** | FXAA | FXAA | FXAA | MSAA 4× *(also None, MSAA 2×/8×)* |
| **Resolution Scale** | `0.75` | `1.0` | `1.0` | `1.0` *(adjustable `0.25..2.0`)* |
| **Frame Cap (FPS)** | `30` | `60` | `0` (uncapped) | `0` (uncapped) |
| **VSync** | On | On | On | On |

Any individual setting can be overridden below the preset buttons (switching the preset label to custom). Scripts and agents can query or adjust quality via `view.get_quality` and `view.set_quality`.

### Selecting a Vulkan Device & Capturing Headless Screenshots

By default, `msim-editor` automatically prioritizes **discrete GPU → integrated GPU → virtual GPU → CPU rasterizer**. To force a specific device (for example, Mesa's deterministic CPU rasterizer **lavapipe** in CI), set the `MSE_VK_DEVICE` environment variable to a device index or substring of its name:

```bash
MSE_VK_DEVICE=llvmpipe msim-editor --headless \
  --open assets/examples/models/crankslider.msim \
  --width 1600 --height 900 --frames 3 --screenshot crank.png
```

In an active socket or MCP session, you can also capture PNGs of the full window, viewport, or individual plot panels with `msimctl screenshot viewport out.png` or the `agent.screenshot` command.

---

**Next:** Unlock Lua 5.4 scripting, headless CLI/MCP automation, and standalone executable export in [Scripting, AI Agents & Standalone Export](scripting-and-automation.md).
