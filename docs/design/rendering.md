# Rendering design: top-tier visuals on Bevy and Metal

Master architecture, budgets, stated accuracy, image-quality pipeline, automated visual checks, the beauty-shot sign-off
harness and an honest engine comparison for Kinetic's renderer (Phases 2–4 of [`docs/PLAN.md`](../PLAN.md); plan sections
3.1, 4, 8.1, 14.4a, 17, 18.4a, 19.2, 20, 21, 21.2a and 22.4).

**Status:** design, reviewed 2026-12-11 against the sources of `bevy 0.20.1` and `wgpu 30.0.2` in the lockfile. Work
starts only after the core passes its stress gate (`PLAN.md` §17.1, §21.6). Every GPU time in this suite is an
**estimate for the owner's Mac, not a measurement**; the first task of Phase 2 measures them (§7, step 2.0).

The owner's goal (`PLAN.md` §21): *"I want this game to be one of the best visually looking games present currently"* —
world, vehicles, interiors, materials, weather, water, day and night — at **High, 60 fps at 1080p** on the owner's Mac
(**Mac mini, Apple M4, 10-core GPU, 16 GB unified memory**, `PLAN.md` §3.1, §12.4), with no stutter, and an **Ultra**
setting for photo mode and screenshots.

Three domain documents sit beside this master:

| Document | Scope | Key techniques (High, 1080p, M4 estimate) |
| --- | --- | --- |
| [`rendering-lighting.md`](rendering-lighting.md) | Sky, sun, moon and stars, global illumination on Metal, shadows, real electrical lamps, night | Bevy's Hillaire (2020) atmosphere coupled to `kn-weather-radiation`; three-cascade DDGI (Majercik et al. 2019, 2021) traced with wgpu's experimental Metal ray queries, SDF fallback; Bevy's GTAO and contact shadows; our SSR on the forward prepass; stabilised, partly cached CSM with PCSS; cached local shadow atlas; lamps photometrically driven by `kn-net-dc`/`kn-net-ac` through Bevy's light textures (**≈ 5.2 ms**) |
| [`rendering-materials-geometry.md`](rendering-materials-geometry.md) | Simulation-driven layered PBR, the §18.4a parts design language, dense geometry, damage, terrain, roads, vegetation, people | `ExtendedMaterial<StandardMaterial, KineticSurfaceExt>` layering wetness, snow, dust, mud, rust, soot and blackbody glow; Bevy's clustered decals; merged rigid-group chunks on Bevy's GPU culling and two-phase occlusion culling; `VisibilityRange` dithered LOD; Bevy meshlets for dense static world (M3/M4 only); `DeformCage` vertex deformation; terrain clipmap with the dirty fine-patch atlas; wind foliage and impostors; physics-driven skinned people (**≈ 2.8 ms**) |
| [`rendering-atmosphere-effects-flow.md`](rendering-atmosphere-effects-flow.md) | Volumetric clouds and fog, precipitation, lightning, exhaust smoke, dust, fire, FFT ocean, rivers, underwater, the §14.4a flow view | Raymarched clouds from `CloudFieldTex` (Schneider & Vos 2015; Hillaire 2016); `160 × 90 × 64` froxel fog (Wronski 2014; Hillaire 2015) lit by sun and clustered lamps; shelter-masked GPU rain and snow; smoke from `ExhaustAfterState`; the shared CPU–GPU FFT ocean of `air-water-hydro.md` §1.2 (Tessendorf 2001; Horvath 2015); the instanced flow view (**≈ 3.9 ms** in normal play) |

**Clean room.** Every technique here comes from a public paper, standard or conference talk, implemented from the
published text. Some talks were given by game studios at SIGGRAPH or GDC (Schneider & Vos on clouds, Jimenez on bloom,
Vlachos on flow maps); we use the published method only, never shader code, data, textures, constants or assets from
any game. Constants are ours, from physics or tuned against CC0 reference photographs. The engine code we build on is
Bevy (MIT/Apache-2.0), whose SSAO is based on Intel's XeGTAO (MIT). No GPL, LGPL, AGPL or MPL code or tool is used.

---

## 1. Baseline, what Bevy 0.20.1 provides, and what Metal exposes

### 1.1 The renderer code as it stands

The rebuild (`bevy = "=0.20.1"`, `wgpu 30.0.2`, Metal on macOS) has a minimal Phase 1 visual shell:

- **`crates/kn-shell`:** `DefaultPlugins`, a `1280 × 720` window (`boot.rs`), one `DirectionalLight` of `20,000` lux
  with shadows (`scene.rs`), flat `StandardMaterial` meshes, a fly camera and the `F3` performance overlay.
- **`crates/kn-agent-host` (`docs/decisions.md` §8):** with `--agent`, every game camera and the UI render to an
  `Image` target; screenshots save that image, so they are the same whether the window is covered or off-screen, and the
  run is paced to 60 fps.
- **`crates/kn-flowview` (`flow.wesl`, `material.rs`, `tube.rs`, `heat.rs`):** tubes on Catmull-Rom splines whose pattern
  moves by the solver's integrated `travel`, with `fwidth` distance fading and thermal tinting; one material instance per
  conductor today (instanced in [`rendering-atmosphere-effects-flow.md`](rendering-atmosphere-effects-flow.md) §5.3).
- **`crates/kn-net-dc/src/lamp.rs`:** a tungsten filament with temperature (`293 K` to `2,700 K`), `R ∝ T^1.2`
  (Rea, *IESNA Lighting Handbook*), switch-on surge, and `Lamp::filament()` / `Lamp::glow()` read-outs.

### 1.2 What Bevy 0.20.1 provides, checked in its source

| Capability | Provided by Bevy 0.20.1 (source checked) | Caveats found in the source | What Kinetic builds |
| --- | --- | --- | --- |
| **Sky and aerial perspective** | `bevy_pbr::atmosphere`: Hillaire (2020) LUTs, several directional lights, aerial perspective, `ScatteringMedium` asset, `AtmosphereEnvironmentMap` generating a sky light probe | Module docs: using it together with `volumetric_fog` "is untested, and might not be physically accurate" (the fog shader does sample the atmosphere's transmittance LUT) | Weather coupling (`SolarState`, turbidity, haze), moon disc and phase, stars, clouds composited into the sky probe, one extinction hand-off to our froxel fog |
| **Global illumination** | Baked `IrradianceVolume`, lightmaps, `EnvironmentMapLight`, `GeneratedEnvironmentMapLight` (runtime-filtered cubemap); `bevy_solari` behind a cargo feature (ReSTIR DI and GI with a hashed world-space radiance cache) | Solari is experimental, needs `EXPERIMENTAL_RAY_QUERY` and binding arrays, and its only integrated denoiser is DLSS Ray Reconstruction (NVIDIA only). **Not verified on Metal** | Camera-anchored cascaded DDGI, traced with Metal ray queries or an SDF fallback |
| **AO, contact shadows, reflections** | `ScreenSpaceAmbientOcclusion` (GTAO, based on XeGTAO); `ContactShadows` (forward or deferred, needs the depth prepass); `ScreenSpaceReflections` | **SSR requires deferred rendering** (`#[require(DepthPrepass, DeferredPrepass)]`) | Our own half-res SSR on the forward prepass (decision §6.2) |
| **Shadows** | Cascaded shadow maps (`CascadeShadowConfig`), soft shadows (`experimental_pbr_pcss`), `ShadowFilteringMethod` (`Hardware2x2`, `Gaussian`, `Temporal`), point and spot shadow maps | — | Texel snapping, cascade caching, a cached local shadow atlas, cloud shadows |
| **Lamps** | Clustered `PointLight`, `SpotLight`; `RectLight` (LTC, `area_light_luts`); `SpotLightTexture`, `PointLightTexture` (cubemap layouts), `DirectionalLightTexture` (`pbr_light_textures`) | `RectLight` casts no shadows; light textures need bindless (Metal argument buffers tier 2: all Apple-silicon Macs) | The photometric bridge from the electrical solvers, synthetic beam patterns, shadow-slot priority |
| **Materials and decals** | `StandardMaterial` (GGX, clearcoat, anisotropy, specular and diffuse transmission, IOR, parallax incl. relief), `ExtendedMaterial`; clustered decals (forward or deferred, 4 textures and a tag each) | Clustered decals need bindless (as above) | `KineticSurfaceExt` layering, decal pooling |
| **Dense geometry** | GPU preprocessing with indirect draws and GPU frustum culling (features present on Metal); two-phase `OcclusionCulling`; `VisibilityRange` (HLOD with dithered cross-fade); `MeshletPlugin` (feature `meshlet`) | Occlusion culling is experimental, needs the depth prepass and is **incompatible with deferred**. Meshlets: Vulkan and Metal only, need `TEXTURE_INT64_ATOMIC`, which wgpu reports only on `MTLGPUFamily::Apple9` (**M3/M4 yes, M1/M2 no**); up to 128 triangles a meshlet; no MSAA; opaque forward and deferred cannot be mixed | Merged rigid-group chunks, instanced cable/hose/fastener passes, `DeformCage` deformation, terrain |
| **Fog and volumes** | `VolumetricFog` + `FogVolume` + `VolumetricLight`: a raymarch through fog-volume boxes, lit by directional, point and spot lights marked volumetric, with their shadows | Per-pixel raymarch per volume (64 steps by default), no froxel grid, no clouds | Scene-wide froxel fog shared with transparents and water; volumetric clouds. Bevy's fog stays as the Phase 2 stand-in |
| **Water** | None | — | FFT ocean, rivers, wakes, underwater |
| **Transparency** | Sorted alpha blending; order-independent transparency | — | Flow-view glass |
| **Anti-aliasing and upscaling** | `TemporalAntiAliasing` (8-sample Halton (2,3) jitter, 5-tap Catmull-Rom history, 3×3 YCoCg variance clipping, after Karis 2014), FXAA, SMAA, CAS; DLSS (NVIDIA only) | TAA works at native resolution: **no temporal upscaler on Metal** | Specular AA in our material; a temporal upscaler only if the budget needs it (§3.1) |
| **Camera and post** | `AutoExposure` (64-bin histogram, metering mask, compensation curve), `Bloom` (mip-chain downsample/upsample after Jimenez 2014), `MotionBlur`, `DepthOfField`, tone mapping incl. `AgX` and `TonyMcMapface` (`tonemapping_luts`), `ColorGrading`, deband dither | AgX LUT is derived from the AgXc project (`luts/info.txt`); its licence is checked before we ship it (§9.1) | Physical exposure calibration, grading against reference boards |
| **Pipeline compilation** | Asynchronous `PipelineCache` | wgpu's `PIPELINE_CACHE` is a **no-op on Metal** (`create_pipeline_cache` returns an empty object): no `MTLBinaryArchive` | Boot-time pre-warm of every pipeline; reliance on macOS's own shader cache, measured cold and warm (§3.3) |

### 1.3 The M4 and Metal: what the hardware has, and what wgpu exposes

| Capability | The hardware | wgpu 30.0.2 on Metal | Consequence |
| --- | --- | --- | --- |
| **GPU class** | 10 cores; Apple publishes no FLOPS figure, reports put FP32 at about 3.6–4.3 TFLOPS; **120 GB/s** LPDDR5X shared with the CPU | — | Compute is close to an Xbox Series S (about 4 TFLOPS, 224 GB/s) with about half its bandwidth, and about a third of a PS5's compute (10.3 TFLOPS, 448 GB/s). `PLAN.md` §21.5's "a current console's class" is generous: plan for Series-S-class work. Full-screen passes are bandwidth-bound first (§3.4) |
| **Hardware ray tracing** | Yes from M3 (M4 included). M1/M2 run Metal's ray-tracing API without dedicated hardware | `EXPERIMENTAL_RAY_QUERY` when macOS ≥ 15 and the device reports `supportsRaytracing` and `supportsRaytracingFromRender`. **Inline ray queries only**: ray-tracing pipelines are unimplemented on Metal | DDGI traces with ray queries in compute. Experimental features are documented by wgpu as possibly containing undefined-behaviour bugs; Bevy enables them for every app, so no `unsafe` in our code, but each use gets a test (§8) |
| **Mesh shaders** | Hardware-accelerated from M3 | `EXPERIMENTAL_MESH_SHADER` exposed; Bevy does not use them | Not used; noted for later |
| **64-bit texture atomics** | Apple9 family (M3/M4) | `TEXTURE_INT64_ATOMIC` on Apple9 only | Bevy meshlets on M3/M4 only |
| **Tile memory** | On-chip tile memory, imageblocks, programmable blending | Memoryless attachments via `TextureUsages::TRANSIENT_ATTACHMENT`; **no tile shaders, imageblocks or framebuffer fetch** | A deferred G-buffer cannot stay on chip: it round-trips memory (≈ 1 ms of bandwidth at 1080p). Favours forward+ (decision §6.2) |
| **MetalFX upscaling** | `MTLFXSpatialScaler`, `MTLFXTemporalScaler` (macOS 13+) | **Not exposed** | Reachable only through `objc2-metal-fx` (Zlib/Apache/MIT) and wgpu's `unsafe` HAL interop: an audited `unsafe` boundary crate, which needs the owner's approval (§9.2) |
| **Binary pipeline archives** | `MTLBinaryArchive` | Not exposed (see §1.2) | Pre-warm at boot |
| **GPU timing** | Timestamps at encoder and pass boundaries | `TIMESTAMP_QUERY` (stage boundaries) where supported | Per-pass timing in the `F3` overlay, one timed pass per budget row |

### 1.4 Floating origin and the read-only simulation boundary

1. **Camera-relative `f32` rendering (`PLAN.md` §7, `terrain.md` §2.4):** the world is `128 × 128 km` (growing to
   `512 km`) in `i64` millimetres / `f64` metres. Extraction subtracts the camera's `f64` anchor, snapped to `256 m`
   steps so temporal history and shadow texel snapping stay stable, before writing `f32` transforms. Within `256 m` of
   the anchor an `f32` metre value resolves about `0.015 mm`, so there is no far-from-origin jitter.
2. **Read-only snapshots (`PLAN.md` §14.1, R21):** the renderer never changes simulation state and never invents an
   animation clock. It reads double-buffered 60 Hz snapshots:

| Snapshot | Owner | What the renderer reads |
| --- | --- | --- |
| `LodRenderAudioSnapshot` | [`lod-systems.md`](lod-systems.md) §4.1 (shared with sound) | Poses (Hermite-interpolated for 30 Hz LOD2), wheel, shaft and rotor angles, exhaust states, lamp states |
| `WeatherRenderSnapshot` | [`weather.md`](weather.md) §3.1 | `SolarState`, `CloudFieldTex`, `SurfaceWeatherTex`, `ShelterBox` list, fog parameters, `LightningStrikeEvent` polylines |
| Dirty terrain fine patches (proposed name `TerrainRenderDelta`) | [`terrain.md`](terrain.md) §10.1 (risk 1 mitigation) | Dirty `32 × 32` height, material, puddle and snow patches; macro LOD updates |
| Ocean, wake and spray buffers (proposed name `HydroRenderSnapshot`) | [`air-water.md`](air-water.md) §3.3, [`air-water-hydro.md`](air-water-hydro.md) §1.2 | Spectral parameters and `t_sim`, `KelvinWakeNode` rings, spray, slam and cavitation emitters, river reaches |
| Damage deltas (proposed name `DamageRenderDelta`) | [`damage-wear.md`](damage-wear.md) §3.4 | Dirty `DeformCage` buffers, per-part `(paint_chip, rust_frac, dust, mud, soot, temp_k)` fields of `PartSurfaceState`, crack and glass decals, leaks, `kn-fire` HRR |
| `PersonRenderSnapshot` | [`person.md`](person.md) §3 | 15 solved link poses, `HandPose`s, gaze, breath mist, LOD2 crowd instances |
| `ExhaustAfterState` (via the LOD snapshot) | [`machines-engines.md`](machines-engines.md) §4, §6.1 | `ṁ_exh`, `T_exit`, `v_exit`, `Δp_pulse`, `ṁ_soot`, `ṁ_white`, `ṁ_oil` |
| World tiles (`RoadGraph`, `TreeInstance`, buildings) | `world*.md` (being written) | Road and junction meshes, building kits, cliffs, vegetation instances, street-lamp circuit bindings |

The three "proposed names" are this design's names for seams the owning designs describe without naming; the owning
design adopts or renames them when it is implemented.

---

## 2. Quality tiers and stated accuracy

### 2.1 Tiers

**High at 1080p, 60 fps on the owner's M4** is the design target (`PLAN.md` §21.3). **Ultra** is for photo mode and
beauty-shot review (about 40 fps on the M4 is acceptable). **Medium** is for 1440p on the M4 or an M1/M2-class Mac at a
reduced render scale (unverified: no such Mac is in the test plan, `PLAN.md` §11.7). **Low** is the fallback for the
largest stress scenes.

| Subsystem | Low | Medium | **High (target)** | Ultra (photo mode) |
| --- | --- | --- | --- | --- |
| **Render scale and AA** | 75% + FXAA + CAS | 100% + TAA (1440p: 75% + upscaler) | **100% + Bevy TAA + specular AA**; temporal upscale from 85% only if §3.4 needs it | 100% + TAA; 2× supersampled stills |
| **Global illumination** | Sky probe + ambient | 2-cascade DDGI, quarter ray budget (SDF tracing on M1/M2) | **3-cascade DDGI, 256 k rays/frame + GTAO** | Dense DDGI (4× rays); Solari only if verified on Metal |
| **Reflections** | Sky probe | Half-res SSR + probes | **Half-res SSR + parallax-corrected probes + sky probe** | Full-res SSR + probes |
| **Sun and moon shadows** | 3 × `1024²` CSM, PCF | 4 × `2048²`, PCF | **4 × `2048²`, PCSS, far cascades cached, contact shadows** | 4 × `4096²`, PCSS, more contact steps |
| **Local lamp shadows** | 4 spot maps `512²` | 16 atlas tiles (`4096²`) | **48 cached atlas tiles (`4096²`)** | 96 tiles (`8192²`) |
| **Materials** | Single layer + wet tint | Layered (wet, snow, dirt) | **Full layering (clearcoat, flakes, ripples, parallax, rust, soot, blackbody)** | + more parallax steps, micro-detail |
| **Geometry** | LOD bias +1 | GPU culling | **GPU + occlusion culling, dithered LOD, meshlets for dense static world** | LOD bias −0.5 |
| **Clouds** | 2D cloud dome | Quarter-res raymarch | **Half-res, 1-in-4 pixels a frame, 48 steps, cloud shadows** | Full-res, 96 steps |
| **Volumetric fog** | Analytic height fog | `128 × 72 × 48` froxels, sun only | **`160 × 90 × 64` froxels, sun + clustered lamps** | `240 × 135 × 128` |
| **Ocean** | 2 bands `128²` | 3 bands `256²`, refraction | **3 bands `256²`, refraction, SSS, foam, wakes, underwater** | 3 bands `512²`, caustics |
| **Smoke and precipitation** | 256 billboard puffs | 1,024 lit puffs | **4,096 six-way-lit puffs, heat haze, 12 k rain/snow** | 8,192 puffs, raymarched hero plume, 24 k precip |
| **Post** | AgX + bloom | + auto exposure | **AgX, histogram auto exposure, bloom, motion blur** | + depth of field |
| **GPU estimate (M4, 1080p)** | ≈ 4.7 ms | ≈ 9.2 ms | **≈ 13.1 ms (frame cap 14.0 ms)** | ≈ 25 ms |

### 2.2 Stated accuracy

What is physical, what is an approximation, and the tolerance a test checks (tests in §3.7 and in each domain
document). This table extends [`validation.md`](validation.md) §5 for the in-game manual.

| Visual quantity | Model | Stated accuracy (test) |
| --- | --- | --- |
| Ground illuminance from sun and sky | Hillaire (2020) atmosphere scaled to `kn-weather-radiation`'s DNI and DHI | Horizontal illuminance read by a virtual lux meter within ±5% of the weather solver's value, clear and overcast |
| Exposure | Histogram auto exposure in EV100; manual in photo mode and beauty shots | Within ±0.3 EV of the target on the exposure chart scene |
| Lamp output | Flux and CCT from the solver's filament temperature or LED current (`rendering-lighting.md` §4.1) | Flux within ±5%, CCT within ±100 K of the bridge formula; 12 V vs 8 V luminance ratio within 5% |
| Shadow penumbra | PCSS with the sun's real angular diameter (`0.53°`) | Penumbra width within one shadow texel plus the filter radius of the geometric value |
| Diffuse GI | DDGI probes (an approximation, not a path tracer) | Within 20% of an offline path-traced reference in the GI test box; no visible leak through a closed `2 mm` panel (leak test) |
| Fog visibility | Koschmieder, from `weather-synoptic.md` `visibility_m` | A black target at `visibility_m` shows contrast 0.05 ± 0.01 |
| Cloud cover | Raymarched density from `CloudFieldTex` | Sky fraction covered within ±5% of the texture's coverage |
| Smoke opacity | Beer–Lambert with soot mass extinction about `8.7 m²/g` (Mulholland & Croarkin 2000) | Transmittance through a puff within 10% of `exp(−K_m ρ_soot L)` |
| Ocean surface | Shared CPU–GPU bands (`air-water-hydro.md` §1.2) | Shared bands equal to the CPU heights within `1 mm`; GPU-only harmonics are documented detail the hull ignores |
| Flow view | Solver `travel`, angles, currents | Pattern travel within 3% of `∫ v dt`; angles within `1°` |
| Blackbody glow | Planck's law in scene-referred luminance | Chromaticity of `798 K` to `1,500 K` within 0.01 (CIE 1931 xy) of the Planckian locus |

---

## 3. Image quality, frame pacing, budgets and automated checks

### 3.1 Anti-aliasing and upscaling

Cables, lattices, bolt heads, radiator fins, clearcoat and thin power lines alias without temporal accumulation
(`PLAN.md` §21.1 point 5: "no shimmer, no popping, no flicker").

1. **Bevy's TAA is the base** (it already has Halton jitter, Catmull-Rom history sampling and YCoCg variance clipping,
   after Karis 2014). Our additions:
   - **Specular anti-aliasing** in `KineticSurfaceExt`: roughness widened from screen-space normal variance (Kaplanyan
     et al. 2016; Tokuyoshi & Kaplanyan 2019), so chrome rods and thin cables do not sparkle before TAA sees them.
   - **Exact motion vectors** for everything that moves: rigid parts, turning wheels and gears, skinned people and
     `DeformCage` vertices (previous-frame cage deltas kept for one frame), so moving machinery does not ghost.
   - A **reactive mask** for particles, smoke, water and the flow view, so translucent motion does not smear.
   - CAS (`bevy_anti_alias`) at about `0.25–0.35`, judged by the MTF test (§3.7).
2. **Render scale.** Phase 2 runs High at 100% with Bevy's TAA. A temporal upscaler (our WGSL, after Karis 2014 and
   public temporal-upscaling talks) is built in Phase 3 only if the measured budget needs the ≈ 25% saving of rendering
   at 85%. MetalFX's temporal scaler would be cheaper and better than our own but needs an `unsafe` boundary crate:
   that is an owner decision (§9.2).

### 3.2 Exposure, bloom, tone mapping and grading

Luminance is in physical units from the sky down to dashboard LEDs (Lagarde & de Rousiers 2014).

| Stage | Technique | Day and night behaviour |
| --- | --- | --- |
| **Scene-referred HDR** | `Rgba16Float` (or `Rg11b10Float` where alpha is unused) in `cd/m²`, `lux`, `lm` | Sun about `100,000 lux`, overcast about `10,000 lux`, full moon `0.1–0.3 lux`, headlamp `1,000–3,000 lm`, instrument backlight `50–200 cd/m²` |
| **Auto exposure** | Bevy `AutoExposure`: 64-bin log histogram, metering mask weighting the centre and clamping the sky, compensation curve; range set to about `EV100 −3 … +16`; brightening faster than darkening | Night lamps, moonlit snow and gauges read naturally; locked to manual EV100 in photo mode and beauty shots |
| **Bloom** | Bevy `Bloom::NATURAL` (energy-conserving downsample/upsample mip chain after Jimenez 2014), no threshold | Halation around headlamps, arcs, glowing manifolds and sun glints, without washing out paint |
| **Tone mapping** | `Tonemapping::AgX` (Sobotka's AgX, Bevy's LUT) if its licence passes (§9.1); else `TonyMcMapface` (MIT) | Hue-stable highlights on sodium lamps, indicators, brake lights, sunsets and flow-view colours |
| **Grading** | `ColorGrading` + one neutral creative LUT matched to the §20.7 reference boards; deband dither | One colour science for day, night, rain and snow; no banding in dusk skies and fog |
| **Motion blur, depth of field** | `MotionBlur` (subtle shutter); `DepthOfField` only in photo mode | Fast fans, wheels and rotors blur naturally |

### 3.3 Frame pacing with no stutter (`PLAN.md` §22.4)

Rules: menu in `< 5 s`, world in `< 15 s`, a vehicle spawn with no frame over `16.7 ms`, no shader compilation in play.

1. **Pipelines compiled ahead of use.**
   - A **pipeline manifest** (`assets/render/pso_manifest.ron`), generated by enumerating material permutations,
     shadow and prepass variants, flow-view states and post passes, and checked in CI against the pipelines the game
     actually requests (a missing entry fails).
   - Boot queues every manifest entry into Bevy's `PipelineCache` on background tasks during the splash and menu.
     wgpu compiles MSL source at run time and has no binary archive on Metal (§1.2), so the first launch after an
     install or OS update compiles everything; macOS's own shader cache makes later launches fast. Both are measured
     against the `5 s` budget; a world load waits for any pipeline still compiling rather than hitch in play.
   - **Few permutations:** `KineticSurfaceExt` is one ubershader with branch-free layer weights in per-instance data,
     not one shader define per combination; target under 40 material pipelines.
2. **Streaming and uploads without hitches** (`≤ 0.4 ms` a frame of upload work):
   - A double-buffered staging ring (`8 MB` a frame; unified memory, so no PCIe copy).
   - World tiles, generated part meshes and KTX2/ASTC textures are prepared on Bevy's `AsyncComputeTaskPool` and
     committed through a time-sliced queue (`≤ 4` meshes and `≤ 2 MB` of mips a frame). A 100,000-part vehicle builds
     its merged chunks off-thread and binds them in one frame (`PLAN.md` §17.2, §22.4).
   - Dirty `DeformCage` buffers (`~1–3 KB` a panel) and terrain patches (`32 × 32 × 8 B = 8 KB` each, capped at 200,
     `1.6 MB`, a frame) write into pre-allocated buffers and atlases: no reallocation in play.
3. **Overlap:** Bevy's pipelined rendering runs frame N's render thread and GPU work while the main thread simulates
   frame N+1; the frame period is `max(main, render thread, GPU)` (budgets in §3.4–3.5).

### 3.4 GPU budget per pass (1080p High, 60 fps, M4)

Shown live in the `F3` overlay from GPU timestamps (`PLAN.md` §21.3). A pass over its cap turns its row red and fails the
perf gate. **Confidence** says how much to trust the estimate before step 2.0 measures it.

| # | Pass | Resolution | Target | Cap | Confidence | Owner doc |
| --- | --- | --- | --- | --- | --- | --- |
| 1 | GPU culling and depth pyramid (Bevy GPU preprocessing, two-phase occlusion) | Full | `0.30` | `0.40` | Medium | materials |
| 2 | Shadows: CSM 4 × `2048²` (cascades 2–3 cached, re-rendered every 2nd/4th frame), dirty local-atlas tiles, cloud shadow map | `2048²` × 4 + tiles | `1.90` | `2.30` | Medium | lighting |
| 3 | Prepass: depth, normals, motion (vehicles, `DeformCage`, terrain, meshlets, vegetation) | 1080p | `1.00` | `1.30` | Medium | materials |
| 4 | DDGI probe update (ray queries, ray budget 256 k/frame) | Probe atlas | `1.00` | `1.30` | **Low** | lighting |
| 5 | GTAO (half-res) and contact shadows | 540p / 1080p | `0.60` | `0.80` | High | lighting |
| 6 | Opaque forward+ shading: layered surfaces, clustered lamps and light textures, decals, DDGI and probe sampling | 1080p | `2.20` | `2.70` | Medium | materials + lighting |
| 7 | SSR (half-res) and reflection-probe resolve | 540p | `0.60` | `0.80` | Medium | lighting |
| 8 | Sky LUTs, sky, and clouds | LUTs + 540p (1 in 4) | `1.50` | `1.90` | Medium | lighting + atmosphere |
| 9 | Froxel fog | `160 × 90 × 64` | `0.70` | `0.90` | Medium | atmosphere |
| 10 | Water (when in view): FFT, surface, refraction, underwater | `256²` × 3 + 1080p | `1.00` | `1.30` | Medium | atmosphere |
| 11 | Transparents: glass, smoke, dust, rain/snow, lightning, heat haze (or the flow view, `≤ 0.80`) | 1080p / 540p smoke | `1.10` | `1.50` | Low | atmosphere + materials |
| 12 | TAA and CAS | 1080p | `0.35` | `0.50` | High | master |
| 13 | Post (auto exposure, bloom, tone mapping, grading, motion blur) and UI | 1080p | `0.85` | `1.10` | High | master |
| | **Whole frame** | | **`13.10`** | **`14.00`** | | |

- **The frame cap is 14.0 ms**, not the sum of the pass caps: `2.7 ms` of the `16.7 ms` frame stays free for the macOS
  compositor (which shares the GPU), frame-to-frame variance and the worst beauty shot. Not every scene pays every row
  at once (water and heavy weather rarely peak together), but the beauty shots are measured with everything on.
- **Bandwidth sanity check.** One full-screen `Rgba16Float` read and write at 1080p moves `2 × 16.6 MB`; at the M4's
  `120 GB/s` (about `90 GB/s` usable) that is `≈ 0.37 ms` before any arithmetic. The table above has about eleven
  full-resolution read-write equivalents (prepass, shading, SSR and AO inputs, transparents, TAA, post), `≈ 4 ms`, which
  is why AO, SSR, clouds and smoke run at half resolution, why post passes are fused where Bevy allows, and why the
  opaque path is forward+ (§6.2).
- **Weather share** (sky `0.30`, clouds `1.20`, cloud shadows `0.10`, fog `0.70`, precipitation `0.40`, wet-material
  marginal cost `≈ 0.35` inside pass 6) is `≈ 3.05 ms`, inside `weather.md` §3.1's `≤ 4.3 ms`.
- **The flow view** (`≤ 0.80 ms`) dims weather particles and distant foliage when on, so the frame stays under its cap
  even on the 100,000-part vehicle.

### 3.5 CPU budget per frame (M4, 60 fps)

| Thread | Work | Average | Worst |
| --- | --- | --- | --- |
| Main | Simulation (`PLAN.md` §17.3, everything at once) | `≤ 8.0 ms` | `≤ 12.0 ms` |
| Main | Game systems, snapshot publish and render extraction | `≤ 2.0 ms` (extraction `≤ 0.8`; split in [`consistency.md`](consistency.md) §3.2) | `≤ 3.0 ms` |
| Render | Bevy prepare/queue, our passes' CPU work, command encoding | `≤ 6.0 ms` | `≤ 9.0 ms` |
| Workers | Streaming, mesh and LOD generation, decoding, BLAS build requests | Off the frame | Never blocks a frame |

Extraction is the one step that stops both threads, so it stays small: snapshots are copied as flat buffers, not
entity by entity. The 100,000-part vehicle reaches the render world as about `120–350` merged chunks, not 100,000
entities (`rendering-materials-geometry.md` §3.2).

### 3.6 Memory budget (16 GB unified memory)

`PLAN.md` §3.1 caps the game **under 6 GB at High**. macOS also limits the GPU working set (Metal's
`recommendedMaxWorkingSetSize`, about two-thirds to three-quarters of RAM), far above our GPU share.

| Pool | Budget | Cap | Notes |
| --- | --- | --- | --- |
| CPU simulation core | `0.90 GB` | `1.50 GB` | Macro terrain `106 MB`, fine patches `≤ 120 MB`, stress scenes `≤ 300 MB` |
| CPU game, ECS, audio, scripts, asset cache | `0.60 GB` | `1.00 GB` | Bevy ECS, motion clips, audio buffers, Luau VMs |
| Render targets (HDR, prepass, TAA history, half-res AO/SSR/clouds, froxels, bloom, depth pyramid) | `0.25 GB` | `0.40 GB` | About `180 MB` computed at 1080p |
| Shadow maps and atlases (CSM `2048²` × 4, local atlas `4096²` D16, cloud and shelter maps `1024²`) | `0.12 GB` | `0.20 GB` | `64 + 32 + 4 MB`; Ultra's `8192²` atlas adds `96 MB` |
| DDGI, sky probe, reflection probes | `0.06 GB` | `0.10 GB` | 13,824 probes `≈ 24 MB` (`rendering-lighting.md` §2.2), 16 local probes `128²` `≈ 16 MB` |
| Streamed textures (KTX2 ASTC/BC, terrain splats, decals, light textures, fonts) | `1.20 GB` | `1.60 GB` | Mip streaming evicts unused top mips under the cap |
| Geometry (part meshes, chunk buffers, instances, meshlets, `DeformCage`, terrain atlas, ocean, ray-tracing BLAS/TLAS) | `0.55 GB` | `0.75 GB` | Meshlet heap `256 MB`, terrain atlas `32 MB`, ocean `16 MB`, GI proxy BLAS `≈ 70 MB` |
| Staging ring and command buffers | `0.08 GB` | `0.15 GB` | |
| CPU world data (`world.md` §9) | `0.32 GB` | `0.40 GB` | Roads, parcels, building descriptions, vegetation masks, deltas |
| **Whole process** | **`4.08 GB`** | **`5.70 GB`** | Under `6 GB`; about `10 GB` left for macOS and tools. Pool caps never all coincide; the process cap governs |
| Builder, while building (`builder.md` §10) | `1.00 GB` | `1.20 GB` | Editor state, undo, meshgen caches; the process is then `5.08 GB`, still under the `5.70 GB` cap |

### 3.7 Automated still and motion glitch checks

`PLAN.md` §8.1 and §21.4 keep what worked in the first game: still-shot glitch detection, motion-glitch detection and the
TAA softness test, rebuilt from public methods as `kn-visual-check` (a `tool` crate, no Bevy), working on PNG sequences
captured through the offscreen harness. Per §8.1 they run by hand when the renderer changes and at every gate, plus on
the agent player's routes; they never slow `just ci`. Each motion capture also saves the renderer's own depth and motion
vectors, so motion compensation uses exact vectors instead of estimated optical flow.

| Check | Input | Method | Pass |
| --- | --- | --- | --- |
| **1. Broken pixels** | Every frame | NaN/Inf in the HDR capture, missing-asset magenta, black tiles from a blown-out bloom, black frames | Zero NaN or magenta pixels; a black frame aborts the run |
| **2. Exposure** | Every beauty shot | Luminance percentiles `P1`, `P50`, `P99` and clipped-white fraction | Day outdoors: `P50 ∈ [0.18, 0.55]`, clipped `< 4%`; night with lamps: `P50 ∈ [0.02, 0.18]`, `P95 > 0.20` |
| **3. Softness (MTF)** | Slanted-edge chart, still and panning | ISO 12233 slanted-edge MTF50 against a 4×-supersampled render of the same view | Still `MTF50 ≥ 0.72 ×` reference; panning at `15°/s` `≥ 0.58 ×` |
| **4. Shimmer and flicker** | 60 frames, fixed camera and slow pan | Second temporal difference `|I(t) − 2I(t−1) + I(t−2)|` after reprojection by the captured motion vectors, masked where lights really change | 99th percentile `≤ 0.025` (catches shadow acne, specular sparkle, Z-fighting, probe boil, cloud noise) |
| **5. LOD pops and seams** | Camera dolly `5 m → 400 m` over terrain, roads, trees and vehicles | Frame-to-frame local SSIM drop after reprojection; sky-coloured pixels along tile boundaries | No single-frame `ΔSSIM > 0.04` outside cuts; no seam pixels |
| **6. Solver–picture agreement** (`PLAN.md` §14.5) | Flow-view and moving-part labs, frames `N` apart | Pattern shift vs `∫ v dt`, wheel and gear angle vs solver, lamp luminance at 12 V vs 8 V | Travel within 3%; angles within `1°`; lamp ratio within 5% of the bridge |
| **7. Regression against signed-off baselines** | Beauty shots | FLIP (Andersson et al. 2020, implemented from the paper) and SSIM | Mean FLIP `< 0.05` passes; `0.05–0.12` goes to eye review; `> 0.12` is a regression until the owner re-signs |

---

## 4. Beauty shots and the owner's sign-off (`PLAN.md` §21.4, §21.2a, §14.4a)

The look is judged by rendered images beside real photographs and footage, and signed off by the owner at the Phase 2, 3
and 4 gates.

### 4.1 The reference set: twelve shots (fourteen frames)

| ID | Shot | Time, weather, light | What it proves |
| --- | --- | --- | --- |
| **BS-01** | Forest road at dawn (§21.4) | Sun `+4°`, valley radiation fog, dew | Dawn scattering, sun shafts in fog, dew on asphalt, wind-swayed pines without pops |
| **BS-02** | City street at noon (§21.4) | Sun `+58°`, scattered cumulus | Crisp soft-edged shadows, bounce light under overhangs and vehicles, clean junctions, kerbs and markings |
| **BS-03** | Coast at dusk (§21.4) | Sun `+2°`, moderate swell, cirrus and stratocumulus | Backlit wave crests, sun glitter on the FFT ocean, shoreline foam, sunset clouds |
| **BS-04** | Town at night in rain (§21.4) | Moonless, `12 mm/h`, wet asphalt and puddles | Street lamps on the town's circuits, headlamp beams in fog, puddle reflections with ripples, sheltered rain |
| **BS-05** | Snowy mountain pass (§21.4) | Winter afternoon, `35 cm` snow | Snow on upward faces with glints, ruts showing dark ground, sky-blue fill in snow shadows, condensing exhaust |
| **BS-06** | Harbour in fog (§21.4) | `180 m` visibility, a trawler and a crane | Depth in fog, navigation lights and floodlight beams, water refraction, wet quays |
| **BS-07** | Workshop interior (§21.4) | Overhead LED bays, daylight through an open roller door | Interior bounce light without leaks through closed walls, oiled tools, clearcoat steel, crisp gauges and screens |
| **BS-08a / b** | Excavator digging; crane lifting (§21.2a) | Overcast afternoon | Deformed soil and spoil, black puff at the load step clearing with boost, dust, mud and worn steel; boom, rope and load under real lamps |
| **BS-09a / b** | Genset taking a block load; diesel truck pulling uphill (§21.2a) | Golden hour | Black smoke as the governor opens before the turbo spools, glowing manifold and turbo, heat haze, rain-cap chatter; a hot jet at the tailpipe on an 8% grade |
| **BS-10** | Engine bay and cab controls close up (§18.4a) | Workshop key light, bonnet open | Size-scaled bevels, looms with clamps and grommets, crimped fittings, backlit switches, the engine rocking on its mounts |
| **BS-11** | Flow view: engine cutaway and crane hydraulics (§14.4a) | Daylight, flow view on | Glass-ghosted body with outlines, live crank and combustion cutaway, laminar and turbulent oil, shaft power bands |
| **BS-12** | Flow view: cold start at night (§14.4a) | `−10 °C`, glow plugs and starter cranking | Starter current pulse, headlamps dimming with the voltage sag, battery discharge, cold intake to hot exhaust gas |

BS-08 and BS-09 are two frames each because §21.2a names four events; each has its own reference footage.

### 4.2 Capture, comparison and sign-off

1. **Capture (`just beauty [tier]`)** runs `kinetic --beauty-suite` through the offscreen harness (`docs/decisions.md`
   §8), silent and with a scratch `HOME`. Each shot loads a saved simulation state (vehicles, weather, ocean, time),
   locks the camera and a manual EV100 (plus one auto-exposure shot), runs 64 frames to converge TAA, probes, fog and
   clouds, then saves: the High PNG and per-pass GPU timings; the Ultra PNG; a 60-frame sequence with depth and motion
   vectors for the motion checks; for BS-08/09, a 10-second clip for comparison with the reference footage.
2. **Review packet:** a static HTML contact sheet in `scratch/beauty/<commit>/` shows each shot beside (a) its CC0 or
   public-domain reference photo or footage (`docs/art/reference-boards/`), (b) the last signed-off baseline with a FLIP
   heat map, (c) the `kn-visual-check` results, (d) the GPU timings against §3.4.
3. **Best-game comparison** (`PLAN.md` §21.4): screenshots of today's best-looking games in similar scenes are shown
   beside ours to measure the gap only. They stay in the owner's local reference folder, never in the repository, and
   nothing is sampled, traced or colour-picked from them (clean room).
4. **Sign-off:** the owner reviews the packet at each gate and decides. The verdict, the commit and the shots approved
   are recorded in `docs/decisions.md`; only then are the baselines re-blessed. The agent player files anything flat,
   fake, flickering or wrong as a `visual` bug between gates.
5. **Gates:**
   - **Phase 2 (renderer baseline):** BS-02, BS-07, BS-10, BS-11 at budget and signed off.
   - **Phase 3 (vertical slice):** all twelve shots pass `kn-visual-check`, hold `≤ 14.0 ms` GPU and `< 6 GB`, and are
     signed off.
   - **Phase 4 (whole region):** the same bar across every biome, plus the agent player's long routes.

---

## 5. Honest comparison: Bevy 0.20 with our own passes vs Unreal Engine 5 (`PLAN.md` §4, §21.5)

The owner chose Bevy (`PLAN.md` §11.1) and asked for honesty about the gap (§21.5). The simulation crates have no Bevy
dependency, so they survive either choice; everything above them (game, builder, screens, flow view, labs, agent
harness) would be rewritten under Unreal.

### 5.1 Side by side

| Dimension | Bevy 0.20 + our passes | Unreal Engine 5 | Verdict |
| --- | --- | --- | --- |
| **Global illumination** | DDGI (diffuse only, probe-resolution limited) + GTAO + SSR + probes; Solari unproven on Metal | Lumen: software tracing everywhere, hardware ray tracing where supported, multi-bounce diffuse and rough reflections. On Apple silicon UE 5.2 used software Lumen only; Epic's 2025 macOS report lists hardware Lumen support per device (not checked here) | **Unreal is clearly better**, most visibly in tight interiors (engine bays, cabs) and glossy reflections of off-screen objects |
| **Dense geometry** | Merged chunks, dithered LOD, Bevy meshlets (static only, M3/M4) | Nanite: cluster LOD and streaming for dense static and, increasingly, deforming meshes; on Mac needs M2 or later and macOS 15 (Epic, 2025) | **Unreal is clearly better** for scanned rock and architecture. For Kinetic's generated, moving, deforming parts the gap is smaller: both rely on instancing and LODs |
| **Shadows** | Cached CSM + PCSS + contact shadows + local atlas | Virtual shadow maps: one high-resolution system for sun and many lights | **Unreal is better**: no cascade seams, crisp detail at distance |
| **Characters** | Our skinned workers driven by the person solver | MetaHuman tooling. Since June 2025 MetaHuman characters may be used in other engines under the UE EULA, so the asset gap narrows; the authoring tools stay Unreal-centred | **Unreal is better** for close-up faces; Kinetic's camera rarely needs them |
| **Sky, clouds, water, effects** | Bevy atmosphere + our clouds, froxel fog, shared FFT ocean, solver smoke | SkyAtmosphere, VolumetricCloud, Water, Niagara, heterogeneous volumes | **Unreal has more ready-made**; but the parts that must follow the simulation (ocean phase-locked to buoyancy, smoke from `ExhaustAfterState`, the flow view) are custom work in either engine |
| **60 fps at 1080p on the base M4** | We choose every pass and pay only for what we draw; our estimate is ≈ 13 ms (unmeasured) | Epic targets Lumen + Nanite + VSM at 60 fps on PS5/XSX-class GPUs with TSR from below native; the base M4 has about a third of that compute and a quarter of the bandwidth. Our estimate: full features need aggressive TSR or lower settings to hold 60 fps (unmeasured) | **Bevy has more headroom** because it does less; Unreal would need its scalability settings cut, which removes some of its advantage |
| **Mac** | Native Metal through wgpu; Mac is the only target (`PLAN.md` §11.3) | Supported and improving (Epic's macOS parity work), but behind Windows; the editor is heavy on 16 GB | **Bevy is simpler on this Mac** |
| **Tools** | No editor; text assets; Tracy, Xcode GPU capture | A full editor, Sequencer for trailers, landscape and PCG tools, Unreal Insights, a large asset marketplace | **Unreal is far ahead** |
| **Maturity** | Pre-1.0, breaking releases every few months (we pin `=0.20.1`), key features experimental | Mature, shipped in many top titles | **Unreal is ahead** |
| **How Kinetic is built** | Rust and WGSL, all text, diffable; `just ci` in seconds; the agent player drives the real game | Levels, materials, Blueprints and Niagara systems are binary `.uasset` files; C++ and Python editor scripting are text, but most content is not; engine builds and shader compiles are long | **Bevy is far better for an agent-built, text-only codebase**: the deciding factor in `PLAN.md` §4 |
| **Simulation coupling and determinism** | Same language, direct reads of snapshots | Rust library behind a C interface (cbindgen or `cxx`), snapshots copied across it each frame. The simulation stays deterministic (it is still our Rust); the rest of the game, the builder and the agent harness are rewritten in C++ | **Bevy**; switching costs the game layer, not the physics |
| **Licence** | MIT/Apache-2.0, no royalty, fits the public MIT/Apache repository (`PLAN.md` §11.9) | Free; 5% royalty on gross revenue above US$1M per product, 3.5% under "Launch Everywhere with Epic" (Epic Games Store launch on day one, from 2025); source-available, so engine changes cannot be published in a public repository | **Bevy** |

### 5.2 The gap by tier, in words

- **Low and Medium:** little gap. Unreal also drops Lumen and virtual shadows at low settings.
- **High on the M4:** a visible gap in bounce light inside cabs and engine bays, glossy reflections, shadow crispness at
  distance and rock micro-detail. No inherent gap in sky, clouds, ocean, wet roads, smoke, materials or the flow view:
  there, quality depends on our work and art direction.
- **Ultra and photo mode:** a large gap until a production ray-traced path exists on Metal in Bevy; Unreal's path
  tracer and hardware Lumen (where supported on the Mac) set a bar we cannot reach soon.

### 5.3 Recommendation

**Stay on Bevy, as decided, and test the decision at fixed checkpoints instead of by opinion.**

1. The look of the best games comes as much from light calibration, materials, density of detail and art direction as
   from engine features (`PLAN.md` §21.1, §21.5); those are ours in either engine.
2. Kinetic is built by agents from text. Unreal would put most of the game in binary assets that cannot be diffed,
   reviewed or merged, and would mean rewriting every layer above the simulation in C++.
3. The checkpoints: step 2.0 (budgets measured on the M4), the Phase 2 gate (four shots signed off), the step 3.0 GI
   spike (DDGI in BS-07 without leaks, inside its budget) and the Phase 3 gate (all twelve shots). If the owner rejects
   the Phase 3 look after one round of fixes, the honest next step is a time-boxed Unreal spike on the same scenes, with
   the simulation behind a C interface, before any switch. The engine stays the owner's call (`PLAN.md` §4, §11).

---

## 6. Crates and technical decisions

### 6.1 Crates (`crates/kn-guard/layers.txt`, `PLAN.md` §19.2, `docs/decisions.md` §9)

All render crates are in `group game` (the only group besides `app` allowed Bevy). They read the simulation crates'
snapshots, which their groups provide by the time Phase 2 starts (`weather.md` §8.1, `lod.md` §7.1 and the other
designs' layer additions); they never change simulation state.

```text
# Additions to crates/kn-guard/layers.txt
# crate               GROUP  RANK  Purpose
kn-render-core         game   30    Floating origin, tiers, pipeline manifest and pre-warm, GPU timers, snapshot plumbing,
                                    and the shared GPU resources every pass reads (depth pyramid, froxel volume, shadow
                                    atlas, DDGI volume, sky LUT handles) as typed handles
kn-render-lighting     game   31    Sky coupling, moon and stars, DDGI (ray queries / SDF), SSR, CSM setup and caching,
                                    local shadow atlas, the lamp photometric bridge
kn-render-material     game   31    KineticSurfaceExt, surface-state uniforms, decal pooling, §18.4a mesh and bevel helpers
kn-render-geometry     game   31    Rigid-group chunks, instanced cable/hose/fastener passes, DeformCage, terrain,
                                    roads, vegetation, people and crowd skinning
kn-render-atmosphere   game   31    Clouds, froxel fog, rain and snow, lightning, smoke, dust, fire, heat haze
kn-render-water        game   31    FFT ocean (GPU side of the shared cascades), rivers, wakes, spray, underwater
kn-flowview            game   31    (exists) the flow view, instanced
kn-render-post         game   31    Exposure calibration, grading, the optional upscaler
kn-render              game   32    Thin facade wiring the render crates, the F3 pass budgets, the beauty-shot harness
kn-lab-render          game   33    `--lab render`: material turntable, GI box, night road, ocean, smoke, flow view, MTF chart
kn-visual-check        tool   40    Offline PNG/sequence checks of §3.7 (no Bevy; image crates with permissive licences)
```

- The rank-31 crates cannot depend on each other (equal rank), so a cloud or water change never rebuilds GI or
  materials. Where one pass needs another's output (fog needs the shadow atlas, clouds need the sky LUTs, water needs
  the froxel volume), the resource's type and handle live in `kn-render-core` and the producer fills it: dependencies
  only point down.
- `kn-lab-render` is rank 33 because it uses the rank-32 facade.
- **Unsafe:** none of these crates needs `unsafe` (`CLAUDE.md` rule 4): ray queries and experimental features are
  enabled through Bevy's settings. A MetalFX bridge (`kn-render-metalfx`) would need `unsafe` HAL interop and Objective-C
  calls; like the Luau boundary (`PLAN.md` §6.4) it would be the single audited crate allowed `unsafe` for that purpose,
  added only with the owner's approval and an entry in `docs/decisions.md` (§9.2).

### 6.2 Technical decisions

1. **Forward+ opaque with a full prepass, not deferred.** Bevy's occlusion culling is incompatible with deferred; wgpu
   exposes no tile memory on Metal, so a deferred G-buffer costs about `1 ms` of bandwidth at 1080p on the M4; and with a
   depth prepass the expensive layered shader runs once per pixel either way. The price: Bevy's SSR is deferred-only,
   so we write our own half-res SSR from the prepass normals, a roughness value written by `KineticSurfaceExt`'s
   prepass, and the previous frame's colour. Step 2.0 measures forward+ against deferred on BS-02 and BS-04; deferred
   is chosen only if it is faster on the M4.
2. **High-tier GI is cascaded DDGI + GTAO + SSR + probes**, traced with Metal ray queries against a simplified proxy
   scene, with an SDF tracer as the fallback (M1/M2, or if ray queries prove unreliable). Predictable cost, no ReSTIR
   noise, fully dynamic for doors, lamps and weather.
3. **AgX tone mapping** if its LUT's licence passes; otherwise TonyMcMapface.
4. **One ubershader and a checked pipeline manifest**, pre-warmed at boot.
5. **Bevy TAA at 100% first;** an upscaler only when measurements require it.
6. **Use Bevy's built-ins before building our own:** GPU culling, occlusion culling, `VisibilityRange`, GTAO, contact
   shadows, clustered decals, light textures, parallax-corrected reflection probes, atmosphere, bloom, auto exposure.
   Custom passes are only for what Bevy lacks (DDGI, SSR on forward, clouds, froxel fog, ocean, smoke, flow view,
   chunk merging, `DeformCage`).
7. **`kn-visual-check` implements FLIP, ISO 12233 MTF50 and motion-compensated flicker from the publications**, with no
   runtime dependencies beyond permissive image crates.

---

## 7. Phased plan (`PLAN.md` §21.6)

Starts only after the core's stress gate (`PLAN.md` §17.1).

| Step | Deliverables | Exit |
| --- | --- | --- |
| **2.0 Budget spike** (about one week) | A lab scene on the owner's Mac with Bevy's built-ins switched on one by one (TAA, GTAO, contact shadows, CSM + PCSS, atmosphere, volumetric fog, clustered lights with light textures, occlusion culling, meshlets); one compute ray query against a BLAS; forward+ vs deferred on two scenes; cold and warm pipeline compile times | Every §3.4 row re-estimated from measurements; ray queries and meshlets confirmed working on the M4, or the fallback chosen; an entry in `docs/decisions.md` |
| **Phase 2: renderer baseline and parts look** | `kn-render-core`; `KineticSurfaceExt` and the §18.4a cables, hoses, controls and lamps; chunk merging, dithered LOD, `DeformCage`; sky coupling, CSM + PCSS + contact shadows, lamps with light textures; TAA, AgX, exposure, bloom; the instanced flow view; `kn-visual-check` and `just beauty` | `--lab render` clean; checks green; **BS-02, BS-07, BS-10, BS-11** at budget and signed off |
| **3.0 GI spike** | DDGI with ray queries and the SDF fallback in the workshop (BS-07) and street (BS-02) | No leaks in the leak test, within 20% of the path-traced reference, inside `1.3 ms`; else fewer rays or the SDF path |
| **Phase 3: vertical slice** | DDGI, GTAO, SSR and probes, the local shadow atlas, clouds, froxel fog, rain and snow, smoke, dust and fire, the FFT ocean, rivers and underwater, the terrain atlas, roads, vegetation and people (`world*.md`, `person*.md`), meshlets for dense static world | **All twelve shots** pass the checks at `≤ 14.0 ms` and `< 6 GB`; **owner sign-off**, and with it the engine checkpoint of §5.3 |
| **Phase 4: the whole region** | Streaming and mip budgets across 128 km, far terrain and forest impostors, the 100,000-part vehicle and 1,000-vehicle flow-view stress, Ultra photo mode, the upscaler or MetalFX if needed | The agent player's long routes in every biome and weather pass the checks with no frame over `16.7 ms` |

---

## 8. Risks

1. **The M4's bandwidth.** At `120 GB/s` shared with the CPU, full-screen passes cost more than on consoles of similar
   compute. *Mitigation:* half-res effects, `Rg11b10Float` targets, fused post, memoryless transients, forward+; step 2.0
   measures before anything is built.
2. **Experimental ray queries on Metal.** wgpu documents experimental features as possibly containing undefined-behaviour
   bugs; driver behaviour on macOS 15/26 is untested by us. *Mitigation:* trace a proxy scene (static BLAS cached;
   nearby vehicles as box/hull BLAS, so deformation never forces a refit), a GPU validation test per Bevy upgrade, and the
   SDF tracer as a complete fallback.
3. **DDGI leaks and resolution.** Probes `1.5 m` apart cannot resolve an engine bay; thin `1–2 mm` panels leak.
   *Mitigation:* probe relocation and visibility weighting (Majercik et al. 2021), GTAO and contact shadows for small
   scale, local probes in workshops, a leak test in CI-light labs.
4. **SSR without Bevy's deferred path.** Our forward SSR is new code. *Mitigation:* it reads only the prepass and
   last frame's colour; probes and the sky probe catch misses.
5. **Meshlets are M3/M4 only and experimental.** *Mitigation:* used only for dense static world; everything else on
   standard meshes, so a Mac without Apple9 loses detail, not function.
6. **Cold-start shader compilation.** No binary archives on Metal through wgpu. *Mitigation:* boot pre-warm, few
   permutations, the manifest check, and loading waits instead of hitching.
7. **Bevy upgrades.** Breaking changes every few months. *Mitigation:* pin `=0.20.1`, upgrade on our schedule
   (`PLAN.md` §11.1), keep custom passes behind our own crate interfaces.
8. **Unified memory under the 100× stress scenes.** *Mitigation:* the `1.6 GB` texture cap with mip eviction; memory
   checked in `just beauty` and the stress runs.
9. **The look falls short.** Possible, given §5. *Mitigation:* the checkpoints of §5.3, reference boards from the start,
   and the owner's review at every gate.

---

## 9. Open questions

### 9.1 Technical choices, decided here (the owner may override)

1. Forward+ opaque with a full prepass and our own SSR (§6.2.1), confirmed or reversed by step 2.0's measurement.
2. Cascaded DDGI with Metal ray queries and an SDF fallback for High; Solari evaluated for Ultra only once it runs on
   Metal with a non-NVIDIA denoiser.
3. AgX if the AgXc-derived LUT's licence passes `deny.toml`'s rules (checked in Phase 2 against the source repository);
   otherwise TonyMcMapface.
4. High at 100% render scale with Bevy's TAA; our temporal upscaler only if step 2.0 shows the budget needs it.
5. One ubershader and a checked pipeline manifest.
6. `kn-visual-check` from the publications, with captured motion vectors instead of optical flow.

### 9.2 Owner decisions (options and recommendation)

**Answered by the owner on 2026-12-11: see `docs/PLAN.md` §25.** Where §25 is silent, the recommendation below stands.

1. **The engine.** (a) Bevy with the checkpoints of §5.3; (b) a time-boxed Unreal spike now, before Phase 2;
   (c) switch to Unreal. *Recommendation: (a).* The core work is not lost under any option.
2. **Art direction and comparison games.** (a) Grounded photographic realism: natural palettes, overcast, wet and winter
   grit, a restrained grade; (b) a more cinematic look: richer golden hours, stronger shafts and bloom. And which of
   today's best-looking games the beauty shots are compared against. *Recommendation: (a)*, which suits a machine and
   systems game and is easier to judge against reference photographs; the owner names three to five comparison games.
3. **MetalFX.** Allow one audited `unsafe` boundary crate for Apple's MetalFX upscaler (better and cheaper than our own
   upscaler), or keep the workspace free of `unsafe` and write our own. *Recommendation:* decide only if step 2.0 shows
   High needs upscaling; if it does, allow the boundary crate.
4. **The flow view's default look** (`PLAN.md` §14.4a). (a) Clear frosted glass with crisp outlines (best in daylight
   and with real scene light); (b) dark smoked-glass X-ray (strongest contrast for currents and flows).
   *Recommendation: (a)*, with (b) as a setting.

---

## 10. Review record (2026-12-11)

Corrections made to the first draft of this suite, after checking the Bevy 0.20.1, bevy_solari 0.20.1, wgpu 30.0.2 and
naga 30.0.2 sources and public Apple and Epic material:

- **Volumetric fog:** Bevy's is not directional-only: it lights fog volumes with point and spot lights too, with shadows,
  and samples the atmosphere's transmittance; it is a per-volume raymarch, not a froxel grid.
- **Bevy already provides** TAA with Catmull-Rom and YCoCg clipping, GPU two-phase occlusion culling, dithered LOD
  (`VisibilityRange`) and parallax-corrected reflection probes; the design now uses them instead of rebuilding them.
- **Occlusion culling is incompatible with deferred** and **SSR requires deferred** in Bevy; with no tile memory on
  Metal through wgpu, the pipeline is now forward+ with our own SSR.
- **Meshlets** need Apple9 (M3/M4; not M1/M2), use up to 128 triangles a meshlet, not 64.
- **Solari** is ReSTIR DI/GI with a world-space radiance cache (not surfels), its only denoiser is DLSS (NVIDIA), and it
  is unverified on Metal; it is no longer promised for Ultra.
- **Metal ray tracing in wgpu** is inline ray queries only (macOS 15+); ray-tracing pipelines are unimplemented.
- **wgpu's pipeline cache is a no-op on Metal**; the stutter plan no longer relies on it.
- **Bloom** follows Jimenez 2014's mip chain, not dual-Kawase; auto exposure's speeds are Bevy's, not time constants.
- **The M4** is close to an Xbox Series S in compute with about half its bandwidth, not "a current console"; budgets were
  rebuilt with a bandwidth check, a confidence column and a 14.0 ms frame cap, and the domain tables now add up to the
  master's.
- **Unreal:** the comparison drops invented percentages, compares shipped-game memory rather than the editor, adds the
  3.5% royalty programme, MetaHuman's 2025 licence change, Nanite's M2+/macOS 15 requirement, the source-available
  licence's effect on a public repository, and Unreal's real advantages in tools and maturity.
- **Seams:** three snapshot names not defined by their owning designs are marked as proposed; the moon, airglow and ocean
  accuracy claims were corrected in the domain documents; the crate ranks were fixed (`kn-lab-render` at 33, shared
  resources in `kn-render-core`).

---

## 11. References

- Andersson, P., Nilsson, J., Akenine-Möller, T., Oskarsson, M., Åström, K., & Fairchild, M. D. (2020). FLIP: A
  difference evaluator for alternating images. *Proc. ACM on Computer Graphics and Interactive Techniques (HPG)*, 3(2),
  article 15.
- Apple Inc. *Metal feature set tables* and *MetalFX* documentation (developer.apple.com).
- Epic Games (2025). *Bringing Unreal Engine on macOS up to feature parity with Windows: progress report* (tech blog);
  *Unreal Engine EULA* and *Royalty Addendum*; *MetaHuman licence* (metahuman.com/license). Checked 2026-12-11.
- ISO 12233:2017. *Photography — Electronic still picture imaging — Resolution and spatial frequency responses*.
- Jimenez, J. (2014). Next generation post processing in Call of Duty: Advanced Warfare. *SIGGRAPH Advances in
  Real-Time Rendering course*.
- Kaplanyan, A. S., Hill, S., Patney, A., & Lefohn, A. (2016). Filtering distributions of normals for shading
  antialiasing. *Proc. High Performance Graphics*, 151–162.
- Karis, B. (2014). High-quality temporal supersampling. *SIGGRAPH Advances in Real-Time Rendering course*.
- Lagarde, S., & de Rousiers, C. (2014). Moving Frostbite to physically based rendering 3.0. *SIGGRAPH course notes*.
- Mulholland, G. W., & Croarkin, C. (2000). Specific extinction coefficient of flame generated smoke. *Fire and
  Materials*, 24(5), 227–230.
- Sobotka, T. *AgX* (public description of the image formation); AgXc LUTs as cited in Bevy's `luts/info.txt`.
- Tokuyoshi, Y., & Kaplanyan, A. S. (2019). Improved geometric specular antialiasing. *Proc. ACM SIGGRAPH Symposium on
  Interactive 3D Graphics and Games (I3D)*.
