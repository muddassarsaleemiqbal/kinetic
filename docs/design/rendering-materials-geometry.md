# Rendering: simulation-driven materials, parts design language and dense geometry

Domain specification for Kinetic's layered PBR materials, decals, close-up parts design language (`PLAN.md` §18.4a),
procedural geometry, meshlet/cluster culling, damage deformation, terrain/roads, vegetation, and people
(`kn-render-material`, `kn-render-geometry`; master hub in [`rendering.md`](rendering.md); coupled to
[`terrain.md`](terrain.md), [`damage-wear-impacts.md`](damage-wear-impacts.md), [`weather.md`](weather.md),
[`person.md`](person.md), [`lod-systems.md`](lod-systems.md), and `docs/design/world*.md`).

**How it should look, what is added and when it is good enough:** [`look-machines-people.md`](look-machines-people.md) and [`look-land.md`](look-land.md).

**Clean-room rule:** Every BRDF, layering operator, mesh simplification metric, cluster-culling algorithm, and
deformation kernel comes from public SIGGRAPH, HPG, GDC, and academic sources. Nothing is copied from any other game.

---

## 1. Physically based layered materials driven by the simulation

Photorealistic vehicles and industrial machinery never look like uniform plastic boxes. Real surfaces are **stacks of
physical layers** whose roughness, reflectance, and albedo evolve continuously from weather, mud, wear, corrosion, soot,
and heat (`PLAN.md` §21.1–21.2, `damage-wear.md` §3.4, `weather.md` §3.1).

### 1.1 Base PBR foundation (`StandardMaterial` + `KineticSurfaceExt`)

- **Core shading model:** Burley's Principled BRDF / Karis UE4 split-sum GGX microfacet specular + Schlick Fresnel +
  energy-conserving multi-scattering GGX compensation (Burley 2012, 2015; Karis 2013; Turquin 2019), plus geometric
  specular anti-aliasing (Kaplanyan et al. 2016; Tokuyoshi & Kaplanyan 2019:
  `roughness² ← roughness² + clamp(σ²_N, 0, 0.18)`, the clamp our starting value) from screen-space normal
  derivatives so sharp bevels, chrome shafts, and braided hoses never sparkle at distance.
- **What Bevy 0.20 provides:** `StandardMaterial` already ships GGX PBR, `clearcoat` + `clearcoat_perceptual_roughness`
  + `clearcoat_normal_texture`, `anisotropy_strength` + `anisotropy_rotation` (brushed aluminium, machined steel shafts,
  turned brake rotors!), `specular_transmission` + `ior` + `thickness` + `attenuation_color` (headlamp lenses, sight
  glasses, cab glazing), `diffuse_transmission` (foliage leaves & thin canvas), `ParallaxMappingMethod::Relief`
  (steep parallax for cobbles, gravel, brick), and `ExtendedMaterial<StandardMaterial, E>` to inject custom WGSL layering
  into Bevy's forward and prepass shaders without forking `bevy_pbr` (Kinetic renders opaque forward+ with a full
  prepass, `rendering.md` §6.2).
- **What we build (`kn-render-material::surface`):** One compact ubershader extension **`KineticSurfaceExt`** consuming a
  per-part 32-byte GPU instance uniform (`PartSurfaceState`, updated only when solver values change by `> 1%`):
  ```rust
  #[repr(C)]
  pub struct PartSurfaceState {
      pub paint_chip: f32,    // 0..1 from DeformCage plastic strain & stone impact (damage-wear-impacts.md)
      pub rust_frac: f32,     // 0..1 from kn-corrosion ISO 9223/9224 (damage-wear-wear-faults.md)
      pub dust: f32,          // 0..1 dry site/road dust settling on horizontal & wake surfaces
      pub mud: f32,           // 0..1 wet mud splash height-masked from wheel arches & tracks
      pub soot: f32,          // 0..1 exhaust carbon darkening near tailpipe & downstream panels (PLAN §21.2a)
      pub wetness: f32,       // 0..1 from WeatherRenderSnapshot + shelter mask + water submergence
      pub snow: f32,          // 0..1 upward-normal accumulation from WeatherRenderSnapshot
      pub temp_k: f32,        // exact solver temperature (K) from kn-net-heat / kn-engine
  }
  ```

### 1.2 Physical layer-stacking order (bottom-up in `KineticSurfaceExt`)

Layers composite deterministically in physical material order using height-based mask blending (so grit and mud sit in
crevices and bolt recesses first, never fading like soft airbrush):

1. **Substrate material:**
   - *Bare & machined metals:* steel (`F0 ≈ 0.56`), brushed aluminium (anisotropic tangents along extrusion/lathe axis),
     cast iron (high-frequency micro-normal casting grain), machined chrome hydraulic rods (`roughness = 0.04`), copper
     busbars, brass fittings.
   - *Automotive & industrial paint:* base pigment + optional **metallic micro-flakes** (procedural Voronoi normal/glint
     perturbation at close range, fading cleanly with distance mip to avoid shimmer) + dielectric **clearcoat**
     (`IOR = 1.5`, `clearcoat_roughness = 0.04–0.12` glossy car paint vs `0.25–0.40` heavy-equipment enamel).
   - *Elastomers & textiles:* vulcanised tyre/hose rubber (`F0 = 0.035`, micro-roughness `0.65–0.85`), braided steel/nylon
     hose sleeves, PVC cable jackets, cab upholstery.
   - *Glazing & optics (`damage-wear-impacts.md` §5):* forward-rendered refractive glass (`IOR = 1.52`, Fresnel reflections
     from SSR/sky IBL, green soda-lime edge tint via `attenuation_color`) + animated windscreen raindrop normal/refraction
     layer cleared inside the exact angular arc swept by `wiper_system` (`weather.md` §3.1) + un-defrosted frost bands
     where cracked rear-glass heater traces open!
2. **Wear, chipping & corrosion (`paint_chip`, `rust_frac`):**
   - `paint_chip` uses curvature/edge-cavity masks (baked into vertex AO/curvature at mesh generation) plus `DeformCage`
     plastic strain $\bar{\varepsilon}_p > 0.02$ to peel paint down to grey epoxy primer and bright bare steel along sharp
     creases and bucket lips.
   - `rust_frac` grows matte reddish-orange iron oxide (`metallic → 0`, `roughness → 0.88`, micro-pitted normal) strictly
     outward from chipped edges, weld seams, and moisture traps (`kn-corrosion` ISO 9223).
3. **Dust, mud & exhaust soot (`dust`, `mud`, `soot`):**
   - `dust` deposits preferentially on upward normals (`dot(N, up)`) and flat sills, lifting roughness and shifting albedo
     toward the local biome's `kn-terrain` soil colour (red clay, pale limestone quarry dust, brown loam).
   - `mud` blends height-masked wet clumps (`roughness = 0.18–0.35` wet → `0.85` baked dry) near wheel wells, underbodies,
     tracks, and excavator buckets.
   - `soot` deposits velvety carbon black (`albedo ≈ 0.02`, `roughness = 0.92`) around exhaust stacks, silencers, and
     cab corners proportional to integrated `ṁ_soot` from `machines-engines.md` §4 (`PLAN.md` §21.2a).
4. **Weather surface films (`wetness`, `snow`, `SurfaceWeatherTex`):**
   - *Wetness & puddles (Lagarde & de Rousiers 2014):* Darkens porous dielectrics (`albedo ← albedo^(1 + 0.85·porosity·wet)`),
     drops effective roughness toward mirror water film (`0.04–0.12`), flattens micro-normals inside height-masked puddles,
     and adds animated concentric raindrop ripple normals scaled by local rainfall rate `R_eff`. Metals do not darken
     (zero porosity) — they only gain a specular water film!
   - *Snow accumulation:* Layers crisp white crystalline snow (`albedo ≈ 0.88`, subsurface blue-tint fill) on upward
     normals (`smoothstep(0.45, 0.85, dot(N, up)) * shelter_open`), with view-dependent micro-glint sparkles (Jakob et al.
     2014) at close range and physical tyre/boot dark troughs from `terrain.md`.
5. **Physical blackbody thermal incandescence (`temp_k > 798 K / 525 °C`):**
   - Any exhaust manifold, turbocharger turbine housing, red-hot brake rotor, slipping clutch plate, or severely
     overloaded cable adds exact **Planckian blackbody emission** (Draper point `798 K` dull cherry red → `1,100 K` bright
     orange → `1,500 K` yellow-white, mapped in linear scene-referred `cd/m²` so `Bloom` and `AgX` respond identically to
     real glowing steel!).
6. **Retro-reflective road signs & safety striping:**
   - Dedicated shader flag boosting backscatter strictly along `dot(L, V)^n` so vehicle headlamps light up highway signs,
     bollards, cat's-eyes, and crane hazard chevrons from `200 m+` away at night (`BS-04`).

### 1.3 Clustered decals (`pbr_clustered_decals`)

- **What Bevy 0.20 provides:** clustered decals (`pbr_clustered_decals` feature; need bindless textures, available on
  every Apple-silicon Mac; work in forward and deferred; up to 4 textures and a custom `tag` per decal).
- **Kinetic uses:**
  - Fatigue cracks (`D ∈ [0.75, 1.0]` at exact `kn-structure` hotspot coordinates) and laminated windscreen spiderweb
    cracks anchored at exact impact UV (`damage-wear-impacts.md` §5);
  - Tyre skid/rubber marks, oil/fuel drip stains beneath leaking `Orifice` seals, scorch marks from `kn-fire`;
  - Manhole covers, asphalt crack patches, and vehicle livery/warning stencils. (Road lane markings and crosswalks are a
    channel of the road shader, `world-roads.md` and `world.md` T6, not decals.)
- **Pooling & budget:** Ring-buffered decal pool (`2,048` active world/vehicle decals max, `≤ 0.20 ms` estimated
  marginal cost inside the opaque pass).

---

## 2. The parts design language (`PLAN.md` §18.4a) at close range

Top-tier visuals require close-up mechanical credibility: opening an engine bay or sitting in a cab (`BS-10`) must look
like a real precision-engineered machine, never floating primitive tubes (`PLAN.md` §18.4a).

### 2.1 Shared parametric look-by-code (`kn-render-material::design_language`)

1. **Size-scaled chamfers & weighted vertex normals:** Every parametric beam, plate, bracket, housing, and body panel
   generates real geometric bevels scaled to part thickness (`r_bevel = clamp(0.08 * t_min, 0.8 mm, 6.0 mm)`) using
   **face-area-weighted vertex normals** (so flat faces stay optically flat while chamfered edges catch crisp continuous
   specular highlights without needing unique baked normal maps per part!).
2. **One fastener & micro-detail kit:** Hex bolts, socket-head cap screws, washers, rivets, weld-bead fillets, and rubber
   dust boots are shared instanced sub-meshes (`LOD0` real 3D hex heads within `6 m` → `LOD1` simplified hex → `LOD2`
   culled past `20 m` with normal-decal/occlusion cue).
3. **One typeface & icon atlas (MSDF):** Every switch legend, gauge dial face, warning plate, chassis VIN stamp, and
   in-cab digital screen (`PLAN.md` §6.4, §18.4a, §22.2) renders from a single Multi-Channel Signed Distance Field font
   and icon atlas (Chlumský 2015) — razor-sharp at 2 cm macro zoom and zero texture bloat.

### 2.2 Close-range heroes: cables, looms, hoses, controls and lamps

| Family (`PLAN.md` §18.4a) | Procedural geometry & routing | Close-range shading & animation | LOD & 100k-part scaling |
| --- | --- | --- | --- |
| **Cables & harnesses** | Minimum-bend-radius $C^1$ cubic/clothoid spline routed around bounding geometry with gravity catenary sag between placed **P-clamps / cable clips**; bundled multi-wire sections wrap into **looms** (spiral tape, braided sleeve, or ribbed corrugated conduit); pass panels through **rubber grommets**; terminate in real ring/spade lugs and booted multi-pin **connectors** | True conductor OD (`0.5–95 mm²` IEC/DIN sizing); standard insulation colours (red/black/brown/blue/green-yellow); micro-ribbed conduit normal map | Instanced cylindrical/ribbed spline segments via GPU SSBO: `LOD0` 12-sided + clamps/boots (`< 4 m`) → `LOD1` 6-sided (`4–15 m`) → `LOD2` 4-sided loom ribbon (`15–40 m`) → culled inside closed bodywork |
| **Hoses & rigid pipes** | Hydraulic hoses at exact pressure-class OD with **crimped hex steel ferrules**, swivel nuts, abrasion spiral wrap, and zero axial twist (parallel-transport frames, Bishop 1975; Bergou et al. 2008); rigid brake/fuel/air pipes bent with straight tangents + constant-radius pipe-bender elbows + flare/compression/flange fittings; exhausts with bolted gaskets & perforated heat shields | Braided rubber/steel-mesh normal & roughness map; subtle shader radial tautness expansion under high hydraulic pressure (`p > 150 bar`); thermal colour-tempering tint (straw → purple → blue) on hot stainless exhausts! | Same GPU spline-instance pipeline as cables; `8,500` hoses (`PLAN.md` §17.1a) render in **1 instanced draw** (part of the prepass and opaque rows, §4) |
| **Controls & gauges** | Tactile rockers, push-buttons, rotary knobs, stalks, hand throttles, hydraulic levers, pedals, and recessed bevelled analogue/digital gauges | Exact physical travel, detent snap, and rotation driven 1:1 by solver state; backlit MSDF legends lit solely by actual `kn-net-dc` dash illumination current | Hero interior meshes kept at `LOD0` while camera is inside or within `5 m` of cab; aggressively culled/occluded outside |
| **Lamps (`lighting.md`)** | Recessed parabolic reflector facets / projector optics, visible tungsten filament coil or discrete SMD LED board, gasket seal, outer refractive polycarbonate/glass lens | Driven live by `kn-net-dc`/`ac` filament temperature $T_f$ or LED current ([`rendering-lighting.md`](rendering-lighting.md) §4); cracked lenses show internal fogging/condensation | Multi-layer interior geometry active within `25 m`; transitions smoothly to emissive lens impostor past `25 m` |

---

## 3. Dense geometry, cluster culling (answer to no Nanite) and world surfaces

Bevy on Metal does not have Unreal's full Nanite pipeline (`PLAN.md` §21.5). Kinetic achieves dense, pop-free detail
across both a **100,000-part vehicle** and a **128 km world** through a **two-track GPU-driven geometry architecture**.

### 3.1 Parametric meshes, automatic LODs & dithered cross-fade

- **Mesh generation & automatic LODs:** Every parametric family generates `LOD0` (bevels, fillets, fasteners) once per
  unique `(family, quantised_params)` key and caches it in a shared asset pool. Background worker tasks automatically
  generate `LOD1` (50% tris), `LOD2` (20% tris), and `LOD3` (5–8% silhouette proxy) via **Garland–Heckbert quadric error
  metrics** (1997) with material-boundary and hard-edge preservation (the `meshopt` crate, MIT/Apache bindings to the MIT meshoptimizer
  library that Bevy's own meshlet processor uses).
- **Pop-free transitions (`PLAN.md` §21.1–21.2):** Bevy 0.20's `VisibilityRange` (hierarchical LOD) already
  cross-fades levels with a dither inside a margin; each band overlaps by about 15% of its distance, and TAA resolves the
  dither. Our generated meshes only supply the levels and margins. The `kn-visual-check` LOD-pop test holds it to no
  single-frame `ΔSSIM > 0.04`.

### 3.2 Track A: merged chunks on Bevy's GPU culling, plus our instanced passes (vehicles, dynamic & foliage)

For everything that moves, articulates, deforms, or repeats densely (the 100,000-part road train, 1,000 vehicles, cables,
hoses, fasteners, trees, grass):

1. **Rigid-group batching:** Within a welded rigid group (`lod-mechanical.md`, `decisions.md` §18), static non-deforming
   parts sharing a material merge off-thread into indexed chunk buffers (`≤ 4,096` tris/chunk, preserving per-part
   `PartSurfaceState` index via a compact `u32` vertex attribute). A **100,000-part vehicle** becomes
   **`~120–350` chunks + 1 instanced cable/hose draw + 1 fastener draw** instead of 100,000 entities, which is what keeps
   Bevy's per-entity extraction and preparation inside the CPU budget (`rendering.md` §3.5).
2. **GPU culling — Bevy's first:** Bevy 0.20's GPU preprocessing culls instances on the GPU and draws indirectly (the
   features it needs, indirect first-instance and immediates, are present on Metal), and its **two-phase
   `OcclusionCulling`** (after Wihlidal 2016; Karis et al. 2021) draws last frame's visible set, builds a depth pyramid,
   re-tests the rest and draws the newly visible. It needs the depth prepass and is incompatible with deferred, which
   Kinetic does not use (`rendering.md` §6.2). It is experimental: step 2.0 confirms it on the M4.
3. **Our own instanced passes** (cables, hoses, fasteners, grass, crowds) cull in one compute pass against the same
   depth pyramid if Bevy's view resources expose it to a custom node, else against our own built from the prepass depth
   (`0.10 ms`). Interior engine parts behind a closed bonnet, cab interiors of distant trucks and buildings behind hills
   then cost no vertex or fragment work. Total cull and pyramid: **`≤ 0.30 ms`** estimated.

### 3.3 Track B: Meshlets & cluster culling (our answer to no Nanite for static world)

- **What Bevy 0.20 provides:** `bevy_pbr::meshlet::MeshletPlugin` (experimental, cargo feature `meshlet`). Its source
  requires `TEXTURE_INT64_ATOMIC | TEXTURE_ATOMIC | SHADER_INT64 | SUBGROUP | DEPTH_CLIP_CONTROL | IMMEDIATES`, and
  wgpu 30 reports 64-bit texture atomics only on `MTLGPUFamily::Apple9`: **it runs on M3/M4 Macs, not on M1/M2.** It
  builds a cluster hierarchy of up to 128-triangle meshlets with a culling BVH, culls clusters on the GPU, rasterises small
  triangles in software (64-bit atomic visibility buffer) and large ones in hardware, then shades by material (after
  Karis, Stubbe & Wihlidal, *SIGGRAPH 2021*).
- **Its limits (from its docs):** meshes are preprocessed offline (slow, "not suitable for dynamically generated
  geometry"); materials must be opaque, cannot touch the vertex shader, and must not use derivative built-ins (so
  `KineticSurfaceExt` needs a meshlet variant without `fwidth`-based specular AA, using precomputed curvature instead);
  no MSAA; opaque forward+ and deferred cannot be mixed.
- **Scope:** Kinetic uses it only where it shines:
  - **Meshlets ON (High/Ultra, M3/M4):** dense static world geometry from `world*.md`, preprocessed when the world is
    built: cliffs, quarry faces, coastal rock, concrete bridges, masonry and industrial landmarks. Estimated `0.20 ms` of
    raster in the prepass row; its shading counts in the opaque pass.
  - **Standard meshes (Bevy GPU culling + `VisibilityRange` LODs):** vehicles, deformable panels, terrain, roads,
    foliage, cables, hoses and people; on an M1/M2 the static world falls back to standard LODs.

### 3.4 Damage deformation on GPU (`DeformCage`, `damage-wear-impacts.md` §4)

- Intact vehicles pay **zero** deformation cost (`deform_offset == 0` fast path in vertex shader).
- When a LOD0 panel takes plastic damage (`damage-wear-impacts.md` §4.1), only dirty panels stream their compact
  `32–192`-vertex `DeformCage` delta buffer (`16 B/vertex` = `~1–3 KB`/panel) into a pre-allocated GPU storage buffer.
- The panel vertex shader reads each vertex's pre-baked 3 barycentric weights + cage triangle ID, displaces position,
  recomputes bent tangents/normals from the deformed cage Jacobian, adds procedural high-frequency sheet-metal crease
  normal wrinkles scaled by plastic strain $\bar{\varepsilon}_p$, and discards triangles whose `tear_mask` bit is set
  (drawing a thin bevelled torn-metal rim along boundary edges so hull/body breaches look physically punched through!).
- **M4 GPU cost (estimate):** **`≤ 0.10 ms`** even in a 16-vehicle pile-up (`damage-wear.md`).

### 3.5 Terrain and roads (`terrain.md` §2.4 & §10.1; `docs/design/world*.md`)

1. **Terrain (`kn-render-geometry::terrain`):**
   - **Geometry:** Camera-centred **CDLOD / GPU Geometry Clipmap** (Strugar 2009; Losasso & Hoppe 2004) seamlessly
     morphing vertex heights across rings from **`0.125 m` spacing near active fine patches** out to `2 m / 8 m / 32 m /
     128 m` Macro LOD rings (`terrain.md` §2.4) — guaranteeing zero T-junction cracks and zero LOD pop!
   - **Real-time soil deformation atlas (`terrain.md` §10.1):** Dirty `32 × 32` (`4 m × 4 m`) fine patches upload via
     `queue.write_texture` into a `2048 × 2048` GPU indirection/displacement atlas (`R32Float` total height =
     `bank + loose + snow` + `RGBA8` `(soil_kind, compaction, moisture_frost, puddle_mm)`). Even 200 dirty patches in
     Scene T2 (`100` vehicles in mud) upload `1.6 MB/frame` in **`< 0.20 ms`** on M4 unified memory with zero CPU mesh
     rebuilding!
   - **Height-based material splatting & cliffs (`PLAN.md` §20.2):** Terrain shader blends up to 4 active soil/strata
     layers per pixel using **height-map contrast blending** (so gravel stones protrude cleanly out of wet mud rather
     than linear alpha-fading), applies triplanar projection on slopes `> 40°` (zero stretched textures!), and blends
     real Meshlet cliff/rock meshes smoothly into terrain normals & AO via world-height skirt blending.
   - **Macro LOD delta match:** Because `terrain.md` §2.5 bakes `≥ 5 cm` cuts/quarries into Macro LOD 0–2, distant dug
     hillsides match near terrain seamlessly in both geometry and soil colour.
2. **Roads and junctions (`PLAN.md` §20.3; `docs/design/world*.md`):**
   - Generated offline/streamed as **unified connected spline meshes** (roads + crossroads + roundabouts + slip roads
     tessellated as one continuous manifold per tile from the world road graph — zero overlapping strips, zero Z-fighting!).
   - Terrain vertices under roads conform cleanly via road-corridor height masks, with separate cutting/embankment ditch
     skirts, kerbs, barriers, and drainage culverts.
   - Road shader layers fresh asphalt micro-aggregate normal maps, wheel-path rut wear & polished tyre tracks, longitudinal
     oil-drip centre stripes, the road shader's marking channel (`world.md` T6), and `SurfaceWeatherTex` Gallaway water film + puddles + black ice!

### 3.6 Vegetation with wind (`PLAN.md` §20.5; `docs/design/world*.md`)

- **Trees (`LOD0–LOD3`):** Procedural botanical meshes (`world*.md`) render with GPU-instanced trunk/branch meshes +
  alpha-tested/alpha-to-coverage leaf cards with `diffuse_transmission` (backlit sunlit leaves!), transitioning smoothly
  via `VisibilityRange` dither cross-fade past `90–140 m` into **octahedral impostors** (Brucks 2018: 8×8 hemisphere normal/albedo/depth
  atlas, lit by sun, shadows and fog), so distant forest costs about **`0.15 ms`** of prepass (estimate) plus its share
  of shading.
- **Grass & undergrowth:** GPU compute scatters instanced grass blades/clumps within `60 m` driven by biome/soil density
  and road/trench cutout masks (zero grass growing through asphalt or dug trenches!). A `256 × 256` camera-following
  **wheel/boot/rotor-downwash bend render target** permanently flattens or temporarily bends grass directly under real
  tyres, crawler tracks, boots, and helicopter rotor downwash (`air-water.md` §3.1).
- **Physical wind animation:** Vertex wind displacement samples `kn-atmo`'s real 2D wind velocity & gust field
  (`air-water-atmosphere.md`) — hierarchical trunk sway + branch flutter + leaf rustle scaled by wind speed `|v_air|²`,
  dropping naturally in the lee of buildings and hillsides (`ShelterBox`).

### 3.7 People and crowds (`person*.md`)

- **LOD0 / LOD1 workers (up to 100 active, `person.md` §3):** Consumes `PersonRenderSnapshot` (`15` solved Featherstone
  link transforms + `10`-DOF `HandPose`s + gaze vector) directly via **dual-quaternion GPU skinning** (Kavan et al. 2008,
  in our own vertex shader, since Bevy skins with linear blending; it prevents shoulder/wrist candy-wrapper collapse when turning steering wheels or climbing ladders!).
- **First-person cab/walk body:** Hides only the player's head/neck sub-mesh from the primary camera while keeping full
  head geometry in shadow maps and vehicle rear-view mirrors (`person.md` §3).
- **LOD2 crowds (1,000+ townspeople):** Drawn in 2–4 GPU instanced draws using a compact **Vertex Animation / Quantised
  Bone-Palette Texture (VAT)** indexed by each agent's exact `gait_phase` and `speed` from `kn-person-crowd` (`≤ 0.15 ms`
  GPU for 1,000 people!), with per-instance clothing palette variation and cold-air breath-mist emitter tags.

### 3.8 Simulation LOD ↔ Visual LOD alignment (`lod-systems.md` §4.1)

Simulation LOD (`SimLod::Lod0..Lod4`) and renderer visual LOD are decoupled systems bound by one invariant: **the visual
mesh never reveals a physics step change.**
- Every `ReducedTree` (Sim LOD2, 30 Hz) supplies **cubic Hermite-interpolated** 60 Hz chassis poses and exact
  `ReducedWheelStrut` spin/steer/stroke values (`lod-systems.md` §4.1) before visual `LOD2` cross-fade begins (`> 120 m`).
- Activating Flow View or high-zoom optics automatically asserts the `FLOW_VIEW_TARGET` / `CAMERA_FOCUS_ZOOM` pin in
  `kn-lod-manager`, promoting the vehicle to `SimLod::Lod0` before visual `LOD0` parts appear.

---

## 4. Materials & geometry budgets and quality tiers (Apple M4, 1080p)

Estimates for the M4 at 1080p, unmeasured until step 2.0 (`rendering.md` §3.4 holds the frame budget):

**Pre-validation (2026-12-12).** These per-pass targets add up to `rendering.md`'s 13.1 ms, which the whole-frame
research takes as about 1.45× optimistic at native 1080p (≈ 20 ms hot; `docs/research/prevalidate-frame-budget.md`
§1.5). High on the base M4 therefore renders from **77–85 % with MetalFX temporal upscaling** (`rendering.md` §3.1);
about 61 % of the frame scales with resolution, shadows, the DDGI update and culling do not. The rows below stay the
per-pass caps at the internal resolution. The drop that reaches this domain, in `rendering.md` §3.4's order: vegetation density 70 %
beyond 60 m (7th). Materials and their layering are never dropped.

| Pass | Low | Medium | **High (Target, 1080p M4)** | Ultra (Photo mode) |
| --- | --- | --- | --- | --- |
| GPU culling + depth pyramid | `0.15 ms` (frustum only) | `0.25 ms` | **`0.30 ms`** | `0.40 ms` |
| Prepass: vehicles, `DeformCage`, cables/hoses, people | `0.35 ms` | `0.40 ms` | **`0.45 ms`** | `0.80 ms` |
| Prepass: meshlet static world | Off | Off (M1/M2 cannot) | **`0.20 ms`** | `0.40 ms` |
| Prepass: terrain clipmap (+ dirty-patch upload) | `0.15 ms` | `0.20 ms` | **`0.20 ms`** | `0.35 ms` |
| Prepass: vegetation + impostors | `0.10 ms` | `0.12 ms` | **`0.15 ms`** | `0.30 ms` |
| Layered surface shading (share of the opaque pass) | `0.70 ms` | `1.00 ms` | **`1.20 ms`** | `1.80 ms` |
| Clustered decals | `0.05 ms` | `0.15 ms` | **`0.20 ms`** | `0.30 ms` |
| Glass and other transparents | `0.05 ms` | `0.08 ms` | **`0.10 ms`** | `0.20 ms` |
| **Total materials & geometry** | **`1.55 ms`** | **`2.20 ms`** | **`2.80 ms`** | **`4.55 ms`** |

*(In [`rendering.md`](rendering.md) §3.4: culling is pass 1 (`0.30`), the four prepass rows are pass 3 (`1.00`), surface
shading and decals are `1.40` of the opaque pass 6, glass is `0.10` of transparents pass 11.)*

---

## 5. References

- Bergou, M., Wardetzky, M., Robinson, S., Audoly, B., & Grinspun, E. (2008). Discrete elastic rods (Bishop frames).
  *ACM Transactions on Graphics (SIGGRAPH)*, 27(3), 63.
- Brucks, R. (2018). Octahedral impostors. *shaderbits.com* (blog article describing the public technique).
- Burley, B. (2012). Physically-based shading at Disney. *ACM SIGGRAPH Course Notes: Practical Physically-Based Shading*.
- Burley, B. (2015). Extending the Disney BRDF to a BSDF with integrated subsurface scattering. *ACM SIGGRAPH Courses*.
- Chlumský, V. (2015). *Shape Decomposition for Multi-Channel Distance Fields* (MSDF). Master's thesis, Czech Technical University.
- Garland, M., & Heckbert, P. S. (1997). Surface simplification using quadric error metrics. *Proc. ACM SIGGRAPH*, 209–216.
- Jakob, W., Hašan, M., Yan, L.-Q., Lawrence, J., Ramamoorthi, R., & Marschner, S. (2014). Discrete stochastic microfacet
  models (glints). *ACM Transactions on Graphics (SIGGRAPH)*, 33(4), 115.
- Bishop, R. L. (1975). There is more than one way to frame a curve. *American Mathematical Monthly*, 82(3), 246–251.
- Kaplanyan, A. S., Hill, S., Patney, A., & Lefohn, A. (2016). Filtering distributions of normals for shading
  antialiasing. *Proc. High Performance Graphics*, 151–162.
- Karis, B. (2013). Real shading in Unreal Engine 4. *ACM SIGGRAPH Physically Based Shading Course*.
- Karis, B., Stubbe, R., & Wihlidal, G. (2021). A deep dive into Nanite virtualized geometry. *ACM SIGGRAPH Advances in
  Real-Time Rendering Course*.
- Kavan, L., Collins, S., Žára, J., & O'Sullivan, C. (2008). Geometric skinning with approximate dual quaternion
  blending. *ACM Transactions on Graphics*, 27(4), 105.
- Lagarde, S., & de Rousiers, C. (2014). Moving Frostbite to Physically Based Rendering 3.0. *ACM SIGGRAPH Courses*.
- Losasso, F., & Hoppe, H. (2004). Geometry clipmaps: terrain rendering using nested regular grids. *ACM TOG (SIGGRAPH)*,
  23(3), 769–776.
- Strugar, F. (2009). Continuous distance-dependent level of detail for rendering heightmaps (CDLOD). *Journal of
  Graphics, GPU, and Game Tools*, 14(4), 57–74.
- Tokuyoshi, Y., & Kaplanyan, A. S. (2019). Improved geometric specular antialiasing. *Proc. ACM SIGGRAPH Symposium on
  Interactive 3D Graphics and Games (I3D)*.
- Turquin, E. (2019). Practical multiple scattering compensation for microfacet models. *Industrial Light & Magic Tech Note*.
- Wihlidal, G. (2016). Optimizing the graphics pipeline with compute. *GDC Presentation*.

---

## Pre-validation (2026-12-12)

Correction from `docs/research/prevalidate-frame-budget.md` (§1.5, §5.2; master items in `rendering.md` §3.1 and
§3.4), applied here: the domain's High targets are read at the internal render resolution of MetalFX's 77–85 % on
the base M4, and the quality drops that reach this domain are named in order. The numbers in the table are
unchanged estimates; step 2.0 measures them on the owner's Mac.
