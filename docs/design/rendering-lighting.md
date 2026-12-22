# Rendering: lighting, global illumination, shadows and real lamps

Domain specification for Kinetic's physically based lighting pipeline (`kn-render-lighting`; master hub in
[`rendering.md`](rendering.md); [`docs/PLAN.md`](../PLAN.md) §§14, 18.4a, 20.3, 21.1–21.3; coupled to
[`weather-radiation.md`](weather-radiation.md), [`weather.md`](weather.md), `crates/kn-net-dc/src/lamp.rs`, and
`docs/catalogue/lighting.md`).

**How it should look, what is added and when it is good enough:** [`look-light-camera.md`](look-light-camera.md) and [`look-sky-water.md`](look-sky-water.md) §1.

**Clean-room rule:** Every sky scattering integral, GI probe update, shadow filter, area-light LUT, and photometric lamp
model below comes from published SIGGRAPH, EGSR, HPG, GDC, CIE, and UN ECE standards. Nothing is derived from any other
game.

---

## 1. Physically based sky, sun, moon and stars

Daylight, golden hour, twilight, and moonlit nights share one radiometrically consistent sky model driven directly by
`kn-weather-radiation` (`WeatherRenderSnapshot.solar`, [`weather-radiation.md`](weather-radiation.md)).

### 1.1 Atmosphere scattering (Hillaire 2020 EGSR)

- **Technique:** Four compact GPU look-up tables precomputed each frame (or whenever solar elevation / turbidity changes
  significantly) following Hillaire (*A Scalable and Production Ready Sky and Atmosphere Rendering Technique*, EGSR 2020):
  1. **Transmittance LUT** (`256 × 64`, `Rgba16Float`): optical depth for Rayleigh (air molecules), Mie (aerosols), and
     Ozone absorption along altitude and zenith angle.
  2. **Multiple-Scattering LUT** (`32 × 32`, `Rgba16Float`): isotropic infinite-order bounce approximation giving deep
     saturated twilights and accurate horizon brightness without expensive path tracing.
  3. **Sky-View LUT** (`192 × 108`, `Rgba16Float`, non-linear horizon mapping): view-dependent sky radiance with sharp
     horizon gradients at dawn/dusk.
  4. **Aerial-Perspective Volume LUT** (`32 × 32 × 32`, `Rgba16Float`): camera-frustum distant haze and in-scattering
     out to `64 km` (blended seamlessly with near-field froxel volumetric fog in
     [`rendering-atmosphere-effects-flow.md`](rendering-atmosphere-effects-flow.md) §1.2 so extinction is never
     double-counted!).
- **What Bevy 0.20 provides (source checked):** `bevy_pbr::atmosphere` (`Atmosphere`, `AtmosphereSettings`,
  `ScatteringMedium`, `AtmosphereEnvironmentMap`) implements Hillaire (2020) LUTs, several directional lights, aerial
  perspective and a generated sky light probe (filtered by `EnvironmentMapGenerationPlugin`). Its module docs call its
  combination with `volumetric_fog` untested; our froxel fog takes over the near-field hand-off ([`rendering-atmosphere-effects-flow.md`](rendering-atmosphere-effects-flow.md) §1.2).
- **What we must build (`kn-render-lighting::sky`):**
  1. **Simulation coupling:** Drive `Atmosphere` Rayleigh/Mie coefficients directly from `WeatherRenderSnapshot`'s Linke
     turbidity $T_L$ and haze extinction $\beta_{\text{haze}}$, and set the primary sun `DirectionalLight` direction and
     illuminance (`lux`) from `SolarState` + cloud transmittance (so a passing storm cloud naturally drops direct sun
     illuminance while lifting diffuse sky ratio).
  2. **Physical moon & night sky:** Spawn the moon as a second `DirectionalLight` (active whenever sun elevation
     $< -2^\circ$ and moon elevation $> 0^\circ$) with phase-accurate illuminance (essentially zero at new moon, about
     `0.1–0.3 lux` at full moon on a clear night, Krisciunas & Schaefer 1991) and a textured lunar disc rendered behind the atmosphere LUT so moonlight
     scatters physically through haze and clouds.
  3. **Stars & airglow:** Render a physically mapped procedural/catalogue starfield (J2000 bright stars + faint Milky Way
     band, rotated by world latitude and sidereal time) plus the natural night-sky background of airglow and unresolved
     starlight (about `2 × 10⁻⁴ cd/m²`, i.e. 22 mag/arcsec², using `L = 10.8 × 10⁴ · 10^(−0.4 m)` cd/m²) behind the
     transmittance LUT — automatically revealed by `AutoExposure` at night and suppressed by city light pollution and thin
     cloud cover.
  4. **Dynamic sky IBL:** Update a `128 × 128 × 6` sky environment cubemap (amortised 1 face per frame = 10 Hz full update,
     prefiltered via GGX mip chain) that composites the Hillaire sky **plus** the rendered volumetric cloud layer
     (`CloudFieldTex`) so overcast skies cast cool neutral reflections on wet roads and clearcoat paint instead of fake
     blue clear-sky reflections!
- **M4 1080p High cost (estimate):** **`≤ 0.30 ms`** (LUT updates `0.10 ms`, sky/moon/star pass `0.10 ms`, amortised
  1-face probe filtering `0.10 ms`).

---

## 2. Global illumination feasible on Metal (Apple M4)

Bounce light is the single largest visual divider between flat "last-gen" lighting and top-tier photorealism (`PLAN.md`
§21.1): sunlit asphalt bouncing warm light under a truck chassis, red workshop floors tinting white cab ceilings, and
amber streetlamps filling wet alleys.

### 2.1 Candidate GI architectures evaluated for Apple M4 + Metal + Bevy 0.20

| Option | Technique & public source | Metal / Bevy 0.20 feasibility | Dynamic vehicles, doors & night lamps | M4 1080p GPU cost | Visual artefacts / limits |
| --- | --- | --- | --- | --- | --- |
| **A. Pure SSGI** | Screen-space raymarched diffuse bounce (Mara et al. 2016; Jimenez et al. 2016) | High (pure compute on depth, prepass normals and previous HDR) | Partial (misses off-screen emitters & occluded ceilings) | `0.7–1.0 ms` (half-res) | Disoccluded black flashes when turning camera; no bounce from off-screen sun patches or lamps behind camera |
| **B. Voxel Cone Tracing (VXGI)** | 3D clipmap opacity/radiance voxels + 5–7 cone traces (Crassin et al. 2011) | Medium (3D texture atomics/revoxelisation on Metal) | Good for large structures; expensive to revoxelize 100k moving parts | `2.8–4.5 ms` | High unified memory (`250–400 MB`), voxel light leaking through thin `1 mm` vehicle body panels, chunky specular cones |
| **C. Cascaded DDGI (Irradiance Probes)** | Camera-anchored 3D probe clipmaps updated by ray tracing into scene/proxy + Chebyshev visibility depth (Majercik et al. 2019, *JCGT*; Majercik et al. 2021) | **High:** `wgpu 30.0.2` exposes `EXPERIMENTAL_RAY_QUERY` on Metal (macOS 15+, inline ray queries in compute; hardware-accelerated on M3/M4), with an **SDF / sparse-brick** tracing fallback | **Excellent:** captures sun, sky, emissives and night lamps; adapts in `0.2–0.4 s` when workshop doors open or vehicles move | **`≈ 1.0 ms`** at a 256 k rays/frame budget (estimate, unmeasured) | Diffuse-only (needs SSR + reflection probes for glossy specular); probe spacing (`1.5 m` inner cascade) cannot resolve `5 cm` crevices (GTAO + contact shadows cover them) |
| **D. Ray-traced ReSTIR (`bevy_solari`)** | ReSTIR DI and GI with a hashed world-space radiance cache (Bitterli et al. 2020; Ouyang et al. 2021) | Experimental `bevy_solari` cargo feature; needs ray queries and binding arrays; its only integrated denoiser is DLSS Ray Reconstruction (NVIDIA only). **Unverified on Metal** | **Best in principle** (per-pixel bounce and many-light shadows) | Unknown on the M4; expected far above the High budget | No denoiser on the Mac; BLAS updates for 100k deformable parts; temporal lag on fast machinery; experimental |

### 2.2 Recommendation: cascaded DDGI + GTAO + SSR and reflection probes

**Chosen for High (60 fps M4):** **3-Cascade Camera-Anchored DDGI** (`kn-render-lighting::ddgi`) + **GTAO** (Bevy
built-in) + **Half-Res Temporal SSR & Local Reflection Probes**.

Why this combination wins on Apple M4:
1. **Diffuse multi-bounce (DDGI, Majercik et al. 2019/2021):**
   - Three nested toroidal clipmap cascades centred on the camera (scrolled smoothly by integer probe cells as the player
     drives, zero full-grid clear!):
     - **Cascade 0 (Near / Cab / Workshop):** `24 × 10 × 24` probes (`5,760` probes), spacing `1.5 m` horizontally × `1.2 m`
       vertically (`36 × 12 × 36 m` volume) — resolves workshop interiors, under-chassis bounce, and vehicle bays.
     - **Cascade 1 (Mid / Street / Site):** `24 × 8 × 24` probes (`4,608` probes), spacing `5.0 m` × `3.5 m` (`120 × 28 × 120 m`).
     - **Cascade 2 (Far / Town / Valley):** `24 × 6 × 24` probes (`3,456` probes), spacing `20.0 m` × `12.0 m` (`480 × 72 × 480 m`).
   - **Atlas layout:** Each probe stores an `8 × 8` octahedral irradiance texel block (`R11G11B10Float`, +1-texel gutter)
     and a `16 × 16` octahedral Chebyshev `(mean_dist, mean_dist²)` visibility block (`Rg16Float`). Total GPU memory for
     all `13,824` probes is only **`~24 MB`**!
   - **Ray-tracing backend (dual-path):**
     - **Primary on the M4 (macOS 15+):** `wgpu` `EXPERIMENTAL_RAY_QUERY` (inline ray queries in a compute pass;
       wgpu implements no ray-tracing pipelines on Metal) tracing a lightweight **GI Proxy TLAS**:
       static world geometry (terrain macro/fine chunks, buildings, roads, trees) as cached BLAS instances + simplified
       bounding-hull / low-LOD BLAS for nearby vehicles (skipping tiny bolts/cables that don't affect diffuse bounce).
     - **Fallback (M1/M2, which run Metal ray tracing without dedicated hardware, or if ray queries prove
       unreliable):** Raymarching a camera-centred sparse
       Signed Distance Field / brickmap (`128 × 48 × 128` bricks) updated asynchronously on tile load.
   - **Temporal amortisation & infinite bounce:** A fixed budget of `256 k` rays a frame: cascade 0 refreshed every
     2nd frame (`2,880` probes), cascade 1 every 6th (`768`), cascade 2 every 12th (`288`), `64` spherical-Fibonacci
     rays each (`≈ 252 k` rays), probes near a changed light or door first. **Estimated `1.0 ms`** including hit
     shading; no public DDGI timing exists for Apple GPUs, so step 3.0 (`rendering.md` §7) measures it and, if over,
     drops to 32 rays a probe or a slower refresh. Each ray hit
     evaluates direct sun/moon + shadow map + top clustered lamps + **previous frame's DDGI irradiance** (giving true
     multi-bounce indirect lighting for free!), then blends into the probe atlas with hysteresis `α = 0.94` (dropping to
     `0.75` on sudden luminance jumps like flicking on workshop lights or lightning flashes!).
   - **Leak control:** Automatic **probe relocation** (Majercik et al. 2021) nudges probes out of walls/floors
     using backface-hit ratios, while Chebyshev variance weighting + normal/view bias reduces bleeding through thin
     workshop walls and cab roofs (checked by the leak test, `rendering.md` §2.2).
2. **Micro-scale occlusion & crevice bounce (GTAO, Jiménez et al. 2016):**
   - Uses Bevy 0.20's `ScreenSpaceAmbientOcclusion` (GTAO based on Intel's XeGTAO, MIT; its quality preset chosen by
     measurement in step 2.0, `0.40 ms` estimated), with Jiménez's **multi-bounce coloured AO approximation** (`MultiBounceAO(ao, albedo)`)
     so tight crevices under tyres, engine manifolds, and bolted flanges stay richly grounded without looking grey or muddy.
3. **Specular reflections (Hybrid SSR + Local Reflection Probes + Dynamic Sky IBL):**
   - **Half-res temporal SSR, our own** (Bevy 0.20's `ScreenSpaceReflections` requires deferred rendering, and Kinetic
     renders opaque forward+, `rendering.md` §6.2): Hi-Z depth march over the prepass depth, prepass normals and a
     roughness value from `KineticSurfaceExt`'s prepass, roughness-cone importance sampling, temporal variance
     clamping, reading last frame's colour (`0.60 ms` estimated). It handles sharp and glossy
     reflections on wet roads, puddles, car clearcoat, polished chrome hydraulic rods, and windows.
   - **Local parallax-corrected reflection probes:** Bevy provides them (`LightProbe` + `EnvironmentMapLight`, with
     parallax correction after Lagarde & Zanuttini 2012); we schedule their captures: up to `16` active `128²` cubemaps
     for workshops, hangars, tunnels and squares, re-captured one face a frame on a time-of-day or lamp-state change.
     They catch off-screen
     specular reflections when SSR rays miss, falling back smoothly to the dynamic sky+cloud IBL cubemap outdoors.
4. **Ultra / photo mode:** dense DDGI (four times the ray budget) and full-res SSR. `bevy_solari` is evaluated only
   once it runs on Metal with a denoiser that is not NVIDIA-only; it is not promised.

---

## 3. Shadows: CSM, PCSS, tiled local atlas and contact shadows

Crisp, stable shadows across `100+ m` of open terrain AND `5 mm` bolts in an engine bay require four layered techniques
working together.

### 3.1 Sun and moon shadows: stabilised CSM + temporal PCSS

- **What Bevy 0.20 provides:** `CascadeShadowConfig`, `DirectionalLightShadowMap`, `experimental_pbr_pcss`
  (Percentage-Closer Soft Shadows, Fernando 2005) and `ShadowFilteringMethod` (`Hardware2x2`, `Gaussian`, `Temporal`, the
  last using noise resolved by TAA). Bevy re-renders every cascade each frame; caching the far cascades is ours.
- **Kinetic configuration (High, 1080p M4):**
  - **4 cascades at `2048 × 2048` (`Depth32Float`)** covering `[0.1 m, 10 m, 35 m, 120 m, 420 m]` (logarithmic/practical
    split `λ = 0.72`, Zhang et al. 2006) — giving texels of about `5–7 mm` in cascade 0, so engine bays, cab interiors and
    cables cast sharp shadows. **Cascades 2 and 3 are cached** and re-rendered every 2nd and 4th frame (and at once when
    the sun moves past a texel or a large caster moves), which keeps all four inside `1.40 ms`.
  - **Beyond 420 m (distant terrain & mountains):** Cheap heightmap horizon/self-shadowing evaluated directly from Macro
    LOD 0–2 elevation tiles (`terrain.md` §2.4) in `0.08 ms`, avoiding wasting a 5th raster cascade on 10 km mountains.
  - **Texel-grid projection snapping & cascade cross-fade:** Lock each cascade's orthographic light matrix to discrete
    shadow-map texel increments relative to the floating-origin anchor so shadow edges **never swim or shimmer** as the
    camera drives (`kn-visual-check` shimmer test). Overlap splits by `10%` with dithered cascade blending.
  - **Distance-widening soft penumbrae (PCSS):** Enable Bevy's `experimental_pbr_pcss` + temporal blue-noise Poisson
    blocker search (`8` blocker + `8` PCF taps on High, temporally accumulated by TAA) driven by the physical angular
    diameter of the sun (`0.53°`) and moon (`0.52°`) — yielding razor-sharp contact shadows near tyre/ground contact and
    naturally soft penumbrae at the top of a 45 m crane boom!
  - **Volumetric cloud shadows:** Project a `1024 × 1024` low-cost shadow transmittance map from `CloudFieldTex` onto
    terrain, vehicles, ocean, and froxel fog (`0.12 ms`), creating sweeping sunlit breaks across valleys and roads.

### 3.2 Local lamp shadows: sparse tiled shadow atlas (VSM-inspired)

Night scenes (`BS-04`, towns, construction sites, multi-vehicle convoys) can easily have **200–1,000+ active lamps**
(`PLAN.md` §21.2). Full Unreal-style 16k Virtual Shadow Maps (VSM) with per-pixel page requests add heavy complexity and
memory on Bevy/Metal, whereas naïve per-light shadow maps collapse frame rate past 8 lights.

- **Chosen compromise — Cached Sparse Tiled Shadow Atlas (`kn-render-lighting::shadow_atlas`):**
  - One **`4096 × 4096` `Depth16Unorm` atlas** (`32 MB` on High; `8192²` on Ultra) subdivided dynamically via a quadtree
    allocator into `1024²` (hero headlamps / work floods), `512²` (streetlamps / vehicle beams), and `256²` (distant /
    interior dome lights) tiles — holding up to **48–64 simultaneous shadow-casting local lights**!
  - **Static-page caching (VSM core insight):** A streetlamp or workshop fixture illuminating only static buildings/roads
    renders its static shadow tile **once** and caches it across frames (`0.00 ms` steady-state cost!). Only when a moving
    vehicle or person enters that light's frustum does the atlas re-composite dynamic casters over the cached static depth
    tile (`~10–12` dirty tiles updated per frame → **`≤ 0.40 ms`** estimated).
  - **What this replaces in Bevy:** Bevy 0.20 renders each shadow-casting point or spot light's own maps every frame.
    The cached atlas is our own shadow pass, sampled by `KineticSurfaceExt`'s lighting for the lamps it holds; Bevy's
    clustered lights still carry every lamp's unshadowed light. This is the deepest change to Bevy's lighting in the
    design, so step 2.0 first measures how many shadowed Bevy lights the M4 holds within budget.
  - **Deterministic priority & smooth fade:** Lights are ranked each frame by screen-projected solid angle × luminous flux
    × player proximity; lights dropping below the shadow-slot cap smoothly fade shadows over `0.4 s` while keeping full
    clustered direct lighting, eliminating abrupt shadow pops.

### 3.3 Screen-space contact shadows

- **What Bevy 0.20 provides:** `bevy_pbr::contact_shadows::ContactShadowsPlugin` (`ContactShadows` component, depth-buffer
  raymarch).
- **Kinetic configuration:** Enabled on High (`linear_steps: 12`, `length: 0.25 m`, `thickness: 0.06 m`) and Ultra
  (`20` steps) for the primary sun/moon and active hero local light — grounding tyre treads on tarmac, boot soles on mud,
  bolt heads on beams, cable clips on panels, and grass tufts where shadow-map bias would otherwise detach them (`0.20 ms`
  estimated).

---

## 4. Real lamps from the electrical simulation & stunning night

Every vehicle lamp, cab tell-tale, work floodlight, marine masthead light, aviation strobe, and town streetlamp is a
**real electrical load** in `kn-net-dc` or `kn-net-ac` (`PLAN.md` §14.1, §18.4a, §20.3, §21.2;
`docs/catalogue/lighting.md`). Zero fake "night glow" lights exist anywhere in the world.

### 4.1 Electrical-to-photometric bridge (`kn-render-lighting::lamps`)

Each frame (60 Hz snapshot), every active `lamp` / `emitter` / `floodlight` converts its solver electrical & thermal
state into exact photometric quantities:

1. **Incandescent / halogen bulbs (`crates/kn-net-dc/src/lamp.rs`, Rea *IES Lighting Handbook*):**
   - Solver provides exact filament temperature $T_f$ (`293 K` cold → `2,700 K` standard / `3,100 K` halogen H7/H4) and
     radiative fraction `glow = (T_f⁴ − T₀⁴) / (T_rated⁴ − T₀⁴)`.
   - **Luminous flux** scales steeper than total power because luminous efficacy $\eta_v(T_f)$ rises steeply with
     temperature (Planckian visible-band integral, CIE 1931 $V(\lambda)$):
     $$\Phi(T_f) = \Phi_{\text{rated}} \cdot \left(\frac{T_f}{T_{\text{rated}}}\right)^{k_v} \cdot \text{clamp}\!\left(\frac{T_f - 900}{400}, 0, 1\right), \qquad k_v \approx 8.5\text{–}9.5$$
     *(Reproduces the classic voltage-exponent law $\Phi \propto (V/V_0)^{3.4}$ while naturally capturing the `~50–120 ms`
     warm turn-on/fade-out glow and brownout dimming when a starter motor drags a 12 V battery down to 8.5 V!)*
   - **Correlated colour temperature (CCT):** Maps $T_f$ directly along the Planckian locus (Kang et al. 2002 / CIE 1960
     polynomial) — dipping smoothly from crisp `3,100 K` halogen white at `14.2 V` alternator charge to warm `2,100 K`
     amber-orange during battery sag or heavy cranking!
2. **LED modules (`UN ECE R128`, `lighting.md`):**
   - Driven by regulated driver current $I_{\text{led}}$ (`0` below driver drop-out voltage, constant rated flux inside
     regulation window, instant `< 1 ms` crisp on/off response, fixed nominal CCT `5,000–6,000 K` or saturated amber/red
     for indicators/brake lamps, with real thermal lumen droop at high junction temperature $T_j > 100\,^\circ\text{C}$).
   - Unheated LED headlamps accumulate snow occlusion (`weather.md` §2.4), dimming beam output until wiped or warmed!
3. **HID / streetlamp discharge luminaires (metal halide, HPS sodium `2,100 K`, modern `4,000 K` LED streetlights):**
   - Connected directly to the town's `kn-net-ac` feeder (`PLAN.md` §7, §20.3): a substation breaker trip or storm
     lightning flashover (`weather-precip.md`) plunges that exact street/district into authentic darkness until power
     returns and HID/sodium lamps warm back up over `30–90 s`!

### 4.2 Photometric beam shaping (IES-like profiles via `pbr_light_textures`)

Real headlamps and streetlamps do not emit uniform circular cones — a dipped headlamp has a sharp horizontal cutoff with
an asymmetric 15° kerbside kick-up (`UN ECE R112 / R149`), streetlamps cast elongated asymmetric Cobra-head road pools,
and marine navigation lights obey exact COLREG angular sectors (`112.5°` red/green, `135°` stern, `225°` masthead).

- **What Bevy 0.20 provides:** Feature `pbr_light_textures` (`SpotLightTexture`, `PointLightTexture` with its
  `CubemapLayout`, `DirectionalLightTexture`) modulates clustered lights in `bevy_pbr`'s lighting shader; it uses the
  clustered-decal machinery and needs bindless textures (Metal argument buffers tier 2, available on every
  Apple-silicon Mac).
- **What we build (`kn-render-lighting::ies`):**
  - A compact library of **32 clean-room photometric 2D / octahedral LUTs** (`128 × 128` `R8Unorm` / `R16Float`, `< 1 MB`
    total!) synthesised by us to meet the test-point limits of UN ECE R112/R149 headlamp beams, the EN 13201 road lighting classes,
    floodlight reflector patterns, and COLREG/FAA sector masks — **zero third-party proprietary IES files**.
  - **Physical lamp assembly rendering (`PLAN.md` §18.4a):** Each lamp mesh renders:
    1. Its recessed reflector bowl / projector lens behind a refractive polycarbonate/glass cover;
    2. An interior emissive bulb filament or discrete LED array driven by exact `luminance(Φ, CCT)` so looking directly at
       a headlamp triggers physical bloom halation and clean lens scatter;
    3. Automatic condensation haze inside cracked lenses (`damage-wear-impacts.md`).

### 4.3 Clustered shading & what makes night look stunning

- **Clustered forward+ lights:** Bevy 0.20's light clustering carries many point and spot lights per view; their
  shading is part of the opaque pass (about `0.80 ms` of it estimated for `512` visible street lamps and vehicle lights at
  1080p High).
- **Five ingredients that make Kinetic's night (`BS-04`, `BS-12`) top-tier:**
  1. **True dark adaptation (never muddy grey):** Calibrated `AutoExposure` (`EV100` down to about `−3`) paired with `AgX`
     tonemapping keeps unlit shadows genuinely dark while starlight/moonlight (`0.005–0.25 lux`) and faint city skyglow
     preserve silhouettes of hills, trees, and clouds.
  2. **Asymmetric IES headlamp cutoffs** sweeping cleanly across asphalt, kerbs, signs (retro-reflective road sign
     shader lobe!), and ditch embankments — pitching naturally with vehicle suspension!
  3. **Wet-asphalt & puddle reflections:** Long vertical specular streaks from amber streetlamps, red tail lamps, and
     flashing beacons stretching across rain-slicked tarmac via half-res temporal SSR.
  4. **Volumetric lamp beams in rain and fog:** Clustered headlamps, floodlights, and streetlamps inject directly into
     the `160 × 90 × 64` froxel volumetric fog ([`rendering-atmosphere-effects-flow.md`](rendering-atmosphere-effects-flow.md)
     §1.2), producing real Mie forward-scattered light cones when driving in rain, snow, or harbour fog.
  5. **Warm interior cab & dashboard glow:** Backlit switches, illuminated gauge needles, and crisp in-vehicle screens
     cast gentle low-intensity bounced fill (`DDGI` Cascade 0 + local fill) onto the steering wheel, windscreen pillars,
     and operator's hands (`person*.md`).

---

## 5. Lighting budgets and quality tiers (Apple M4, 1080p)

Estimates for the M4 at 1080p, unmeasured until step 2.0 (`rendering.md` §3.4 holds the frame budget):

**Pre-validation (2026-12-12).** These per-pass targets add up to `rendering.md`'s 13.1 ms, which the whole-frame
research takes as about 1.45× optimistic at native 1080p (≈ 20 ms hot; `docs/research/prevalidate-frame-budget.md`
§1.5). High on the base M4 therefore renders from **77–85 % with MetalFX temporal upscaling** (`rendering.md` §3.1);
about 61 % of the frame scales with resolution, shadows, the DDGI update and culling do not. The rows below stay the
per-pass caps at the internal resolution. The drops that reach this domain, in `rendering.md` §3.4's order: DDGI at 128 k rays a frame
(3rd), far cascades every 4th and 8th frame with a 32-tile local atlas (4th), SSR at quarter resolution (5th).

| Pass | Low | Medium | **High (Target, 1080p M4)** | Ultra (Photo mode) |
| --- | --- | --- | --- | --- |
| Sky LUTs + moon/stars + sky probe | `0.20 ms` | `0.25 ms` | **`0.30 ms`** | `0.50 ms` |
| CSM + soft shadows + cloud shadow map | `0.60 ms` (`1024²×3` PCF) | `1.10 ms` (`2048²×4` PCF) | **`1.50 ms`** (`2048²×4` PCSS, far cascades cached) | `2.60 ms` (`4096²×4`) |
| Local lamp shadow atlas | `0.15 ms` (4 spots) | `0.30 ms` (16 tiles) | **`0.40 ms`** (48 cached tiles) | `1.00 ms` (96 tiles, `8192²`) |
| Contact shadows | Off | Off | **`0.20 ms`** (12 steps) | `0.40 ms` (20 steps) |
| Global illumination | `0.00 ms` (sky probe only) | `0.45 ms` (2-cascade DDGI, quarter rays) | **`1.00 ms`** (3-cascade DDGI) | `3.00 ms` (dense DDGI) |
| GTAO | `0.20 ms` | `0.30 ms` | **`0.40 ms`** | `0.70 ms` |
| SSR + reflection probes | `0.05 ms` (probes only) | `0.45 ms` | **`0.60 ms`** (half-res) | `1.20 ms` (full-res) |
| Clustered lamp shading (share of the opaque pass) | `0.35 ms` | `0.55 ms` | **`0.80 ms`** | `1.00 ms` |
| **Total lighting & GI** | **`1.55 ms`** | **`3.40 ms`** | **`5.20 ms`** | **`10.40 ms`** |

---

## 6. References

- Bitterli, B., Wyman, C., Pharr, M., Shirley, P., Lefohn, A., & Jarosz, W. (2020). Spatiotemporal reservoir resampling
  for real-time ray tracing with dynamic direct lighting (ReSTIR). *ACM Transactions on Graphics (SIGGRAPH)*, 39(4), 148.
- Crassin, C., Neyret, F., Sainz, M., Green, S., & Eisemann, E. (2011). Interactive indirect illumination using voxel
  cone tracing. *Computer Graphics Forum (Pacific Graphics)*, 30(7), 1921–1930.
- Fernando, R. (2005). Percentage-closer soft shadows (PCSS). *ACM SIGGRAPH Sketches*, 35.
- Hillaire, S. (2020). A scalable and production ready sky and atmosphere rendering technique. *Computer Graphics Forum
  (EGSR)*, 39(4), 13–22.
- Jiménez, J., Wu, X., Pesce, A., & Jarabo, A. (2016). Practical real-time strategies for accurate indirect occlusion
  (GTAO). *ACM SIGGRAPH Courses: Physically Based Shading in Theory and Practice*.
- Kang, B., Moon, O., Hong, C., Lee, H., Cho, B., & Kim, Y. (2002). Design of advanced color temperature control system
  for HDTV applications. *Journal of the Korean Physical Society*, 41(6), 865–871.
- Krisciunas, K., & Schaefer, B. E. (1991). A model of the brightness of moonlight. *Publications of the Astronomical
  Society of the Pacific*, 103, 1033–1039.
- Lagarde, S., & Zanuttini, A. (2012). Local image-based lighting with parallax-corrected cubemaps. *ACM SIGGRAPH Talks*.
- Majercik, Z., Guertin, J.-P., Nowrouzezahrai, D., & McGuire, M. (2019). Dynamic diffuse global illumination with
  ray-traced irradiance fields (DDGI). *Journal of Computer Graphics Techniques (JCGT)*, 8(2), 1–30.
- Majercik, Z., Marrs, A., Spjut, J., & McGuire, M. (2021). Scaling probe-based real-time dynamic global illumination for
  production. *Journal of Computer Graphics Techniques (JCGT)*, 10(2), 1–29.
- Ouyang, Y., Liu, S., Kettunen, M., Pharr, M., & Pantaleoni, J. (2021). ReSTIR GI: Path resampling for real-time path
  tracing. *Computer Graphics Forum (HPG)*, 40(8), 17–29.
- Rea, M. S. (Ed.). (2000). *The IESNA Lighting Handbook* (9th ed.). Illuminating Engineering Society of North America.
- UN ECE Regulation No. 112 / No. 149. *Uniform provisions concerning the approval of road illumination devices
  (headlamps) for power-driven vehicles*.
- Zhang, F., Sun, H., Xu, L., & Lun, L. K. (2006). Parallel-split shadow maps for large-scale virtual environments.
  *Proc. ACM VRCIA*, 311–318.

---

## Pre-validation (2026-12-12)

Correction from `docs/research/prevalidate-frame-budget.md` (§1.5, §5.2; master items in `rendering.md` §3.1 and
§3.4), applied here: the domain's High targets are read at the internal render resolution of MetalFX's 77–85 % on
the base M4, and the quality drops that reach this domain are named in order. The numbers in the table are
unchanged estimates; step 2.0 measures them on the owner's Mac.
