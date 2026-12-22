# Rendering: atmosphere, water, simulation effects and the Flow View

Domain specification for Kinetic's volumetric clouds and fog, weather particles, lightning, engine exhaust smoke and heat
shimmer, digging dust, fire, FFT ocean/rivers/wakes/underwater, and the showpiece §14.4a Flow View
(`kn-render-atmosphere`, `kn-render-water`, `kn-flowview`; master hub in [`rendering.md`](rendering.md);
[`docs/PLAN.md`](../PLAN.md) §§14.3–14.4a, 20.6, 21.2, 21.2a; coupled to [`weather.md`](weather.md),
[`air-water-hydro.md`](air-water-hydro.md), [`machines-engines.md`](machines-engines.md), [`terrain.md`](terrain.md), and
[`damage-wear-impacts.md`](damage-wear-impacts.md)).

**How it should look, what is added and when it is good enough:** [`look-sky-water.md`](look-sky-water.md) and [`look-machines-people.md`](look-machines-people.md) §3.

**Clean-room rule:** Every cloud scattering phase function, froxel integrator, ocean wave spectrum, turbulence noise, and
visualisation shader comes from public SIGGRAPH, EGSR, GDC, and ocean-engineering literature. Nothing is copied from any
other game.

---

## 1. Volumetric clouds and froxel volumetric fog

### 1.1 Half-res temporally reprojected volumetric clouds (`kn-render-atmosphere::clouds`)

- **Technique (Schneider & Vos 2015; Hillaire 2016, 2020; Wrenninge et al. 2013), implemented from the publications
  with our own noise textures and constants:**
  - Driven directly by `WeatherRenderSnapshot`'s `256 × 256` RGBA8 **`CloudFieldTex`** (`256 KiB`, uploaded at `1 Hz` —
    R = low stratus/cumulus cover, G = mid altostratus, B = high cirrus, A = convective cumulonimbus tower / LWP) plus
    wind advection vector $\mathbf{u}_{\text{cloud}}(t)$ ([`weather.md`](weather.md) §3.1). Thus an approaching synoptic
    front visibly builds on the horizon hours before rain arrives!
  - Raymarched across a curved planetary shell (`1.2 km` to `12 km` altitude) using a precomputed tileable 3D
    Perlin–Worley base shape texture (`128³` `R8Unorm`, `2 MB`) eroded by a high-frequency 3D Worley detail texture
    (`32³`, `32 KB`) and vertical anvil/cumulus height gradients.
  - **Multiple-scattering lighting:** Dual-lobe Henyey–Greenstein phase function ($g_1 = +0.75$ forward, $g_2 = -0.35$
    back; our starting values, tuned against CC0 cloud photographs) with the multi-octave multiple-scattering
    approximation of Wrenninge et al. (2013), as applied to clouds by Hillaire (2016) ($N = 3$ octaves of
    attenuation, contribution and eccentricity), plus Schneider & Vos's "powder" dark-edge term so sunlit cloud tops glow crisp
    white while heavy storm bases brood deep slate-grey!
  - **Temporal reprojection:** marches one pixel of each `2 × 2` block of the half-res (`960 × 540`) target each frame,
    in a 4-frame ordered pattern (`48` variable-step samples + `6` cone-sampled sun-shadow taps + ambient sky and ground
    light), and reconstructs the rest by motion reprojection with disocclusion rejection (`≤ 1.20 ms` estimated).
  - **Cloud shadow map (`1024 × 1024`):** a separate top-down march writes optical transmittance into a camera-centred
    `16 × 16 km` texture sampled by sun lighting, terrain, ocean and froxel fog (`0.10 ms`, counted in the shadow row of
    [`rendering-lighting.md`](rendering-lighting.md) §5).
- **What Bevy 0.20 provides vs what we build:** Bevy 0.20 has no volumetric cloud system. We implement this as a custom
  compute + composite render-graph node inside `kn-render-atmosphere` sharing the exact `Atmosphere` LUTs from
  `kn-render-lighting`.

### 1.2 Froxel volumetric fog (`kn-render-atmosphere::fog`)

- **Why not Bevy's built-in volumetric fog alone:** Bevy 0.20's `VolumetricFog` (source:
  `bevy_pbr/src/volumetric_fog/volumetric_fog.wesl`) raymarches each `FogVolume` box per pixel (64 steps by default),
  lit by directional, point and spot lights marked `VolumetricLight` with their shadows, and samples the atmosphere's
  transmittance LUT; the atmosphere module's docs still call the combination untested. It serves the Phase 2 stand-in.
  Kinetic needs fog that fills the whole view (valley fog, harbour banks, rain haze), carries **hundreds of real
  headlamps, floodlights and street lamps (`BS-04`, `BS-06`)** alongside sun shafts (`BS-01`), and can be sampled
  cheaply by transparents, water and particles: a froxel volume does that once per frame instead of once per pixel per
  volume.
- **Technique (Wronski 2014; Hillaire 2015):**
  - Camera-frustum 3D froxel grid **`160 × 90 × 64`** (`Rgba16Float`, exponential depth slices from `0.5 m` to `240 m` —
    beyond `240 m`, smoothly hands off to Hillaire's `32³` Aerial Perspective LUT with matched extinction $\beta_{\text{ext}}$
    so there is **zero double-fogging seam**!).
  - **Three compute passes (`≤ 0.70 ms` total, estimated):**
    1. *Media & Light Injection:* Reads `WeatherRenderSnapshot` (`visibility_m`, `fog_lwc`, valley inversion top $h_{\text{inv}}$,
       coastal advection bank mask, local `ShelterBox` interiors so outdoor fog never leaks into sealed workshops!),
       injects sun + CSM/cloud shadows, **all clustered local lamps (`SpotLight` / `PointLight` with their IES profiles
       and tiled shadow atlas!)**, and DDGI ambient fill.
    2. *Temporal Reprojection:* Blends `α = 0.08` with previous frame's froxel volume using jittered sub-froxel offsets
       (smooths shadow-edge noise completely).
    3. *Front-to-Back Scattering Accumulation:* Single depth march integrates transmittance $T(z)$ and in-scattered
       radiance $L(z)$ per froxel, then sampled with a single trilinear texture fetch by the opaque forward+ pass, water, and
       transparents!

---

## 2. Precipitation, wet roads and lightning

1. **GPU compute rain, snow and hail (`kn-render-atmosphere::precip`):**
   - Camera-anchored toroidal particle volume (`12,288` particles on High, `24,576` Ultra; `≤ 0.40 ms` with the shelter map
     and lightning, estimated) simulated in one compute shader
     driven by `WeatherRenderSnapshot` (`precip_rate`, `PrecipKind`, Marshall–Palmer drop diameter, 3D wind slant vector
     `v_rain_3d`).
   - **Zero indoor clipping (`weather.md` §3.1):** A lightweight camera-centred top-down **Shelter Depth Map**
     (`1024 × 1024` `Depth16Unorm`, `64 × 64 m`, updated incrementally or at 10 Hz when moving, `0.08 ms` amortised)
     renders roofs, bridges, canopies, and vehicle cabs; any raindrop/snowflake below the shelter height `y < y_shelter`
     is discarded cleanly, and rain visibly drips off roof eaves and vehicle gutters!
   - Rain streaks render as velocity-stretched translucent ribbons with forward-scattered headlamp/streetlamp lighting
     (lit dynamically from the froxel/cluster buffer so rain illuminates brightly inside headlamp beams!); snowflakes
     tumble with curl turbulence and soft Mie backlit glow.
2. **Wet roads & puddles (`BS-04`):**
   - Handled jointly by `KineticSurfaceExt` ([`rendering-materials-geometry.md`](rendering-materials-geometry.md) §1.2)
     and half-res temporal SSR ([`rendering-lighting.md`](rendering-lighting.md) §2.2), augmented by GPU spray mist
     emitted behind rolling tyres proportionally to `Gallaway` road water film depth $h_w$ × wheel speed $V^2$.
3. **Lightning bolts & sky flash (`≤ 0.10 ms` when active):**
   - Renders `LightningStrikeEvent` deterministic midpoint-displaced branch polylines as HDR additive emissive ribbons
     (`50,000+ cd/m²` core triggering crisp AgX/Bloom halation) and injects a `180 ms` decaying directional/cloud-scatter
     flash light into clouds, DDGI (lowering hysteresis transiently), and froxel fog so storm clouds illuminate from
     within!

---

## 3. Exhaust smoke, living engine, digging dust and fire (`PLAN.md` §21.2a)

Every plume reads exact solver state (`machines-engines.md` §4, `terrain.md`, `damage-wear-impacts.md` §7) — zero
throttle-faked smoke.

### 3.1 Exhaust smoke (`kn-render-atmosphere::smoke`)

- **Direct coupling to `ExhaustAfterState` (`machines-engines.md` §4 & §6.1):**
  - Emitter attaches to each engine's physical tailpipe mouth (and any damaged exhaust flange leak!).
  - **Exit velocity & pulsing:** Puffs spawn at exact `v_exit = ṁ_exh / (ρ_exit A_pipe)` modulated by firing-order
    pressure pulse `Δp_pulse` — producing lazy pulsing wisps and chattering vertical rain caps at idle, and a tight
    high-velocity jet during an uphill diesel pull or genset block load!
  - **Physical species optical properties:**
    - *Black soot (`ṁ_soot`, Hiroyasu–Kadota):* High absorption albedo (`0.03–0.08`), high optical extinction $\sigma_t$
      — dense dark billowing puff during turbo lag that clears transparently once boost builds (or stays clean when a
      healthy DPF catches 97% of soot).
    - *White smoke (`ṁ_white`):* High scattering albedo (`0.85–0.92`) — translucent acrid cold-start haze, crisp winter
      condensation steam that evaporates rapidly as it mixes below saturation, or thick persistent head-gasket steam.
    - *Blue smoke (`ṁ_oil`):* Mid-high albedo tinted cool slate-blue (`[0.58, 0.66, 0.78]`) from burnt lube oil.
- **Volumetric lighting & GPU simulation (`≤ 0.45 ms` estimated for up to `4,096` active puffs across a fleet):**
  - GPU compute advects puffs with thermal buoyancy (`g · (T_puff − T_amb) / T_amb`), turbulent vortex curl noise, and
    `kn-atmo`'s real local wind vector (including building windbreaks and helicopter downwash!).
  - **Six-direction light maps:** each puff flipbook carries light transmitted from six axis directions
    (`+X,-X,+Y,-Y,+Z,-Z` in two RGBA8 atlases), baked by us from our own offline volume simulations (a common real-time
    technique; no third-party flipbooks or data), with opacity from Beer–Lambert extinction of the solver's soot,
    water and oil mass (`rendering.md` §2.2: soot about `8.7 m²/g`, Mulholland & Croarkin 2000), lit dynamically by **sun + CSM shadows + sky
    hemisphere + nearby clustered headlamps/work lights + internal self-shadowing**, with soft depth-faded intersections
    (never hard billboard clipping into bonnets or stacks!) rendered at half-res with bilateral depth-aware upsampling.
- **Living engine cues (`PLAN.md` §21.2a):**
  - Engine block rocking on `M-MOUNT` joints, turning belts/pulleys/fans, and chattering stack rain-caps come directly
    from `kn-physics` poses (zero fake wobble!).
  - **Heat shimmer / haze (`≤ 0.15 ms`, estimated):** A lightweight screen-space distortion pass reads velocity/temperature proxy
    billboards rising above hot tailpipes (`T_exit > 200 °C`), open bonnets, and glowing manifolds/turbos, applying
    animated refractive UV perturbation with depth-test gating so foreground parts never distort wrongly.

### 3.2 Digging dust, wheel dust and physical fire

- **Soil/digging/rotor dust:** `kn-terrain` cutting/spoil discharge (`TerrainRenderDelta`), high-slip wheels on dry soil,
  and `kn-atmo` helicopter ground wall-jet downwash emit GPU volumetric dust puffs tinted by the exact underlying soil's
  `strata_id` albedo (`Sand`, `Loam`, `Clay`, `CrushedRock`) using the same 6-way lit smoke pipeline.
- **Physical fire (`kn-fire`, `damage-wear-impacts.md` §7):** Volumetric flame ribbons + radiant point-light flicker +
  thick buoyant black hydrocarbon smoke driven strictly by exact Heat Release Rate $\dot{Q}$ (kW) and fuel chemistry
  (orange-yellow hydrocarbon flame vs intense white-blue Li-ion thermal-runaway flare!).

---

## 4. Water: FFT ocean, rivers, wakes, spray and underwater (`kn-render-water`)

### 4.1 Deterministic 3-band JONSWAP/PM FFT ocean (`air-water-hydro.md` §1)

- **Exact CPU–GPU phase lock (`PLAN.md` §21.2, `air-water-hydro.md` §1.2):**
  - Both CPU (`kn-water-surface`, `f64` $64 \times 64$ IFFT) and GPU (`kn-render-water`, WGSL radix-2 Stockham compute
    IFFT, $256 \times 256$ `Rgba16Float`) synthesise **Band 0 (Swell, $L_0 = 256\text{ m}$)** and **Band 1 (Wind chop,
    $L_1 = 32\text{ m}$)** from identical `(world_seed, U_10, fetch, wind_dir, swell_params)` using the exact same
    counter PRNG (`Philox`, Salmon et al. 2011) and exact `t_sim` + `y_tide(t)`, so hulls ride the waves that compute
    their buoyancy.
  - **Precision:** an `f32` time loses phase after hours (at `t = 10 h` its step is about `4 ms`, `≈ 0.03 rad` on a
    `1 m` wave). The GPU computes each bin's phase `ω(k)·t_sim mod 2π` in emulated double precision (two-`f32`
    arithmetic) in its spectrum-update pass, so the shared bands follow the CPU's heights within `1 mm` at any time of
    day (checked by `air-water.md`'s `test_ocean_parity`).
  - **No double counting:** the bands are split by wavenumber without overlap; everything the GPU adds beyond the CPU's
    grids is shorter than `1 m` (Band 1's finer bins and Band 2), centimetres high, and ignored by hulls.
  - GPU adds **Band 2 (Capillary ripples, $L_2 = 6\text{ m}$, $256 \times 256$)** for crisp sun glitter and micro-normals
    at zero CPU cost.
  - Each cascade outputs horizontal/vertical Gerstner displacement `(Dx, Dy, Dz)`, analytical derivatives `(∂x, ∂z)` for
    exact alias-free normals, and the **surface Jacobian determinant** $J = (1 + \partial_x D_x)(1 + \partial_z D_z) -
    (\partial_z D_x)(\partial_x D_z)$ (Tessendorf 2001; Horvath 2015) — where $J < 0.25$ folds crests into persistent
    temporally decayed whitecap foam!
  - **Shallow-water coastal breaking:** Near shore (`water_depth < L_wave / 2`), vertex shader attenuates wave height
    past the Miche/McCowan breaking limit $H_{\max} = 0.78 h$ (matching `air-water-hydro.md` §1.2) and feeds broken-wave
    energy into layered shoreline surf foam and wet darkened beach sand.
- **Ocean mesh & optical shading (`≤ 1.00 ms` estimated: `0.25 ms` compute IFFT + `0.75 ms` surface/underwater):**
  - Camera-centred **CDLOD quadtree water grid** out to the horizon (`32 km`) with smooth skirt transitions and
    hull-interior stencil/cutout masks so water never pokes upward through dry watertight boat hulls (while **flooded**
    compartments render their exact internal `kn-flood` free-surface height!).
  - **Optics:** Exact Schlick Fresnel ($F_0 = 0.02$), screen-space refracted seabed/hull colour attenuated by Beer–Lambert
    depth absorption (`exp(-σ_rgb · d_water)`, turquoise clear coastal water vs murky green-brown river/harbour water),
    backlit wave-crest **subsurface scattering** (`BS-03` golden-hour glow), temporal SSR + dynamic sky/cloud IBL
    reflections, and animated foam breakup textures.

### 4.2 Rivers, lakes, Kelvin wakes, spray and underwater

- **Rivers & lakes (`air-water-hydro.md` §2.1, `docs/design/world*.md`):** Streamed spline river meshes carry per-vertex
  Manning velocity $\mathbf{v}_{\text{river}}(s, y_{\text{lat}})$ and channel roughness $n_M$. Dual-phase flow-map UV
  advection (Vlachos 2010) scrolls ripples faster down the river centre and slower along banks/eddies, generating white
  rapids foam over rocky steep reaches (`n_M > 0.04`).
- **Wakes & spray (`air-water.md` §3.3):**
  - A `512 × 512` camera-centred **Wake Displacement & Foam RT** (`0.15 ms`) splats `KelvinWakeNode` V-wake height/foam
    ribbons from every moving vessel plus helicopter rotor downwash depression rings, composited directly into the ocean
    displacement and normal pass.
  - Savitsky planing whisker-spray jets, Wagner wave-slam splashes, and propeller cavitation bubble trails spawn GPU
    lit water-droplet/mist particles from `HydroRenderSnapshot`.
- **Underwater rendering:**
  - When the camera approaches or crosses `WaterSample.surface_y`, a **dual-side waterline meniscus shader** splits the
    screen cleanly along the exact intersecting wave profile (half-above / half-below view works seamlessly!).
  - Submerged pixels apply Beer–Lambert depth tinting, volumetric god-ray caustics projected from ocean Band 1/2 normals
    onto seabed/hulls, Snell's-window overhead refraction, floating organic motes, and a `1.5 s` wet-lens water-sheet
    drip effect upon surfacing.

---

## 5. The Flow View (`PLAN.md` §14.4a) — showpiece solver visualisation (`kn-flowview`)

The owner's directive (`PLAN.md` §14.4a): *"The visual way of seeing gases, oils, electricity and everything else that
exists in the game, I want it to be the most beautiful looking and the best. Same for mechanical links like engines,
basically everything that exists in this game, so the user can see what's going on."* Every single pixel is driven
strictly by live solver values (`PLAN.md` R21), upgrading the Phase 1 prototype (`crates/kn-flowview/src/flow.wesl`) into
a broadcast-quality, GPU-instanced showpiece holding **`≤ 0.80 ms` GPU** even on the **100,000-part vehicle** (`13,000`
cables + `8,500` hoses).

### 5.1 Ghosted vehicle shell (clean glass + crisp edges)

> **Superseded by [`flow-view-glass.md`](flow-view-glass.md):** the ghost is the composited layer drawn there (the owner chose
> clear frosted glass, with a dark smoked look as a setting, `PLAN.md` §25). The two-pass translucent glass below is the
> first draft, kept for its numbers; where the two differ, `flow-view-glass.md` governs ([`consistency.md`](consistency.md) §4).

- When Flow View is toggled (`V` key, cycling `Off → All → Electrical → Fluids → Gases → Heat → Mechanical → Stress &
  Faults`), non-active structural and bodywork meshes smoothly transition (`0.25 s` fade) into the **Ghost Glass
  Material** (`kn-flowview::ghost`):
  - Two-pass front-culled/back-culled translucent architectural glass (`IOR = 1.45`, subtle real scene specular + sky IBL
    so the vehicle stays grounded in daylight and night!) with a strong grazing-angle **Fresnel silhouette rim** and a
    crisp depth+normal **Sobel edge-outline pass** (`0.12 ms`) — zero z-sorting chaos, maximum interior legibility!
  - Parts belonging to inactive domains dim to `12%` ghost opacity while active systems render at crisp 100% physical
    clarity.

### 5.2 Per-domain visual language (100% solver-driven)

| Domain (`PLAN.md` §14.4a) | Solver inputs read (`60 Hz` snapshot) | Showpiece rendering technique (`kn-flowview`) |
| --- | --- | --- |
| **Electricity (DC & 3-phase AC)** | Per-cable `travel = ∫ v_pulse dt`, voltage class $V$, current $I$, AC phase angle $\phi$, overload ratio $I/I_{\text{rated}}$, cable $T$, battery cell SoC & $I_{\text{cell}}$, active short/breaker/fuse fault events | **Single GPU-instanced SSBO spline pass** (superseding per-material `FlowMaterial`!): translucent outer jacket with luminous pulsing inner core whose travel speed and pulse density come from $I$ (colour-blind-safe Okabe–Ito-derived voltage palette: 12–48 V warm amber, 120–240 V cyan-blue, 400 V+ violet; 3-phase AC L1/L2/L3 shimmering sinusoidal phase wave); windings, busbars & battery cell stacks light proportionally to current & fill-bar SoC; **real branching GPU sparks & plasma arcs** (`kn-render-atmosphere` ribbon pass) fire at exact short-circuit, opening-breaker, or blown-fuse coordinates! |
| **Liquids (hydraulics, fuel, coolant, lube, water)** | Per-hose `travel = ∫ (Q/A) dt`, pressure $p$, **Reynolds number $Re$**, cavitation/air void fraction $\alpha_{\text{air}}$, fluid type, tank slosh plane (`NASA SP-106`), cylinder piston position, valve spool displacement | Clear glass-walled hoses showing real liquid colours (rich amber hydraulic oil, pale gold diesel, emerald/teal coolant, dark amber engine oil, clear blue water); **Reynolds-driven procedural shader** smoothly transitions from sleek laminar parabolic streamlines ($Re < 2,300$) into animated swirling 3D curl-noise eddies ($Re > 4,000$); entrained air/cavitation renders bright travelling micro-bubbles; high pressure adds soft internal rim-luminance & subtle radial hose-swelling tautness; cutaway tanks show live tilted sloshing free surfaces; hydraulic cylinder chambers fill/drain visibly with rod motion; valve passages glow only when the spool physically connects them! |
| **Gases (intake, exhaust, compressed air, fuel gas)** | Pipe mass flow $\dot{m}$, velocity $v_{\text{gas}}$, temperature $T_{\text{gas}}$, pressure $p$, turbocharger compressor/turbine speed $\omega_{\text{tc}}$ | Translucent volumetric wisps & ribbon streamlines moving along intake ducts, turbo scrolls, intercoolers, exhaust manifolds, and pneumatic air-brake lines at true gas speed, smoothly colour-mapped by temperature (**cool crisp blue** $20\,^\circ\text{C}$ → **neutral white** → **warm amber** → **incandescent orange** $750\,^\circ\text{C}$); air-brake reservoirs visibly charge with pressure density |
| **Heat** | Exact `kn-net-heat` & `kn-engine` nodal temperatures $T$ | Always-on physical blackbody incandescence above `525 °C` + heat haze; optional **Thermal Camera Lens** remapping the full scene through the perceptually uniform *inferno* colour map (CC0, van der Walt & Smith) with temperature callouts |
| **Mechanical power & engine cutaways** | Exact joint angle $\theta_j$, speed $\omega_j$, transmitted torque $\tau_j$ → power $P = \tau \omega$, gear mesh load, belt/chain tension, clutch slip power $\dot{Q}_{\text{slip}}$, crank angle $\theta_{\text{crank}}$, cylinder firing phase & IMEP | **Travelling luminance power bands** along every shaft whose direction follows power flow (`sign(τ·ω)`) and whose brightness scales with kW; glowing contact highlights exactly where gear teeth mesh; belt/chain tight side glows taut while slack side stays dim; slipping clutches glow orange with real dissipation heat; **live engine/gearbox/pump cutaway** uses a smooth camera-oriented/part-local **stencil clip plane** slicing outer casings cleanly (with cross-hatched machined section caps!) to reveal pistons, con-rods, crankshaft, cams, valves, injector fuel spray cones, and per-cylinder combustion flashes timed to exact `θ_crank` & firing order (`BS-11`)! |
| **Stress & Faults (`damage-wear.md` §3.4)** | `kn-structure` von Mises utilisation $\sigma_{\text{vm}}/f_y$, fatigue Miner $D$, active fault list | Live structural heatmap (cool blue → yellow → crimson past yield) + pulsing diagnostic markers on open fuses, tripped breakers, clogged filters, leaking seals, and hot loose terminals |

### 5.3 Follow-the-energy tracing & 100,000-part vehicle scaling

- **Interactive energy chain (`PLAN.md` §14.4a):** Clicking or hovering any driven part (a wheel, headlamp, hydraulic
  cylinder, or propeller) traces its live upstream power/fluid/electrical dependency graph back to the fuel tank or
  battery — dimming unrelated circuits to `15%` and lighting the active chain with crisp minimal kW flow and thermal-loss
  callouts in the shared MSDF typeface (scaled smoothly by camera distance so labels never clutter).
- **100,000-part scaling (`PLAN.md` §17.1a):** All `13,000` cables and `8,500` hoses share **one** GPU storage buffer
  (`flow-view-runtime.md`'s `GpuConductorStatic` + `GpuConductorDyn`, `32 B/conductor` dynamic, as that file sizes them) uploaded per frame (`< 0.08 ms`) and drawn in **2 instanced
  calls** (solid cores + transparent fluid/gas tubes), with `fwidth` distance-LOD fading smoothly to mean luminance below
  4 pixels/cycle (retaining the proven mathematical core of `crates/kn-flowview/src/flow.wesl` while eliminating
  per-entity draw overhead!).

---

## 6. Atmosphere, water, effects & Flow View budgets (Apple M4, 1080p)

Estimates for the M4 at 1080p, unmeasured until step 2.0 (`rendering.md` §3.4 holds the frame budget):

**Pre-validation (2026-12-12).** These per-pass targets add up to `rendering.md`'s 13.1 ms, which the whole-frame
research takes as about 1.45× optimistic at native 1080p (≈ 20 ms hot; `docs/research/prevalidate-frame-budget.md`
§1.5). High on the base M4 therefore renders from **77–85 % with MetalFX temporal upscaling** (`rendering.md` §3.1);
about 61 % of the frame scales with resolution, shadows, the DDGI update and culling do not. The rows below stay the
per-pass caps at the internal resolution. The drops that reach this domain, in `rendering.md` §3.4's order: clouds at 1 in 8 pixels a
frame and 32 steps (1st), froxels `128 × 72 × 48` with the sun and 32 nearest lamps (2nd), smoke at 2,048 puffs and
6 k precipitation (6th).

| Pass | Low | Medium | **High (Target, 1080p M4)** | Ultra (Photo mode) |
| --- | --- | --- | --- | --- |
| Volumetric clouds (cloud shadow map counted in lighting) | `0.15 ms` (2D dome) | `0.70 ms` (quarter-res) | **`1.20 ms`** (half-res, 1 in 4) | `2.80 ms` (full-res 96-step) |
| Froxel volumetric fog (sun + lamps) | `0.10 ms` (analytic) | `0.40 ms` (sun only) | **`0.70 ms`** (`160×90×64`) | `1.40 ms` (`240×135×128`) |
| GPU rain/snow + shelter depth + lightning | `0.15 ms` | `0.30 ms` | **`0.40 ms`** (`12k` + shelter) | `0.70 ms` (`24k` + shelter) |
| Exhaust smoke + digging dust + fire + heat haze | `0.20 ms` | `0.40 ms` | **`0.60 ms`** (six-way lit + haze) | `1.30 ms` (`8k` + hero raymarch) |
| FFT ocean + water + rivers + wakes + underwater (when in view) | `0.45 ms` | `0.75 ms` | **`1.00 ms`** (3-band `256²`) | `2.20 ms` (`512²` + caustics) |
| *Flow view overlay (when on; dims weather particles and far foliage)* | `0.35 ms` | `0.55 ms` | **`≤ 0.80 ms`** | `1.10 ms` |
| **Total atmosphere, water & effects (normal play)** | **`1.05 ms`** | **`2.55 ms`** | **`3.90 ms`** | **`8.40 ms`** |

---

## 7. References

- Hillaire, S. (2015). Towards unified and physically-based volumetric lighting in Frostbite. *ACM SIGGRAPH Advances in
  Real-Time Rendering Course*.
- Hillaire, S. (2016). Physically based sky, atmosphere and cloud rendering in Frostbite. *ACM SIGGRAPH Physically Based
  Shading Course*.
- Hillaire, S. (2020). A scalable and production ready sky and atmosphere rendering technique. *Computer Graphics Forum
  (EGSR)*, 39(4), 13–22.
- Horvath, C. (2015). Empirical directional wave spectra for computer graphics. *Proc. DigiPro (ACM)*, 29–39.
- Mulholland, G. W., & Croarkin, C. (2000). Specific extinction coefficient of flame generated smoke. *Fire and
  Materials*, 24(5), 227–230.
- Okabe, M., & Ito, K. (2008). Color universal design (CUD): How to make figures and presentations that are friendly to
  colorblind people. *J*FLY Data Depository*.
- Salmon, J. K., Moraes, M. A., Dror, R. O., & Shaw, D. E. (2011). Parallel random numbers: as easy as 1, 2, 3. *Proc.
  SC11 (ACM/IEEE Supercomputing)*.
- Schneider, A., & Vos, N. (2015). The real-time volumetric cloudscapes of Horizon: Zero Dawn. *ACM SIGGRAPH Advances in
  Real-Time Rendering Course*.
- Tessendorf, J. (2001). Simulating ocean water. *ACM SIGGRAPH Course Notes: Simulating Nature*.
- Vlachos, A. (2010). Water flow in Portal 2. *ACM SIGGRAPH Advances in Real-Time Rendering Course*.
- van der Walt, S., & Smith, N. (2015). *A better default colormap for Matplotlib* (viridis, magma, inferno, plasma;
  CC0). SciPy 2015 talk.
- Wrenninge, M., Kulla, C., & Lundqvist, V. (2013). Oz: The Great and Volumetric. *ACM SIGGRAPH Talks* (multiple-
  scattering approximation by octaves).
- Wronski, B. (2014). Volumetric fog: Unified compute shader based solution to atmospheric scattering. *ACM SIGGRAPH
  Advances in Real-Time Rendering Course*.

---

## Pre-validation (2026-12-12)

Correction from `docs/research/prevalidate-frame-budget.md` (§1.5, §5.2; master items in `rendering.md` §3.1 and
§3.4), applied here: the domain's High targets are read at the internal render resolution of MetalFX's 77–85 % on
the base M4, and the quality drops that reach this domain are named in order. The numbers in the table are
unchanged estimates; step 2.0 measures them on the owner's Mac.
