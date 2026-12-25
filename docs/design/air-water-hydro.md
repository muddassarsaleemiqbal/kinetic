# Ocean, inland water, buoyancy, hydrodynamics, flooding and wading design

Domain specification for Kinetic's marine and surface-water core (`kn-water-surface`, `kn-hydro`, `kn-flood`; Phase 1f;
master hub in [`air-water.md`](air-water.md), plan sections 16.3, 17.6, 17.6a, 17.7, 20.6, 21.2 and
`docs/catalogue/marine.md`).

**Clean-room rule:** Every wave spectrum, hydrostatic integral, hydrodynamic resistance curve, marine propulsion law
and flooding orifice equation below comes from published naval-architecture and ocean-engineering literature and ITTC /
ISO standards. Nothing is derived from any other game.

---

## 1. Ocean surface: deterministic FFT spectrum shared with the renderer

Plan §21.2 calls for an **FFT ocean** with foam and refraction; plan §17.4 requires **strict simulation determinism**
across CPU thread counts; and hulls must visibly ride the exact waves the player sees.

### 1.1 Wave spectra (JONSWAP & Pierson–Moskowitz) and directional spreading

Ocean elevation $\eta(x, z, t)$ is synthesised from an omnidirectional energy spectrum $S(\omega)$ multiplied by a
directional spreading function $D(\omega, \theta)$ (Tessendorf 2001; Horvath 2015; DNV-RP-C205 §3.5):

1. **Pierson–Moskowitz (1964)** (fully developed open-ocean sea):
   ```text
   S_PM(ω) = (α_PM · g² / ω⁵) · exp(-β_PM · (ω_p / ω)⁴)
   with α_PM = 0.0081,  β_PM = 1.25  (where ω_p = 0.877 · g / U_19.5)
   ```
2. **JONSWAP (Hasselmann et al. 1973)** (fetch-limited coastal storms — Kinetic's primary coastal sea):
   ```text
   S_J(ω)  = (α · g² / ω⁵) · exp(-1.25 · (ω_p / ω)⁴) · γ^(exp(-(ω - ω_p)² / (2 σ² ω_p²)))
   where   α   = 0.076 · (g F / U_10²)^(-0.22),   ω_p = 22 · (g² / (U_10 F))^(1/3)
           γ   = 3.3 (peakedness, 1.0 reduces smoothly to Pierson–Moskowitz)
           σ   = 0.07 for ω <= ω_p,   0.09 for ω > ω_p
   ```
   Fetch $F$ (m) comes from coastal geometry & wind direction (`kn-weather`), and $U_{10}$ is the regional sea wind.
3. **Directional spreading (Hasselmann et al. 1980 / Cosine-2s):**
   ```text
   D(θ) = C_s · cos^(2s)((θ - θ_wind) / 2),    with ∫[-π..π] D(θ) dθ = 1
   ```
   plus an optional cross-swell component (second spectral peak with narrow spreading $s \approx 12$) so realistic
   confused seas occur after storms!
4. **Finite-depth dispersion & capillary cutoff:**
   ```text
   ω(k) = sqrt(g · k · tanh(k · h_eff))        (Airy linear dispersion; h_eff = local or reference water depth)
   ```
   Short waves below $l_{\min}$ are suppressed by $\exp(-k^2 l_{\min}^2)$.

### 1.2 Deterministic CPU–GPU shared cascade contract

Running a 512×512 FFT on the CPU every 240 Hz step would waste budget; letting the GPU generate independent waves would
desync floating boats from the drawn surface. Kinetic solves this with a **two-band shared spectral contract**:

| Cascade | Domain size $L$ | Wavelengths resolved | CPU sim grid (deterministic `f64`) | GPU visual grid (`f32` compute) | Role |
| --- | --- | --- | --- | --- | --- |
| **Band 0 (Swell)** | $L_0 = 256\text{ m}$ | $8\text{ m} \dots 256\text{ m}$ | **$64 \times 64$** (`4 m` cell) | $256 \times 256$ (identical Band 0 low bins + finer harmonics) | Primary hull heave, pitch, roll, Froude–Krylov |
| **Band 1 (Wind chop)** | $L_1 = 32\text{ m}$ | $1\text{ m} \dots 32\text{ m}$ | **$64 \times 64$** (`0.5 m` cell) | $256 \times 256$ | Small-boat chop, planing slam, spray triggers |
| **Band 2 (Ripples)** | $L_2 = 6\text{ m}$ | $0.03\text{ m} \dots 6\text{ m}$ | *Not evaluated on CPU* (zero hull inertia impact) | $256 \times 256$ | Sparkle, micro-normals, foam detail |

- **Exact agreement:** Both CPU and GPU derive identical initial Fourier amplitudes $\tilde{h}_0(\mathbf{k})$ from the
  same `(world_seed, U_10, fetch, wind_dir, swell_params)` using an explicit deterministic counter PRNG (`Philox`) and
  advance phase strictly by $\omega(k) \cdot t_{\text{sim}}$ (never wall-clock time!).
  *As built (plan 1.24, `decisions.md` §507):* `Band::waves` hands the card each bin's `h₀` turned to a base time in f64
  and its `ω` and tilt; `--lab air-water`'s compute pass (`ocean.wgsl`) evolves and transforms both 64 × 64 bands in f32
  and lies within 10 µm of the CPU's surface two hours in. Bands of 256 × 256 and the ripples are the renderer's, with
  Phase 2.
- **CPU cost (M4):** Two $64 \times 64$ real-output 2D radix-2 Cooley–Tukey IFFTs (plus horizontal Gerstner
  displacement $(D_x, D_z)$, surface velocity $(\dot{\eta}, u_w, w_w)$ and vertical orbital acceleration $\ddot{\eta}$)
  run at **60 Hz** (every 4th physics step, with Hermite temporal interpolation at 240 Hz using exact $(\eta, \dot{\eta}, \ddot{\eta})$!).
  - Cost (pre-validation 2026-12-12, estimate): **14 transforms** a 60 Hz tick, not 8 (η, the two horizontal
    displacements, the surface velocity components and the vertical acceleration, for two bands), at about 246k flops
    each: **40–160 µs each** in a deterministic scalar f64 radix-2 transform (NumPy's SIMD transform took 24 µs, but a
    library or SIMD transform reassociates by width and is not deterministic across machines). That is 0.3–2.3 P-core
    ms a frame, **0.08–0.58 ms of wall time** at 4.0 P-units (`consistency.md` §3.1), against the first figure of
    0.07 ms; it runs only where the sea is in view. Measure it
    first (it is the first item of 1f's `kn-water-surface` work), and spread the 14 transforms across cores in a fixed
    order.
  - Memory: 2 cascades × $64^2 \times 64\text{ B}$ = **`512 KB`** total!
- **Shallow-water shoaling & depth-limited breaking (plan §17.6a):** Near coastlines where water depth
  $h = y_{\text{mean}} - y_{\text{seabed}} < L_{\text{wave}} / 2$, wave amplitude attenuates smoothly past the
  Miche / McCowan breaking limit $H_{\max} = 0.78 h$ (converting broken wave energy into coastal surf zone foam & shore
  surge velocity).
  *As built (`decisions.md` §665):* `OceanFrame::over(x, z, depth)`, which `sample_water` reads. Each band shoals as its
  energy wave (`√(c_g₀ / c_g)`, slopes by `k` and sideways motions by `coth kh` besides), the sea is held to `0.78 d`, the
  mean level rises shoreward of the breaking depth (Longuet-Higgins and Stewart 1964), the breaking share is Battjes and
  Janssen's (1978, `WaterSample::broken`) and its rollers drift the surface ahead (Svendsen 1984). Over a `Bed`
  whose rise is known (§869) the sea turns to the shore by Snell's law, which spreads its crests out, and drives a current
  along it by Komar's constant (1979) and Longuet-Higgins's profile (1970). The drawn crests keep their spacing and
  heading: the patch is periodic.
- **Tides & regional currents (plan §17.6a):**
  - Astronomical tide adds a deterministic harmonic sea-level offset
    $y_{\text{tide}}(t) = A_{M2} \cos(\omega_{M2} t + \phi_{M2}) + A_{S2} \cos(\omega_{S2} t + \phi_{S2})$
    (periods $12.42\text{ h}$ and $12.00\text{ h}$, tidal range $\pm 1.5\text{–}3.0\text{ m}$), exposing slipways,
    sandbars and moorings over the day!
  - Regional currents $\mathbf{v}_{\text{curr}}(x, z, t)$ combine geostrophic coastal drift with tidal channel currents
    ($\propto \dot{y}_{\text{tide}}$ in estuaries and straits), sampled from the 500 m world grid.

---

## 2. Rivers, lakes, surface water and puddles (terrain handover)

### 2.1 Inland water bodies

- **Lakes & reservoirs:** Stored as indexed basin polygons (`LakeDef`: bounding box, exact water-surface elevation
  $y_{\text{lake}}$, optional wind-driven short-fetch Band 1 ripples, zero mean current).
- **Ice on a lake (as built 2026-12-22, `decisions.md` §931 to §934):** `kn_weather_surface::LakeIce` grows and thaws it (Stefan, with the snow on
  it and the slush under that); `kn_weather_surface::bearing` says what it bears as a plate on water, cracks, breaks and the speed at
  which a vehicle's own wave breaks it; `kn_couple_air_water::IceSheet` puts it under wheels and breaks it into floes that float.
- **Rivers & streams:** Represented as directed spline reaches from the world's hydrology pipeline (`PLAN.md` §7,
  §20.6), carrying per-station bank width $W(s)$, bed elevation $y_{\text{bed}}(s)$, surface elevation $y_w(s)$, and
  cross-section mean velocity from **Manning's open-channel equation** (Chow 1959; White 2011 §10.4):
  ```text
  v_river = (1 / n_M) · R_h^(2/3) · S_0^(1/2)
  ```
  with lateral bank-drag velocity profile $v(y_{\text{lat}}) = v_{\text{max}} (1 - (2 y_{\text{lat}} / W)^4)$ (faster
  in the centre, slower near banks and eddies) and rapids roughness $n_M \in [0.025, 0.060]$.
- **Rivers that reroute** (pre-validation 2026-12-12). A river reach crossing an active run-off region (§2.4) is handed
  to the run-off grid locally: discharge `Q(t)` in at the upstream edge, out at the lowest outlet. When the outflow
  leaves by a different edge than the reach's downstream path (a player's dam or cut), the reach is **re-traced on the
  macro DEM** from that outlet and re-baked locally. The re-trace is a Phase-4 world feature; the solver supports it
  from the start.
- **What runs onto a site from above it** (as built 2026-12-23, `kn_couple_terrain::Drainage`, decision §1197): the ground
  within 256 m sends its rain down its steepest sides to the site's edge, late by its own time of concentration, and a river
  or a ditch hands over its flow where it crosses.

### 2.2 Surface water and puddles (resolving `terrain.md` §10.2 Open Question 3)

[`terrain.md` §10.2](terrain.md#102-open-questions) asked who owns per-cell surface water (`water_depth_mm`) for mud
saturation, puddles, and hydroplaning. **Clean ownership split:**
- **`kn-terrain`** retains **soil moisture** (`moisture_frost` volumetric saturation $S_r$) and thin **road/soil film
  puddles** (`puddle_depth_mm: u8` up to `255 mm` in fine patches, driven by rainfall excess over Green–Ampt infiltration
  $K_{\text{sat}}$ — tiny 1 KiB/patch, zero extra allocation when dry) so tyres (`kn-tyre` Horne hydroplaning) and soil
  softening work standalone in Phase 1c/1d without depending on `kn-water-surface`.
- **`kn-water-surface`** owns all **free-surface water bodies** (ocean, estuaries, lakes, rivers, and dynamic storm
  flood plains) and exposes a unified read-only `sample_water(&WaterQuery) -> WaterSample` that merges:
  1. Ocean (with tides, currents, shoaling, Kelvin wakes);
  2. River / lake reach elevation & current;
  3. Terrain puddle depth (read via a thin read-only callback/slice from `kn-terrain` where no open body exists).
- **Feedback to terrain:** Every `1 Hz` moisture tick, `kn-terrain` queries `WaterSample.surface_y` for active shoreline
  and riverbed fine patches; any cell below `surface_y` saturates ($S_r \to 1.0$) and switches its unit weight to
  buoyant $\gamma' = \gamma_{\text{sat}} - \gamma_w$ (wet beach sand, soft riverbeds, flooded trenches!).
  *As built (decision §666):* `kn_couple_terrain::soak` lays the still water (`Water::still`: tide and set-up, no waves) over
  every made patch once a second through `Terrain::flood`. Covered ground is saturated and bears by $\gamma'$ and its wet strength,
  and `PatchSample::water_depth` holds the depth.
- **On active fine patches the water depth is `kn-water-surface`'s** (§2.4): the run-off solver owns it there, and the
  terrain's `u8` puddle becomes a cache for tyres. Water deeper than the puddle's 255 mm in dug ground is a **level
  pool** (§2.4), which lifts the cap for trenches and pits (`terrain.md` §10.2 Q3).

### 2.3 `WaterQuery` and `WaterSample` API

```rust
#[derive(Clone, Copy, Debug)]
pub struct WaterSample {
    pub surface_y: Meters,                // exact water free-surface elevation at (x, z)
    pub depth: Meters,                    // water column depth (surface_y - seabed_y); <= 0 if dry
    pub normal: DVec3,                    // unit upward surface normal
    pub velocity: DVec3,                  // total fluid velocity (wave orbital + current + river + wake)
    pub lift: f64,                        // vertical parcel acceleration ∂²η/∂t² (Froude–Krylov), m/s²
    pub density: KilogramsPerCubicMeter,  // 1025.0 seawater, 999.0 freshwater (temperature/salinity)
    pub kind: WaterKind,                  // Dry | Puddle | River | Lake | Ocean
}
```
As built (decision §727): the tide's stream in an estuary or strait is `Inlet`'s, its basin's area times `ẏ_tide` over its mouth. Since §1323 the air and water lab's chart of a coast holds one for its bay's mouth, 1 km wide with 33.25 km² behind it, which runs 2.27 m/s in midstream on springs and goes slack at the turn of the tide.

As built (decision §260): `sample_water(&Water, &WaterQuery, now)`, with the region's lakes, reaches, tide, current
and ocean frame borrowed in `Water` and the ground and the terrain's puddle filled by the caller in `WaterQuery`.
Precedence is lake, river, sea (where the tide's mean level is above the ground), puddle, dry. Only the vertical
acceleration is carried, as §1.2's seven transforms a band give it; the horizontal one is the surface's slope times `−g` in any depth
(`ω² coth kh = g k`), which a hull reads off its own hydrostatic sum (§841).

### 2.4 Run-time surface water and erosion (`runoff/`)

Players expect rain to carve creeks through dug ground and rivers to reroute when dammed or cut (player expectations
from public reviews). The first design had only weather's 1 Hz one-step downhill redistribution of puddles, river
splines that cannot move, and erosion in the world bake. The pre-validation prototyped run-time run-off with erosion
(`prevalidate-air-water-weather.md` §6, p3): on a 64 × 64 patch at 0.125 m it conserved water and soil exactly and was
bit-identical between repeats.
1. **Ownership.** A `runoff/` feature in `kn-water-surface`: pure arrays, foundation-only. It is driven by
   `kn-couple-terrain`, which passes bed heights and soil kinds in and commits erosion and deposition as ledger
   transfers through the existing `PatchCommit` path (`terrain.md` §3.8). Weather passes rain and evaporation.
2. **The grid is the terrain's 0.125 m.** Erosion is resolution-sensitive: in the prototype the incision in a dug
   trench under 5 minutes of 20 L/s run-on was 11.6 cm at 0.125 m, 8.2 cm at 0.25 m and **2.1 cm at 0.5 m** (5× too
   shallow). Flow is solved only on **flowing cells** (depth over about 1 mm, plus a one-cell halo); other wet cells
   keep a film for tyres and evaporation.
3. **The water:** local-inertial shallow water with semi-implicit Manning friction (Bates, Horritt & Fewtrell 2010; de
   Almeida et al. 2012) with a **Froude limiter, `Fr ≤ 1`**: the local-inertial form is invalid for supercritical flow
   (de Almeida & Bates 2013), which steep cut faces produce, and without the limiter the prototype's 99th-percentile
   Froude number was 42. If supercritical fidelity matters later (spillways, overtopped berms), a positivity-preserving,
   well-balanced central-upwind scheme (Kurganov & Petrova 2007) costs about 2–4× more.
4. **The rate:** 30 Hz, with deterministic CFL substeps chosen from the largest flowing depth (a max is
   order-independent), which only the rows round that water take (`decisions.md` §1554). The Courant number at 0.125 m was 0.24 at 60 Hz and 0.48 at 30 Hz; at 10 Hz it was 2.67 and the
   outflow came out 40 % wrong although mass was exact: conserving is not the same as stable. **Ponds deeper than about
   0.3 m become level pools**: one surface level per basin from its volume (the heightfield's hypsometry), a volume
   ledger, spill points and seepage (Darcy/Dupuit through the walls at the soil's `K_sat`), like `LakeDef`, so a
   flooded pit does not drive the CFL limit up. A pool returns to the solver when its spill point overtops. A pool
   exposes a fluid port that a placed pump's suction hose draws from (`kn-net-fluid`).
5. **The soil:** WEPP rill detachment `K_r (τ − τ_c)(1 − G/T_c)`, transport capacity `k_t τ^1.5` and settling
   deposition (Nearing et al. 1989; Flanagan & Nearing 1995), with bed shear from Manning; `K_r` and `τ_c` per soil kind
   from the WEPP database, scaled by moisture, frost and compaction from the terrain state. The suspended load carries
   its soil kinds in the terrain's ledger units (40 µm, remainders carried); undercut banks slump through the terrain's
   relaxation and Culmann caving with the wet repose angle, which turns an incision into a creek with walls.
6. **The boundaries:** macro-tile routing (D8 flow accumulation and the catchment's Nash hydrograph,
   `weather-precip.md`) delivers run-on at the active region's edges, and outflow returns to it.
7. **The budget** (estimate): about 40–100 ns a flowing cell a step (NumPy measured 115–150 ns vectorised). The active
   region is about 50 × 50 m around active digs and the player: with 10 % of cells flowing at 30 Hz, 0.32–0.8 P-ms a
   frame, **0.08–0.20 ms of wall time at 4.0 P-units** before the CFL substeps of item 4, which the worst column
   counts. Every cell of a 100 × 100 m area at 60 Hz would be 6–16 ms, so sparsity and the active region are
   requirements. Its row in `consistency.md` §3.1 is **surface water and erosion, 0.20 ms average, 0.35 ms worst**
   (rebalanced 2026-12-12); run-off runs only at active patches, at 30 Hz, and the active area is the lever if it
   grows. Elsewhere only macro routing runs, dormant when dry (an hour
   after rain stops, unless pools spill).
8. **Time skips:** real-time replay of hours of rain is too costly. A skip runs the macro routing, sets pool levels by
   volume balance and heals ruts (`terrain.md` §2.5), and **carves no new creeks**: no new incision during skips.
   Accepted by the parent agent under the owner's delegation, 2026-12-12 (`docs/fidelity.md`, accepted additions;
   `terrain.md` §10.2 Q7). Erosion on active sites at a morphological acceleration factor (Roelvink 2006), with a stated
   tolerance, stays the method if carving during skips is ever wanted.
9. **Determinism:** the state is integer (water and soil in fixed units with carried remainders), each face's flux
   depends only on its two cells, and each cell sums its four faces in a fixed order, so row bands are
   thread-invariant. The Rust test still runs 1 against 10 threads (RO-6).

**As built (decision §544).** `kn_water_surface::runoff::Runoff` on arrays, driven by `kn_couple_terrain::Drainage` over a
52 m site that follows the player. It departs from the items above in four ways: item 3's water is the full
shallow-water equations (HLL, Chen & Noelle 2017, Heun), since a rill is supercritical and the Froude limit would set the
shear that cuts it; item 4's level pools are not needed, since the solver holds a pit level; item 1's transfers are calls on
the terrain between two steps, not `PatchCommit`s; and `K_r` and `τ_c` go by how settled the ground is and by thaw, as WEPP has them (§842). Item 6's
run-on and item 4's seepage and pump port wait for the macro routing. Raindrops loosen soil too, by WEPP's interrill
rate (decision §567).

### 2.5 Scour at bridge piers

The water a pier stops dives down its nose and digs a hole at its foot, deepest there, that a flood can take under the pier's footing (decisions §992, §993).
`kn_water_surface::Hole` grows by HEC-18's depth and Melville and Chiew's time, and `kn_couple_terrain::Spread` stands on what ground is left.
`kn_water_surface::riprap` is the stone laid round a pier against that hole, to HEC-23's Design Guideline 11: the size Isbash's form asks
for, two pier widths out and three stones thick, and the three published ways such an apron fails (decision §1150).
Lab bench 5's third station has an old bridge, a deep-founded one and one with stone round its pier in the same flood. Driftwood that
lodges at the deep one's pier (`Raft`, decisions §1063) makes it wider to the river, and its hole deeper.

---

## 3. Buoyancy, hydrostatics and Froude–Krylov forces

### 3.1 Submerged-volume method comparison

Plan §16.3 requires a boat's buoyancy and stability to come strictly from its drawn hull shape (never typed-in float
points), while §17.1a requires simulating **100 boats in a storm** and a **100,000-part ship** inside 8 ms/frame.

| Method | Exactness on arbitrary hulls | Cost per 500-tri hull (1 step) | Memory per hull | Sharp wave response | Verdict |
| --- | --- | --- | --- | --- | --- |
| **A. Uniform 3D buoyancy voxel grid** | Stair-stepped ($\pm 3\text{–}8\,\%$ volume error on curved hulls; waterline jitter on gentle roll) | `~25–60 µs` (2k–8k voxels) | `128–512 KB` | Coarse per-voxel | Rejected for hulls |
| **B. Exact waterline triangle clipping (closed mesh)** | **Machine-exact** ($< 10^{-12}$ on flat plane) volume $V_{\text{sub}}$ and centroid $\mathbf{x}_B$ via divergence theorem | `~12–28 µs` (128–256 proxy tris) | `~12 KB` | Exact per-triangle wave height | **Chosen for hull shells & panels** |
| **C. Analytic primitives (sphere/box/cyl)** | Exact closed-form for barrels, floats, wheels, submerged parts | `~0.15–0.4 µs` | `0 B` extra | Exact against local plane | **Chosen for primitive parts** |

**Chosen: Hybrid B + C (`HydroMesh` + analytic primitives):**
- Watertight hull shells (body-designer hulls, tanks, closed compartments, pontoons) compile at build/re-split time into
  a closed watertight `HydroMesh` decimated to **64–256 triangles** (preserving total enclosed volume $V$ and
  centre-of-volume within `< 0.2%` via Garland–Heckbert volume-preserving simplification). For a **100,000-part ship**,
  welded hull plates merge into **one** rigid body's watertight outer envelope (`≤ 512` triangles) plus per-compartment
  interior meshes — decoupling hydrodynamic cost completely from part count!
- Individual non-hull parts (wheels, beams, engine blocks, broken debris floating or sinking by their real density,
  plan §17.6a) use analytic primitive clipping (`Shape::Box`, `Sphere`, `Cylinder`, `Capsule`).

### 3.2 Exact triangle-clipping hydrostatic + Froude–Krylov integration

For each triangle $(\mathbf{v}_0, \mathbf{v}_1, \mathbf{v}_2)$ of a closed outward-oriented `HydroMesh`:
1. Evaluate signed submergence $d_k = y_w(\mathbf{v}_{k,xz}) - v_{k,y}$ at each vertex (evaluating `WaterSample` once
   per vertex; for hulls $< 20\text{ m}$ in swell, a local quadratic surface fit over 9 hull probes evaluates $y_w$ at
   each vertex in 3 ns!). **Kelvin wakes and wave sampling are always at the 9 probes, never per vertex** (pre-validation
   2026-12-12): wake sampling at 9 probes × 20–150 nearby wake nodes is 0.9–16 µs a hull a step, 7× more if all 66
   vertices sample, in crowded storms.
   Estimated hull cost (pre-validation): 2.8–9.6 µs a step for 128 triangles at 60 % wetted (about 50–140 operations a
   wetted triangle plus 3 water samples; `A n̂ = ½ (e₁ × e₂)` needs no square root), 11–39 µs for 512. The clipping
   was exact in the prototype (draft 0.975610 m on 12 and 192 triangles, righting moment equal to the wall-sided closed
   form to 4e-7 at 1–20° of heel).
2. **Clip against $d = 0$:**
   - All $d_k \le 0$: skip (above water).
   - Mixed signs: clip triangle linearly along edges where $d = 0$ into 1 or 2 submerged sub-triangles (and record the
     waterline edge segment to form the horizontal waterplane cap if using divergence theorem, **or** directly integrate
     hydrostatic gauge pressure $p = \rho_w g d$ over each submerged sub-triangle!).
3. **Direct surface pressure integral (exact on curved waves, zero cap needed!):**
   By Gauss's theorem on any closed surface, integrating hydrostatic pressure $-p \hat{\mathbf{n}}\,dA$ over only the
   submerged wetted triangles gives **exact** Archimedes buoyancy $\mathbf{F}_B = \rho_w g V_{\text{sub}} \hat{\mathbf{y}}$
   and exact metacentric righting torque $\mathbf{M}_B = \int_{S_{\text{wet}}} (\mathbf{x} - \mathbf{x}_{\text{cg}}) \times (-p \hat{\mathbf{n}})\,dA$:
   - On each submerged sub-triangle of area $A_t$, outward normal $\hat{\mathbf{n}}_t$, vertex depths $(d_0, d_1, d_2)$:
     - Exact linear-pressure force: $\mathbf{F}_{p,t} = -\rho_w g A_t \frac{d_0 + d_1 + d_2}{3} \hat{\mathbf{n}}_t$.
     - Exact centre of pressure (exact quadratic quadrature over triangle, zero approximation!):
       ```text
       x_cp = ( (2 d_0 + d_1 + d_2) v_0 + (d_0 + 2 d_1 + d_2) v_1 + (d_0 + d_1 + 2 d_2) v_2 )
              / (4 · (d_0 + d_1 + d_2))
       ```
   - **Why direct pressure integration wins:** It handles **arbitrary curved, steep ocean waves** directly (no planar
     waterline assumption!), automatically produces **metacentric stability** ($GM = KB + BM - KG$) and realistic
     capsizing without any upright-spring cheat, and simultaneously computes the exact wetted area $S_w = \sum A_t$ and
     hydrodynamic drag/slamming per wetted triangle in one single pass!
4. **Froude–Krylov wave excitation force:**
   Beneath a moving wave, fluid parcels accelerate at $\mathbf{a}_f = (\dot{u}_w, \ddot{\eta}, \dot{w}_w)$ (from Band 0/1
   IFFT), creating a dynamic pressure gradient $\nabla p_{\text{dyn}} = -\rho_w \mathbf{a}_f$ (Newman 1977 ch. 6;
   Fossen 2011 ch. 8). Multiplying the submerged volume $V_{\text{sub}}$ (computed identically from the signed pyramids
   of the same submerged triangles) by $\rho_w \mathbf{a}_f$ adds the exact Froude–Krylov surge/heave/pitch wave force:
   ```text
   F_FK = ρ_w · V_sub · a_f · exp(-k_eff · z_B)     (Smith effect exponential depth attenuation)
   ```

**As built (decision §285, plan 1.23 part 1).** `kn-hydro`'s `HydroMesh` is the closed outward shell and `wet` clips
it at the surface `y_w(x, z)` given by the caller (one call per vertex for now; the 9-probe quadratic fit is speed
work) and sums the exact linear-pressure force and centre of pressure per wetted sub-triangle. The displaced volume
and its centre are signed tetrahedra on an apex at the surface above the body's origin, so no waterplane cap is built.
Froude–Krylov's wave-acceleration term waits for the coupling part. HYDW-01: the barge's draft and its 5° righting
moment agree with the hand values to 1e-9.

*As built (plan 1.23, part 14, `decisions.md` §315):* `HullBody::load_in` adds `ρ V a e^{−k d}` straight up through the
centre of buoyancy, `a` the water's vertical acceleration sampled under the hull and `k` the ocean's peak wavenumber,
on top of the pressure under the local surface; together they are linear theory's crest force to second order in `kT`.
The horizontal term's fall with depth, the water the hull carries going with the waves and the stream, and the waves' mean over
the hull's probes are §841's, and the waves' change along it, which pitches and yaws it, §1131's: 10 probes, five along by two across
(`kn_couple_air_water` hull/swept.rs).

---

## 4. Added mass, radiation damping, hull drag, planing, slamming and wakes

### 4.1 Frequency-dependent added mass and Cummins radiation damping (plan §17.6a)

A boat accelerating in water drags surrounding water with it (**added mass** $\mathbf{M}_A(\omega)$) and radiates
surface waves (**radiation damping** $\mathbf{B}(\omega)$). In heave and pitch, $m_{A,\text{heave}}$ frequently
**exceeds the hull's own dry mass** ($1.0\text{–}2.5 \times m_{\text{hull}}$)! Applying $-\mathbf{M}_A \dot{\mathbf{v}}$
as an explicit force is unconditionally unstable whenever $m_A > m_{\text{hull}}$!

**Solution: Infinite-frequency implicit inertia + Cummins state-space radiation memory (Cummins 1962; Perez & Fossen
2008; Fossen 2011 §5.1):**

```text
(M_RB + M_A(∞)) · ν̇ + C_A(ν) · ν + ∫[0..t] K(t - τ) · ν(τ) dτ + D(ν) · ν + g(η) = τ_ext
```

1. **Infinite-frequency added mass $\mathbf{M}_A(\infty)$ (scaled by instantaneous submergence fraction $f_{\text{sub}}$):**
   Estimated automatically at hull compile time via **strip theory / Lewis-form cross-sections** (Salvesen, Tuck &
   Faltinsen 1970; Newman 1977 §7.7): slicing the hull into $10$ longitudinal stations of beam $B_s$, draft $T_s$, and
   section area $A_s$ yields exact 2D sectional heave/sway/roll added mass ($a_{33} = C_v \frac{\pi}{8}\rho B_s^2$,
   $a_{22} = C_h \frac{\pi}{2}\rho T_s^2$), integrated along $x$ to build the $6 \times 6$ symmetric positive-definite
   $\mathbf{M}_A(\infty)$ (diagonal + surge–heave / sway–roll / heave–pitch off-diagonals).
   - **Implicit stability in `kn-physics`:** Passed via the physics-agnostic `AddedInertia` hook (`air-water.md` §2.2),
     which adds $\mathbf{M}_A(\infty)$ directly into the body's spatial inertia $\mathbf{I}^A$ inside Featherstone's
     articulated-body pass! Unconditionally stable at any added-mass ratio ($10\times m_{\text{hull}}$ stays rock-solid
     at 240 Hz!), and includes the Munk destabilising moment $\mathbf{C}_A(\boldsymbol{\nu})\boldsymbol{\nu}$.
2. **Frequency-dependent memory $\boldsymbol{\mu}(t) = \int_0^t \mathbf{K}(t-\tau)\boldsymbol{\nu}(\tau)\,d\tau$:**
   Replaced per DOF (heave, roll, pitch, sway) by a **2nd-order companion state-space filter** (Perez & Fossen 2008,
   *Modeling, Identification and Control* 29(4)):
   ```text
   ż_k = A_k · z_k + B_k · ν_k,      μ_k = C_k · z_k     (2 states per DOF → 8 f64s = 64 B per hull!)
   ```
   whose frequency response $\hat{K}(j\omega) = B(\omega) + j\omega (A(\omega) - A(\infty))$ matches strip-theory
   wave radiation damping peaking near the hull's natural heave/roll frequency $\omega_n = \sqrt{g / T}$ and vanishing
   at $\omega \to 0$ and $\omega \to \infty$ (preventing unrealistically over-damped static trim while accurately
   damping wave-excited heave and roll!).

**As built (decision §286, plan 1.23 part 2).** `kn-couple-air-water`'s `HullBody` applies the shell's pressure read
at the step's midpoint pose (the physics advances poses by the trapezoid rule, and a restoring force read at the start
pumps energy in) and sets the added inertia given at the floating draft, held whole while half the floating volume is
wetted and faded to nothing as the hull leaves the water. The strip-theory estimate from the hull's sections and the
Cummins memory come next. HYDW-03: heave period within 0.07 %, swing held.

*As built (plan 1.23, part 12, `decisions.md` §299):* `kn-hydro::strip` gives `M_A(∞)` from 10 stations of the
upright shell, each section's beam, draft and area sliced from its triangles and fitted with Lewis's closed form; heave,
sway, pitch, yaw and their couplings, with surge, roll and sway–roll left at nothing. `HullBody::estimated` sets it.
HYDW-03's box gets 11 484 kg against the 12 t typed in, and bobs at its own period within 3 %.
Surge and roll with its sway coupling came later (`decisions.md` §564): roll on the same Lewis form, its surface a
wall as in sway, and surge as Lamb's prolate spheroid of the hull's length and volume. The waves sway, yaw and roll make came with
§1130, solved on the same Lewis forms; the body carries the quick added mass and the filters bring in the rest.

*As built (decision §562):* as a hull goes under, the water its added inertia newly stands for is set moving out of the
hull's own momentum (von Kármán 1929), so a light plate dropped flat stops at the surface (HYDW-11).

*As built (plan 1.23, part 15, `decisions.md` §316):* `kn-hydro::radiation` takes each section's heave damping from its
waves' energy flux with Jensen, Mansour and Olsen's closed-form wave amplitude, sums it over the stations for heave and
pitch, and fits each curve's filter by its area (Ogilvie's `K(0)`) and its peak. `HullBody::estimated` steps both
filters by the trapezoid rule on the body's own heave speed and pitch rate. HYDW-03's box then bobs at 2.5646 s and
loses 46 % a swing, the roots of its filtered equation within 3 %. Sway, roll and the heave–pitch cross term wait.

*As built (`decisions.md` §505):* a hull under way also leaves the water its transom's section set moving behind, `−U a w`
on its trailing end (Salvesen, Tuck and Faltinsen 1970), against the Munk moment that Kirchhoff's equations give a body the
water closes behind: without it a 10 m boat stood on its nose past 6 m/s.

### 4.2 Hull resistance: ITTC 1957 friction, wave-making, squat and spray drag

1. **ITTC 1957 model-ship correlation friction line (ITTC 1957; Molland, Turnock & Hudson 2017 §4.3):**
   With wetted length $L_{WL}$, hull speed $V$, and seawater kinematic viscosity $\nu_w(T)$:
   ```text
   Re = max(V · L_WL / ν_w, 1e4)
   C_F = 0.075 / (log10(Re) - 2.0)²
   R_V = (1 + k) · ½ · ρ_w · V² · S_w · (C_F + ΔC_F,rough)
   ```
   where form factor $(1 + k) \in [1.05, 1.35]$ derives from hull slenderness $L / \nabla^{1/3}$ and block coefficient
   $C_B$ (Holtrop & Mennen 1982, eq. 6), and hull fouling/bio-growth raises $\Delta C_{F,\text{rough}}$ over career
   wear (`PLAN.md` §5.3b).
2. **Wave-making (residuary) resistance $R_W(Fn)$:**
   Driven by hull Froude number $Fn = V / \sqrt{g L_{WL}}$ (Holtrop & Mennen 1982; Molland et al. 2017 ch. 10):
   - Displacement regime ($Fn < 0.40$): steep wave-making hump approaching **hull speed** ($Fn \approx 0.40$):
     $C_W(Fn) = c_1 c_2 c_5 \exp\bigl(m_1 Fn^{-0.9} + m_4 \cos(\lambda Fn^{-2})\bigr)$ scaled by prismatic/block
     coefficients extracted from the hull mesh.
   - Semi-displacement / planing transition ($Fn > 0.45$): wave resistance peaks near $Fn \approx 0.48\text{–}0.55$
     ("getting over the hump") and drops as hydrodynamic planing lift reduces displaced volume $\nabla$!
3. **Shallow-water squat & resistance increase (plan §17.6a):**
   When depth Froude number $Fn_h = V / \sqrt{g h}$ approaches $0.6\text{–}1.0$ ($h / T < 4$), **Lackenby (1963)** /
   **Tuck (1966)** shallow-water blockage increases effective backflow speed $\Delta V / V$ (creating real hull sinkage
   **squat** that can ground a fast vessel in shallow channels!) and raises $R_W$ sharply near the critical speed
   $V_{\text{crit}} = \sqrt{g h}$.
   *As built (`decisions.md` §665):* `kn_hydro::squat`, from the hull's own sections: Tuck's integral below the critical
   speed and its supersonic counterpart above, `|1 − F²|` held to a tenth, and Lackenby's speed loss on the resistance. A
   hull reads its depth from `Swell::depth`.
4. **Cross-flow & viscous drag on submerged panels/keels:**
   Each submerged triangle also computes normal quadratic form drag $F_n = \frac{1}{2}\rho_w A_t C_{Dn} (\mathbf{v}_{\text{rel}} \cdot \hat{\mathbf{n}}_t)|\mathbf{v}_{\text{rel}} \cdot \hat{\mathbf{n}}_t|$ (providing natural yaw damping,
   roll bilge-keel damping, and drift resistance).

**As built (decision §288, plan 1.23 part 3).** `kn-hydro`'s `resist` takes a `Hull` of principal particulars
(waterline length, beam, draft, volume, wetted surface, `C_P`, `C_M`, `C_WP`, `lcb`, transom area) and a `Water`
(density, dynamic viscosity `μ = ρν`, gravity). `friction_line` is item 1's ITTC line and `viscous` its `R_V`, with the
form factor and roughness allowance passed in. `form_factor` and `wave_making` are Holtrop & Mennen's 1982
regression for `1 + k₁` and item 2's `R_W` in the displacement regime, with no bulbous bow (`c₂ = 1`) and the
paper's piecewise coefficients for slender and full hulls. Above `Fn` 0.55 Holtrop's 1984 fit to fast hulls
takes over, straight between the two (decision §577); the 1982 one climbs without end there. Measuring the particulars from the wetted shell is the next part. Item 3, squat, is decision §665; item 4
is `kn_hydro::drag` (decision §577): 1.17 over each face and its back, and the ITTC line along it, taken implicitly.

**As built (decision §289, plan 1.23 part 4).** `resist::measure` reads a `Hull` from the shell itself, clipped
at the surface as for its pressure, given the direction of travel. `L` and `B` come from the waterline's extents, `T`
from the deepest wetted point, `A_WP` from the area the waterline encloses, and `A_M` from the wetted shell's cut at
mid-length. `lcb` comes from the centre of buoyancy, and the transom from the wetted area facing within 45° of aft.
A box and a V-section prism give their hand values to 10⁻⁹.
`Fouling` is a hull's bottom, from fresh paint to a crust of barnacles, and `rough` its `ΔC_F` (§720).

### 4.3 Planing hydrodynamics, spray drag and wave slamming

1. **Planing lift & dynamic trim (Savitsky 1964; Morabito 2014):**
   For hulls exceeding speed coefficient $C_V = V / \sqrt{g B} > 1.0$ with positive local trim $\tau > 0$ and bottom
   deadrise angle $\beta$ (extracted automatically from bottom-panel normals of `HydroMesh`), hydrodynamic planing
   lift on wetted bottom panels follows Savitsky's validated lift equation:
   ```text
   C_L0 = τ^1.1 · (0.0120 · λ_w^0.5 + 0.0055 · λ_w^2.5 / C_V²)     (τ in degrees, λ_w = L_m / B)
   C_Lβ = C_L0 - 0.0065 · β · C_L0^0.6                              (deadrise reduction)
   F_planing = ½ · ρ_w · V² · B² · C_Lβ
   ```
   applied at Savitsky's centre of pressure $l_p = L_m \bigl(0.75 - \frac{1}{5.21 C_V^2 / \lambda_w^2 + 2.39}\bigr)$.
   As speed climbs, dynamic lift raises the hull out of the water, reducing wetted area $S_w$ and displaced volume —
   allowing fast planing boats to break past hull speed and even **porpoise** if CoG is placed too far aft!
2. **Whisker-spray drag (plan §17.6a; Savitsky, DeLorme & Datla 2007):**
   At planing speeds, the spray sheet ahead of the stagnation line adds tangential whisker-spray area $\Delta\lambda_s$
   and drag $R_{\text{spray}} = \frac{1}{2}\rho_w V^2 S_{\text{spray}} C_F$, while emitting the exact spray volume rate
   and direction to the renderer's spray/foam emitter!
3. **Wave slamming (von Kármán 1929 / Wagner 1932; Faltinsen 2005 ch. 9):**
   Whenever a hull bottom panel transitions from dry ($d_{\text{prev}} \le 0$) to wet ($d_{\text{now}} > 0$) with inward
   relative impact velocity $v_n = -\mathbf{v}_{\text{rel}} \cdot \hat{\mathbf{n}}_t > v_{\text{slam,min}}$:
   ```text
   p_slam = ½ · ρ_w · C_s(β) · v_n²,    with Wagner factor C_s(β) = min(C_s,max, π² / (4 tan² β))
   ```
   (clamped at $C_{s,\max} = 40$ for flat bottoms $\beta \to 0$ due to air-cushion compressibility, Faltinsen 2005 §9.3).
   The resulting impulse applies to the hull via `kn-physics` AND feeds local slamming pressure directly into
   `kn-structure` plate bending stress — so launching a flat-bottomed skiff off a 4 m storm wave can genuinely crack its
   hull plates, while a deep-V hull ($\beta = 22^\circ$) slices cleanly!

**As built (decision §290, plan 1.23 part 5).** `kn-hydro`'s `planing` gives item 1's Savitsky equations for a
prismatic bottom (`Planing`: chine beam and deadrise): `lift_coefficient`, `pressure_centre` and `bottom_speed`, and
`equilibrium`, the running trim, wetted length and resistance of a hull whose weight, thrust and friction pass through
its centre of gravity. The bottom friction uses §4.2's ITTC line at the mean bottom speed. A free
hull runs on them (`HullBody::planing`, decision §577), `β` and `B` read from its shell and `τ` and `λ` from where it
stands, with item 2's drag (`planing::spray`); the spray's volume is not given out yet.

**As built (decision §291, plan 1.23 part 6).** `kn-hydro`'s `slam` gives item 3's pressure with Wagner's factor
taken at the panel's deadrise and its speed down through the surface. In place of the clamp at `C_s,max = 40`, the
deadrise is floored at 4° (`C_s ≈ 505`): a clamp at 40 would act from 13.9° down and cut HYDW-06's 10° case in half.
`Slamming` keeps each triangle's wetness from the last step and reports every downward-facing triangle that has just
entered the water, moving down faster than a threshold, with its pressure, deadrise, area, centre and normal. The
hull's impulse is its added inertia coming in (§562); `Fascia::slammed` bows the plates between their frames by the
mean over the wetted width (decision §577).

### 4.4 Kelvin wakes acting on other boats (plan §17.6a)

To let boats genuinely rock and surf each other's wakes without a 128 km 2D shallow-water PDE grid:
- Every moving vessel with $V > 1.0\text{ m/s}$ emits a deterministic ring buffer of **`32` Kelvin wave-packet nodes**
  (spawned every $0.5\text{ s}$ along its track, `48 B` per node, decaying over $16\text{ s}$).
- Each node represents the transverse + divergent Kelvin wave arms within the $\pm 19.47^\circ$ ($\arcsin(1/3)$) cusp
  wedge (Newman 1977 §6.19; Havelock 1908), with amplitude proportional to wave-making drag $\sqrt{R_W / (\rho_w g B)}$
  and spreading decay $r^{-1/2}$ (cusp $r^{-1/3}$).
- `sample_water` queries a deterministic spatial grid of active wake segments within $80\text{ m}$ of the query point
  and sums $(\Delta\eta_{\text{wake}}, \Delta\mathbf{v}_{\text{wake}})$ into `WaterSample` (excluding the boat's own
  wake), in ID order after the spatial query — and passes the exact same buffer to the GPU water shader so the drawn
  Kelvin V-wake matches the physical wake! A hull samples wakes at its **9 probes only**, never per vertex (§3.2).

> **As built (plan 1.23, part 10, `decisions.md` §297).** `kn-hydro::wake` gives each node Kelvin's construction: a
> Gaussian packet on the circle `d = ½ U τ cos θ` with `k = g/(U cos θ)²`, moving at the group speed with its crests
> at the phase speed. Every such circle touches the `arcsin(1/3)` lines, so the packets crowd there and the cusp comes
> out of the sum (19.65° in HYDW-09). The spatial grid of segments and the shader buffer are still to come.

---

## 5. Marine propulsion and steering

### 5.1 Marine propellers (Wageningen B-series / BEMT, cavitation & ventilation)

Every `propeller_marine` (diameter $D$, pitch-diameter ratio $P/D$, blade count $Z \in \{3, 4, 5\}$, expanded blade-area
ratio $A_E / A_0$, optional Kort nozzle duct) computes thrust $T$ and shaft torque $Q$ at 240 Hz from the **Wageningen
B-series** open-water polynomials (Bernitsas, Ray & Kinley 1981; Carlton, *Marine Propellers and Propulsion*, 4th ed.,
2018, ch. 6) extended across all **four quadrants** ($J \in (-\infty, +\infty)$, $\beta = \text{atan2}(V_A, 0.7 \pi n D)$
Fourier coefficients per Lammeren et al. 1969):

```text
V_A = (1 - w) · V_local,     J = V_A / (n · D)
T_0 = ρ_w · n · |n| · D⁴ · K_T(J, P/D, A_E/A_0, Z)
Q_0 = ρ_w · n · |n| · D⁵ · K_Q(J, P/D, A_E/A_0, Z)
T_eff = (1 - t) · T_0 · η_cav · η_vent · k_duct
```

- **Wake fraction $w$ & thrust deduction $t$:** Estimated from hull block coefficient $C_B$ and propeller-to-hull
  proximity ($w \approx 0.05$ for clean outboards up to $0.25$ for full-bodied workboats; $t \approx 0.6 w$).
- **Cavitation breakdown (plan §17.6a; Burrill 1943; Carlton 2018 ch. 9):**
  Local cavitation number at $0.7 R$:
  ```text
  σ_0.7 = (p_atm + ρ_w g h_sub - p_vap(T_w)) / (½ · ρ_w · (V_A² + (0.7 π n D)²))
  ```
  Comparing thrust loading coefficient $\tau_c = T_0 / (\frac{1}{2}\rho_w A_p V_{0.7}^2)$ against Burrill's 5% / 10%
  back-cavitation limit $\tau_{c,\text{lim}}(\sigma_{0.7})$ reduces thrust and torque smoothly via
  $\eta_{\text{cav}} \in [0.35, 1.0]$, emits cavitation bubble noise to the sound engine, and accelerates blade erosion!
- **Surface ventilation (broaching, plan §17.6a):**
  When hub submergence $h_{\text{sub}} < 0.75 D$ (or waves expose the upper disc), air draws down the blades:
  $\eta_{\text{vent}}$ scales smoothly with submerged disc area fraction minus dynamic air-ingestion drawdown, dropping
  torque sharply so the engine revs freely toward its governor/redline when a boat jumps a wave!
- **Implicit shaft coupling:** Propeller torque $Q$ and $-\partial Q / \partial \Omega$ couple to the real shaft joint
  via `kn_physics::Drive::Torque`.

**As built (decision §292, plan 1.23 part 7).** `kn-hydro`'s `propeller` takes the B-series's 39 `K_T` and 47 `K_Q`
terms as Roddy, Hess and Faller (2006, table A1) tabulate Oosterveld and van Oossanen (1975), at `Rn = 2 × 10⁶`.
They are read from bollard to `J = P/D`, turning ahead. In the other quadrants, and past that advance, the screw is read
from the measured four-quadrant Fourier series of van Lammeren et al. (1969), as the same report's tables B2 to B15 give
them (decision §564): along the pitch at `A_E/A_0` 0.70 plus what the area changes at `P/D` 1.0, joined to the
polynomials over 20° so that neither force jumps. Astern at bollard it gives 75 % of its thrust ahead, held still in the
stream it drags, and driven by the stream it turns its engine. Stalled blades keep what their wake carries at vapour
pressure, `C_D (0) (1 + σ)`. Cavitation reads the back-sheet
extent from Carmichael's fit to Burrill's diagram, as MIT's 2.611 notes give it. Thrust and torque are kept whole to
10 % and fall linearly to 0.35 at 50 %, a chosen shape. The noise and erosion are left to the coupling.

**As built (`decisions.md` §720).** Near the surface a screw keeps Minsaas's share (1983), less what the air it draws down
takes; behind a hull it works in Holtrop's wake and loses his deduction (`kn_hydro::behind`, `HullBody::behind`). A `Screw` is
open or a Ka4-70 in nozzle 19A (`Ducted`), in all four quadrants.

### 5.2 Rudders in propeller slipstream

A `rudder` (`NACA 0012`–`0021` hydrofoil, area $A_R$, aspect ratio $AR_R$) sits inside `kn-aero-surface`'s exact
lifting-surface model with $\rho = \rho_w$, **fed by the accelerated propeller slipstream**, which `kn-couple-air-water` passes from `kn-hydro` as an input (the two rank-11 crates never depend on each other) (Brix 1993; Molland &
Turnock, *Marine Rudders and Control Surfaces*, 2007, ch. 3):

```text
V_slip = V_A · sqrt(1 + C_T),     C_T = T_eff / (½ · ρ_w · (π D² / 4) · max(V_A², 0.01))
```

Weighted by the fraction of rudder area overlapping the slipstream cylinder, this gives real **prop-wash steering
authority at zero boat speed** when bursting throttle forward, authentic rudder stall past $\delta \approx 35^\circ$,
and real hydrodynamic stock torque $M_{\text{stock}}$ fed back to the `rudder`'s `M-BEARING` joint (so a player feels
heavy helm loads or needs a hydraulic helm cylinder on large boats!).

*As built (plan 1.23, part 13, `decisions.md` §303):* the slipstream is `√(V_A² + 2T/(ρ A))` (equal to the line above
with way on, and the bollard wash without), its radius from the disc's flow, taken fully narrowed. `AeroBody::load_in`
puts a wing in jets; a strip feels the jet where its control point is inside, so the area share is the strips' share.
A rudder is an `AeroBody` in the water on its own body, its stock's torque the wing's moment about its joint.

### 5.3 Waterjets and tunnel thrusters

- **Waterjet (`waterjet`, Carlton 2018 ch. 15; ITTC 2005 Waterjet Procedures):**
  - Impeller head–flow curve $H(Q, \omega)$ intersects intake duct + nozzle discharge head
    $H_{\text{sys}} = \frac{v_j^2}{2 g} (1 + \zeta_{\text{noz}}) - \frac{V^2}{2 g}(1 - \zeta_{\text{in}}) + h_{\text{noz}}$,
    solving for jet mass flow $\dot{m} = \rho_w Q$ and exit speed $v_j = Q / A_{\text{noz}}$.
  - Gross jet thrust minus intake momentum drag:
    $\mathbf{F}_{\text{jet}} = \dot{m} \, (v_j \, \hat{\mathbf{d}}_{\text{nozzle}}(\delta_{\text{steer}}, \delta_{\text{bucket}}) - \mathbf{v}_{\text{inlet}})$.
  - **Intake cavitation (plan §17.6a):** Compares available $\text{NPSH}_a = (p_{\text{atm}} + \rho_w g h_{\text{in}} - p_{\text{vap}})/(\rho_w g) + (1 - \zeta_{\text{in}}) V^2/(2g)$ against impeller $\text{NPSH}_r(\omega, Q)$; exceeding it
    chokes flow and drops thrust cleanly. Broaching the intake above water drops $\dot{m} \to 0$ with an instant RPM spike!
  - Dropping the reversing bucket redirects $\hat{\mathbf{d}}_{\text{nozzle}}$ forward/downward for zero-speed station
    keeping and crash stops without shifting gears.
- **Tunnel bow/stern thrusters (`thruster`, Chislett & Björheden 1966):**
  Momentum thrust $T = \rho_w A_{\text{tun}} v_{\text{jet}}^2$ attenuated by forward crossflow
  $\eta_{\text{cross}}(V / v_{\text{jet}}) = 1 / (1 + 2.2 (V / v_{\text{jet}})^{1.6})$ — effective while docking,
  fading naturally past $4\text{–}5\text{ knots}$. *As built (§720):* `kn_hydro::propeller::push_left`,
  `exp(−7 (V / v_jet)²)` forward and `exp(−3 …)` aft (Palmer, Hearn and Stevenson 2009).

---

**As built (decision §292, plan 1.23 part 7).** `kn-hydro`'s `waterjet` gives the jet's momentum thrust
`ρ Q (Q / A_n − V_in)` from the pump's flow, with the reversing bucket. Its `pump` gives that flow, the shaft's torque and
the suction it lacks (§628).

## 6. Flooding compartments and damaged stability

Boats sink by real physics, never a "health bar" (`PLAN.md` §17.6a, `docs/catalogue/marine.md`).

### 6.1 Watertight compartment extraction & real openings

At build/re-split time, `kn-flood` partitions the interior of any closed hull/superstructure into watertight
`Compartment`s bounded by bulkheads and decks (via flood-fill on a coarse internal dual graph of panel faces):
- Every `Compartment` stores its internal volume mesh and, compiled from it at build time, **sounding tables**
  (pre-validation 2026-12-12) giving free-surface level $y_{\text{int}}$, internal water CoM $\mathbf{x}_w$ and
  free-surface inertia $I_{FS}$ against volume, heel and trim, as real ships carry. Looking them up costs about 1–3 µs
  for 24 compartments; bisection with clipping each step would cost 360–1,440 µs, and warm-started Newton 24–144 µs. It
  also stores the current water volume $V_w$, trapped air mass $m_{\text{air}}$, and list of real **openings**:
  - placed doors, hatches and opening windows (effective open area $A_{\text{eff}}$ read live from hinge angle / seal state!);
  - `through_hull` fittings / seacocks (open area when seacock open or hose disconnected / fitting corroded!);
  - **structural breach holes** created dynamically by `kn-structure` impact / slamming / grounding damage (sized by
    force and material, plan §17.6a!).

> **As built (`decisions.md` §576).** `kn_couple_impact::Breaches` gives each opening the area, place and height its torn
> sheet, broken pane, hinged or sliding leaf has now. A barge rammed in the side floods by the tear. A hatch lying flat in
> a deck takes water over its rim (§631).

### 6.2 Orifice flow, trapped air and free-surface capsize

**Flooding is a `kn-net-fluid` network** (pre-validation 2026-12-12): compartments are tanks with capacitance from
their sounding tables, openings and breaches are orifices with the laminar–turbulent regularisation the network
solver already has, and bilge pumps and through-hulls are already in that network. That gives an implicit, conserving
and chatter-free solve on the existing solver, removes a second orifice-flow implementation from `kn-flood`, and keeps
each ship's flooding its own network component (`decisions.md` §16). `kn-flood` keeps geometry, openings, sounding
tables, the free-surface centre of mass and slosh. The first design's explicit Torricelli step at 60 Hz conserved mass
but **reversed the flow every step** once two compartments equalised (21 µm through a door), which flow view and sound
read; if the network is not used, the minimum is the **exact pairwise square-root step**, which equalised the door case
in 2.575 s with no reversal.

At **60 Hz** (every 4th physics step), the laws the network carries:
1. **Torricelli / Bernoulli inflow & outflow** across each opening of area $A_o$ at elevation $z_o$ (discharge
   coefficient $C_d \approx 0.62$ for sharp breaches/hatches, Ruponen 2007):
   - Total head difference: $\Delta H = (y_{\text{out}} + \frac{p_{\text{out}} - p_{\text{atm}}}{\rho_w g}) - (y_{\text{in}} + \frac{p_{\text{in}} - p_{\text{atm}}}{\rho_w g})$.
   - Fully submerged opening: $Q = \text{sign}(\Delta H) \cdot C_d A_o \sqrt{2 g |\Delta H|}$.
   - Partially submerged (weir flow over a hatch coaming or sill): Kindsvater–Carter / rectangular weir
     $Q = \frac{2}{3} C_d b_o \sqrt{2 g} \, h_{\text{crest}}^{3/2}$.
2. **Trapped air pocket:** If a compartment has no vent above $y_{\text{int}}$, rising water compresses the trapped air
   polytropically ($p_{\text{air}} V_{\text{air}}^{n} = \text{const}$), slowing flooding until air escapes through an
   upper vent or bulkhead failure (Ruponen et al. 2013). Slow flooding is **isothermal, `n = 1`**, rising toward 1.4 for
   fast compression; the first design's fixed `n = 1.2` overstated the air's resistance (an unvented hold settled at
   0.148 m against 0.177 m isothermal; both stop flooding at 9.8 kPa of overpressure, as they should).
3. **Free-surface effect & payload coupling:**
   Internal water volume $V_w$ updates the hull rigid body's dynamic payload via `World::set_body_payload` (exact mass
   $\rho_w V_w$, with the momentum exchange $\dot m (v_{in} - v)$ applied as water enters, and the CoM
   $\mathbf{x}_w$ shifted as water pools to the low side on a list/heel). **The shifted centre of mass is the
   free-surface moment** — $\rho g V_w \cdot (I_{FS} \tan\phi / V_w)$ — and works at large angles too; the first
   design's extra term $\rho_w g I_{FS} \sin\phi$ on top counted it twice and made GM **23 % too low** in the test case
   (0.484 m against the true 0.628 m), so it is removed (pre-validation 2026-12-12). Ship practice does the same: the
   IMO 2008 Intact Stability Code, Part B §3.1 (Res. MSC.267(85)), corrects GM and the GZ curve for free surfaces
   once, by the actual moment of fluid transfer or by the tanks' inertia, never both.
   - **Slosh is a resonance, not a lag.** The first design's lag $\tau = 0.4\sqrt{B/g}$ (0.18–0.26 s) misses that real
     first sloshing modes of 2–4 m tanks have periods of 2.4–4.7 s, $\omega_1^2 = (\pi g / B) \tanh(\pi h / B)$
     (Abramson 1966). In the prototype a barge rolling at 4.05 s tilted a 4 m tank's free surface **2.7×** the roll
     angle; the lag gave 0.93×. That resonance is how real flooded ships capsize and how anti-roll tanks work. Each
     compartment's first mode is a **damped oscillator**: a pendulum-equivalent mass with its height and length from
     the tank's geometry and fill (Graham & Rodriguez 1952; Ibrahim 2005), whose position moves the payload CoM.
   - A breach in a wall-sided hull has a constant head: inside and outside levels rise together, so inflow stays
     constant (21.4 L/s in the test) until the deck edge submerges; the 60 Hz step timed the sinking to 0.002 %.
   - **Result:** An undivided wide cargo hold floods and capsizes rapidly from free-surface loss of $GM$, whereas a
     properly bulkhead-subdivided hull survives a single-compartment breach while its electric `pump_liquid` bilge pump
     (wired to a battery and `through_hull` discharge!) fights the leak!

> **As built (plan 1.23, part 8, `decisions.md` §295).** `kn-flood` sounds each compartment by clipping its own
> shell exactly at the level (volume, centre, free-surface area and second moments, the level found by bisection;
> the tables are speed work for later), and steps each opening by the exact pairwise square-root step: the orifice
> law (the low side taken no lower than the opening's centre) and a free weir over the sill, each integrated in
> closed form over the step, so the flow stops where the levels meet. It is not yet a `kn-net-fluid` network: the
> layers keep `airwater` from `networks`, and the network's orifice, regularised below 20 kPa, passes 66 % of the
> square-root flow at a 1 m head. Joining the two is the coupling's. Trapped air is `kn_flood::air`, and the
> water's mass and slosh ride the hull through `kn_couple_air_water::Hold` (§629); the drowned weir and the hatch
> that lies flat are §631's.
>
> **As built (plan 1.23, part 9, `decisions.md` §296).** `kn-flood::stability` floats a hull at a heel in heave and
> trim on its own shell, held water as added weight at its sounded centre (the free surface once) and open
> compartments as lost buoyancy; the barge's undivided hold capsizes and its subdivided twin stands. `kn-flood::slosh`
> is the first mode as a damped oscillator, its roll forcing derived by linear potential flow, with only its excess
> over the level surface added to the sounded centre. Its default damping ratio, 0.1, is a chosen value, which gives
> the 2–3 times of HYDW-08b at resonance.

---

## 7. Wading machines and engine hydrolock

Wheeled and tracked land machines (pickups, trucks, tractors, excavators, cranes) enter rivers, coastal shallows and
storm-flooded roads seamlessly through the exact same `kn-hydro` and `kn-water-surface` solvers:

1. **Buoyancy unloading & current push:** Every vehicle's chassis, cab, tyres (hollow air-filled tyres are genuinely
   buoyant!) and cargo bed evaluate `kn-hydro` submerged volume. Buoyancy lightens normal load $N$ on tyres/tracks,
   cutting traction in `kn-tyre`/`kn-track`; in a fast $2.5\text{ m/s}$ river crossing, cross-flow hydrodynamic drag
   plus buoyancy can lift and wash a light pickup downstream while a heavy tracked excavator stays planted!
2. **Hydrodynamic wheel/chassis drag & wet brakes:** Submerged chassis panels and spinning wheels pay real water drag
   and churning torque; submerged brake discs/drums drop pad friction temporarily until dried by brake heat. Built:
   `kn_wear::Pad::soak` (2026-12-22).
3. **Electrical IP-rating ingress:** Submerged unsealed connectors (`E-CONN` below IP67), open alternators and low
   battery terminals leak conductance to chassis earth through `kn-net-dc` (proportional to water conductivity —
   seawater $\approx 5\text{ S/m}$ shorts far harder than freshwater $\approx 0.05\text{ S/m}$!).
   *As built (`decisions.md` §667):* `kn_net_protection::Enclosure` fills past its IP rating by its gaps, and
   `kn_couple_air_water::Wiring` puts what its drowned live parts leak on the machine's network.
4. **Air-intake submersion → engine hydrolock (`docs/catalogue/fluids.md` `duct`):**
   - `kn-couple-air-water` samples `WaterSample` for every combustion engine at the world position of its real placed air-intake mouth (grille
     snorkel, airbox horn, or raised roof snorkel `duct`).
   - Whenever `intake_pos.y < water.surface_y` (or heavy bow-wave splash enters an unbaffled low intake), liquid water
     enters the intake duct at rate $Q_{\text{ingest}} = C_d A_{\text{mouth}} \sqrt{2 g \max(0, h_{\text{sub}} + \Delta p_{\text{vac}}/(\rho_w g))}$ (driven by both submergence head and engine intake manifold vacuum!).
   - Once liquid water volume accumulated in a cylinder exceeds its clearance volume $V_c = V_d / (r_c - 1)$ during the
     compression stroke, incompressible water ($K_w = 2.2\text{ GPa}$) causes cylinder pressure to spike abruptly above
     connecting-rod Euler buckling load (`kn-structure`), stalling the crank immediately (`ExternalRow::Unilateral`
     hard piston stop) and permanently bending the connecting rod until repaired!
   - **Real engineering fix:** Routing a watertight `duct` snorkel above cab roof height keeps `intake_pos.y > surface_y`,
     letting a properly prepared 4×4 or truck ford deep rivers cleanly.

*As built (plan 1.23, part 11, `decisions.md` §298):* `kn-flood::hydrolock`. The intake's mouth takes the orifice law
with the vacuum only once wholly under water; partly under it is a free weir with no vacuum, the part above still
breathing. The duct and airbox hold a set volume first; past it each intake stroke draws all the water waiting, and
water beyond the clearance volume locks that cylinder. The piston's stop angle and the rod's force are exact; the hard
stop, the bent rod and the wading run with buoyancy on the tyres are the coupling's and 1.24's lab.

*As built (plan 1.23, part 16, `decisions.md` §350):* `kn-couple-air-water::wading::EngineIntake` samples the surface
at the mouth each step, draws the waiting water into each cylinder as the crank's hinge passes the end of its intake
stroke (a four-stroke fired evenly), and on a lock puts a one-sided row on the hinge at the angle where the piston meets
the water. The row's torque gives the rod's force, latched bent past its buckling load. The engine's torque stays on the
hinge's drive; buoyancy on the tyres and the wading run are 1.24's lab.

---

## 8. Data layout, implicit coupling and performance budget

- **`OceanCascade`:** `512 KB` total for Band 0 + Band 1 (`64×64` `f64` arrays of $\eta, \dot{\eta}, \ddot{\eta}, D_x, D_z, u_w, w_w$).
- **`HydroMesh`:** Dense SoA arrays (`v0, v1, v2, normal, area, deadrise` — 80 B/tri; 128 tris = `10 KB` per boat).
- **`HydroBodyState`:** `320 B` per floating body (`M_A(∞)` symmetric 21 floats, 8 Cummins radiation states, 32-slot
  Kelvin wake ring buffer index, wetted-area/Fn cache).
- **`Compartment`:** `160 B` per watertight compartment + opening indices.
- **Implicit coupling at 240 Hz (`kn-couple-air-water`):**
  - $\mathbf{M}_A(\infty)$ enters `kn-physics` implicitly via `AddedInertia` (zero explicit added-mass instability!).
  - **Hydrostatic restoring is explicit**: it is not stiff at 240 Hz ($\omega h \le \sqrt{g/T}\,h$: 0.013 at 1 m of
    draft, 0.13 at 1 cm; pre-validation 2026-12-12). The viscous, radiation and planing velocity tangents' **symmetric
    positive part** enters via `BodyDamping` folded into the articulated inertia (`air-water.md` §2.2); quadratic drag
    on a light, wide body is the stiff term ($c h / m$ = 21 for a 1 kg, 0.5 m² plate at 5 m/s, which diverged in 2
    explicit steps and was stable implicitly).
  - Marine propeller and waterjet impeller shaft torques couple implicitly via `Drive::Torque`.
- **Estimated CPU cost (Apple M4, wall time at 4.0 P-units, `consistency.md` §3.1; 240 Hz = 4 steps/frame):**
  - Ocean 2-band IFFT (60 Hz): **0.08–0.58 ms/frame** of wall time (estimate, §1.2; the first figure was 0.07 ms).
  - **100 boats in a storm** (100 × 128-tri hulls + Cummins + ITTC/Savitsky + 150 props/rudders + 100 Kelvin wakes):
    estimated **5–31 µs a boat a step**, so 0.54–3.1 ms a frame of wall time at full detail and **0.09–0.42 ms with LOD**
    (10 at full detail, 90 at LOD1, 60 Hz, 32 triangles). The boats' engines and drivetrains (24–142 ms) are not in
    this figure (`air-water.md` §5.2).
  - **100,000-part ship** (1 merged 512-tri outer `HydroMesh` + 24 watertight compartments + 4 props + 2 rudders):
    `~0.08 ms/step` → **`0.32 ms/frame`**!

---

## 9. Validation cases and edge cases

### 9.1 Validation cases (`HYDW-01` to `HYDW-12` and `RO-1` to `RO-9`)

| ID | Test case | Inputs | Expected values | Source | Tolerance | Tier |
| --- | --- | --- | --- | --- | --- | --- |
| **HYDW-01** | **Archimedes draft & metacentric righting moment** | $10 \times 4 \times 2\text{ m}$ box barge, $m = 40\,000\text{ kg}$, $KG = 1.10\text{ m}$, $\rho_w = 1\,025\text{ kg/m}^3$ | Draft $T = 0.97561\text{ m}$; $KB = 0.4878\text{ m}$, $BM = 1.3667\text{ m}$, $GM = 0.7545\text{ m}$; at $\phi = 5^\circ$, $M_R = 25\,973\text{ N}\cdot\text{m}$ (wall-sided $\Delta g \sin\phi (GM + \frac{1}{2} BM \tan^2\phi)$, $g = 9.80665$; the first value, 25,795 N·m, was the small-angle $\Delta g\, GM \sin\phi$, 0.69 % low) | Rawson & Tupper (2001) ch. 4 | `≤ 0.1%` draft & $M_R$ | **CI** |
| **HYDW-02** | **JONSWAP / PM spectrum Parseval variance & dispersion** | $U_{10} = 15\text{ m/s}$, $F = 100\text{ km}$, $\gamma = 3.3$, deep & $h = 8\text{ m}$ | Discrete 2D IFFT $\text{Var}(\eta) = m_0 = (H_s/4)^2$; phase speed $c = \omega/k$ matches $\sqrt{(g/k)\tanh(k h)}$; shallow wave clipped at $0.78 h$ | Hasselmann et al. (1973); DNV-RP-C205 | `≤ 1e-6` Parseval; `≤ 0.1%` dispersion | **CI** |
| **HYDW-03** | **Added mass & heave natural period** | Floating cylinder/box ($m = 10\text{ t}$, $m_{A,33} = 12\text{ t} > m$) dropped $0.5\text{ m}$ into calm water | Stable with zero oscillation blow-up; damped heave period $T_3 = 2\pi\sqrt{(m + m_{A,33}) / (\rho_w g A_{wp})}$ matches Cummins decay | Newman (1977) ch. 6; Fossen (2011) §5.1 | `≤ 3%` period; strictly stable | **CI** |
| **HYDW-04** | **ITTC 1957 hull friction & displacement hump** | $L_{WL} = 12\text{ m}$, $S_w = 35\text{ m}^2$, $V = 6\text{ m/s}$, $\nu_w = 1.188\times 10^{-6}\text{ m}^2/\text{s}$; sweep $Fn \in [0.1, 0.55]$ | $Re = 6.061\times 10^7$, $C_F = 0.002243$, $R_F = 1\,448.4\text{ N}$; $R_W$ rises sharply past $Fn = 0.40$ | ITTC (1957); Holtrop & Mennen (1982) | `≤ 0.1%` $R_F$; hump shape | **CI** |
| **HYDW-05** | **Savitsky planing equilibrium & trim** | $6\text{ m}$ hard-chine hull, $B = 2.1\text{ m}$, $\beta = 15^\circ$, $m = 1\,400\text{ kg}$ at $V = 16\text{ m/s}$ ($C_V = 3.53$) | Equilibrium trim $\tau \in [2.5^\circ, 4.5^\circ]$, wetted length ratio $\lambda_w$ and total resistance match Savitsky (1964) equations | Savitsky (1964) | `≤ 3%` vs Savitsky analytical | **CI** |
| **HYDW-06** | **Wagner slamming pressure vs deadrise** | Wedge hull dropping at $v_n = 4.0\text{ m/s}$ with $\beta = 10^\circ$ vs $\beta = 25^\circ$ | Peak slamming pressure matches Wagner $\frac{1}{2}\rho_w (\pi^2 / (4\tan^2\beta)) v_n^2$; $10^\circ$ exceeds $25^\circ$ by $\approx 7\times$ | Wagner (1932); Faltinsen (2005) §9.3 | `≤ 2%` vs Wagner | **CI** |
| **HYDW-07** | **Wageningen B4-70 propeller, cavitation & waterjet** | B4-70 ($P/D = 1.0, D = 0.6\text{ m}$) at $J = 0.0, 0.4, 0.8$; waterjet $D = 0.25\text{ m}$ at $V = 12\text{ m/s}$ | $K_T, K_Q, \eta_0$ match Bernitsas (1981) polynomials; thrust drops past Burrill cavitation line; waterjet thrust matches $\dot{m}(v_j - V)$ | Bernitsas et al. (1981); Burrill (1943); Carlton (2018) | `≤ 0.5%` B-series; `≤ 2%` waterjet | **CI** |
| **HYDW-08** | **Compartment flooding & free-surface capsize** | $10 \times 4\text{ m}$ barge with $0.10\text{ m}$ circular breach at $h = 1.0\text{ m}$ (undivided vs 3 bulkheads) | Initial inflow $Q = 21.56\text{ L/s}$; undivided hold loses $GM$ and heels/capsizes; 3-bulkhead twin survives with positive $GM$ | Ruponen (2007); Rawson & Tupper ch. 5 | `≤ 1%` initial $Q$; survival split | **CI** |
| **HYDW-08b** | **Slosh resonance and single-counted free surface** | A wide 4 m tank, half full, rolled at its slosh period | Free-surface tilt amplification; GM reduction | Modal reference or Abramson (1966) experiments; IMO 2008 IS Code Part B §3.1 (one free-surface correction) | Amplification 2–3×; GM reduced by $I_{FS}/\nabla$ once, `±1%` | **CI** |
| **HYDW-08c** | **Equalisation through a door** | Two compartments joined by a door | Flow sign after equalising; equalisation time | Exact square-root law | No sign reversal; time within 2 % | **CI** |
| **HYDW-11** | **Light plate entering water** | 1 kg, 0.5 m² plate dropped flat at 5 m/s | Stability, energy | — | Stable; no energy gain | **CI** |
| **HYDW-12** | **Ocean FFT determinism and cost** | Two-band 64 × 64 ocean at 60 Hz | Hash at 1 and 10 threads; wall time | — | Bit-identical; measured before the budget is set | **CI** |
| **RO-1 … RO-9** | **Run-off and erosion** (§2.4) | RO-1 ledgers exact over a 1 h storm (water and every soil kind, 0 units); RO-2 dam break on a dry bed against Ritter's solution (front speed `2√(g h₀)`); RO-3 Manning normal depth on a 2 % plane; RO-4 a 30 % chute with no negative depth and Manning's normal depth (`Fr ≤ 1` went with the limiter, §544); RO-5 incision rate against a published rill-flume measurement for one soil (e.g. Elliot et al. 1989 WEPP data); RO-6 1 against 10 threads; RO-7 a pit filling to a level pool and spilling; RO-8 a 50 × 50 m site in a cloudburst; RO-9 raindrops' soil loss on a plot against WEPP's interrill rate | Ritter (1892); Manning; WEPP | RO-1 exact; RO-2 5 %; RO-3 1 %; RO-4 held; RO-5 ±30 %; RO-6 bit-identical; RO-7 no oscillation, volume exact; RO-8 ≤ 0.16 ms wall; RO-9 5 % | **CI** |
| **HYDW-09** | **Kelvin wake interaction between two boats** | Fast boat ($10\text{ m/s}$) passing $15\text{ m}$ abeam of stationary $5\text{ m}$ skiff | Wake arrives at exact cusp angle $19.47^\circ$ and excites measurable roll/heave on skiff with zero self-wake force | Newman (1977) §6.19 | `±2°` cusp; non-zero roll | **CI** |
| **HYDW-10** | **Wading river & engine hydrolock** | 4×4 pickup fording $1.2\text{ m}$ deep river ($2\text{ m/s}$ current): stock intake ($0.9\text{ m}$) vs snorkel ($2.1\text{ m}$) | Stock intake ingests water and hydrolocks engine within $1\text{ s}$; snorkel pickup crosses cleanly with buoyancy-reduced tyre grip | Torricelli + engine clearance-volume buckling | Exact pass/fail + load drop | **Gate** |

### 9.2 Edge cases

- **Zero-volume / open-sheet broken parts:** A torn single thin plate (`thickness = 2 mm`) has negligible enclosed
  volume ($V = A \cdot t$); it sinks immediately by real steel density (`7,850 kg/m³`) and flutters down via flat-plate
  hydrodynamic drag without ever trapping fake buoyancy air.
- **Very light floating objects (1 kg foam buoy or empty drum):** High stiffness-to-mass ratio ($\rho_w g A_{wp} / m \gg 10^3\text{ s}^{-2}$) is stabilised unconditionally by `AddedInertia` + `BodyDamping` hydrostatic/viscous tangent.
- **Capsized / inverted boat:** Direct surface pressure integration works identically upside down ($\phi = 180^\circ$);
  an inverted hull floats at its real upside-down waterline (or floods through open cockpit/hatches) with zero gimbal
  lock or flip-over hacks.
- **Dry-to-wet boundary (launching off a slipway / beaching):** Smooth $C^1$ transition between `kn-terrain` seabed
  contact and `kn-hydro` buoyancy; a beached hull rests partly on sand (Bekker support) and partly in surf, and floats
  off naturally as the astronomical tide rises!
  *As built (decisions §912, §913):* air-water bench 3's sixth station leaves an 8 t boat on wet sand as the tide goes out, on strips of her bottom
  that the soil bears as it bears a machine's belly; its seventh lets her down a concrete slip in a wheeled cradle on a winch and hauls her out.
- **Teleport (`World::teleport`):** Resets Cummins radiation states $\mathbf{z}_k \to 0$, clears the boat's Kelvin
  wake ring buffer, and preserves compartment water volume $V_w$ unless explicitly emptied.

---

## 10. References

- Bernitsas, M. M., Ray, D., & Kinley, P. (1981). *KT, KQ and Efficiency Curves for the Wageningen B-Series Propellers*. Report 237, Dept. of Naval Architecture and Marine Engineering, University of Michigan.
- Brix, J. (Ed.). (1993). *Manoeuvring Technical Manual*. Seehafen Verlag, Hamburg.
- Burrill, L. C. (1943). Developments in propeller design and manufacture for merchant ships. *Trans. IMarE*, 55, 148–161.
- Carlton, J. (2018). *Marine Propellers and Propulsion* (4th ed.). Butterworth-Heinemann. ISBN `978-0-08-100366-4`.
- Chislett, M. S., & Björheden, O. (1966). Influence of ship speed on the effectiveness of a lateral-thrust unit. *Hydro- and Aerodynamics Laboratory Report* Hy-8, Lyngby.
- Chow, V. T. (1959). *Open-Channel Hydraulics*. McGraw-Hill.
- Cummins, W. E. (1962). The impulse response function and ship motions. *Schiffstechnik*, 9(47), 101–109.
- DNV-RP-C205 (2021). *Environmental Conditions and Environmental Loads*. Det Norske Veritas.
- Faltinsen, O. M. (2005). *Hydrodynamics of High-Speed Marine Vehicles*. Cambridge University Press. ISBN `978-0-521-84568-7`.
- Fossen, T. I. (2011). *Handbook of Marine Craft Hydrodynamics and Motion Control*. Wiley. ISBN `978-1-119-99149-6`.
- Hasselmann, K., et al. (1973). Measurements of wind-wave growth and swell decay during the Joint North Sea Wave Project (JONSWAP). *Deutsche Hydrographische Zeitschrift*, A8(12), 1–95.
- Havelock, T. H. (1908). The propagation of groups of waves in dispersive media, with application to waves on water produced by a travelling disturbance. *Proc. Royal Society A*, 81(549), 398–430.
- Holtrop, J., & Mennen, G. G. J. (1982). An approximate power prediction method. *International Shipbuilding Progress*, 29(335), 166–170.
- Horvath, C. J. (2015). Empirical directional wave spectra for computer graphics. *Proc. DigiPro*, pp. 29–39.
- ITTC (1957). *Proceedings of the 8th International Towing Tank Conference*, Madrid (ITTC 1957 Model-Ship Correlation Line).
- ITTC (2005). *Recommended Procedures and Guidelines: Testing and Extrapolation Methods — Propulsion, Performance — Waterjets* (7.5-02-05-03.1).
- Lackenby, H. (1963). The effect of shallow water on ship speed. *Shipbuilder and Marine Engine-Builder*, 70, 446–450.
- Molland, A. F., & Turnock, S. R. (2007). *Marine Rudders and Control Surfaces*. Butterworth-Heinemann. ISBN `978-0-7506-6944-3`.
- Molland, A. F., Turnock, S. R., & Hudson, D. A. (2017). *Ship Resistance and Propulsion* (2nd ed.). Cambridge University Press. ISBN `978-1-107-14206-0`.
- Newman, J. N. (1977). *Marine Hydrodynamics*. MIT Press. ISBN `978-0-262-14026-3`.
- Perez, T., & Fossen, T. I. (2008). Time- vs. frequency-domain identification of parametric radiation force models for marine structures at zero speed. *Modeling, Identification and Control*, 29(1), 1–19.
- Pierson, W. J., & Moskowitz, L. (1964). A proposed spectral form for fully developed wind seas based on the similarity theory of S. A. Kitaigorodskii. *Journal of Geophysical Research*, 69(24), 5181–5190.
- Rawson, K. J., & Tupper, E. C. (2001). *Basic Ship Theory* (5th ed., Vol. 1). Butterworth-Heinemann.
- Ruponen, P. (2007). *Progressive Flooding of a Damaged Passenger Ship*. Doctoral Dissertation, Helsinki University of Technology.
- Salvesen, N., Tuck, E. O., & Faltinsen, O. (1970). Ship motions and sea loads. *Trans. SNAME*, 78, 250–287.
- Savitsky, D. (1964). Hydrodynamic design of planing hulls. *Marine Technology*, 1(1), 71–95.
- Savitsky, D., DeLorme, M. F., & Datla, R. (2007). Inclusion of whisker spray drag in performance prediction method for high-speed planing hulls. *Marine Technology*, 44(1), 35–56.
- Tessendorf, J. (2001). Simulating ocean water. *SIGGRAPH Course Notes*.
- von Kármán, T. (1929). The impact on seaplane floats during landing. *NACA TN-321*.
- Wagner, H. (1932). Über Stoß- und Gleitvorgänge an der Oberfläche von Flüssigkeiten. *ZAMM*, 12(4), 193–215.
- Abramson, H. N. (ed.) (1966). *The Dynamic Behavior of Liquids in Moving Containers*. NASA SP-106.
- Bates, P. D., Horritt, M. S., & Fewtrell, T. J. (2010). A simple inertial formulation of the shallow water equations for efficient two-dimensional flood inundation modelling. *Journal of Hydrology*, 387, 33–45.
- de Almeida, G. A. M., Bates, P., Freer, J. E., & Souvignet, M. (2012). Improving the stability of a simple formulation of the shallow water equations for 2-D flood modeling. *Water Resources Research*, 48, W05528.
- de Almeida, G. A. M., & Bates, P. (2013). Applicability of the local inertial approximation of the shallow water equations to flood modeling. *Water Resources Research*, 49, 4833–4844.
- Elliot, W. J., et al. (1989). *A Compendium of Soil Erodibility Data from WEPP Cropland Soil Field Erodibility Experiments 1987 & 88*. NSERL Report 3.
- Flanagan, D. C., & Nearing, M. A. (eds.) (1995). *USDA Water Erosion Prediction Project: Hillslope Profile and Watershed Model Documentation*. NSERL Report 10.
- Graham, E. W., & Rodriguez, A. M. (1952). The characteristics of fuel motion which affect airplane dynamics. *Journal of Applied Mechanics*, 19, 381–388.
- Ibrahim, R. A. (2005). *Liquid Sloshing Dynamics*. Cambridge University Press.
- Kurganov, A., & Petrova, G. (2007). A second-order well-balanced positivity preserving central-upwind scheme for the Saint-Venant system. *Communications in Mathematical Sciences*, 5(1), 133–160.
- Nearing, M. A., Foster, G. R., Lane, L. J., & Finkner, S. C. (1989). A process-based soil erosion model for USDA-Water Erosion Prediction Project technology. *Transactions of the ASAE*, 32(5), 1587–1593.
- Roelvink, J. A. (2006). Coastal morphodynamic evolution techniques. *Coastal Engineering*, 53, 277–287.

---

## Pre-validation (2026-12-12)

Applied from `docs/research/prevalidate-air-water-weather.md` (§7.4, corrections 13–19 and 23–25). Costs are that
report's estimates priced against the core's measured costs; prototype results are against closed forms or fine-step
references; none is measured in the real core.
- §1.2: the ocean needs 14 transforms at 40–160 µs each in deterministic scalar f64, 0.06–0.45 ms wall, not 0.07 ms;
  measure first (correction 13); HYDW-12.
- §9.1 HYDW-01: the expected 5° moment is 25,973 N·m (correction 14).
- §6.2: the double-counted free-surface moment removed (correction 15); slosh as a damped first-mode oscillator
  (correction 16); flooding on `kn-net-fluid`, or at least the exact pairwise square-root step (correction 17); trapped
  air isothermal for slow flooding (correction 18); HYDW-08b, -08c, -11.
- §6.1: sounding tables per compartment (correction 19).
- §2.2, §2.4 (new): run-time surface water and erosion in `kn-water-surface` `runoff/`, driven by `kn-couple-terrain`;
  level pools lift the 255 mm cap; RO-1 to RO-8; time skips carve no new creeks, the parent's default, accepted 2026-12-12
  (correction 23; the budget row belongs in `consistency.md` §3.1, outside this scope).
- §2.1: river reaches hand over to the run-off grid and are re-traced when their outlet moves (correction 24).
- §3.2, §4.4: wake and wave sampling at 9 probes per hull, never per vertex (correction 25).
- §8: hydrostatic restoring explicit; the boat-fleet cost re-estimated.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md`, `docs/decisions.md` §27): wall figures restated
on the one divisor, 4.0 P-units (C2); run-off's estimate counted before its CFL substeps, its row 0.20 / 0.35 ms after
the rebalance, active patches only at 30 Hz (C6); its ownership of the depth on active patches recorded in
`consistency.md` §2 (C13); the free-surface rule cited to the IMO 2008 IS Code Part B §3.1 (`verified-reference-data-B.md`
row 34); §9.1's heading covers HYDW-01 to HYDW-12 and RO-1 to RO-8: 22 cases, 21 CI and 1 Gate (S3); the time-skip rule
recorded as accepted.
