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
- **CPU cost (M4):** Two $64 \times 64$ real-output 2D radix-2 Cooley–Tukey IFFTs (plus horizontal Gerstner
  displacement $(D_x, D_z)$, surface velocity $(\dot{\eta}, u_w, w_w)$ and vertical orbital acceleration $\ddot{\eta}$)
  run at **60 Hz** (every 4th physics step, with Hermite temporal interpolation at 240 Hz using exact $(\eta, \dot{\eta}, \ddot{\eta})$!).
  - Cost: 8 × ($64 \times 64$ radix-2 2D IFFT in `f64`, ~9 µs each) = **`~0.07 ms` per 60 Hz frame** (~0.4% of frame!).
  - Memory: 2 cascades × $64^2 \times 64\text{ B}$ = **`512 KB`** total!
- **Shallow-water shoaling & depth-limited breaking (plan §17.6a):** Near coastlines where water depth
  $h = y_{\text{mean}} - y_{\text{seabed}} < L_{\text{wave}} / 2$, wave amplitude attenuates smoothly past the
  Miche / McCowan breaking limit $H_{\max} = 0.78 h$ (converting broken wave energy into coastal surf zone foam & shore
  surge velocity).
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
- **Rivers & streams:** Represented as directed spline reaches from the world's hydrology pipeline (`PLAN.md` §7,
  §20.6), carrying per-station bank width $W(s)$, bed elevation $y_{\text{bed}}(s)$, surface elevation $y_w(s)$, and
  cross-section mean velocity from **Manning's open-channel equation** (Chow 1959; White 2011 §10.4):
  ```text
  v_river = (1 / n_M) · R_h^(2/3) · S_0^(1/2)
  ```
  with lateral bank-drag velocity profile $v(y_{\text{lat}}) = v_{\text{max}} (1 - (2 y_{\text{lat}} / W)^4)$ (faster
  in the centre, slower near banks and eddies) and rapids roughness $n_M \in [0.025, 0.060]$.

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

### 2.3 `WaterQuery` and `WaterSample` API

```rust
#[derive(Clone, Copy, Debug)]
pub struct WaterSample {
    pub surface_y: Meters,                // exact water free-surface elevation at (x, z)
    pub depth: Meters,                    // water column depth (surface_y - seabed_y); <= 0 if dry
    pub normal: DVec3,                    // unit upward surface normal
    pub velocity: DVec3,                  // total fluid velocity (wave orbital + current + river + wake)
    pub acceleration: DVec3,              // fluid parcel acceleration a_f (for Froude–Krylov)
    pub density: KilogramsPerCubicMeter,  // 1025.0 seawater, 999.0 freshwater (temperature/salinity)
    pub kind: WaterKind,                  // Dry | Puddle | River | Lake | Ocean
}
```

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
   each vertex in 3 ns!).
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
4. **Cross-flow & viscous drag on submerged panels/keels:**
   Each submerged triangle also computes normal quadratic form drag $F_n = \frac{1}{2}\rho_w A_t C_{Dn} (\mathbf{v}_{\text{rel}} \cdot \hat{\mathbf{n}}_t)|\mathbf{v}_{\text{rel}} \cdot \hat{\mathbf{n}}_t|$ (providing natural yaw damping,
   roll bilge-keel damping, and drift resistance).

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

### 4.4 Kelvin wakes acting on other boats (plan §17.6a)

To let boats genuinely rock and surf each other's wakes without a 128 km 2D shallow-water PDE grid:
- Every moving vessel with $V > 1.0\text{ m/s}$ emits a deterministic ring buffer of **`32` Kelvin wave-packet nodes**
  (spawned every $0.5\text{ s}$ along its track, `48 B` per node, decaying over $16\text{ s}$).
- Each node represents the transverse + divergent Kelvin wave arms within the $\pm 19.47^\circ$ ($\arcsin(1/3)$) cusp
  wedge (Newman 1977 §6.19; Havelock 1908), with amplitude proportional to wave-making drag $\sqrt{R_W / (\rho_w g B)}$
  and spreading decay $r^{-1/2}$ (cusp $r^{-1/3}$).
- `sample_water` queries a deterministic spatial grid of active wake segments within $80\text{ m}$ of the query point
  and sums $(\Delta\eta_{\text{wake}}, \Delta\mathbf{v}_{\text{wake}})$ into `WaterSample` (excluding the boat's own
  wake) — and passes the exact same buffer to the GPU water shader so the drawn Kelvin V-wake matches the physical
  wake!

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
  fading naturally past $4\text{–}5\text{ knots}$.

---

## 6. Flooding compartments and damaged stability

Boats sink by real physics, never a "health bar" (`PLAN.md` §17.6a, `docs/catalogue/marine.md`).

### 6.1 Watertight compartment extraction & real openings

At build/re-split time, `kn-flood` partitions the interior of any closed hull/superstructure into watertight
`Compartment`s bounded by bulkheads and decks (via flood-fill on a coarse internal dual graph of panel faces):
- Every `Compartment` stores its internal volume mesh (for exact free-surface level $y_{\text{int}}(V_w)$, internal
  water CoM $\mathbf{x}_w(V_w, \text{tilt})$, and free-surface inertia $I_{FS}$), current water volume $V_w$, trapped
  air mass $m_{\text{air}}$, and list of real **openings**:
  - placed doors, hatches and opening windows (effective open area $A_{\text{eff}}$ read live from hinge angle / seal state!);
  - `through_hull` fittings / seacocks (open area when seacock open or hose disconnected / fitting corroded!);
  - **structural breach holes** created dynamically by `kn-structure` impact / slamming / grounding damage (sized by
    force and material, plan §17.6a!).

### 6.2 Orifice flow, trapped air and free-surface capsize

At **60 Hz** (every 4th physics step, coupled to `kn-net-fluid` bilge pumps):
1. **Torricelli / Bernoulli inflow & outflow** across each opening of area $A_o$ at elevation $z_o$ (discharge
   coefficient $C_d \approx 0.62$ for sharp breaches/hatches, Ruponen 2007):
   - Total head difference: $\Delta H = (y_{\text{out}} + \frac{p_{\text{out}} - p_{\text{atm}}}{\rho_w g}) - (y_{\text{in}} + \frac{p_{\text{in}} - p_{\text{atm}}}{\rho_w g})$.
   - Fully submerged opening: $Q = \text{sign}(\Delta H) \cdot C_d A_o \sqrt{2 g |\Delta H|}$.
   - Partially submerged (weir flow over a hatch coaming or sill): Kindsvater–Carter / rectangular weir
     $Q = \frac{2}{3} C_d b_o \sqrt{2 g} \, h_{\text{crest}}^{3/2}$.
2. **Trapped air pocket:** If a compartment has no vent above $y_{\text{int}}$, rising water compresses the trapped air
   polytropically ($p_{\text{air}} V_{\text{air}}^{1.2} = \text{const}$), slowing flooding until air escapes through an
   upper vent or bulkhead failure (Ruponen et al. 2013).
3. **Free-surface effect & payload coupling:**
   Internal water volume $V_w$ updates the hull rigid body's dynamic payload via `World::set_body_payload` (exact mass
   $\rho_w V_w$, shifted CoM $\mathbf{x}_w$ as water pools to the low side on a list/heel, and reduced roll stability
   by free-surface moment $\rho_w g I_{FS} \sin\phi$!). Water sloshing lags body roll with first-order slosh time
   constant $\tau_{\text{slosh}} \approx 0.4 \sqrt{B_c / g}$ (damped harmonic tilt angle of the internal free surface).
   - **Result:** An undivided wide cargo hold floods and capsizes rapidly from free-surface loss of $GM$, whereas a
     properly bulkhead-subdivided hull survives a single-compartment breach while its electric `pump_liquid` bilge pump
     (wired to a battery and `through_hull` discharge!) fights the leak!

---

## 7. Wading machines and engine hydrolock

Wheeled and tracked land machines (pickups, trucks, tractors, excavators, cranes) enter rivers, coastal shallows and
storm-flooded roads seamlessly through the exact same `kn-hydro` and `kn-water-surface` solvers:

1. **Buoyancy unloading & current push:** Every vehicle's chassis, cab, tyres (hollow air-filled tyres are genuinely
   buoyant!) and cargo bed evaluate `kn-hydro` submerged volume. Buoyancy lightens normal load $N$ on tyres/tracks,
   cutting traction in `kn-tyre`/`kn-track`; in a fast $2.5\text{ m/s}$ river crossing, cross-flow hydrodynamic drag
   plus buoyancy can lift and wash a light pickup downstream while a heavy tracked excavator stays planted!
2. **Hydrodynamic wheel/chassis drag & wet brakes:** Submerged chassis panels and spinning wheels pay real water drag
   and churning torque; submerged brake discs/drums drop pad friction temporarily until dried by brake heat.
3. **Electrical IP-rating ingress:** Submerged unsealed connectors (`E-CONN` below IP67), open alternators and low
   battery terminals leak conductance to chassis earth through `kn-net-dc` (proportional to water conductivity —
   seawater $\approx 5\text{ S/m}$ shorts far harder than freshwater $\approx 0.05\text{ S/m}$!).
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

---

## 8. Data layout, implicit coupling and performance budget

- **`OceanCascade`:** `512 KB` total for Band 0 + Band 1 (`64×64` `f64` arrays of $\eta, \dot{\eta}, \ddot{\eta}, D_x, D_z, u_w, w_w$).
- **`HydroMesh`:** Dense SoA arrays (`v0, v1, v2, normal, area, deadrise` — 80 B/tri; 128 tris = `10 KB` per boat).
- **`HydroBodyState`:** `320 B` per floating body (`M_A(∞)` symmetric 21 floats, 8 Cummins radiation states, 32-slot
  Kelvin wake ring buffer index, wetted-area/Fn cache).
- **`Compartment`:** `160 B` per watertight compartment + opening indices.
- **Implicit coupling at 240 Hz (`kn-couple-air-water`):**
  - $\mathbf{M}_A(\infty)$ enters `kn-physics` implicitly via `AddedInertia` (zero explicit added-mass instability!).
  - Hydrostatic restoring stiffness ($K_{\text{heave}} = \rho_w g A_{wp}$, $K_{\text{roll}} = \rho_w g \nabla GM_T$)
    and viscous/radiation/planing velocity tangents enter via `BodyDamping` (`F(v) = F_0 - C (v - v_0)`), ensuring tiny
    light buoys/debris ($1\text{ kg}$ crate on dense $1\,025\text{ kg/m}^3$ water) never bounce or explode at 240 Hz!
  - Marine propeller and waterjet impeller shaft torques couple implicitly via `Drive::Torque`.
- **Estimated CPU cost (Apple M4, 10 threads, 240 Hz = 4 steps/frame):**
  - Ocean 2-band IFFT (60 Hz): **`0.07 ms/frame`**.
  - **100 boats in a storm** (100 × 128-tri hulls + Cummins + ITTC/Savitsky + 150 props/rudders + 100 Kelvin wakes):
    `~0.65 ms/step` → **`2.60 ms/frame`** (inside AW1's `3.5 ms` air-and-water budget in `air-water.md` §5).
  - **100,000-part ship** (1 merged 512-tri outer `HydroMesh` + 24 watertight compartments + 4 props + 2 rudders):
    `~0.08 ms/step` → **`0.32 ms/frame`**!

---

## 9. Validation cases and edge cases

### 9.1 Validation cases (`HYDW-01` to `HYDW-10`)

| ID | Test case | Inputs | Expected values | Source | Tolerance | Tier |
| --- | --- | --- | --- | --- | --- | --- |
| **HYDW-01** | **Archimedes draft & metacentric righting moment** | $10 \times 4 \times 2\text{ m}$ box barge, $m = 40\,000\text{ kg}$, $KG = 1.10\text{ m}$, $\rho_w = 1\,025\text{ kg/m}^3$ | Draft $T = 0.97561\text{ m}$; $KB = 0.4878\text{ m}$, $BM = 1.3667\text{ m}$, $GM = 0.7545\text{ m}$; at $\phi = 5^\circ$, $M_R = 25\,795\text{ N}\cdot\text{m}$ | Rawson & Tupper (2001) ch. 4 | `≤ 0.1%` draft & $M_R$ | **CI** |
| **HYDW-02** | **JONSWAP / PM spectrum Parseval variance & dispersion** | $U_{10} = 15\text{ m/s}$, $F = 100\text{ km}$, $\gamma = 3.3$, deep & $h = 8\text{ m}$ | Discrete 2D IFFT $\text{Var}(\eta) = m_0 = (H_s/4)^2$; phase speed $c = \omega/k$ matches $\sqrt{(g/k)\tanh(k h)}$; shallow wave clipped at $0.78 h$ | Hasselmann et al. (1973); DNV-RP-C205 | `≤ 1e-6` Parseval; `≤ 0.1%` dispersion | **CI** |
| **HYDW-03** | **Added mass & heave natural period** | Floating cylinder/box ($m = 10\text{ t}$, $m_{A,33} = 12\text{ t} > m$) dropped $0.5\text{ m}$ into calm water | Stable with zero oscillation blow-up; damped heave period $T_3 = 2\pi\sqrt{(m + m_{A,33}) / (\rho_w g A_{wp})}$ matches Cummins decay | Newman (1977) ch. 6; Fossen (2011) §5.1 | `≤ 3%` period; strictly stable | **CI** |
| **HYDW-04** | **ITTC 1957 hull friction & displacement hump** | $L_{WL} = 12\text{ m}$, $S_w = 35\text{ m}^2$, $V = 6\text{ m/s}$, $\nu_w = 1.188\times 10^{-6}\text{ m}^2/\text{s}$; sweep $Fn \in [0.1, 0.55]$ | $Re = 6.061\times 10^7$, $C_F = 0.002243$, $R_F = 1\,448.4\text{ N}$; $R_W$ rises sharply past $Fn = 0.40$ | ITTC (1957); Holtrop & Mennen (1982) | `≤ 0.1%` $R_F$; hump shape | **CI** |
| **HYDW-05** | **Savitsky planing equilibrium & trim** | $6\text{ m}$ hard-chine hull, $B = 2.1\text{ m}$, $\beta = 15^\circ$, $m = 1\,400\text{ kg}$ at $V = 16\text{ m/s}$ ($C_V = 3.53$) | Equilibrium trim $\tau \in [2.5^\circ, 4.5^\circ]$, wetted length ratio $\lambda_w$ and total resistance match Savitsky (1964) equations | Savitsky (1964) | `≤ 3%` vs Savitsky analytical | **CI** |
| **HYDW-06** | **Wagner slamming pressure vs deadrise** | Wedge hull dropping at $v_n = 4.0\text{ m/s}$ with $\beta = 10^\circ$ vs $\beta = 25^\circ$ | Peak slamming pressure matches Wagner $\frac{1}{2}\rho_w (\pi^2 / (4\tan^2\beta)) v_n^2$; $10^\circ$ exceeds $25^\circ$ by $\approx 7\times$ | Wagner (1932); Faltinsen (2005) §9.3 | `≤ 2%` vs Wagner | **CI** |
| **HYDW-07** | **Wageningen B4-70 propeller, cavitation & waterjet** | B4-70 ($P/D = 1.0, D = 0.6\text{ m}$) at $J = 0.0, 0.4, 0.8$; waterjet $D = 0.25\text{ m}$ at $V = 12\text{ m/s}$ | $K_T, K_Q, \eta_0$ match Bernitsas (1981) polynomials; thrust drops past Burrill cavitation line; waterjet thrust matches $\dot{m}(v_j - V)$ | Bernitsas et al. (1981); Burrill (1943); Carlton (2018) | `≤ 0.5%` B-series; `≤ 2%` waterjet | **CI** |
| **HYDW-08** | **Compartment flooding & free-surface capsize** | $10 \times 4\text{ m}$ barge with $0.10\text{ m}$ circular breach at $h = 1.0\text{ m}$ (undivided vs 3 bulkheads) | Initial inflow $Q = 21.56\text{ L/s}$; undivided hold loses $GM$ and heels/capsizes; 3-bulkhead twin survives with positive $GM$ | Ruponen (2007); Rawson & Tupper ch. 5 | `≤ 1%` initial $Q$; survival split | **CI** |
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
