# Atmosphere, wind, turbulence and downwash design

Domain specification for Kinetic's atmospheric physics core (`kn-atmo`; Phase 1f; master hub in
[`air-water.md`](air-water.md), plan sections 17.6, 17.6a, 17.7, 20 and 24).

**Clean-room rule:** Every equation, constant and spectral model below comes from international standards (ISO 2533,
MIL-HDBK-1797, MIL-F-8785C, EASA CS-23) and published atmospheric/aerospace literature. Nothing is derived from any
other game.

---

## 1. Standard atmosphere and weather offsets (ISO 2533)

### 1.1 Geopotential altitude and piecewise ISA profile

Up to 32 km geometric altitude (covering every rotorcraft, light aircraft, jet and mountain pass on the 128–512 km map),
Kinetic evaluates the **International Standard Atmosphere** (ISO 2533:1975; US Standard Atmosphere 1976). Geometric
altitude $h$ (world $y$ above mean sea level, MSL) converts to geopotential altitude $H$ via standard Earth radius
$r_E = 6\,356\,766\text{ m}$:

```text
H = (r_E · h) / (r_E + h)
```

Constants (ISO 2533:1975 Table 1):
- $g_0 = 9.80665\text{ m/s}^2$
- $R_d = R^* / M_0 = 8.31432 / 0.028964420 = 287.05287\text{ J/(kg}\cdot\text{K)}$
- $\gamma = 1.400$ (dry air ratio of specific heats)
- Sea-level standard: $T_0 = 288.15\text{ K}$ ($15.00\,^\circ\text{C}$), $p_0 = 101\,325\text{ Pa}$,
  $\rho_0 = 1.22500\text{ kg/m}^3$, $a_0 = 340.294\text{ m/s}$.

| Layer | Base geopotential $H_b$ (m) | Base temp $T_b$ (K) | Base pressure $p_b$ (Pa) | Lapse rate $L_b$ (K/m) |
| --- | --- | --- | --- | --- |
| Troposphere | $0$ | $288.15$ | $101\,325.0$ | $-0.0065$ |
| Lower stratosphere | $11\,000$ | $216.65$ | $22\,632.06$ | $0.0$ |
| Upper stratosphere (base) | $20\,000$ | $216.65$ | $5\,474.889$ | $+0.0010$ |

Within each layer ($\Delta H = H - H_b$):

```text
If L_b != 0 (gradient layer):
    T(H) = T_b + L_b · ΔH
    p(H) = p_b · (T(H) / T_b)^(-g_0 / (R_d · L_b))

If L_b == 0 (isothermal layer):
    T(H) = T_b
    p(H) = p_b · exp(-g_0 · ΔH / (R_d · T_b))
```

### 1.2 Weather offsets, density altitude and transport properties

The regional weather system (`kn-weather`, Phase 1h/4) supplies spatially varying sea-level offsets
$(\Delta p_{\text{sl}}(x, z, t),\; \Delta T_{\text{sl}}(x, z, t),\; L_{\text{local}}(x, z, t))$ — representing
cyclonic lows ($960\text{ hPa}$ storms), highs ($1040\text{ hPa}$), warm/cold fronts and winter inversions:

- **Temperature with local offset:** $T(x, y, z) = \max\bigl(T_{\text{min}},\; T_{\text{ISA}}(H) + \Delta T_{\text{sl}} \cdot w_{\text{trop}}(H) + \Delta T_{\text{inv}}(y - y_{\text{terrain}})\bigr)$,
  where $w_{\text{trop}}(H) = \text{clamp}(1 - H / 11\,000,\, 0,\, 1)$ tapers surface weather anomalies smoothly into the
  standard tropopause, and $\Delta T_{\text{inv}}$ optionally models shallow nocturnal valley inversions.
- **Pressure from hydrostatic integration:** Integrating $dp/p = -(g_0 / (R_d T))\,dH$ with the local surface
  QNH $p_{\text{sl}} = p_0 + \Delta p_{\text{sl}}$ preserves exact barometric altimeter behaviour ($1\text{ hPa} \approx 8.3\text{ m}$ at sea level):
  ```text
  p(H) = p_sl · (T_sl / T(H))^(g_0 / (R_d · L_eff))    (troposphere, with piecewise exact integration across inversion)
  ```
- **Speed of sound:** $a = \sqrt{\gamma R_{\text{mix}} T}$ (used for propeller/rotor tip Mach compressibility and sound propagation).
- **Dynamic viscosity (Sutherland's law, White 2011 §1.7):**
  ```text
  μ(T) = μ_ref · (T / T_ref)^(3/2) · (T_ref + S) / (T + S)
  with μ_ref = 1.716e-5 Pa·s, T_ref = 273.15 K, S = 110.4 K
  ```
  Kinematic viscosity $\nu = \mu / \rho$ feeds Reynolds numbers for airfoils, flat plates and radiator fins.
- **Density altitude ($H_\rho$):** Computed on demand for aircraft instruments and engineering view by inverting
  $\rho_{\text{ISA}}(H_\rho) = \rho_{\text{moist}}$ — so a hot, humid summer afternoon at a mountain strip noticeably
  reduces piston-engine power, propeller thrust and helicopter hover ceiling!

---

## 2. Humidity, moist air and icing conditions

### 2.1 Moist air density and virtual temperature

Consistent with `validation.md` (`PNE-05`), saturation vapour pressure over liquid water ($T \ge 273.15\text{ K}$) and
over ice ($T < 273.15\text{ K}$) uses **Alduchov & Eskridge (1996)** (Magnus–Tetens coefficients, $< 0.35\,\%$ error
from $-40\,^\circ\text{C}$ to $+50\,^\circ\text{C}$; ASHRAE *Handbook: Fundamentals* ch. 1):

```text
t_c = T - 273.15
e_s(t_c) = 610.94 · exp(17.625 · t_c / (t_c + 243.04))      [water, t_c >= 0 °C]
e_s(t_c) = 611.21 · exp(22.587 · t_c / (t_c + 273.86))      [ice,   t_c <  0 °C]
```

Given relative humidity $\text{RH} \in [0, 1]$ from weather/altitude:
- Vapour partial pressure: $e = \min(\text{RH} \cdot e_s(t_c),\; 0.99 \, p)$.
- Dry-air partial pressure: $p_d = p - e$.
- Specific gas constant of water vapour: $R_v = 461.52\text{ J/(kg}\cdot\text{K)}$ ($\varepsilon = R_d / R_v = 0.62197$).
- **Exact ideal-gas moist air density:**
  ```text
  ρ = p_d / (R_d · T) + e / (R_v · T) = (p / (R_d · T)) · (1 - (1 - ε) · (e / p))
  ```
  Moist air is lighter than dry air ($1 - \varepsilon = 0.37803$): at $30\,^\circ\text{C}$ and $80\,\%$ RH, $\rho$ drops
  by $1.27\,\%$, directly raising density altitude and trimming engine intake oxygen mass flow.
- **Specific humidity & mixing ratio:** $q_v = \varepsilon e / (p - (1 - \varepsilon) e)$, $r_v = \varepsilon e / (p - e)$.
- **Dew point ($T_d$):** Closed-form inverse of Alduchov–Eskridge from $e$, feeding fog formation, carburettor/airframe
  icing checks, and compressed-air condensate (`PNE-05`).

### 2.2 Icing environment (for `kn-aero-*`, plan §17.6a)

`AtmoSample` exposes supercooled **liquid water content** $\text{LWC}$ ($\text{kg/m}^3$, typically $0.1\text{–}1.2\text{ g/m}^3$
inside freezing clouds or freezing rain per FAA 14 CFR Part 25 Appendix C / EASA CS-25 Appendix C) and median volumetric
droplet diameter $\text{MVD}$ ($\mu\text{m}$) whenever $T \in [233.15\text{ K}, 273.15\text{ K}]$ and precipitation or
cloud occupancy is non-zero. Airframe wings, pitot tubes, carburettors and rotor blades integrate accretion directly from
$(\text{LWC}, \text{MVD}, T, V_{\text{rel}})$ (detailed in [`air-water-aero.md` §2.6](air-water-aero.md#26-airframe-and-rotor-icing)).

---

## 3. Spatial wind field, boundary layer, gusts and terrain shaping

Total air velocity at any world point $\mathbf{x} = (x, y, z)$ and simulation time $t$ is the deterministic vector sum:

```text
v_air(x, t) = v_mean(x, t) · s_bl(z_agl) · S_terrain(x) · S_shelter(x)
            + v_gust(x, t)
            + v_turb(body_or_cell, t)
            + v_wake(x, t)
```

### 3.1 Synoptic wind and atmospheric boundary layer (ABL)

The weather grid provides horizontal reference wind $\mathbf{v}_{10}(x, z, t)$ at standard meteorological height
$z_{\text{ref}} = 10\text{ m}$ AGL over open terrain ($z_{0,\text{ref}} = 0.03\text{ m}$). Near the ground ($z_{\text{agl}} = \max(y - y_{\text{ground}}, 0.05\text{ m})$), wind speed follows the **neutral logarithmic wind profile** (Stull 1988 §9.7; EN 1991-1-4 §4.3.2):

```text
s_bl(z_agl) = ln(max(z_agl, 2 z_0) / z_0) / ln(z_ref / z_0_ref)     for z_agl <= z_bl (600 m)
```

capped smoothly at geostrophic gradient height $z_{\text{bl}} = 600\text{ m}$ (with subtle Ekman directional backing of
$10^\circ\text{–}20^\circ$ toward low pressure across the ABL). Surface roughness length $z_0$ comes from the terrain
biome/surface class:

| Surface / Biome | Roughness $z_0$ (m) | Effect at $z = 2\text{ m}$ vs open $10\text{ m}$ |
| --- | --- | --- |
| Open sea / calm lake | $0.0002\text{–}0.003$ (Charnock relation $z_0 = 0.018 u_*^2 / g$) | Strong near-water breeze |
| Runway / flat grassland | $0.03$ | $0.72 \times v_{10}$ |
| Farmland / crops / scrub | $0.10\text{–}0.25$ | $0.52 \times v_{10}$ |
| Forest / suburbs / town | $0.50\text{–}1.00$ | $0.30\text{–}0.40 \times v_{10}$ |

### 3.2 Discrete gusts (MIL-F-8785C / EASA CS-23)

Discrete gusts (storm squalls, ridge rotor bursts, microbursts) are modelled as deterministic, spatially advecting
**"1 − cos" gust packets** (MIL-F-8785C §3.7.2.1; EASA CS-23.333):

```text
v_gust(s) = (U_ds / 2) · (1 - cos(π · s / H_g))    for 0 <= s <= 2 H_g,   else 0
```

where $s$ is the distance along the gust propagation axis (advecting with the mean wind), $H_g \in [9\text{ m}, 107\text{ m}]$
is the gust gradient distance, and peak amplitude $U_{ds}$ scales with storm intensity and altitude. Spatially advecting
packets guarantee **spatial variation** (plan §17.6a): a wide wing or crane boom sees a gust hit the windward tip before
the leeward tip, creating real rolling and yawing impulses!

**As built (2026-12-22, `docs/decisions.md` §574).** A storm's gusts are the frozen field of §4, carried by the wind as it
veers, and its bursts are Oseguera and Bowles's downbursts (`kn_atmo::wind::Downburst`), which the weather's thunderstorms let
fall (`kn_weather::Burst`); a row of them along a front is its squall. `kn_couple_weather::Gusts` lays both into a region's air.
The packets above stay for a test's or a scenario's one gust.

### 3.3 Terrain-shaped wind and building shelter (no CFD)

Plan §17.6a requires gusts and winds that vary in space with shelter by terrain and buildings, at microsecond cost per
query over a 128 km map:

1. **Orographic ridge speedup and slope updraft/downdraft (Jackson & Hunt 1975; EN 1991-1-4 Annex A.3):**
   Evaluating two upwind/downwind elevation probes from `kn-terrain`'s Macro LOD 1/2 (read-only, 8 m / 32 m spacing,
   distances $\pm L_u \approx 100\text{ m}$ along the wind vector $\hat{\mathbf{w}}$) gives local terrain slope
   $\phi_{\text{slope}} = \partial y_g / \partial s$ and crest curvature $\kappa_c$:
   - **Vertical slope component (ridge lift / lee sink):**
     ```text
     v_y,orog = |v_horiz| · clamp(φ_slope, -0.6, 0.6) · exp(-z_agl / L_decay)    (L_decay ≈ 150 m)
     ```
     Aircraft and gliders experience genuine ridge lift on windward mountain slopes and dangerous downdrafts on leeward
     slopes.
   - **Crest speedup:** Over a positive crest ($\kappa_c > 0$, convex hill of upwind slope $\Phi = H_{\text{hill}} / L_u$),
     fractional speedup follows Jackson–Hunt / Mason–Sykes:
     ```text
     S_terrain = 1 + 2 · s_JH(z_agl / L_u) · min(Φ, 0.45)    (up to +60% over sharp exposed ridges)
     ```
   - **Lee-side terrain sheltering:** When an upwind probe at $50\text{–}300\text{ m}$ rises above the query point by
     $\Delta y > 0$ (steepness $\Delta y / d > 0.15$), horizontal wind attenuates exponentially into the lee wake
     ($S_{\text{terrain}} \in [0.25, 1.0]$) while local turbulence intensity $\sigma_{\text{lee}}$ rises proportionally
     (capturing lee-side rotor turbulence behind hills and cliffs).
   **As built** (`decisions.md` §750): `kn_couple_weather::Lie` reads the ground's height 10 to 300 m up and down the wind for all three.
2. **Building and hangar windbreak shelter (`ShelterVolume`):**
   Static buildings, hangars, container stacks and windbreaks register compact oriented bounding boxes (`ShelterBox`,
   stored in a deterministic spatial hash grid). For any query point inside a building's interior volume (closed hangar
   or workshop), $S_{\text{shelter}} = 0.0$ (calm indoor air, zero rain/wind unless large `roller_door` is open — doors
   punch an open aperture attenuation!). Downwind of an exterior wall of height $H_b$ up to $x_{\text{lee}} \le 8 H_b$,
   standard windbreak shelter decay applies (Raine & Stevenson 1977; Wang et al. 2001):
   ```text
   S_shelter = 1 - (1 - η_min) · exp(-x_lee / (3.5 H_b)) · max(0, 1 - z_agl / (1.3 H_b))
   ```
   where $\eta_{\text{min}} \approx 0.15$ for solid walls and $0.40$ for porous hedges/tree belts.
   **As built** (`decisions.md` §1195): the storm's road has three barns beside it, and the weather lab's open shed its doors to the south.

---

## 4. Continuous atmospheric turbulence (Dryden & von Kármán)

Continuous stochastic-looking (but strictly **deterministic**) turbulence follows **MIL-HDBK-1797** (1997, §4.7.3) and
**MIL-F-8785C** (1980, §3.7.2.2).

**Default: a frozen, advected turbulence field** (pre-validation 2026-12-12). One Dryden state per body makes two
mistakes: it applies one gust coherently over a 60 m boom (EN 1991-1-4 Annex B's background factor for a 60 m × 2 m
boom is `B² = 0.64`, so the coherent gust over-states the peak load by **12 %**, 9 % at 30 m; von Kármán's own span
average at that scale is 0.73, so the true gap is smaller, decision §258), and it gives two
vehicles side by side unrelated gusts. Plan §17.6a asks for "gusts that vary in space"; per-body filters cannot vary
inside a body and vary the wrong way between bodies. So:
- a periodic 3-D field with the **von Kármán spectrum** is synthesised once per region, deterministically, by the
  design's own fixed-order FFT (Veers 1988; Mann 1998), from the region seed. One box cannot do it (decision §258): a
  64 × 64 × 32 box of 5 m cells loses 25–40 % of the variance to its size (for `L` from 67 to 131 m) and
  under-states the 60 m coherence by a quarter.
  So the spectrum is split at `|k| = π/40` rad/m between a coarse box (64 × 64 × 16 cells of 20 m, 1 280 m across,
  four cells to its shortest wave) and a fine box (64 × 64 × 32 cells of 2.5 m, 160 m across, twice its longest wave),
  each bin pre-divided by the power trilinear lookup keeps; 4.7 MB a region in `f64`;
- it is **advected with the mean wind** (Taylor's frozen-turbulence hypothesis) and sampled by trilinear lookup at each
  body or boom station, scaled by §4.1's intensities for the local height and stability;
- it costs about one lookup a station, cheaper than a filter a body, and gives the correct spatial coherence for free.

The **Dryden** forming filters below stay as an engineering-view option (exact rational transfer functions), with the
von Kármán Padé approximation (MIL-HDBK-1797 §4.7.3.2.2).

### 4.1 Turbulence scale lengths and intensities

- **Low altitude ($z_{\text{agl}} < 305\text{ m} \approx 1\,000\text{ ft}$):**
  ```text
  L_w = z_agl
  L_u = L_v = z_agl / (0.177 + 0.00270 · z_agl)^1.2      (z_agl in metres; converted from ft formula 0.000823/ft)
  σ_w = 0.1 · W_20                                       (W_20 = wind speed at 6.1 m / 20 ft)
  σ_u = σ_v = σ_w / (0.177 + 0.00270 · z_agl)^0.4
  ```
- **Medium / high altitude ($z_{\text{agl}} \ge 610\text{ m} \approx 2\,000\text{ ft}$):**
  $L_u = L_v = L_w = 533.4\text{ m}$ ($1\,750\text{ ft}$); $\sigma_u = \sigma_v = \sigma_w$ interpolated from the
  probability-of-exceedance chart (MIL-HDBK-1797 Fig. 262, tabulated in MIL-F-8785C Fig. 7: Light $\approx 1.5\text{ m/s}$,
  Moderate $\approx 3.0\text{ m/s}$, Severe $\approx 6.0\text{ m/s}$, **verify: read from the chart**, the values could
  not be traced numerically) driven by weather convective/storm state.
- **Transition band ($305\text{–}610\text{ m}$):** Smooth $C^1$ Hermite blend between low- and medium-altitude laws.

### 4.2 Exact deterministic Dryden forming filters at 240 Hz

Given effective airspeed $V = \max(|\mathbf{v}_{\text{body}} - \mathbf{v}_{\text{mean}}|,\; 2.0\text{ m/s})$ (so
hovering helicopters and parked cranes still experience wind-advected turbulence using the mean wind speed instead of
singular $V \to 0$!), the continuous Dryden transfer functions driven by band-limited white noise $w(t)$ of unit PSD
are (MIL-F-8785C §3.7.2.2, with its own scale lengths above; MIL-HDBK-1797 writes the same transfer function with
halved $L_v$, $L_w$, and the two conventions are never mixed):

```text
H_u(s) = σ_u · √(2 L_u / (π V)) · 1 / (1 + τ_u s)                             τ_u = L_u / V
H_v(s) = σ_v · √(L_v / (π V))   · (1 + √3 · τ_v s) / (1 + τ_v s)²             τ_v = L_v / V
H_w(s) = σ_w · √(L_w / (π V))   · (1 + √3 · τ_w s) / (1 + τ_w s)²             τ_w = L_w / V
```

Angular gust velocity components $(p_g, q_g, r_g)$ for aircraft/rotorcraft of characteristic span $b$ follow
MIL-F-8785C's roll/pitch/yaw gust filters:

```text
H_p(s) = σ_w · √(0.8 / V) · (π / (4 b))^(1/6) / (L_w^(1/3) · (1 + (4 b / (π V)) s))
H_q(s) = (s / V) / (1 + (4 b / (π V)) s) · H_w(s)
H_r(s) = -(s / V) / (1 + (3 b / (π V)) s) · H_v(s)
```

**Discretisation & determinism:**
- Each aircraft/vehicle body (or spatial turbulence cell for ground vehicles) owns a compact 12-float `DrydenState`
  (`96 B`) stepped at `240 Hz` using **exact matrix-exponential / bilinear (Tustin) integration** with discrete white
  noise scaled by $1/\sqrt{\Delta t}$ so discrete variance equals $\sigma^2$ independent of step size.
- The noise sequence is generated from a pure, stateless **Philox-4×32 / SplitMix64 counter PRNG** keyed by
  `(world_seed, body_stable_id, step_index, channel)` + Box–Muller via `kn_math::det::sin/cos/log` (`libm`).
- Result: bit-identical turbulence at 1 thread and 10 threads, exact save/restore (only `DrydenState` + `step_index`
  saved), and exact variance convergence against MIL-HDBK-1797 spectra!

---

## 5. Rotor downwash and aircraft wake turbulence

Plan §17.6a explicitly calls for **wake turbulence** and rotor downwash as real physical fields acting on nearby
aircraft, light vehicles, loose objects, dust, grass and water spray.

### 5.1 Rotor downwash slipstream and ground wall-jet

Every active rotor (`kn-aero-rotor`) publishes a compact `DownwashEmitter` (`64 B`) each step:
- Hub position $\mathbf{p}_h$, thrust axis unit vector $\hat{\mathbf{n}}_t$, radius $R$, mean induced velocity at disk
  $v_i = \lambda_0 \Omega R$, and wake skew angle $\chi = \arctan(\mu / \lambda)$ (tilting the slipstream aft in
  forward flight or crosswind).
- **Slipstream velocity below the disk** (axial distance $s > 0$ along the skewed wake axis, radial offset $r$ from
  wake centreline; Leishman 2006 §2.14; Bramwell 2001 ch. 3):
  - Wake contraction radius: $R_w(s) = R \big/ \sqrt{1 + (s/R) / \sqrt{1 + (s/R)^2}}$ (continuity with the axial speed below; corrected 2026-12-17, `decisions.md` §254) (smoothly contracting from $R$
    at the disk to $R / \sqrt{2}$ in the far wake, then expanding linearly by turbulent entrainment $+0.08 s$ beyond
    $s > 2 R$).
  - Centreline downwash speed: $v_{\text{ax}}(s) = v_i \bigl(1 + (s/R) / \sqrt{1 + (s/R)^2}\bigr) \cdot \exp(-s / (8 R))$
    with smooth radial profile $\exp(-(r / R_w)^4)$ (top-hat core with smooth shear layer). It is counted to two of its radii across and 80 rotor radii along (`docs/decisions.md` §1546).
- **Ground-impinging radial outwash (wall jet):** When the slipstream axis meets terrain or water at height $h_g < 4 R$,
  momentum redirects radially outward along the ground surface as a **radial wall jet** (Glauert 1956; Ferguson 1994
  rotorcraft downwash handbook):
  ```text
  v_radial(r_g, z_g) = v_out_max · (R / max(r_g, 1.2 R))^0.85 · f_wall(z_g / δ(r_g))
  where v_out_max ≈ 1.45 · v_i,  δ(r_g) ≈ 0.08 · r_g  (jet thickness growing with distance)
  ```
  From 20 to 40 R out it is lost in the air about it, an estimate (`docs/decisions.md` §1546).
  Effects emerge automatically: hovering a helicopter over dry dirt kicks up a visible brownout dust ring; hovering
  over water depresses the surface and raises a circular spray ring; hovering near loose crates or another light
  aircraft pushes them radially outward!

> **As built (`decisions.md` §578).** `RotorMount::slipstream` publishes it and `kn_couple_air_water::Wash` sums it at every
> panel of a body, every wing and every other rotor. Dry ground asks it for its dust (`kn_couple_dust::Dust`, §910); spray off
> water and powder snow do not yet.

### 5.2 Fixed-wing wake turbulence (trailing vortex pair)

Each fixed-wing aircraft with circulation $\Gamma_0 = L / (\rho V b_{\text{eff}})$ (where $b_{\text{eff}} = (\pi/4) b$
for elliptic loading) emits a trail of deterministic **vortex filament segments** into a fixed-size ring buffer
(`64` segments per aircraft, spawned every $0.25\text{ s}$ → $16\text{ s}$ wake history; older segments decay and expire).

Each segment induces tangential swirl velocity via the **Burnham–Hallock (1982)** algebraic vortex core model (used by
FAA/ICAO wake separation models; Proctor et al. 2000):

```text
v_θ(r) = (Γ(t_age) / (2 π)) · r / (r² + r_c²)
```

with initial core radius $r_c \approx 0.052 \, b_{\text{eff}}$, downward self-induced descent speed
$v_{\text{sink}} = \Gamma / (2 \pi b_{\text{eff}})$ (halting and spreading laterally near ground via image vortices),
and viscous + atmospheric-turbulence circulation decay $\Gamma(t_{\text{age}}) = \Gamma_0 \exp(-t_{\text{age}} / \tau_{\text{decay}})$
where $\tau_{\text{decay}}$ shortens in high ambient turbulence $\varepsilon^{1/3}$ (Crow 1970). A light aircraft flying
through a heavy aircraft's wake encounters genuine rolling moments from the counter-rotating vortex pair.

> **As built (`decisions.md` §751).** `kn_atmo::wake::Trail`: kept for up to 60 s, spreading over the ground by Lamb's path, dying by Switzer and
> Proctor (2002) with Sarpkaya's linking time.

---

## 6. Data layout, solver interface and coupling rate

### 6.1 `AtmoQuery` and `AtmoSample` (allocation-free, parallel-safe)

```rust
/// A region's air, read by every query: the weather, the gusts, the frozen field and its drift, rotors and vortices.
pub struct Air<'a> { weather, humidity, wind10, roughness, high_sigma, cloud, shelters, gusts, field, emitters, vortices }

/// Point query (read-only, parallel). The caller's coupler fills the terrain; kn-atmo never reads it.
pub struct AtmoQuery {
    pub pos: DVec3,                     // world metres (y up, MSL = 0)
    pub terrain_y: Meters,              // ground elevation under the point
    pub orography: Orography,           // the terrain's shape for the wind (slope, hill, lee)
    pub char_span: Meters,              // span over which the turbulence's rotation rate is read
    pub exclude_emitter: Option<usize>, // a rotor that must not feel its own downwash
}

/// The air at a point.
pub struct AtmoSample {
    pub temperature: Kelvin, pub pressure: Pascals, pub density: KilogramsPerCubicMeter,
    pub speed_of_sound: MetersPerSecond, pub dynamic_viscosity: PascalSeconds,
    pub relative_humidity: f64, pub dew_point: Kelvin,
    pub water: KilogramsPerCubicMeter,  // supercooled liquid water, zero outside −40 °C to 0 °C
    pub droplet: Meters,                // median volumetric droplet diameter
    pub wind_vel: DVec3,                // mean + orographic + gust + turbulence + downwash + wake, in that order
    pub wind_ang_rate: [RadiansPerSecond; 3], // half the turbulence's curl over char_span
}
```
(As built, decision §259: the Dryden state is an engineering option a caller steps itself, so the query carries no
`turb_slot` or `body_vel`; the rotation rate is half the frozen field's curl across `char_span`.)

### 6.2 Coupling rates and memory footprint

| Component | Update cadence | Cost (M4, 10 threads) | Memory footprint |
| --- | --- | --- | --- |
| Weather synoptic grid (256 × 256 over 128 km, 500 m cells) | `1 Hz` (step `% 240 == 0`) | `< 0.05 ms` | `2.0 MB` (32 B/cell) |
| Active discrete gust packets (`≤ 64`) | `60 Hz` (step `% 4 == 0`) | `< 0.01 ms` | `8 KB` |
| Static `ShelterBox` spatial hash (buildings/hangars) | Static / on building edit | `< 0.02 ms` query | `≤ 2 MB` (32k boxes) |
| Frozen turbulence field (per active region) | Synthesised once per region; advected and sampled at `240 Hz` | two trilinear lookups a station | 4.7 MB a region (`f64`; half in `f32`) |
| Per-body `DrydenState` (engineering option, `≤ 2,048` active bodies) | `240 Hz` (fixed step) | `~0.03 ms` (parallel) | `192 KB` (96 B/body) |
| Active `DownwashEmitter` (`≤ 128` rotors) + wake vortex segments (`≤ 2,048`) | `240 Hz` (rotors) / `4 Hz` (segment spawn) | `~0.04 ms` (BVH/grid) | `256 KB` |
| Point `sample_atmo(&AtmoQuery)` | `240 Hz` (called by `kn-aero-*`, engines, terrain, renderer) | **0.3–2 µs** scalar (estimate) | `0 B` heap |

**`sample_atmo` costs 0.3–2 µs, not 0.09 µs** (pre-validation 2026-12-12; estimate from operation counts). Each call
iterates up to 64 gust packets (a `cos` each), 2,048 wake segments and 128 downwash emitters, plus an ISA `pow`, an
`exp` for vapour pressure and a log-profile `ln`. Therefore:
- the gust packets, wake segments and emitters are held in a **spatial index**, and only those near the query point are
  visited, summed in ID order after the query so the result is thread-invariant;
- it is queried **once per body or wind station per step**, never per panel or per lattice member
  (`air-water-aero.md` §1.1); a 60 m lattice boom querying per member would cost 110–260 µs a step.

Total `kn-atmo` resident RAM: **< 5 MB**.

---

## 7. Validation cases and edge cases

### 7.1 Validation cases (`ATMO-01` to `ATMO-07`)

All seven cases run in **CI** (`< 50 ms` total) against exact analytical or standard tables (no golden traces):

| ID | Test case | Inputs | Expected values | Source | Tolerance |
| --- | --- | --- | --- | --- | --- |
| **ATMO-01** | **ISA profile (sea level to 15 km)** | $H = 0,\; 5\,000,\; 11\,000,\; 15\,000\text{ m}$ (dry standard) | $0\text{ m}$: $288.15\text{ K}, 101\,325\text{ Pa}, 1.22500\text{ kg/m}^3, 340.294\text{ m/s}$. $5\text{ km}$: $255.65\text{ K}, 54\,020\text{ Pa}, 0.73612\text{ kg/m}^3$. $11\text{ km}$: $216.65\text{ K}, 22\,632\text{ Pa}, 0.36392\text{ kg/m}^3$. $15\text{ km}$: $216.65\text{ K}, 12\,045\text{ Pa}, 0.19367\text{ kg/m}^3$ | ISO 2533:1975 Table 5 | `≤ 0.01%` |
| **ATMO-02** | **Moist air density & dew point** | $T = 30\,^\circ\text{C}, p = 101\,325\text{ Pa}, \text{RH} = 80\,\%$ | $e_s = 4\,236\text{ Pa}$, $e = 3\,389\text{ Pa}$, $\rho_{\text{moist}} = 1.1497\text{ kg/m}^3$ ($-1.27\,\%$ vs dry $1.1644\text{ kg/m}^3$), $T_d = 26.17\,^\circ\text{C}$ | Alduchov & Eskridge (1996); ASHRAE Fundamentals ch. 1 | `≤ 0.1%` density; `±0.2 °C` $T_d$ |
| **ATMO-03** | **Sutherland viscosity** | $T = 220,\; 288.15,\; 320\text{ K}$ | $\mu(288.15) = 1.7894 \times 10^{-5}\text{ Pa}\cdot\text{s}$ | White (2011) §1.7; ISO 2533 | `≤ 0.1%` |
| **ATMO-04** | **Dryden turbulence variance & PSD** | $V = 50\text{ m/s}$, $z_{\text{agl}} = 100\text{ m}$, $W_{20} = 15\text{ m/s}$ ($120\text{ s}$ at 240 Hz) | Sample variances $(\hat{\sigma}_u^2, \hat{\sigma}_v^2, \hat{\sigma}_w^2)$ match MIL-HDBK-1797 $(\sigma_u^2, \sigma_v^2, \sigma_w^2)$ and band-averaged Welch PSD matches $\Phi_{u,v,w}(\omega)$ | MIL-HDBK-1797 §4.7.3.1 | `≤ 8%` variance (finite-record); `≤ 1.5 dB` PSD |
| **ATMO-05** | **Log boundary layer & ridge speedup** | $v_{10} = 10\text{ m/s}$, $z_0 = 0.03\text{ m}$; query $z = 2, 10, 50\text{ m}$ + Gaussian hill $\Phi = 0.25$ | Flat $z = 2\text{ m}$: $7.23\text{ m/s}$; $z = 50\text{ m}$: $12.77\text{ m/s}$; hill crest speedup matches Jackson–Hunt formula and lee shelter reduces wind below $0.5\,v_{10}$ | Stull (1988) §9.7; Jackson & Hunt (1975); EN 1991-1-4 | `≤ 0.1%` vs closed form |
| **ATMO-06** | **Burnham–Hallock wake vortex & rotor downwash** | $\Gamma_0 = 200\text{ m}^2/\text{s}$, $r_c = 1.0\text{ m}$; rotor $v_i = 7.3\text{ m/s}, R = 3.85\text{ m}$ | Peak vortex swirl $v_\theta(r_c) = \Gamma_0 / (4 \pi r_c) = 15.915\text{ m/s}$; far-wake rotor downwash approaches $2 v_i$ before entrainment decay | Burnham & Hallock (1982); Leishman (2006) §2.14 | `≤ 0.5%` |

| **ATMO-07** | **Spatial coherence of the turbulence field** | Two points 10, 30 and 60 m apart, across and along the wind | Coherence against von Kármán's longitudinal and transverse correlations `f` and `g`; the variance of the gust averaged over a 60 m boom against the span average of `g` (0.68 for `L` = 100 m; EN 1991-1-4 Annex B's `B²` is 0.60 there, a code's conservative bound, so it is quoted, not tested; decision §258) | Veers (1988); Mann (1998); Hinze (1975) | `±10 %` |

### 7.2 Edge cases

- **Sub-sea-level basins / mines ($h < 0\text{ m}$):** Troposphere lapse formula extends smoothly down to $h = -2\,000\text{ m}$ (increasing pressure and density monotonically; clamped only against non-finite inputs).
- **Extreme altitude ($h > 32\text{ km}$):** Pressure and density taper smoothly exponentially to a positive vacuum floor ($10^{-6}\text{ kg/m}^3$) with zero NaN or divide-by-zero in $\nu = \mu/\rho$ or $1/V$.
- **Zero airspeed ($V = 0$ in hover/parked):** Dryden advection speed clamps to $\max(V_{\text{rel}}, |\mathbf{v}_{\text{mean}}|, 2.0\text{ m/s})$, preventing $\tau = L/V \to \infty$ singularities while keeping parked cranes and hovering helicopters responsive to gusts.
- **Teleport (`World::teleport`):** Resets the teleported body's `DrydenState` deterministically from `(world_seed, body_id, step_index)` and expires any stale wake vortex segments linked to its old position.
- **Hangar/workshop interiors with open doors:** When a `roller_door` opens from $0$ to $100\,\%$, interior shelter scales linearly with the open-door projected ratio along the wind vector, so a storm wind blows into an open hangar and calms immediately when the door closes.

---

## 8. References

- Alduchov, O. A., & Eskridge, R. E. (1996). Improved Magnus form approximation of saturation vapor pressure. *Journal of Applied Meteorology*, 35(4), 601–609.
- ASHRAE (2021). *ASHRAE Handbook — Fundamentals*, Chapter 1 (Psychrometrics).
- Bramwell, A. R. S., Done, G., & Balmford, D. (2001). *Bramwell's Helicopter Dynamics* (2nd ed.). Butterworth-Heinemann. ISBN `978-0-7506-5075-5`.
- Burnham, D. C., & Hallock, J. N. (1982). *Chicago Monostatic Acoustic Vortex Sensing System, Vol. IV: Wake Vortex Decay*. Report DOT/FAA/RD-79/103-IV, U.S. Department of Transportation.
- Crow, S. C. (1970). Stability theory for a pair of trailing vortices. *AIAA Journal*, 8(12), 2172–2179.
- EASA (2020). *Certification Specifications and Acceptable Means of Compliance for Normal-Category Aeroplanes (CS-23)* & *Large Aeroplanes (CS-25 Appendix C)*.
- EN 1991-1-4:2005. *Eurocode 1: Actions on structures — Part 1-4: General actions — Wind actions*.
- Ferguson, S. W. (1994). *Rotorwash Analysis Handbook: Volume I — Development and Analysis*. Report DOT/FAA/RD-93/31,I.
- Glauert, M. B. (1956). The wall jet. *Journal of Fluid Mechanics*, 1(6), 625–643.
- ISO 2533:1975. *Standard Atmosphere* (and Addenda 1985/1997). International Organization for Standardization.
- Jackson, P. S., & Hunt, J. C. R. (1975). Turbulent wind flow over a low hill. *Quarterly Journal of the Royal Meteorological Society*, 101(430), 929–955.
- Leishman, J. G. (2006). *Principles of Helicopter Aerodynamics* (2nd ed.). Cambridge University Press. ISBN `978-0-521-85860-1`.
- MIL-F-8785C (1980). *Military Specification: Flying Qualities of Piloted Airplanes*, §3.7.2 (Atmospheric Disturbances).
- MIL-HDBK-1797 (1997). *Flying Qualities of Piloted Aircraft*, §4.7.3 (Continuous Turbulence Models). U.S. Department of Defense.
- Raine, J. K., & Stevenson, D. C. (1977). Wind protection by model fences in a simulated atmospheric boundary layer. *Journal of Industrial Aerodynamics*, 2(2), 159–180.
- Stull, R. B. (1988). *An Introduction to Boundary Layer Meteorology*. Kluwer Academic. ISBN `978-90-277-2769-5`.
- White, F. M. (2011). *Fluid Mechanics* (7th ed.). McGraw-Hill. ISBN `978-0-07-352934-9`.
- Mann, J. (1998). Wind field simulation. *Probabilistic Engineering Mechanics*, 13(4), 269–282.
- Veers, P. S. (1988). *Three-Dimensional Wind Simulation*. Sandia Report SAND88-0152.
- EN 1991-1-4:2005. *Eurocode 1: Actions on structures — Wind actions*, Annex B.

---

## Pre-validation (2026-12-12)

Applied from `docs/research/prevalidate-air-water-weather.md` (§7.4, correction 11). Costs are that report's
estimates from operation counts; none is measured in the real core.
- §4: a frozen, advected von Kármán turbulence field replaces per-body Dryden as the default (a coherent gust is +12 %
  on a 60 m boom, and neighbours got unrelated gusts); Dryden stays an engineering option.
- §6.2: `sample_atmo` costs 0.3–2 µs; gust packets, wake segments and emitters in a spatial index; one query per body
  or station.
- §7.1: ATMO-07 added.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md`, `docs/research/verified-reference-data-B.md`
rows 28–30): the Dryden forming filters cited to MIL-F-8785C, whose scale lengths this design uses, never mixed with
MIL-HDBK-1797's halved lengths; the high-altitude intensities marked "verify" (read from the chart); §7.1's heading and
count include ATMO-07 (S3).
