# Regional weather state, fronts, clouds, visibility and time skip

Domain specification for Kinetic's synoptic and mesoscale weather generator (`kn-weather-synoptic`, Phase 1h; master hub
in [`weather.md`](weather.md); plan sections 7, 12.4, 17.6, 17.6a, 20, 21.2 and 24).

`kn-weather-synoptic` generates the time- and space-varying regional meteorological fields over the 128 × 128 km world
(extensible to 512 × 512 km) and hands them to [`air-water-atmosphere.md`](air-water-atmosphere.md) (`kn-atmo`),
[`weather-radiation.md`](weather-radiation.md), [`weather-precip.md`](weather-precip.md), the renderer, and the forecast
engine. It never duplicates ISO 2533 altitude profiles, ABL log wind, Jackson–Hunt ridge speedup, building shelter, or
Dryden turbulence — `kn-atmo` owns all of those and consumes `kn-weather-synoptic`'s coarse synoptic fields.

**Clean-room rule:** Every dynamical balance, thermodynamic formula, cloud/visibility correlation and precipitation
classification below comes from published meteorology textbooks, peer-reviewed papers and WMO/ICAO standards. Nothing is
derived from any other game.

---

## 1. Architecture choice: deterministic synoptic feature-advection on a coarse grid

Simulating a full 3D primitive-equation numerical weather prediction (NWP) model (e.g. WRF/AROME-style compressible
Navier–Stokes) over a 128 km island is unsuitable for a real-time 60 fps vehicle game: even at 1 km resolution with 20
vertical levels it costs tens of milliseconds per frame, requires lateral boundary conditions from a global model, and
cannot execute multi-day player time skips (`PLAN.md` §12.3) instantaneously without diverging.

| Criterion | Global scalar weather state | Full 3D NWP (primitive-equation CFD) | **Deterministic synoptic features + coarse 2D/3-layer grid** *(chosen)* |
| --- | --- | --- | --- |
| Moving fronts & spatial variation across 128 km | None (whole map identical) | Native | **Native:** storms, squall lines, rain shadows and coastal fog banks cross the island over hours |
| Multi-day / seasonal time skip (`PLAN.md` §12.3) | Trivial | Impossible in < 100 ms (CFL-bound) | **Fast, if the grids are not stepped:** the driver advances in 10-minute sub-steps and the grids are integrated in closed form (§5.1); stepping full grids at every sub-step would take 4–11 s a day |
| Deterministic 72 h forecasts (`§6`) | Only random schedule | Heavy twin run | **Exact:** run the lightweight synoptic propagator ahead from the current state |
| Real-time CPU cost (M4, about 4.0 P-units in the game frame) | < 1 µs | 30–200 ms/frame | **13–39 ms of work a second for the 256² grid** (estimate, §6.2), spread over 240 steps: 0.11–0.33 ms wall a frame at 4.0 P-units with the radiation and surface grids, held to the 0.30 ms weather row by the changed-cells cache (WTH-20) |
| RAM footprint (128 × 128 km) | < 1 KB | 200–800 MB | **`2.5 MB`** ($256 \times 256$ coarse grid + synoptic state) |

**Decision:** A two-level regional model driven purely from `(world_seed, sim_clock_s)`:
1. **Synoptic driver (`1/60 Hz` — once per simulated minute):** A deterministic Markov/oscillator ensemble of moving
   baroclinic pressure systems (extratropical cyclones, anticyclones, upper troughs) and their attached warm, cold and
   occluded fronts advecting across a padded $512 \times 512\text{ km}$ synoptic domain surrounding the $128 \times 128\text{ km}$
   playable region, modulated by a 4-season temperate-coastal climatology (latitude $\phi_0 = 50.0^\circ\text{ N}$,
   `PLAN.md` §12.4) and diurnal solar/radiative cycle.
2. **Coarse regional grid (`1 Hz` — every 240th physics step):** A $256 \times 256$ grid over the $128 \times 128\text{ km}$
   world ($\Delta x = 500\text{ m}$, matching `air-water-atmosphere.md` §6.2; extensible to $512 \times 512\text{ km}$ at
   $\Delta x = 2\,000\text{ m}$ or a 2-level nested grid) that evaluates pressure, temperature, dew point, geostrophic/surface
   wind, three cloud layers, orographic precipitation enhancement, hydrometeor phase, visibility/fog, and convective
   instability index (CAPE proxy) at every cell.

---

## 2. Synoptic pressure systems, fronts, seasons and wind

### 2.1 Seasonal climatology and maritime-to-inland gradient

Kinetic's launch setting is a **temperate coastal region** with four distinct seasons (`PLAN.md` §12.4: coast with
islands, mountain range with snow, valleys, farmland, ports, airports). Every world grid cell $(i, j)$ caches three
static terrain/climate attributes baked once from the world generator (`PLAN.md` §7):
- `elev_m: f32` — macro terrain elevation $z_g$ (m MSL),
- `coast_dist_km: f32` — signed distance inland from open ocean ($0$ at coast/sea, increasing inland),
- `slope_grad: [f32; 2]` — smoothed $2\text{ km}$ terrain gradient $\nabla z_g$ (for linear orographic uplift).

For day-of-year $d \in [0, 365.25)$ (the career's short year, `PLAN.md` §25, maps its season phase onto this range, so a
28-day season spans a quarter of it while each day stays 24 h long; with $d = 0$ on Jan 1, seasonal thermal lag $d_{\text{lag}} = 28\text{ days}$ behind
solstice per Wallace & Hobbs 2006 ch. 10), sea-level climatological mean temperature and diurnal amplitude are:

```text
s_year   = -cos(2π · (d - d_lag) / 365.25)                    # -1 mid-winter, +1 mid-summer
c_cont   = 1 - exp(-coast_dist_km / 35.0)                     # 0 maritime coast -> 1 continental interior
T_clim   = T_mean + (A_mar + A_cont · c_cont) · s_year        # e.g. T_mean = 10.5 °C, A_mar = 6.5 K, A_cont = 5.0 K
ΔT_diurn = (A_d,mar + A_d,cont · c_cont) · (1 - 0.72 · C_eff) · f_season(s_year)
```

Representative temperate coastal band (e.g. North Atlantic / Pacific Northwest / North Sea latitude $50^\circ\text{ N}$):
- **Coastal winter:** mean $+4\,^\circ\text{C}$ (cold outbreaks to $-10\,^\circ\text{C}$, mountains at $1\,500\text{ m}$ to $-22\,^\circ\text{C}$).
- **Coastal summer:** mean $+17\,^\circ\text{C}$ (warm inland afternoons $+28\text{ to }+34\,^\circ\text{C}$).
- **Diurnal thermal phase:** Driven directly by the surface energy balance ([`weather-radiation.md`](weather-radiation.md) §3)
  plus synoptic air-mass advection, naturally placing daily minimum near sunrise and maximum 2–3 hours past solar noon.

### 2.2 Moving pressure systems (Bjerknes extratropical cyclone life cycle)

At any instant, the padded $512 \times 512\text{ km}$ synoptic domain carries up to `MAX_SYSTEMS = 12` active pressure
centres (`PressureSystem`: lows with $\Delta p_0 \in [-55, -8]\text{ hPa}$ and highs with $\Delta p_0 \in [+6, +32]\text{ hPa}$),
born deterministically on the upwind western boundary from a seeded Poisson arrival process whose storm-track frequency
peaks in autumn/winter and weakens in summer (Wallace & Hobbs 2006, §8.1):

1. **Pressure field (Gaussian-Rankine vortex superposition):**
   ```text
   p_sl(x, z, t) = p_0 + Σ_k Δp_k(t) · exp(-r_k² / (2 R_k²))
   ```
   where $r_k = |\mathbf{x} - \mathbf{x}_k(t)|$ and scale radius $R_k \in [90\text{ km}, 260\text{ km}]$. Each system
   advects eastward along a slowly meandering jet steering flow $\mathbf{u}_{\text{steer}}(t)$ ($8\text{–}18\text{ m/s}$,
   crossing the $128\text{ km}$ island in $2\text{–}4.5\text{ hours}$ for fast fronts or lingering $12\text{–}36\text{ hours}$
   under blocking highs) while evolving its amplitude $\Delta p_k(t)$ along a smooth cyclogenesis–maturity–filling curve
   (Bjerknes & Solberg 1922).
2. **Attached fronts (`FrontBand`, up to 2 per low):**
   Every cyclonic low ($\Delta p_k < -10\text{ hPa}$) spawns a leading **warm front** (broad $35\text{–}50\text{ km}$
   baroclinic zone ahead of the warm sector) and a trailing **cold front** (sharp $10\text{–}20\text{ km}$ squall band
   sweeping counterclockwise around the low until occlusion when the faster cold front catches the warm front). Across a
   front of signed normal distance $s_f$ and half-width $w_f$, air-mass temperature anomaly $\Delta T_{\text{air}}$,
   moisture convergence, vertical uplift $w_{\text{syn}}$, and wind veer shift smoothly via $\frac{1}{2}(1 + \tanh(s_f / w_f))$.
   As built (2026-12-23, `driver/fronts.rs`, `driver/system.rs`, decision §1196): from half its life on a low's cold front runs up its
   warm one from the centre out, at a third of the steering speed; and the jet's meander carries each system up to 4 m/s north or south.

### 2.3 Geostrophic and boundary-layer surface wind (feeding `kn-atmo`)

From the synoptic sea-level pressure gradient $\nabla p_{\text{sl}}$ and Coriolis parameter
$f = 2 \Omega_E \sin\phi_0$ ($\Omega_E = 7.2921159 \times 10^{-5}\text{ rad/s}$; at $\phi_0 = 50^\circ\text{ N}$,
$f = 1.1172 \times 10^{-4}\text{ s}^{-1}$; Holton & Hakim 2013, §2.4):

```text
Geostrophic wind:    v_g = (1 / (ρ_0 · f)) · (k̂ × ∇p_sl)       # parallel to isobars, low on left (NH)
Gradient curvature:  v_gr = v_g · 2 / (1 + √(1 + 4 v_g / (f R_c)))   (cyclonic R_c > 0 slows; anticyclonic speeds, clamped)
Surface 10 m wind:   v_10 = c_drag · Rot(α_cross) · v_gr + v_sea_breeze(x, t)
```

- **Surface friction reduction & cross-isobar inflow (Stull 2017, ch. 10; WMO No. 8):**
  - Over open ocean: $c_{\text{drag}} = 0.78$, cross-isobar backing angle $\alpha_{\text{cross}} = 12^\circ$ toward low pressure.
  - Over smooth land: $c_{\text{drag}} = 0.55$, $\alpha_{\text{cross}} = 25^\circ$ (blended smoothly by `coast_dist_km`).
  - **Sea/land breeze:** On low-wind clear summer afternoons ($\Delta T_{\text{land-sea}} > 3\text{ K}$), a mesoscale
    onshore sea breeze ($2\text{–}6\text{ m/s}$ penetrating $15\text{–}25\text{ km}$ inland; Simpson 1994) adds smoothly
    along $-\nabla(\text{coast\_dist})$, reversing to a gentle offshore land breeze at night.
- **Exact hand-off to `kn-atmo` (`air-water-atmosphere.md` §1.2, §3.1):**
  `kn-weather-synoptic` publishes $(\Delta p_{\text{sl}}, \Delta T_{\text{sl}}, L_{\text{local}}, \text{RH}, \mathbf{v}_{10},
  \text{gust\_intensity}, \text{LWC}, \text{MVD})$ directly into `kn-atmo`'s synoptic grid. `kn-atmo` then applies
  ISO 2533 altitude physics, the log ABL profile $s_{\text{bl}}(z_{\text{agl}})$, Jackson–Hunt ridge speedup, building
  shelter, discrete `1 − cos` gusts, and Dryden turbulence — **zero duplication**.

---

## 3. Moisture, three-layer clouds and orographic precipitation

### 3.1 Lifting condensation level (LCL) and atmospheric humidity

Surface air parcel temperature $T_s$ and dew point $T_d$ (via Alduchov & Eskridge 1996, matching `air-water-atmosphere.md`
§2.1 and `validation.md` `PNE-05`) determine the **lifting condensation level** (Bolton 1980, eq. 22, the relative-humidity form used below; Espy's rule
$z_{\text{LCL}} \approx 125\,(T - T_d)$ within $2\,\%$):

```text
T_LCL = 1 / (1 / (T - 55.0) - ln(max(RH, 0.01)) / 2840.0) + 55.0
z_LCL = max(0.0, (T - T_LCL) / Γ_d)                 with Γ_d = g_0 / c_p = 0.00976 K/m
```

When a moist air mass cools nocturnally or is lifted by a front or mountain slope until $T \le T_d$, excess vapour
condenses into cloud liquid/ice water content or ground-level fog.

### 3.2 Three-layer cloud field (driving both radiation and volumetric clouds)

To feed both physically accurate radiative transfer (`weather-radiation.md`) and raymarched volumetric clouds (`PLAN.md`
§21.2) without a 3D CFD grid, every coarse cell stores **three physical cloud layers** plus a convective tower channel
(WMO *International Cloud Atlas* definitions). As built (2026-12-23, `tower.rs`, decision §1196) the towers' tops come from the
convective energy, 6 km at 400 J/kg to 12 km at 2,400, over up to two fifths of the low deck:

| Layer | Typical base–top AGL | Synoptic driver | Cloud cover $c_k \in [0, 1]$ | Liquid/Ice Water Path ($\text{g/m}^2$) | Optical & physics role |
| --- | --- | --- | --- | --- | --- |
| **Low (`L0`)** | $\max(z_{\text{LCL}}, 150\text{ m})$ to $2.0\text{ km}$ | High BL humidity, warm-sector stratus, cold-front cumulus/nimbostratus, orographic cap | From $\text{RH}_{925}$, frontal uplift, and convective buoyancy | $50\text{–}800$ (up to $2\,000$ in storm Cb) | Primary rain/snow generator, heavy sun blocking, low-altitude icing LWC |
| **Mid (`L1`)** | $2.5\text{ km}$ to $6.0\text{ km}$ | Warm-front upglide (altostratus), post-frontal altocumulus | Broad pre-frontal sheet ahead of warm front | $30\text{–}350$ | Diffuses sunlight into overcast grey, seeds stratiform rain/snow |
| **High (`L2`)** | $7.0\text{ km}$ to $11.5\text{ km}$ | Approaching warm-front cirrus shield, convective anvil outflow | $100\text{–}250\text{ km}$ ahead of low (visual forecast cue!) | $5\text{–}60$ (ice crystals) | High halo/wispy clouds warning players of an approaching front 6–12 h early |

**Supercooled icing environment for `kn-atmo` (§2.2):** Whenever an aircraft or mountain peak sits inside layer `L0` or
`L1` (or inside freezing rain below the melting layer) at $T \in [-40\,^\circ\text{C}, 0\,^\circ\text{C}]$, supercooled
$\text{LWC} = (\text{LWP}_k / \Delta z_k) \cdot f_{\text{liquid}}(T)$ (where $f_{\text{liquid}}(T)$ tapers from $1.0$ at
$0\,^\circ\text{C}$ to $0.0$ at $-40\,^\circ\text{C}$ homogeneous freezing, per FAA 14 CFR Part 25 Appendix C / EASA
CS-25 Appendix C) and droplet diameter $\text{MVD} \in [15, 40]\,\mu\text{m}$ (stratiform $20\,\mu\text{m}$, freezing
rain/drizzle SLD up to $200\,\mu\text{m}$) pass straight into `AtmoSample`.

### 3.3 Orographic enhancement and rain shadows (Smith & Barstad 2004; Roe 2005)

On Kinetic's $128\text{ km}$ island with a coastal mountain range (`PLAN.md` §12.4), moist maritime wind forced up the
windward slopes cools adiabatically and produces markedly heavier rain/snow on the windward side and a drier rain shadow
on the lee side:

```text
w_orog = v_10 · ∇z_g                                      # forced vertical uplift (m/s)
R_orog = c_cond · ρ_v(T, RH) · max(w_orog, 0) · η_fall    # windward condensation rate (kg/(m²·s) = mm/s)
```

with a smoothed $8\text{ km}$ advection lag (hydrometeor fallout timescale $\tau_f \approx 600\text{ s}$) and leeward
adiabatic warming/drying (föhn effect: $\Delta T_{\text{fohn}} \propto \max(0, -w_{\text{orog}}) \cdot (1 - \Gamma_m/\Gamma_d) \cdot \Delta z$)
applied along the coarse grid in a single $O(N)$ upwind relaxation pass at `1 Hz`.

### 3.4 Precipitation type discrimination and drop-size physics

Precipitation rate $R = R_{\text{front}} + R_{\text{conv}} + R_{\text{orog}}$ ($\text{mm/h}$ liquid-water equivalent,
LWE) is classified at every query point using the vertical temperature profile (surface temperature $T_s$, wet-bulb
temperature $T_w$, and elevated warm-nose energy $E_{\text{warm}}$ across a warm-front inversion — Bourgouin 2000,
*Weather and Forecasting* 15(5); Matsuo & Sasyo 1981):

| Phase (`PrecipKind`) | Physical condition | Hydrometeor properties |
| --- | --- | --- |
| **None** | $R < 0.05\text{ mm/h}$ | Clear / dry |
| **Drizzle** | Low stratus, $0.05 \le R < 0.5\text{ mm/h}$, $T_w > 0.5\,^\circ\text{C}$ | Small drops ($D_0 \approx 0.3\text{ mm}$, $v_t \approx 1.2\text{ m/s}$), mist |
| **Rain** | $R \ge 0.5\text{ mm/h}$, $T_w > 1.2\,^\circ\text{C}$ (no refreezing cold layer) | Marshall–Palmer (1948) $N(D) = N_0 e^{-\Lambda D}$, $N_0 = 8\times 10^6\text{ m}^{-4}$, $\Lambda = 4\,100\,R^{-0.21}\text{ m}^{-1}$, $v_t \approx 4.5\text{–}8.0\text{ m/s}$ |
| **FreezingRain** | Elevated warm nose ($T_{\max} > 0\,^\circ\text{C}$, melts snow aloft) over sub-zero surface layer ($T_s \le 0\,^\circ\text{C}$) | Supercooled liquid drops freezing on contact into clear glaze ice (`weather-precip.md` §2.4) |
| **Sleet** (Ice Pellets) | Warm nose melts snow partially/fully, deep sub-zero layer ($E_{\text{cold}} > 60\text{ J/kg}$) refreezes drops aloft | Hard translucent ice pellets ($v_t \approx 5\text{ m/s}$), bounces off glass |
| **WetSnow** / **DrySnow** | $T_w \le 1.2\,^\circ\text{C}$ and no deep melting nose aloft (wet snow $T_w \in [-0.5, +1.2]\,^\circ\text{C}$; dry snow $T_w < -0.5\,^\circ\text{C}$) | Snowflakes ($v_t \approx 1.0\text{–}1.6\text{ m/s}$), density from Hedstrom & Pomeroy (1998) |
| **Hail** | Deep convective storm core ($\text{CAPE}_{\text{proxy}} > 1\,200\text{ J/kg}$, $R_{\text{conv}} > 35\text{ mm/h}$) | Solid ice stones ($D = 8\text{–}25\text{ mm}$, $v_t = 12\text{–}22\text{ m/s}$), impacts glass & soft panels (`damage-wear`) |

The grid's cells never rain so hard; as built (decisions §599) hail falls in the shaft of a storm's downburst
(`WeatherWorld::hail`), up to the size the storm's updraft carries.

---

## 4. Visibility, fog and mist

Meteorological Optical Range (MOR, $V$ in metres) follows **Koschmieder's law** at the standard WMO/ICAO 5 % luminance
contrast threshold $\varepsilon_K = 0.05$ (WMO No. 8, Part I ch. 9; ICAO Annex 3):

```text
V = -ln(0.05) / β_ext = 2.99573 / β_ext
β_ext = β_rayleigh + β_haze(RH) + β_precip(R, kind) + β_fog(LWC_fog) + β_blow_snow(u, snow)
```

Each extinction term (in $\text{m}^{-1}$) is physically grounded:
1. **Clean air & hygroscopic haze:** $\beta_{\text{rayleigh}} = 1.2 \times 10^{-5}\text{ m}^{-1}$ (clear visibility $\sim 60\text{ km}$);
   hygroscopic aerosol swelling rises smoothly as $\text{RH} \to 98\,\%$ (Hänel 1976; Koschmieder haze down to $3\text{–}8\text{ km}$).
2. **Precipitation extinction:**
   - *Rain (Marshall–Palmer geometric optics limit $Q_{\text{ext}} = 2$):*
     $\beta_{\text{rain}} = \pi N_0 / \Lambda^3 = 3.649 \times 10^{-4} \cdot R^{0.63}\text{ m}^{-1}$ ($R$ in $\text{mm/h}$),
     giving $V = 4.6\text{ km}$ in light rain ($2.5\text{ mm/h}$), $1.9\text{ km}$ in heavy rain ($10\text{ mm/h}$), and
     $700\text{ m}$ in a cloudburst ($50\text{ mm/h}$).
   - *Snowfall (Rasmussen et al. 1999, *J. Appl. Meteor.* 38(10)):* Snowflakes have far larger cross-section per unit
     LWE than rain: $\beta_{\text{snow}} = 1.9 \times 10^{-3} \cdot R_{\text{LWE}}^{0.75}\text{ m}^{-1}$ (dry snow $2.5\text{ mm/h}$
     LWE $\approx 3\text{ cm/h}$ drops visibility to $\sim 800\text{ m}$; blizzard $10\text{ mm/h}$ to $\sim 280\text{ m}$!).
3. **Fog (radiation & coastal advection, Kunkel 1984):**
   Liquid water content $W_{\text{fog}}$ ($\text{g/m}^3$) condenses when local air cools to $T - T_d \le 0.5\text{ K}$ in
   low-lying valleys (radiation fog, decaying above valley inversion depth $h_{\text{inv}} \approx 30\text{–}120\text{ m}$
   and dissipating as morning wind/sun heats the ground) or along cool coastlines under moist onshore flow (advection
   harbour fog, `PLAN.md` §21.4 "a harbour in fog"):
   ```text
   β_fog = 0.1447 · W_fog^0.88      (m⁻¹; Kunkel 1984: W_fog = 0.15 g/m³ -> β = 0.027 m⁻¹ -> V ≈ 110 m!)
   ```
4. **Blowing / drifting snow (Pomeroy & Male 1988; Tabler 1979):**
   When loose dry snow sits on the ground ($\rho_{\text{snow}} < 220\text{ kg/m}^3$) and 10 m wind exceeds saltation
   threshold $u_{\text{th}} \approx 7\text{ m/s}$, visibility near ground ($z_{\text{agl}} < 10\text{ m}$) drops as
   $\beta_{\text{blow}} \propto (u_{10} - u_{\text{th}})^3 \cdot \exp(-z_{\text{agl}} / 3.0)$, producing authentic
   blizzard whiteout on exposed mountain passes while calmer valleys stay clearer.

---

## 5. Time skip and deterministic forecasting

### 5.1 Time skip (`PLAN.md` §12.3, §17.6a)

When the player sleeps 8 hours, waits for a storm to pass, or fast-forwards days/weeks:
- `kn-weather-synoptic` **never** steps at 240 Hz; it advances the synoptic driver in exact deterministic
  `Δt_skip_sub = 600 s` (10-minute) sub-steps (the same sub-step used in normal play, accumulating exact fractional
  remainder so a 24-hour skip produces the **exact same synoptic state** as 24 hours of real-time simulation!).
- **The full grids are not evaluated at each sub-step** (pre-validation 2026-12-12). Only the synoptic driver (about
  4 KB) advances at 10-minute sub-steps. The per-cell totals (accumulated rainfall, snowfall, freeze–thaw crossings,
  mean solar energy, evaporation) accumulate in **closed form along each system's track**, or on a 64 × 64 skip grid at
  1-hour sub-steps; the full grids are evaluated once at the end; fine-grained state is evaluated only where something
  the player owns or uses lies (sites, roads in use, catchments). The totals are handed in one batch to
  `kn-weather-surface`, `kn-terrain` (for moisture, frost depth, snowpack and slow shallow-rut healing per `terrain.md`
  §10.2 Q5), `kn-water-surface` (river stage & tides; no new creeks are carved during a skip, accepted 2026-12-12 in
  `docs/fidelity.md`, `air-water-hydro.md` §2.4), and `kn-storage` (`machines-storage.md` §5.3).
- **Performance:** with full grids at every sub-step a 24-hour skip would be 144 × 26–78 ms = **4–11 s** (the first
  claim, under 0.8 ms, was off by about 10⁴), and a year 30–90 minutes. With the method above the target is a 24 h
  skip in under 50 ms (WTH-19); measure it.
- **Equivalence with real-time play** (WTH-06) then holds for the driver exactly and for the integrated totals within
  the closed-form integration's stated tolerance, not to the grid's last bit.

### 5.2 Deterministic forecast generator (72-hour rolling outlook)

Because synoptic motion is deterministic, Kinetic provides real, actionable forecasts (`PLAN.md` §23.3, `weather.md` §4):
- Once per simulated hour (or on opening the weather/dispatch screen), `kn-weather-synoptic` clones its lightweight
  `SynopticDriver` (`~4 KB`, zero grid copy) and propagates it forward $+1, +3, +6, +12, +24, +48, +72\text{ h}$ at
  designated forecast stations (base, airports, ports, mountain pass, active contract site).
- To match real meteorological forecast skill (perfect at $0\text{ h}$, slight timing/amplitude uncertainty at $48\text{–}72\text{ h}$
  that tightens as a storm approaches!), a deterministic seeded perturbation $\epsilon(\text{world\_seed}, \text{issue\_hour}, \Delta t_{\text{lead}})$
  with standard deviation growing linearly with lead time ($\sigma_T \approx 0.5\text{ K/day}$, $\sigma_u \approx 1.2\text{ m/s/day}$,
  $\sigma_{\text{timing}} \approx 1.0\text{ h/day}$) is added to the displayed forecast only — never to the true weather!
- Outputs both **plain-language forecasts** (default layer: "Gales & heavy rain from 14:00 — high winds at crane site")
  and **ICAO METAR/TAF + marine Beaufort/pressure trend** (engineering view & airport/radio weather briefings).

---

## 6. Data layout, solver interface and update rates

### 6.1 Coarse grid & query structs

```rust
/// Compact synoptic cell on the 256 x 256 world grid (32 bytes, 2.0 MiB total).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct SynopticCell {
    pub p_sl_offset_pa: f32,    // Δp_sl relative to 101,325 Pa
    pub t_sl_offset_k: f32,     // ΔT_sl relative to 288.15 K
    pub rh_surface: f32,        // [0, 1]
    pub wind_10m_xz: [f32; 2],  // m/s reference 10 m open-terrain wind (feeding kn-atmo)
    pub precip_mm_h: f32,       // total liquid-water-equivalent rate
    pub cloud_l0_l1_l2_cb: u32, // 4 x u8 packed [low, mid, high, convective_tower] 0..255
    pub vis_lwc_kind_flags: u32,// packed visibility log, supercooled LWC, PrecipKind, fog flag
}

/// Complete point weather sample returned by O(1) bilinear lookup (read-only, parallel).
#[derive(Clone, Copy, Debug)]
pub struct WeatherSample {
    pub p_sl_pa: Pascals,
    pub t_air_k: Kelvin,
    pub t_dew_k: Kelvin,
    pub rh: f64,
    pub wind_10m: DVec2,
    pub gust_intensity: f64,           // [0, 1] storm gust/turbulence driver for kn-atmo
    pub cloud_cover: [f64; 3],         // low, mid, high fractional cover [0, 1]
    pub cloud_base_agl: [Meters; 3],
    pub lwp_kg_m2: [f64; 3],           // liquid/ice water path per layer
    pub lwc_supercooled: KilogramsPerCubicMeter,
    pub mvd_um: f64,
    pub precip_rate_m_s: f64,          // LWE precipitation flux (m/s)
    pub precip_kind: PrecipKind,
    pub visibility_m: Meters,          // Koschmieder MOR
    pub fog_lwc_g_m3: f64,
    pub cape_proxy_j_kg: f64,          // feeds kn-weather-lightning flash rate
    pub sea_fetch_m: Meters,           // feeds kn-water-surface JONSWAP
    pub swell_hs_m: Meters,            // residual ocean swell height after storms
}
```

### 6.2 Cadence, CPU cost and memory

| Component | Update cadence | Cost (P-core work) | RAM |
| --- | --- | --- | --- |
| `SynopticDriver` (12 systems + fronts + season) | `1/60 Hz` (every 14,400 steps) | `< 0.005 ms` | `4 KB` |
| $256 \times 256$ `SynopticCell` grid + orographic pass | `1 Hz` of simulated time, **spread over the 240 steps** in a fixed row schedule (1/240 of the rows a step) | **13–39 ms of work a second** (estimate: 200–600 ns a cell for 12 Gaussian systems, 2–24 front `tanh`, Magnus, Bolton and Koschmieder); the first `~0.06 ms` was about 1 ns a cell, not possible with these transcendentals | `2.0 MB` |
| Static climate/terrain elevation-slope cache ($256 \times 256$) | Baked once at map load | `0 ms` runtime | `0.5 MB` |
| Bilinear `sample_weather(x, y, z)` | `240 Hz` / `60 Hz` / `1 Hz` (read-only) | `~35 ns` scalar | `0 B` heap |
| 72-hour forecast station evaluator (16 stations) | `1/3600 Hz` or UI demand | `< 0.25 ms` | `16 KB` |

Total `kn-weather-synoptic` RAM: **`≤ 2.6 MB`** (for 128 km or 512 km).

The `sample_weather` figure (~35 ns) is a bilinear read and stands. **Caching each system's contribution and updating
only cells where it changed by more than a tolerance is required** (decided 2026-12-12, `docs/decisions.md` §27): the
uncached tick is 0.11–0.33 ms of wall a frame at 4.0 P-units with the radiation and surface grids, and the weather row
is 0.30 ms (`consistency.md` §3.1). WTH-20 tests it.

**As built (2026-12-18, plan 1.30 part 3a; `docs/decisions.md` §368).** `kn-weather-synoptic` (weather group, rank
11) holds the closed-form laws the grid will call, with no driver or grid yet: `wind` (`coriolis`, `geostrophic`,
`gradient_wind`, `surface` blending sea and land drag and backing), `moisture` (Bolton's `condensation`, Espy, Stull's
2011 `wet_bulb`, `moist_lapse`), `visibility` (`range` by Koschmieder, `rain` as π N₀ / Λ³ exactly, `snow`, `fog`),
`phase` (`areas` as Bourgouin's c_p ∫ (T − T₀) d ln θ in closed form on each linear piece of a sounding, and `classify`)
and `orographic::along`, a line of cells downwind. WTH-01 to 05 pass. Differences from the text above: the Coriolis
floor is sign(φ) max(|f|, f_min), not √(f² + f_min²), which moved f by 0.9 % at 50° N and failed WTH-01; a warm nose
melts snow from 2 J/kg (Bourgouin) and its drops refreeze into sleet past 60 J/kg of cold below (this text's value);
orographic rain is Smith and Barstad's upslope source with the two delays and no airflow dynamics, the air saturated
in the share RH of the column, and the föhn is (Γ_d − Γ_m) times the saturated lift times the share of the condensate
that fell. Haze and blowing snow give no extinction yet, as this text gives them no coefficient. Next (part 3b): the
seeded driver, the grid, the time skip and WTH-06.

**As built (2026-12-18, plan 1.30 part 3b; `docs/decisions.md` §369).** `driver` holds the seeded lows and highs
(`SynopticDriver`, stepped in exact 600 s sub-steps after a ten-day spin-up, `advance_to` the same in play and in a
skip), `climate` the short year and the coast's seasons, and `grid` the air at a place (`sample`) and over the map
(`Grid`, rows split over threads, read between centres). Differences from the text above: scale radii are 300 to
700 km for lows and 800 to 1400 km for highs, and never less than what keeps the steepest gradient at 5 hPa per
100 km round a low (2.5 under the mild cap) and 1.5 round a high, since the 90 to 260 km above gave geostrophic winds
of up to 270 m/s; there is no fixed 512 km domain, as lows are born three radii and highs two west of the map and die
as far east; a 5 m/s westerly slope sits under them; the mild cap holds lows to 22 hPa. Fronts, clouds, showers,
fog and the warm nose that turns snow to freezing rain or sleet are simple weights round each low (`driver::fronts`),
tuned by eye on a ten-day probe. Still to build: the orographic pass on the grid, the sea breeze, the skip's
accumulated totals, the forecast and the packed cell; WTH-19, WTH-20 and the grid-tick budget wait for the speed pass.

**As built (2026-12-22, plan 1.32; `docs/decisions.md` §575).** The hills' rain and föhn are found over the whole map
(`orographic::rain`, two carried delays solved upwind), once a driver's sub-step on 2 km cells (`grid::relief`), with the lee
wind of a hydrostatic mountain wave (`orographic::flow`; Queney 1948, Smith 1979) and the sea and land breezes (`breeze`).

**As built (2026-12-22, plan 1.32; `docs/decisions.md` §698).** `forecast::Forecast::issue` runs a copy of the driver and of the
hills' marks ahead (`Grid::ahead`) and adds §5.2's error after, so without it the forecast is to the bit the weather that comes;
`forecast::words` gives it in plain words and `forecast::report` as a METAR, a TAF and the barometer's trend.

The warm nose aloft is 10 K at the front's full weight (§382), not 6: WTH-04's own sounding, +3 °C at 800 m over
−2 °C, is 10.2 K above the standard lapse, and at 6 K the grid never made freezing rain.

---

## 7. Validation cases and edge cases

### 7.1 Validation cases (`WTH-01` to `WTH-06`, `WTH-19` and `WTH-20`)

All eight cases run in **CI** (`< 30 ms` total, plus WTH-19's 24 h skip):

| ID | Test case | Inputs | Expected values | Source | Tolerance |
| --- | --- | --- | --- | --- | --- |
| **WTH-01** | **Geostrophic & surface wind balance** | Latitude $50^\circ\text{ N}$, $\rho = 1.225\text{ kg/m}^3$, straight isobar gradient $2.0\text{ hPa}/100\text{ km}$ ($0.002\text{ Pa/m}$) | $f = 1.1172 \times 10^{-4}\text{ s}^{-1}$, $v_g = 14.614\text{ m/s}$ parallel to isobars (low to left); over-sea $v_{10} = 11.40\text{ m/s}$ backed $12^\circ$ toward low | Holton & Hakim (2013) §2.4; Stull (2017) ch. 10 | `≤ 0.1%` speed; `±0.05°` dir |
| **WTH-02** | **LCL height (Bolton / Espy)** | $T = 20.0\,^\circ\text{C}$, $\text{RH} = 60\,\%$ ($p = 101\,325\text{ Pa}$) | $e_s = 2\,333.4\text{ Pa}$, $T_d = 12.00\,^\circ\text{C}$, $z_{\text{LCL}} = 1\,002.3\text{ m}$ (Bolton) vs $1\,000.0\text{ m}$ (Espy) | Bolton (1980) eq. 22; Alduchov & Eskridge (1996) | `≤ 0.5%` vs Bolton |
| **WTH-03** | **Koschmieder visibility in rain & fog** | (a) Rain $R = 2.5, 10, 50\text{ mm/h}$; (b) Fog $W_{\text{fog}} = 0.15\text{ g/m}^3$ | (a) $V = 4\,612\text{ m},\; 1\,926\text{ m},\; 699\text{ m}$ (Marshall–Palmer); (b) $\beta_{\text{fog}} = 0.0272\text{ m}^{-1} \Rightarrow V = 110.1\text{ m}$ | WMO No. 8; Marshall & Palmer (1948); Kunkel (1984) | `≤ 0.5%` |
| **WTH-04** | **Precipitation phase discrimination** | Sweep surface $T_s \in [-8, +6]\,^\circ\text{C}$ with (a) standard $-6.5\text{ K/km}$ lapse, (b) warm nose $+3\,^\circ\text{C}$ at $800\text{ m}$ over $-2\,^\circ\text{C}$ surface | (a) Clean transition `DrySnow` → `WetSnow` → `Rain`; (b) Warm nose over sub-zero surface classifies `FreezingRain` (shallow cold layer) and `Sleet` (deep cold layer) | Bourgouin (2000) | Exact phase regimes |
| **WTH-05** | **Orographic uplift & rain shadow** | Moist onshore wind $12\text{ m/s}$ ($\text{RH} = 85\,\%$) crossing a symmetric $1\,200\text{ m}$ ridge | Windward precipitation exceeds flat-coast baseline by $\ge 2.0\times$; leeward valley precipitation drops $< 0.5\times$ with föhn warming $\Delta T > 1.5\text{ K}$ | Smith & Barstad (2004); Roe (2005) | Physical ratios & sign |
| **WTH-06** | **Time-skip & seed determinism** | Advance 24 h in (a) real-time 1 Hz ticks vs (b) single 24 h time skip; run at 1 thread and 10 threads | Synoptic grid state hash matches **bit-identically** between 1 and 10 threads, and within `< 1e-6` between continuous ticks and 10-minute time-skip sub-steps | `PLAN.md` §17.4 | `0` bit diff threads; driver bit-identical between ticks and skip; integrated totals within the stated closed-form tolerance |
| **WTH-19** | **Spread tick and skip cost** | The 1 Hz tick spread over 240 steps; a 24 h skip | Every step's share within 1/240 of the tick ± one row; a 24 h skip under 50 ms | Budget | measured |
| **WTH-20** | **Changed-cells cache** | W1's front crossing the 256² grid for 600 s, cached against uncached | Every cell within the cache tolerance of the uncached grid (pressure 0.1 hPa, temperature 0.05 K, rain 0.01 mm/h); cached work ≤ 1.2 P-ms a frame (0.30 ms at 4.0 P-units) | Budget (`consistency.md` §3.1) | measured |

### 7.2 Edge cases

- **Equatorial / zero-Coriolis custom modded maps (`PLAN.md` §12.2):** If a mod sets latitude $|\phi_0| < 5^\circ$, Coriolis
  parameter $f$ clamps smoothly via $f_{\text{eff}} = \text{sign}(\phi_0)\sqrt{f^2 + f_{\min}^2}$ ($f_{\min} = 1.5\times 10^{-5}\text{ s}^{-1}$)
  so $v_g = |\nabla p| / (\rho f)$ never divides by zero.
- **Extreme pressure lows / stacked storms:** Superposed pressure drop clamps smoothly above $920\text{ hPa}$ (deepest
  recorded North Atlantic extratropical cyclone $\approx 914\text{ hPa}$), preventing non-physical negative pressures or
  supersonic geostrophic winds.
- **Outside playable 128 km bounds (aircraft flying past coast):** Grid coordinates clamp gracefully to the boundary
  halo while still evaluating the continuous analytic `SynopticDriver` smoothly up to $512\text{ km}$.
- **Deterministic user weather override (sandbox / photo mode):** If the owner enables weather presets or manual sliders
  (`weather.md` §9.3), the preset sets a deterministic `SynopticOverride` (fixed or slowly drifting target state) that
  feeds the exact same downstream radiation, precipitation, atmosphere and renderer pipelines — never bypassing physics.

---

## 8. References

- Alduchov, O. A., & Eskridge, R. E. (1996). Improved Magnus form approximation of saturation vapor pressure. *Journal of Applied Meteorology*, 35(4), 601–609.
- Bjerknes, J., & Solberg, H. (1922). Life cycle of cyclones and the polar front theory of atmospheric circulation. *Geofysiske Publikationer*, 3(1), 1–18.
- Bolton, D. (1980). The computation of equivalent potential temperature. *Monthly Weather Review*, 108(7), 1046–1053.
- Bourgouin, P. (2000). A method to determine precipitation types. *Weather and Forecasting*, 15(5), 583–592.
- FAA (2020) / EASA (2020). *14 CFR Part 25 Appendix C / CS-25 Appendix C — Atmospheric Icing Conditions*.
- Holton, J. R., & Hakim, G. J. (2013). *An Introduction to Dynamic Meteorology* (5th ed.). Academic Press. ISBN `978-0-12-384866-6`.
- ICAO (2018). *Annex 3 to the Convention on International Civil Aviation — Meteorological Service for International Air Navigation* (20th ed.).
- Kunkel, B. A. (1984). Parameterization of droplet terminal velocity and extinction coefficient in fog models. *Journal of Climate and Applied Meteorology*, 23(1), 34–41.
- Marshall, J. S., & Palmer, W. M. (1948). The distribution of raindrops with size. *Journal of Meteorology*, 5(4), 165–166.
- Matsuo, T., & Sasyo, Y. (1981). Empirical formula for the melting rate of snowflakes. *Journal of the Meteorological Society of Japan*, 59(1), 1–9.
- Pomeroy, J. W., & Male, D. H. (1988). Optical properties of blowing snow. *Journal of Glaciology*, 34(116), 3–10.
- Rasmussen, R. M., Vivekanandan, J., Cole, J., Myers, B., & Masters, C. (1999). The estimation of snowfall rate using visibility. *Journal of Applied Meteorology*, 38(10), 1542–1563.
- Queney, P. (1948). The problem of air flow over mountains: a summary of theoretical studies. *Bulletin of the American Meteorological Society*, 29, 16–26.
- Roe, G. H. (2005). Orographic precipitation. *Annual Review of Earth and Planetary Sciences*, 33, 645–671.
- Simpson, J. E. (1994). *Sea Breeze and Local Winds*. Cambridge University Press. ISBN `978-0-521-45211-3`.
- Smith, R. B. (1979). The influence of mountains on the atmosphere. *Advances in Geophysics*, 21, 87–230.
- Smith, R. B., & Barstad, I. (2004). A linear theory of orographic precipitation. *Journal of the Atmospheric Sciences*, 61(12), 1377–1391.
- Snyder, W. H., Thompson, R. S., Eskridge, R. E., Lawson, R. E., Castro, I. P., Lee, J. T., Hunt, J. C. R., & Ogawa, Y. (1985). The structure of strongly stratified flow over hills: dividing-streamline concept. *Journal of Fluid Mechanics*, 152, 249–288.
- Stull, R. B. (2017). *Practical Meteorology: An Algebra-based Survey of Atmospheric Science*. Univ. of British Columbia. ISBN `978-0-88865-283-6`.
- Wallace, J. M., & Hobbs, P. V. (2006). *Atmospheric Science: An Introductory Survey* (2nd ed.). Academic Press. ISBN `978-0-12-732951-2`.
- WMO (2021). *Guide to Instruments and Methods of Observation (WMO-No. 8)*, Vol. I — Measurement of Meteorological Variables. World Meteorological Organization.

---

## Pre-validation (2026-12-12)

Applied from `docs/research/prevalidate-air-water-weather.md` (§7.4, correction 22). Costs are that report's
estimates from operation counts; none is measured in the real core.
- §1, §6.2: the 256² grid tick is 13–39 ms of work a second (with radiation and surface grids 26–78 ms), spread over
  240 steps in a fixed row schedule; the first 0.06 ms was about 200× low.
- §5.1: time skips advance only the driver, with closed-form per-cell integrals and full grids at the end; the first
  skip figures were off by about 10⁴; skips carve no new creeks (accepted 2026-12-12, `docs/fidelity.md`).
- §7.1: WTH-06 restated for integrated totals; WTH-19 added.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md`, `docs/decisions.md` §27): the tick's wall
cost restated on the one divisor, 4.0 P-units (C2); the changed-cells cache made a requirement with test WTH-20, for the
0.30 ms weather row (C6); WTH-19's per-step bound made consistent with the spread tick; §7.1's heading and count
include WTH-19 and WTH-20 (S3); the time-skip rule recorded as accepted.
