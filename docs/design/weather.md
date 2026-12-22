# Weather and its effects design

Master architecture and cross-cutting specification for Kinetic's regional weather, radiation, surface hydrology, snow/ice,
lightning, renderer/audio hand-offs and gameplay integration (Phase 1h — step 7 of [`docs/PLAN.md`](../PLAN.md) §17.7;
plan sections 7, 12.3–12.4, 17.1a, 17.6, 17.6a, 17.7, 20, 21, 22, 23 and 24).

To keep every design document focused and well under 800 lines, the three domain physics specifications live alongside
this master hub:

| Document | Scope | Key models chosen |
| --- | --- | --- |
| **[`weather-synoptic.md`](weather-synoptic.md)** | Regional weather state, fronts, clouds, visibility & time skip (`kn-weather-synoptic`) | Seed-deterministic baroclinic pressure centres & warm/cold/occluded fronts on a 256 × 256 coarse grid (500 m cells over 128 km; scales to 512 km), geostrophic + friction surface wind feeding `kn-atmo`, 4-season temperate-coastal climatology, Bolton LCL, 3-layer clouds + supercooled LWC, Smith–Barstad orographic rain/shadow, Bourgouin precip phases, Koschmieder/Kunkel visibility & fog, 10-minute deterministic time skip & 72 h forecast generator |
| **[`weather-radiation.md`](weather-radiation.md)** | Sun, sky, irradiance & surface energy balance (`kn-weather-radiation`) | NOAA/Meeus solar & lunar ephemeris ($\le 0.01^\circ$), Kasten–Young air mass, Ineichen–Perez clear-sky + Stephens/Kasten–Czeplak 3-layer cloud transmittance, HDKR tilted POA irradiance (driving `pv_module` / `MKR-01`), Brutsaert + Crawford–Duchon sky longwave, Deardorff force-restore ground/road/bridge surface temperature, parked vehicle solar heating & clear-night radiative cooling, dew & hoarfrost deposition |
| **[`weather-precip.md`](weather-precip.md)** | Rain film, runoff, snow/ice, lightning & cross-domain hand-offs (`kn-weather-surface`, `kn-weather-lightning`) | Gallaway pavement water film depth + Penman drying evaporation, Green–Ampt terrain moisture/puddles + shallow-rut weather healing (`terrain.md` §10.2 Q5) + Nash unit-hydrograph river flood stage, Hedstrom–Pomeroy snow density & Hock energy-balance snowmelt, black ice & Jones/Makkonen freezing-rain glaze, IEC 62305 rolling-sphere lightning attachment + IEC 60099-4 surge arrester & AC flashover coupling, complete subsystem effects matrix |

**Hardware target:** Apple M4 Mac mini (10 CPU cores: 4P + 6E; 16 GB unified memory), 60 fps (`16.7 ms` frame) with
simulation stepped at **240 Hz** (`4` steps/frame), total game memory strictly well under **6 GB**.

**Clean-room rule:** Every dynamical balance, radiative law, pavement/snow equation, lightning standard and validation
tolerance comes from public meteorology/engineering literature and international standards (WMO, ICAO, IEC, IEEE, ISO,
EN, FAA/EASA). Nothing is derived from any other game, and no GPL code or tool is used.

---

## 1. Architecture: one weather driver, zero duplication

Weather sits cleanly **upstream** of Kinetic's existing physical solvers, driving them through narrow typed snapshots
without duplicating any of their equations:

```text
  (world_seed, sim_clock_s)
             │
             ▼
  ┌─────────────────────────────────────────────────────────────────────┐
  │  kn-weather-synoptic (1/60 Hz systems, 1 Hz 256×256 grid)          │
  │  p_sl, T_sl, RH, v_10, clouds[3], LWC, precip, visibility, CAPE    │
  └──────┬──────────────────────┬───────────────────────┬───────────────┘
         │                      │                       │
         ▼                      ▼                       ▼
  kn-weather-radiation   kn-weather-surface      kn-weather-lightning
  (1 Hz sun, POA, L_↓,   (1 Hz road film,        (event-driven EGM
   T_road/bridge/veh,     Penman evap, snow,      rolling sphere,
   dew & hoarfrost)       glaze, river runoff)    surge & flashover)
         │                      │                       │
         └──────────────────────┴───────────────────────┘
                                │
                 kn-couple-weather (couple 21)
        ┌───────────┬───────────┼───────────┬───────────┐
        ▼           ▼           ▼           ▼           ▼
   kn-atmo /    kn-terrain /  kn-tyre /   kn-net-* /  Renderer &
   kn-water     kn-hydro      kn-rail     kn-engine / Audio snapshots
   (ABL, gusts, (moisture,    (wet/ice/   kn-storage  (clouds, fog,
    waves, LWC)  frost, snow,  snow grip,  (AC faults, wetness, rain,
                 ruts, flood)  leaves)     PV, cold)   thunder delay)
```

- **No duplicate wind/turbulence:** `kn-weather-synoptic` provides only the coarse sea-level/10 m synoptic reference
  $(\Delta p_{\text{sl}}, \Delta T_{\text{sl}}, \text{RH}, \mathbf{v}_{10}, \text{gust\_intensity}, \text{LWC}, \text{MVD})$.
  `kn-atmo` ([`air-water-atmosphere.md`](air-water-atmosphere.md)) owns ISO 2533 altitude lapse, moist density, log ABL
  height shear, Jackson–Hunt ridge speedup, `ShelterBox` windbreaks, discrete `1 − cos` gusts, and 240 Hz Dryden
  turbulence.
- **No duplicate hydrology/soil:** `kn-terrain` ([`terrain.md`](terrain.md)) owns 0.125 m fine-patch moisture $S_r$,
  Stefan frost depth $z_f$, snowpack Bekker compaction, puddles (`0–255 mm`), and mass-conserving rut healing.
  `kn-water-surface` ([`air-water-hydro.md`](air-water-hydro.md)) owns the deterministic CPU–GPU FFT ocean, tides, and
  Manning river channels. Weather supplies their boundary fluxes.
- **No duplicate corrosion/fatigue:** Weather supplies wetness duration, wind-borne coastal sea-spray salinity, UV
  irradiance, freeze–thaw cycle counts and lightning Joule energy to `docs/design/damage-wear*.md` (referenced by name
  only; separate subsystem).

---

## 2. Cross-system seams (`PLAN.md` §17.6, §17.6a, §20)

Every physical weather effect in `PLAN.md` §17.6a and §23 flows through one documented seam in `kn-couple-weather`:

1. **Atmosphere & Ocean (`kn-atmo`, `kn-water-surface`):**
   - `1 Hz` write of the $256 \times 256$ synoptic grid slice into `kn-atmo` (zero allocation, pointer/buffer swap).
   - `1/60 Hz` update of offshore wind $(U_{10}, \theta_{\text{wind}}, \text{fetch}, H_{s,\text{swell}})$ into
     `kn-water-surface` JONSWAP/PM cascades and catchment river discharge $Q(t)$ into Manning reaches.
   - Supercooled $(\text{LWC}, \text{MVD})$ drives wing, rotor, pitot and carburettor icing in `kn-aero-*`
     ([`air-water-aero.md`](air-water-aero.md) §2.6).
2. **Terrain, Tyres, Tracks & Rail (`kn-terrain`, `kn-tyre`, `kn-rail`):**
   - `1 Hz` boundary flux `(R_eff, S_eff, E_evap, ṁ_melt, T_ground, weather_heal_flux)` into `kn-terrain` active fine
     patches (mud saturation, Culmann caving, frozen haul roads, spring thaw, shallow-rut healing `< 5 cm` per
     `terrain.md` §10.2 Q5).
   - `kn-couple-terrain` composes `PatchSample`'s `water_depth` (Gallaway $h_w$ on paved cells, terrain's own puddles on
     soil, `Submerged` where `WaterSample` shows open water), `snow_depth` (terrain's own layer, fed by the flux above),
     `surface_temp` ($T_{\text{road}}$/$T_{\text{ground}}$) and black-ice/glaze `rigid_mu_wet` ([`consistency.md`](consistency.md) §2) into `kn-tyre` (Horne hydroplaning, ADAC wet grip, Grosch rubber window) and into
     `kn-rail` (wet/dew/autumn-leaf Polach adhesion). **As built** (`decisions.md` §754):
     `kn_couple_weather::Rails` lays water and the autumn's leaves on the heads a rail network keeps.
3. **Machines, Networks & Solar PV (`kn-engine`, `kn-storage`, `kn-net-*`):**
   - Ambient `(T_air, p, RH)` drives cold-start oil viscosity, glow plugs (`starting_aid`), diesel waxing, DEF freeze,
     battery Arrhenius sag & cold-charge cutoff, wet/snow-packed `air_filter` restriction, pneumatic receiver condensate
     (`PNE-05`) & line freezing, hot-day hydraulic oil thinning, and radiator/intercooler $\varepsilon$-NTU margins.
   - `kn-weather-radiation` feeds HDKR `G_POA` + snow cover into `pv_module` (`MKR-01`) and `WeatherRadiationBoundary`
     solar/longwave fluxes into `kn-net-heat` outer vehicle/building/tank nodes.
   - `kn-weather-surface` feeds IP-rating water ingress conductance into unsealed `distribution_box` /
     `electrical_enclosure` / exposed ignition leads (`PLAN.md` §17.6a).
   - `kn-weather-lightning` feeds IEC 60099-4 arrester clamping energy and insulator flashover arc faults directly into
     `kn-net-ac` (causing real `mv_switchgear` recloser/fuse storm outages!), ground-potential rise into `earthing`, and
     induced surges into unshielded `kn-net-dc` harnesses.
4. **Cranes, Glazing, Wipers, Lamps & Comfort:**
   - Boom-tip **`sensor_air_data`** (cup anemometer + wind vane) samples `kn-atmo` at true boom-tip elevation $z$,
     feeding the cab LMI screen and **ISO 4302 / EN 13000** wind limits while `kn-aero-surface` pushes real boom/load
     sail area.
   - Per-panel **`glazing`** impingement drives **`wiper_system`** wet/dry friction, frozen-blade stall and cleared
     visibility masks; **`washer_system`** freezes with plain water; **`lamp`** fog backscatter & unheated LED snow
     build-up follow `lighting.md`.
   - Wind chill (Osczevski & Bluestein 2005) and WBGT (ISO 7243) expose a clean `ComfortEnvironment` struct for future
     on-foot/cab worker comfort (Phase 1i / Phase 6).

---

## 3. Look and sound hand-off (`PLAN.md` §21 & §22)

The simulation never calls Bevy or audio directly. At the end of each update step, `kn-couple-weather` publishes two
compact, double-buffered, read-only snapshots (`WeatherRenderSnapshot` and `WeatherAudioSnapshot`). Every visual and
acoustic cue derives strictly from solver state (`PLAN.md` R21):

### 3.1 Renderer hand-off (`WeatherRenderSnapshot`, aligned with §21.2 & 60 fps M4 budget)

| Visual feature (`PLAN.md` §21.2) | Data handed from simulation | GPU consumption & M4 1080p High budget |
| --- | --- | --- |
| **Physical sky & sun/moon** | `SolarState` (`sun_dir`, `moon_dir`, `moon_phase`), `DNI`/`DHI` colour irradiance, Linke turbidity $T_L$, Rayleigh/Mie extinction $\beta_{\text{haze}}$ | Bevy's Hillaire LUT atmosphere (`rendering-lighting.md` §1) + sun/moon disc & stars (rendering's target `0.30 ms`) |
| **Volumetric clouds** | `256 × 256` RGBA8 `CloudFieldTex` (`256 KiB` uploaded at `1 Hz`: R = low cover, G = mid cover, B = high cirrus, A = convective tower/LWP) + base/top altitudes + wind advection offset $\mathbf{u}_{\text{cloud}}(t)$ | Half-res temporally reprojected raymarched volumetric clouds (Schneider/Hillaire style) driven directly by `CloudFieldTex` so storm fronts visibly approach from the horizon hours before arrival (**`≤ 1.8 ms`** GPU) |
| **Wetness, puddles, snow & ice materials** | `256 × 256` RGBA8 `SurfaceWeatherTex` (`256 KiB`, `1 Hz`: R = `road_water_mm`, G = `road_ice_mm`, B = `snow_depth`, A = `snow_density`) + fine-patch GPU displacement/puddle atlas (`terrain.md` §10.1) + per-vehicle `wetness`/`frost`/`snow` uniform floats + raindrop ripple intensity $R$ | Layered PBR shader darkens porous albedo, lowers roughness toward mirror specular on wet/black-ice surfaces, blends height-masked puddles with animated rain ripples, layers snow on upward-facing normals (`dot(N, up)` × `s_open`), and draws windscreen droplets + exact `wiper_system` swept arc (**`≤ 0.5 ms`** marginal material cost) |
| **Rain, snow & hail particles** | Local `precip_rate`, `PrecipKind`, `drop_diameter`, `v_rain_3d` (wind slant vector), plus nearby `ShelterBox` AABBs (so rain never clips inside hangars, cabs, or under bridges!) | GPU compute-driven camera-anchored particle volume (`8,192–16,384` streaks/flakes) occluded against a lightweight top-down depth map of roofs/bridges (**`≤ 0.6 ms`** GPU) |
| **Height fog & local fog banks** | Local `visibility_m` ($\beta_{\text{ext}}$), `fog_lwc`, valley inversion top $h_{\text{inv}}$, coastal fog mask, sun scattering phase $g$, lamp cluster volumetric scattering factor | Froxel volumetric fog (`160 × 90 × 64` temporal reprojection) rendering valley radiation fog, harbour advection banks, sun shafts, and real headlamp glare in fog/rain (**`≤ 0.9 ms`** GPU) |
| **Lightning bolts & sky flash** | Active `LightningStrikeEvent` polyline segments (deterministic fractal midpoint-displaced branch geometry from `origin_cloud` to `attachment_pos`), peak intensity decay ($\tau \approx 180\text{ ms}$, multi-stroke flicker), transient sky directional flash irradiance | Additive emissive bolt ribbons + temporary directional/cloud-scatter flash light (**`≤ 0.1 ms`** GPU when active) |

**Total weather GPU budget (1080p High on M4):** the per-feature figures above are this design's first bids (`≤ 4.3 ms`
summed). The renderer's frame table governs: weather's share there is **`≈ 3.05 ms`** target (sky `0.30`, clouds `1.20`,
cloud shadows `0.10`, fog `0.70`, precipitation `0.40`, wet materials `≈ 0.35`), capped by rows 2, 6, 8, 9 and 11 of
`rendering.md` §3.4, inside its `14.0 ms` frame cap ([`consistency.md`](consistency.md) §3.3).

### 3.2 Sound hand-off (`WeatherAudioSnapshot`, aligned with §22.1)

| Acoustic cue | Exact simulation inputs | Synthesis / spatial behaviour |
| --- | --- | --- |
| **Rain on distinct surfaces** | Local `R_eff`, Marshall–Palmer mean drop diameter $D_0(R)$, `PrecipKind` (drizzle/rain/sleet/hail), plus surface material tags around listener (`asphalt`, `steel_cab_roof`, `glazing`, `foliage`, `water`, `gravel`, `corrugated_workshop_roof`) + `cab` acoustic transmission loss (`trim_panel`, open window fraction!) | Material-specific rain layers (metallic drumming on cab/shed roof, glass patter, wet tyre hiss proportional to `h_w` and speed $V$, sharp hail ping) — closing a cab door or driving under a bridge attenuates exterior rain immediately by real shelter occlusion! |
| **Wind & shelter** | Local `kn-atmo` speed $|\mathbf{v}_{\text{air}}|$, gust derivative $d|\mathbf{v}|/dt$, Strouhal wire/lattice whistle frequency ($f = 0.2 u / D$ on cranes, `overhead_line` and masts), foliage rustle | Continuous spatialised wind bed that drops smoothly behind hills/hangars and howls at crane boom height. |
| **Thunder with true acoustic delay** | `LightningStrikeEvent` `(attachment_pos, origin_cloud, peak_current_ka)` + local speed of sound $a(T)$ from `kn-atmo` (`340.3 m/s` at $15\,^\circ\text{C}$, `325.4 m/s` at $-10\,^\circ\text{C}$) | Audio engine schedules the thunder wave arrival at exact propagation delay $t_{\text{delay}} = |\mathbf{p}_{\text{listener}} - \mathbf{p}_{\text{bolt}}| / a(T)$! Near strikes ($< 300\text{ m}$) deliver a sharp high-frequency crack followed by boom; distant strikes ($3\text{–}12\text{ km}$) arrive $9\text{–}35\text{ s}$ later as low-pass-filtered rolling rumble (air absorption $\propto f^2 d$, ISO 9613-1; Ribner & Roy 1982). |

---

## 4. Gameplay, forecasts and two layers over one simulation (`PLAN.md` §24)

### 4.1 Forecasts as real operational information

Because weather is driven by deterministic moving fronts and not random dice rolls, players can **plan like real
operators** (`PLAN.md` §12.3, §23.3):
- **Dispatch & contract planning:** A 72-hour rolling forecast (updated hourly from `kn-weather-synoptic` §5.2) warns of
  approaching storms, freezing rain, blizzards or heatwaves. Players decide whether to complete a concrete pour or
  heavy crane lift before a gale front hits at 15:00, wait out a blizzard via time skip, fit winter tyres/chains, or
  pre-stage a 250 kVA genset before a lightning storm threatens the coastal 11 kV feeder.
- **Crane wind limits & site safety:** Heavy lift contracts honour real site wind limits (read by the crane's own
  `sensor_air_data` anemometer against EN 13000 / ISO 4302). Operating above rated wind speed triggers LMI alarms and
  genuine physics risk (swinging load, boom sideload stress, outrigger lift-off).
- **Storm-response contracts:** Real lightning flashovers, ice-loaded conductors, landslides/cut-wall caves and flooded
  roads generate the career blackout, recovery, snow-clearing and grid-repair contracts organically from the simulation!

### 4.2 Two layers over one simulation (`PLAN.md` §24)

Both layers run the **exact same weather physics** — zero simplified arcade weather:

| Aspect | Default Layer (Plain Game — fun first) | Opt-In Engineering Layer (`Details` / `Instruments`) |
| --- | --- | --- |
| **Weather briefing** | Clean icon + plain summary ("Heavy rain & gusts 50 km/h from 14:00 — slippery roads, unsafe for tall cranes") | Full ICAO METAR/TAF, synoptic isobar map (hPa), pressure tendency ($dp/dt$), sounding ($T/T_d/z_{\text{LCL}}$), 72 h meteogram & forecast uncertainty bands |
| **Driving & operating cues** | Natural visual/audio feedback (wet sheen, wiper spray, fog glare, wind howl, cab amber warning light) + optional plain hint ("Roads icy near bridge — winter tyres help") | Live point-and-read & CSV logger: $G_{\text{GHI}}/G_{\text{DNI}}/G_{\text{POA}}$ ($\text{W/m}^2$), $L_\downarrow$, $T_{\text{road}}$ vs $T_{\text{air}}$, water film $h_w$ (mm), hydroplaning margin $V/V_H$, supercooled $\text{LWC}$ ($\text{g/m}^3$), lightning $I_{\text{pk}}$ & arrester $W$ ($\text{kJ}$) |
| **Solar & building tools** | "Roof solar gets good sun here (~3.4 kWh/day)" | Full solar horizon chart, seasonal tilt optimisation, cold-$V_{\text{oc}}$ safety check, `MKR-01` 24 h energy audit, EN 1991-1-4 / ISO 4302 wind-load calculation sheet |

---

## 5. Monster scenes, budgets and peak memory (`PLAN.md` §17.1a, §17.3)

All five monster scenes (**W1–W5**) run as headless benches in `kn-stress` and interactive views in `--lab weather`,
measured in release mode on the Apple M4 Mac mini (4 P + 6 E cores; the simulation has about 4.0 P-units in the game frame, under the background-load harness, `consistency.md` §3.1; 16 GB RAM, 60 fps = `16.7 ms` frame, 240 Hz = 4 steps/frame,
strictly well under the **6 GB** total RAM ceiling).

### 5.1 Scene definitions

| ID | Scene | Size at 1× (aligned with §17.1a 100× bar) | What it stress-tests |
| --- | --- | --- | --- |
| **W1** | **128 km Island Moving Storm Front + 100 Vehicles** | Full $128 \times 128\text{ km}$ ($256 \times 256$ grid) crossed by a deep $972\text{ hPa}$ cyclone + warm/cold fronts + orographic mountain rain + **100** pickup/truck vehicles driving wet/puddled/rutted roads with active wipers, lamps, aero crosswind gusts & `kn-terrain` mud | Synoptic grid advection, Gallaway film & Penman drying, 100× vehicle wetness/glazing/wiper/tyre hydroplaning & mud rutting across moving rain bands |
| **W2** | **Blizzard on a Construction Site** | Heavy snow ($15\text{ mm/h}$ LWE, $-14\,^\circ\text{C}$, $22\text{ m/s}$ gusts, blowing snow visibility $< 150\text{ m}$) over an active site with **20** heavy machines (cranes with boom anemometers & icing, snowploughs clearing 0.125 m fine patches, excavators, cold-soaked diesels/batteries) | Snow accumulation/compaction/drifting, snowplough clearing mass conservation, cold-start engine/battery drag, boom-tip anemometer & crane wind load |
| **W3** | **Lightning Storm on the 5,000-Bus Town Power Grid** | High-CAPE thunderstorm (`20` CG strikes/min, `10`× accelerated storm rate) over Stress Scene D (**5,000-bus** 3-phase AC grid, `10,000` overhead line spans & poles, surge arresters, earthing rods, reclosers, substations) + 10 tall cranes | Rolling-sphere spatial target query over 65k targets, surge/arrester clamping, real insulator flashover insertion into `kn-net-ac`, breaker/recloser cascades with **no frame > 16.7 ms** |
| **W4** | **Four-Season Time-Skip & Solar/Thermal Soak** | Full **365-day** accelerated time skip (52,560 × 10-min sub-steps) + **100** parked vehicles (mixed indoor/outdoor) + **100** off-grid `pv_module` + battery systems (`MKR-01` × 100) + 1,000 rutted terrain patches | Time-skip speed & accuracy, solar ephemeris across all seasons, diurnal heating/night frost, bridge-deck freeze, freeze-thaw shallow rut healing, battery calendar ageing |
| **W5** | **Storm Coast Weather Everything-at-Once** | 128 km moving storm + lightning on town grid + mountain blizzard + 100 vehicles + 25 storm boats (JONSWAP coupled) + 10 helicopters (icing + turbulence) + coupled `kn-physics`, `kn-net`, `kn-terrain`, `kn-atmo` | Full multi-domain core integration under simultaneous extreme weather |

### 5.2 Per-frame CPU budgets (at 1×), 1×–8× scaling and peak memory

Weather grid updates run at `1 Hz` of simulated time. **The grid tick is 26–78 ms of work, not 0.06–0.15 ms**
(pre-validation 2026-12-12; estimate from operation counts, none measured in the real core). Each synoptic cell
evaluates 12 Gaussian pressure systems (an `exp` each), 2–24 front `tanh`, a Magnus `exp`, Bolton's `ln` and
Koschmieder: about 200–600 ns a cell, 13–39 ms for 256², with radiation and surface grids adding as much again. The
first figure, about 1 ns a cell, is not possible with these transcendentals. Done in one step it would be an **8–24 ms
spike** of wall time. So the tick is **spread over the second**: 1/240 of the rows each 240 Hz step, in a **fixed row
schedule** (never a "work until time runs out" loop), which is deterministic: 0.43–1.3 P-ms a frame, **0.11–0.33 ms of
wall time at 4.0 P-units** (`consistency.md` §3.1's one divisor). The weather row was raised to **0.30 / 0.40 ms** in
the rebalance of 2026-12-12 (`docs/decisions.md` §27), and **caching each system's contribution and updating only cells
where it changed by more than a tolerance is a requirement**, so the tick holds 0.30 at the top of the estimate.
WTH-19 tests the spread and the skip; WTH-20 tests the cache.

**The "Total Sim" columns leave out the machines** (pre-validation 2026-12-12): W1's 100 vehicles and W5's mixed fleet
carry engines and drivetrains that cost far more than the weather (a pickup-class machine is about 7.25 P-core ms a
frame today against a target of 1.2, `kernels-and-fleets.md`). They are recomputed from the machines' and physics rows,
and the fleets need the machine LOD; the weather columns stand.

Budgets below measure **worst single frame** (including the spread grid tick + lightning flashover step) and **average
frame**:

| Scene | Weather Avg (1×) | Weather Worst (1×) | Total Sim Avg / Worst (1×) | Peak Weather RAM (1×) | Peak Total Process RAM (1× / 8×) | 2× (Weather) | 4× (Weather) | 8× (Weather) | Ratio `8×/1×` |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **W1 — 128 km Front + 100 Vehicles** | **≤ 0.30 ms** | **≤ 0.45 ms** | ≤ 6.5 / 10.5 ms | ≤ 8 MB | ≤ 280 MB / ≤ 1.6 GB | ≤ 0.60 ms | ≤ 1.25 ms | ≤ 2.50 ms | ≤ 8.5× |
| **W2 — Construction Site Blizzard** | **≤ 0.33 ms** | **≤ 0.50 ms** | ≤ 6.0 / 10.0 ms | ≤ 8 MB | ≤ 240 MB / ≤ 1.4 GB | ≤ 0.66 ms | ≤ 1.35 ms | ≤ 2.70 ms | ≤ 8.5× |
| **W3 — Lightning on 5,000-Bus Grid** | **≤ 0.27 ms** | **≤ 0.60 ms** (strike hitch `≤ 16.7 ms` total) | ≤ 4.5 / 11.0 ms | ≤ 10 MB | ≤ 190 MB / ≤ 1.1 GB | ≤ 0.54 ms | ≤ 1.10 ms | ≤ 2.20 ms | ≤ 8.8× |
| **W4 — 365-Day Time Skip + 100 PV/Veh** | **re-set from the skip method below** (the first `≤ 0.8 ms / simulated day`, `≤ 300 ms` a year, is off by about 10⁴ with full grids at every sub-step) | a 24 h skip `≤ 50 ms` (WTH-19) | — | ≤ 9 MB | ≤ 150 MB / ≤ 0.8 GB | re-set with 1× | re-set with 1× | re-set with 1× | ≤ 8.5× |
| **W5 — Storm Coast All-at-Once** | **≤ 0.40 ms** | **≤ 0.75 ms** | **≤ 8.0 / 12.0 ms** (no frame `> 16.7 ms`) | **≤ 12 MB** | **≤ 480 MB / ≤ 2.9 GB** | ≤ 0.80 ms | ≤ 1.65 ms | ≤ 3.30 ms | ≤ 8.3× |

**Time skips advance the driver and integrals, not full grids** (pre-validation 2026-12-12). Evaluating the grids at
every 10-minute sub-step makes a 24 h skip 144 × 26–78 ms = **4–11 s** (against the first claim of under 0.8 ms) and
W4's year 30–90 minutes (against 300 ms). Instead:
- only the synoptic driver (about 4 KB) advances at 10-minute sub-steps;
- per-cell integrals (rain, snow, freeze–thaw count, mean radiation) accumulate in closed form along each system's
  track, or on a 64 × 64 skip grid at 1-hour sub-steps;
- the full grids are evaluated once, at the end;
- fine-grained state is evaluated only where something the player owns or uses lies: sites, roads in use, catchments.

A skip heals ruts (`terrain.md` §2.5) but carves no new creeks: run-time erosion runs only in simulated real time
(`air-water-hydro.md` §2.4). Accepted by the parent agent under the owner's delegation, 2026-12-12 (`docs/fidelity.md`,
accepted additions; `terrain.md` §10.2 Q7).

**Memory safety against the 16 GB machine / 6 GB cap (`PLAN.md` §3.1, `decisions.md` §17):**
- Combined resident memory of all four weather crates (`kn-weather-synoptic` `2.6 MB` + `kn-weather-radiation` `1.7 MB` +
  `kn-weather-surface` `1.3 MB` + `kn-weather-lightning` `2.0 MB` + double-buffered GPU/audio snapshots `≈ 1.5 MB`, two `256 KiB` textures twice plus the rest) is
  **`≤ 13 MB`** at 1× — leaving `> 5.5 GB` free in the 6 GB game budget (and `< 3.0 GB` even at 8× W5 stress!).

**As built (2026-12-18, plan 1.32 part 3; `docs/decisions.md` §382).** `kn_stress::weather` builds W1–W5 on the 256 ×
256 island (a 1400 m mountain in the middle, sea 6 km in from every edge), each started from one seeded system at its
own day and hour: W1 a 976 hPa low over T5's streamed roads; W2 a blizzard over T6's site with 10 boom-tip gauges 45 m
up; W3 a summer thunderstorm over Scene D's town (its 100 feeders laid as 5,000 spans of 30 m over 16 km, every other
feeder guarded by an arrester, 10 cranes beside them) with the storms' pace at 16, so the town takes about 20 strikes a
minute; W4 a 24 h skip read at 1,100 points (100 parked vehicles and 1,000 rutted patches); W5 W1's roads, W3's town and
W2's gauges at once. `cargo run --release -p kn-stress --example weather` times each against the table above and checks
the hash on one thread and ten. Differences from the text: W2's blizzard peaks at 8 mm/h and −11 °C, not
15 mm/h and −14 °C, the deepest this driver makes; the terrain's rain is read at one point per site; Scene D's 400 V
network carries 11 kV line insulation; W4 has no PV, and its ruts do
not heal. First timings here (4 threads, not the
owner's Mac): every scene repeats bit for bit; the weather takes 1.0 to 1.5 ms a frame in W2, W3 and W5; a 24 h skip
takes 216 s, by count most of it the road film's 5 s sub-steps in every cell; the terrain's own cost is unchanged by the
weather. All wait for the speed pass, as does the 4 h W5 soak.

**As built (2026-12-22, plan 1.32; `docs/decisions.md` §551).** W1 and W5 now carry a hundred vehicles: T5's ten and ninety
of C1's pickups on C1's bands of asphalt, gravel, mud and snow at the map's middle, the wind on their panels and a harness
of lamps and wipers for every driver. W5 also has AW6's 25 boats and 10 helicopters 3 km off the west coast, on the sea its
wind has raised (`kn_couple_weather::WindSea`). W4 parks a hundred electric pickups, half in sheds, whose packs fade, whose
chipped panels rust and whose roofs heat and cool each hour of a skip. The mountain blizzard stays W2's, as W5's day is a
summer one.

---

## 6. Strict determinism rules (`PLAN.md` §17.4)

1. **Seed and game clock only:** Weather is a pure deterministic function of `(world_seed: u64, sim_step: u64,
   epoch_offset_s: f64)` plus explicit saved state (`SynopticDriver`, coarse grids, surface states). Zero `SystemTime`,
   zero wall-clock jitter, zero unseeded entropy.
2. **Transcendentals via `libm`:** Every `sin`, `cos`, `tan`, `asin`, `acos`, `atan2`, `exp`, `ln`, `pow`, `sqrt`, `tanh`
   calls `kn_math::det` (`libm`). Never platform `f64::sin` or `f64::powf`.
3. **Zero `HashMap` / `HashSet` iteration:** All grids are dense row-major `Vec`s; pressure systems, fronts, catchments,
   vehicles, lightning targets and flashover events live in flat `Vec`s sorted by monotonic IDs (`SystemId`, `TargetId`,
   `VehicleId`). Spatial queries sort candidates by `TargetId` before rolling-sphere evaluation.
4. **Thread-count invariance:** Parallel `1 Hz` grid updates write disjoint row bands (`chunks_exact_mut(256)`). Any
   global reduction (catchment total rainfall, storm flash counts) accumulates in ascending cell index order.
5. **Fixed 5-phase cadence (inside the 240 Hz world step):**
   ```text
   Phase A [1/60 Hz, step%14400==0]  Advance SynopticDriver (pressure centres, fronts, seasons) & Nash catchments.
   Phase B [1 Hz, spread]            Each step, the fixed next 1/240 of the rows: SolarState + SynopticCell + Radiation
                                     + SurfaceWeatherCell; at step%240==0 swap the completed grids and push them to
                                     kn-atmo, fluxes to kn-terrain, sea-state to kn-water-surface.
   Phase C [10 Hz,   step%24==0]     Update vehicle/part surface wetness, glazing film, wiper/washer freeze, PV POA &
                                     WeatherRadiationBoundary heat-network nodes; evaluate lightning flash spawns.
   Phase D [Event]                   On CG lightning strike: deterministic EGM rolling sphere -> arrester/flashover solve
                                     -> commit arc fault to kn-net-ac / surge to kn-net-dc / Joule heat to damage-wear.
   Phase E [60 Hz,   step%4==0]      Publish double-buffered WeatherRenderSnapshot & WeatherAudioSnapshot (read-only).
   ```
6. **Gate proof:** `just stress weather` hashes `(synoptic_grid, radiation_grid, surface_grid, lightning_events,
   coupled_vehicle_poses)` at 1 thread and 10 threads across W1–W5 and asserts **exact 0-bit difference**, plus exact
   save/restore round-trip bit equality and a 4-hour W5 soak test with flat RAM and zero NaNs.

---

## 7. Master validation summary and stated-accuracy table

### 7.1 Validation suite (`20` cases: `18` CI + `2` Gate)

- **Synoptic, Visibility, Tick & Skip (`WTH-01`–`WTH-06`, `WTH-19`, `WTH-20`, 8 CI):** [`weather-synoptic.md` §7.1](weather-synoptic.md#71-validation-cases-wth-01-to-wth-06-wth-19-and-wth-20).
- **Sun, Sky & Surface Energy (`WTH-07`–`WTH-11`, 5 CI):** [`weather-radiation.md` §5.1](weather-radiation.md#51-validation-cases-wth-07-to-wth-11).
- **Precipitation, Snow/Ice, Lightning & Coupled (`WTH-12`–`WTH-18`, 5 CI + 2 Gate):** [`weather-precip.md` §6.1](weather-precip.md#61-validation-cases-wth-12-to-wth-18).

*Offline reference tools (never shipped, strictly permissive):* SciPy / NumPy (BSD-3-Clause) and `pvlib-python`
(BSD-3-Clause) for verifying NOAA/Meeus solar geometry, Ineichen–Perez clear-sky GHI, HDKR POA transposition, Penman
evaporation, and Brutsaert longwave — zero GPL software.

### 7.2 Stated-accuracy table (extension to `validation.md` §5 for the in-game manual)

| Model | What it captures | What it does **not** capture | Stated accuracy (within regime) | Validated by |
| --- | --- | --- | --- | --- |
| **Regional synoptic weather & visibility** (`kn-weather-synoptic`) | Baroclinic fronts & lows/highs, geostrophic/friction surface wind, 4 seasons, Bolton LCL, 3-layer clouds, Smith–Barstad orographic rain/shadow, Bourgouin precip phases, Koschmieder/Marshall–Palmer/Kunkel visibility & fog | 3D primitive-equation NWP dynamics, tornadic supercell mesocyclones, micro-scale urban street-canyon rainfall eddies | Geostrophic & LCL: **±0.5 %**; Koschmieder visibility: **±1 %** vs WMO/Marshall–Palmer; qualitative mesoscale front realism | `WTH-01`–`WTH-06` |
| **Solar ephemeris, sky irradiance & surface energy** (`kn-weather-radiation`) | NOAA/Meeus sun/moon, Kasten–Young air mass, Ineichen–Perez clear-sky, 3-layer cloud attenuation, HDKR tilted POA (`pv_module`), Brutsaert sky longwave, Deardorff ground/road/bridge & parked-vehicle energy balance, dew & hoarfrost | Spectral-resolved radiative transfer, 3D multi-bounce building ray-traced inter-reflections | Solar zenith/azimuth: **±0.02°**; clear-sky GHI & HDKR POA: **±2 %** vs Ineichen–Perez/pvlib; surface steady temp: **±1 K** | `WTH-07`–`WTH-11`, `MKR-01` |
| **Surface wetness, runoff, snow & ice** (`kn-weather-surface`) | Gallaway road water film, Penman evaporation, Nash basin river runoff, Hedstrom–Pomeroy snow density, Hock snowmelt, black ice, Jones/Makkonen freezing-rain glaze, NaCl freezing-point depression | 2D shallow-water street gutter CFD, blowing-snow turbulent snow-crystal sublimation microphysics | Gallaway film, Penman $E$, Hedstrom–Pomeroy $\rho_0$, snowmelt & Jones glaze: **±2 %** vs cited laws | `WTH-12`–`WTH-14`, `WTH-17` |
| **Lightning & electrical surge coupling** (`kn-weather-lightning`) | Price–Rind flash rate, CIGRE peak current, IEC 62305 rolling-sphere attachment, line surge voltage vs BIL, IEC 60099-4 MOV clamping energy, insulator flashover into `kn-net-ac`, earthing GPR | Sub-microsecond EM travelling-wave reflections, stepped-leader plasma channel chemistry, induced EMI inside shielded PCB traces | Striking distance $r_s$, surge $V_{\text{pk}}$, arrester energy $W$: **±1 %** vs IEC 62305 / IEEE 1243 quasi-static equations | `WTH-15`, `WTH-16` |

---

## 8. Crate boundaries, `--lab weather` and phased implementation plan

### 8.1 Crate architecture (`crates/kn-guard/layers.txt`)

Following `PLAN.md` §19.2 and `decisions.md` §9 (strict acyclic ranks, deep crates, files ≤ 800 lines, zero Bevy outside
`game`/`app`), weather forms Layer-2 group `weather` depending **only** on `foundation`, meeting all other solvers
strictly inside `group couple`:

```text
# Additions to crates/kn-guard/layers.txt
group weather uses foundation
# couple, stress, game, app and tool: one set of group lines for every design, in consistency.md §1.2

# crate                  GROUP      RANK
kn-weather-synoptic      weather    10
kn-weather-radiation     weather    11
kn-weather-surface       weather    11
kn-weather-lightning     weather    11
kn-weather               weather    12
kn-couple-weather        couple     21
kn-lab-weather           game       32
```

*Build-speed payoff:* `kn-weather-radiation`, `kn-weather-surface` and `kn-weather-lightning` share rank 11 and cannot
depend on one another — editing lightning surge clamping never rebuilds solar radiation, snowmelt, `kn-physics`,
`kn-terrain`, or `kn-atmo`!

| Crate | Responsibility | Feature folders (≤ 800 lines/file) |
| --- | --- | --- |
| `kn-weather-synoptic` | `SynopticDriver` (lows/highs/fronts/seasons), 256×256 grid, geostrophic wind, Bolton LCL, 3-layer clouds, orographic precip, Bourgouin phases, Koschmieder visibility/fog, time skip, 72 h forecast generator. | `driver/`, `grid/`, `orography/`, `clouds/`, `visibility/`, `forecast/`, `skip/` |
| `kn-weather-radiation` | NOAA/Meeus sun & moon ephemeris, Kasten–Young air mass, Ineichen–Perez clear-sky, cloud attenuation, HDKR tilted POA, Brutsaert longwave, Deardorff surface energy, dew/hoarfrost. | `ephemeris/`, `solar/`, `longwave/`, `surface_eb/`, `dew_frost/` |
| `kn-weather-surface` | Gallaway pavement water film, Penman evaporation, Nash basin runoff hydrographs, Hedstrom–Pomeroy snow & Hock snowmelt, black ice, Jones/Makkonen glaze, road salt, glazing/vehicle wetness, wind-chill/WBGT. | `film/`, `evap/`, `runoff/`, `snow/`, `ice/`, `vehicle_wet/`, `comfort/` |
| `kn-weather-lightning` | Price–Rind flash rate, CIGRE current generator, deterministic spatial target hash, IEC 62305 rolling-sphere attachment, IEEE 1243 line surge & IEC 60099-4 MOV arrester / flashover solver. | `storm/`, `targets/`, `egm/`, `surge/`, `arrester/` |
| `kn-weather` | Thin facade: `WeatherWorld`, 5-phase scheduler, save/restore serialisation, `WeatherSample`/`RadiationSample` queries, render/audio snapshot structs. | `world/`, `snapshot/`, `save/` |
| `kn-couple-weather` | Connects `kn-weather` to `kn-atmo`, `kn-water-surface`, `kn-terrain`, `kn-tyre`/`kn-rail`, `kn-net-*` (AC faults, heat, DC ingress, PV), `kn-engine`/`kn-storage`, `damage-wear` and `sensor_air_data`. | `atmo_link/`, `terrain_link/`, `net_link/`, `vehicle_link/`, `lightning_link/` |
| `kn-lab-weather` | Bevy `--lab weather` interactive benches, live synoptic map, sky/cloud/rain/lightning preview, point-and-read inspector & F3 budget panel. | `benches/`, `overlay/`, `hud/`, `sim/` |

**As built (2026-12-18, plan 1.30 part 4; `docs/decisions.md` §370).** `kn-weather` is weather rank 12, above
`kn-weather-synoptic` (11) and `kn-weather-radiation` (10). `WeatherWorld` runs phase A (the driver's 600 s
sub-steps) and phase B (each second's grid tick spread over that second's physics steps, a fixed slice of rows a step,
read at the tick's own time); `skip` fills the whole grid at once and agrees with the stepped grid bit for bit at each
whole second. `light` gives the sun, the moon, sunlight under the three decks (0.2, 0.1 and 0.02 kg/m² of water at
full cover, Linke 3), moonlight dimmed the same way and the sky's longwave; `snapshot` is phase E. `Saved` holds the
driver's settings, sub-step count and live systems and the grid's last tick. Since plan 1.31 (§371, rank 13) each
row the grid fills also steps its ground's film and snow a second and lets its storms strike; a skip steps the ground
in 600 s stretches and strikes nothing, and `Saved` holds the ground too.

**As built (2026-12-18, plan 1.32 part 1; `docs/decisions.md` §373).** `kn-couple-weather` (couple rank 21) holds five
seams, one module each: `air` (a weather sample as `kn-atmo`'s offsets, humidity, 10 m wind and rain water), `terrain`
(the terrain's rain and drying, and a cell's cover as a `RoadFilm`), `feed` (each loaded fine patch laid once a second
through `Terrain::lay_weather`, snow by its change since the last lay), `grid` (a flashover or a failed arrester as a
line-to-earth fault the breakers clear, the arc going out once its current is cut) and `anemometer` (a cup's horizontal
wind anywhere). Tyres read the film through `PatchSample` and `kn_tyre::road::road_grip`. The other seams of §2 (water
surface, rail, engines' cold soak beyond the intake, PV, heat, ingress, glazing) come with their own crates.

### 8.2 `--lab weather` for the agent player

`kinetic --lab weather` opens six interactive benches (`1`–`6`, `[`/`]` scale, `R` reset, `T` scrubs time of day/season,
`W` cycles Clear / Storm Front / Blizzard / Freezing Rain / Thunderstorm, `V` cycles visual overlays: synoptic isobars →
irradiance/surface temp → water film/black ice → lightning rolling-sphere protection zones, `F3` budget panel):
1. **Bench 1 — 128 km Synoptic Map & Time Skip:** Live animated island relief with moving lows/highs, fronts, rain shadow,
   72 h forecast readout, and instant `+24 h` / `+30 d` time-skip parity check.
2. **Bench 2 — Solar Yard & Thermal Soak:** Tilted `pv_module` off-grid rig (`MKR-01`), black vs white parked pickups
   (outdoor vs inside open/shut hangar), and road-vs-bridge night radiative cooling showing bridge black-ice & hoarfrost.
3. **Bench 3 — Wet, Snow & Ice Proving Ground:** Side-by-side asphalt braking lane (dry / 2 mm rain hydroplaning / black
   ice / salted), clay mud pit saturating under rain, and snowplough clearing drifting snowpack.
4. **Bench 4 — Cold Start & Crane Wind Rig:** $-18\,^\circ\text{C}$ diesel + battery cold-start stand (unassisted vs glow
   plugs + jacket heater) beside a 45 m mobile crane with live boom-tip `sensor_air_data` anemometer & EN 13000 alarm.
5. **Bench 5 — Lightning & Power-Grid Arresters:** High-voltage 11 kV overhead line + substation feeding a town load,
   with toggleable surge arresters, dry vs wet earth rods, and an earthed lightning mast next to an unshielded crane —
   triggering live strikes with visible rolling-sphere zones, breaker trips, and distance-delayed thunder!
6. **Bench 6 — Monster Stress Preview (W1–W5):** Live selector across W1–W5 at `1×–8×` with F3 budgets, RAM readout and
   1-vs-10-thread determinism hash check.

**As built (2026-12-18, plan 1.32 part 2; `docs/decisions.md` §383).** `kn-lab-weather` opens the six benches on
`kn_stress::weather`'s island, drawn as one relief mesh coloured by `V`'s four overlays (pressure, temperature under the
cloud, the ground's water, ice and snow, the rain and the storms), with the boom and mast gauges as red posts and each
strike as a yellow bolt. The panel gives the clock, the frame's time split by side, the centre's weather and the bench's
own readings: the sun and the light on bench 2, the road film, ice and snow on a mud plot on bench 3, the gauges and
their alarm above 9.8 m/s at 20 m and higher on bench 4, the strikes, flashovers, arresters, trips and the last strike's
thunder delay over Scene D's town and its cranes on bench 5, and on bench 6 the budgets against §5.2 and the hash check.
`C` steps benches 1 to 5 through the five kinds of weather, as `W` flies the camera; `T` and `Shift+T` skip an hour and
a day. Not built yet, each named on its bench: the +30 d skip, which
waits for the speed pass, and the RAM readout. Since 2026-12-22 (§694, §696 to §699) bench 1 has a river that rises over its banks and
the 72 h forecast for its ford, and bench 2 the off-grid shed under solar panels, the pickups' windscreens, one parked and one on
the move, and a line of three spans whose poles break.

**As built (2026-12-22, plan 1.32; `docs/decisions.md` §559).** Four benches gained the rigs the plan gives them, drawn
larger than life over the map, the pointer on one reading it. Bench 2 has the yard: pickups black and white in the open,
black in a shed open and shut, a road and a bridge deck, coloured by their temperature and whitened by their frost. Bench 3
has the four braking lanes (`B` brakes again, `N` on worn treads or new) and a snowplough whose lane the wind drifts shut
(`P` ploughs again; §561). Bench 4 has three diesels soaked at the day's
temperature, bare, on glow plugs and with a jacket heater (`K` cranks). Bench 5 has two earthed masts, on dry soil and on
wet, each over a shed, with a crane under neither: `M` brings a round of strokes at 10, 31 and 100 kA in turn, drawn with
the shelter its rolling sphere leaves, and with them two petrol tanks, two sailing boats, on a lake and on the sea, and a
helicopter (§886); `G` takes the town's arresters off or fits new ones, `O` strings an earthed wire over its lines or takes it
down; and the last strike's thunder counts down to the map's centre. Bench 3 also has two roads with a bridge in them, one bare and one gritted in
the night: the next noon the road is clear, the bare deck still iced, and a pickup brakes on to each (`F` lets the night pass again; §922).

**Fixed from the owner's run on the Mac (2026-12-18, `docs/decisions.md` §390).** The panel spells every unit in the
font's own characters; the backdrop follows the sun and the cloud, and bench 2 shows the sun and dims the map at night;
W4 waits for its first skip without a time; precipitation is named in words; bench 3's mud plot is drawn (a kilometre
wide at the centre) and every bench gives its clock's pace; the town's feeders are drawn and `L` strikes the town; the
relief is stretched twelve times and shaded by its slopes.

### 8.3 Phased implementation plan

| Phase / Step | Scope | Exit criteria |
| --- | --- | --- |
| **Phase 1h.1 — Synoptic & Radiation core** | `kn-weather-synoptic`, `kn-weather-radiation`, `kn-weather` facade | `WTH-01`–`WTH-11` green; 256×256 tick `< 0.12 ms`; 24 h time-skip parity verified; 1-vs-10-thread hash identical |
| **Phase 1h.2 — Surface precip, snow/ice & lightning** | `kn-weather-surface`, `kn-weather-lightning` | `WTH-12`–`WTH-16` green; IEC 62305 rolling sphere & MOV arrester clamping verified |
| **Phase 1h.3 — Full coupling, lab & stress gate** | `kn-couple-weather`, `kn-lab-weather`, `kn-stress` scenes W1–W5 | `WTH-17`–`WTH-18` green; W1–W5 budgets & `< 6 GB` RAM met at `1×..8×`; 4 h W5 soak clean; agent player passes all 6 lab benches |
| **Phase 3 — Vertical slice look & sound** | Bevy volumetric clouds, PBR wetness/snow/puddles, froxel fog, GPU rain/snow, lightning flash & spatial rain/thunder audio on 16 km test region | Beauty shots (`PLAN.md` §21.4: dawn, noon, dusk, night rain, snow pass, harbour fog) signed off by owner at 60 fps (weather's `≈ 3.05 ms` share of `rendering.md` §3.4) |
| **Phase 4 — 128 km world & living grid** | Full 128 km climate/orography bake, river Nash catchments, career forecast UI, storm-triggered grid-outage & snow-clearing contracts | Edge-to-edge drive through moving storm front without frame hitch; storm outages & repairs play clean |

---

## 9. Technical risks and open questions

### 9.1 Technical risks

1. **Grid resolution vs sharp coastal/mountain transitions (`500 m` cell):** A steep coastal cliff or narrow mountain
   pass can span less than one 500 m synoptic cell. *Mitigation:* `kn-atmo` and `kn-weather-surface` evaluate exact local
   terrain elevation $y_g$ (from `kn-terrain` Macro LOD 0, `2 m` resolution, passed in by their coupler; neither crate depends on terrain) using hydrostatic lapse adjustment on top of
   the bilinearly interpolated 500 m synoptic cell — so snowline elevation and valley inversion tops hug exact 2 m
   topography with zero blocky 500 m stair-steps!
2. **Lightning flashover frame spike on 5,000-bus AC grid (`W3`):** Inserting an arc fault into `kn-net-ac` modifies
   conductance on a live bus, potentially triggering a sparse refactorisation if topology changes. *Mitigation:* Represent
   insulator flashover as a pre-allocated parallel conductance slot per protected bus (`0 S` normally, `0.2–2.0 S` on
   flashover) so **zero symbolic topology refactorisation** occurs on strike (`< 0.5 ms` numeric update inside the
   affected AC component only!).
3. **Time-skip divergence on coupled moisture/snow:** Skipping 7 days in 10-minute steps must not accumulate snow or
   moisture drift relative to real-time 1 Hz play. *Mitigation:* Both `kn-weather-radiation` (Deardorff implicit 2×2)
   and `kn-weather-surface` (analytic exponential drainage/evaporation) use unconditionally stable step laws tested
   explicitly by `WTH-06` and `W4`.

### 9.2 Technical choices (recommended & decided here)

These are engineering architecture choices with clear physical/performance winners and are **decided as recommended**:

1. **Coarse synoptic grid size (`256 × 256` at `500 m` over 128 km):** Fits in `2.0 MB` (L2/SLC cache friendly on M4),
   and matches `air-water-atmosphere.md` §6.2 verbatim. Its update is 13–39 ms of work a second, spread over 240 steps
   (§5.2; the first figure, `~0.06 ms` across 10 cores, was about 200× low). For future 512 km maps,
   the same `256 × 256` array seamlessly runs at `2 km` synoptic spacing with exact local `2 m` elevation lapse.
   *Decision: Adopted.*
2. **Quasi-static IEC 62305 / IEEE 1243 lightning surge model feeding `kn-net-ac` phasor faults:** Full microsecond
   travelling-wave EMTP simulation is incompatible with a 240 Hz phasor solver and unnecessary for grid protection,
   arrester failure and outage realism. Pre-allocated flashover conductance slots prevent topology refactor hitches.
   *Decision: Adopted.*
3. **Three-layer cloud representation (`L0` low, `L1` mid, `L2` high + convective channel) packed into `256 × 256` RGBA8:**
   Provides physically accurate optical depth for both radiation (`pv_module`, sky cooling) and Bevy's raymarched
   volumetric clouds at `256 KiB` GPU upload per second. *Decision: Adopted.*
4. **Linearly implicit Deardorff 2-layer force-restore for road/bridge/ground temperature:** Captures bridge-deck
   pre-freezing, $+60\,^\circ\text{C}$ summer asphalt and clear-night frost at `0.04 ms` / `1.5 MB` with unconditional
   stability across 10-minute time skips. *Decision: Adopted.*
5. **10-minute (`600 s`) synoptic sub-step for time skips and 72 h forecasts:** Guarantees identical physics across
   real-time play, sleeping/waiting skips and forecast propagation, **for the driver only**; grids are integrated in
   closed form and evaluated at the end (§5.2). *Decision: Adopted, revised 2026-12-12.*

### 9.3 Gameplay questions (decided)

**Answered by the owner on 2026-12-11: see `docs/PLAN.md` §25.** Where §25 is silent, the recommendation below stands.

The physics and solver architecture do not depend on these choices (they are clean configuration knobs), but they
materially shape how the game feels to play. The owner's answers (`PLAN.md` §25): **Q1 option A** (one or two gales a month,
mostly in winter); **Q2** full controls in sandbox, career weather from the world's seed with an optional "mild weather"
cap; **Q3** real strikes (tall metal, cranes and trees first; a near strike knocks an on-foot player out and they recover
at base; steel cabs are safe); **Q4 option B**, a short adjustable year (for example 28 game days a season) with days at
real length. The questions as first asked:

1. **Storm frequency and seasonal harshness in Career mode:** In the default temperate-coastal career climate, how
   frequently should disruptive severe weather occur (gales exceeding crane wind limits, heavy snowstorms, thunderstorms
   causing power outages)?
   - *Option A — Realistic temperate coastal (~1–2 gales/month, snow mostly Dec–Feb in lowlands & Nov–Apr in mountains,
     lightning storms mainly late spring–autumn):* authentic pacing, plenty of clear workdays punctuated by memorable
     storm contracts.
   - *Option B — Compressed dramatic weather (~1 significant storm every 3–5 simulated days):* keeps weather and storm-
     repair contracts frequent during shorter play sessions without requiring long time skips.
2. **Player control over weather (Sandbox vs Career):**
   - In **Sandbox / Builder / Photo mode**, should players have full weather presets and sliders (Clear, Overcast, Rain,
     Blizzard, Thunderstorm, Freezing Rain, Fog, season & time of day) plus a "Pause weather evolution" toggle?
     *(Presumably yes — essential for testing vehicles and taking beauty shots.)*
   - In **Career mode**, should weather be strictly locked to the seeded deterministic simulation (players adapt or use
     sleep/time-skip and forecasts), or also offer an optional difficulty/accessibility setting ("Mild weather" capping
     storm severity)?
3. **Lightning strikes on the player's own vehicles & on-foot player:**
   - A steel cab acts as a real Faraday cage (safe inside, electronics/antennas/tyres at risk). When **on foot** outdoors
     near tall metal objects during a thunderstorm, should lightning be able to strike near/at the player (knocking them
     back / blacking out to base hospital like a crash), or bias rolling-sphere attachment away from the on-foot player
     while keeping full real strikes on cranes, power lines, trees and buildings?
4. **Season length in Career:** Real-time play (`PLAN.md` §12.3) with a 365-day calendar means a player who rarely skips
   days could stay in one season for months of real life. Should a simulated career year be:
   - *Option A:* Full 365 days (authentic astronomy/seasons; players use multi-day time skips or pick a starting season),
   - *Option B:* Compressed seasonal cycle (e.g. 28 or 90 days per year, configurable at new-career creation) while
     keeping diurnal 24-hour days at real 1:1 time?

---

## 10. References

Domain-specific meteorological, solar, hydrological and electrical references are listed in
[`weather-synoptic.md` §8](weather-synoptic.md#8-references),
[`weather-radiation.md` §6](weather-radiation.md#6-references), and
[`weather-precip.md` §7](weather-precip.md#7-references). Cross-cutting references:

- Holton, J. R., & Hakim, G. J. (2013). *An Introduction to Dynamic Meteorology* (5th ed.). Academic Press. ISBN `978-0-12-384866-6`.
- IEC 62305-1:2010 / IEC 62305-3:2010. *Protection against lightning*.
- ISO 9613-1:1993. *Acoustics — Attenuation of sound during propagation outdoors — Part 1: Atmospheric absorption*.
- Ribner, H. S., & Roy, D. (1982). Acoustics of thunder: A quasilinear model for tortuous lightning. *Journal of the Acoustical Society of America*, 72(6), 1911–1925.
- Stull, R. B. (2017). *Practical Meteorology: An Algebra-based Survey of Atmospheric Science*. Univ. of British Columbia.
- Wallace, J. M., & Hobbs, P. V. (2006). *Atmospheric Science: An Introductory Survey* (2nd ed.). Academic Press.
- WMO (2021). *Guide to Instruments and Methods of Observation (WMO-No. 8)*. World Meteorological Organization.

---

## Pre-validation (2026-12-12)

Applied from `docs/research/prevalidate-air-water-weather.md` (§7.4, corrections 21 and 22, and the time-skip part of
23). Costs are that report's estimates from operation counts; none is measured in the real core.
- §5.2, §6: the 1 Hz grid tick is 26–78 ms of work, spread over 240 steps in a fixed row schedule (correction 22).
- §5.2, §9.2: time skips advance the driver and closed-form integrals, not full grids; W4 re-set (the first figures
  were off by about 10⁴) (correction 22).
- §5.2: the "Total Sim" columns leave out the machines (correction 21).
- §5.2: time skips heal ruts but carve no new creeks (accepted 2026-12-12, `docs/fidelity.md`).

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md`, `docs/decisions.md` §27): the grid tick
restated on the one divisor (0.11–0.33 ms at 4.0 P-units), the weather row raised to 0.30 / 0.40 ms in the G1
rebalance, the changed-cells cache made a requirement with its test WTH-20, and W1–W3 and W5's weather averages raised
by the spread tick (C2, C6); W4's 2×–8× columns re-set with 1× (S9); the scene header names the 4.0 P-units (S10); the
test count 20 with WTH-19 and WTH-20 (S3); the time-skip rule recorded as accepted.
