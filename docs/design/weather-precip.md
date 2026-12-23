# Precipitation surface effects, snow, ice, lightning and cross-domain physics

Domain specification for Kinetic's surface hydrology/wetting, snowpack/ice mechanics, real electrical lightning solver,
and physical hand-offs to every machine, traction, terrain and aero subsystem (`kn-weather-surface`,
`kn-weather-lightning`, Phase 1h; master hub in [`weather.md`](weather.md); plan sections 5.3, 12.3–12.4, 17.6, 17.6a,
20.2, 23 and 24).

**Clean-room rule:** Every pavement film-depth correlation, Penman evaporation law, snow-density/melt equation, freezing-
rain glaze model, electrogeometric lightning attachment radius, surge-arrester clamping model and thermal-comfort index
below comes from published engineering standards and peer-reviewed papers (IEC 62305, IEC 60099-4, IEEE 1243, ISO 4302,
ISO 7243, Penman, Gallaway, Hedstrom & Pomeroy, Makkonen). Nothing is derived from any other game.

---

## 1. Rain wetting, surface film depth, evaporation and runoff

### 1.1 Road and hard-surface water film depth ($h_w$)

Hard surfaces (asphalt roads, concrete runways, decks, vehicle roofs) accumulate a continuous liquid water film $h_w$
(mm) governed at `1 Hz` by mass balance between effective rainfall interception, macrotexture drainage/runoff, and
Penman evaporation:

```text
dh_w / dt = R_eff · s_open + ṁ_dew/ρ_w + ṁ_melt/ρ_w - Q_drain(h_w, S, TXD) - E_evap(T, RH, u, R_net)
```

1. **Wind-slanted interception & shelter:** Under wind $\mathbf{v}_{\text{air}}$ and drop terminal speed $v_t$
   (`weather-synoptic.md` §3.4), rain falls along $\hat{\mathbf{d}}_{\text{rain}} = \text{normalize}(\mathbf{v}_{\text{air}} - v_t \hat{\mathbf{y}})$.
   A surface with outward normal $\hat{\mathbf{n}}$ and overhead occlusion `s_open ∈ [0, 1]` (0 inside hangars, tunnels
   and under bridges; `ShelterBox` ray/overlap from `kn-atmo` §3.3, evaluated by `kn-couple-weather` and passed in as `s_open`) intercepts $R_{\text{eff}} = R \cdot \max(0, -\hat{\mathbf{d}}_{\text{rain}} \cdot \hat{\mathbf{n}})$.
   Under a bridge or canopy, the road stays dry except where wind blows rain in near the edges!
2. **Pavement drainage & equilibrium film depth (Gallaway et al. 1979, FHWA-RD-79-31):**
   On a road of cross-slope $S$ (default $0.02\text{ m/m}$ crowned highway, $0.005$ flat apron), drainage path length
   $L_{\text{drain}}$ ($3.5\text{–}10\text{ m}$), and surface mean texture depth $\text{TXD}$ ($0.6\text{ mm}$ smooth
   worn asphalt, $1.2\text{ mm}$ coarse chip-seal, $1.8\text{ mm}$ porous asphalt), steady-state film depth above
   asperities is:
   ```text
   h_eq,mm(R_mmh) = max(0.0,  0.01487 · TXD^0.11 · L_drain^0.43 · R_mmh^0.59 · S^(-0.42) - TXD)
   ```
   (Converted directly from Gallaway's imperial formula to SI mm / m / mm/h.) For $L = 7\text{ m}$, $S = 0.02$,
   $\text{TXD} = 1.0\text{ mm}$: $25\text{ mm/h}$ heavy rain produces $h_{\text{eq}} = 0.19\text{ mm}$ above macrotexture;
   $50\text{ mm/h}$ cloudburst produces $0.79\text{ mm}$ (and wheel-track ruts with $S \to 0.003$ quickly pool to
   $3\text{–}15\text{ mm}$, triggering Horne dynamic hydroplaning in `kn-tyre`!). Transient drainage relaxes $h_w$
   toward $h_{\text{eq}}$ with kinematic sheet-flow time constant $\tau_{\text{drain}} \approx 45\text{–}180\text{ s}$.
3. **Drying by evaporation (Penman 1948; Shuttleworth 1993; Monteith & Unsworth 2013):**
   Once rain stops, surface films, puddles and vehicle panels dry at the Penman potential evaporation rate:
   ```text
   Δ      = 4098 · e_s,kPa(T_c) / (T_c + 237.3)²                 [kPa/K, slope of saturation vapour curve]
   γ_psy  = c_p · p_kPa / (0.622 · L_v)                          [≈ 0.0665 kPa/K at 101.3 kPa]
   E_mm/d = (Δ · (R_net,MJ/d / 2.453) + γ_psy · 6.43 · (1 + 0.536 · u_2) · (e_s - e_a) / 2.453) / (Δ + γ_psy)
   ```
   At $20\,^\circ\text{C}$, $50\,\%$ RH, $u_2 = 3\text{ m/s}$, $R_{\text{net}} = 300\text{ W/m}^2$ (sunny post-storm
   afternoon): $E = 9.75\text{ mm/day} = 0.406\text{ mm/h}$ — a wet road dries in $\sim 45\text{–}90\text{ min}$, whereas
   a cool humid overcast evening ($10\,^\circ\text{C}$, $90\,\%$ RH) keeps roads slick for hours!

### 1.2 Runoff into terrain moisture, puddles and rivers

Consistent with the ownership split ([`air-water.md` §3.1](air-water.md#31-terrain-seam-resolving-terrainmd-102-open-question-3),
[`terrain.md` §10.2 Q3](terrain.md#102-open-questions), `consistency.md` §2): `kn-water-surface`'s `runoff/` owns the
water depth on active patches, terrain owns moisture and puddles elsewhere:
- **Weather → Terrain (`1 Hz`):** `kn-weather-surface` feeds `(R_eff, S_eff, T_ground, E_evap, melt_rate, freeze_thaw_flag)`
  into `kn-terrain`'s 1 Hz moisture & frost tick (`terrain.md` §3.6). Excess rain above soil saturated hydraulic
  conductivity $K_{\text{sat}}$ accumulates in fine-patch `puddle_depth_mm: u8` (`0–255 mm`), concentrating preferentially
  in depressed ruts and dug trenches via a 1-step downhill redistribution pass on **dormant** patches.
- **Run-time run-off and erosion on active patches** (pre-validation 2026-12-12): around active digs and the player
  (about 50 × 50 m), the water is moved instead by `kn-water-surface`'s `runoff/` solver at 30 Hz on the terrain's
  0.125 m grid (local-inertial shallow water with a Froude limiter, WEPP rill erosion, exact ledgers;
  `air-water-hydro.md` §2.4), so rain carves creeks through dug ground and undercuts banks. Weather passes it rain and
  evaporation; the `u8` puddle becomes a cache for tyres there, and water deeper than 255 mm in a pit is a level pool,
  which lifts the cap. The catchment Nash hydrographs below deliver run-on at the active region's edges. Time skips
  carve no new creeks (accepted 2026-12-12, `docs/fidelity.md`; `terrain.md` §10.2 Q7).
- **Shallow rut healing by weather (owner decision, `terrain.md` §10.2 Q5):** Whenever rainfall exceeds $2\text{ mm/h}$ or
  a surface cell crosses a freeze–thaw transition ($T_s$ crossing $0\,^\circ\text{C}$), `kn-weather-surface` emits a
  scalar `weather_heal_flux` to `kn-terrain`, driving slow mass-conserving neighbourhood diffusion on unpaved ruts
  $< 5\text{ cm}$ deep so shallow ruts heal over simulated weeks while deeper ruts and excavated trenches remain until
  graded.
- **Weather → Rivers & Floodplains (`1/60 Hz`):** Each hydrological catchment basin defined by the world generator
  (`PLAN.md` §7, §20.6) integrates catchment-averaged rainfall + snowmelt excess via a two-reservoir **Nash linear
  unit hydrograph** (surface quickflow $\tau_q \approx 1.5\text{–}4\text{ h}$, baseflow $\tau_b \approx 24\text{–}72\text{ h}$;
  Chow, Maidment & Mays 1988, ch. 7). Total basin discharge $Q(t)$ updates river reach depth and Manning velocity
  (`air-water-hydro.md` §2.1) — so a 12-hour mountain storm genuinely swells rivers, floods low-lying roads and deepens
  ford crossings hours after the rain peaks!

---

## 2. Snowfall accumulation, compaction, drift, melting and ice

### 2.1 Snowfall accumulation and fresh snow density

When precipitation falls as `DrySnow` or `WetSnow` ($R_{\text{LWE}}$ in $\text{kg/(m}^2\cdot\text{s)}$), fresh snow
density follows **Hedstrom & Pomeroy (1998)** (*Hydrological Processes* 12(10–11):1611–1625):

```text
ρ_snow,0 = 67.92 + 51.25 · exp(min(T_c, 0.0) / 2.59)               [kg/m³, T_c <= 0 °C; 68 at -15°C -> 119 at 0°C]
ρ_snow,0 = min(250.0,  119.2 + 45.0 · T_c)                         [wet snow, 0 < T_c <= 2 °C]
Δh_snow  = (R_LWE · Δt) / ρ_snow,0                                 [new snow thickness in m]
```

### 2.2 Compaction, wind drifting and snowplough interaction

- **Overburden & thermal metamorphism (Anderson 1976; Boone 2002):** Uncompressed snow settles slowly under its own
  weight and warm metamorphism (`dρ/dt = ρ · (σ_snow / η(T, ρ))`, $\eta \approx 3.7\times 10^6 \exp(0.081(273.15-T) + 0.018\rho)\text{ Pa}\cdot\text{s}$),
  densifying fresh $100\text{ kg/m}^3$ powder toward $250\text{–}350\text{ kg/m}^3$ over days.
- **Traffic & snowplough coupling (`kn-terrain`):** Vehicle tyres and crawler tracks compact fine-patch `snow_mm` and
  `snow_density` directly via Bekker–Reece (`terrain.md` §3.6, up to $550\text{–}700\text{ kg/m}^3$ hardpack), while
  `ToolKind::Blade` snowploughs clear `snow_mm` into roadside snowbanks with exact mass conservation!
- **Wind-driven snow drifting (Pomeroy & Gray 1995):** Where loose snow ($\rho < 220\text{ kg/m}^3$) is exposed to wind
  $u_{10} > 7\text{ m/s}$, saltation flux $q_{\text{drift}} \propto (u_{10} - 7)^3$ scours exposed crests/roads and
  deposits leeward snowdrifts inside `ShelterBox` / terrain-lee zones (downwind of walls, hedgerows and road cuttings).

### 2.3 Snowmelt and spring-thaw runoff

Snowpack holds Snow Water Equivalent $\text{SWE} = h_{\text{snow}} \rho_{\text{snow}}$ and cold content
$U_{\text{cold}} = c_{p,\text{ice}} \text{SWE} \max(0, 273.15 - T_{\text{snow}})$ ($c_{p,\text{ice}} = 2\,100\text{ J/(kg}\cdot\text{K)}$).
Net surface energy $Q_{\text{net}} = R_{\text{net}} + H + LE + Q_{\text{rain}}$ (where warm rain adds
$Q_{\text{rain}} = \rho_w c_{p,w} R (T_{\text{rain}} - 273.15)$ — rapid rain-on-snow melt!) first warms the pack to
$0\,^\circ\text{C}$, then melts snow at rate (Hock 2003, *J. Hydrology* 282):

```text
ṁ_melt = max(0.0,  Q_net) / L_f                                    [kg/(m²·s), L_f = 334,000 J/kg]
```

At $Q_{\text{net}} = 200\text{ W/m}^2$, melt rate is $2.156\text{ mm SWE/h}$ ($\approx 1\text{–}2\text{ cm/h}$ depth).
Meltwater drains into `kn-terrain` moisture (trapped above still-frozen subsoil per `terrain.md` §3.6 → authentic spring
"mud season"!) and feeds river catchment quickflow!
- **Snow on a slope lets go** (decisions §990, §991): `kn_weather_surface::Slab` weighs a storm's snow against the strength of the layer under it, which grows as it settles. What goes runs and
  lies as `kn_couple_terrain::Landslide::snow` has it.
- **Rain on that snow takes it down** (decision §1152): its water stays in the snow and pulls at once, some 42 Pa an hour under 10 mm/h on a
  30° slope, and what the snow cannot hold, three hundredths of its own weight, reaches the layer and takes its strength out, hardness by
  `e^(−0.18 W)` for water `W` by weight in per cent and strength as `H^1.18`.

**Snow on what stands and drives in it** (decisions §1005 to §1007, §1154). Each flat sheet, a cab, a truck's box or a roof, carries its own snow (`kn_couple_weather::Laden`), which weighs on it and holds on by its underside
(`kn_weather_surface::Blanket`): dry by friction, hardly at all on water that a warm sheet melted, and frozen on past any slope. So it slides forward when the brakes go on hard, backward off a warm cab that pulls away, and off
a shed's roof all at once in a thaw. What goes forward over a bonnet lands on the windscreen (`Screen::covers`), where a wiper blade cannot
shift it: it sweeps off a centimetre of fresh snow and no more.

### 2.4 Black ice, freezing rain (glaze) and salt/grit

1. **Black ice:** Whenever liquid water film $h_w > 0.05\text{ mm}$ sits on a road, runway or bridge deck whose surface
   temperature drops below the local freezing point $T_f = 273.15 - \Delta T_{\text{salt}}$ (NaCl road salt concentration
   $c_{\text{salt}}$ depresses $T_f$ linearly down to $-10\,^\circ\text{C}$ practical limit), liquid converts to clear
   glaze ice thickness $h_{\text{ice}}$ at rate limited by heat extraction $(H + L_{\text{net}} + G) / L_f$. Because
   bridge decks cool radiatively faster (`weather-radiation.md` §3.2), bridges form black ice first!
2. **Freezing rain / glaze accretion (Makkonen 1998, 2000; Jones 1998):**
   When `PrecipKind::FreezingRain` falls onto sub-zero surfaces ($T_s \le 0\,^\circ\text{C}$), supercooled rain freezes
   on contact into high-density clear glaze ($\rho_{\text{glaze}} = 917\text{ kg/m}^3$):
   - **Roads & runways:** $h_{\text{ice}}$ grows immediately ($\mu \to 0.08\text{–}0.15$).
   - **Overhead power lines (`overhead_line`, `world.md`):** Radial ice accretion around a wire of radius $r_0$ follows
     Jones's (1998) simple ice-load equation $\Delta R_{\text{ice}} = \frac{1}{\pi \rho_{\text{glaze}}} \sqrt{(R \rho_w)^2 + (3.6\,u\,W)^2}\,\Delta t$,
     adding real gravity sag and doubling wind drag area — causing real conductor sag/clearance faults or pole collapse
     in severe ice storms!
     Built (decisions §599): `kn_couple_weather::Overhead`, and the poles they hang from
     (§699): `kn_couple_weather::{Pole, Row}`.
   - **Parts:** Exterior `air_damper` louvres, unheated `wiper_system` blades and unheated `lamp` lenses freeze when
     glaze exceeds $1.5\text{ mm}$ until warmed by `heater_electric` / engine heat!

---

## 3. Lightning: real electrical & thermal events (`kn-weather-lightning`)

Plan §17.6a explicitly requires **"lightning that strikes and does damage"**, and §12.3/§23.3 feature storm-driven power
outages that players restore. Lightning in Kinetic is never a cosmetic flash: every cloud-to-ground (CG) bolt attaches
by electrogeometric physics and injects real surge/fault events into `kn-net-ac`, `kn-net-dc`, `kn-net-heat`,
`kn-structure`, and `damage-wear`.

### 3.1 Storm charge & deterministic CG flash rate

For each convective storm cell where $\text{CAPE}_{\text{proxy}} > 400\text{ J/kg}$ and convective cloud top height
$H_{\text{top}} > 6\text{ km}$, cloud-to-ground flash rate follows **Price & Rind (1992)** (*JGR* 97(D9):9919–9933,
scaled to cell area):

```text
f_total = 3.44e-5 · H_top_km^4.9                                   [flashes/min per convective storm cell]
f_CG    = f_total / (1 + Z_ratio(T_cold))                          [CG share ≈ 20-35% of total flashes]
```

Flashes spawn deterministically from a `Philox` counter PRNG keyed by `(world_seed, sim_step, cell_id)` — zero random
divergence across threads or replays. Intra-cloud (IC) flashes trigger visual cloud illumination and rolling distant
thunder only; CG flashes run full attachment and electrical coupling.

### 3.2 Electrogeometric Model (EGM) / Rolling Sphere attachment (IEC 62305-1/-3)

Each CG flash draws its first-return-stroke peak current $I_{\text{pk}}$ from the **CIGRE TB 549 / IEC 62305-1 Annex A**
log-normal distribution (median $31.1\text{ kA}$, $\sigma_{\ln I} = 0.484$, clamped to $[5, 200]\text{ kA}$; $10\,\%$
positive flashes with longer continuing current and higher fire/thermal energy $W/R$).

The downward stepped leader descends from the storm base at $(x_0, z_0)$ with **striking distance** $r_s$ given by
**IEC 62305-1:2010 Table A.1 / IEEE Std 1243**:

```text
r_s = 10.0 · I_pk_kA^0.65                                          [metres: 44.7 m at 10 kA; 93.2 m at 31 kA; 199.5 m at 100 kA]
```

**Target selection (strictly deterministic spatial query):**
A spatial hash grid (updated lazily when static infrastructure or tall vehicles move) indexes conductive/tall targets
(`LightningTarget`: `pole_mast`, `overhead_line` mid-spans, `earthing` lightning rods/air terminals, extended crane
booms, radio masts, tall trees, aircraft in flight, metal vessels on open water, and high ridges). Evaluating a sphere
of radius $r_s$ descending vertically along $(x_0, z_0)$ selects the **first target touched** (minimum descent before
$|\mathbf{p}_{\text{sphere}} - \mathbf{p}_{\text{target}}| \le r_s$, breaking ties by ascending `TargetId`).
- A $45\text{ m}$ mobile crane boom extended on a flat plain naturally attracts strikes within a $\sim 80\text{ m}$
  collection radius; an earthed lightning mast (`earthing` air terminal + down conductor) shields lower structures inside
  its exact IEC 62305-3 rolling-sphere protection zone!

### 3.3 Coupling into `kn-net-ac`, `kn-net-dc`, `kn-net-heat` and `damage-wear`

**Honest timescale boundary (`validation.md` §1.1):** `kn-net-ac` solves 50/60 Hz complex phasors at 240 Hz
($\Delta t = 4.17\text{ ms}$) and does **not** simulate nanosecond/microsecond travelling waves. Instead,
`kn-weather-lightning` solves an exact analytical **IEC 62305 / IEEE Std 1243 / IEC 60099-4 quasi-static impulse &
energy balance** on the struck sub-network at the strike instant, and commits its physical consequences cleanly into the
240 Hz solvers:

| Struck target | Impulse physics solved in `kn-weather-lightning` | Consequence handed to 240 Hz solvers |
| --- | --- | --- |
| **`overhead_line` conductor (direct strike)** | Surge splits both directions along line surge impedance $Z_0 \approx 400\,\Omega$: $V_{\text{surge}} = \frac{1}{2} Z_0 I_{\text{pk}}$ (e.g. $6.2\text{ MV}$ at $31\text{ kA}$ vs $95\text{ kV}$ BIL on 11 kV line). Propagates along graph to nearest **`mv_switchgear` Metal-Oxide Surge Arresters (IEC 60099-4)** within 3 spans. | **Protected:** Arrester clamps voltage to $V_{\text{res}}(I)$ (e.g. $33\text{ kV}$) and absorbs $W = V_{\text{res}} Q_{\text{imp}}$; survives if $W \le W_{\text{rated}}$, else fails short-to-earth. **Unprotected / blown arrester:** Insulator flashes over → inserts real **phase-to-earth arc fault** ($R_{\text{arc}} \approx 0.5\text{–}5\,\Omega$) into `kn-net-ac`! Real `protection_relay` / auto-recloser / drop-out fuse (`mv_switchgear`) trips, causing a real grid outage (and temporary faults clear on auto-reclose while damaged transformers/arresters lock out!). |
| **`pole_mast` / building with `earthing` rod** | Ground Potential Rise $V_{\text{GPR}} = I_{\text{pk}} \cdot R_{\text{earth}}(S_r)$ where $R_{\text{earth}}$ depends on terrain soil moisture (`electrical-protection.md` `earthing`: dry sand $100\,\Omega$ vs wet loam $8\,\Omega$). Backflashover occurs if $V_{\text{GPR}} + L_{\text{pole}} dI/dt > \text{BIL}$. | Good low-resistance earth rod diverts strike safely to ground (brief Joule heat in down conductor); poor dry earth causes backflashover into the AC network or dangerous step/touch voltage nearby. |
| **Steel-cab vehicle or crane (Faraday cage)** | Current flows through outer skin/boom to earth via tyres/outriggers (`I_pk` + specific energy $W/R = 0.72 I_{\text{pk}}^2 T_2$). | Occupant inside closed steel cab is **safe** (Faraday shield). Unbonded crane slew bearings/hydraulic rams carry flashover pitting (`damage-wear`); tyres at earth-exit points may puncture/blow out; exposed roof antennas / unshielded `sensor_air_data` / unprotected `kn-net-dc` harnesses receive induced surge current (blowing `fuse`s or damaging unshielded ECUs if no TVS/surge protection!). |
| **Tree / wooden pole / fuel tank** | Specific energy $W/R$ and continuing charge $Q_{\text{long}}$ (positive strikes) heat wood sap / thin steel wall. | Splits/fells tree (knocking down adjacent `overhead_line`!), ignites fire in `damage-wear` when fuel/dry timber exceeds ignition energy. |

---

## 4. Effects on every subsystem (complete hand-off matrix)

Weather **drives** existing domain solvers through clean typed inputs — never hacking forces directly into `kn-physics`:

| Subsystem | Weather inputs consumed | Emergent physical effect (zero magic) |
| --- | --- | --- |
| **Tyres (`kn-tyre`)** (`tyres.md` §4.1–4.2) | `h_w` (`PatchSample.water_depth`), `h_ice`, `snow_mm`, `T_road`, `T_air` | Wet grip drop (ADAC tread-depth ratio: new 8 mm vs worn 1.6 mm), Horne dynamic hydroplaning $V_H \propto \sqrt{p} (d_0/h_w)^{0.2}$, black-ice grip drop ($\mu \approx 0.08\text{–}0.15$), winter vs summer rubber Grosch thermal window (`T_s` cooled by wet spray `3×` convection or warmed by $+60\,^\circ\text{C}$ summer asphalt). |
| **Rail (`kn-rail`)** (`rail.md` §3.1) | `h_w`, `ṁ_dew`, `h_ice`, seasonal autumn leaf-fall factor | Rail-head switches seamlessly from dry ($\mu_0 = 0.38$) to wet/dew ($\mu_0 = 0.20$) to autumn wet crushed-leaf black film ($\mu_0 = 0.05$, demanding locomotive `sander`!). |
| **Terrain & tracks (`kn-terrain`, `kn-track`)** (`terrain.md` §3.6) | `R_eff`, `S_eff`, `E_evap`, `ṁ_melt`, `T_ground`, `weather_heal_flux` | Green–Ampt soil saturation $S_r \to$ clay/loam mud ($15\text{–}35\times$ drop in $k_\phi$), wet cut-wall Culmann caving, Stefan frost stiffening ($20\text{–}100\times$ frozen haul roads requiring rippers), spring thaw mud season, snowpack & compacted snow roads, slow shallow-rut weather healing (`< 5 cm`). |
| **Engines & cooling (`kn-engine`, `kn-aero-duct`, `kn-net-heat`)** (`machines-engines.md`) | `T_air`, `p`, `RH`, `G_POA`, `L_down`, `R_eff`, `snow_mm` | Cold-soak 15W-40 oil viscosity raises Chen–Flynn cranking torque $5\text{–}6\times$ (requiring `starting_aid` glow plugs / grid heaters / `heater_electric` jacket heaters); Hardenberg–Hase ignition delay causes white unburnt cold-start smoke; winter diesel cloud-point waxing (unless winter-grade fuel or fuel filter heater); DEF urea freezes at $-11\,^\circ\text{C}$; wet/snow-packed `air_filter` increases ISO 5011 restriction $3\text{–}12\times$ (`PLAN.md` §17.6a); hot $+35\,^\circ\text{C}$ humid summer air reduces density oxygen & radiator/intercooler $\varepsilon$-NTU margin; solar load heats parked machines. |
| **Batteries & PV (`kn-storage`, `pv_module`)** (`machines-storage.md`) | `T_air`, `G_POA`, `snow_mm`, `R_eff` | Lead-acid Arrhenius $R_0$ rises $3.8\times$ at $-18\,^\circ\text{C}$ (KiBaM cold-crank sag, flat battery electrolyte freezes at $-7\,^\circ\text{C}$); Li-ion BMS blocks cold charging below $0\,^\circ\text{C}$ (`heater_electric` pack warming required); `pv_module` output tracks HDKR irradiance, cold $V_{\text{oc}}$ rise, cloud shadows and snow cover (`MKR-01`). |
| **Hydraulics & pneumatics (`kn-net-fluid`, its hydraulic and pneumatic domains)** | `T_air`, `RH`, `G_POA` | Cold $-15\,^\circ\text{C}$ ISO VG 46 hydraulic oil spikes Walther viscosity (sluggish actuators, suction cavitation until warmed); hot $+38\,^\circ\text{C}$ summer work pushes oil past $85\,^\circ\text{C}$ (viscosity drop → internal pump slip & seal wear if cooler fouled); humid air multiplies compressed-air receiver condensate (`PNE-05`) which freezes in undrained air-brake lines below $0\,^\circ\text{C}$ (`PLAN.md` §23.1)! |
| **Electrical insulation (`kn-net-dc`, `kn-net-ac`)** (`PLAN.md` §17.6a) | `h_w` on exposed parts, IP rating (`electrical_enclosure`), lightning surges | Rain hitting open `distribution_box` (missing lid) or `< IP54` connectors adds moisture leakage conductance $G_{\text{leak}}(h_w, \text{salt})$ to chassis/earth (triggering 30 mA RCD trips on wet sites, misfiring wet spark leads); lightning injects real surge/flashover faults into `kn-net-ac`. |
| **Aircraft & rotors (`kn-atmo`, `kn-aero-*`)** (`air-water-aero.md` §2.6) | `v_10`, gusts, `LWC`, `MVD`, `T`, `p`, `RH`, `visibility` | Density altitude degrades climb & hover ceiling; supercooled `LWC`/`MVD` accretes ice on wings, rotors, carburettors and unheated `sensor_air_data` pitot tubes (degrading $C_{l,\max}$, raising drag, jamming airspeed until pitot heat / de-ice boots engage); low ceiling & fog enforce IMC / `airfield_lighting` approach! |
| **Cranes & tall builds (`kn-aero-surface`, `sensor_air_data`)** | Height-scaled log ABL wind (`kn-atmo`), spatially varying `1 − cos` gusts, glaze ice | Real wind pressure $q = \frac{1}{2}\rho v(z)^2$ acts on boom lattice (by ISO 4302 section solidity and shielding at ≤ 12 wind stations, `air-water-aero.md` §1.1, never a wind query per member: that costs 0.09–0.21 ms of wall time per crane) & slung load sail area (tilting load, loading slew drive & outriggers). Boom-tip **`sensor_air_data` (cup anemometer + wind vane)** reads true local gust speed to the cab LMI display against **that crane's own load chart**: the in-service limit is the chart's permissible wind $v_i$ (often $9.8\text{ m/s}$, but set per crane by its maker, EN 13000:2004 §4.1.2.2.2), for the default load wind area of 1.2 m² a tonne; a larger sail area derates it as $v = v_{\text{chart}}\sqrt{1.2/(A_p c_w)}$, never above $v_{\text{chart}}$. ISO 4302's 20 m/s (250 N/m²) is the normal crane's in-service *design* gust at its highest point, not a stow limit; out of service the crane is secured for its region's storm wind, 24–36 m/s as a 10-minute mean at 10 m (EN 13000:2004 §4.1.2.2.3). |
| **Visibility, glazing, wipers & lamps** (`body.md`, `lighting.md`) | `R_eff`, `PrecipKind`, `visibility_m`, `fog_lwc`, `ṁ_frost` | Each `glazing` panel tracks droplet/snow/frost accumulation $d_{\text{glass}}$ from $\mathbf{v}_{\text{rel}} \cdot \hat{\mathbf{n}}$; `wiper_system` motor torque fights wet vs dry glass friction and stalls if frozen in glaze ice; `washer_system` freezes if filled with plain water below $0\,^\circ\text{C}$; `lamp` high beams scatter back in dense fog (Koschmieder glare), favouring low/fog beams (UN ECE R19); cold LED `lamp` lenses accumulate snow unless the `heated lens` option is fitted (`lighting.md`). |
| **Corrosion & weathering** ([`damage-wear.md`](damage-wear.md) / `damage-wear*.md`) | Wetness duration, coastal sea-spray salinity flux ($\propto u_{10}^3 \exp(-d_{\text{coast}}/5\text{ km})$), UV irradiance, freeze-thaw count | Drives steel rusting, paint chalking, rubber ozone cracking and seized fasteners in the damage-and-wear subsystem (referenced cleanly by interface; not duplicated here). |
| **Workers' comfort (future Phase 1i / 6)** | `T_air`, `RH`, `u_2`, `G_POA`, cab HVAC `T_cab` | Exposes **Wind Chill** (Osczevski & Bluestein 2005, WMO/NWS: $T_{\text{wc}} = 13.12 + 0.6215 T_c - 11.37 V_{\text{km/h}}^{0.16} + 0.3965 T_c V_{\text{km/h}}^{0.16}$) and **WBGT** (ISO 7243 heat stress) for future on-foot/cab comfort cues and HVAC effectiveness — remembering `PLAN.md` §12.3 ("No hunger or thirst"). |

---

*Glass, lamps, grilles and booms, as built (`decisions.md` §694, §830 to §833):* `kn_couple_weather::Front` is a driven vehicle's
windscreen, wipers, washer, headlamps, air filter, sheet and glass, with its wipers and lamps on its own harness (`Wired`): `Lens`
(filament, diode, heated), `hail::Face` (hail driven into), `Grille` (snow and glaze in a radiator's bars or on louvres) and
`kn_couple_air_water::LatticeBoom::glaze` (`glaze`: ice on any bar). A headlamp's glare
back out of fog lies as a veil on what it lights (`beam.rs`, §1231), and a near stroke's surge kills a unit without a suppressor (`loom.rs`, §1231).

*Electrical insulation, as built (`decisions.md` §667):* `kn_couple_weather::Board`: rain slanted by the wind over its drops' fall
speed gets into a `kn_net_protection::Enclosure` whose lid is off or whose IP rating is under it; the film it leaves on the terminals'
insulation leaks to earth through `kn_net_ac::Leak`, where a residual-current device sees it.

## 5. Data layout, solver interface and update rates

```rust
/// Compact per-cell surface hydrology & winter state on 256 x 256 coarse grid (16 bytes, 1.0 MiB total).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct SurfaceWeatherCell {
    pub road_water_mm: f32,        // hard-surface liquid film depth h_w
    pub road_ice_mm: f32,          // black ice / freezing-rain glaze thickness
    pub snow_swe_mm: f32,          // macro snowpack water equivalent (kg/m²)
    pub snow_density_u8: u8,       // 50..700 kg/m³
    pub salt_conc_u8: u8,          // road de-icing salt concentration
    pub frost_flag_u8: u8,         // hoarfrost / black-ice / thaw-mud flags
    pub heal_accum_u8: u8,         // shallow-rut weather-healing pulse accumulator
}

/// Active lightning strike event published deterministically to kn-net-ac, renderer & audio.
#[derive(Clone, Copy, Debug)]
pub struct LightningStrikeEvent {
    pub strike_id: u64,
    pub step_index: u64,
    pub origin_cloud: DVec3,
    pub attachment_pos: DVec3,
    pub peak_current_ka: f64,      // CIGRE log-normal (+ or - polarity)
    pub specific_energy_j_ohm: f64,// W/R for Joule heating & damage
    pub target_kind: LightningTargetKind,
    pub target_id: u32,
    pub flashover_bus: Option<u32>,// AC bus where insulator flashover fault is injected
    pub channel_seed: u64,         // seeds the deterministic branched channel polyline the renderer and sound draw (consistency.md §2)
}
```

| Component | Update cadence | Cost (M4, 10 threads) | RAM |
| --- | --- | --- | --- |
| $256 \times 256$ `SurfaceWeatherCell` (wet/evap/snow/ice) | `1 Hz` of simulated time, spread over the 240 steps in a fixed row schedule (`weather.md` §5.2) | part of the 26–78 ms of work a second the three grids cost (estimate, pre-validation 2026-12-12; the first `~0.05 ms` was about 1 ns a cell) | `1.0 MB` |
| Catchment Nash unit hydrographs (`≤ 64` basins) | `1/60 Hz` | `< 0.002 ms` | `16 KB` |
| `LightningTarget` spatial hash (`≤ 65,536` poles/lines/masts/cranes) | Lazy on edit/move; query on flash | `< 0.03 ms` per flash | `2.0 MB` |
| Vehicle/part `SurfaceWetness` & `glazing` film (`≤ 2,048` vehicles) | `10 Hz` (every 24 steps) | `~0.04 ms` | `256 KB` |

Total `kn-weather-surface` + `kn-weather-lightning` RAM: **`≤ 3.3 MB`**.

---

## 6. Validation cases and edge cases

### 6.1 Validation cases (`WTH-12` to `WTH-18`)

| ID | Test case | Inputs | Expected values | Source | Tolerance | Tier |
| --- | --- | --- | --- | --- | --- | --- |
| **WTH-12** | **Gallaway pavement film depth & Penman evaporation** | (a) Road $\text{TXD} = 1.0\text{ mm}, L = 7\text{ m}, S = 0.02$ at $R = 25, 50\text{ mm/h}$; (b) Penman at $20\,^\circ\text{C}, 50\,\%$ RH, $u_2 = 3\text{ m/s}, R_n = 300\text{ W/m}^2$ | (a) $h_w = 0.186\text{ mm}$ ($25\text{ mm/h}$), $0.785\text{ mm}$ ($50\text{ mm/h}$); (b) $E = 9.750\text{ mm/day}$ ($0.4062\text{ mm/h}$) | Gallaway et al. (1979); Penman (1948); Shuttleworth (1993) | `≤ 0.5%` | **CI** |
| **WTH-13** | **Fresh snow density & energy-balance snowmelt** | (a) Hedstrom–Pomeroy at $T = -15, -5, 0\,^\circ\text{C}$; (b) Snowmelt under $Q_{\text{net}} = 200\text{ W/m}^2$ at $0\,^\circ\text{C}$ | (a) $\rho_0 = 68.1,\; 75.4,\; 119.2\text{ kg/m}^3$; (b) $\dot{m}_{\text{melt}} = 2.156\text{ mm SWE/h}$ | Hedstrom & Pomeroy (1998); Hock (2003) | `≤ 0.5%` | **CI** |
| **WTH-14** | **Black ice & freezing-rain glaze accretion** | Wet road ($h_w = 0.5\text{ mm}$) cooling to $-3\,^\circ\text{C}$ (unsalted vs salted $T_f = -8\,^\circ\text{C}$); $11\text{ kV}$ wire in $5\text{ mm/h}$ freezing rain at $-2\,^\circ\text{C}$ | Unsalted road freezes into glaze ($\mu \le 0.15$); salted road remains liquid; wire ice radius matches Jones (1998) within `≤ 1%` | Jones (1998); Makkonen (2000) | Exact freeze state; `≤ 1%` radius | **CI** |
| **WTH-15** | **Lightning EGM rolling sphere & AC arrester coupling** | (a) $I_{\text{pk}} = 10, 31, 100\text{ kA}$ over $40\text{ m}$ mast next to $10\text{ m}$ shed ($25\text{ m}$ away); (b) $31\text{ kA}$ direct hit on $11\text{ kV}$ line ($Z_0 = 400\,\Omega$): unprotected vs Class-2 MOV arrester ($V_{\text{res}} = 33\text{ kV}$) | (a) $r_s = 44.7, 93.2, 199.5\text{ m}$; mast intercepts strike shielding shed; (b) $V_{\text{surge}} = 6.20\text{ MV} \Rightarrow$ unprotected flashes over and trips `kn-net-ac` breaker; protected line clamps & absorbs $73.8\text{ kJ}$ | IEC 62305-1/-3; IEC 60099-4; IEEE Std 1243 | `≤ 0.5%` $r_s, V_{\text{surge}}, W$; exact trip/clamp | **CI** |
| **WTH-16** | **Wind chill & thunder acoustic delay** | (a) $T = -10\,^\circ\text{C}, u = 10\text{ m/s}$ ($36\text{ km/h}$); (b) Strike at $3\,403\text{ m}$ in $15\,^\circ\text{C}$ air ($a = 340.294\text{ m/s}$) | (a) $T_{\text{wc}} = -20.30\,^\circ\text{C}$; (b) Thunder onset delay $= 10.000\text{ s}$ | Osczevski & Bluestein (2005); ISO 2533 | `±0.05 °C`; `±1 ms` | **CI** |
| **WTH-17** | **End-to-end wet/icy braking & mud bogging** | Pickup (`kn-tyre` + `kn-terrain`) braking from $80\text{ km/h}$ on dry, $2\text{ mm}$ rain (worn vs new tyres) and black ice; clay strip before vs after $40\text{ mm}$ rain | Braking distance & hydroplaning speed match `TY-04`/`TY-05`; wet clay sinkage jumps matching `terrain.md` §3.5 | Horne & Dreher (1963); Wong (2008) | `≤ 5%` braking ratios; exact mud jump | **Gate** |
| **WTH-18** | **Cold-start winter rig & crane anemometer wind limit** | (a) $-18\,^\circ\text{C}$ cold-soaked diesel + 12 V battery (no glow vs glow + block heater); (b) 45 m crane boom in $14\text{ m/s}$ gusting storm | (a) Cold-soaked unassisted fails/struggles with white smoke while heated starts cleanly; (b) Boom-tip `sensor_air_data` reads ABL-amplified wind $> 18\text{ m/s}$, above the crane's chart limit $v_i$ (9.8 m/s in the test crane's chart), the LMI warns, and boom aero load tilts the slung payload | Heywood (2018); IEEE 485; EN 13000 / ISO 4302 | Exact pass/fail & `≤ 2%` ABL sensor match | **Gate** |

### 6.2 Edge cases

- **Zero-drainage depressions (potholes, trenches, underpasses):** Road slope $S$ clamps at $S_{\min} = 0.001$ in Gallaway;
  actual topographic pooling beyond $2\text{ mm}$ transfers directly into `kn-terrain` `puddle_depth_mm` (`0–255 mm`) or
  `kn-water-surface` flood basins and level pools (`air-water-hydro.md` §2.4) so underpasses can genuinely flood in
  cloudbursts!
- **Lightning striking an open water body or aircraft in flight:** Over ocean/lakes, strike attaches to the tallest boat
  mast inside $r_s$ (or water surface, dissipating harmlessly with radius decay); an aircraft inside a high-CAPE storm
  core can take an in-flight triggered strike (Faraday skin conducts entry-to-exit, tripping sensitive avionics breakers
  if unbonded, never exploding the aircraft).
- **Rapid warm rain on sub-zero pavement:** When freezing rain warms above $0\,^\circ\text{C}$, liquid water film sits
  **on top** of remaining glaze ice ($h_{\text{ice}} > 0$) — the slipperiest real-world road surface ($\mu \approx 0.05\text{–}0.08$,
  wet ice!) until $h_{\text{ice}}$ melts completely to zero.
  Built (decisions §759): the ice takes the texture's place under the water (`Road::iced`), and `road_grip` falls to
  0.054 under it.

---

**As built (2026-12-18, plan 1.31; `docs/decisions.md` §371).** `kn-weather-surface` (weather rank 12) holds the
film (Gallaway's depth, drained by Gallaway read backwards and kept to half the texture depth), Penman's drying, salt's
freezing point (0.66 K per percent, at most 10 K), the film's freeze and thaw on its skin, Jones's glaze, the snowpack
(Hedstrom–Pomeroy, Anderson settling, melt after the cold content), a Nash runoff basin and wind chill.
`kn-weather-lightning` (rank 10) holds Price & Rind's rates from counter noise, CIGRE's stroke currents, the rolling
sphere, a line's surge against its insulation and arresters, a struck mast's ground rise, thunder's delay and
`LightningStrikeEvent`. `kn-weather` runs phases C and D with phase B's rows and queues strikes for `take_strikes`.
Since 2026-12-22 (§694, §696, §698, §699) `kn_couple_weather` also carries rain to rivers that flood (`River`), lays rain, snow
and ice on windscreens and works their wipers (`Screen`, `Wiper`), wets and packs an engine's air filter (`WetFilter`), and
breaks a line's poles (`Row`). A stroke holes a boat on fresh water, burns a composite blade's strip away, craters a bearing's track
and flashes back from an earthed wire (`craft`, `Shield`, §886).
The breaker trip, the road columns per cell, grip and the snowplough's drift come with plan 1.32.
Since plan 1.32 (§373) `kn-couple-weather` lays the film and the snow into the terrain, puts flashovers on the AC
network and gives tyres Svendenius's measured grip on ice (0.08 of dry) and packed snow (0.36); the road columns per
cell came on 2026-12-22 (§572; `weather-radiation.md` §3). Since then too (§561) a blade clears the snow cover into banks, a tyre packs it to 550 kg/m³ and pays
the work of it, and the wind drifts it into the lee of what stands over it (`kn_weather_surface::drift`,
`kn_couple_weather::drift`): threshold, hopping snow and fetch from Li & Pomeroy (1997), Pomeroy & Gray (1990) and Liston &
Sturm (1998). Since 2026-12-23 (§1156) a wall, a hedge or a snow fence traps its own drift
(`kn_weather_surface::drift::Fence`): what it holds, how far back and how deep the drift lies, and how much blows on once it is full,
from the Strategic Highway Research Program's *Snow Fence Guide* (SHRP-H-320, 1991, out of Tabler's Wyoming measurements).

Since the same day (§573) a flash carries its whole charge, burns through thin steel and lights the petrol under it, drops people
who stand near where it enters the ground (`kn_weather_lightning::harm`), and strikes a site's vehicles, which drive on with a holed tyre. Since 2026-12-23 (§1158) it also splits a tree or a wooden pole
(`kn_weather_lightning::timber`): the current inside boils the sap out of its channel and the steam shut in the wood lifts the bark and
splits the trunk up its grain, after Li & Li's own impulse tests on boards (IntechOpen, 2021), and a charge of 20 C leaves the dried
channel burning, inside the laboratory band for lighting wood.

## 7. References

- Anderson, E. A. (1976). *A Point Energy and Mass Balance Model of a Snow Cover*. NOAA Technical Report NWS 19.
- Berger, K., Anderson, R. B., & Kröninger, H. (1975). Parameters of lightning flashes. *Electra*, 41, 23–37.
- Boone, A., & Etchevers, P. (2001). An intercomparison of three snow schemes of varying complexity coupled to the same land surface model. *Journal of Hydrometeorology*, 2(4), 374–394.
- Chew, T. P., & Lee, S. X. X. (2021). The impact of direct lightning strike damages on PV modules in a large Malaysian PV farm. *Journal of the Institution of Engineers, Malaysia*, 82(2).
- Chow, V. T., Maidment, D. R., & Mays, L. W. (1988). *Applied Hydrology*. McGraw-Hill. ISBN `978-0-07-010810-3`.
- CIGRE Working Group C4.407 (2013). *Lightning Parameters for Engineering Applications*. Technical Brochure 549.
- EN 13000:2010+A1:2014. *Cranes — Mobile cranes* (wind load & operating wind limits).
- Gallaway, B. M., et al. (1979). *Pavement and Geometric Design Criteria for Minimizing Hydroplaning*. Report FHWA-RD-79-31, U.S. Federal Highway Administration.
- Hedstrom, N. R., & Pomeroy, J. W. (1998). Measurements and modelling of snow interception in the boreal forest. *Hydrological Processes*, 12(10–11), 1611–1625.
- Hock, R. (2003). Temperature index melt modelling in mountain areas. *Journal of Hydrology*, 282(1–4), 104–115.
- IEC 60099-4:2014. *Surge arresters — Part 4: Metal-oxide surge arresters without gaps for a.c. systems*.
- IEC 62305-1:2010 & IEC 62305-3:2010. *Protection against lightning — General principles & Physical damage to structures*.
- IEC 60479-1:2018. *Effects of current on human beings and livestock — Part 1: General aspects*.
- IEEE Std 80-2013. *IEEE Guide for Safety in AC Substation Grounding*.
- IEEE Std 1243-1997. *IEEE Guide for Improving the Lightning Performance of Transmission Lines*.
- ISO 4302:2016. *Cranes — Wind load assessment*.
- ISO 7243:2017. *Ergonomics of the thermal environment — Assessment of heat stress using the WBGT index*.
- Jones, K. F. (1998). A simple model for freezing rain ice loads. *Atmospheric Research*, 46(1–2), 87–97.
- Makkonen, L. (2000). Models for the growth of rime, glaze, icicles and wet snow on structures. *Phil. Trans. Royal Society A*, 358(1776), 2913–2939.
- Monteith, J. L., & Unsworth, M. H. (2013). *Principles of Environmental Physics* (4th ed.). Academic Press.
- Osczevski, R., & Bluestein, M. (2005). The new wind chill equivalent temperature chart. *Bull. Amer. Meteor. Soc.*, 86(10), 1453–1458.
- Penman, H. L. (1948). Natural evaporation from open water, bare soil and grass. *Proc. Royal Society A*, 193(1032), 120–145.
- Pomeroy, J. W., & Gray, D. M. (1995). *Snowcover Accumulation, Relocation and Management*. NHRI Science Report No. 7.
- Price, C., & Rind, D. (1992). A simple lightning parameterization for calculating global lightning distributions. *Journal of Geophysical Research*, 97(D9), 9919–9933.
- Shuttleworth, W. J. (1993). Evaporation. In D. R. Maidment (Ed.), *Handbook of Hydrology* (ch. 4). McGraw-Hill.

---

## Pre-validation (2026-12-12)

Applied from `docs/research/prevalidate-air-water-weather.md` (§7.4, corrections 12, 22 and 23). Costs are that
report's estimates; none is measured in the real core.
- §1.2, §6.2: run-time run-off and erosion on active patches handed to `kn-water-surface` `runoff/`; level pools lift
  the 255 mm cap in pits; skips carve no new creeks, accepted 2026-12-12 (correction 23).
- §4: crane booms take wind by ISO 4302 section solidity at ≤ 12 stations (correction 12).
- §5: the surface grid's cost is part of the spread 1 Hz tick, not 0.05 ms (correction 22).

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md`, `docs/research/verified-reference-data-B.md`
correction 5): crane wind limits corrected (the chart's $v_i$ in service, ISO 4302's 20 m/s the design gust, not a stow
limit, 24–36 m/s out of service by region) in §4 and WTH-18; §1.2 states the run-off owner on active patches (C13); the
time-skip rule recorded as accepted.
