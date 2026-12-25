# Sun, sky, radiation and surface energy balance

Domain specification for Kinetic's solar geometry, shortwave/longwave atmospheric radiation, and ground/water/vehicle
surface energy balance (`kn-weather-radiation`, Phase 1h; master hub in [`weather.md`](weather.md); plan sections 12.4,
17.6, 21.2, 24; catalogue [`docs/catalogue/power-electronics.md`](../catalogue/power-electronics.md) `pv_module` and
[`docs/catalogue/thermal.md`](../catalogue/thermal.md); validation case `MKR-01` in [`validation.md`](validation.md)).

One physical radiation engine serves **four** consumers simultaneously with zero inconsistency:
1. **The sky renderer (`PLAN.md` §21.2):** exact solar & lunar direction vectors, twilight colour/irradiance, cloud
   transmission, and sky-dome luminance.
2. **Photovoltaic modules (`pv_module`, `MKR-01`):** exact tilted plane-of-array (POA) direct, diffuse and ground-albedo
   irradiance in $\text{W/m}^2$ and cell temperature from NOCT/convection.
3. **Ground, roads, bridges and water:** surface temperature $T_s$ (summer asphalt heating, night radiative cooling below
   air temperature, bridge-deck freezing, snowmelt energy, dew and hoarfrost condensation).
4. **Parked vehicles, cabs, hydraulic tanks and batteries (`kn-net-heat`):** solar heating of dark bodywork/cabs/oil
   tanks in sun and radiative night soak below ambient air temperature.

**Clean-room rule:** Every astronomical algorithm, clear-sky transmittance, transposition equation, sky emissivity and
surface energy balance law below comes from published solar-engineering and boundary-layer meteorology references.
Nothing is derived from any other game.

---

## 1. Solar and lunar ephemeris (NOAA / Meeus)

### 1.1 Solar position to $\le 0.01^\circ$

From deterministic simulation clock `sim_clock_s: f64` (seconds elapsed since epoch `2026-01-01 00:00:00 UTC`, integer
tick derived `step_index / 240.0 + epoch_offset`) and world geographic coordinates $(\phi, \lambda)$ (default temperate
coastal island $\phi = 50.0^\circ\text{ N}, \lambda = 0.0^\circ\text{ E}$), solar coordinates follow **Meeus
(*Astronomical Algorithms*, 2nd ed., 1998, ch. 25)** / **NOAA Solar Calculation** (validated against NREL SPA, Reda &
Andreas 2004, to within $\le 0.01^\circ$ over 1950–2050):

1. **Julian centuries from J2000.0:**
   ```text
   JD = 2451545.0 + (sim_clock_s - epoch_j2000_s) / 86400.0
   T  = (JD - 2451545.0) / 36525.0
   ```
2. **Geometric mean longitude $L_0$, mean anomaly $M$, eccentricity $e$ and equation of centre $C$:**
   ```text
   L_0 = mod(280.46646 + T · (36000.76983 + 0.0003032 · T), 360°)
   M   = 357.52911 + T · (35999.05029 - 0.0001537 · T)
   e   = 0.016708634 - T · (0.000042037 + 0.0000001267 · T)
   C   = (1.914602 - T · (0.004817 + 0.000014 · T)) · sin M
       + (0.019993 - 0.000101 · T) · sin(2 M) + 0.000289 · sin(3 M)
   ```
3. **Apparent ecliptic longitude $\lambda_{\text{app}}$, obliquity $\varepsilon$, declination $\delta$, and equation of time $\text{EoT}$:**
   ```text
   Ω   = 125.04 - 1934.136 · T
   λ_a = L_0 + C - 0.00569 - 0.00478 · sin Ω
   ε   = 23.439291 - 0.0130042 · T + 0.00256 · cos Ω
   δ   = asin(sin ε · sin λ_a)
   y   = tan²(ε / 2)
   EoT = 4 · (180/π) · (y sin(2 L_0) - 2 e sin M + 4 e y sin M cos(2 L_0) - ½ y² sin(4 L_0) - 1.25 e² sin(2 M))   [min]
   ```
4. **Solar zenith $\theta_z$, true altitude $\alpha_0$, atmospheric refraction and azimuth $\gamma_s$:**
   ```text
   H        = (true_solar_time_min / 4.0) - 180°                   # hour angle (- morning, + afternoon)
   cos θ_z0 = sin φ · sin δ + cos φ · cos δ · cos H
   α_0      = 90° - θ_z0
   ```
   Near sunrise/sunset ($\alpha_0 > -1^\circ$), standard atmospheric refraction (Bennett 1982; Meeus ch. 16, scaled by
   local $p / T$ from `kn-atmo`, passed in by `kn-couple-weather`) bends the apparent solar disc upward by $\Delta\alpha_{\text{ref}} \approx 0.56^\circ$
   at the horizon:
   ```text
   Δα_ref = (p / 101000) · (283 / T) · (1.02 / tan(α_0 + 10.3 / (α_0 + 5.11))) / 60°     [degrees]
   α_app  = α_0 + Δα_ref,      θ_z = 90° - α_app
   ```
   Azimuth $\gamma_s$ (clockwise from North) converts directly to Kinetic's world unit vector $\hat{\mathbf{s}}$
   (`+y` up, `-z` North, `+x` East).
5. **Lunar position & phase (for night lighting & astronomical tides):**
   Low-precision Meeus ch. 47 lunar longitude/latitude ($\le 0.3^\circ$, 12 periodic terms) gives exact moonrise/moonset,
   phase illumination fraction $f_{\text{moon}} = \frac{1 - \cos\psi_{\text{elong}}}{2}$, night illuminance
   ($\approx 0.25\text{ lx}$ full moon overhead), and synchronises spring/neap tidal range with
   `air-water-hydro.md` §1.2!

---

## 2. Clear-sky, cloudy and tilted-surface solar irradiance

### 2.1 Extraterrestrial flux and air mass

Solar constant $G_{\text{sc}} = 1\,361.0\text{ W/m}^2$ (Kopp & Lean 2011; WMO standard). Eccentricity correction from
day angle $\Gamma_d = 2\pi (d - 1) / 365$ (Spencer 1971; Duffie & Beckman 2013, §1.4):

```text
G_on = G_sc · (1.00011 + 0.034221 cos Γ_d + 0.001280 sin Γ_d + 0.000719 cos(2 Γ_d) + 0.000077 sin(2 Γ_d))
```

Relative optical air mass $m$ follows **Kasten & Young (1989)** (accurate down to $\theta_z = 89^\circ$):

```text
m_0 = 1 / (cos θ_z + 0.50572 · (96.07995 - θ_z_deg)^(-1.6364))
m   = m_0 · (p / 101325.0)                                         # pressure-corrected at mountain elevations
```

### 2.2 Clear-sky irradiance (Ineichen–Perez 2002)

Clear-sky Global Horizontal Irradiance ($\text{GHI}_{\text{clr}}$) and Direct Normal Irradiance ($\text{DNI}_{\text{clr}}$)
use the **Ineichen & Perez (2002)** broadband model (*Solar Energy* 73(3):151–157; standard reference in PV modelling
and IEC 61724):

```text
f_h1 = exp(-h / 8000),           f_h2 = exp(-h / 1250)             # h = elevation (m MSL)
c_g1 = 5.09e-5 · h + 0.868,      c_g2 = 3.92e-5 · h + 0.0387
GHI_clr = c_g1 · G_on · cos θ_z · exp(-c_g2 · m · (f_h1 + f_h2 · (T_L - 1))) · exp(0.01 · min(m, 10.4)^1.8)   # held past 5° up
DNI_clr = b · G_on · exp(-0.09 · m · (T_L - 1))                    with b = 0.664 + 0.163 / f_h1
DHI_clr = max(0, GHI_clr - DNI_clr · cos θ_z)
```

where Linke turbidity $T_L \in [2.0, 5.5]$ derives smoothly from local atmospheric precipitable water (from surface
vapour pressure $e$ via Gueymard 1994) and seasonal aerosol turbidity ($T_L \approx 2.2$ crisp winter air, $3.0$ normal
temperate summer, $4.5$ humid summer haze).

### 2.3 Cloud attenuation across the three cloud layers

From the synoptic grid's three cloud layers $(c_k, \text{LWP}_k)$ (`weather-synoptic.md` §3.2):
- Layer shortwave optical depth (Stephens 1978, *J. Atmos. Sci.* 35(11), effective droplet radius $r_e \approx 10\,\mu\text{m}$):
  $\tau_k = \frac{3}{2} \frac{\text{LWP}_k}{\rho_w r_e}$ ($\tau \approx 8\text{–}60$ for low stratus/nimbostratus; $0.5\text{–}4$ for high cirrus).
- **Direct beam attenuation:** Transmittance along slant path $\tau_{\text{beam}} = \prod_{k=0}^{2} \bigl((1 - c_k) + c_k \exp(-\tau_k / \max(\cos\theta_z, 0.08))\bigr)$
  (with sub-grid broken-cloud spatial variation sampled smoothly from the volumetric cloud noise field so cloud shadows
  visibly sweep across solar panels and terrain!).
- **Total global transmittance (Kasten & Czeplak 1980; Stephens 1978 two-stream diffuse):**
  ```text
  T_cloud = max(0.08,  1 - 0.75 · C_eff^3.4)       # heavy overcast transmits ~10-25% as diffuse grey sky
  GHI     = GHI_clr · T_cloud
  DNI     = DNI_clr · τ_beam
  DHI     = max(0, GHI - DNI · cos θ_z)            # clouds convert direct beam into diffuse sky light
  ```
  Notice the realistic consequence: on a brightly overcast day, direct shadows disappear (`DNI → 0`) while diffuse sky
  light (`DHI`) stays at $120\text{–}250\text{ W/m}^2$ — so an off-grid `pv_module` still produces $15\text{–}25\,\%$
  trickle power, matching real PV monitoring (`MKR-01`)!

### 2.4 Plane-of-array (POA) irradiance on tilted panels (`pv_module`, vehicle skins)

For any tilted surface with unit outward normal $\hat{\mathbf{n}}$ (tilt $\beta$ from horizontal, incidence cosine
$\cos\theta_i = \max(0, \hat{\mathbf{n}} \cdot \hat{\mathbf{s}})$), sky view factor $F_{\text{sky}} = \frac{1 + \cos\beta}{2}$,
and local ground albedo $\rho_g$ (from terrain material / snow cover: $0.14$ asphalt, $0.22$ grass/loam, $0.08$ open
water, $0.75\text{–}0.85$ fresh snow), incident shortwave irradiance uses the **HDKR anisotropic transposition model**
(Hay & Davies 1980; Klucher 1979; Reindl et al. 1990; Duffie & Beckman 2013 §2.16):

```text
A_i   = DNI / G_on                                                 # anisotropy index (circumsolar share)
R_b   = cos θ_i / max(cos θ_z, 0.087)                              # geometric beam factor (capped near horizon)
G_dir = DNI · cos θ_i · s_shadow                                   # s_shadow ∈ [0,1] from terrain/building shadow
G_dif = DHI · (A_i · R_b · s_shadow + (1 - A_i) · F_sky · (1 + f_mod · sin³(β/2)))
G_ref = GHI · ρ_g · (1 - F_sky)
G_POA = G_dir + G_dif + G_ref
```

where $f_{\text{mod}} = \sqrt{\text{DNI}\cos\theta_z / \max(\text{GHI}, 1)}$ accounts for horizon brightening in clear
skies.
- **Snow reflection boost:** Fresh snow ($\rho_g = 0.80$) reflects extra winter sun onto steep south-facing roof/pole
  `pv_module`s and bifacial panels!
- **Snow cover on panels:** When `snow_depth` on a tilted `pv_module` exceeds $10\text{ mm}$ (before sliding off past
  tilt $> 35^\circ$ and $T > 0\,^\circ\text{C}$), snow optical transmittance attenuates $G_{\text{POA}}$ exponentially
  ($\exp(-0.08\,d_{\text{snow,mm}})$), matching `docs/catalogue/power-electronics.md` (`pv_module`: "dirt and snow cover").
  **Built** (`docs/decisions.md` §697): `kn_couple_weather::Tilted` on `kn_net::dc::Panel`.

**As built** (`decisions.md` §1231): walls, trees and hills take the beam from ground and panels (`kn_terrain_world::Caster`, `kn_couple_weather::shade`);
the weather lab's yard has an oak that takes the solar shed's afternoon.

---

## 3. Longwave atmospheric radiation and surface energy balance

### 3.1 Downwelling sky longwave radiation $L_\downarrow$

Clear-sky effective atmospheric emissivity uses **Brutsaert (1975)** (*Water Resources Research* 11(5):742–744) with the
**Crawford & Duchon (1999)** cloud-cover correction (*J. Appl. Meteor.* 38(4):474–480):

```text
ε_clear = min(1.0,  1.24 · (e_hPa / T_air)^(1/7))                  # e_hPa = vapour pressure in hPa
ε_sky   = (1 - C_lw) · ε_clear + C_lw                              # C_lw weights low clouds 1.0, mid 0.7, high 0.3
L_down  = ε_sky · σ · T_air⁴                                       # σ = 5.670374419e-8 W/(m²·K⁴)
```

- On a **clear calm night** ($C_{\text{lw}} = 0$, $T_{\text{air}} = +2\,^\circ\text{C}$, $70\,\%$ RH):
  $\varepsilon_{\text{sky}} = 0.698 \Rightarrow L_\downarrow = 226.9\text{ W/m}^2$ against upward blackbody emission
  $\sigma T^4 = 325\text{ W/m}^2$ — a net radiative heat loss of **$-98\text{ W/m}^2$** straight to space!
- Under **low overcast cloud** ($C_{\text{lw}} \to 1$): $\varepsilon_{\text{sky}} \to 1.0 \Rightarrow L_{\text{net}} \approx 0$ —
  cloudy nights stay mild and resist frost and black ice!

### 3.2 Ground, road and bridge surface temperature (Deardorff 1978 force-restore)

Every coarse weather cell maintains **three canonical surface-temperature archetypes** (natural soil/grass, dark paved
asphalt road, and exposed elevated bridge deck) plus water skin temperature, stepped at `1 Hz` using **Deardorff's
(1978) two-layer force-restore model** (*JGR* 83(C4):1889–1903; Oke 1987 ch. 2):

```text
R_net = (1 - α_s) · G_sw + ε_s · (L_down - σ T_s⁴)                 # net radiation (W/m²)
H     = ρ c_p C_H u_eff · (T_s - T_air)                            # sensible convective heat flux (W/m²)
LE    = L_v · E_surf(T_s, T_air, RH, u_eff, wet)                   # latent evaporation / condensation (W/m²)
G     = (k_g / d_1) · (T_s - T_deep)                               # conduction to deep substrate (0 on bridges!)

C_s · dT_s/dt    = R_net - H - LE - G                              # thin thermal skin (1-5 cm)
C_d · dT_deep/dt = G - (T_deep - T_clim_sub) / τ_season            # diurnal + seasonal deep reservoir
```

Solved by a **linearly implicit 2×2 backward Euler step** (linearising $\sigma T_s^4$ at $T_s^n$ via
$4\sigma (T_s^n)^3$), unconditionally stable even across 10-minute time-skip sub-steps!

**Emergent real-world behaviours (zero scripted triggers):**
- **Hot summer asphalt:** Low albedo ($\alpha_s = 0.14$) + midday $G = 900\text{ W/m}^2$ drives road skin $T_{\text{road}}$
  to **$+55\text{–}62\,^\circ\text{C}$** when air is $+30\,^\circ\text{C}$ — feeding `kn-tyre`'s road conduction
  (`G_sr (T_s − T_road)`) and tyre grip window!
- **Bridge decks freeze before roads:** Bridges have $G = 0$ (no warm soil below) and convection $H$ on **both** top and
  underside ($2 C_H$). On a clear $+2\,^\circ\text{C}$ autumn night, a road stays at $+0.5\,^\circ\text{C}$ from warm
  subsoil conduction while a bridge deck cools radiatively to **$-3\text{ to }-4\,^\circ\text{C}$**, forming black ice
  hours before the highway!
- **Water surface temperature:** Ocean and deep lakes carry large mixed-layer heat capacity ($C_w \sim 4\times 10^7\text{ J/(m}^2\cdot\text{K)}$),
  tracking seasonal mean with $< 1\text{ K}$ diurnal swing — generating realistic coastal advection fog when warm humid
  summer air blows over cool seawater!

### 3.3 Vehicle & machine surface solar heating and night cooling

Every outdoor vehicle, building roof, stationary fuel tank, hydraulic reservoir and battery enclosure connects its
outer-shell thermal nodes in `kn-net-heat` to a lightweight **`WeatherRadiationBoundary` element** (evaluated at `1 Hz`,
coupled smoothly into the 240 Hz heat network):

```text
Q̇_rad,surf = A_surf · f_sky · [ (1 - α_paint) · G_POA(n̂, shadow) + ε_surf · (L_down - σ T_node⁴) ]
Q̇_conv     = A_surf · h_ext(|v_air|) · (T_air - T_node)             with h_ext = 6.0 + 4.0 · |v_air|^0.8  W/(m²·K)
```

where `f_sky = 0.0` automatically inside closed `ShelterBox` hangars/workshops (`air-water-atmosphere.md` §3.3)!
- **Parked machine in summer sun:** A black steel cab roof ($\alpha_{\text{paint}} = 0.85, \varepsilon = 0.90$) at
  $30\,^\circ\text{C}$ ambient and $900\text{ W/m}^2$ reaches **$+68.5\,^\circ\text{C}$** skin temperature, warming the
  cab interior to $+50\,^\circ\text{C}$ (loading `ac_compressor` when started) and pre-heating an exposed hydraulic oil
  tank or Li-ion battery box!
- **Night radiative soak:** A pickup parked outdoors on a clear $+1\,^\circ\text{C}$ night cools its windscreen and bonnet
  to **$-3\,^\circ\text{C}$**, depositing hoarfrost on the glass (requiring cab demist vents / heated screen) while the
  identical pickup parked inside a workshop stays dry at $+12\,^\circ\text{C}$!

### 3.4 Dew and hoarfrost deposition

Whenever a surface's temperature drops below local air dew point ($T_s < T_d$, i.e. surface saturation vapour pressure
$e_s(T_s) < e_{\text{air}}$), vapour condenses onto the surface by turbulent mass transfer (Monteith & Unsworth 2013,
ch. 13; Beysens 1995):

```text
ṁ_cond = max(0,  ρ · C_H · u_eff · (q_v(T_air, RH) - q_sat(T_s)))     [kg/(m²·s), typically 0.02-0.08 mm/h]
```

- If $T_s > 273.15\text{ K}$: deposits as **liquid dew** into the surface water film $h_w$ (damp morning roads, slick
  morning rail heads in `kn-rail` §3.1, damp grass).
- If $T_s \le 273.15\text{ K}$: deposits as **hoarfrost** ($m_{\text{frost}}$, $\rho_{\text{frost}} \approx 150\text{ kg/m}^3$),
  fogging/frosting vehicle `glazing`, whitening roofs and cold bridges, and adding frost traction penalty until melted by
  morning sun or cab demister heat!

---

## 4. Data layout, solver interface and update rates

```rust
/// Global celestial state updated at 1 Hz (64 bytes).
#[derive(Clone, Copy, Debug)]
pub struct SolarState {
    pub sun_dir: DVec3,            // unit vector to apparent sun (world axes: +y up, -z N, +x E)
    pub sun_zenith_rad: f64,
    pub sun_azimuth_rad: f64,
    pub extraterrestrial_w_m2: f64,// G_on
    pub moon_dir: DVec3,
    pub moon_phase: f64,           // [0, 1] illuminated fraction
    pub day_of_year: f64,          // [0, 365.25)
}

/// Point radiation & canonical surface-temperature sample (80 bytes, stack-allocated).
#[derive(Clone, Copy, Debug)]
pub struct RadiationSample {
    pub ghi_w_m2: f64,             // global horizontal irradiance
    pub dni_w_m2: f64,             // direct normal irradiance
    pub dhi_w_m2: f64,             // diffuse horizontal irradiance
    pub longwave_down_w_m2: f64,   // L_down from sky + clouds
    pub sky_emissivity: f64,
    pub t_ground_k: Kelvin,        // natural soil/grass skin temperature
    pub t_road_k: Kelvin,          // paved asphalt road skin temperature
    pub t_bridge_k: Kelvin,        // exposed bridge-deck skin temperature
    pub t_water_k: Kelvin,         // open-water skin temperature
    pub dew_frost_rate_kg_m2_s: f64,
}
```

| Component | Update cadence | Cost (M4, 10 threads) | RAM |
| --- | --- | --- | --- |
| `SolarState` (NOAA/Meeus sun + moon) | `1 Hz` | `< 0.001 ms` | `64 B` |
| Coarse surface energy grid ($256 \times 256$ force-restore) | `1 Hz` of simulated time, spread over the 240 steps in a fixed row schedule (`weather.md` §5.2) | part of the 26–78 ms of work a second the three weather grids cost (estimate, pre-validation 2026-12-12; the first `~0.04 ms` was about 1 ns a cell) | `1.5 MB` (24 B/cell) |
| `irradiance_on_plane(n̂, albedo, shadow)` (PV / vehicle panels) | `1 Hz` | `~20 ns` per panel | `0 B` heap |
| Vehicle/building `WeatherRadiationBoundary` nodes (`≤ 4,096`) | `1 Hz` | `< 0.02 ms` | `128 KB` |

Total `kn-weather-radiation` RAM: **`≤ 1.7 MB`**.

**As built (2026-12-18, plan 1.30 part 1; `docs/decisions.md` §357).** `kn-weather-radiation` (weather group, rank 10)
holds the sun and the sky as pure functions with no grid yet: `Sun::at(clock, &Place)` (Meeus 25 and 28.3 from a
2026-01-01 epoch, Sæmundsson refraction scaled by pressure and temperature, ΔT ignored), `air::air_mass`
(Kasten–Young) and `air::extraterrestrial` (Spencer), `clear::clear_sky` (Ineichen–Perez), `CloudLayer` and
`cloud::through` (random-overlap cover, beam thinned by each layer's optical depth), `Plane` with `isotropic` and
`hdkr`, `moist` (Alduchov–Eskridge saturation over water and ice), `sky` (Brutsaert clear-sky emissivity raised by
the three layers weighted 1, 0.7 and 0.3) and `Exposure::equilibrium` for a surface in sun, sky and air. WTH-07 to 10
and WTH-11b pass; WTH-11b checks the daily top-of-air total against Duffie and Beckman's closed form (eq. 1.10.3).
The moon (`Moon::at`) and the wind-dependent outside film of §3.3
(`convection`) came later.

**As built (2026-12-18, plan 1.30 part 2; `docs/decisions.md` §359).** The surfaces of §3.2 are `ground::Column`: a
stack of layered cells stepped by backward Euler as one tridiagonal solve, not Deardorff's two-layer force-restore. A
force-restore road froze before a lumped 0.2 m deck in every case tried, because one deck temperature holds the whole
slab's heat; cells let the deck's asphalt top cool on its own, as a real deck's does. `Column::soil`, `road` and
`bridge` are the three archetypes (the road on a deep base held at the season's subsoil temperature, the bridge open
beneath, trading convection and longwave with the air and the ground below). Convection is h = 2.8 + 3.0 V (Watmuff et
al. 1977, via Duffie & Beckman §3.15), which leaves out radiation, counted on its own. Dew and hoarfrost (§3.4) form at
(h / c_p)(q_air − q_sat(T_s)), over ice at or below 0 °C, with their latent heat in the same implicit row; a film below
0 °C freezes into `Wetness::ice` and ice or frost above it melts, each with the skin's heat. WTH-11a holds: after ten
clear October days on a 10 °C subsoil the bridge crosses 0 °C at 8.5 h into the +6 → +1 °C night and the road at
9.2 h. The gap is 0.5 K at dawn, not the 3–4 K the text above claims, and the road freezes too; a 30 cm bare concrete
deck with no asphalt can freeze after the road. A ten-minute step lands within 0.1 K of one-minute steps. Water skin
and the 256 × 256 grid come with the moving weather (part 3).

**As built (2026-12-22, plan 1.32; `docs/decisions.md` §572).** The world's roads stand on these columns
(`kn_couple_weather::roads`): each weather cell with loaded terrain has a road and a bridge deck under its own sun, sky,
wind and rain, one film of water, salt, ice and frost on each, freezing at the brine's point. The terrain's patches take
the road's temperature, water and ice from it once a second, so tyres meet hot asphalt, dew that froze and hoarfrost. Rain
takes heat off a hot road (ṁ c_p (T_air − T_s) in the skin's row). The subsoil under a column follows the season
(`Climate::ground`, Kusuda & Achenbach 1965). The map's other cells keep the plain film of `kn-weather`'s ground, from which a
road starts when something first drives there.

**As built (2026-12-18, plan 1.30 part 4; `docs/decisions.md` §370).** `moon::Moon::at` gives the moon's zenith,
azimuth, phase angle, lit fraction, distance and illuminance at the ground from the Astronomical Almanac's
low-precision series (within 0.3° of Meeus example 47.a), Meeus ch. 48 for the phase and Krisciunas & Schaefer (1991)
for its brightness, with 0.172 mag of extinction per air mass; illuminance is the new `kn_units::Lux`. The facade
reads the sun on the calendar's day of the real year at the game's hour, and the moon on the game clock.

---

## 5. Validation cases and edge cases

### 5.1 Validation cases (`WTH-07` to `WTH-11`)

All five cases run in **CI** (`< 20 ms` total):

| ID | Test case | Inputs | Expected values | Source | Tolerance |
| --- | --- | --- | --- | --- | --- |
| **WTH-07** | **Solar zenith & air mass across seasons** | $\phi = 50.0^\circ\text{ N}$, solar noon on summer solstice ($\delta = +23.44^\circ$), equinox ($0^\circ$), winter solstice ($-23.44^\circ$) | $\theta_z = 26.56^\circ, 50.00^\circ, 73.44^\circ$; Kasten–Young $m = 1.1174, 1.5534, 3.4712$; azimuth $180.0^\circ$ | Meeus (1998) ch. 25; Kasten & Young (1989); Reda & Andreas (2004) | `±0.02°` zenith/az; `≤ 0.1%` $m$ |
| **WTH-08** | **Ineichen–Perez clear-sky GHI & HDKR tilted POA** | Summer noon $50^\circ\text{ N}$, $h = 0\text{ m}$, $T_L = 3.0$, $G_{\text{on}} = 1\,316.1\text{ W/m}^2$; south-facing $30^\circ$ panel ($\rho_g = 0.20$) under $G_h = 800, I_b = 750, I_d = 130\text{ W/m}^2$ | Clear-sky $\text{GHI} = 908.5\text{ W/m}^2$; tilted $\text{POA} = 880.7\text{ W/m}^2$ (isotropic check) / HDKR within analytical formula; overcast ($C = 1$) drops $\text{DNI} \to 0$ while $\text{DHI} > 100\text{ W/m}^2$ | Ineichen & Perez (2002); Duffie & Beckman (2013) §2.16 | `≤ 0.2%` vs closed form |
| **WTH-09** | **Brutsaert sky longwave & cloud cover** | $T_{\text{air}} = 20\,^\circ\text{C}$, $\text{RH} = 60\,\%$ ($e = 14.00\text{ hPa}$), $C = 0$ vs $C = 1$ | Clear: $\varepsilon_{\text{clear}} = 0.8030$, $L_\downarrow = 336.3\text{ W/m}^2$, $L_{\text{net}} = -82.5\text{ W/m}^2$; Overcast: $\varepsilon_{\text{sky}} = 1.000$, $L_{\text{net}} = 0.0\text{ W/m}^2$ | Brutsaert (1975); Crawford & Duchon (1999) | `≤ 0.2%` |
| **WTH-10** | **Parked black roof solar heating & clear-night cooling** | (a) Summer sun $G = 900\text{ W/m}^2$, $T_{\text{air}} = 30\,^\circ\text{C}$, $\alpha = 0.85, \varepsilon = 0.90, h = 10\text{ W/(m}^2\cdot\text{K)}$, $L_\downarrow = 350\text{ W/m}^2$; (b) Clear night $G = 0, T_{\text{air}} = +2\,^\circ\text{C}, 70\,\%$ RH, $\varepsilon = 0.92, h = 10$ | (a) Equilibrium $T_s = +68.48\,^\circ\text{C}$ ($\Delta T = +38.48\text{ K}$); (b) Equilibrium $T_s = -4.36\,^\circ\text{C}$ (sub-freezing black-ice/frost onset despite $+2\,^\circ\text{C}$ air!) | Oke (1987); Incropera & DeWitt (2011) | `±0.1 K` |
| **WTH-11** | **Bridge vs road freeze timing & `MKR-01` PV harvest** | (a) 12 h clear cool night ($T_{\text{air}}: +6 \to +1\,^\circ\text{C}$) comparing road ($G > 0$) vs bridge ($G = 0$, 2-sided convection); (b) 24 h clear equinox day feeding `pv_module` (`MKR-01` link) | (a) Bridge crosses $0\,^\circ\text{C}$ before asphalt road; (b) Integrated daily clear-sky GHI matches analytical integral within `≤ 1%` | Deardorff (1978); IEC 61724-1 | Exact freeze order; `≤ 1%` daily Wh |

### 5.2 Edge cases

- **High-latitude modded maps (midnight sun / polar night, $|\phi| > 66.5^\circ$):** Solar zenith never divides by zero;
  air mass and `R_b` clamp smoothly when $\cos\theta_z \le 0$ so twilight diffuse sky fades smoothly through civil
  ($-6^\circ$), nautical ($-12^\circ$) and astronomical ($-18^\circ$) twilight without step discontinuities.
- **Indoor / tunnel / under-bridge shading:** Surfaces inside a `ShelterBox` or under an overpass set $s_{\text{shadow}} = 0$
  and $F_{\text{sky}} = 0$ (replaced by ambient indoor/enclosure temperature $T_{\text{encl}}$), so parked cars in a garage
  neither bake in sun nor frost at night.
- **Solar PV cold-weather $V_{\text{oc}}$ spike (`pv_module`):** On a bright $-15\,^\circ\text{C}$ winter morning, cell
  temperature $T_{\text{cell}} = T_{\text{air}} + \frac{\text{NOCT} - 20}{800} G_{\text{POA}}$ stays cold, raising
  silicon $V_{\text{oc}}$ by $\sim +13\,\%$ — testing whether the player sized their MPPT input voltage headroom (`150 V`
  on `MKR-01`) safely!

---

## 6. References

- Bennett, G. G. (1982). The calculation of astronomical refraction in marine navigation. *Journal of Navigation*, 35(2), 255–259.
- Beysens, D. (1995). The formation of dew. *Atmospheric Research*, 39(1–3), 215–237.
- Brutsaert, W. (1975). On a derivable formula for long-wave radiation from clear skies. *Water Resources Research*, 11(5), 742–744.
- Crawford, T. M., & Duchon, C. E. (1999). An improved parameterization for estimating effective atmospheric emissivity for use in calculating daytime downwelling longwave radiation. *Journal of Applied Meteorology*, 38(4), 474–480.
- Deardorff, J. W. (1978). Efficient prediction of ground surface temperature and moisture, with inclusion of a layer of vegetation. *Journal of Geophysical Research*, 83(C4), 1889–1903.
- Duffie, J. A., & Beckman, W. A. (2013). *Solar Engineering of Thermal Processes* (4th ed.). Wiley. ISBN `978-0-470-87366-3`.
- Gueymard, C. A. (1994). Analysis of monthly average atmospheric precipitable water and turbidity in Canada and Northern United States. *Solar Energy*, 53(1), 57–71.
- Hay, J. E., & Davies, J. A. (1980). Calculation of the solar radiation incident on an inclined surface. *Proc. First Canadian Solar Radiation Data Workshop*, 59–72.
- IEC 61724-1:2021. *Photovoltaic system performance — Part 1: Monitoring*.
- Ineichen, P., & Perez, R. (2002). A new airmass independent formulation for the Linke turbidity coefficient. *Solar Energy*, 73(3), 151–157.
- Kasten, F., & Czeplak, G. (1980). Solar and terrestrial radiation dependent on the amount and type of cloud. *Solar Energy*, 24(2), 177–189.
- Kasten, F., & Young, A. T. (1989). Revised optical air mass tables and approximation formula. *Applied Optics*, 28(22), 4735–4738.
- Klucher, T. M. (1979). Evaluation of models to predict insolation on tilted surfaces. *Solar Energy*, 23(2), 111–114.
- Kopp, G., & Lean, J. L. (2011). A new, lower value of total solar irradiance: Evidence and climate significance. *Geophysical Research Letters*, 38, L01706.
- Meeus, J. (1998). *Astronomical Algorithms* (2nd ed.). Willmann-Bell. ISBN `978-0-943396-61-3`.
- Monteith, J. L., & Unsworth, M. H. (2013). *Principles of Environmental Physics* (4th ed.). Academic Press. ISBN `978-0-12-386910-4`.
- Oke, T. R. (1987). *Boundary Layer Climates* (2nd ed.). Routledge. ISBN `978-0-415-04319-9`.
- Reda, I., & Andreas, A. (2004). Solar position algorithm for solar radiation applications. *Solar Energy*, 76(5), 577–589.
- Reindl, D. T., Beckman, W. A., & Duffie, J. A. (1990). Evaluation of hourly tilted surface radiation models. *Solar Energy*, 45(1), 9–17.
- Spencer, J. W. (1971). Fourier series representation of the position of the sun. *Search*, 2(5), 172.
- Stephens, G. L. (1978). Radiation profiles in extended water clouds. II: Parameterization schemes. *Journal of the Atmospheric Sciences*, 35(11), 2123–2132.

---

## Pre-validation (2026-12-12)

Applied from `docs/research/prevalidate-air-water-weather.md` (§7.4, correction 22, by extension: the report costs
the radiation grid with the synoptic and surface grids). The coarse surface energy grid's 1 Hz update is part of the
26–78 ms of work a second the three grids cost (an estimate from operation counts, not measured), spread over 240
steps in a fixed row schedule; time skips integrate it in closed form and evaluate it once at the end
(`weather-synoptic.md` §5.1). The physics is unchanged.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md`): the pre-validation report cited at `docs/research/` (N1); its share of the spread 1 Hz tick sits in the weather row, 0.30 / 0.40 ms since the rebalance, held by the changed-cells cache (WTH-20, `weather-synoptic.md` §6.2).
