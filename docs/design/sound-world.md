# Sound: the living world

Wind, rain, hail, thunder, water, wildlife, towns, traffic and distant industry, so the world is never quiet and never
fake (`kn-sound-world`; plan sections 20, 22.1 and 23). See [`sound.md`](sound.md) for the master architecture and
[`sound-space-mix.md`](sound-space-mix.md) for how these sources travel to the listener.

The first game's world was quiet. A real place is never silent: even a still winter night in a forest has distant
traffic, a stream, a stirring of branches and the listener's own breath. The answer here is a soundscape made of real
sources, each driven by the weather, the hydrology, the ecology and the statistical world, with ambient floors checked
against measured real places (ISO 12913-1's definition of a soundscape: the acoustic environment as perceived in
context).

**Clean-room rule:** models from published atmospheric acoustics, hydroacoustics, bioacoustics and environmental-noise
literature and standards. Nothing from any other game.

---

## 1. Inputs

| Source | From | Fields |
| --- | --- | --- |
| Wind | `kn-atmo` (`air-water-atmosphere.md`), `weather.md` §3.2 | Wind vector at height, gust and turbulence state, shelter by terrain and buildings, temperature, humidity, pressure |
| Precipitation | `WeatherAudioSnapshot`, `weather-precip.md` | Rain rate, kind (drizzle, rain, sleet, hail, snow), drop-size parameters, hail size, road water film, snow cover, canopy and roof water storage |
| Lightning | `LightningStrikeEvent` (`weather-precip.md`) | Attachment point, channel polyline, peak current |
| Water | `kn-hydro` (`air-water-hydro.md`) | Ocean wave field and shoreline breaking energy, river flow speed, depth and slope, lake waves, puddles |
| Ecology and places | `world-buildings-vegetation.md`, `world-places-validator.md`, `world-roads.md` (other agents) | Biome, vegetation density and type, wetland and coast masks, land use, buildings, roads |
| Time | `weather-radiation.md` | Sun elevation, season, day of year |
| Traffic and people | `lod-systems.md` §4.1 (`LodRenderAudioSnapshot`, LOD3 agents), `person.md` crowds | Agent class, speed, acceleration, road segment; crowd density |
| Grid | `kn-net-ac` | Substation and distribution transformer loading and voltage |

---

## 2. Wind

Wind itself is silent; what we hear is wind meeting things.

- **Vegetation:** leaves and needles moving in turbulent flow. Level rises steeply with wind speed and depends on
  foliage type and density (Fégeant 1999): broadleaf trees rustle with a brighter, more intermittent spectrum, conifers
  give a smoother whoosh, grass and crops a soft hiss. Around the listener, vegetation in eight azimuth sectors is
  rendered as diffuse sector sources in the Ambisonic field (`sound-space-mix.md` §5), each weighted by its foliage
  area and the canopy-height wind from `kn-atmo`, and modulated by the simulated gust field, so gusts are heard
  arriving and passing through the trees.
- **Aeolian tones:** wires, ropes, guy lines, lattice booms, fences and overhead lines shed vortices at
  `f = St · u / D` with `St ≈ 0.2` (Blevins 1990). Near a structural mode, the shedding locks in and the wire sings
  (vortex-induced vibration). Sources come from the parts (crane ropes, booms, masts) and the world's infrastructure
  (overhead lines, fences), each with its diameter and span.
- **Cavities and gaps:** an open window or sunroof in a moving vehicle buffets at the cabin's Helmholtz resonance
  driven by the shear layer; small gaps and seals whistle (edge tones). Inputs from the aero seam's open fractions and
  panel pressures (`air-water.md` §3.4).
- **Buildings and terrain:** broadband flow noise at corners, ridges and through gaps, from the local wind speed; a
  sheltered lee is quiet, a ridge loud, following `kn-atmo`'s shelter model rather than a placed emitter.
- **At the listener:** on foot in strong wind, a gentle low-frequency buffeting at the ears scaled by relative wind
  speed (people hear it too). It is kept modest; there is no microphone-style wind noise.
- **Vehicles:** wind rush outside and inside the cab from the aero panels' dynamic pressure (`air-water.md` §3.4),
  through the cab's transmission (`sound-space-mix.md` §4).

---

## 3. Rain, hail and snow

### 3.1 Drops from the weather's own distribution

The weather gives the rain rate `R` (mm/h). The drop-size distribution is Marshall–Palmer,
`N(D) = N₀ e^(−Λ D)` with `N₀ = 8,000 m⁻³ mm⁻¹` and `Λ = 4.1 R^(−0.21) mm⁻¹` (Marshall & Palmer 1948), and the terminal
velocity `v(D) = 9.65 − 10.3 e^(−0.6 D)` m/s for `D` in mm (Atlas, Srivastava & Sekhon 1973, fitted to Gunn & Kinzer
1949), tilted by the wind. The drop flux onto a surface of area `A` is `A ∫ N(D) v(D) dD`.

### 3.2 What a drop sounds like on each material

| Surface (acoustic material id) | Per-drop model | Source |
| --- | --- | --- |
| Water (puddles, lakes, rivers, sea) | Drops of 0.8–1.1 mm entrain a bubble regularly, which rings at its Minnaert frequency `f = (1 / 2πa) sqrt(3 γ p₀ / ρ)` (about 13–16 kHz), with a slight upward chirp as it rises; larger drops add an impact sound and irregular, lower bubbles | Minnaert 1933; Pumphrey & Crum 1989; Prosperetti & Oguz 1993; van den Doel 2005 |
| Thin metal (cab roof, truck body, shed, corrugated roof) | Drop momentum `m v` as an impulse into the panel's plate modes (`sound-machines.md` §9.1): the drumming on a roof | Modal synthesis |
| Glass | Bright tick through the glazing's modes, softened as a water film builds | Modal synthesis |
| Foliage | Soft leaf impacts and rustle; drips later | Fégeant 1999 |
| Asphalt, concrete, paving | Broadband tick plus a small splash, changing to splashing as the surface film deepens | Film depth from `weather-precip.md` |
| Soil, grass, gravel | Dull impacts, quickly absorbed | — |

Hail uses Hertzian ice-sphere impacts (`sound-machines.md` §9.2) with bounces, sized from the weather's hail diameter;
the dents it leaves are the damage model's. Falling snow is nearly silent; snow cover makes the world quieter and less
reverberant through its high ground absorption, which the propagation model applies automatically (Albert 2001;
`sound-space-mix.md` §2.3).

### 3.3 Near drops and far rain, one model

- **Near field:** within 4 m of the listener, and on the surfaces of the cab or shelter the listener is in, individual
  drops are synthesised as Poisson events from the drop flux of each surface patch (counter-based random stream keyed
  by patch and time, so offline renders repeat exactly). Capped at 3,000 drops a second; beyond the cap, the excess
  joins the far bed.
- **Far field:** the sum of many independent drops has a power spectrum equal to the drop rate times each drop's
  energy spectrum (Campbell's theorem). So each material in each of eight sectors is a shaped noise bed whose spectrum
  is computed from the same flux and per-drop model, and the near and far parts join with no seam.
- **After the rain:** canopy and roof water drain as drips for minutes (rate from the stored water's drainage in
  `weather-precip.md`); gutters and downpipes gurgle at the runoff rate; puddles splash under tyres and feet.
- **Wipers** are parts: their motor and the blade's friction on glass, squeaking when the glass dries.

Closing a cab door or driving under a bridge changes the near field at once (the drops stop landing on that surface)
and the far bed through occlusion, as in `weather.md` §3.2.

---

## 4. Thunder

`weather.md` §3.2 fixes the timing: thunder arrives after `|p_listener − p_bolt| / a(T)`. Here is how it sounds.

- **The channel:** the strike's polyline (`LightningStrikeEvent`) is subdivided into segments of about 10 m with
  tortuous detail (Ribner & Roy 1982). Each segment emits an N-wave whose duration follows the relaxation-radius theory
  from the energy per unit length, scaled from the peak current (Few 1969).
- **Arrival:** each segment's pulse arrives at its own distance over `a(T)`. A channel several kilometres long, at
  different distances along its length, gives the long roll; a segment pointing at the listener gives the sharp crack.
  Each segment arrives from its own direction, so thunder rolls across the sky.
- **Propagation per segment:** spreading, ISO 9613-1 air absorption over its own distance (so near thunder cracks and
  far thunder rumbles), ground reflection, and echoes from terrain and large buildings
  (`sound-space-mix.md` §2.4).
- **Audibility limit:** with the normal temperature lapse, upward refraction makes a shadow zone, so thunder is
  rarely heard beyond about 15–25 km (Fleagle 1949). The shadow-zone distance is computed from the simulated
  temperature gradient and the segment's height (ray acoustics; Pierce 2019, ch. 8).
- **Rendering:** at the strike, a worker computes the segment arrival list (up to 1,000 segments); the render thread
  plays each as a scheduled, filtered, band-limited pulse in its direction. No pre-rendered buffer is kept.

---

## 5. Water

- **Surf:** breaking waves entrain bubble clouds whose size spectrum follows `a^(−10/3)` above the Hinze scale (about
  1 mm) and `a^(−3/2)` below (Deane & Stokes 2002). From the hydro model's breaking energy along the shore, bubble
  populations ring at their Minnaert frequencies (individual near the listener, a bed far away); plunging breakers add
  a low thump. Backwash on a shingle beach rattles the stones at the backwash velocity (beach material from the world).
- **Harbours and hulls:** waves slapping piers and hulls are slam events from the hydro model (`air-water.md` §3.4).
- **Rivers and streams:** turbulence and bubble entrainment grow with flow speed, slope, bed roughness and hydraulic
  jumps at steps and weirs; deep slow water is nearly silent, a shallow stream babbles with small high bubbles, a weir
  roars. Sources sit along the river's polyline where the hydro model's flow entrains air.
- **Lakes:** lapping at the shore at the wind-wave period.
- **Underwater:** when the listener's head is below the surface, see `sound-space-mix.md` §2.6.

---

## 6. Birds, insects and frogs

### 6.1 Who is calling, where and when

An acoustic ecology layer keeps, per 64 m world cell, a density of callers in a few guilds: woodland songbirds, open-
country birds, waterbirds, town birds, gulls at the coast, night birds, crickets and grasshoppers, cicadas, and frogs
and toads. Densities come from biome, vegetation and wetland masks (world design), modulated by:
- **time and season:** a dawn chorus peaking around sunrise, a smaller dusk chorus, night callers after dark, breeding
  season activity (Catchpole & Slater 2008);
- **weather:** birds fall quiet in heavy rain and strong wind; insects need warmth; frogs chorus on warm wet nights;
- **people and machines:** sustained loud noise at a cell drives callers away or quiet; a sudden loud event (a relief
  bang, a crash, thunder) silences them briefly and scatters nearby birds with wing bursts and alarm calls.

Within about 300 m of the listener, callers are individual point sources placed deterministically from the density
field (a bird stays in its tree while you are near), singing in bouts drawn from a counter-based random stream with
refractory gaps. Farther callers form diffuse sector beds per guild.

### 6.2 How they are synthesised

- **Birds:** a physical syrinx model, labia oscillating under air-sac pressure with tension set by "motor gestures"
  (Gardner et al. 2001; Mindlin & Laje 2005), filtered by a simple vocal tract. Each generic, seeded species profile
  is a set of gesture patterns, so songs vary naturally and repeat like real birds' repertoires, without imitating any
  recording.
- **Crickets:** stridulation pulse trains on a 3–8 kHz carrier with a chirp rate that rises with air temperature, as
  Dolbear's law describes (Dolbear 1897).
- **Cicadas and grasshoppers:** tymbal click trains and stridulation buzz, only in heat.
- **Frogs and toads:** pulsed calls through a vocal-sac resonance; chorus density with temperature and humidity.
- **Recordings:** only if the owner chooses (`sound.md` §9.2, questions 2 and 4), as own or licensed calls placed by
  the same ecology layer.

---

## 7. Towns, traffic, trains, aircraft and industry

- **Near vehicles** are full sources at their simulation LOD (`sound-engines.md` §6, `sound-machines.md` §7).
- **Far traffic:** for road segments up to 3 km away, the agents on each segment (LOD3, and LOD2 beyond the voice
  limit) are summed as an incoherent line source. Per-agent emission by vehicle class, speed, acceleration and surface
  uses the CNOSSOS-EU road emission model (Kephalopoulos, Paviotti & Anfosso-Lédée 2012), which is also the anchor for
  checking our full vehicle models' levels. Each segment is propagated with ISO 9613-2 (ground, barriers, absorption)
  and rendered as up to three virtual points in its direction. As traffic thins at night, agents near enough spawn
  transient pass-by voices, so a single distant car is heard coming and going instead of a steady roar.
- **Trains** (`rail.md`): rolling noise from wheel and rail roughness (Thompson 2009), the wheel-flat beat, curve
  squeal, rail-joint clack at `speed / joint spacing`, horns and crossing bells as parts.
- **Aircraft:** their engines and rotors as full sources, heard far away with long propagation over ground.
- **Distant industry:** the town grid's transformers are real network elements, so each substation hums at its real
  loading (`sound-machines.md` §4.2), carried far on a still night; industrial buildings' ventilation and rooftop
  plant are fan sources sized by building type; construction sites and ports run their real machines.
- **Town life:** crowds (`person.md`) give an unintelligible babble from speech-shaped noise at their density;
  footsteps and doors near the listener come from nearby crowd agents; rooftop air-handling units hum by day and drop
  at night.

---

## 8. Ambient floors: never quiet, never noisy for its own sake

**There is no generic hiss.** The floor is made of the far parts of real sources: distant traffic, wind in distant
trees, water, industry, insects. For sources beyond the simulated radius, a residual far field integrates the region's
emission density (statistical-world agents, biome caller densities, grid transformers) over distance shells from 3 to
20 km with air absorption and ground, giving the faint low rumble of a town heard from a hill at night.

**Targets.** Each place type has an A-weighted level range by time of day, taken from published community-noise
surveys and guidance (WHO 1999; ISO 1996-2 practice) and confirmed against calibrated reference recordings at step S4:

| Place | Day `L_Aeq` | Night `L_Aeq` |
| --- | --- | --- |
| Remote countryside, still | 30–40 dB | 20–30 dB |
| Farmland near minor roads | 40–50 dB | 30–40 dB |
| Forest in moderate wind | 40–55 dB | 35–50 dB |
| Suburban street | 45–55 dB | 35–45 dB |
| Town centre | 55–65 dB | 45–55 dB |
| Beside a busy main road | 65–75 dB | 55–65 dB |
| Coast with surf | 55–70 dB | 55–70 dB |

**Weather moves the floors as it does in life:** snow cover absorbs and quiets; night-time inversions refract sound
down so distant traffic and industry carry farther (`sound-space-mix.md` §2.3); wind raises the vegetation floor and
masks distant sources.

**Checked:** offline renders at 24 sample points × 4 times of day on the test region, one-minute `L_Aeq` each, must
fall inside the target band for their place type; the owner listens to a selection at each world gate.

---

## 9. Data layout

```rust
/// One cell of the acoustic ecology layer, updated at 1 Hz around the listener.
pub struct EcologyCell {
    pub guild_density: [f32; GUILDS],     // callers per hectare, after time, season, weather and disturbance
    pub disturbance: Decibels,            // recent noise exposure at the cell
    pub seed: u64,                        // world seed × cell id, for deterministic placement and song
}

/// A road segment's contribution to far traffic, rebuilt at 1 Hz from statistical agents.
pub struct LineSourceSegment {
    pub a: [f64; 3], pub b: [f64; 3],     // world positions, metres
    pub emission: OctaveBands<Watts>,     // CNOSSOS-EU sum over agents on the segment, per metre
    pub surface: AcousticMaterialId,
}

/// The rain model's per-material state for one sector around the listener.
pub struct RainSector {
    pub material: AcousticMaterialId,
    pub wetted_area: SquareMeters,
    pub drop_rate: PerSecond,             // from Marshall–Palmer flux
    pub bed_spectrum: OctaveBands<f32>,   // Campbell sum, matched to the near-field event model
}
```

---

## 10. Budgets (one M4 P-core, 128-sample block; to be measured)

| Item | Cost | Count |
| --- | --- | --- |
| Sector beds (wind, rain, insects, far traffic, far water) in 3OA | ≈ 1 µs each | ≤ 48 |
| Near-field rain drops (pooled grains, 3,000/s cap) | ≈ 12 µs | 1 pool |
| Individual birds and frogs | ≈ 1.5 µs each | ≤ 24 |
| Insects (pulse-train voices) | ≈ 0.5 µs each | ≤ 16 |
| Thunder segments in flight | ≈ 0.2 µs each | ≤ 1,000 over 30 s, ≤ 200 at once |
| Surf and river bubble populations | ≈ 4 µs each | ≤ 6 |
| Transient traffic pass-bys | ≈ 2 µs each | ≤ 12 |
| Director: ecology, line sources, residual far field (1 Hz) | ≤ 0.2 ms per update | — |

Memory: ecology cells around the listener `≤ 2 MB`; line-source segments `≤ 1 MB`; no recorded beds by default.

---

## 11. Validation

| ID | Case | Expected | Tolerance |
| --- | --- | --- | --- |
| **SND-07** | Air bubble of radius 1 mm in water at 101.325 kPa (`γ = 1.4`, `ρ = 998 kg/m³`) | Minnaert frequency `(1 / 2πa) sqrt(3 γ p₀ / ρ) = 3.29 kHz` | ±1 % |
| **SND-08** | Wire `D = 10 mm` in a steady 10 m/s wind | Aeolian tone at `0.2 × 10 / 0.01 = 200 Hz` | ±2 % |
| **SND-19** | Rain at 10 mm/h on a 4 m² steel panel: near-field events vs far-field bed | Band powers of the event stream and the Campbell bed agree | ±0.5 dB per octave |

The thunder delay is already checked by `WTH-16` (`weather.md`); the sound side reuses its strike and air state.

**Reference measures:** CC0 recordings of rain on metal roofs, glass, foliage and water; surf; streams; dawn
choruses; distant traffic; thunder near and far, compared by third-octave spectra, modulation spectra (rain density,
bird-song rhythm), level statistics (`L_10`, `L_90`) and the owner's listening (`sound-runtime.md` §5).

**Edge cases:** a listener under a bridge or in a doorway (drops stop on the sheltering surface, the far bed stays
with occlusion); a storm above the drop cap (excess folded into the bed, energy conserved); a desert or snowfield
with no vegetation (wind and distant sources only, a lower floor); a time skip or fast-forward (the soundscape
crossfades to the new state over 2 s, no rushing birds); the region's edge (the residual far field treats beyond as
sea or empty land, never silence); thousands of LOD3 agents on one segment (one line source, cost unchanged).

---

## 12. References

- Albert, D. G. (2001). Acoustic waveform inversion with application to seasonal snow covers. *JASA*, 109(1),
  91–101.
- Atlas, D., Srivastava, R. C., & Sekhon, R. S. (1973). Doppler radar characteristics of precipitation at vertical
  incidence. *Reviews of Geophysics*, 11(1), 1–35.
- Blevins, R. D. (1990). *Flow-Induced Vibration* (2nd ed.). Van Nostrand Reinhold.
- Catchpole, C. K., & Slater, P. J. B. (2008). *Bird Song: Biological Themes and Variations* (2nd ed.). Cambridge
  University Press.
- Deane, G. B., & Stokes, M. D. (2002). Scale dependence of bubble creation mechanisms in breaking waves. *Nature*,
  418, 839–844.
- Dolbear, A. E. (1897). The cricket as a thermometer. *The American Naturalist*, 31(371), 970–971.
- Fégeant, O. (1999). Wind-induced vegetation noise. Part I: a prediction model. *Acta Acustica united with
  Acustica*, 85(2), 228–240.
- Few, A. A. (1969). Power spectrum of thunder. *Journal of Geophysical Research*, 74(28), 6926–6934.
- Fleagle, R. G. (1949). The audibility of thunder. *JASA*, 21(4), 411–412.
- Gardner, T., Cecchi, G., Magnasco, M., Laje, R., & Mindlin, G. B. (2001). Simple motor gestures for birdsongs.
  *Physical Review Letters*, 87(20), 208101.
- Gunn, R., & Kinzer, G. D. (1949). The terminal velocity of fall for water droplets in stagnant air. *Journal of
  Meteorology*, 6(4), 243–248.
- Kephalopoulos, S., Paviotti, M., & Anfosso-Lédée, F. (2012). *Common Noise Assessment Methods in Europe
  (CNOSSOS-EU)*. JRC Reference Report EUR 25379 EN, Publications Office of the European Union.
- Marshall, J. S., & Palmer, W. M. (1948). The distribution of raindrops with size. *Journal of Meteorology*, 5(4),
  165–166.
- Mindlin, G. B., & Laje, R. (2005). *The Physics of Birdsong*. Springer.
- Minnaert, M. (1933). On musical air-bubbles and the sounds of running water. *Philosophical Magazine*, 16(104),
  235–248.
- Pierce, A. D. (2019). *Acoustics: An Introduction to Its Physical Principles and Applications* (3rd ed.). Springer.
- Prosperetti, A., & Oguz, H. N. (1993). The impact of drops on liquid surfaces and the underwater noise of rain.
  *Annual Review of Fluid Mechanics*, 25, 577–602.
- Pumphrey, H. C., & Crum, L. A. (1989). Underwater sound produced by individual drop impacts and rainfall. *JASA*,
  85(4), 1518–1526.
- Ribner, H. S., & Roy, D. (1982). Acoustics of thunder: a quasilinear model for tortuous lightning. *JASA*, 72(6),
  1911–1925.
- Thompson, D. J. (2009). *Railway Noise and Vibration: Mechanisms, Modelling and Means of Control*. Elsevier.
- van den Doel, K. (2005). Physically based models for liquid sounds. *ACM Transactions on Applied Perception*, 2(4),
  534–546.
- World Health Organization (1999). *Guidelines for Community Noise*. WHO, Geneva.
- ISO 12913-1:2014 *Acoustics — Soundscape — Part 1: Definition and conceptual framework*; ISO 1996-2:2017;
  ISO 9613-1:1993; ISO 9613-2:2024.
