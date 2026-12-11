# Sound: space, propagation and mix

How every source reaches the listener (distance, delay, Doppler, air, ground, occlusion, diffraction, walls, cabs,
reverb from real geometry), how it is placed around the head, and how hundreds of sources become one clear mix at a
comfortable loudness (`kn-sound-space`, `kn-sound-mix`; plan section 22.1). See [`sound.md`](sound.md) for the master
architecture.

The owner found the first game's mix and sense of space off. A sense of space comes from many small, consistent cues:
direct-to-reverberant ratio, high frequencies lost with distance, the ground's reflection, early reflections from
nearby walls, the decay of the room, the muffling of a closed cab, the shadow of a building, delay and Doppler. Each is
computed here from the world's geometry and air, so they all agree.

**Clean-room rule:** models from published outdoor-acoustics, building-acoustics, room-acoustics, spatial-audio and
loudness standards and papers. Nothing from any other game.

---

## 1. Principles

1. **Physical pressure on the buses.** The signal on every bus is sound pressure at the listener, in pascals. A
   source's level is its simulated sound power; the path applies real spreading, absorption and losses. Mixing
   decisions come after, in one explainable stage (§6).
2. **Geometry from the world, not per place.** The same engine in a tunnel, a forest and a cab sounds right because the
   tunnel, forest and cab are measured by the propagation model, not tagged by hand.
3. **Every path is a little filter and a direction.** Direct, diffracted, transmitted and reflected paths each get a
   gain, an octave-band filter, a delay and a direction; changes are smoothed so a ray result flipping never pops.
4. **Budgeted geometry queries.** Rays are spent where they are heard: the loudest and nearest paths refresh at 30 Hz,
   quiet distant ones at 10 Hz or less.

---

## 2. Propagation

### 2.1 Delay and Doppler by retarded time

The listener at time `t` hears each source as it was at the emission time `t_e`, where
```text
t − t_e = |x_L(t) − x_S(t_e)| / c_eff,      c_eff = c(T, humidity) + w · n̂
```
with `w` the wind vector and `n̂` the unit vector from source to listener (sound carried by a moving medium; Pierce
2019, ch. 1; Ostashev & Wilson 2015). The director keeps a 10 s history ring of each source's 60 Hz state and solves for
`t_e` by fixed-point iteration (it converges in 2–3 iterations for any subsonic source).

- **Synthesised sources** evaluate their state at `t_e` and run their internal clocks at the rate `dt_e / dt`, the
  exact Doppler factor. An engine's crank clock advances by `ω(t_e) · (dt_e / dt)` per output second, so its pitch,
  rhythm and every resonance shift together, as in life, with no resampling.
- **Events** are scheduled at their emission time plus the path delay. Recorded grains are resampled by `dt_e / dt`.
- **The delay is real.** A machine 340 m away is heard one second after it is seen; a hammer on a distant site is out
  of step with its swing, as it is in life. Thunder's long delay uses the same rule (`sound-world.md` §4).
- **Memory stays small.** No kilometre-long delay lines: synthesis is evaluated, not delayed. Each voice keeps a short
  emission buffer (150 ms, about 29 KB) for early reflections; the eight most important voices keep 1.5 s for distant
  echoes (§2.4).
- **Teleports** (a camera cut, photo mode, a respawn) reset the solution and crossfade over 50 ms instead of sweeping
  the pitch. A source whose radial speed reaches the speed of sound has its Doppler factor clamped at 10 and is logged;
  no vehicle in the plan is supersonic.

### 2.2 Spreading, size and directivity

- **Spreading:** spherical, `p ∝ 1 / r_eff` with `r_eff = sqrt(r² + r_s²)` and `r_s` the emitter's radius, so a source
  at the listener never becomes infinite. Line sources (far traffic, `sound-world.md` §7) spread cylindrically over
  their length.
- **Size:** big sources (a 6 m genset container, a rain sector, a building's plant) are given a spread in the Ambisonic
  encoding (order-weighting; Zotter & Frank 2019, ch. 5), so a large thing never sounds like a point.
- **Directivity:** each emitter has a direction-dependent filter: an open pipe radiates per the Levine–Schwinger
  solution (stronger on-axis as `ka` grows), an engine block is close to omnidirectional at low frequency, a horn is
  beamed. Walking around a machine changes its balance between exhaust, intake and block.

### 2.3 Air, ground and weather

- **Air absorption (ISO 9613-1):** the attenuation coefficient per octave band (63 Hz to 16 kHz) from the simulated
  temperature, humidity and pressure (`kn-atmo`), times the path length. The nine band attenuations are fitted each
  director tick by a low shelf, a high shelf and one peaking section (closed-form designs), accurate to 0.5 dB per band.
  Dry cold air dulls distant sound differently from humid warm air, from the weather's real state.
- **Ground (near, under 200 m):** the ground reflection as a second, delayed path with a spherical-wave reflection
  coefficient from the surface's impedance (Delany & Bazley 1970, from the acoustic material's flow resistivity;
  Attenborough, Li & Horoshenkov 2007). This gives grassland's dip in the few-hundred-hertz range and the brightness of
  sound over water or asphalt. Snow's very low flow resistivity makes it strongly absorbing, so a snowy landscape is
  quiet and dull (Albert 2001).
- **Ground (far):** ISO 9613-2's ground attenuation with the ground factor `G` (0 for hard, 1 for porous) along the
  path, taken from the terrain's acoustic materials.
- **Refraction:** the vertical sound-speed gradient from the temperature profile and wind (`kn-atmo`'s boundary layer)
  bends sound. Following the Harmonoise point-to-point model (Salomons et al. 2011), curved rays (radius
  `R = c / (dc/dz)`) are mapped to an equivalent straight-ray geometry for the ground and barrier calculations. On a
  still night with an inversion, distant traffic and industry carry farther; on a hot afternoon or upwind, a shadow
  zone forms. No fixed "meteorological correction" is applied.
- **Vegetation:** sound through dense foliage loses energy per metre by band (ISO 9613-2, Annex A), applied along the
  part of each path inside vegetation volumes.

### 2.4 Echoes from terrain and large buildings

Large distant surfaces (a cliff, a valley side, a warehouse wall) return discrete echoes at their path delay. The
reverb-zone tracer (§3.4) finds them with its long rays; for the eight most important voices each strong echo is a
delayed tap from the 1.5 s emission buffer (up to about 500 m of extra path) with its reflection filter and direction.
A horn in a quarry answers itself.

### 2.5 The listener

- **First person:** the listener is the person's head (`person-physiology-camera.md`), with its orientation from
  mouse-look; the Ambisonic field is rotated each block with spherical-harmonic rotation matrices (Ivanic & Ruedenberg
  1996).
- **Third person and free cameras:** direction and occlusion from the camera; distance for the player's own vehicle
  measured from the person, so the player's engine does not fade as the camera pulls back (a setting can move all of it
  to the camera). Photo mode and replays listen from the camera.
- **Very near sources** (under 1 m: breath, a switch at arm's length, a hand tool) use direct HRTF with a
  range-dependent head model for the larger level differences between the ears at close range (Duda & Martens 1998).

### 2.6 Underwater

With the head below the surface, propagation switches to water (`c ≈ 1,480 m/s`, seawater absorption by Francois &
Garrison 1982). Sounds from the air cross the surface with the intensity transmission
`4 Z₁ Z₂ / (Z₁ + Z₂)² ≈ 1.1 × 10⁻³` (about −30 dB) and a strong low-pass; underwater sources (propellers, cavitation,
bubbles, a hull's slam) come through clearly. Human localisation underwater is poor, so the binaural decoder narrows
interaural differences toward near-mono.

---

## 3. Geometry: occlusion, diffraction, walls and reverb

### 3.1 Acoustic proxies

Propagation queries a coarse acoustic scene, not render meshes, through a trait so `kn-sound-space` needs no physics or
world crate:

```rust
pub trait AcousticScene {
    /// First surface hit along a ray, with its acoustic material.
    fn ray(&self, origin: [f64; 3], dir: [f64; 3], max: Meters) -> Option<AcousticHit>;
    /// Blocking surfaces between two points, nearest first (up to `cap`).
    fn blockers(&self, a: [f64; 3], b: [f64; 3], cap: usize, out: &mut SmallVec<[Blocker; 4]>);
    /// Diffracting edges of a blocker (roof edge, vertical corners, terrain ridge points).
    fn edges(&self, blocker: &Blocker, out: &mut SmallVec<[Edge; 4]>);
    /// The closed acoustic space (cab, room, tunnel) containing a point, if any.
    fn space_at(&self, p: [f64; 3]) -> Option<SpaceId>;
}
```

`kn-audio-host` implements it over: the terrain heightfield at a coarse level; building shells as boxes and prisms with
wall materials (from the world design being written in `world-buildings-vegetation.md`); closed cab volumes from the
body designer's panels and the cab parts (`docs/catalogue/cab.md`); large parts (containers, tanks, booms) as boxes;
vegetation as attenuating volumes. A bounding-volume hierarchy holds up to 20,000 proxies within 2 km of the listener,
rebuilt incrementally off-thread as the world streams.

Every surface material carries an **acoustic material**: absorption coefficients per octave band (published tables;
Kuttruff 2016, Vorländer 2020), surface mass and bending stiffness for transmission, flow resistivity for ground, and
roughness for scattering and scraping. These ids are requested of the rendering and world designs (`sound.md` §5).

### 3.2 Occlusion and diffraction

For each voice, at 10–30 Hz by importance:
- **Clear path:** direct only.
- **Blocked by a building, a vehicle or terrain:** up to two diffracting edges are found (a building's roof edge and
  the nearer vertical corner, or the highest ridge points of the terrain profile along the path). For each, the
  path-length difference `δ` gives a Fresnel number `N = 2δ / λ` per band and an attenuation by ISO 9613-2's barrier
  formula (Maekawa 1968; capped at 20 dB for one edge and 25 dB for two). Each diffracted path is rendered from its
  edge's direction with its extra delay.
- **Near corners:** for sources within 50 m, the uniform theory of diffraction (Kouyoumjian & Pathak 1974; Tsingos et
  al. 2001) gives a continuous transition at the shadow boundary, so walking around a genset's container or a shed
  corner is smooth.
- **Transmission** through the blocker (§3.3) is a further path when it is louder than the diffracted ones.
- At most three paths per voice; filter coefficients and gains crossfade over 100 ms when the set changes.

### 3.3 Walls, doors and portals

- **Transmission loss** of a panel or wall per band by the mass law, `TL ≈ 20 log₁₀(m f) − 47 dB` (field incidence,
  `m` in kg/m²), with the coincidence dip near `f_c = (c² / 2π) sqrt(m / B)` (Fahy & Gardonio 2007). Doors and windows
  are weaker elements with their own loss, and openings count by area: the composite transmission
  `τ̄ = Σ S_i τ_i / Σ S_i` means a window 1 % open caps a wall at 20 dB, as in life.
- **Rooms to outside through portals:** a source inside a building (a workshop compressor, a genset in its plant room)
  sets the room's reverberant level `L_p = L_W + 10 log₁₀(4 / A)`; each opening and wall then radiates outside as a
  secondary source with `L_W,out = L_p − 6 + 10 log₁₀ S + 10 log₁₀ τ` (EN ISO 12354-4). Outside a shed you hear the
  compressor through its open door, from the door.
- **Outside into rooms** uses the same relations in reverse, feeding the room's reverb (§3.4).

### 3.4 Reverb from real geometry

- **Zone estimation (4–10 Hz):** a stochastic ray tracer on the proxies casts 256 rays from the listener (and 64 from
  each of up to four important sources), each up to six bounces, gathering energy–time histograms per octave band.
  From them: decay time per band, early decay, the fraction of rays escaping to open sky, the mean free path, and up to
  six large reflecting planes near the listener (ground, walls, ceiling, a cab's windscreen) with their materials.
  Estimates are smoothed over 0.5 s so a passing truck does not make the room breathe.
- **Early reflections:** for up to 32 important voices, first-order image sources (Allen & Berkley 1979) in those
  planes, each checked for validity against the plane's extent, rendered as taps from the voice's emission buffer with
  the material's reflection filter and the image's direction. A street canyon's flutter and a wall's slap come from
  here.
- **Late field:** a 16-line feedback delay network (Jot & Chaigne 1991) with a Hadamard feedback matrix, mutually
  prime delays scaled by the mean free path, and per-line absorption filters set so each octave band decays at the
  estimated time (Jot 1992; Välimäki et al. 2012). Its output is decorrelated into first-order Ambisonics, weighted
  toward the directions the reflecting geometry lies in, so the tail comes from the shed's interior, not from the open
  door.
- **Several spaces at once:** up to three networks run: the listener's space (a cab, a shed, a tunnel, outdoors); the
  outside when the listener is in a cab, heard through it; and one neighbouring space coupled through a portal
  (standing in a shed's doorway). Sources send to the space they are in; coupled spaces give the double-slope decay of
  real coupled rooms (Kuttruff 2016, ch. 5).
- **Outdoors:** open fields have little reverb beyond the ground and distant echoes; forests have a real scattered
  reverberation from trunks and foliage (Embleton 1963), which the tracer gets by scattering inside vegetation volumes.

---

## 4. Cabs: inside versus outside

A cab is a small room with walls the player built: volume, glass, steel, trim, seals and openings come from the body
designer and the cab parts.

- **Outside to inside:** each exterior path arriving at the cab passes through the composite transmission of the cab's
  panels by band (mass law, laminated or toughened glass, trim and damping layers, seal state and every open window or
  door fraction). The transmitted sound arrives from the direction of the panel facing the source, encoded at reduced
  Ambisonic order so it is still roughly locatable through the glass but softened, and feeds the cab's reverb. Opening
  a window lets the outside in at once, by its area.
- **Structure-borne boom:** the engine's mounts transmit force into the cab structure. The simulation computes the
  mount forces (`machines-engines.md` §3.4) for the low orders, where cab boom lives; higher frequencies come from the
  block's vibration through the mount transmissibility
  `T(r) = sqrt((1 + (2ζr)²) / ((1 − r²)² + (2ζr)²))`, `r = f / f_n`, from each mount's stiffness and damping. The cab's
  acoustic modes from its dimensions, `f_lmn = (c/2) sqrt((l/L_x)² + (m/L_y)² + (n/L_z)²)`, shape the result, so a
  firing order meeting a cab mode booms at one engine speed, as real cabs do. Road forces through the suspension
  bushes give the road rumble the same way.
- **Interior sources:** the cab's own parts (blower fan, the indicator flasher relay, the seat-belt buzzer, a loose
  tool rattling) are rendered in the cab's space.
- **Cab reverb:** short (about 0.05–0.15 s) from the cab's volume and surfaces, with strong early reflections from the
  windscreen.
- **Open cabs and canopies** (an older tractor, an open excavator) have no room, only shelter and occlusion.
- **Checked:** interior levels measured to ISO 5128 (road vehicles) and ISO 6396 (earth-moving machinery operator
  position) on the virtual microphone, against published figures for the vehicle class.

---

## 5. Spatialisation

### 5.1 One field for many sources, direct paths for the nearest

- **Third-order Ambisonics** (16 channels, ACN order, SN3D normalisation) carries every path of every voice, the reverb
  tails and the sector beds. Encoding a mono path costs 16 multiply-adds per sample, flat for hundreds of sources.
- **Direct HRTF for up to 16 voices:** the most important nearby paths (the player's engine emitters, a person
  talking, a tool in the hand, an alarm in the cab) bypass the Ambisonic field for the sharpest localisation. HRIRs
  are interpolated on a dense grid after onset removal, by magnitude, with the interaural time difference restored from
  a spherical head model, `ITD = (a / c)(θ + sin θ)` (Woodworth's formula).

### 5.2 Decoders

| Output | Decoder | Source |
| --- | --- | --- |
| **Headphones (binaural)** | Spherical-harmonic-domain decode with magnitude-least-squares HRTF filters for third order, 16 × 2 FIR filters of 256 taps, uniformly partitioned FFT convolution | Schörkhuber, Zaunschirm & Höldrich 2018; SADIE II (Armstrong et al. 2018) |
| **Stereo speakers** | Max-rE weighted decode to virtual speakers at ±30° | Zotter & Frank 2019 |
| **5.1, 7.1, 7.1.4** | All-round Ambisonic decoding (AllRAD) with max-rE weights | Zotter & Frank 2012 |
| **The Mac's built-in speaker** | Mono-compatible decode (omnidirectional component with gentle spectral shaping for the small driver) | — |

macOS does not reliably report headphones, so the output type is a setting chosen in the first-run setup (`sound.md`
§9.2, question 8), defaulting to stereo speakers. The device's channel count selects among the speaker layouts.
Head tracking (AirPods) would need the macOS boundary crate (`sound.md` §7.2) and is not planned.

---

## 6. The mix

### 6.1 Calibration

Bus signals are pascals at the ears; `L_p = 20 log₁₀(p_rms / 20 µPa)`. Source powers come from physics, anchored to
published or datasheet sound power where it exists (`sound-machines.md` §15). The sound level meter tool reads these
values directly.

### 6.2 The loudness window: an ear that adapts

Real places span 20 to 130 dB SPL; a Mac's output cannot, and real hearing adapts. A slowly adapting reference level
`L_ref` follows the A-weighted short-term level at the listener, rising with a 0.5 s time constant and falling with a
6 s one, clamped between 30 and 95 dB SPL. One gain maps `L_ref` to the nominal playback loudness, with a compression
ratio of 2.5 : 1 with **ear comfort** on (the default) or 1.5 : 1 with it off. So:
- a genset is still much louder than a pickup, but not 40 dB louder at the speaker;
- stepping from a roaring engine room into a quiet field, the field's birds appear over a few seconds, as hearing
  recovers;
- sounds far below the window (more than 45 dB under `L_ref`) fade into the masking floor and are virtualised.

It is one slow, global, explainable mapping, the sound equivalent of the renderer's exposure, never a per-sound volume
trim.

### 6.3 Audibility, priority and voices

Each candidate path gets an **audibility score** every director tick: its predicted loudness at the listener per band
after propagation, less the masking by louder sources in the same critical bands (a band-spreading estimate after
Zwicker & Fastl 2007), plus an importance boost for a few classes: warnings and alarms, the player's own machine and
tool, and the listener's own body. Sorted by score:
- the top voices render at their best tier (`sound-engines.md` §6; `sound-runtime.md` §2.2), the next at reduced
  tiers, the rest are **virtual**: their state still advances (a crank angle keeps integrating), so they return in
  phase without a restart;
- tier changes have hysteresis (3 dB and 0.5 s) and crossfade over 200 ms;
- warnings always hold a voice.

### 6.4 Buses, ducking and clarity

- **Buses:** World, Own vehicle, Warnings (diegetic, still in 3D), Interface (2D). Their gains are user settings only,
  at 0 dB by default; there are no hand-set per-sound levels anywhere.
- **Ducking:** only the interface ducks the world, by 3 dB (80 ms attack, 300 ms release) while a menu is open.
- **Clarity safeguard:** if a warning's predicted loudness falls within 6 dB of its masked threshold, a dynamic
  equaliser dips the masking bands of the World bus by up to 4 dB until it is clear. Warnings are physically loud
  parts, so this rarely acts.

### 6.5 Loudness targets

| Measure | Target | Standard |
| --- | --- | --- |
| Integrated loudness over a representative 10-minute session | −20 LUFS ± 2 | ITU-R BS.1770-5 gating |
| Short-term loudness maximum | ≤ −10 LUFS; ≤ −6 LUFS for near thunder, explosions and crashes | EBU Tech 3341 |
| True peak | ≤ −1 dBTP (4× oversampled look-ahead limiter on the master) | ITU-R BS.1770-5 Annex 2 |
| Loudness range | 8–18 LU with ear comfort; "Night" ≤ 8 LU; "Wide" ≤ 24 LU | EBU Tech 3342 |
| Interface sounds | short-term ≤ −26 LUFS | — |

−20 LUFS sits between broadcast's −23 (EBU R 128) and louder interactive practice, suited to desktop listening at
moderate volume; the owner's listening sets the final figure (`sound.md` §9.2, question 1).

### 6.6 Fifty machines and still clear

In the site scene (S-M1), measured on the bus stems by `kn-sound-analysis`: the player's engine orders stay at least
6 dB above their masked threshold, every warning at least 10 dB above, no clipping, integrated loudness within target,
and no more than 2 tier changes per voice per 10 s.

---

## 7. Data layout

```rust
pub struct Listener {
    pub position: [f64; 3], pub orientation: Quat,   // head or camera
    pub space: Option<SpaceId>,                      // cab, room or tunnel containing the head
    pub velocity: [f64; 3],
    pub underwater: bool,
}

/// One propagation path of one voice, updated by the director, read by the render thread.
pub struct PathParams {
    pub kind: PathKind,                 // Direct, Diffracted, Transmitted, Reflected, Echo, Ground
    pub gain: f32,                      // spreading and losses, linear pressure
    pub bands: BandFilter,              // fitted shelf/peak sections from octave-band attenuation
    pub delay_extra: Seconds,           // beyond the retarded-time delay (reflections, edges)
    pub direction: [f32; 3],            // in the listener's frame
    pub spread: f32,                    // encoding blur for large or transmitted sources
    pub doppler: f32,                   // dt_e / dt
}

pub struct AcousticMaterial {
    pub absorption: OctaveBands<f32>,   // 63 Hz – 8 kHz
    pub surface_mass: KilogramsPerSquareMeter,
    pub bending_stiffness: NewtonMeters,
    pub flow_resistivity: f64,          // Pa·s/m², for ground impedance (Delany–Bazley)
    pub roughness: Meters,
}

pub struct ReverbZone {
    pub decay: OctaveBands<Seconds>,
    pub mean_free_path: Meters,
    pub open_sky: f32,
    pub planes: SmallVec<[ReflectPlane; 6]>,
    pub tail_direction: [f32; 4],       // first-order weighting of the late field
}
```

---

## 8. Budgets (one M4 P-core, 128-sample block; to be measured)

| Item | Cost | Count |
| --- | --- | --- |
| Path processing (fitted filters, gain, Doppler clock, 3OA encode) | ≈ 1.5 µs per path | ≤ 600 paths |
| Direct HRTF voice | ≈ 3 µs | ≤ 16 |
| Early-reflection taps | ≈ 0.3 µs per tap | ≤ 192 (32 voices × 6) |
| FDN late reverb | ≈ 25 µs per space | ≤ 3 |
| Binaural decode (3OA, 32 convolutions) | ≈ 20 µs | 1 |
| Speaker decode | ≈ 2 µs | 1 |
| Master (window gain, dynamic EQ, true-peak limiter, meters) | ≈ 6 µs | 1 |

Director side: ray queries ≤ 0.4 ms per frame across the job system (about 3,000 rays per frame: voice paths at 10–30
Hz plus the reverb tracer); zone estimation and fits ≤ 0.2 ms per update. Memory: emission buffers ≤ 6 MB, reverb
≤ 1 MB, HRTF filters ≤ 1.5 MB, proxy BVH ≤ 12 MB.

---

## 9. Validation

| ID | Case | Expected | Tolerance |
| --- | --- | --- | --- |
| **SND-04** | 500 Hz source passing at 30 m/s in still air at 20 °C (`c = 343.2 m/s`) | Approaching `500 × 343.2 / 313.2 = 547.9 Hz`; receding `500 × 343.2 / 373.2 = 459.8 Hz` | ±0.2 % |
| **SND-05** | Impulse 343.2 m away at 20 °C, still air | Arrives 1.000 s after emission | ±1 sample |
| **SND-06** | Air absorption coefficients at the ISO 9613-1 table's temperatures and humidities | Equal to the tabulated values | ±0.5 % |
| **SND-13** | Steel panel 1 mm (`m = 7.85 kg/m²`) at 1 kHz, below coincidence (`f_c ≈ 12 kHz`) | `TL = 20 log₁₀(7.85 × 1,000) − 47 = 30.9 dB` | ±0.5 dB |
| **SND-14** | Box room 10 × 8 × 4 m, uniform `α = 0.1`, no air absorption | Sabine `0.161 V / A = 0.161 × 320 / 30.4 = 1.69 s`; the FDN's rendered impulse response measured by Schroeder integration (`T30`, ISO 3382-1) | ±5 % at 500 Hz–2 kHz |
| **SND-18** | Plane waves from 100 directions encoded at third order, decoded max-rE to a 50-point t-design | Energy-vector direction error ≤ 2°, `|r_E| ≥ 0.85` | as stated |

**Reference comparisons** (`sound-runtime.md` §5): drive-bys at 7.5 m (ISO 362-1 geometry) against CC0 recordings
(level, spectrum, Doppler sweep), a vehicle through a tunnel, a voice and an engine in a shed, a cab with doors shut
and open (ISO 5128 levels), and distant traffic at night against day.

**Edge cases:** listener inside an engine bay or a part (proxy test marks it; paths treated as near-field, no
occlusion flicker); source and listener in the same closed cab (in-space only, no exterior paths); a listener
straddling a doorway (both spaces at their coupling weights); a ray budget exhausted in a dense town (quiet paths keep
their last result and age out; loud ones refresh first); proxies not yet streamed (paths assume open air, crossfade in
when proxies arrive); a cab with every panel removed (no space; plain outdoor propagation).

---

## 10. References

- Albert, D. G. (2001). Acoustic waveform inversion with application to seasonal snow covers. *JASA*, 109(1), 91–101.
- Allen, J. B., & Berkley, D. A. (1979). Image method for efficiently simulating small-room acoustics. *JASA*, 65(4),
  943–950.
- Armstrong, C., Thresh, L., Murphy, D., & Kearney, G. (2018). A perceptual evaluation of individual and
  non-individual HRTFs: a case study of the SADIE II database. *Applied Sciences*, 8(11), 2029.
- Attenborough, K., Li, K. M., & Horoshenkov, K. (2007). *Predicting Outdoor Sound*. Taylor & Francis.
- Delany, M. E., & Bazley, E. N. (1970). Acoustical properties of fibrous absorbent materials. *Applied Acoustics*,
  3(2), 105–116.
- Duda, R. O., & Martens, W. L. (1998). Range dependence of the response of a spherical head model. *JASA*, 104(5),
  3048–3058.
- Embleton, T. F. W. (1963). Sound propagation in homogeneous deciduous and evergreen woods. *JASA*, 35(8), 1119–1125.
- Fahy, F., & Gardonio, P. (2007). *Sound and Structural Vibration* (2nd ed.). Academic Press.
- Francois, R. E., & Garrison, G. R. (1982). Sound absorption based on ocean measurements. Part II: boric acid
  contribution and equation for total absorption. *JASA*, 72(6), 1879–1890.
- Ivanic, J., & Ruedenberg, K. (1996). Rotation matrices for real spherical harmonics: direct determination by
  recursion. *Journal of Physical Chemistry*, 100(15), 6342–6347.
- Jot, J.-M. (1992). An analysis/synthesis approach to real-time artificial reverberation. *Proc. IEEE ICASSP*, 2,
  221–224.
- Jot, J.-M., & Chaigne, A. (1991). Digital delay networks for designing artificial reverberators. *90th AES
  Convention*, preprint 3030.
- Kouyoumjian, R. G., & Pathak, P. H. (1974). A uniform geometrical theory of diffraction for an edge in a perfectly
  conducting surface. *Proc. IEEE*, 62(11), 1448–1461.
- Kuttruff, H. (2016). *Room Acoustics* (6th ed.). CRC Press.
- Maekawa, Z. (1968). Noise reduction by screens. *Applied Acoustics*, 1(3), 157–173.
- Ostashev, V. E., & Wilson, D. K. (2015). *Acoustics in Moving Inhomogeneous Media* (2nd ed.). CRC Press.
- Pierce, A. D. (2019). *Acoustics: An Introduction to Its Physical Principles and Applications* (3rd ed.). Springer.
- Salomons, E., van Maercke, D., Defrance, J., & de Roo, F. (2011). The Harmonoise sound propagation model. *Acta
  Acustica united with Acustica*, 97(1), 62–74.
- Schörkhuber, C., Zaunschirm, M., & Höldrich, R. (2018). Binaural rendering of Ambisonic signals via magnitude least
  squares. *Proc. DAGA 2018*, 339–342.
- Tsingos, N., Funkhouser, T., Ngan, A., & Carlbom, I. (2001). Modeling acoustics in virtual environments using the
  uniform theory of diffraction. *Proc. ACM SIGGRAPH*, 545–552.
- Välimäki, V., Parker, J. D., Savioja, L., Smith, J. O., & Abel, J. S. (2012). Fifty years of artificial
  reverberation. *IEEE Trans. Audio, Speech, and Language Processing*, 20(5), 1421–1448.
- Vorländer, M. (2020). *Auralization* (2nd ed.). Springer.
- Zotter, F., & Frank, M. (2012). All-round ambisonic panning and decoding. *Journal of the Audio Engineering
  Society*, 60(10), 807–820.
- Zotter, F., & Frank, M. (2019). *Ambisonics*. Springer (open access).
- Zwicker, E., & Fastl, H. (2007). *Psychoacoustics: Facts and Models* (3rd ed.). Springer.
- Standards: ISO 9613-1:1993; ISO 9613-2:2024; EN ISO 12354-4:2017; ISO 3382-1:2009; ISO 5128:1980; ISO 6396:2008;
  ISO 362-1:2015; ITU-R BS.1770-5; EBU R 128 (2020); EBU Tech 3341 and 3342.
