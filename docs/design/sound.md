# Sound design

Master architecture for Kinetic's sound: where every sound comes from, how it reaches the listener, how it is mixed,
run, tested and judged (Phases 2–7 of [`docs/PLAN.md`](../PLAN.md); plan sections 1.15, 8.2, 8.3, 14.1, 17.3, 19.2,
21.2a, 22.1–22.6, 23 and 24; rule R17).

The owner's verdict on the first game (`PLAN.md` §22): **every part of the sound was weak.** Engines sounded fake, the
world was quiet, machines lacked sound, and the mix and sense of space were off. The first game also judged sound only
from numbers, never against a reference recording or by ear (§1.15). This design answers each of those five faults
with a mechanism, a measure and a listening gate.

To keep every document focused and under 900 lines, the parts live alongside this hub:

| Document | Scope | Key methods |
| --- | --- | --- |
| **[`sound-engines.md`](sound-engines.md)** | Piston engines from the simulation | Crank-angle firing pulses phase-locked to `kn-engine`; blowdown pulse from cylinder pressure; digital waveguides of the placed intake and exhaust (runners, Helmholtz plenums, silencers by transfer matrix, radiation filter); turbo shaft and blade orders, surge; Priede block attenuation for combustion noise; valve train, injectors, gears, fans; spectral-model residual grains (own or licensed recordings only) cycle-synchronised, never a pitched loop |
| **[`sound-machines.md`](sound-machines.md)** | Every machine system and contact | Hydraulic pump ripple orders, relief poppet squeal, cavitation, cylinder stick-slip and end knock; compressors, dryer purge, air brake exhaust and leaks (Lighthill jet scaling); contactors, transformer magnetostriction at 2× mains, induction slot harmonics, VFD carrier sidebands, arcs; gear mesh, clutches, chains, PTOs; tracks, buckets in soil, winches and slewing; tyre/road by surface; van den Doel modal impact, scrape and roll from solver contacts; bearing defect frequencies; person |
| **[`sound-world.md`](sound-world.md)** | The living world | Aeolian tones and foliage wind from `kn-atmo`; rain and hail by drop-size distribution on each material (Minnaert bubbles on water, plate modes on roofs); thunder from the strike's tortuous channel at true delay (Ribner & Roy); surf and rivers from bubble populations; procedural birds, insects and frogs by biome, hour, season and weather; towns, traffic (CNOSSOS-EU line sources from the statistical world), trains, aircraft and distant industry; ambient floors from measured real soundscapes so the world is never quiet |
| **[`sound-space-mix.md`](sound-space-mix.md)** | Space, propagation and mix | Retarded-time Doppler and delay; ISO 9613-1 air absorption and ISO 9613-2 ground and barriers; occlusion and Maekawa/UTD diffraction on acoustic proxies; cab transmission loss by mass law and leaks, structure-borne boom from mount forces; geometry-aware reverb (image-source early reflections + Jot FDN late field from ray-traced decay); third-order Ambisonics with SADIE II binaural and AllRAD speaker decoding; physical levels in pascals, an adaptive loudness window, audibility-ranked voices, EBU R128 targets |
| **[`sound-runtime.md`](sound-runtime.md)** | Runtime, feel, tests and gates | Real-time render thread with lock-free rings, no allocation or locks in the callback; budgets, voice tiers and memory; sound LOD on `lod.md`; deterministic offline render and the silent path; haptics, premium UI sounds and accessibility; the agent player's ears; automated checks; reference scenes, measures and the owner's listening sign-off |

**What each thing should sound like**, part by part, the additions this suite lacked (structures that creak under load,
cooling metal, designed silence) and the plan for families where synthesis falls short are in
[`sound-direction.md`](sound-direction.md) (2026-12-22, `PLAN.md` §21.7).

**Hardware target:** Apple M4 Mac mini (4 performance + 6 efficiency cores, 16 GB), 60 fps, simulation at 240 Hz,
audio at **48 kHz** in **128-sample blocks** (2.67 ms). Output to the Mac's built-in speaker, stereo speakers or
headphones; surround layouts supported by the same decoder.

**Clean-room rule:** every model, coefficient and test value comes from published acoustics, DSP and engineering
sources (textbooks, papers and standards cited in each part). No sound, sample, formula, constant or asset from
any other game. CC0 reference recordings are used only for comparison and never shipped (R17).
Permissive dependencies only (no GPL, LGPL, AGPL or MPL).

---

## 1. Principles

1. **Sound is an output of the simulation, never a separate animation** (R21, `PLAN.md` §14.1). Every source reads a
   solver value: crank angle, cylinder pressure, pump pressure, contact impulse, relief flow, rain rate, wind speed.
   If the simulation does not produce the state, the sound does not exist. An unwired horn is silent; a pump with its
   suction line removed cavitates and you hear it. Nothing is triggered by a throttle position or a keypress alone.
2. **No pitched loops.** The fidelity contract (`docs/fidelity.md`) names "a recorded loop pitched up and down" as the
   thing we never do. Pitch, rhythm and level always come from synthesis driven by state. Recorded material, where
   used at all, supplies only micro-texture inside events the simulation produced (`sound-engines.md` §5).
3. **Physical levels first, then a mix.** Every source carries a physical sound power (W, per band) computed from its
   state, and the signal on the internal buses is sound pressure at the listener in pascals. The mix is a final,
   explainable mapping from real pressure to the playback range (`sound-space-mix.md` §6), not a page of hand-set
   volume sliders. A 1 MW genset is louder than a pickup because it radiates more power.
4. **Built things sound like what was built.** The body designer and builder define the parts, so they define the
   sound: exhaust pipe lengths and silencers set the engine's resonances, a cab's panels and seals set its
   transmission loss, a shed's walls set its reverb, a pump's piston count sets its whine. No sound is authored per
   vehicle (R1).
5. **Space is computed, not dialled.** Distance, direction, delay, air absorption, ground, occlusion, diffraction and
   reverb come from the world's geometry and the weather's air, so the same engine sounds right in a tunnel, a forest
   and a closed cab with no per-place tuning.
6. **The world is never quiet, and never noisy for its own sake.** Every place has its real background, set from
   measured soundscapes, made of real sources (wind, leaves, water, birds, insects, distant traffic, transformers),
   not a generic hiss (`sound-world.md` §8).
7. **Silent in automation, judged by ear at gates.** Automated runs never open the audio device (`KINETIC_SILENT=1`);
   the engine still runs and can render offline to a file. Quality is judged against reference recordings by measure
   and by the owner's ear, never by numbers alone (§1.15, R17).
8. **Never a glitch.** The audio thread never allocates, locks, waits on the simulation or panics. A late simulation
   frame, a device change or a NaN degrades gracefully and is logged, never heard as a click (`sound-runtime.md` §1).

---

## 2. Architecture

```text
 Simulation (240 Hz, deterministic)                       Game (Bevy, 60 Hz)
 ──────────────────────────────────                       ──────────────────
 kn-engine / kn-electric-machine / kn-drivetrain ─┐
 kn-net-* (hydraulic, pneumatic, AC, DC)          │  Phase-5 snapshots      kn-audio-host (game group)
 kn-physics contacts, joints, breakage            ├─ (double-buffered) ──▶  · adapters: sim snapshot → SourceFrame
 kn-terrain, kn-tyre, kn-track, kn-rail           │  + timestamped events   · acoustic proxies from world/parts
 kn-atmo, kn-weather, kn-hydro, kn-person         │                         · listener (camera, head, cab, ears)
 kn-couple-lod (LodRenderAudioSnapshot, 60 Hz) ───┘                         · settings, device or offline sink
                                                                                     │ SoundFrame (60 Hz)
                                                                                     ▼
                                     ┌──────────── kn-sound (sound group, no Bevy) ─────────────┐
                                     │ Director thread (120 Hz control)                          │
                                     │  · audibility & voice tiers  · propagation queries        │
                                     │  · reverb-zone estimation    · parameter targets          │
                                     │            │ lock-free rings (rtrb), no locks             │
                                     │            ▼                                              │
                                     │ Render thread(s) (48 kHz, 128-sample blocks)              │
                                     │  sources → propagation → 3OA / direct HRTF → reverb       │
                                     │  → decode (binaural | speakers) → master (window, limiter)│
                                     └──────────────────────────┬───────────────────────────────┘
                                                                ▼
                                Device sink (cpal)  |  Offline sink (WAV, agent capture)  |  Null sink
```

- **One-way flow.** The simulation publishes read-only snapshots and event queues at the end of its step (`machines.md`
  §2.4, `weather.md` §3.2, `damage-wear.md` §3.5, `air-water.md` §3.4, `person.md`, `lod-systems.md` §4.1). Sound never
  writes back, so it can never change a simulation result (`PLAN.md` §17.4).
- **Three clocks, one mapping.** Simulation time (240 Hz steps), frame time (60 Hz) and sample time (48 kHz) are joined
  by one mapping kept by the director: a fixed latency plus a slow drift correction of the control timeline
  (`sound-runtime.md` §1.4). Offline, the mapping is exact: 200 samples per step, 800 per frame.
- **Events are sample-accurate.** Discrete things (a contactor closing, a cylinder at its end stop, a tooth hitting a
  rock, a fuse blowing, a lightning strike) are carried as events stamped with their step and sub-step fraction, so
  they land on the right sample, aligned with the frame that shows them.
- **Sources are objects.** Each emitting part is a source with a position, orientation, directivity and one or more
  synthesis models. A genset is several sources: exhaust outlet, air intake, block, radiator fan, alternator,
  turbocharger. Walking around it changes the balance as it does in life.

---

## 3. Rates

| Rate | What runs | Why |
| --- | --- | --- |
| **48 kHz, per sample** | Oscillators, waveguides, pulse trains, modal resonators, filters, delay lines, Ambisonic encode, decode, limiter | Audio band to 20 kHz with margin for band-limited synthesis |
| **375 Hz, per 128-sample block** | Parameter ramps (linear per block, per-sample smoothing), HRTF interpolation, voice start and stop, event scheduling | 2.67 ms granularity, below audible zipper threshold with ramps |
| **240 Hz, simulation step** | Machine telemetry (crank angle, IMEP, turbo speed, pressures) delivered as 4 samples per frame; event stamps | The engine's own rate; the director interpolates between steps |
| **120 Hz, director** | Audibility ranking, voice tiers, per-voice gains and filters, LOD crossfades, haptics | Twice the frame rate, so a 60 Hz frame always has a fresh target |
| **10–30 Hz, staggered per voice** | Occlusion and diffraction ray queries, ground and barrier paths | Geometry changes slowly; nearer and louder voices refresh faster |
| **4–10 Hz** | Reverb-zone estimation (ray-traced decay, early-reflection planes), cab acoustic state, ambience planning | Rooms and weather change over seconds |
| **1 Hz** | World soundscape planning: bird populations, traffic line-source totals, distant industry | Matches the weather's and the statistical world's update rates |

---

## 4. Budgets summary

Measured on the owner's Mac in the installed build (details and per-voice costs in `sound-runtime.md` §2):

| Item | Average | Worst | Notes |
| --- | --- | --- | --- |
| Render thread(s) | ≤ 35 % of one P-core | ≤ 60 % of one P-core per worker, never a missed block | Up to 2 render workers with fixed voice partitions |
| Director thread | ≤ 0.6 ms per frame | ≤ 1.2 ms | Runs on an efficiency core |
| Acoustic ray queries | ≤ 0.4 ms per frame | ≤ 0.8 ms | Job system, off the main thread |
| Main-thread adapters (Bevy) | ≤ 0.15 ms per frame | ≤ 0.3 ms | Copying snapshots into `SoundFrame` |
| Output latency (event to ear) | ≈ 20 ms in the audio path, then held back by `L` to the measured video latency (about 80–90 ms input to photon) | ≤ 30 ms in the audio path | Matched to the picture within ±20 ms and never more than 15 ms ahead (ITU-R BT.1359); no catch-up after a late frame (`sound-runtime.md` §1.4) |
| Resident memory | ≤ 160 MB | ≤ 200 MB | Inside the CPU-side game, ECS and audio line of `rendering.md`'s memory budget |
| Rendered voices | up to 384 mono emitters | — | Plus unlimited virtual voices kept as state |

The monster scene for sound is **S-M1, the 50-machine site in rain at dusk** (`sound-runtime.md` §2.3): 50 working
machines, 20 trucks, a town edge, rain on steel and foliage, a thunderstorm 6 km away, the listener moving between a
closed cab, open ground and a shed. It must hold the worst-case budgets with zero underruns over a 30-minute run.

---

## 5. What each simulation design hands to sound

The seams already defined in the finished designs, and the few fields sound adds (requested of their owners when each
is implemented; this document does not change theirs):

| Design | Seam already defined | Fields sound adds |
| --- | --- | --- |
| [`machines.md`](machines.md) §2.4, [`machines-engines.md`](machines-engines.md) §3.4, §4 | `ω_crank, θ_crank, IMEP_k[16], p_max, λ, ω_tc, surge_amp, gear_mesh_power, clutch_slip_power, inverter_f_sw, motor_f_e, synchro_clash`; `ExhaustState` (`ṁ_exh, T_exit, v_exit, Δp_pulse`) | Per-cylinder `w_k` (firing factor), injection event angle and rate-of-pressure-rise peak per cycle, wastegate and blow-off flows, fan speed and viscous-clutch slip, belt slip, governor state |
| [`machines-electric.md`](machines-electric.md) | Motor `f_e`, slip, `f_sw`, currents; generator and transformer state | Transformer core flux ratio `B/B_rated` and load current; contactor and relay state-change events with coil type (AC/DC); arc power at contacts; breaker trip events |
| [`machines-drivetrain.md`](machines-drivetrain.md) | Mesh power, slip power, synchro clash, backlash gap stops | Engaged gear pairs' tooth counts and helix flag; lash-impact impulses; chain and belt speeds |
| `kn-net-fluid` (hydraulics, pneumatics; [`validation.md`](validation.md)) | Node pressures, branch flows | Pump speed, displacement fraction, piston/gear count; relief flow and `Δp`; cavitation and aeration indices; solenoid valve events; choked-flow mass rates at exhausts and leaks; compressor loaded/unloaded state |
| [`damage-wear.md`](damage-wear.md) §3.5 | Plastic hinge rate, released strain energy, plastic and sliding power, `spall_level`, `clearance_mm`, leak velocities | Material pair per event; bearing geometry (balls, pitch, contact angle) |
| `kn-physics` contacts | Contact impulses | Per contact: impulse, normal speed, sliding speed, point, material ids, body ids (top-N per step by energy) |
| [`terrain.md`](terrain.md), [`tyres.md`](tyres.md), [`tracks.md`](tracks.md), [`rail.md`](rail.md) | Soil cutting, brush slip, shoe contacts, wheel flats | Cutting power and soil mass-transfer rate per tool; stone-strike events; per-tyre sliding power, surface kind, water film; shoe impact rate |
| [`air-water.md`](air-water.md) §3.4 | Panel `q`, Strouhal shedding, blade passage, `M_tip`, slam impulse, cavitation index, breach flow, breaking energy | None beyond those |
| [`weather.md`](weather.md) §3.2, [`weather-precip.md`](weather-precip.md) | `WeatherAudioSnapshot`; `LightningStrikeEvent` with channel polyline | Drop-size distribution parameters (already computed) |
| [`person.md`](person.md) | `PersonAudioSnapshot` | None |
| [`lod-systems.md`](lod-systems.md) §4.1 | `LodRenderAudioSnapshot` across LOD0–LOD3 | Per-agent vehicle class and speed for LOD3 traffic (already held) |
| `rendering.md`, `world-roads.md`, `world-buildings-vegetation.md`, `world-places-validator.md` (being written by other agents) | Materials, roads, buildings, vegetation | An **acoustic material** id on each surface material (absorption per octave band, transmission mass, roughness), and coarse acoustic proxies for buildings (`sound-space-mix.md` §3.1) |

---

## 6. Two layers over one simulation (`PLAN.md` §24)

| Aspect | Default layer (a game) | Engineering layer (opt-in) |
| --- | --- | --- |
| **What you hear** | The same physically driven sound for everyone | The same |
| **Diagnosis by ear** | A friendly hint when a sound means trouble ("That whine is the pump starving for oil: check the suction hose") | Point-and-read on a sound: "gear pump, 11 teeth × 1,800 rpm = 330 Hz, ripple 4 bar" (explain mode) |
| **Instruments** | None unless picked up | A sound level meter (A/C/Z weighting, `L_eq`, `L_max`, IEC 61672 class-1 behaviour) and a spectrum and order analyser as hand tools; logged to CSV |
| **Maker tools** | — | Noise at a boundary: a genset's or compressor's level at a chosen point by ISO 9613-2, with the model's stated accuracy (`validation.md` §5), so a hobbyist can check a project against a local limit |
| **Settings** | Output (auto, headphones, speakers), overall volume, ear comfort, captions | Every bus, the loudness window's range, propagation and reverb detail, analysis overlays |

The first-hour rule holds: a new player never meets a decibel figure they did not ask for.

---

## 7. Crates and dependencies

### 7.1 Layers

A new layer group `sound` sits on `foundation`, with no Bevy and no simulation crate, so DSP builds and tests fast and
alone (`docs/decisions.md` #9). Only the game crates see both the simulation snapshots and sound.

```text
# Additions to crates/kn-guard/layers.txt
group sound uses foundation
# couple, stress, game, app and tool: one set of group lines for every design, in consistency.md §1.2

# crate                GROUP   RANK
kn-dsp                 sound   10
kn-sound-analysis      sound   11
kn-sound-space         sound   12
kn-sound-engine        sound   12
kn-sound-machine       sound   12
kn-sound-contact       sound   12
kn-sound-world         sound   12
kn-sound-mix           sound   13
kn-sound               sound   14
kn-audio-host          game    30
kn-lab-sound           game    32
kn-listen              tool    39      # below kn-play (40), which uses it (sound-runtime.md §5)
```

| Crate | Purpose | Feature folders |
| --- | --- | --- |
| `kn-dsp` | Deterministic DSP kernels: biquads and SVFs, fractional delays (Lagrange, Thiran), waveguide junctions, band-limited pulses, noise (counter PRNG), partitioned FFT convolution, FDN, Ambisonic SH math, oversampled waveshaping, smoothing | `filter/`, `delay/`, `osc/`, `noise/`, `conv/`, `fdn/`, `sh/`, `smooth/` |
| `kn-sound-analysis` | Measures shared by tests, the lab and the listening reports: BS.1770 loudness and true peak, EBU 3342 LRA, IEC 61260 third-octave bands, order tracking, Schroeder decay, Zwicker loudness and sharpness, tonality, click and dropout detection | `loudness/`, `bands/`, `order/`, `decay/`, `psycho/`, `defects/` |
| `kn-sound-space` | Propagation (retarded time, ISO 9613-1/-2, ground, barriers), occlusion and diffraction against a `AcousticScene` trait, cab transmission, reverb-zone estimation, 3OA encode, binaural and speaker decoders | `propagate/`, `occlude/`, `cab/`, `reverb/`, `ambi/`, `decode/` |
| `kn-sound-engine` | Piston engine synthesis (`sound-engines.md`) | `crank/`, `pulse/`, `guide/`, `muffler/`, `turbo/`, `mech/`, `grain/`, `tiers/` |
| `kn-sound-machine` | Hydraulics, pneumatics, electrical, drivetrain, tracks, tyres, tools, cranes (`sound-machines.md`) | `hydraulic/`, `pneumatic/`, `electric/`, `drive/`, `track/`, `tyre/`, `soil/`, `lift/` |
| `kn-sound-contact` | Modal impact, scrape and roll; modal banks from part shape and material; breakage and debris aggregation | `modal/`, `bank/`, `contact/`, `debris/` |
| `kn-sound-world` | Wind, rain and hail, thunder, water, biophony, towns and traffic, ambient floors (`sound-world.md`) | `wind/`, `precip/`, `thunder/`, `water/`, `bio/`, `town/`, `floor/` |
| `kn-sound-mix` | Voices, audibility, tiers, buses, loudness window, ducking, limiter, captions feed | `voice/`, `rank/`, `bus/`, `window/`, `master/` |
| `kn-sound` | Thin facade: `SoundWorld`, `SoundFrame` input, `render_block`, director and render threads, sinks, offline render | `world/`, `frame/`, `thread/`, `sink/`, `offline/` |
| `kn-audio-host` | Bevy plugin: snapshot adapters, listener and cab state, acoustic proxies from parts and world, device sink via `cpal` (never touched when silent), agent capture, settings | `adapt/`, `listener/`, `proxy/`, `device/`, `capture/`, `settings/` |
| `kn-lab-sound` | `--lab sound` benches (`sound-runtime.md` §6) | `benches/`, `hud/` |
| `kn-listen` | Command-line listening reports: renders scenes offline, measures them against references, writes spectrogram PNGs and a comparison page | `render/`, `compare/`, `report/` |

### 7.2 Safe Rust: no audited boundary crate is needed

`unsafe_code` stays forbidden in every Kinetic crate. Device output goes through `cpal`, whose public API is safe (its
`unsafe` is inside the dependency, as `wgpu`'s is for graphics). Thread priority for the render thread uses a safe
wrapper crate. Denormals are prevented by construction in recursive filters (`sound-runtime.md` §1.3), so no
floating-point control register is touched.

Three features would need direct macOS framework calls and therefore `unsafe` FFI: joining Core Audio's audio
workgroup for real-time scheduling, AirPods head tracking, and Core Haptics voice-coil haptics. None is required for
the design's bar. They are listed as an owner decision (§9.2, question 6): an audited `kn-macos-audio` boundary crate
would be the only exception to the rule and needs the owner's approval.

### 7.3 Dependencies (permissive only; each checked by `cargo deny` on adoption)

| Crate | Licence | Use |
| --- | --- | --- |
| `cpal` | Apache-2.0 | Device output (non-silent runs only) |
| `rtrb` | MIT OR Apache-2.0 | Wait-free single-producer/single-consumer rings between director and render threads |
| `realfft` / `rustfft` | MIT OR Apache-2.0 | Partitioned convolution (HRTF, cab boom), analysis |
| `wide` | Zlib OR Apache-2.0 OR MIT | Portable SIMD (NEON on the M4) with a safe API |
| `claxon` | Apache-2.0 | FLAC decoding of shipped texture layers at load |
| `lewton` | MIT OR Apache-2.0 | Ogg Vorbis streaming, only if long beds are ever shipped |
| `hound` | Apache-2.0 | WAV for offline renders, agent capture and references |
| `thread-priority` | MIT | Render-thread priority on macOS |
| `libm` | MIT OR Apache-2.0 | Deterministic transcendental functions (already used) |
| `gilrs` (via Bevy) | MIT OR Apache-2.0 | Controller rumble |

**Not used:** `bevy_audio` and `rodio` for the game's mix (no custom DSP graph, no offline render, no sample-accurate
events; Bevy's `AudioPlugin` stays disabled in every run, not only silent ones); `symphonia` (MPL-2.0); any C or C++
audio engine through FFI (needs `unsafe`), however permissive its licence. We write our own small DSP set rather than
adopt a general DSP framework, because determinism, allocation-free rendering and our exact parameter model matter
more than breadth.

**Data assets:** the binaural filters come from the SADIE II HRTF database (University of York; Apache-2.0 licence,
attribution kept in `ASSETS-LICENSE.md`), converted offline from SOFA (AES69) into our own compact format by a
one-time tool whose output is committed. Licence to be re-confirmed at conversion.

---

## 8. Phased plan

Sound is not part of the simulation core (`PLAN.md` §17.6) and starts after the core gate, in the plan's order.

| Step | Plan phase | Scope | Exit criteria |
| --- | --- | --- | --- |
| **S0. Runtime** | Phase 2 | `kn-dsp`, `kn-sound` facade, render and director threads, rings, null/offline/device sinks, silent path, `--sound-render`, agent `audio_capture`, `kn-sound-analysis` loudness and defects, master limiter | Offline render bit-identical twice and at 1 vs 2 workers; a silent run provably never constructs a `cpal` host; 1-hour soak with 0 underruns; SND-15, SND-16, SND-17 pass |
| **S1. Space** | Phase 2 | Propagation (retarded time, ISO 9613-1/-2, ground, barriers), 3OA, SADIE II binaural, AllRAD speakers, occlusion, cab transmission, reverb zones and FDN, contact modal framework, UI sounds, `--lab sound` space bench (4) | SND-04–06, SND-13, SND-14, SND-18 pass; listening gate L0 (space): drive-by, tunnel, cab in/out judged by the owner |
| **S2. Engines and the heart** | Phase 2 → 3 | Full engine synthesis (petrol, diesel, turbo), intake and exhaust from placed parts, drivetrain; benches for the electrical, hydraulic and pneumatic networks the core already solves (contactors, transformer, VFD motor, pump, relief, compressor) | `--lab sound` benches 1–3; SND-01–03, SND-09–12 pass; listening gate L1: engine and systems benches against references |
| **S3. The Pickup's world** | Phase 3 (vertical slice) | Tyres by surface, wind, rain, thunder, birds and insects, town and traffic on the 16 km test region; reverb from real geometry; mix and loudness window; haptics; sound LOD | SND-07, SND-08, SND-19 pass; S-M1 at its 16 km-region size within budget; Phase 3 sound sign-off by the owner (L2) |
| **S4. World at scale** | Phase 4 | Statistical traffic line sources, distant industry and substations, coast and rivers, every biome and season, streaming | Ambient floors within measured ranges across the 128 km region; no audible seams crossing biomes |
| **S5. Machines** | Phase 5 | Hydraulics, air brakes and air tools, the AC system at scale, tracks, digging, cranes, tractors and PTOs, rotors and marine | Each ready-built's listening gate (L3) as it lands; S-M1 at full size within budget |
| **S6. Release polish** | Phase 7 | Accessibility, settings, surround layouts, final loudness | Release criteria with the owner |

---

## 9. Open questions

### 9.1 Technical choices, decided here (with the reason)

1. **48 kHz, f32, 128-sample blocks.** Standard device rate on macOS; f32 is ample for 24-bit output with headroom and
   halves memory and SIMD cost against f64.
2. **Own DSP over a framework**, `cpal` for the device, `bevy_audio` disabled always (§7.3).
3. **Third-order Ambisonics for the field, direct HRTF for the 16 nearest sources** (`sound-space-mix.md` §5): sharp
   localisation where it matters, flat cost for hundreds of sources.
4. **Doppler and delay by retarded-time evaluation** of each source's state, not by long delay lines
   (`sound-space-mix.md` §2.1): exact for synthesised sources, memory-cheap at kilometre distances.
5. **Reverb as image-source early reflections plus a 16-line Jot FDN**, its decay set per octave by ray-traced
   estimates over acoustic proxies; convolution only for small fixed filters.
6. **Synthesis carries all state-dependent character; v1 ships no recordings.** Recorded texture layers are added only
   where a listening gate finds synthesis thin, and only from our own or licensed recordings (§9.2, question 2). The
   bank for them is ready from step 2.18a, a family that fails its gate twice gets them, and thunder starts with them
   (`sound-direction.md` §2).
7. **Procedural birds and insects first** (`sound-world.md` §6), recordings only where a listening gate asks for them.
8. **Two render workers with fixed partitions**, deterministic summing order, rather than a work-stealing pool.
9. **Agent hearing is an output capture**, like a screenshot, never a state read (`sound-runtime.md` §4).
10. **No golden audio files in tests** (R7): tests check hand-calculated properties and determinism by rendering twice.

### 9.2 Owner decisions

**Answered by the owner on 2026-12-11: see `docs/PLAN.md` §25.** Where §25 is silent, the recommendation below stands.

Questions 4 to 8 are small and are decided as recommended, under the owner's delegation (generic birds first; real
loudness fatigue tamed by ear comfort, no tinnitus; no `unsafe` macOS audio crate now; no human voices until gameplay
asks; captions offered in the first-run setup). Questions 1 to 3 are asked of the owner. The original list follows.


1. **How loud and harsh are machines by default?** Real relative levels (a large diesel at 1 m is above 100 dB(A); an
   open tractor cab is near 90 dB(A)) mapped through an adaptive loudness window, with an "ear comfort" setting that
   narrows the range. *Recommendation:* real relative levels with ear comfort **on** by default, so the genset feels
   huge without fatiguing.
2. **Recorded or synthesised character?** *Recommendation:* synthesis first; if gates show thinness, our own field
   recordings of a few machines (a diesel genset, a hydraulic pump, an air compressor) processed into residual grains,
   and a licensed library only for nature if procedural birds fail their gate. Recording sessions need access to real
   machines: can the owner arrange any?
3. **Music: none, menu only, or an in-world radio?** *Recommendation:* no music in the world by default (the machines
   and the world are the soundtrack), a short original menu piece commissioned under a buy-out licence, and later a
   radio part that plays only licensed or original music.
   **Owner (`PLAN.md` §25): changed.** An original commissioned dramatic score for menus, big jobs and storms, **plus a quiet
   ambient adaptive score in the world**; the radio part stays a later idea. Clean room: no themes, samples or tracks from
   any other game.
4. **Birds:** generic procedural birds, or species matched to the island's real-world region (once the world design
   fixes one)? *Recommendation:* generic first, region-matched later if the owner wants it.
5. **Hearing realism:** should a very loud place (unenclosed engine room, open cab at full load) sound fatiguing, as
   it does in life, or be tamed? *Recommendation:* real, but tamed by ear comfort; no tinnitus or deafness effects.
6. **One audited `unsafe` boundary crate for macOS audio** (audio workgroup scheduling, AirPods head tracking, Core
   Haptics)? *Recommendation:* not now; revisit after Phase 3 if underruns or haptics demand it.
7. **Human voices** (radio dispatch, site workers calling out, a crane's banksman): in scope, and if so recorded actors
   or none? *Recommendation:* none until Phase 6 gameplay asks for it.
8. **Captions for important sounds on by default?** *Recommendation:* off by default, offered in the first-run setup.

---

## 10. References (index)

Each part lists its full references. The core texts across the whole design:

- Bies, D. A., Hansen, C. H., & Howard, C. Q. (2017). *Engineering Noise Control* (5th ed.). CRC Press.
- Cook, P. R. (2002). *Real Sound Synthesis for Interactive Applications*. A K Peters.
- Heywood, J. B. (2018). *Internal Combustion Engine Fundamentals* (2nd ed.). McGraw-Hill.
- Kuttruff, H. (2016). *Room Acoustics* (6th ed.). CRC Press.
- Munjal, M. L. (2014). *Acoustics of Ducts and Mufflers* (2nd ed.). Wiley.
- Pierce, A. D. (2019). *Acoustics: An Introduction to Its Physical Principles and Applications* (3rd ed.). Springer.
- Smith, J. O. (2010). *Physical Audio Signal Processing*. W3K Publishing.
- Zotter, F., & Frank, M. (2019). *Ambisonics: A Practical 3D Audio Theory for Recording, Studio Production, Sound
  Reinforcement, and Virtual Reality*. Springer (open access).
- Vorländer, M. (2020). *Auralization* (2nd ed.). Springer.
- ISO 9613-1:1993; ISO 9613-2:2024; ITU-R BS.1770-5 (2023); EBU R 128 (2020); EBU Tech 3341, 3342; ITU-R BS.1534-3;
  ITU-R BT.1359; IEC 61260-1; IEC 61672-1; ISO 3382-1; ISO 3744; AES69 (SOFA).

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md` S5, the check's §5 item 17): the latency row
points to `sound-runtime.md` §1.4 (sound held back to the measured 80–90 ms video latency, no catch-up); the small
questions recorded as decided as recommended, under the owner's delegation.
