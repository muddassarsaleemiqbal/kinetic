# Sound: runtime, feel, tests and listening gates

The audio threads, budgets, voices, memory and sound LOD; determinism and the silent path; haptics, interface sounds
and accessibility; the agent player's ears; and how sound quality is judged at each gate (`kn-sound`, `kn-audio-host`,
`kn-sound-analysis`, `kn-lab-sound`, `kn-listen`; plan sections 1.15, 8.2, 8.3, 9, 13.3, 17.3, 22.1–22.4; rule R17).
See [`sound.md`](sound.md) for the master architecture.

**Clean-room rule:** methods from published real-time audio practice, loudness and listening-test standards. Nothing
from any other game.

---

## 1. Runtime

### 1.1 Threads

```text
 Bevy main thread ── kn-audio-host adapters (≤ 0.15 ms/frame) ──▶ SoundFrame ring (triple buffer)
                                                                        │
 Director thread (background QoS → efficiency core, 120 Hz) ◀──────────────┘
   · retarded-time solve, audibility ranking, tiers, path parameters
   · posts ParamBlock and VoiceCommand records ──▶ rtrb rings (one per render worker)
   · ray-query jobs ──▶ job system (Bevy task pool, off main thread) ──▶ results ring
   · reverb-zone tracer (4–10 Hz), acoustic graph compiles, thunder segment lists
                                                                        │
 Render workers (1–2, user-interactive QoS on P cores, 48 kHz, 128-sample blocks) ◀┘
   · worker k renders its fixed partition of voices into its own 3OA and direct-HRTF accumulators
   · worker 0 sums partitions in fixed order, runs reverb, decode, master
   · pushes finished blocks ──▶ output FIFO (4 blocks, 10.7 ms)
                                                                        │
 Sink: device callback (cpal) pulls from the FIFO | offline sink writes to a buffer or WAV | null sink discards
```

- **Rendering is decoupled from the device callback.** The callback only copies finished blocks from the FIFO, so
  the device's buffer size (macOS may ask for 512 frames) never dictates the block size, and heavy DSP never runs
  inside the operating system's audio thread.
- **Fixed partitions.** Voices are assigned to workers by `VoiceId` parity, not stolen, so the summing order and
  therefore the output bits never depend on timing (§1.6).
- **Thread classes (the frame's thread plan, `rendering.md` §3.5).** macOS does not pin threads; it places them by
  QoS class. "The director runs on an efficiency core" is true only because its thread is set to **background** QoS,
  the only class macOS keeps on efficiency cores (utility may run on a P core; `rendering.md` §3.5); the
  render workers are **user-interactive** (non-real-time) P-core threads, and only Core Audio's own IO thread is
  time-constraint scheduled. QoS is set through the frame's audited boundary crate (`rendering.md` §6.1), so no
  `unsafe` audio-workgroup join is needed.
- **Render ahead.** The workers keep the output FIFO at least **two blocks ahead** of the device (+5.3 ms of latency,
  inside the 4-block FIFO), so scheduling jitter on a busy machine never reaches the callback.

### 1.2 Real-time rules for the render workers

1. **No allocation.** Voice pools, delay lines, modal banks, grain pools and event rings are preallocated at load to
   their caps (§2.2). A new acoustic graph is compiled on the director thread and handed over whole; the old one is
   returned through a ring for the director to free (Bencina 2011).
2. **No locks or waits.** Only wait-free single-producer single-consumer rings (`rtrb`) and triple buffers. Workers
   never wait on the director or the simulation.
3. **No system calls, logging or I/O.** Diagnostics are fixed-size records in a ring, drained by the director.
4. **No panics.** No `unwrap`, `expect`, indexing or casts (project rule 5); slices are walked with iterators and
   checked accessors with a silent fallback.
5. **Bounded work.** Voice and event caps bound every block. If a block takes more than 80 % of its time, the lowest
   ranked voices are shed for the next blocks (with hysteresis) and the overlay counts it.
6. **NaN containment.** Each voice's output is checked per block; a non-finite value resets that voice with a 5 ms
   fade and logs the source once.

### 1.3 Numerics

- **f32 samples, f64 positions.** DSP in f32 with SIMD through `wide`; geometry and clocks in f64.
- **Denormals:** the floating-point control register is never touched (that would need `unsafe`). Recursive filter and
  resonator states below `1e-15` are flushed to zero at the end of each block, which is cheap and deterministic.
- **Transcendentals** through `libm` or fixed tables built at load; no platform `sin` or `exp` in rendering.
- **Random numbers** from a counter-based generator keyed by `(world seed, source id, sample index)`, never by time.

### 1.4 Clocks, latency and A/V sync

- **The mapping.** Sample time is mapped to simulation time with a fixed latency `L` plus a slow correction:
  ```text
  t_sim(n) = t₀ + (n − n₀) / 48,000 − L + δ(n)
  ```
  where `δ` absorbs the device clock's drift relative to the frame clock, estimated by a low-pass on samples consumed
  against frames presented and applied to the control timeline only (audio is never resampled for drift).
- **Latency.** Interpolating between snapshots needs the next one, so sound lags the simulation by one frame plus a
  jitter margin plus the output FIFO and device buffer: about 20 ms in total. Pictures lag the simulation far more:
  the whole-frame pre-validation estimates **≈ 80–90 ms input to photon** with the simulation thread, three drawables
  and fullscreen (`rendering.md` §3.3), not one frame. So `L` is set from the **measured** video latency (`rendering.md`
  `FB-05`, a key-to-lamp test) so that sound lands with the picture:
  within ±20 ms, and never more than 15 ms ahead of it (detectability thresholds, ITU-R BT.1359). A manual "audio
  offset" setting covers Bluetooth headphones, whose latency the system does not report.
- **A late simulation frame.** The director extrapolates each source's state for up to 100 ms (holding derivatives,
  then values), so voices continue smoothly. The simulation never catches up with extra steps (`rendering.md` §3.3:
  each frame advances exactly four steps, and real time slips by a frame after a miss), so the director re-anchors
  its timeline to the slipped clock over 200 ms. Never a gap, never a click.
- **Pause:** the world fades out over 150 ms with its state frozen; interface sounds continue.
- **Replays and slow motion:** sound is re-synthesised from the replayed state, so slow motion keeps natural pitch
  with events spread in time; fast-forward and time skips crossfade to beds only.
- **Offline:** the mapping is exact, 200 samples per simulation step and 800 per frame, with no drift term.

### 1.5 Sinks and devices

| Sink | When | Behaviour |
| --- | --- | --- |
| **Device** | Normal play, only when `KINETIC_SILENT` is not `1` | `cpal` stream at 48 kHz f32 with the device's channel count; asks for a 256-frame buffer; on a stream error or device change (headphones unplugged), rebuilds on the new default device within 500 ms, outputting silence meanwhile; if the device refuses 48 kHz (44.1 kHz on some Bluetooth devices), our own 32-tap windowed-sinc polyphase resampler converts |
| **Offline** | `--sound-render`, agent capture, `kn-listen` | Clocked by simulation frames, sample-exact, deterministic; writes WAV (`hound`) or an in-memory buffer |
| **Null** | Silent runs with no capture requested | Renders fully and discards, so behaviour and CPU cost match play; `KINETIC_SOUND=off` skips sound entirely for headless stress runs |

### 1.6 The silent path and determinism

- **Silent means the device is never touched.** With `KINETIC_SILENT=1`, `kn-audio-host`'s sink factory returns the
  offline or null sink and never calls into `cpal` at all (even enumerating devices initialises the system audio
  layer). The factory is the only code that names `cpal`; a unit test checks that it returns a non-device sink under
  the flag without touching `cpal`. Bevy's `AudioPlugin` stays disabled in every run (`sound.md` §7.3).
- **Offline renders are a pure function** of the snapshot stream, the world seed and the settings: same inputs, same
  bits, at one render worker or two, run after run, on the same build and platform. That holds because time is the
  sample counter, voices are partitioned and summed in fixed order, random streams are counter-based, transcendentals
  are deterministic, and denormals are flushed deterministically. The simulation snapshots are themselves
  bit-identical at any thread count (`PLAN.md` §17.4), so a recorded input script reproduces its sound exactly.
- **Sound never changes the simulation.** No sound value is read by any simulation crate (the layer table forbids the
  dependency).

---

## 2. Budgets, voices and memory

### 2.1 CPU

| Item | Average | Worst | Where |
| --- | --- | --- | --- |
| Render, all workers together | **≤ 1.0 ms per 2.67 ms block** in S-M1 (voice tiers capped to hold it), ≈ 0.2 of a P core typical | ≤ 60 % of one P core per worker, never a missed block | Up to 2 workers, P cores |
| Director | ≤ 0.6 ms per frame (at background's lower E-core clock) | ≤ 1.2 ms | Background QoS, efficiency core |
| Ray queries and reverb tracer | ≤ 0.4 ms per frame | ≤ 0.8 ms | Job system |
| Bevy adapters | ≤ 0.15 ms per frame | ≤ 0.3 ms | Main thread |
| Acoustic graph compile (engine, cab, part banks) | ≤ 0.2 ms each | — | Director, never in a frame-critical path |

### 2.2 Voice tiers and caps

| Class | Cap (rendered) | Notes |
| --- | --- | --- |
| Engines at E-A / E-B / E-C | 12 / 48 / 96 | `sound-engines.md` §6 |
| Continuous machine sources (pumps, motors, gears, tyres, tracks, fans) | 160 | Order and flow kernels |
| Modal events in flight | 128 | Oldest-quietest stolen first, with a 5 ms fade |
| Grain pools (rain, soil, debris) | 6 pools | Capped event rates |
| World beds and callers | 48 beds, 24 callers, 16 insects | `sound-world.md` §10 |
| Paths | 600 | Up to 3 per voice plus ground |
| Direct HRTF voices | 16 | §5.1 of `sound-space-mix.md` |
| Virtual voices | 10,000 | State only, a few bytes each |

### 2.3 The monster scene: S-M1, a 50-machine site in rain at dusk

50 working machines (excavators, loaders, dozers, a mobile crane, a 1 MW genset with its transformer, compressors and
air tools), 20 trucks coming and going, a town edge with traffic, rain at 8 mm/h on steel, glass, foliage and puddles,
a thunderstorm 6 km away, and a listener walking from a closed cab across open ground into a steel shed. Estimated per
128-sample block (to be measured on the owner's Mac):

| Part | Estimate |
| --- | --- |
| 8 engines E-A + 30 E-B + 40 E-C | 144 + 120 + 40 µs |
| 160 machine sources | 300 µs |
| 96 modal events, 4 grain pools | 240 + 40 µs |
| World beds, callers, thunder | 70 µs |
| 520 paths (filters, Doppler clocks, 3OA encode) | 780 µs |
| 16 direct HRTF, 160 reflection taps | 48 + 48 µs |
| 3 reverb spaces, binaural decode, master | 75 + 20 + 6 µs |
| **Total** | **≈ 1.93 ms, split over 2 workers ≈ 0.97 ms each (36 %)** |

**What that costs the frame (pre-validation, 2026-12-12).** Audio renders all the time, so 1.93 ms a block is **72 % of
one P core continuously**, about a fifth of the M4's P cluster and about **12 P-ms a frame** taken from the
simulation's share (`docs/research/prevalidate-frame-budget.md` §1.4, item 4). So the voice tiers are **capped so S-M1
stays ≤ 1.0 ms a block in total** (the earlier per-worker 35 % allowed 1.86 ms): engines shift down a tier earlier
(E-A → E-B → E-C), paths and modal events are capped lower, and the sound tiers are the second CPU item to drop on the
base M4 after streaming (`rendering.md` §2.1). The estimate above is the uncapped load the caps must bring down.

The scene passes when it holds **≤ 1.0 ms a block** and the worst-case budgets with zero underruns over 30 minutes,
under the frame's background-load harness and with the renderer on (`rendering.md` `FB-01`), the clarity measures of
`sound-space-mix.md` §6.6, and memory flat. It is also run at 2× and 4× the machine count: the cost must grow close
to linearly in rendered voices, with the extra machines going virtual or to lower tiers rather than overrunning.

### 2.4 Memory

| Item | Budget |
| --- | --- |
| Voice state and pools (incl. engine delay lines) | ≤ 16 MB |
| Modal banks for parts in the scene | ≤ 4 MB |
| Emission buffers, reflection taps, echoes | ≤ 6 MB |
| Reverb networks and HRTF filters | ≤ 3 MB |
| Acoustic proxies and BVH | ≤ 12 MB |
| Source history rings (10 s at 60 Hz, 2,000 sources) | ≤ 8 MB |
| Recorded texture layers, if any are shipped | ≤ 64 MB, resident FLAC decoded at load |
| Streaming buffers (only if long beds ship) | ≤ 8 MB |
| Agent capture and analysis buffers (only when capturing) | ≤ 32 MB |
| **Total** | **≤ 160 MB typical, ≤ 200 MB worst** |

### 2.5 The performance overlay's sound panel

Render load per worker (average and worst), underruns, shed voices, voices by tier and virtual, event-ring overflow,
ray queries per frame, A/V offset, and loudness meters (momentary, short-term, integrated, true peak). Shown live with
every other budget (R9).

---

## 3. Sound LOD (matching `lod.md`)

Sound LOD is chosen by **audibility**, not distance alone, but the simulation's LOD decides which data exists:

| Simulation LOD (`lod.md`) | Data available to sound | Audio tiers allowed |
| --- | --- | --- |
| **LOD0 Full** (240 Hz) | Everything: crank kernel, per-cylinder `IMEP_k`, network detail, contact events | Any |
| **LOD1 Reduced** (60 Hz) | Pure MVEM (`ω`, load, `ω_tc`), Kron-reduced networks (pump and relief states at boundaries), rigid breakage events | Any; engines fire from the audio clock with uniform `w_k`; fewer contact events |
| **LOD2 Lumped** (30 Hz, Hermite poses) | Compiled engine maps, Ward-equivalent networks, lumped traction | E-B, E-C and simple machine orders; tyre roll; Doppler |
| **LOD3 Statistical** (10 Hz) | Route speed, class, conserved fuel and state | Far-traffic line sources and the residual far field (`sound-world.md` §7–8) |

- **Sound never pins a simulation LOD.** An audible vehicle at LOD1 is rendered as well as its data allows; the LOD0
  radius already covers what is close (`lod.md` §2). Sound's instruments (the sound level meter) read acoustic output
  only and add no pin.
- **No audible step on a transition.** A simulation LOD change behind a voice keeps its tier unless the data forces a
  change; any tier change crossfades over 200 ms with both models running and band levels matched within 1 dB
  (`lod-systems.md` §4.1's "zero audible click").

---

## 4. Feel, interface, accessibility and the agent's ears

### 4.1 Haptics

Keyboard and mouse are the main controls (`PLAN.md` §12.3); a controller's rumble adds feel when one is used, through
`gilrs` via Bevy's rumble requests at 120 Hz:
- **The source is the seat.** `person-physiology-camera.md` already computes the vibration at the person's seat
  (ISO 2631-1). Its signal is split into a low band (engine firing order, road undulation, cab boom) for the large motor
  and a high band (gravel, kerbs, track shoes, gear engagement, ABS valve cycling, a relief valve's buzz) for the small
  one.
- **Events** (impacts, a shear bolt, a contactor in a hand-held tool) add short pulses scaled by their energy.
- Strength is a setting; haptics off by default with no controller. Voice-coil haptics would need the macOS boundary
  crate (`sound.md` §9.2, question 6).

### 4.2 Interface sounds in the clean, premium style

Matching `PLAN.md` §22.2's style:
- **One small family, synthesised:** soft sine and two-operator FM tones with 5–15 ms attacks and 80–250 ms decays,
  tuned to one five-note set so every sound belongs together; a gentle filtered-noise "air" for panel transitions.
- **Sparing:** confirm, back, toggle, error (lower and softer, never harsh), notification, slider detents (rate
  limited). No sound on hover by default.
- **Quiet:** short-term loudness ≤ −26 LUFS, ducking the world by 3 dB only while a menu is open.
- **The builder speaks with the parts' own voices:** a snap is a soft tick, but setting a part down makes a contact
  sound from that part's own modal bank and mass, so a steel beam and a rubber bush sound like themselves; welding and
  bolting are the tools' real sounds.
- **In-vehicle screens are diegetic:** their beeps come from their buzzer part in the cab (`sound-machines.md` §4.4),
  never from the interface bus.

### 4.3 Accessibility

- **Captions** for important sounds above the loudness floor, with direction ("Relief valve blowing, left"; "Air leak,
  behind"), generated from the source class.
- Mono downmix; per-bus volumes; loudness-range modes (Night, Standard, Wide); a "soften harsh sounds" option that
  limits sharp high-frequency peaks (squeals, hisses); a visual cue for every warning.

### 4.4 The agent player hears

The agent player sees only screenshots and presses only keys (R20, `docs/agent-player.md`). Hearing follows the same
rule: it gets what a person's ears get, as an **output capture**, never a state read.
- **New command:** `{"cmd":"audio_capture","frames":N,"path":"..."}` makes the game write its master output for the
  next `N` frames as a 48 kHz WAV (the configured decode: binaural, stereo or mono), plus optionally the Ambisonic
  stem for analysis. Like `screenshot`, it is output only; `kn-agent`'s protocol test that refuses state commands still
  holds.
- **Never the device:** agent runs are silent, so capture comes from the offline sink. Frames are paced at 60 a
  second and the offline sink is clocked by simulation frames, so a capture is exactly aligned with the screenshots
  of the same frames, and the same script gives the same audio.
- **`kn-play` analyses the capture with `kn-listen`:** loudness and true peak, clipping, dropouts and clicks, a
  spectrogram PNG (so the agent can look at it as it looks at screenshots), and order tracks it can compare with the
  tachometer it reads from the screenshot.
- **It files `sound` issues** with the build stamp, steps, capture, spectrogram, expected and actual: silence where an
  engine is visibly running, sound after a source has stopped (a stuck voice), clipping, a dropout, loudness out of
  range, an impact seen at frame `n` but heard more than one frame away, harshness above the sharpness limit.

---

## 5. Tests, checks and listening gates

### 5.1 The few tests (R7)

Hand-calculated physics and standard test signals only; all offline, silent, under 2 s in total, in the sound crates'
own test folders:

| ID | What | Where |
| --- | --- | --- |
| SND-01, 02, 03 | Firing frequency, pipe resonance, Helmholtz resonance | `sound-engines.md` §8 |
| SND-04, 05, 06 | Doppler, propagation delay, ISO 9613-1 absorption | `sound-space-mix.md` §9 |
| SND-07, 08, 19 | Minnaert bubble, aeolian tone, rain near/far consistency | `sound-world.md` §11 |
| SND-09, 10, 11, 12 | Transformer hum, induction slot harmonics, gear mesh, Hertzian contact duration | `sound-machines.md` §15 |
| SND-13, 14, 18 | Mass-law transmission, Sabine decay of the reverb, Ambisonic energy vector | `sound-space-mix.md` §9 |
| **SND-15** | Loudness meter: EBU Tech 3341 test signals (a 1 kHz stereo sine at −23 dBFS reads −23.0 LUFS) | ±0.1 LU |
| **SND-16** | True-peak meter and limiter: EBU Tech 3341 true-peak signals | Within Tech 3341's stated tolerance |
| **SND-17** | Determinism: a 20 s offline render of the engine bench twice, and at 1 vs 2 workers | Identical hashes |

No golden audio files (R7): tests never compare against a stored rendering.

### 5.2 Automated checks (by hand at gates and by the agent player; never in CI)

| Check | Fails when |
| --- | --- |
| Clipping | True peak above −1 dBTP after the limiter, or the limiter reducing gain by more than 6 dB for more than 1 s |
| Loudness | A reference scene's integrated loudness outside −20 ± 2 LUFS; interface sounds above −26 LUFS short-term |
| Dropouts | Any underrun or shed voice outside S-M1's documented shedding |
| Clicks | A high-pass residual spike more than 30 dB above its local median not coinciding with a source event |
| DC and NaN | DC above −60 dBFS; any non-finite value |
| Aliasing | On the sweep scenes (an engine revving to its limit, a VFD ramp), reflected energy above −70 dB re the tone |
| LOD continuity | A band-level jump above 1 dB at a tier or simulation LOD change |
| A/V sync | Impact onsets more than 20 ms from their visible frame, or sound more than 15 ms early |
| Stuck voices | Energy from a source more than 0.5 s after its simulation state went silent |

### 5.3 Reference comparisons (R17)

- **The reference set:** free (CC0) recordings per sound family, used only for comparison and never shipped. A
  manifest in the repository (`docs/sound-references.md`, created with step S0) lists each file's source, licence and
  checksum; the files live in a local cache fetched by a script, outside the app bundle. Where no free recording
  exists (a 1 MW genset, a crane's hydraulics), published sound power and noise figures are the reference
  (`sound-machines.md` §15).
- **The same tools on both:** `kn-sound-analysis` measures our renders and the references identically:
  - third-octave spectra (IEC 61260-1), shape compared after level normalisation, within ±3–4 dB from 50 Hz to 8 kHz;
  - order spectra against speed (engines, pumps, motors, gears), order levels within ±3 dB in their dominant range;
  - modulation spectra (firing rhythm, rain density, bird-song rhythm);
  - loudness (ISO 532-1) and sharpness (DIN 45692), tonality (prominence ratio, ECMA-74);
  - transient envelopes for impacts and switches (attack and decay within ±25 %);
  - load-step dynamics (pitch dip and recovery against the simulated ISO 8528-5 trace);
  - decay time and early decay for spaces (ISO 3382-1);
  - absolute levels against published figures (datasheet `L_pA` at 7 m, ISO 3744 sound power, ISO 362-1 pass-by,
    ISO 5128 interior, ISO 6396 operator position).
- **`kn-listen` writes a comparison page** per scene: spectrograms side by side, the measures with pass or fail, and
  level-matched audio players for the owner.

### 5.4 The reference scenes

| # | Scene | Compared |
| --- | --- | --- |
| R1 | Petrol V8 car: idle, free rev, steady 50 km/h, wide-open pull, overrun | Orders, spectra, rev dynamics |
| R2 | Light turbodiesel pickup: cold start at −10 °C, idle, pull uphill, the turbo | Clatter, spool, load response |
| R3 | 250 kVA diesel genset: start, no-load, 0 → 60 % block load, rejection | Dip and recovery, whistle, bark, ISO 3744 level |
| R4 | Crawler excavator dig-and-load cycle, relief at the curl stop | Pump whine with pressure, relief squeal, engine lug |
| R5 | Mobile crane lift: winch, slew, outriggers, telescoping | Winch and slew orders, clunks |
| R6 | Farm tractor with a PTO baler | PTO and plunger rhythm, engine under load |
| R7 | Truck air system: compressor, governor cut-out purge, brake apply and release, horn | Jet spectra, purge envelope, horn pitch |
| R8 | Electrical room: transformer, contactors closing, star-delta start, VFD ramp, a loose-terminal arc | Hum lines, click envelopes, PWM sidebands |
| R9 | Drive-by at 7.5 m at 50 and 90 km/h on dry asphalt, wet asphalt and gravel | Pass-by level and spectrum, Doppler, wet hiss |
| R10 | Inside versus outside a cab at 80 km/h, doors shut, then a window open | ISO 5128 level, transmission spectrum |
| R11 | Rain on a steel shed roof, a cab roof, a forest and a lake | Spectra, density |
| R12 | Thunderstorm: strikes at 300 m, 2 km and 10 km | Crack, roll duration, spectral tilt |
| R13 | Coast with surf; a mountain stream | Spectra, modulation |
| R14 | Forest at dawn (chorus) and on a summer night (insects) | Activity curves, spectra |
| R15 | Town street at noon; the same town at 3 a.m. from a hill | `L_Aeq`, `L_10`, `L_90`, ambient floors |
| R16 | Driving through a tunnel; a voice and a compressor in a steel shed | Decay times, slapback |
| R17 | Builder: placing steel, aluminium, rubber and timber parts; the interface family | Owner's style judgement |
| R18 | S-M1, the 50-machine site | Clarity measures, budgets |
| S1–S7 | A crane at its limit, a timber beam, a shed collapse, a crossing gust, a harbour at night, a hammer near and far, the moor after the engine stops | [`sound-direction.md`](sound-direction.md) §5 |

### 5.5 The owner's listening sign-off

- **Blind and level-matched:** clips are loudness-matched (−23 LUFS) so level does not bias the judgement, presented
  in random order, with the real recording hidden among them as a reference and a deliberately crude version (a
  pitched loop) as a low anchor, following ITU-R BS.1534-3 (MUSHRA).
- **One question:** "how real does this sound?", from 0 to 100, with free comments, on headphones and on speakers.
  Sessions under 20 minutes to avoid fatigue.
- **Pass:** every scene's median rating at least 70 and none under 60. Every comment becomes an issue.
- **And in the game:** at the Phase 3 gate the owner plays the Pickup in its world; the scene ratings support, never
  replace, that judgement.

### 5.6 Gates

| Gate | Step (`sound.md` §8) | Scenes | Who signs off |
| --- | --- | --- | --- |
| L0 Space | S1 | R9, R10, R16 | Owner |
| L1 Engines and the heart | S2 | R1–R4, R7, R8 | Owner |
| L2 The Pickup's world | S3 (Phase 3 exit) | R1, R2, R9–R17 and free play | Owner |
| L3 Each machine | S5 | That machine's scenes (R3–R8 and new ones) | Owner |
| L4 World at scale | S4 | R11–R15 across biomes, ambient floor sweep | Owner |
| Stress | S3, S5 | R18 at 1×, 2×, 4× | Measured |

---

## 6. `--lab sound`

Benches for the agent player and for listening, each with the performance overlay (keys `1`–`6`, `R` reset, `F3`
budgets, the sound panel, captions):
1. **Engine dyno:** petrol, turbodiesel and genset engines on a dyno; load steps, cold start, swapping the exhaust
   (silencer, straight pipe, a cracked manifold), misfire injection.
2. **Electrical room:** a genset, transformer, contactor panel, star-delta and VFD motors, a breaker trip, an arcing
   terminal.
3. **Hydraulic and air benches:** pumps of each type, a relief at its setting, a cylinder to its stops, a cavitating
   suction; a compressor, governor, dryer purge, brake chambers, a leak, an air horn.
4. **Space:** a drive-by track, a tunnel, a steel shed with a door, a cab with doors and windows, a building corner,
   headphones against speakers.
5. **World:** rain on each material, thunder at chosen distances, a dawn-to-night time-lapse in a forest and a town.
6. **S-M1:** the 50-machine site at 1× to 4×.

---

## 7. Runtime edge cases

- **Device changes and sleep:** the stream is rebuilt on the new default device within 500 ms; after the Mac wakes,
  the director resets the clock mapping and fades in.
- **Window unfocused or covered** (agent runs, the owner working beside the game): rendering continues; only the
  device output follows the system's volume.
- **Save and load:** sound state is not saved, because it is derived. After a load, voices start from the loaded
  simulation state with a 300 ms fade-in; a hot exhaust's cooling ticks resume from its saved temperature.
- **Editing in the builder:** acoustic graphs and modal banks are recompiled off-thread and crossfaded in.
- **Event storms:** rings keep the highest-energy events and count the rest; debris aggregation keeps energy
  (`sound-machines.md` §9.4).
- **Teleports and camera cuts:** retarded-time solutions reset with a 50 ms crossfade (`sound-space-mix.md` §2.1).
- **Overload:** voice shedding with hysteresis, logged, never a dropout.

---

## 8. References

- Bencina, R. (2011). *Real-time audio programming 101: time waits for nothing*. Online article, rossbencina.com.
- EBU Tech 3341. *Loudness Metering: "EBU Mode" Metering to Supplement EBU R 128 Loudness Normalization*.
- EBU Tech 3342. *Loudness Range: A Measure to Supplement EBU R 128 Loudness Normalization*.
- ITU-R BS.1534-3 (2015). *Method for the subjective assessment of intermediate quality level of audio systems*.
- ITU-R BS.1770-5 (2023). *Algorithms to measure audio programme loudness and true-peak audio level*.
- ITU-R BT.1359-1 (1998). *Relative timing of sound and vision for broadcasting*.
- ISO 532-1:2017 (Zwicker loudness); DIN 45692:2009 (sharpness); ECMA-74 (prominence ratio); IEC 61260-1:2014
  (fractional-octave filters); ISO 3382-1:2009; ISO 2631-1:1997; ISO 3744:2010; ISO 362-1:2015; ISO 5128:1980;
  ISO 6396:2008; ISO 8528-5:2022.
- Zwicker, E., & Fastl, H. (2007). *Psychoacoustics: Facts and Models* (3rd ed.). Springer.

---

## Pre-validation (2026-12-12)

Corrections from `docs/research/prevalidate-frame-budget.md` (§8.3, items 15 and 16), applied here: S-M1's 1.93 ms a
block is 72 % of a P core all the time, about 12 P-ms a frame taken from the simulation, so voice tiers are capped to
hold S-M1 at ≤ 1.0 ms a block and the workers render two blocks ahead on non-real-time P-core threads (§1.1, §2.1,
§2.3); the director lands on an efficiency core only through a QoS class, background since 2026-12-12, set through the frame's boundary
crate (§1.1); the video latency the audio offset must match is about 80–90 ms, set from `FB-05`'s measurement, and the
no-catch-up rule replaces "the simulation catches up" (§1.4). Costs are estimates until measured on the owner's Mac.

Consistency pass (2026-12-12; `docs/research/verified-reference-data-B.md` correction 6, `docs/decisions.md` §27): the
director runs at background QoS, the only class macOS confines to efficiency cores; its 0.6 ms is checked at that
class's lower clock.
