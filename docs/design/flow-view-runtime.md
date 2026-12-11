# The flow view: runtime, budgets, determinism and validation

Domain specification of how the flow view samples the simulation without stalls, shows 240 Hz values at 60 fps
without aliasing, lays out its data, draws on the GPU, stays inside its budgets on a 100,000-part vehicle, gives
reproducible stills, and is validated. Master: [`flow-view.md`](flow-view.md).

---

## 1. Sampling the simulation without stalls

### 1.1 Threads and the snapshot point

The simulation steps at 240 Hz on its own thread and pool (`docs/decisions.md` §4); the render world runs one frame
behind on Bevy's pipelined render thread (`rendering.md` §3.3). Every fourth step, at the same point the LOD, render and
sound snapshots are published (`lod-systems.md` §4.1), the observer (`kn-couple-flow`) writes one `FlowFrame` for each
pinned vehicle and the visible far-vehicle aggregates.

**Rule: neither side ever waits for the other.** The simulation writes into a free slot; the renderer reads the latest
complete slot. If no new frame arrived (the simulation is behind), the renderer shows the last frame again: patterns
hold still because simulation time did not advance, which is the truth. Nothing is extrapolated.

### 1.2 Exact frame means from cumulative counters

Each network element keeps, in its existing `commit()`:

```text
throughput += flow · Δt        (C for cables, m³ for liquids, kg for gases; per AC conductor: ∫ |I| dt)
dissipated += loss · Δt        (J: I²R, friction Δp·Q, mesh loss, slip loss)
```

and the coupling keeps `work += τ ω Δt` per driven joint. All in `f64`, never reset. The observer reads them once per
frame; the frame's mean flow is `(throughput_now − throughput_then) / Δt_frame`, the exact box-filtered mean over the
four steps, and the frame's mean loss likewise. A 240 Hz ripple (a crank-angle torque pulse, a chattering relay)
therefore enters the picture as its true average, with no aliasing and no extra solver work.

Precision: a 1,000 A conductor running for ten hours accumulates `3.6 × 10⁷ C`; the difference of two such `f64` values
a frame apart (16.7 C) keeps a relative precision of about `5 × 10⁻¹⁰`. Liquids and gases are far inside that.

### 1.3 The observe pass

`kn-couple-flow` calls a bulk `observe` on each pinned vehicle's networks (`flow-view.md` §3.3): one virtual call per
element writing its present flow, end potentials and domain extras (Reynolds blend weight, void fraction, valve and
relief openings, phasors) into a flat, pre-allocated buffer in the element's stable index order. It then reads joint
motions and cumulative work, machine power balances, structure utilisations and the event ring.

| Vehicle | Elements observed | Observer cost a frame (sim thread, estimate) |
| --- | --- | --- |
| The Pickup | ~1,500 | `≤ 0.01 ms` |
| The five-axle crane | ~6,000 | `≤ 0.03 ms` |
| The 100,000-part vehicle | ~60,000 (12,800 cables, 28,000 signals, 8,500 hoses, their devices) | `≤ 0.15 ms` |

The observer runs only while the flow view, a probe, an instrument or a Sankey needs it; with the flow view off, its
cost is zero and the counters' cost is one multiply-add per element per step.

### 1.4 The triple buffer and the event ring

- **Three pre-allocated `FlowFrame` slots**, each behind a `std::sync::Mutex`, and an atomic index naming the latest.
  The producer only ever locks the free slot and the consumer only the latest, so the locks are never contended (tens
  of nanoseconds) and no allocation happens in play. Safe Rust, no `unsafe`, no extra dependency. Slots grow only when
  a vehicle is spawned or rebuilt, off-thread, before its first frame.
- **The event ring:** switching arcs, fuse and breaker operations, fault onsets and clearings, relief cracking,
  cavitation onset, shear-bolt fractures, bus error frames; each with its tick, location and values. Capacity 4,096 a
  frame; overflow aggregates the excess into counts per kind (never silently dropped) and is logged for the agent player.

---

## 2. Time and anti-aliasing

| Phenomenon | Danger at 60 fps | Treatment |
| --- | --- | --- |
| Values that vary within a frame (240 Hz ripple, PWM, chatter) | Strobing, beats | Exact frame means from counters (§1.2) |
| Fast patterns (oil at 5 m/s, exhaust at 80 m/s) | Wagon-wheel reversal | Temporal prefilter over the shutter in the shader (§2.2) |
| Periodic modulation of known frequency (blowdown pulses, compressor strokes, torsional vibration) | Beats | Amplitude scaled by `H(f) = exp(−(f / 24 Hz)²)` (§2.3) |
| Fast rotation | Backwards wheels, broken motion vectors | Analytic rotational blur (`flow-view-media.md` §7.1) |
| Events shorter than a frame (arcs, combustion) | Random flicker | Integrated over the frame they fall in (§2.4) |
| AC at 50/60 Hz | Beats against 60 fps | Stroboscopic display clock (`flow-view-media.md` §2.4) |
| Everything | Wall-clock drift | Visual time is simulation time (§2.1) |

### 2.1 Visual time

Every animated quantity is a function of the `FlowFrame`'s simulation time `t_sim` and its integrals. Pausing the
simulation stills the flow view exactly; slow motion (`T`) slows everything consistently, blur included, because the
shutter interval is measured in simulation time (`t_s = shutter fraction × Δt_sim per frame`). On a display faster than
the simulation's frames (a 120 Hz monitor), travel is interpolated linearly between frames, which is exact because the
frame's mean velocity is constant across it.

### 2.2 Temporal prefiltering of patterns

A pattern profile `g(u)` (a dash, a particle, a band) moving `Δ = v t_s` during the shutter is drawn as its box-filtered
image `ḡ(u) = (G(u) − G(u − Δ)) / Δ`, with `G` the antiderivative of `g`, evaluated in closed form for the smoothstep
dash, the Gaussian particle (`G` is an error function, approximated) and the band (Korein & Badler 1983; Potmesil &
Chakravarty 1983). As `Δ` grows past the spacing, `ḡ` tends to the pattern's mean: a fast flow becomes a streaked,
uniform glow and never appears to run backwards. Density changes are drawn as cross-fades between fixed density octaves
(§3.2), so a feature never jumps.

### 2.3 Known frequencies

Where the shader synthesises a modulation from a known frequency (exhaust blowdown at the firing frequency, a
compressor's delivery strokes, a PWM below 12 Hz, the AC display clock), its amplitude is multiplied by `H(f)`, so below
about 10 Hz the modulation shows in full and above about 40 Hz it is the mean, as a camera's shutter and the eye would
smooth it, with no beat in between.

### 2.4 Events

An event's visible energy in a frame is its energy inside the frame's simulated interval (an arc of 5 ms is one bright
frame; a burn spanning two frames is split by its `Δx_b`). Afterglow comes only from physics: sparks cool by radiation,
a hot contact stays hot. The photosensitivity limiter acts after this
([`flow-view-energy-engineering.md`](flow-view-energy-engineering.md) §6.3).

---

## 3. Data layout and GPU techniques

### 3.1 `FlowFrame` (`kn-flow-map`, public API in `kn-units` types)

```rust
/// One frame of everything the flow view draws for one vehicle, written by kn-couple-flow every fourth step.
pub struct FlowFrame {
    pub vehicle: VehicleKey,          // the build's stable id
    pub tick: u64,                    // the simulation tick at the end of the window
    pub window: Seconds,              // 4 / 240 s
    pub cables: CableFrame,           // DC conductors, structure of arrays, stable build order
    pub ac: AcFrame,                  // AC conductors, one per phase conductor
    pub liquids: LiquidFrame,         // hoses, pipes
    pub gases: GasFrame,              // ducts, air lines
    pub signals: SignalFrame,         // signal wires and buses
    pub shafts: ShaftFrame,           // driven joints, couplings, meshes, belts
    pub machines: MachineFrame,       // power balances, cutaway states (crank, valves, spools, swashplates)
    pub structure: StructureFrame,    // utilisation and member forces
    pub events: EventSlice,           // this window's events
}

pub struct CableFrame {
    pub mean_current: Vec<Amps>,      // from Δthroughput / window
    pub ends: Vec<[Volts; 2]>,
    pub temperature: Vec<Kelvin>,
    pub rating: Vec<Amps>,            // static, refreshed on rebuild
    pub mean_loss: Vec<Watts>,        // from Δdissipated / window
}

pub struct LiquidFrame {
    pub mean_flow: Vec<CubicMetersPerSecond>,
    pub pressure: Vec<[Pascals; 2]>,
    pub turbulent_weight: Vec<f64>,   // the solver's own laminar–turbulent blend weight w, 0 to 1
    pub reynolds: Vec<f64>,
    pub void_fraction: Vec<f64>,
    pub temperature: Vec<Kelvin>,
    pub medium: Vec<MediumKey>,       // static
    pub mean_loss: Vec<Watts>,
}
// AcFrame (phasors as magnitude and angle per conductor, P and Q), GasFrame (mass flow, pressure, temperature, water
// content), SignalFrame (state, value, duty, frame log), ShaftFrame (angle, speed, torque, mean power from work),
// MachineFrame and StructureFrame follow the same pattern.
```

Every vector is indexed by the conductor's stable build index, so the render side's static buffers line up without a
map; there is no `HashMap` anywhere in the path (`CLAUDE.md` rule 7, determinism).

### 3.2 From frame to GPU (`kn-flowview`, on a worker)

The render side keeps, per conductor, `f64` travel accumulators (one for the mean, four for the liquid rings, the
laminar and turbulent parts kept apart as `flow-view-media.md` §3.2 requires) and advances them by `mean speed ×
window`. Before upload each is wrapped modulo its pattern's period and quantised:

- **Electric and shaft patterns** use fixed density octaves `n_k = n_0 · 2^k`; every octave's spacing divides `1 / n_0`,
  so one travel wrapped modulo `1 / n_0` (1 m) serves them all, and a change of density is a cross-fade between two
  octaves whose features each move at exactly the flow's speed.
- **Liquid particles** use the conductor's spacing `q / A` as their period; a change of the view's volume quantum `q`
  cross-fades over 0.5 s.
- **Phases** go to the GPU as `u16` fractions of their period (a resolution of `1/65,536` of a period: 15 µm on 1 m).

```rust
/// Per conductor, per frame: 32 bytes (dynamic buffer, rewritten each frame).
#[repr(C)]
struct GpuConductorDyn {
    phase: [u16; 4],      // main pattern + three extra (liquid rings, or the second density octave)
    speed: u16,           // signed half-float, m/s, for the shutter blur
    density: u16,         // octave and fraction, 8.8 fixed point
    lightness: u8,        // OKLab L, quantised
    glow: u8,             // overload or live glow
    heat: u8,             // thermal sheath strength and temperature index
    pressure: u8,         // pressure glow
    regime: u8,           // turbulent weight w
    void: u8,             // void fraction
    standing: u8,         // AC reactive share
    flags: u8,            // dead, live-idle, reversed, not-modelled, selected, dimmed, fault
    ac_angle: u16,        // phase angle in the display clock
    eddy: u16,            // turbulence intensity
    importance: u32,      // for the tile density budget
    reserved: u32,
}

/// Per conductor, static (rewritten on a rebuild): 32 bytes.
#[repr(C)]
struct GpuConductorStatic {
    first_piece: u32,     // into the builder's shared segment-piece buffer
    piece_count: u16,
    medium: u8,           // medium or voltage band
    system: u8,           // system and lens mask index
    radius: u16,          // half-float, m
    pattern: u16,         // pattern kind and octave base
    length: f32,          // arc length, m
    absorption: [u8; 4],  // the liquid's RGB absorption (Beer–Lambert), packed
    base_colour: [u8; 4], // band hue or system accent, sRGB
    _pad: [u32; 2],
}
```

The builder's segment-piece buffer (`builder-routing.md` §13; lines, arcs and cubics with radius) is shared, not copied;
the flow view asks that each piece also record its conductor index and the arc length at its start (a request in
`flow-view.md` §3.3), so a pattern's phase is continuous across pieces and a pulse can never leave its cable.

### 3.3 Passes

| Pass | Technique | Notes |
| --- | --- | --- |
| **Tile importance** | Compute over pieces: projected length per screen tile, importance histogram, a per-tile threshold (`flow-view-glass.md` §4.2) | Integer atomics only, so the result is independent of thread order |
| **Conductors** | **Candidate A:** ray-cast tube impostors, one camera-facing quad per sub-piece (arcs and cubics split into ≤ 8 linear sub-pieces in the vertex stage), the fragment intersecting the true cylinder and writing depth and normal (Sigg et al. 2006; Stoll, Gumhold & Seidel 2005). **Candidate B:** compute-generated tubes with 3 to 12 sides by screen size, drawn indirectly. Below a pixel, prefiltered coverage lines (Chan & Durand 2005) | F0 measures both on the M4: impostors write fragment depth, which disables hidden-surface removal for their fragments on Apple GPUs; generated tubes cost vertices. The cheaper at equal quality wins |
| **Patterns** | Procedural in the conductor's fragment shader from arc length, angle round the tube and phases (the prototype's core, `flow.wesl`): prefiltered dashes; particles as capsules in four radial rings with curl-noise offsets for eddies (Bridson, Hourihan & Nordenstam 2007); bubbles hashed per cell; the PCG integer hash (Jarzynski & Olano 2020) | One draw for all conductors of a lens group, no per-particle instances |
| **Halos** | In the conductor shader: a dark band at the silhouette whose width grows with the depth gap to the prepass depth behind (Everts et al. 2009) | |
| **Wisps** | Inside gas ducts: an 8-step march through the duct's interior in tube coordinates over a tileable `32³` noise texture of our own, advected by the gas phase, its mip chosen by the shutter length along the duct (moving-texture advection; Max & Becker 1995; Neyret 2003) | Ducts are few (≤ 2,000 on the monster vehicle) |
| **Ghost** | Ghost buffer and composite (`flow-view-glass.md` §1) | |
| **Cutaway** | Clip-volume test in the casing's shader, stencil caps with hatching, generated internals at solver poses (`flow-view-glass.md` §3) | Only while open |
| **Events** | GPU particles for sparks (≤ 4,096 live), ribbons for arcs (≤ 64) | Seeds from event ids |
| **Overlays** | Sankey ribbons as instanced strips; markers; labels from the MSDF atlas | |
| **External air flows** | Airflow over body panels, wings and radiators (owned by `air-water.md` §3.3) drawn by image-space advection of noise on the surfaces (van Wijk 2002; Laramee, Jobard & Hauser 2003), a dense texture method suited to surface flows, unlike the one-dimensional conductors | Within the Gases lens |

Line integral convolution (Cabral & Leedom 1993) and dense texture advection (Laramee et al. 2004) are the right tools
for fields on surfaces; inside a conductor the flow is one-dimensional, and the advected one-dimensional pattern above
is their exact degenerate case at a fraction of the cost.

---

## 4. Budgets

### 4.1 GPU (High, 1080p, M4; estimates until F0)

| Item | Target | Cap |
| --- | --- | --- |
| Tile importance compute | `0.04 ms` | `0.06 ms` |
| Ghost buffer (net) and composite | `0.13 ms` | `0.18 ms` |
| Conductors, patterns and halos (monster vehicle, all lenses, typical close orbit) | `0.38 ms` | `0.48 ms` |
| Wisps | `0.07 ms` | `0.10 ms` |
| Events, overlays, labels | `0.06 ms` | `0.08 ms` |
| **Flow view total** | **`0.68 ms`** | **`0.80 ms`** (`rendering.md` §3.4 row 11) |
| Cutaway (when open) | `+0.12 ms` | `+0.15 ms`, paid by dimming weather particles and far foliage (`rendering.md` §3.4) |
| Ultra's second ghost layer | `+0.25 ms` | Ultra only |

### 4.2 CPU

| Thread | Work | Average | Worst |
| --- | --- | --- | --- |
| Simulation | Counters in `commit()` | negligible | negligible |
| Simulation | Observer (monster vehicle) | `0.12 ms` | `0.15 ms` |
| Main | Extraction: copy the latest `FlowFrame` (≤ 2 MB, flat) | `0.05 ms` | `0.10 ms` |
| Workers | Travel accumulators, mappings, quantisation, upload write (21,300 conductors, 28,000 signals updated only on change) | `0.30 ms` | `0.40 ms` |
| Workers, ≤ 10 Hz | Tracing and Sankey (`flow-view-energy-engineering.md` §1.4), schematics on demand | `≤ 20 ms` per run | off the frame |
| Render | Two to six indirect draws, buffer binds | `≤ 0.10 ms` | `0.15 ms` |

### 4.3 Memory (whole flow view, every view open, monster vehicle)

| Pool | Size |
| --- | --- |
| `FlowFrame` triple buffer | `3 × ~2 MB` |
| GPU dynamic buffer (triple) and static buffer | `3 × 1.6 MB + 1.6 MB` |
| Segment pieces | Shared with the builder (counted in `builder-routing.md` §13) |
| Ghost buffer at 1080p (Ultra: two) | `24 MB` (`48 MB`) |
| Render-side travel accumulators (`f64`) | `~2 MB` |
| Energy graph, tracing factorisation, Sankey | `≤ 40 MB` |
| Schematics (layouts, cached sheets) | `≤ 30 MB` |
| Cutaway internals, cached by parameter key, LRU | `≤ 48 MB` |
| Noise textures, icons, symbol paths | `≤ 4 MB` |
| **Total** | **`≤ 160 MB`**, inside `rendering.md` §3.6's geometry and game pools, far under the 6 GB cap |

---

## 5. Scaling and LOD

What is drawn by distance and size is in [`flow-view-glass.md`](flow-view-glass.md) §§4–5. In budget terms: the GPU
cost follows screen coverage, not conductor count, because the tile budget caps full-strength coverage, sub-pixel
conductors are lines, looms collapse to bundles, and vehicles beyond 60 m are system glows (a few hundred instanced
sprites for a whole town). The CPU cost follows the conductor count of pinned vehicles only, linearly.

---

## 6. Determinism of what is shown

1. **Simulation time only.** No animated quantity reads the wall clock.
2. **Stable identities.** Hashes and seeds use the build's stable conductor and event ids, never ECS entity ids or
   pointer values.
3. **No order-dependent results.** No `HashMap` iteration; GPU atomics only on integers (sums independent of order);
   sorted lists where order is visible (labels by priority, then id).
4. **Visual state is a function of simulation state and frames since load.** Travel accumulators start at zero when a
   state is loaded, so frame `N` after loading a saved state always looks the same.
5. **The UI clock** (lens fades, card slides) runs on real time in play and on a fixed step in capture runs
   (`--agent`, `--beauty-suite`), so captures are reproducible.
6. **What is guaranteed:** the same PNG bytes for the same state, camera and frame count on the same Mac and OS
   (FV-25). Across different GPUs or drivers, float results may differ in the last bits; there the beauty-shot
   comparison uses FLIP (`rendering.md` §3.7 check 7).

---

## 7. Beauty shots

`rendering.md` §4.1 already has **BS-11** (engine cutaway and crane hydraulics) and **BS-12** (cold start at night).
`PLAN.md` §14.4a also names a genset taking load, and §23 puts the owner's favourite systems first, so three are added,
with the same capture, review packet and owner sign-off (`rendering.md` §4.2):

| ID | Shot | Light | What it proves |
| --- | --- | --- | --- |
| **BS-13** | Genset taking a block load, flow view on: AC display clock on the outgoing cables, the engine cutaway in timing-light view, the turbo spooling, black smoke clearing outside | Dusk | AC phase shimmer and real power flow, combustion and boost from the engine model, the energy chain from fuel to load bank with its Sankey |
| **BS-14** | Tractor driving a baler through its PTO, with the remote hydraulics working | Overcast noon | Shaft power bands splitting at the PTO, twist stripes under load, the slip clutch, hydraulic oil at real colours with identification bands |
| **BS-15** | Excavator digging, Stress & Faults lens then Fluids | Overcast afternoon | Load paths through boom and stick, relief dumping at the stop with its heat, laminar and turbulent oil, cylinder chambers filling |

---

## 8. Validation

Tests run in `just ci` where they are data tests (the `view` crates and `kn-couple-flow`), and in the agent player's
flow lab and beauty runs where they need pictures (by hand on renderer changes and at each gate, as `rendering.md` §3.7
sets out). Each has a stated tolerance; a failure is a bug with a failing test first (`CLAUDE.md`, "Core first, bug-free").

| ID | Case | Method | Pass | Where |
| --- | --- | --- | --- | --- |
| FV-01 | Mappings well-behaved | Property tests: every mapping monotone, continuous, finite for all inputs including zero, negative, NaN-free extremes | No violation in 10⁶ cases | CI |
| FV-02 | Travel matches the solver | Two captures `N` frames apart, cross-correlation along each conductor (as `docs/decisions.md` §5's 1.264 m/s against 1.267 m/s) for liquid, electric (both modes), gas and shaft bands | Within 3 % of `∫ v dt` (`rendering.md` §2.2) | Agent |
| FV-03 | Direction | A battery charged then discharged; a boom raised then lowered | Pattern direction flips with the solver's sign, with no jump | Agent |
| FV-04 | Nothing moves when the simulation is paused | Capture 30 frames while paused | Flow layer bit-identical frame to frame | Agent |
| FV-05 | Dead is dark, live is live | A switched-off circuit; an open circuit at 12 V | No motion; live-idle glow present exactly when `|V| > 1 V` and `|I| < 1 mA` | Agent |
| FV-06 | Conservation at a junction (conserving mode) | Count features past three probes at a T over 10 s | In equals out within one feature | Agent |
| FV-07 | Liquid conservation | As FV-06 on a hydraulic tee | Within one particle | Agent |
| FV-08 | Velocity profiles | Ring speeds at `Re` 500 and 10⁴ | Centre/mean `2.00 ± 2 %` laminar, `1.22 ± 2 %` turbulent | CI (data) |
| FV-09 | Regime is the solver's | Texture weight against the hose's own blend weight | Equal within `1e-6` | CI |
| FV-10 | AC phases | Three-phase motor supply; then two phases swapped | Shimmer offsets 120° ± 1°; sequence reverses; P and Q shares equal the solver's within `1e-6` | CI + agent |
| FV-11 | Synchronising glyph | Two sets at 50.0 and 50.4 Hz | Glyph rotates at 0.4 Hz ± 1 % | Agent |
| FV-12 | Counters | One hour of the networks lab | `throughput` equals `Σ flow Δt` within `1e-12` relative | CI (F-core) |
| FV-13 | Frame means | Against the four steps' flows | Equal within `1e-12` relative | CI |
| FV-14 | No shimmer | `rendering.md` §3.7 check 4 on flow-lab sequences, static and panning | 99th percentile `≤ 0.025` | Agent |
| FV-15 | Cutaway kinematics | Piston positions and gear phases against the solver and slider-crank geometry | Within 0.1 mm and 1° | CI + agent |
| FV-16 | Combustion flash | Frame energy against `Δx_b · E_fuel · w_k`; a misfiring cylinder | Proportional within `1e-9`; no flash on misfire | CI |
| FV-17 | Timing-light view | Images' internal poses against the model's functions at the displayed angle | Equal within `1e-9` | CI |
| FV-18 | Energy closure | The Pickup driving uphill, the crane lifting, the genset block load, over 10 s windows | Residual `≤ 1 %` of input; the agent files any excess as a bug | Agent |
| FV-19 | Explain mode is the solver | Every template evaluated from displayed values against the element's own result | Within `1e-9` relative | CI |
| FV-20 | Colour | Palettes under normal vision and simulated protanopia, deuteranopia, tritanopia | `ΔE₀₀ ≥ 20` normal, `≥ 12` dichromat, between hues shown together; ramps monotone, steps uniform within 5 % | CI |
| FV-21 | Schematics | The maker cases' circuits (trailer lights, log splitter, workshop wiring, compressor and air lines; `validation.md` MKR) against hand-drawn references | Topology identical; crossings ≤ reference + 1; zero symbol overlaps; ISO 1219-2 and IEC 61082-1 orientation rules met | CI |
| FV-22 | Proportional sharing | A two-source DC bus and a four-node example worked by hand from Bialek (1996) | Shares within `1e-9` | CI |
| FV-23 | Sankey truth | Pixel widths against power | Linear within 2 % | Agent |
| FV-24 | Photosensitivity | Flash counter over motion captures of arcs, fuse blows and the engine cutaway, limiter on | ≤ 3 flashes a second per region | Agent |
| FV-25 | Determinism | Two runs of BS-11 to BS-15 | Identical PNG bytes | Agent |
| FV-26 | First-hour rule | Captured UI text in the plain layer through the first hour | No unit symbol, number with a unit, or equation | Agent |
| FV-27 | Legibility | Tile coverage and labels on the monster vehicle from twenty viewpoints | No tile over budget after the threshold settles; zero label overlaps; at most 24 labels | Agent |
| FV-28 | Honest gaps | A build using a field not yet modelled (for example valve lift) | The "not modelled" hatch and tooltip, never a guessed visual | Agent |
| FV-29 | Far glows | Glow lightness against the sum of system powers; inspection pins to LOD0 | Within 1 %; pinned on the frame of inspection | Agent |
| FV-30 | Budgets | GPU timers and CPU spans on FV-M1 | Inside §4's caps | Agent |

### 8.1 Monster scenes

| ID | Scene | Pass |
| --- | --- | --- |
| **FV-M1** | The 100,000-part vehicle (`PLAN.md` §17.1a: 12,800 cables, 28,000 signals, 8,500 hoses), all lenses in turn, a traced chain and the Sankey open, camera orbiting | GPU `≤ 0.80 ms`, observer `≤ 0.15 ms`, workers `≤ 0.40 ms` a frame, memory `≤ 160 MB`, no frame over 16.7 ms |
| **FV-M2** | The 50-machine site (`lod.md`'s site scene): one machine inspected, 49 as system glows | As FV-M1 |
| **FV-M3** | The town grid in the utilities lens (8,300 cables on one AC system) | GPU `≤ 0.60 ms` |
| **FV-M4** | 1,000 vehicles in town, one inspected, the rest as glows (`rendering.md` §7 Phase 4) | Inside FV-M1's caps |

---

## 9. Edge cases

| Case | Behaviour |
| --- | --- |
| Time skip (`PLAN.md` §17.6a) | Travel would jump by hours: patterns fade to their mean during the skip and resume after it |
| A vehicle spawned or rebuilt while the flow view is on | Its static buffers and frame slots are built off-thread; it appears on the first frame they are ready, never hitching (`PLAN.md` §22.4) |
| Topology change mid-frame | The static buffer is rebuilt off-thread and swapped between frames; the dynamic buffer of the old topology is not mixed with the new |
| Simulation slower than real time | Patterns slow with it (simulation time), as they should; the performance overlay says why |
| More than one camera (cab screens showing camera feeds) | The flow view draws only in the main camera; screens show the world as their cameras see it |
| GPU device loss or window resize | Buffers recreated from the latest `FlowFrame`; travel accumulators live on the CPU, so nothing is lost |
| Event ring overflow | Counted per kind, drawn as aggregated events, logged (§1.4) |

---

## 10. References

- Bridson, R., Hourihan, J., & Nordenstam, M. (2007). Curl-noise for procedural fluid flow. *ACM Transactions on
  Graphics (SIGGRAPH)*, 26(3), 46.
- Cabral, B., & Leedom, L. C. (1993). Imaging vector fields using line integral convolution. *Proc. ACM SIGGRAPH '93*,
  263–270.
- Chan, E., & Durand, F. (2005). Fast prefiltered lines. *GPU Gems 2*, ch. 22. Addison-Wesley.
- Everts, M. H., Bekker, H., Roerdink, J. B. T. M., & Isenberg, T. (2009). Depth-dependent halos: illustrative rendering
  of dense line data. *IEEE TVCG*, 15(6), 1299–1306.
- Jarzynski, M., & Olano, M. (2020). Hash functions for GPU rendering. *Journal of Computer Graphics Techniques*, 9(3),
  21–38.
- Korein, J., & Badler, N. (1983). Temporal anti-aliasing in computer generated animation. *ACM SIGGRAPH Computer
  Graphics*, 17(3), 377–388.
- Laramee, R. S., Hauser, H., Doleisch, H., Vrolijk, B., Post, F. H., & Weiskopf, D. (2004). The state of the art in
  flow visualization: dense and texture-based techniques. *Computer Graphics Forum*, 23(2), 203–221.
- Laramee, R. S., Jobard, B., & Hauser, H. (2003). Image space based visualization of unsteady flow on surfaces. *Proc.
  IEEE Visualization 2003*, 131–138.
- Max, N., & Becker, B. (1995). Flow visualization using moving textures. *Proc. ICASE/LaRC Symposium on Visualizing
  Time-Varying Data*, NASA CP-3321, 77–87.
- Neyret, F. (2003). Advected textures. *Proc. ACM SIGGRAPH/Eurographics Symposium on Computer Animation*, 147–153.
- Potmesil, M., & Chakravarty, I. (1983). Modeling motion blur in computer-generated images. *ACM SIGGRAPH Computer
  Graphics*, 17(3), 389–399.
- Sigg, C., Weyrich, T., Botsch, M., & Gross, M. (2006). GPU-based ray-casting of quadratic surfaces. *Proc.
  Eurographics Symposium on Point-Based Graphics*, 59–65.
- Stoll, C., Gumhold, S., & Seidel, H.-P. (2005). Visualization with stylized line primitives. *Proc. IEEE Visualization
  2005*, 695–702.
- van Wijk, J. J. (2002). Image based flow visualization. *ACM Transactions on Graphics (SIGGRAPH)*, 21(3), 745–754.
