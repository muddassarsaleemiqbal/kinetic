# The flow view: design

Master architecture for Kinetic's flow view: the one key that turns a machine to glass and shows every electrical,
hydraulic, pneumatic, fuel, coolant, lube, exhaust, heat, mechanical, structural and signal flow in it running live,
straight from the solvers ([`docs/PLAN.md`](../PLAN.md) §§14, 14.4a, 21, 22.2, 23, 24). It builds on the rendering
design's sketch ([`rendering-atmosphere-effects-flow.md`](rendering-atmosphere-effects-flow.md) §5,
[`rendering.md`](rendering.md) §§2.2, 3.4, 4.1) and on the Phase 1 prototype in `crates/kn-flowview`.

**Status:** design, 2026-12-11. Rendering work starts with the renderer after the core stress gate (`PLAN.md` §17.1,
§21.6); the few solver-side hooks it needs (§3.3) are small enough to ride with the core where they cost nothing. Every
GPU and CPU time here is an **estimate for the owner's Mac (M4, 10-core GPU, 16 GB), not a measurement**; step F0 (§9)
measures them.

The owner's words (`PLAN.md` §14.4a): *"About the visual way of seeing gases, oils, electricity and others that exist in
the game, I want it to be the most beautiful visually and the best as well, same for mechanical links like engines and
basically all the things that exist in this game, so the user can see what's going on."* And (§14): *"I don't want
any, and I mean it, any magic in this game."*

Four documents sit beside this master:

| Document | Scope |
| --- | --- |
| [`flow-view-media.md`](flow-view-media.md) | The visual language of each medium, value by value: DC and AC electricity (three-phase, earth, faults, arcs), hydraulic oil, compressed air, fuel, coolant and lube, intake and exhaust gas, heat, mechanical power (shafts, gears, belts, chains, clutches, differentials, PTOs), structural load paths, signals and data buses, and each one's edge cases |
| [`flow-view-glass.md`](flow-view-glass.md) | The vehicle as glass: the ghost layer, depth cues, selection and focus, cutaways (engine combustion, gearbox meshing, pump and valve internals), legibility on a 100,000-part vehicle, and visual LOD for far and huge machines |
| [`flow-view-energy-engineering.md`](flow-view-energy-engineering.md) | Energy chain tracing with the power and losses overlay (Sankey), explain mode and lessons, the two layers (plain game view and engineering view: probes, values, IEC 60617 / ISO 1219 / ISA-5.1 schematics generated from the build, exports), accessibility and clarity |
| [`flow-view-runtime.md`](flow-view-runtime.md) | Sampling the simulation without stalls, time and anti-aliasing, data layouts, GPU techniques, budgets (GPU, CPU, memory), determinism of what is shown, the agent player's checks, the validation suite and the monster scenes |

**Clean room.** Every technique comes from public flow-visualisation, perception, colour-science and illustration
literature, and every symbol from the public standards named; nothing is copied from any game, and constants are ours,
derived from the physics or from the perceptual targets stated. Dependencies are permissive only (`deny.toml`).

---

## 1. What the flow view is for

1. **Seeing what is going on.** A player who has never read a datasheet sees, at a glance, that the battery is feeding
   the starter, that the boom's oil is going to the cap end and the rod end is draining to tank, that the relief valve
   is dumping because the boom is at its stop, that the clutch is slipping and getting hot. No numbers needed.
2. **Proving there is no magic.** Every visible motion and glow is a solver value (`PLAN.md` §14.1). If the picture
   looks wrong, the physics is wrong, and the agent player can see it and file it (§14.5).
3. **Finding faults.** The same visuals make the builder's diagnostics view (`PLAN.md` §12.2, §14.3): an open fuse
   is a dark cable ending at a marker, a closed valve a line where the particles stop, a slipping clutch a glowing ring.
4. **Real work and learning** (`PLAN.md` §24): values, units, probes, schematics in standard symbols, exports, an energy
   balance that closes, and explain mode with each part's equation and its live numbers.
5. **A showpiece.** Art-directed to the bar of section 21, with its own beauty shots (BS-11, BS-12 and the additions in
   [`flow-view-runtime.md`](flow-view-runtime.md) §7), reviewed by the owner at each gate.

## 2. Principles

1. **Truth first.** Every visual channel is a documented function of one solver value (the *mapping contract*, §4).
   Nothing animates that the solver does not drive: a paused simulation shows a perfectly still flow view, a dead
   circuit shows no pulses, a stopped shaft shows no bands. There is no idle animation, no decorative shimmer, no
   random motion seeded by the wall clock.
2. **Physical where physics is visible, declared where it is not.** Liquids move at their real speed `Q/A`; shafts turn
   at their real angle; temperatures above the Draper point glow at their real blackbody colour. Where the physical
   motion cannot be seen (electron drift is micrometres a second; a CAN frame crosses a bus in nanoseconds; 50 Hz is
   faster than the frame), the view uses a declared, monotone mapping whose scale the legend states, never a
   free-running effect.
3. **Conservation is visible.** Within one view scale, the rate at which pattern features pass a point is proportional
   to the quantity transported (charge, volume, mass, power), so pulses and particles visibly add up at junctions and
   power bands thin out across a lossy stage ([`flow-view-media.md`](flow-view-media.md) §1.2). This is the flow
   view's own "lie factor of one" (Tufte 1983).
4. **Beautiful and legible together.** Hue for kind (what flows), lightness for amount (how much), motion for direction
   and rate, texture for regime (laminar, turbulent, cavitating). Each channel carries one quantity, chosen in the order
   of their perceptual accuracy (Cleveland & McGill 1984; Mackinlay 1986; Ware 2020), and no quantity is carried by hue
   alone (§6 of [`flow-view-energy-engineering.md`](flow-view-energy-engineering.md)).
5. **Read-only.** The flow view never changes simulation state. It reads snapshots, as the renderer and sound do
   (`rendering.md` §1.4, `lod-systems.md` §4.1). Its one effect on the simulation is the LOD pin on what it inspects,
   which `lod.md` §1 already requires ("full detail wherever the player looks").
6. **Deterministic.** The same simulation state and camera give the same image, bit for bit, run to run on the same
   Mac: animation time is simulation time, noise is hashed from stable ids, and the UI's own transitions use a clock
   the capture harness pins ([`flow-view-runtime.md`](flow-view-runtime.md) §6).
7. **Two layers over one picture** (`PLAN.md` §24). The plain game view and the engineering view draw the same flows
   from the same values; the engineering view adds numbers, units, probes, schematics and exports on request.

## 3. Architecture

### 3.1 Data flow

```text
 simulation thread (240 Hz)                                         render world (60 fps)
 ┌──────────────────────────────────┐   triple buffer    ┌──────────────────────────────────────────────┐
 │ kn-net-* elements                │   (lock-free,      │ kn-flowview (Bevy)                           │
 │   commit(): throughput += flow·Δt│    pre-allocated)  │   extract: copy FlowFrame (flat, ≤ 2 MB)     │
 │            dissipated += loss·Δt │ ─────────────────► │   prepare: map values → GpuConductor (worker)│
 │ kn-physics joints, couplings     │                    │   passes: ghost layer, conductors, wisps,    │
 │ machines (engine, drivetrain,    │                    │           cutaways, events, overlays, labels │
 │   electric machines, storage)    │                    └──────────────────────────────────────────────┘
 │ kn-structure stresses            │                                     ▲
 │                                  │   every 4th tick                    │ selection, lens, probes
 │ kn-couple-flow (observer)        │   FlowFrame + FlowEvents            │
 │   reads element observations,    │ ──────────────┐     ┌───────────────┴──────────────────────────────┐
 │   joint motions, machine balances│               └───► │ workers (off frame, ≤ 10 Hz)                 │
 └──────────────────────────────────┘                     │   kn-flow-trace: energy graph, tracing, Sankey│
                                                          │   kn-schematic: symbols, layout, export       │
                                                          └──────────────────────────────────────────────┘
```

1. **Each 240 Hz step**, every network element keeps two cumulative counters in its existing `commit()`: what passed
   through it (coulombs, cubic metres, kilograms) and the energy it turned to heat (joules). This is one multiply-add
   each in a call that already runs, so the exact integral over every step is available at any moment
   ([`flow-view-runtime.md`](flow-view-runtime.md) §1.2).
2. **Every fourth step** (the 60 Hz snapshot point the LOD and render snapshots already use), the observer
   `kn-couple-flow` reads, for each pinned vehicle, every conductor's counters and present state, every shaft joint's
   angle, speed, torque and cumulative work, each machine's power balance (`machines.md`'s `FlowViewState`), `kn-structure`'s member utilisations and the event
   ring, and writes one `FlowFrame` into a pre-allocated triple buffer. Means over the frame come from counter
   differences, so 240 Hz content is box-filtered exactly, with no aliasing and no extra solver work.
3. **The render world** copies the frame (flat buffers, one `memcpy` each), maps values to visual parameters on a
   worker under the mapping contract, uploads one dynamic buffer, and draws.
4. **Workers** rebuild the energy graph and its tracing, the Sankey layout and the schematics at up to 10 Hz, off the
   frame, only while those views are open.

### 3.2 Lenses and controls

One key cycles the lenses (`V`, as in the networks lab), matching `rendering-atmosphere-effects-flow.md` §5.1:
`Off → All → Electrical → Fluids → Gases → Heat → Mechanical → Stress & Faults`. Shift+`V` cycles backwards; a radial
menu (hold `V`) jumps to any lens. Inside a lens, number keys toggle its sub-systems (Electrical: power, signals,
data; Fluids: hydraulics, fuel, coolant, lube, water, air). Systems outside the lens dim to 12 % and desaturate; they
never vanish, so context remains. Other controls:

| Control | Action | Layer |
| --- | --- | --- |
| Click a part, cable, hose or shaft | Select: trace its energy chain ([`flow-view-energy-engineering.md`](flow-view-energy-engineering.md) §1) | Both |
| Hover | Point-and-read: plain words, or values in the engineering layer (`PLAN.md` §14.3) | Both |
| `C` | Cutaway the selected machine (engine, gearbox, pump, valve, motor) | Both |
| `P` | Power and losses overlay on the traced chain (Sankey) | Both |
| `T` | Slow motion: the simulation's clock at 1/2, 1/4, 1/8, 1/16 (`PLAN.md` §14.2); never a faked motion | Both |
| `E` | Explain mode on the hovered part (`PLAN.md` §24.3) | Both (equations only in engineering) |
| `S` | Schematic mode for the selected circuit (IEC 60617 / ISO 1219) | Engineering |
| `Alt`+click | Drop a probe (live value tag and plot) | Engineering |

The flow view is usable while driving or operating (the crane operator watching the boom's oil), in the builder, in
the workshop and in photo mode. Whether career play gates it is an owner question (§10.2).

### 3.3 What the flow view needs from other designs

These are requests to the owning designs, adopted or renamed when each is implemented; this design does not change
theirs.

| Owner | Field or hook requested | Why |
| --- | --- | --- |
| `kn-net-core` (`Element`) | `throughput()` (cumulative flow, SI) and `dissipated()` (cumulative heat, J), both kept in `commit()`; a bulk `observe` that writes each element's present flow, end potentials and domain extras into a flat buffer | Exact frame means without per-step reads; losses for the Sankey ([`flow-view-runtime.md`](flow-view-runtime.md) §1) |
| `kn-net-fluid` | Per hose: Reynolds number and the laminar–turbulent blend weight `w` the friction law already computes; per volume: cavity volume (the softplus floor), entrained-air fraction; per relief: opening and flow; per valve: spool position and each path's flow | Turbulence texture, bubbles, relief dumping, spool passages ([`flow-view-media.md`](flow-view-media.md) §3) |
| Pneumatics (the compressible-air domain `PLAN.md` §23.4 adds) | Per line: mass flow, pressure, temperature, dew point or water content; choked-flow flag at exhausts and leaks | Air wisps, condensation, brake chambers ([`flow-view-media.md`](flow-view-media.md) §4) |
| `kn-net-dc`, `kn-net-ac`, `kn-net-protection` | Switching events with the interrupted current, the contact or arc voltage and the arc energy; fault onset and clearing events with location; per AC conductor its phasor (already `Line::phasors`) | Arcs and sparks only where the model has them ([`flow-view-media.md`](flow-view-media.md) §2.5) |
| [`machines.md`](machines.md) §2.4 (`kn-couple-machines`) | Already listed: per shaft `(θ, ω, τ, P)`; per cylinder piston, valve and combustion phases; clutch slip heat; cell SoC and current; tank surface. Added: per machine a `PowerBalance` (inputs, outputs, losses by kind, rate of stored energy), per cylinder the burn fraction `x_b(θ)` and fuel energy per cycle, valve-lift law and timing, belt and chain tensions, engaged gear pairs | Sankey closure, combustion flash, belts, gearbox cutaway |
| `kn-physics` | Cumulative work per driven joint `∫ τ ω dt` (kept by the coupling, like `throughput`) | Exact mean shaft power |
| [`damage-wear.md`](damage-wear.md) §3.4 | Already listed: leak rates, faults, utilisation; added: oil degradation colour state (soot, oxidation, water) per fluid charge | The medium's real colour darkens as it ages |
| [`lod-systems.md`](lod-systems.md) §4.1 | Already listed: the flow view pins inspected vehicles to LOD0; added: per unpinned vehicle, aggregate power per system for far glows | Visual LOD ([`flow-view-glass.md`](flow-view-glass.md) §5) |
| Builder ([`builder.md`](builder.md) §3, [`builder-routing.md`](builder-routing.md) §13, [`builder-meshgen.md`](builder-meshgen.md)) | The routed segment-piece buffer (lines, arcs, cubics with radius), shared, not copied, each piece recording its conductor index and the arc length at its start; internal meshes for cutaways generated from each family's parameters (pistons, rods, crank, valves, gears, pump elements, spools) on demand | Conductors drawn on the same pieces as the cables themselves; cutaways |
| Computers ([`computers.md`](computers.md) §3, [`computers-programming.md`](computers-programming.md) §10; `docs/catalogue/computers.md`) | Per signal wire its value and kind (logic, analogue, PWM duty); per bus the frame log of the last window (id, sender, length, error flag, tick) | Signals and data buses ([`flow-view-media.md`](flow-view-media.md) §8) |
| [`sound.md`](sound.md), [`sound-runtime.md`](sound-runtime.md) | A per-source solo gain for the stethoscope; premium UI sounds for lens changes and fault markers | Sound cues (§3.5) |

### 3.4 Where the existing prototype stands

`crates/kn-flowview` (Phase 1b, the networks lab, `docs/decisions.md` §5) has the core idea right: a procedural pattern
on each conductor's tube whose phase is the solver's integrated travel, with a `fwidth` distance fade. This design
keeps that core and changes:

1. **One instanced pass** for every conductor, on the builder's segment pieces, instead of one material per conductor
   (as `rendering-atmosphere-effects-flow.md` §5.3 already plans).
2. **Travel from the counters** (`throughput / area` for liquids) rather than integrating last-step speeds, kept in
   `f64` and wrapped per pattern period before it becomes `f32`.
3. **The hash.** `flow.wesl`'s `fract(sin(x) · 43758.5453)` loses precision for large arguments and differs between
   GPU math libraries; it is replaced by an integer hash (PCG family, Jarzynski & Olano 2020).
4. **Electric pulse speed.** The lab's `0.1 m/s per ampere, capped at 4 m/s` is linear and saturates at 40 A, so a
   starter, a winch and a lamp look the same. It becomes the logarithmic legible mapping with the conserving mode beside
   it ([`flow-view-media.md`](flow-view-media.md) §2.1).
5. **The heat tint.** `heat_colour`'s HSL rainbow (blue → green → red) is not perceptually ordered and misleads
   colour-blind players; it becomes the heat lens's perceptually uniform map ([`flow-view-media.md`](flow-view-media.md)
   §6).

### 3.5 Sound in the flow view

The flow view adds no invented sound: sonifying a current or a pressure would be magic. It offers:
- **The stethoscope** (engineering and plain): holding `Q` on a part solos that part's real, simulated sound in the mix
  (a pump's ripple, a bearing's defect tones, a relief's hiss), as a mechanic's stethoscope does, through a solo gain on
  the source in [`sound-runtime.md`](sound-runtime.md). Nothing is synthesised for it.
- **UI sounds** for lens changes, a new fault marker and a probe drop, from the premium UI set
  ([`sound-runtime.md`](sound-runtime.md)), quiet and optional.
- **Focus mix:** with the flow view on, world ambience may duck by 3 dB so the machine reads (a setting, default on).

## 4. The mapping contract (summary)

Every visual channel is a pure function of solver values and the view scale, defined once in `kn-flow-map` and tested
there ([`flow-view-runtime.md`](flow-view-runtime.md) §8). The full tables are in
[`flow-view-media.md`](flow-view-media.md); in brief:

| Medium | Hue | Lightness | Motion (direction, speed, density) | Texture | Glow |
| --- | --- | --- | --- | --- | --- |
| DC electricity | Voltage band (IEC 60449 bands, CVD-safe palette) | Transmitted power `|V I|`, log | Direction of current; speed `log |I|`; density from loading `I/I_rated`; pass rate `∝ |I|` in conserving mode | Pulses in a glowing core | Conductor temperature past its rating; live-but-idle core glow from voltage alone |
| AC electricity | Voltage band; phase identity by IEC 60445 bands at ends | Real power per phase, log | Direction of real power; phase shimmer at the stroboscopic display clock, showing true phase relations | Shimmer wave per phase | As DC; earth current lights the PE conductor |
| Liquids | The medium's real colour, darkening with its real degradation | Pressure / rated pressure | Real velocity `Q/A`, radial profile from `Re`; particles per volume constant, so pass rate `∝ Q` | Laminar streaks ↔ turbulent eddies from the solver's own blend weight; bubbles from void fraction | Soft pressure glow; thermal sheath outside the normal band |
| Gases | Temperature (cold blue → neutral → amber → incandescent) | Density `p/(R T)` | Real velocity; mass per wisp constant | Advected wisps | Blackbody above the Draper point |
| Heat | Heat lens: perceptually uniform map of temperature | — | Heat-flow shimmer from hot to cold along real conductances (optional) | — | Real incandescence always |
| Shafts, belts, chains, gears | Mechanical (one system hue) | Transmitted power `|τ ω|`, log | Real rotation; power bands travel in the direction of power, pass rate `∝ |P|` | Twist stripes show torsion (exaggeration factor stated) | Slip heat at clutches and belts |
| Structure | Utilisation `σ_vm / f_y` (sequential); tension vs compression (diverging) | — | None (statics) | Line width `∝ |N|` on load paths | Past-yield markers |
| Signals, buses | Signal system hue | Logic state or analogue value | Edges travel at a declared display speed; packets per real frame (aggregated above a stated rate) | PWM drawn at its real duty | Error frames marked |

## 5. Two layers (summary)

Full detail in [`flow-view-energy-engineering.md`](flow-view-energy-engineering.md) §§3–4.

| | Plain game view (default) | Engineering view (opt-in, `PLAN.md` §24) |
| --- | --- | --- |
| **Looks** | The same flows, beautiful, no numbers | The same flows |
| **Hover** | Plain words: "carrying oil to the boom, working hard" | `p = 182 bar, Q = 37.4 L/min, v = 3.10 m/s, Re 2,250 (laminar), 60 °C` |
| **Legend** | Words and icons only for what is on screen | Units, scales, the mapping's formula, the view scale ("1 pulse = 0.5 C") |
| **Energy chain** | The chain lights up; "most of the engine's work goes to the hydraulics; it is losing heat at the relief valve" | Sankey with kW, efficiencies and losses by kind, exportable |
| **Extra tools** | Slow motion, cutaways, stethoscope | Probes and plots, conserving mode, schematics (IEC 60617, ISO 1219-1/-2, ISA-5.1), explain mode equations, CSV/SVG/PDF exports, stated accuracy |

## 6. Budgets (summary)

Detail and derivations in [`flow-view-runtime.md`](flow-view-runtime.md) §§4–5.

| Resource | Budget (High, 1080p, M4) | Notes |
| --- | --- | --- |
| GPU, flow view on | **≤ 0.80 ms** (`rendering.md` §3.4 row 11) | Ghost layer, conductors, wisps, events, labels; the cutaway's extra `≤ 0.15 ms` comes from dimming weather particles and far foliage (already in `rendering.md` §3.4) |
| GPU, flow view off | 0 | Nothing is drawn or uploaded |
| CPU, simulation thread | `≤ 0.15 ms` a frame for the observer on the 100,000-part vehicle; counters free | Only while the flow view, a probe or an instrument is active |
| CPU, main thread | `≤ 0.10 ms` (extraction copy) | Inside `rendering.md` §3.5's extraction line |
| CPU, workers | `≤ 0.40 ms` a frame of mapping; tracing and schematics `≤ 20 ms` at ≤ 10 Hz | Off the frame |
| Memory | `≤ 160 MB` with every view open on the 100,000-part vehicle | Shares the builder's segment buffer; well under the 6 GB cap |

## 7. Crates (`crates/kn-guard/layers.txt`, `PLAN.md` §19.2)

```text
# Additions to crates/kn-guard/layers.txt
group view uses foundation                            # new: Bevy-free presentation logic
# couple, stress, game, app and tool: one set of group lines for every design, in consistency.md §1.2

# crate          GROUP   RANK  Purpose
kn-flow-map      view    10    The mapping contract: FlowFrame types, value → visual functions, palettes and colour maps
                               (OKLab), CVD simulation, legends, the photosensitivity limiter's maths
kn-flow-trace    view    11    Energy graph, proportional-sharing tracing, power balances, Sankey layout
kn-schematic     view    11    IEC 60617 / ISO 1219 / ISA-5.1 symbols as vector paths, IEC 81346 designations,
                               orthogonal layout, SVG and PDF export
kn-couple-flow   couple  24    The observer: reads networks, physics, machines and structure into FlowFrame;
                               the triple buffer and the event ring
kn-flowview      game    31    (exists) Bevy: ghost layer, conductor impostors, wisps, cutaways, events,
                               overlays, lens UI, labels, probes' tags
```

- **Why a `view` group.** The mapping, tracing and schematic logic is pure Rust with no Bevy and no solver types, so it
  builds and tests in seconds, can be fuzzed and property-tested like a physics crate (`PLAN.md` §17, the definition of done), and is
  reused by the forge for headless exports (`kn-forge schematic`, `kn-forge sankey`). It depends only on
  `kn-units`, `kn-math` and `kn-sparse` (tracing solves a sparse system, §1.3 of
  [`flow-view-energy-engineering.md`](flow-view-energy-engineering.md)).
- **`kn-couple-flow` is the only crate that knows both the solvers and the flow view's types.** It sits in `couple`
  (rank 24, above `kn-couple` at 20, `kn-couple-machines` at 21 and `kn-couple-lod` at 22, beside `builder.md`'s
  `kn-couple-build` with no edge between them; consistency.md §1), so `couple` uses `view`: a new group edge, recorded in `docs/decisions.md` when adopted. It reads
  conductor ids and segment pieces from the `build` group's crates (`kn-route`, `kn-assembly`), which `couple` already
  uses under `builder.md` §8.
- **One schematic generator.** The builder's schematic editing (`builder-editor.md` §14) and the flow view's live
  schematics use the same `kn-schematic`, so a circuit looks the same in both and an edit maps back through the same
  stable ids.
- **No new lab crate.** The networks lab (`kn-lab-networks`) already hosts the flow view; the machines lab
  (`machines.md` §6.2) and the render lab (`rendering.md` §6.1) add flow benches. The beauty shots run through the
  render facade.
- **Safe Rust everywhere**; no crate here needs `unsafe`.

## 8. Phased plan

Aligned with `rendering.md` §7 and `PLAN.md` §§14.5, 21.6, 24.5. The core stress gate comes first; step F-core is the
only work before it, and only because it is a few lines inside code already being touched.

| Step | Deliverables | Exit |
| --- | --- | --- |
| **F-core** (with the core, only if free; measured not free, so moved into F1: `decisions.md` §128) | `throughput()` and `dissipated()` counters in `kn-net-core` elements; nothing else | Counters equal `Σ flow Δt` to `1e-12` relative over a 1-hour run; no measurable change in the stress scenes' times |
| **F0 spike** (with `rendering.md` step 2.0, about 3 days) | Conductor impostors on 49,300 lines of the 100,000-part vehicle, the ghost layer, depth-dependent halos; measured on the M4 | §6's GPU rows re-estimated; impostors or swept meshes chosen; an entry in `docs/decisions.md` |
| **F1** (Phase 2, with the renderer baseline) | `kn-flow-map` (contract, palettes, CVD checks), `kn-couple-flow`, the instanced pass, ghost layer, Electrical and Fluids lenses, hover read-outs in both layers, slow motion, the agent player's flow checks | **BS-11** at budget, signed off; FV-01 to FV-14 green; networks lab moved onto the new pass |
| **F2** (Phase 2, with the builder) | Schematic mode (`kn-schematic`) for DC, AC, hydraulic and pneumatic circuits, linked selection, SVG/PDF export; probes and CSV | A maker's trailer-lights circuit and log-splitter hydraulics exported and checked against hand-drawn references (MKR cases, `validation.md`) |
| **F3** (Phase 3, vertical slice) | Gases, Heat, Mechanical and Stress lenses; cutaways (engine combustion, gearbox, pump, valve, motor); energy tracing and the Sankey; events (arcs, sparks, relief, cavitation); the Pickup fully covered | **BS-12** and the added shots signed off; FV-15 to FV-30 green; the 100,000-part monster scene FV-M1 at budget |
| **F4** (Phase 4) | Far-vehicle glows, the world utilities lens (grid and water mains), the 1,000-vehicle stress | FV-M3, FV-M4 at budget |
| **F5** (Phase 6) | Lessons and explain mode with the career (`PLAN.md` §24.3, §24.5) | The lessons in [`flow-view-energy-engineering.md`](flow-view-energy-engineering.md) §2.3 playable end to end by the agent player |

## 9. Risks

1. **Legibility at 100,000 parts.** Twelve thousand eight hundred cables, twenty-eight thousand signal wires and eight
   thousand five hundred hoses can become noise. *Mitigation:* importance-ranked density control per screen tile,
   looms drawn as their bundles at distance, focus+context dimming, lenses, and the region focus around the cursor
   ([`flow-view-glass.md`](flow-view-glass.md) §4); an agent-player legibility check (FV-27).
2. **Real colours collide.** Amber hydraulic oil, straw diesel and amber engine oil are close in hue. *Mitigation:*
   identification bands and textures that differ by medium, never hue alone; a system-palette setting
   ([`flow-view-media.md`](flow-view-media.md) §3.1).
3. **Overdraw of transparent tubes on the M4's bandwidth.** *Mitigation:* opaque cores with alpha only at the rim,
   ray-cast impostors that write depth, coverage lines below a pixel; F0 measures before F1 builds.
4. **Aliasing and flicker** from fast patterns, thin lines and short events. *Mitigation:* temporal prefiltering in
   every pattern (motion blur computed from the solver's own speed over the shutter), prefiltered lines, events
   integrated over the frame ([`flow-view-runtime.md`](flow-view-runtime.md) §2); the shimmer check in `rendering.md`
   §3.7.
5. **Mappings mistaken for physics.** A player may think pulses are electrons. *Mitigation:* the legend says what a
   pulse means in plain words; explain mode says it precisely; conserving mode makes the counting exact.
6. **Solver data not there yet.** Pneumatics, arc energy, valve-lift laws and belt tensions are requests (§3.3).
   *Mitigation:* each lens degrades honestly: a missing value is drawn as "not modelled" (hatched, with a tooltip),
   never invented.
7. **Photosensitivity.** Arcs, combustion flashes and fault markers flash. *Mitigation:* the flash limiter on by
   default ([`flow-view-energy-engineering.md`](flow-view-energy-engineering.md) §6.3) and a check on every motion
   capture (FV-24).
8. **Schematic auto-layout quality.** Automatic orthogonal layout of large circuits is hard. *Mitigation:* per-circuit
   (not whole-vehicle) schematics, standard flow directions, a layout cache with the player's manual adjustments kept
   in the build file, and a crossing-and-bend score in the tests.
9. **Cutaway meshes.** Engine and gearbox internals must be generated from parameters. *Mitigation:* they are the
   families' own generators (`builder-meshgen.md`), made on demand and cached; until a family has them, its cutaway
   shows the casing section and the solver's state as labelled glyphs.

## 10. Open questions

### 10.1 Technical choices, decided here (under the owner's delegation)

1. **Ghost as a composited layer, not sorted glass.** The body is drawn once into its own thin buffer and composited
   behind the systems with Fresnel rim, outlines and a frosted transmission from the bloom chain; Ultra adds a second
   depth-peeled layer. This refines `rendering-atmosphere-effects-flow.md` §5.1 (two-pass sorted glass) for the reason
   given in [`flow-view-glass.md`](flow-view-glass.md) §1.1: systems are never seen through a blurring, sorting
   transparent shell, and the cost falls.
2. **Ray-cast tube impostors on the builder's segment pieces**, with prefiltered lines below a pixel; confirmed or
   replaced by F0's measurement.
3. **Two electric mappings:** legible (logarithmic, default) and conserving (linear flux, engineering), with liquids,
   gases and shafts always conserving because their motion is real or exactly proportional.
4. **AC on a stroboscopic display clock**: phase relations exact, motion slowed by a stated factor, never sampled at
   50 Hz against 60 fps.
5. **Colour maps built in OKLab** with uniform lightness steps and checked by CVD simulation (Machado et al. 2009) and
   CIEDE2000 differences; Okabe–Ito-derived categorical hues; inferno for the heat lens (as the rendering design chose).
6. **Energy tracing by proportional sharing** (Bialek 1996), extended across domains through each machine's power
   balance.
7. **Frame means from cumulative counters** kept in `commit()`, not per-step reads.
8. **Integer hashing (PCG) and simulation time** for every animated or noisy element.
9. **Photosensitivity limiter on by default**, following ITU-R BT.1702 thresholds; full intensity in photo mode and
   beauty shots, where nothing moves at play speed (subject to owner question 2).
10. **Schematics per circuit, generated**, IEC 60617 for electrical, ISO 1219-1/-2 for fluid power, ISA-5.1 tags for
    instruments and controllers, IEC 81346 reference designations, IEC 61082-1 diagram rules.
11. **SI units by default** in the engineering layer (V, A, W; bar, L/min, °C; rpm, N·m, kW), with imperial units as a
    setting.

### 10.2 Owner decisions (options and recommendation)

**Answered by the owner on 2026-12-11: see `docs/PLAN.md` §25.** Where §25 is silent, the recommendation below stands.

Questions 2 to 4 are decided as recommended, under the owner's delegation (2026-12-11): the flash limiter is on by default
(ITU-R BT.1702); the flow view is always available in career; colour-blind modes switch fluids to the colour-blind
palette. Question 1 (the default glass look): **(a) clear frosted glass, with the dark smoked look as a setting** (owner,
`PLAN.md` §25), drawn by the composited layer of §10.1.1.


1. **The ghost's default look** (already open as `rendering.md` §9.2 question 4). (a) Clear frosted glass with crisp
   outlines; (b) dark smoked-glass X-ray. *Recommendation: (a)*, with (b) a setting. The composited layer of §10.1.1
   makes both cheap and keeps the systems unblurred in either.
2. **Flash intensity default.** (a) The photosensitivity limiter on by default (arcs, combustion flashes and markers
   kept under the BT.1702 thresholds; a setting turns it off); (b) full physical brightness by default, with the
   limiter as an accessibility setting. *Recommendation: (a)*: a short arc still reads as a bright, sparking event,
   and it protects players who do not know they are sensitive.
3. **Availability in career play.** (a) Always available, everywhere, in every mode; (b) available in free play, the
   builder and the workshop, but in career a diagnostic tool or upgrade unlocks it on site. *Recommendation: (a)*: it is
   the game's way of teaching (`PLAN.md` §22.5) and its showpiece; gating it hides the best part of the game from new
   players.
4. **Fluid colours under colour-blind settings.** (a) Real colours always, with identification bands and textures
   carrying the distinction; (b) switch fluids to the CVD-safe system palette automatically when a colour-blind mode is
   chosen. *Recommendation: (b)*: the plan asks for real colours, and they stay the default for everyone else, but a
   player who picked a colour-blind mode has told us hue fails them.

## 11. References

Each sub-document lists its references in full. The core of the method:

- Bialek, J. (1996). Tracing the flow of electricity. *IEE Proceedings — Generation, Transmission and Distribution*,
  143(4), 313–320.
- Cleveland, W. S., & McGill, R. (1984). Graphical perception: theory, experimentation, and application to the
  development of graphical methods. *Journal of the American Statistical Association*, 79(387), 531–554.
- Jarzynski, M., & Olano, M. (2020). Hash functions for GPU rendering. *Journal of Computer Graphics Techniques*, 9(3),
  21–38.
- Machado, G. M., Oliveira, M. M., & Fernandes, L. A. F. (2009). A physiologically-based model for simulation of color
  vision deficiency. *IEEE Transactions on Visualization and Computer Graphics*, 15(6), 1291–1298.
- Mackinlay, J. (1986). Automating the design of graphical presentations of relational information. *ACM Transactions on
  Graphics*, 5(2), 110–141.
- Tufte, E. R. (1983). *The Visual Display of Quantitative Information*. Graphics Press.
- Ware, C. (2020). *Information Visualization: Perception for Design* (4th ed.). Morgan Kaufmann.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md`): §10.1 and §10.2 recorded as decided under the owner's delegation (the check's §5 item 17).
