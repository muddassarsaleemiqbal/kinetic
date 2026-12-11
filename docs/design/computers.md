# In-game computers design

Master architecture for Kinetic's in-game computers: programmable controllers that run Luau, wired to the world only
through real terminals, buses and screens ([`docs/PLAN.md`](../PLAN.md) §6.4; also §1.10, §11.5, §12.2, §14, §17,
§18.1a, §22, §23, §24). Computers are not part of the simulation core (§17.6); they are built in Phase 2 with the
catalogue's `controller` family, on top of the finished core, and held to the same stress-gate rules.

| Document | Scope | Key choices |
| --- | --- | --- |
| **[`computers-vm.md`](computers-vm.md)** | The VM boundary (`kn-luau`) | One sandboxed `mlua` Luau VM per computer; a vendored Luau with six small patches (musl maths, address-free identity hashing, an exact instruction counter, metered C library, heap persistence, limits); cycle budget with overrun and a real watchdog; per-class heap caps; deterministic numbers, order and randomness; exact saves; security for shared files and mods |
| **[`computers-hardware.md`](computers-hardware.md)** | The hardware model, buses, screens and scheduling (`kn-computer-hw`, `kn-computer`, `kn-bus`, `kn-screen-cmd`, `kn-couple-computers`) | Performance classes S/M/L/XL; channels as `kn-net-dc` elements with converters, thresholds and smart drivers; brown-out with hold-up; integer time base with each part's own crystal error; latch after the network solve, ticks beside the physics; CAN with exact frame timing and ISO 11898 error confinement, LIN, RS-485/Modbus, Ethernet; screens as command lists |
| **[`computers-programming.md`](computers-programming.md)** | Programming, tools and makers (`kn-code-editor`, `kn-node-editor`, `kn-nodegen`, `@std`) | One file per program; a small typed interface (`hardware`, `config`, `tick`, `draw`); editor with `luau-lsp`; a debugger that cannot change results; logic analyser and oscilloscope with honest reconstruction; a one-way node editor writing readable Luau; the machine library; headless benches and exports; a plain fidelity and certification statement |

**Hardware target:** Apple M4 Mac mini (10 cores: 4P + 6E; 16 GB), 60 fps with the simulation stepped at 240 Hz,
total game memory well under 6 GB (plan §12.4, §17.3).

**Clean room:** every model and protocol cites a public standard, paper or official documentation. No interface,
name or behaviour is taken from another game's scripting; the program interface's names are our own. Dependencies
are MIT or Apache-2.0 only (`deny.toml`).

---

## 1. What we are building, and the lesson of Ohm

The first game ran its own language, Ohm: about 5,600 lines of compiler and runtime, a fuel budget with traps (lookup
tables and trigonometry costing far more than they would on real hardware), programs pasted into vehicle files and
copied again into the forge's layouts, no debugger, and a language nobody could look up (plan §1.10). The owner
chose Luau instead (plan §11.5).

The goal is a computer that behaves like a real control unit, because the systems at the game's heart (plan §23:
gensets synchronising, motor starters, load sensing, cranes' load moment indicators, excavator controls) are run by
real ones:
- it is a placed part with a power supply that browns out, pins that are real terminals, a clock and a scan cycle, a
  watchdog, buses with real bandwidth and errors, and screens;
- its program is ordinary Luau with public documentation, typed, debuggable step by step;
- thousands run in parallel with results that never depend on thread count, frame rate or machine;
- a shared vehicle's programs can neither escape their VMs nor freeze the game;
- a new player never has to see code, and a maker can prototype real control logic, test it headless and export it.

## 2. Principles

1. **No magic** (plan §14.1). A program reads only wired inputs and drives only wired outputs. Power comes through
   its supply pins; signals through `S-PIN` conductors; messages through placed bus cable; pictures through a screen
   link. Cutting any of them has the real effect.
2. **The hardware is real, the language is a convenience.** Converters quantise, drivers limit current and overheat,
   supplies dip, clocks drift, buses arbitrate and fail. Luau is how the logic is written, not a model of a
   microcontroller's instruction set; the fidelity table says where that matters
   ([`computers-programming.md` §9.4](computers-programming.md#94-what-matches-real-controllers-and-what-does-not)).
3. **Deterministic by construction.** Cycles are counted instructions, time is integers, maths is musl, order is
   address-free, randomness is seeded per part, and computers share nothing while they run.
4. **Bounded by construction.** Every program's CPU, memory, drawing, bus and console use is capped by its part's
   class; a fault stops that computer and never the game (plan §22.4).
5. **One VM per computer.** Isolation, garbage collection, persistence and fault containment are per computer, which
   keeps each of them simple and the results independent of what else is running.
6. **Easy start, depth later** (plan §22.5, §24). Ready sub-assemblies carry ready programs with plain settings; the
   code, debugger and instruments are there for whoever opens them.
7. **One crate holds the foreign code.** Only `kn-luau` touches `mlua`, and only its small FFI module is `unsafe`,
   behind an interface narrow enough that the language could be replaced without touching the rest of the game.

## 3. The architecture at a glance

```text
  Builder / loader                     Simulation (240 Hz)                              Render world / UI
  ────────────────                     ───────────────────                              ─────────────────
  program files ──compile once──▶ kn-luau (one VM per computer, sandbox, cycles, faults, persist)
  (Luau source)                          ▲ tick(image)                                    kn-screen-raster ──▶ screen
                                         │                                               (on change, visible)   textures
  controller part ──▶ kn-computer-hw ──▶ kn-computer (API registry, hw images, scheduler, ──▶ command lists ────┘
  (class, channels)   (power, clock,      sleep/wake, retain, event log)                     event logs, traces ──▶ editor,
                       converters,               ▲ latch            │ staged outputs,         debugger, analyser,
                       drivers, watchdog)        │                  ▼ frames                  oscilloscope, flow view
                                         kn-couple-computers (Phase 3L latch, Phase C, Phase 2 apply, bus health)
                                            ▲                    │                    ▲
                                  kn-net-dc elements:     kn-bus segments         sensors and controls
                                  supply, inputs, smart   (CAN, LIN, RS-485,      (catalogue parts, edge
                                  switches, DAC outputs   Ethernet timing)        side channels)
```

## 4. Seams with other subsystems

| Subsystem | What computers take | What computers give |
| --- | --- | --- |
| Networks (`kn-net-dc`, `kn-net-heat`) | Solved pin potentials against the computer's own earth; supply voltage; board temperature | Element parameters: supply draw, input loads, switch states, PWM duty and frequency annotations, DAC sources |
| Machines (`machines.md`) | Their sensors' outputs (crank and tone rings, pressures, temperatures, cell voltages) through wired channels | Commands through wired drivers to governors, AVRs, gearbox actuators, contactors and valves; the machines' five-phase step gains a latch (3L) and a parallel computer phase ([`computers-hardware.md` §6.1](computers-hardware.md#61-place-in-the-240-hz-step)) |
| Level of detail (`lod*.md`) | The tier | Pins kept as network ports while live; own tick rate at every simulated tier; dormancy (persisted VM) at the statistical tier; static cost estimates for the work-unit budget; debugging pins the vehicle to full detail |
| Person (`person.md`) | Hands pressing buttons, turning knobs, touching screens: always through the control part's contacts | — |
| Builder (`builder.md`, `builder-editor.md`) | The vehicle file's `programs` list and each part's channel map and `config` values | Signal declarations to map and wire; channel-fit and bus-load checks for the diagnostics view; the share archive carries programs as source |
| Builder families (`builder-families.md`) | — | Mods' sandboxed Luau derivations reuse `kn-luau`'s sandbox, maths (P1) and budget |
| Rendering (`rendering.md`) | Camera feeds | Rasterised screen textures and their backlight luminance; the "scripts" share of the CPU memory line (≤ 150 MB in normal play) |
| Flow view (plan §14.4a) | — | Pin states, frames with their paths and times, cycle load per computer |
| Sound (`sound*.md`) | — | Relays clicking and buzzers sounding at the PWM frequency their outputs drive |
| Damage and wear (`damage-wear*.md`) | Water ingress, heat, overvoltage, crushed housings, corroded connector contacts | A dead or degraded part |
| Saves (plan §17.6a) | — | Persisted VMs, retained memory, the flashed program's hash, clocks, bus controller states |
| Agent player (`docs/agent-player.md`) | — | Consoles, event logs, traces and cycle loads through its protocol; `--lab computers` |
| Validation (`validation.md`) | — | Cases `CMP-01` to `CMP-17` |

## 5. Two layers over one simulation (plan §24)

| Aspect | Default layer (fun first) | Engineering layer (opt-in) |
| --- | --- | --- |
| Picking a computer | Ready sub-assemblies come programmed; a bare controller is "small", "engine", "machine" or "terminal" | Class, channel counts and types, converter bits, driver limits, bus ports, boot time, standby draw |
| Programs | Settings in plain words (`program.config`) on the part's panel | The code, the editor, types, the node editor, the library |
| Wiring | Signals auto-mapped to channels and auto-routed | The channel map, connector cavities, harness list |
| Problems | A short hint with a fix: "The engine computer keeps restarting: the battery dips too low when cranking. Fit a bigger battery?" | Reset reasons, the event log with tracebacks, the debugger, the logic analyser, bus error counters |
| Performance | Never shown unless asked | Cycle load per tick, heap use, the trace view |

## 6. Determinism rules

1. **Maths:** Rust simulation code uses `libm` (crate rule); Luau's `^`, `math.*` and fast-call builtins use the
   vendored musl through P1; C and C++ are compiled with `-ffp-contract=off` and without fast-math.
2. **Order:** no hash-map iteration in Rust paths; Luau reference keys hash by per-VM serials (P2); everything that
   crosses computers is merged in computer-id order after the parallel phase.
3. **Time:** an integer time base (1/(240 × 10⁶) s); no wall clock in the VM or the scheduler; the real-time clock
   option keeps the game's calendar.
4. **Work:** cycles are executed instructions plus fixed charges (P3, P4), never measured time; garbage collection is
   stepped from allocation counts.
5. **Randomness:** one seeded stream per computer, saved with it; sensor noise from each part's seeded stream.
6. **Isolation:** computers share no mutable state during a tick, so any thread count and any work stealing give the
   same result ([`computers-hardware.md` §6.2](computers-hardware.md#62-why-the-result-never-depends-on-the-thread-count)).
7. **Saves:** VMs persist exactly, including suspended scans and coroutines (P5); a restored run continues bit for
   bit.
8. **Tools are read-only:** the debugger, instruments and flow view never run code in a VM or write simulation state.

## 7. Monster scenes and budgets

Measured in the installed build on the owner's Mac with its load stated, like every scene in plan §17.3. Each is
built as a `kn-stress` bench and in `--lab computers`, and measured at 1×, 2×, 4× and 8×; the cost must grow close to
linearly (8×/1× ≤ 8.5).

### 7.1 Scenes

| ID | Scene | Size at 1× | What it proves |
| --- | --- | --- | --- |
| **S1** | **1,000 computers on one machine** (the 100× bar, plan §17.1a) | One vehicle with 1,000 computers: 600 light (class S, 50 Hz), 350 medium (M, 100 Hz), 50 heavy (L, 100 Hz, each drawing a 2,000-command screen at 30 Hz); 16,000 wired pins on the harness; 24 CAN segments at 30-60 % load | Parallel ticks, the latch and output application at scale, bus timing, screens, the harness network |
| **S2** | **10,000 computers on a grid** (plan §6.4: 10,000 in the world) | The town grid scene (5,000 AC buses) with 8,000 protection, feeder, street-light and building controllers (S, mostly asleep with wake on current, time or bus), 1,000 genset and switchgear controllers on Modbus, and 100 vehicles with 10 computers each; a feeder fault wakes 2,000 relays in one step | Sleep and wake at scale, a wake storm on a fault, Modbus and CAN together, memory for 10,000 live VMs |
| **S3** | **Hostile programs** | 1,000 computers (500 S, 500 M) on one vehicle running the hostile corpus ([`computers-vm.md` §10](computers-vm.md#10-security-and-sharing)) at their caps: endless loops, memory bombs, pattern bombs, recursion, console spam, babbling bus nodes | Every cap holds; the game's frame holds; the rest of the vehicle is unaffected |
| **S4** | **Bus storm** | 64 CAN segments, 1,000 nodes, 100 % offered load; 8 segments missing a terminator, 2 with a line shorted; bus-off cascades and recoveries | `kn-bus` cost and correctness under errors |
| **S5** | **Screens** | 100 screens, 2,000 commands each, changing at 30 Hz, 20 visible | Change detection, rasterising and upload budgets |
| **S6** | **Saves, dormancy and spawning** | Persist all of S2 in the background; promote and demote 200 computers a second; spawn a vehicle with 1,000 computers | Exact persistence without hitches; off-thread compile and VM creation |

### 7.2 Budgets

Times are per 60 fps frame (four 240 Hz steps), computers' share (Phase C, the latch, output application, `kn-bus`)
and the whole scene.

| Scene | Computers: average / worst | Whole scene: average / worst | Luau memory (1×) |
| --- | --- | --- | --- |
| **S1** | **≤ 2.7 ms / ≤ 4.0 ms** of wall time in the game frame (estimate about 2.2 ms at 4.0 P-units, 8.6 P-ms; restated 2026-12-12, was 1.2 / 2.0 ms "across eight workers"); run with the per-vehicle threshold raised to its own static cost, so it measures the core at full rate | ≤ 5.5 ms / ≤ 8 ms | ≤ 100 MB |
| **S2** | **≤ 3.0 ms / ≤ 8.0 ms** (the wake storm's frame; restated 2026-12-12, was 1.5 / 3.5 ms) | ≤ 7 ms / no frame over 16.7 ms when the breaker trips | ≤ 800 MB **as a standalone stress scene with every VM live**; in the game, live VMs are capped to computers within LOD1 and the rest are dormant blobs (§7.3) |
| **S3** | **≤ 8 ms** for this scene alone, held by the per-vehicle rule (above 2,000 WU a frame a vehicle, its computers tick slower, with a warning; [`consistency.md`](consistency.md) §6), since the caps' raw load is about 15.5 ms of wall time (§7.3); in the shared frame computers get 0.40 ms average, 0.80 worst ([`consistency.md`](consistency.md) §3.1) / no frame over 16.7 ms | no frame over 16.7 ms | ≤ the caps' sum + base (≤ 200 MB) |
| **S4** | **≤ 0.3 ms / ≤ 0.6 ms** | — | — |
| **S5** | Encoding inside the cycles; rasterising **≤ 1.5 ms core-time**, main thread ≤ 0.2 ms; upload ≤ 4 MB | — | — |
| **S6** | Persisting 10,000 VMs ≤ 1.5 s in the background; spawn: compile and VM creation off-thread | no frame over 16.7 ms | — |

Normal play (a few hundred computers) keeps Luau memory under 150 MB, inside the CPU memory line of
[`rendering.md`](rendering.md) §3.6, because live VMs are capped to computers within LOD1 of the player (plus the
player's own machines); every computer farther away is a dormant blob ([`computers-vm.md`](computers-vm.md) §5, §9).
Live VMs have their own line in the memory measurement ([`consistency.md`](consistency.md) §3.5).

### 7.3 The cost model behind them

| Item | Estimate on the M4 (one core), measured in C0 |
| --- | --- |
| One cycle (Luau instruction) | ~1.5 ns |
| Tick overhead: resume the coroutine, write a 24-pin image, read it back | ~1-1.5 µs |
| A sleeping computer's wake check | ~25-30 ns a step |
| A canvas command / a bus frame sent | ~30 ns / ~100 ns |
| An empty sandboxed VM / typical program prototypes / typical heap | 30-40 KiB / 10-40 KiB / 10-50 KiB |

**Where the ticks run** (pre-validation 2026-12-12; `docs/research/prevalidate-frame-budget.md` §1.4 item 6, §8.3
items 17–18). The game frame has no "eight free workers". Ticks run in the simulation's **cold pool** (utility QoS,
mostly on efficiency cores) of the frame's thread plan ([`rendering.md`](rendering.md) §3.5), where the interpreter runs
at about **0.4×** a P core's speed (counted so even when a tick lands on a free P core), and the simulation as a whole
has about **4.0 P-units** (E-core time counted ×0.4; `consistency.md` §3.1's one divisor).
The figures above are P-core times; a wall figure is the P-core work divided by the P-units, which is an optimistic
bound, since the rest of the simulation shares those units. Cycle budgets and results are counts, not time, so the
slowdown changes the wall cost, never what a program computes.

*Headroom, S1:* a light computer (1,500 cycles a tick at 50 Hz) costs ~2.5 µs a frame, a medium one (4,000 cycles at
100 Hz) ~12.5 µs, a heavy one (20,000 cycles at 100 Hz plus its screen) ~55 µs; the mix averages 8.6 µs, so 1,000
computers need **8.6 P-core-ms** a frame (about 21 ms of E-core time), or **about 2.2 ms of wall time in the game**
at 4.0 P-units, overlapped with the physics. (The earlier "~1.1 ms across eight workers" divided by cores the
simulation does not have.) Memory: 1,000 × ~80 KiB = 80 MB.

*Headroom, S2, as a standalone stress scene with every VM live:* 1,000 awake computers as in S1 (8.6 P-core-ms) plus
9,000 sleepers × 4 steps × 30 ns (~1.1 P-core-ms) = about 9.7 P-core-ms, **about 2.4 ms of wall time**; the wake
storm adds 2,000 medium ticks (~15 P-core-ms, **about 3.8 ms of wall time**) in its frame. Memory: 10,000 × ~75 KiB =
~750 MB, against a 0.15 GB Luau pool, so the game never holds it. **In the game**, the world's grid controllers
(about 8,000) are **dormant blobs** (10–20 KiB each, no CPU) and only computers within LOD1 of the player are live
VMs. A feeder fault far away is caught by the network's own LOD protection, which promotes the feeder
([`lod-networks.md`](lod-networks.md) §2: an exact trip promotes to LOD1/LOD0), and its controllers are restored from
their blobs at a fixed tick offset ([`computers-vm.md`](computers-vm.md) §9), so a slow machine changes the frame
rate, never the results.

*Headroom, S3:* 500 × 1 M + 500 × 4 M cycles a second = 2.5 G cycles/s ≈ 3.75 s of P-core time a second = 62 P-core-ms
a frame, **about 15.5 ms of wall time** at 4.0 P-units: more than the scene's 8 ms and the 16.7 ms frame. The scene
therefore holds only through the per-vehicle rule ([`consistency.md`](consistency.md) §6, item 1).

**The per-vehicle rule, stated exactly** (decided 2026-12-12, `docs/decisions.md` §27). A vehicle's computer cost is
the **static sum of its computers' cycle caps**, converted to work units by the deterministic cost model above
(instruction counts × the per-cycle and per-tick costs, calibrated once in C0; 1 WU = 1 P-core µs), **never measured
time**, so it is the same on every Mac and in every replay. Above **2,000 WU a frame** (2 P-core ms) the vehicle's
computers tick slower, by a fixed divisor chosen from that static sum, deterministically and with a warning, never
silently; the importer and the builder show the sum. The threshold is a saved constant per chip class and quality
setting, like `SIM_BUDGET_WU`; the stress lab's S1 runs with it raised to S1's own static cost (8,600 WU), so S1
measures the core at full rate. **The frame row** (0.40 ms, about 1,600 WU, `consistency.md` §3.1) is not a second
per-vehicle limit: every vehicle's computer WU are part of its entity cost under `SIM_BUDGET_WU`, and when the frame
is over budget the budget manager's deterministic walk demotes the lowest-priority entities first, their computers
ticking at the lower tier's rate (`lod.md` §3.3).

## 8. Crates, layers and the unsafe boundary

### 8.1 Crates

| Crate | Group, rank | Purpose | Feature folders |
| --- | --- | --- | --- |
| `kn-screen-cmd` | foundation, 2 | The draw command list: types, encoding, limits, hashing | `command/`, `encode/`, `limits/` |
| `kn-screen-raster` | foundation, 3 | Headless vector canvas and shared-typeface text, PNG for the forge (ported from the first game's own canvas) | `canvas/`, `text/`, `widgets/` |
| `kn-nodegen` | foundation, 3 | Node graphs: ordering, Luau generation with source maps, PLCopen XML export | `graph/`, `order/`, `luau/`, `plcopen/` |
| `kn-luau` | script, 10 | The boundary: `mlua` + patched Luau; sandbox, cycles, overrun, faults, memory, persistence, debug access | `sandbox/`, `budget/`, `fault/`, `persist/`, `debug/`, `ffi/` |
| `kn-computer-hw` | computers, 10 | Power and brown-out, clock and time base, channel sampling and quantisation, driver thermal and diagnostics, watchdog state | `power/`, `clock/`, `input/`, `output/`, `watchdog/` |
| `kn-computer` | computers, 11 | Runtime: API registry and host functions, hardware images, scheduler, sleep and wake, retained memory, event logs, the cost table | `api/`, `image/`, `schedule/`, `sleep/`, `retain/`, `log/` |
| `kn-bus` | networks, 10 | CAN and CAN FD, LIN, RS-485, Ethernet segment timing; arbitration; error confinement; gateways | `can/`, `lin/`, `serial/`, `eth/`, `gateway/` |
| `kn-net-dc` (additions) | networks, 12 | Elements: `computer_supply`, `input_pin`, `smart_switch`, `analogue_out` | one file each |
| `kn-couple-computers` | couple, 21 | Latch, output application, bus health from the DC network, the Phase 3L/C hooks, telemetry, level-of-detail hooks | `latch/`, `apply/`, `bus_health/`, `telemetry/` |
| `kn-code-editor` | game, 31 | Editor, `luau-lsp` host, debugger UI, logic analyser and oscilloscope panels | `edit/`, `lsp/`, `debug/`, `instruments/` |
| `kn-node-editor` | game, 31 | Node graph UI over `kn-nodegen` | `canvas/`, `blocks/`, `live/` |
| `kn-screen-render` | game, 31 | Screen textures for the renderer's screen material | `upload/`, `material/` |
| `kn-lab-computers` | game, 32 | `--lab computers` benches | `benches/`, `hud/` |

Frames and outputs cross between `kn-computer` and `kn-bus`/`kn-net-dc` only through `kn-couple-computers`, as plain
data, so the computers group never depends on the networks group. The forge gains the `computer` subcommands; the
machine library's Luau sources live in `kn-computer/std/`, embedded at build time.

### 8.2 Additions to `crates/kn-guard/layers.txt`

```text
group script uses foundation
group computers uses foundation script
# couple, stress, game, app and tool: one set of group lines for every design, in consistency.md §1.2

kn-screen-cmd        foundation 2
kn-screen-raster     foundation 3
kn-nodegen           foundation 3
kn-luau              script     10
kn-computer-hw       computers  10
kn-computer          computers  11
kn-bus               networks   10
kn-couple-computers  couple     21
kn-code-editor       game       31
kn-node-editor       game       31
kn-screen-render     game       31
kn-lab-computers     game       32
```

Other designs add their own groups (`machines` in [`machines.md` §6.1](machines.md#61-additions-to-crateskn-guardlayerstxt));
the `couple`, `stress`, `game`, `app` and `tool` lines are the one set in [`consistency.md`](consistency.md) §1.2.

### 8.3 The unsafe boundary and licences

- The workspace forbids `unsafe_code` (CLAUDE.md rule 4); plan §6.4 names this crate as the exception. `kn-luau`
  keeps the workspace lint, and only `kn-luau/src/ffi/` carries `#[expect(unsafe_code, reason = "...")]`, for the
  calls `mlua` does not wrap: the instruction counter (P3), persistence (P5), the serial counter (P2) and Luau's debug
  interface. Every `unsafe` block has a safety comment; the module stays under 400 lines; any change to it is reviewed
  as an audit. Miri cannot see into C++, so the check is a nightly fuzz job with AddressSanitizer over the host API and
  the patched VM. The exception is recorded in `docs/decisions.md` when `kn-luau` lands.
- Licences: Luau, `luau0-src`, `mlua`, `mlua-sys`, musl libm and `luau-lsp` are MIT; `cc` is MIT OR Apache-2.0; the
  glyph rasteriser chosen for `kn-screen-raster` must be MIT, Apache-2.0, BSD or Zlib. Notices go in the credits.

### 8.4 Migration from Ohm

The rebuild repository contains no Ohm. The first game's `kn-ohm` (4,474 lines: lexer, parser, unit types, a
WebAssembly code generator) and its runner stay in the read-only legacy repository and are **not ported**: no
converter, no compatibility with the first game's vehicle files (CLAUDE.md, direction 3). What carries over, under the
plan's rule for reference implementations (§5.5), is our own tested work:
- the CAN frame-length and arbitration logic of the first game's `kn-bus` (614 lines) and its reference figures,
  ported into `kn-bus`;
- the vector canvas and typeface pipeline of the first game's `kn-screen` (2,985 lines), ported into
  `kn-screen-raster`;
- the documented behaviour of the first game's controller programs (governors, the crane's load moment computer, the
  helicopter stability computer) as requirements for the new shipped programs, rewritten in Luau from their
  decision records, never machine-translated.

The traps are gone by design: a table lookup costs ~30 cycles and `sin` 21, in proportion to real hardware.

## 9. Phased plan

Computers follow the core gate and arrive with the catalogue (the `controller` family is Phase 2 A).

| Phase | Scope | Exit criteria |
| --- | --- | --- |
| **C0 Spike** (about a week) | `mlua` with Luau in the workspace; `cargo deny`; measure per-VM memory, tick overhead, cycle cost, compile time added to `just ci`; confirm the safepoints, string hashing, number printing, `strtod` use and the bytecode-safety wording; prototype P1 and P3 | Every **(C0)** fact checked and recorded; the cost model in §7.3 replaced by measurements; go or no-go on the per-VM memory (no-go triggers the shard fallback, risk R3) |
| **C1 VM boundary** | `kn-luau` with P1-P4 and P6, sandbox, cycles, overrun and watchdog, memory caps, faults, randomness | `CMP-09`, `CMP-11`, `CMP-12`, `CMP-12a` green; hostile corpus fuzzed for an hour clean |
| **C2 Hardware and I/O** | `kn-computer-hw`, `kn-computer`, the `kn-net-dc` elements, `kn-couple-computers` in the step; sensors' outputs and edge side channels | `CMP-01` to `CMP-05` green; S1 without buses or screens within budget |
| **C3 Buses** | `kn-bus` CAN and CAN FD with physical health, LIN, RS-485 and Modbus; then Ethernet (C3b); gateways, diagnostics and reflashing | `CMP-06` to `CMP-08`; S4 within budget |
| **C4 Screens** | `kn-screen-cmd`, `kn-screen-raster`, `kn-screen-render`, touch; camera feeds with the renderer | S5 within budget; screens previewed headless in the forge |
| **C5 Persistence** | P5, saves, dormancy at the statistical tier | `CMP-10`; S6 within budget; the four-hour soak flat |
| **C6 Tools** | Editor, `luau-lsp` host, debugger with rewind and coverage, logic analyser, oscilloscope, node editor, `@std`, shipped programs, lessons, `--lab computers` | `CMP-13` to `CMP-16`; the agent player plays the lab clean |
| **C7 Makers** | Forge benches and exports (CSV, VCD, signal database, PLCopen XML), the manual's fidelity and honesty pages | `CMP-17`; the maker pages reviewed |
| **C8 Gate** | S1-S6 at 1×-8×, 1 vs 10 threads, soak, fuzz | Every budget met, zero open bugs (plan §17.1, §17.4) |

## 10. Validation and risks

### 10.1 Validation cases

Seventeen cases join [`validation.md`](validation.md): hardware `CMP-01`-`CMP-08`
([`computers-hardware.md` §10](computers-hardware.md#10-validation-cases)), VM `CMP-09`-`CMP-12a`
([`computers-vm.md` §11](computers-vm.md#11-validation-cases)), programming `CMP-13`-`CMP-17`
([`computers-programming.md` §11](computers-programming.md#11-validation-cases)). Each compares with a hand value, a
standard's definition, or a bit-identical reference; none records a golden trace.

### 10.2 Risks

| ID | Risk | Mitigation |
| --- | --- | --- |
| R1 | The Luau patch set drifts from upstream and is costly to re-apply | Patches kept small and separate, each with its own test; bumps on our schedule (plan §11.1) with the determinism and fuzz suites; P1-P4 offered upstream |
| R2 | Persistence (P5) is the largest and subtlest patch | Built last (C5) on a working system; round-trip fuzzing including mid-scan saves; the warm-restart fallback keeps the game deterministic from the load if exactness cannot be reached |
| R3 | A VM costs more memory than estimated, so 10,000 live computers miss S2's budget | Measured first (C0). Fallback: shard hosts, one Luau state per group of up to 64 computers with a sandboxed thread and memory category each; it needs per-computer serial counters, per-computer memory reports and fixed shard membership saved with the game, so it is used only if needed |
| R4 | Compiling Luau's C++ slows `just ci` past 2 minutes | Built once and cached; measured in C0; a prebuilt static library keyed by source hash if needed |
| R5 | A memory-safety bug in Luau would be process-wide | Pinned, updated Luau; nightly AddressSanitizer fuzzing; out-of-process VMs as the escalation |
| R6 | `mlua`'s API or its `send` locking changes | Only `kn-luau` sees it; pinned version |
| R7 | A determinism leak not yet found (a builtin using the C library, an address-dependent path) | Allocator-perturbation test (`CMP-12a`), cross-thread hashes, the forge/game parity case |
| R8 | Screen rasterising exceeds its share with many complex screens | Change detection, visibility and size culling; a GPU path renderer is the escalation, owned by rendering |
| R9 | World-pause debugging interacts badly with saving, LOD or the agent player | Pausing is the simulation's existing pause; saving while paused is allowed and exact |

## 11. Open questions

### 11.1 Technical decisions taken (recorded here; each becomes a `docs/decisions.md` entry when built)

1. **One Luau state per computer**, not shared hosts: the simplest way to keep isolation, collection, persistence and
   determinism per computer. Shard hosts are the measured fallback (R3).
2. **A vendored, patched Luau** (P1-P6) through `[patch.crates-io]`, since determinism and metering need changes no
   embedding API offers.
3. **Cycles are counted instructions plus fixed charges**; overrun suspends the scan; the watchdog resets after three
   periods by default.
4. **Exact persistence** of VMs, with warm restart from retained memory as the fallback.
5. **No native code generation** for Luau.
6. **The latch follows the network solve, ticks run beside the physics, outputs apply at the next step**, with the
   execution-time release rule.
7. **No coalesced ticks under level of detail:** own rate wherever the plant is simulated, sleep and dormancy for
   savings. This changes `lod-systems.md` §1's computer row (coalesced 30-60 Hz and 10 Hz ticks; "wakes VM
   identically"); the level-of-detail document's owner applies it.
8. **`draw` always runs**; only rasterising is culled, so what the camera sees never changes the simulation.
9. **The node editor is one-way**, storing its graph in the program file's trailing comment.
10. **`luau-lsp` as a helper process** for completion and types; compile errors from the VM's own compiler.
11. **Programs travel as source only**; no bytecode in files, shares or saves.
12. **Averaged PWM above 30 Hz** with RMS annotations for the loads; edge side channels for fast signals.
13. **Bus delivery quantised to the step** with exact timestamps in each frame.
14. **The machine library in Luau**, shipped read-only and versioned with the computer API.

### 11.2 Owner decisions

Decided as recommended, under the owner's delegation (2026-12-11): (1) a ladder diagram editor after the node editor;
(2) programs in imported vehicles run automatically, sandboxed and capped, with a notice and a per-vehicle off switch;
(3) the machine library and example programs are MIT OR Apache-2.0 like the rest of the code, so makers can reuse them;
(4) a read-only, opt-in data export for makers after Phase 3, with no hardware-in-the-loop yet. The original questions
follow.


1. **A ladder diagram editor?** Control panels built from contactors and relays are part of the game's heart (plan
   §23.1), and electricians think in ladder diagrams (IEC 61131-3 LD).
   - (a) No; the node editor is enough.
   - (b) Yes, as a second visual editor writing Luau the same way, after the node editor.
   - (c) Yes, before the node editor.
   - *Recommendation: (b).*
2. **Programs in imported vehicles.**
   - (a) Run automatically: they are sandboxed and capped; the import shows the programs and the vehicle's worst-case
     cost, and a per-vehicle switch turns them off.
   - (b) Ask before running any imported program.
   - *Recommendation: (a).*
3. **Licence of the machine library and example programs.**
   - (a) MIT OR Apache-2.0, like the code, so makers may reuse them in real projects.
   - (b) Reserved, like the game's content.
   - *Recommendation: (a), which fits plan §24's makers-first aim.*
4. **A bridge to the outside world for makers** (live data out to a local file or socket, or hardware-in-the-loop with
   a real microcontroller).
   - (a) None.
   - (b) Read-only, opt-in telemetry export in the engineering layer after Phase 3; nothing comes in, so determinism and
     the sandbox are untouched.
   - (c) Full hardware-in-the-loop, which breaks determinism for that session and opens a door from outside.
   - *Recommendation: (b).*

## 12. References

Domain references are in each sub-document: [`computers-vm.md` §12](computers-vm.md#12-references),
[`computers-hardware.md` §11](computers-hardware.md#11-references) and
[`computers-programming.md` §12](computers-programming.md#12-references). Cross-cutting:

- Luau documentation (luau.org) and source (`luau-lang/luau`, MIT); `mlua` documentation (docs.rs/mlua, MIT).
- IEC 61131-1, -2, -3 and -10. *Programmable controllers*.
- ISO 11898-1:2015 and -2:2016 (CAN); SAE J1939; ISO 11783 (ISOBUS); Modbus over Serial Line V1.02.
- ISO 16750-2:2023. *Road vehicles — Environmental conditions and testing — Electrical loads*.
- IEEE 754-2019. *Standard for Floating-Point Arithmetic*.
- IEC 61508 and ISO 13849-1: functional safety, cited only to say Kinetic is not qualified under them.

## Pre-validation (2026-12-12)

Corrections from `docs/research/prevalidate-frame-budget.md` (§8.3, items 17 and 18), applied to §7.2–7.3 to match
what `computers-vm.md` §5, §7 and §9 already say: computer ticks run in the simulation's cold pool on efficiency cores
at about 0.4× a P core's speed; S1's 1,000 computers are 8.6 P-core-ms, about 2.2–2.7 ms of wall time in the game
frame, not 1.1 ms across eight workers; S2's 10,000 live VMs (750–800 MB) are a standalone stress scene, and in the
game distant controllers stay dormant blobs, with live VMs capped to computers within LOD1. Restated by the same
method (not in the report's text): S2's wall figures (2.4–3.0 ms, the wake storm 3.8–4.7 ms) and S3's raw 15–19 ms,
which the per-vehicle slower-tick rule of `consistency.md` §6 holds to the scene's 8 ms. The budget figures in §7.2
follow from those estimates; none is measured.
Settled by the parent agent (2026-12-12, `docs/decisions.md` §27; consistency pass, C10): the threshold is 2,000 WU a
frame a vehicle, the static sum of its computers' cycle caps through the cost model, never measured time; S1 runs in
the stress lab with the threshold raised to its own cost; the frame row is enforced through `SIM_BUDGET_WU` (§7.3).
Wall figures restated on the one divisor, 4.0 P-units (C2).
