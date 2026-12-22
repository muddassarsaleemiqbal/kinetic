# Machines core design

Master architecture and cross-cutting specification for Kinetic's machines simulation core (Phase 1e — step 4 of
[`docs/PLAN.md`](../PLAN.md) §17.7; plan sections 5.1, 5.2, 5.5, 14.1–14.4a, 17.1a–17.7, 18.1a, 21.2a, 22.1, 23 and 24).

To keep every design document focused and well under 800 lines, the four domain physics specifications live alongside
this hub:

| Document | Scope | Key models chosen |
| --- | --- | --- |
| **[`machines-engines.md`](machines-engines.md)** | Piston combustion engines (`kn-engine`) | Mean-Value Engine Model (MVEM) air path + event-resolved per-cylinder cycle driving a crank-angle torque & inertia kernel, similarity-scaled compressor/turbine maps with surge & lag, `ε`-NTU intercooler, EGR, Chen–Flynn + Walther cold friction, Douaud–Eyzat SI knock, Woschni bore-scaled heat loss, ISO 8528-5 governing, Hiroyasu soot/white/blue smoke & DPF regeneration (§21.2a), resilient `M-MOUNT` rock |
| **[`machines-electric.md`](machines-electric.md)** | Electric machines & drives (`kn-electric-machine`, `kn-net-dc`, `kn-net-ac`) | Brushed DC (PM, series, shunt, compound + ZOH RL) & claw-pole alternator, Steinmetz + positive/negative-sequence induction motors (DOL, star–delta, soft-starter, VFD), multi-reactance (`X″_d/X′_d/X_d`) synchronous generators with rotor angle `δ`, brushless AVR, synchroscope/25 & `P–f`/`Q–V` droop/isochronous sharing, `d–q` PMSM + MTPA/field-weakening traction inverter, 2/3-node IEC 60034 thermal |
| **[`machines-drivetrain.md`](machines-drivetrain.md)** | Clutches, converters, gearboxes, shafts, diffs & PTOs (`kn-drivetrain`) | Chatter-free active-set LDLᵀ stick-slip clutches (`ExternalRow::Bounded`), Kotwicki `D⁵` torque converters, all four stepped gearbox families (layshaft/synchro/DCT, planetary auto Willis, heavy compound splitter/main/range, countershaft/planetary powershift incl. confirmed **18F/6R farm tractor powershift**), CVT & Renius power-split CVT, compliant/backlash shafts, Hooke U-joints, open/locking/LSD diffs, engine/independent/gearbox/ground PTOs |
| **[`machines-storage.md`](machines-storage.md)** | Batteries, supercapacitors & sloshing tanks (`kn-storage`) | Cell-by-cell 2-RC Thevenin ECM with exact ZOH step, KiBaM/Peukert lead-acid cranking & freezing, NMC/NCA/LFP/LTO hysteresis, plating, Arrhenius ageing & thermal runaway, BMS contactors/pre-charge/balancing, `C(V)` EDLC supercapacitors, NASA SP-106 baffled tank slosh & pick-up starvation |

**Hardware target:** Apple M4 Mac mini (10 CPU cores: 4P + 6E; 16 GB unified memory), 60 fps (`16.7 ms` frame) with
simulation stepped at **240 Hz** (`4` steps/frame, `Δt = 4.167 ms`), total game memory well under **6 GB**.

**Clean-room rule:** Every equation, parameterisation and tolerance comes from published engineering textbooks, papers
and international standards (SAE, ISO, IEC, IEEE, EN, NASA). Permissive offline reference tools only (BSD/MIT/Apache:
ngspice, MSL 4.x, Rumoca, SciPy — never GPL). Nothing is derived from any other game.

---

## 1. Architecture principles

1. **Zero implied systems (plan §14.1, §18.1a):** Every newton-metre of torque, ampere of current, litre of fuel/oil/
   coolant and watt of heat flows **exclusively** through placed modules connected via typed ports
   ([`docs/catalogue/connections.md`](../catalogue/connections.md)). Removing a prop shaft disconnects the rear axle;
   unbolting a radiator overheats the engine; disconnecting a battery trips traction regen on DC-link overvoltage.
2. **Modular core + swappable units (§18.1a):** What a mechanic unbolts is its own module (`turbocharger`,
   `starter_motor`, `alternator_vehicle`, `clutch_actuator`, `gearshift_actuator`, `voltage_regulator`,
   `torque_converter`, `pto_tractor`). Internal sub-mechanisms (pistons/valvetrain inside `engine_piston`, gearsets
   inside `gearbox_powershift`, cells inside `battery_lithium`) live inside their family's state banks and are exposed
   in cutaway and overhaul views.
3. **Confirmed default architectures:** Following `docs/catalogue/coverage-machines.md`, the 150 hp farm tractor ships
   with the **18F/6R full powershift with wet power shuttle and no torque converter** (`gearbox_powershift`), with the
   hydro-mechanical power-split CVT (`gearbox_power_split`) supported as an interchangeable module swap.
4. **Implicit stability at 240 Hz:** No stiff shaft, clutch, electric machine, converter, manifold or RC branch is
   stepped with an explicit Euler force that rings at `Δt = 4.167 ms`. Every stiff coupling uses either `kn-physics`'s
   implicit `Drive` / `ExternalRow` active-set block or an exact zero-order-hold (ZOH) / linearly implicit update.

---

## 2. Unified coupling architecture

### 2.1 Coupling to the Featherstone tree (`kn-physics`)

**Physics hooks the machines need** (pre-validation 2026-12-12; for `consistency.md` §2, outside this file): none of
the three `ExternalRow` kinds exists yet. Their API needs a **bound settable from the current iterate** (the clutch cap
from the end-of-step slip), a **lash deadband with a side bit**, and a **zero-stiffness damper row**; and the core needs
a **6-DOF compliant (bushing) joint**. A driveline's rows also join every corner branch they reach into one exact block
(a pickup's grows to about 45 rows, a crane's to about 90): measure the block size per tree first; if it costs what the
`n³` scaling suggests, make the half-shafts the compliant rows they physically are and test block Gauss-Seidel against
the exact merged block with a stated tolerance.

Machines attach to `kn-physics` strictly through `kn-couple-machines` using existing or minimal physics-agnostic hooks
(matching [`terrain.md` §6.2](terrain.md#62-implicit-and-constraint-based-coupling-kn-couple-terrain) and
[`tyres-tracks-rail.md` §4.2](tyres-tracks-rail.md#42-unified-coupling-interface-kn-couple-traction)):

| Mechanism | `kn-physics` primitive | Stability & behaviour at 240 Hz |
| --- | --- | --- |
| Shaft segments (crank, input, output, prop, half-shaft, PTO, rotor) | `JointKind::Hinge` child link on casing body | Reduced-coordinate Featherstone DOF; reaction torque onto housing/mounts automatic; zero drift |
| Engaged gears, chains, belts, planetary Willis sets, open diffs | `CouplingDesc` (2- or 3-term ratio row) | Exact LDLᵀ active-set solve + zero-error tooth phase projection (`decisions.md` #2, `MECH-03`) |
| Engines, DC/AC/PM electric machines | `Drive::Torque { torque, damping }` (`kn-couple::Port`) | Implicit speed damping `c = −∂τ/∂ω ≥ 0` solved every substep (`decisions.md` #4); diagonal only, so an engine's `c` holds friction, pumping and speed-density slopes, never the governor (`machines-engines.md` §6.2) |
| Torque converters, viscous couplings, wet-clutch drag | Symmetric damper row between the two shafts (`ExternalRow::Compliant`, zero stiffness) + diagonal drive remainder + explicit stator torque | Torques balance exactly; per-joint drives left 22 N·m unbalanced in the prototype (`machines-drivetrain.md` §3.1) |
| Dry/wet clutches, synchro cones, LSDs, PTO/shaft brakes, engine stall hold | `ExternalRow::Bounded` (`ω_a − ω_b = 0`, `|λ| ≤ τ_cap h`), its bound settable from the current iterate | Exact stick-slip lock-up to `0.0 rad/s` in one step; zero chatter |
| U-joints, CV joints | `CouplingDesc` with a variable (Hooke) or unit ratio between leaf hinges, never loop joints | Keeps every driveline shaft exempt from step splitting (`machines-drivetrain.md` §1.1) |
| Overrunning freewheels, parking pawls, shaft backlash stops | `ExternalRow::Unilateral` (`ω_a − ω_b ≤ 0`), and a lash deadband with a side bit | Drives cleanly one way / cushions lash deadband without artificial springs |
| Compliant shafts, dual-mass flywheels | `Compliance` / `ExternalRow::Compliant` | Real torsional shuffle; stiff stub shafts rigid (an explicit 25,000 N·m/rad stub diverges) |
| 6-DOF engine mounts (`M-MOUNT`), cab mounts, suspension bushes | `JointKind::Bushing`, one tree joint; several placed mounts as one by `World::add_mounting`, each with its own stops (built: `docs/decisions.md` §126, §524) | Engine roll kick, cold-start shudder, shaking passed to the frame mount by mount (`World::mount_forces`) |
| Fuel burn & liquid tank slosh (`tank_liquid`) | `World::set_body_payload` (carried contents, as terrain's bucket soil and air-water's floodwater) + `World::apply_force` (modal slosh) | Live CoM shift & braking surge without rigid-body liquid particles |

### 2.2 Coupling to the networks (`kn-net-*`) and 240 Hz step schedule

Every 240 Hz simulation step executes in five strictly ordered, deterministic phases:

```text
Phase 1 [Parallel, Read-Only]    Read Featherstone shaft states (θ, ω) via World::joint_motion, body accelerations
                                 for tank slosh, fluid/thermal node states from kn-net, and wired controller commands.
Phase 2 [Parallel, Slot-Indexed] Step kn-engine (air/turbo/combustion/smoke), kn-electric-machine (FOC/AVR/sync),
                                 kn-drivetrain (clutches/converters/gearbox state/shafts), kn-storage (cells/BMS/slosh).
                                 Update network element parameters (EMF, slip admittance, fuel/oil/heat sources).
Phase 3 [Parallel by Component]  Solve kn-net (DC, AC phasor with COI ω_ref per island, fluid, pneumatic, thermal);
                                 extract implicit PortDrive lines via kn-couple + emit ExternalRow constraints.
Phase 4 [Parallel, Locked Order] Step kn-physics (Featherstone ABA + active-set LDLᵀ blocks + contacts + stress).
Phase 5 [Parallel, Slot-Indexed] Settle mean shaft rates into kn-net, commit element states (charge, RC voltages,
                                 flux decay, thermal energy, wear, DPF soot, tank levels), and publish read-only
                                 ExhaustState / AudioState / FlowViewState snapshots.
```

### 2.3 Bridge to the parts standard's ports (`docs/catalogue/connections.md`)

When the builder (or a lab/stress fixture) assembles parts, a load-time **graph compiler** lowers mated catalogue ports
directly into solver handles — zero runtime string lookups:
- `M-FLANGE` (SAE J617/J620, IEC 60072, SAE J744, SAE J704, `FL-1..10`) & `M-SPLINE` / `M-KEY` / `M-GEAR` / `M-BELT` /
  `M-CHAIN` → Featherstone shaft hinges, `CouplingDesc` rows, or `kn-drivetrain` clutch/shaft records (carrying port
  torque rating & misalignment wear limits).
- `M-MOUNT` → 6-DOF compliant engine/radiator/tank isolator joints carrying static/shock load ratings.
- `E-STUD` / `E-POST` / `E-PWR` / `E-MAINS` / `E-TERM` → `kn-net-dc` or `kn-net-ac` nodes with real contact resistance.
- `F-PORT` / `F-FIT` / `F-SPIGOT` / `F-AIR` / `F-GAS` → `kn-net-fluid` / `kn-net-heat` / gas-path edges (leaking or
  bursting at rated pressure).
- `E-CONN` (`S-PIN`, `D-CAN`, `D-485`) → sensor/actuator/bus links reading true solver states (crank tone ring, rail
  pressure, CT/VT ratio, BMS cell voltages, oil pressure) with real noise, bias and lag (§17.6a).

### 2.4 Outputs to exhaust smoke (§21.2a), sound (§22.1) and flow view (§14.4a)

At the end of Phase 5, `kn-couple-machines` writes lock-free, double-buffered telemetry structs consumed by rendering
and audio (never feeding back into simulation — preserving determinism):
- **Exhaust smoke (`§21.2a`):** `(ṁ_exh, T_exit, v_exit, Δp_pulse, ṁ_soot, ṁ_white, ṁ_oil)` per tailpipe and leak
  point, driving volumetric soot/white/blue plumes, rain-cap chatter, heat shimmer and manifold/turbo incandescence.
- **Sound synthesis (`§22.1`):** `(ω_crank, θ_crank, IMEP_k[16], p_max, λ, ω_tc, surge_amp, gear_mesh_power,
  clutch_slip_power, inverter_f_sw, motor_f_e, synchro_clash)` streamed to the 48 kHz audio synth.
- **Flow view & cutaway (`§14.4a`):** Per-shaft `(θ, ω, τ, P = τ ω)` for power-flow glow bands, per-cylinder piston/
  valve/combustion-flash phases, wet-clutch slip heat glow, battery pack cell-SoC & charge/discharge direction, and
  tank free-surface height + slosh tilt plane.

---

## 3. Two layers over one simulation (`PLAN.md` §24)

Both layers run the **exact same 240 Hz solver code and physical equations** — zero simplified "arcade physics" mode:

| Aspect | Default game layer (fun first) | Opt-in engineering layer (`Details` toggle) |
| --- | --- | --- |
| **Part selection** | Plain names & sizes ("6.7 L tractor diesel", "15 kW shop motor", "18F/6R powershift", "12 V truck battery") with auto-matched ratings and ready sub-assemblies | Full datasheet inputs: `B, S, r_c`, Chen–Flynn/map points; motor `P, V, f, η, cos φ, I_LRA/I_n`; generator `X″_d, X′_d, X_d, T′_d0`; battery `OCV(z)`, `R_0, R_1, C_1`, Peukert `k`; gearbox whole tooth counts |
| **Wiring & plumbing** | Auto-router sizes cables, hoses, fuses & drives automatically from connected load | Shows IEC 60364 volt drop, IEC 60287 ampacity margin, protection discrimination curves, live IEC 60617 / ISO 1219 schematics |
| **Diagnostics & warnings** | Plain-language hint with one-click fix ("Battery too weak for cold start — fit a larger 140 Ah battery?") | Live multimeter, clamp meter, oscilloscope, dyno/load-step test bench, CSV export, explain-mode equations, and stated-accuracy bounds (`validation.md` §5) |
| **First-hour rule** | New players complete the first hour without seeing an unrequested datasheet or unit table | Engineers & makers verify real builds (`MKR-01`–`MKR-05`) within stated tolerances |

---

## 4. Determinism rules (`PLAN.md` §17.4)

Every machines crate enforces strict cross-run and 1-vs-`N`-thread bit-identical determinism:
1. **Transcendentals:** Every `sin`, `cos`, `tan`, `exp`, `ln`, `pow`, `sqrt`, `tanh`, `atan2`, `min`, `max` routes
   through `kn_math::det` (`libm`) — never platform `f64::exp` / `f64::powf`.
2. **Container ordering:** Zero `HashMap` or `HashSet` iteration anywhere in simulation paths. All banks are dense
   `Vec`s indexed by monotonic `EngineId` / `MachineId` / `ClutchId` / `PackId` / `TankId`.
3. **Deterministic parallelism:** Rayon parallel loops operate over fixed-size chunks (e.g., 64 engines or 256 motors)
   writing exclusively to disjoint output slots; any reduction across machines (such as AC island COI frequency `ω_ref`
   or shared bus current sums) accumulates in ascending ID order after the parallel pass.
4. **No wall-clock or unseeded RNG:** Manufacturing cell variance and sensor noise come strictly from a seeded
   deterministic PRNG (`kn-math` SplitMix64 keyed by `(world_seed, part_id, step)`).
5. **Teleport & save-restore:** `World::teleport` clears tank slosh velocity history and impulse warm starts cleanly,
   but **never an engine's thermodynamic state**: a teleported running engine keeps running. Every bank struct is
   plain-data serialisable so save/load restores exact bit-identical trajectories (§17.6a). Saved and restored state
   includes (pre-validation 2026-12-12) the fuel-delay FIFO, the governor and AVR integrators, the clutch stick bits,
   each lash's side and twist, each cylinder's open/closed phase and burn state, and the starter solenoid's plunger.
6. **Event detection** on the committed crank angle, never the predicted one, so cylinder events are a function of
   state.

---

## 5. Monster scenes and budgets (`PLAN.md` §17.1a, §17.3)

Measured in release mode on the Apple M4 Mac mini (4 P + 6 E cores; the simulation has about 4.0 P-units in the game frame, under the background-load harness, `consistency.md` §3.1; 16 GB RAM, 60 fps = `16.7 ms` frame, 240 Hz = 4 steps/
frame). Aligned with §17.1a's **100× bar** (sim `≤ 8 ms/frame` at 1×, worst frame `≤ 16.7 ms` on fault/shift/start,
linear `8×/1×` scaling, and **peak process memory well under 6 GB** — target `≤ 1.5 GB` even at 8×!).

### 5.1 Scene definitions

| ID | Scene | Size at 1× | What it stress-tests |
| --- | --- | --- | --- |
| **M1** | **1,000 Engines + Drivelines Grid** (§17.1a 100× bar) | **1,000** turbocharged diesel & petrol engines (mixed I4/I6/V8/V12, full air path, VGT turbo, EGR, Chen–Flynn, smoke, DPF, cooling/oil heat) driving 1,000 clutches + stepped gearboxes + flywheels on test stands, taking staggered load steps | Parallel `kn-engine` + `kn-drivetrain` throughput, smoke/DPF telemetry, active-set clutch lock-up, turbo surge/lag without NaNs |
| **M2** | **10,000 Electric Motors Grid** (§17.1a 100× bar) | **10,000** electric machines across 100 AC/DC distribution zones (5,000 induction motors with DOL/star–delta/soft-start/VFD starts + 3,000 brushed DC series/PM motors + 2,000 PMSM/inverter drives) with 2-node thermal networks & protection | `kn-electric-machine` + component-parallel `kn-net-ac`/`kn-net-dc` throughput, zero hitch on massive DOL inrush & breaker trips |
| **M3** | **20 Paralleled 1,250 kVA Gensets + Blackout Sync** | **20** × 38.8 L V12 twin-turbo diesels + `generator_synchronous` + PMG AVRs + synchroscopes synchronising onto a 400 V / 11 kV bus, taking `0 → 60%` & `100 → 0%` ISO 8528-5 steps + bolted fault discrimination | Multi-generator COI `ω_ref`, rotor-angle swing stability, `P–f` / `Q–V` droop & isochronous sharing, out-of-phase guard, diesel soot puff |
| **M4** | **Heavy Machines & Tractor Fleet** | **10** × 150 hp farm tractors (18F/6R full powershift, independent 540/1000 PTO driving balers/mowers) + **10** × loaders/cranes/ADTs (torque converters, 16-speed compound & powershift boxes, diffs, sloshing fuel tanks) | Full end-to-end zero-magic driveline trees, under-load powershift & compound range shifts, PTO soft-start, torque converter heat |
| **M5** | **100 EV Packs + Cold-Crank & Tank Slosh Yard** | **100** × 96S cell-by-cell Li-ion packs (9,600 cells + BMS + cooling + regen trip) + **100** × 12 V lead-acid cold-crank rigs at `−18 °C` + **20** × 95 m³ rail tank wagons braking at 50% fill (baffled vs unbaffled) | Cell-level SoA battery stepping, KiBaM cold crank sag, thermal runaway arrest, high-mass slosh coupling stability |

### 5.2 Per-frame CPU and peak memory budgets (at 1× and 2×/4×/8× scaling)

Times are **per 60 fps frame** (4 fixed 240 Hz steps), reporting **Machines Core Only** (`kn-engine` + `kn-electric-machine`
+ `kn-drivetrain` + `kn-storage` + `kn-couple-machines`) and **Total Sim** (including `kn-physics` & `kn-net`).

| Scene | Machines Avg (1×) | Machines Worst (1×) | Total Sim Avg / Worst (1×) | Peak Process RAM (1× / 8×) | 2× (Machines) | 4× (Machines) | 8× (Machines) | Ratio `8×/1×` |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **M1 — 1,000 Engines + Drivelines** | **≤ 1.2 ms** | **≤ 2.2 ms** | ≤ 5.5 / 9.0 ms | ≤ 140 MB / ≤ 900 MB | ≤ 2.4 ms | ≤ 4.9 ms | ≤ 9.8 ms | ≤ 8.5× |
| **M2 — 10,000 Electric Motors** | **≤ 1.8 ms** | **≤ 3.5 ms** | ≤ 7.5 / 13.0 ms (`≤16.7` trip) | ≤ 260 MB / ≤ 1.8 GB | ≤ 3.6 ms | ≤ 7.4 ms | ≤ 15.0 ms | ≤ 8.5× |
| **M3 — 20 Paralleled Gensets** | **≤ 0.4 ms** | **≤ 0.9 ms** | ≤ 2.5 / 5.0 ms | ≤ 60 MB / ≤ 350 MB | ≤ 0.8 ms | ≤ 1.7 ms | ≤ 3.5 ms | ≤ 8.8× |
| **M4 — Heavy Machines & Tractors** | **≤ 0.8 ms** | **≤ 1.6 ms** | ≤ 5.0 / 8.5 ms | ≤ 110 MB / ≤ 750 MB | ≤ 1.6 ms | ≤ 3.3 ms | ≤ 6.7 ms | ≤ 8.5× |
| **M5 — 100 EV Packs + Cold-Crank + Slosh** | **≤ 0.5 ms** | **≤ 1.0 ms** | ≤ 3.0 / 5.5 ms | ≤ 80 MB / ≤ 500 MB | ≤ 1.0 ms | ≤ 2.1 ms | ≤ 4.3 ms | ≤ 8.6× |

**As built (decision §394, plan 1.19).** M4 runs on the ground (`kn_stress::machines::scenes::ground`: ten tractors
ploughing and ten loaders on one loam field, in 12 s passes) and M5's wagons on rails (`tanker`). On this shared
machine M4 measured 13.2 ms machines and 115.7 ms whole a frame, most of it the terrain's step taking the tyres' rut
commits; M5 23.5 ms machines with the 80 wheelsets' rail rows on top of its packs' 10.7 ms.

**Headroom check, corrected** (pre-validation 2026-12-12; `prevalidate-machines.md` §1). The first check counted each
model's arithmetic ("`1,000` engines × `~1.2 µs` + `1,000` clutches/boxes × `~0.4 µs`") and left out about 95 % of
the cost: each item's shaft links, driveline rows and the block they merge into, its ports, and its fuel, coolant, oil,
heat and gas networks. The estimates below price operation counts against the core's **measured** costs: free motion
0.78 µs (Spike R) to 1.7 µs (today's core) a link a substep; a port line 0.33 µs (decisions §20); a network element
0.18–0.40 µs a step with its Newton passes (scenes C and E); joint blocks scaling as `n³` from decisions §22; and wall
time as the work over `consistency.md` §3.1's one divisor, 4.0 P-units (it was written over 5.1 effective P-cores, the
idle bench of `kernels-and-fleets.md` §2.1). None is measured in
the real core.

| Item, CPU a 240 Hz step, one substep | Engine model | Shaft DOFs | Driveline rows and block | Ports | Engine networks | **Total** | **Slow networks at 60 Hz** |
| --- | --- | --- | --- | --- | --- | --- | --- |
| Pickup (14 DOFs, 18 rows) | 2–5 µs | 11–24 µs | 13–53 µs | 2 µs | 12–28 µs (69 elements) | **41–115 µs** | **35–101 µs** |
| 5-axle crane (30 DOFs, 36 rows) | 3–7 µs | 23–51 µs | 70–240 µs | 4 µs | 16–34 µs | **117–339 µs** | **109–321 µs** |
| Crawler excavator (10 DOFs) | 3–7 µs | 8–17 µs | 7–29 µs | 3 µs | 15–32 µs | **36–91 µs** | **28–74 µs** |
| 250 kVA genset (3 DOFs) | 3–6 µs | 2–5 µs | 1–3 µs | 1 µs | 12–27 µs | **20–46 µs** | **14–32 µs** |

An engine and its driveline is therefore **25–200× the first figure of 1.6 µs**, and the engine model is under 10 % of
it. Where it lands in the shared frame (`consistency.md` §3.1): shaft DOFs and rows in the physics row, engine networks
in the networks row, the models in the machines row (0.60 ms average).

**Scenes:** 20 machines at full detail (7 cranes, 7 excavators, 6 gensets) 1.0–2.9 ms wall; 100 pickups at full detail
3.6–10.1 ms; both 4.6–13.0 ms. With LOD (2 machines and 10 pickups at full detail; 6 machines and 30 pickups at LOD1,
60 Hz, pure MVEM, idle shafts locked; the rest at LOD2, a compiled map and a lumped driveline) **0.8–2.0 ms**, which is
the whole machines row or more. **The G1 frame's count of vehicles at full detail is `lod.md` §2's**, the single source
(`docs/decisions.md` §27): at most 4 pinned, then by priority, about 8–12 pickup-class or 5–10 machine-class in a dense
scene; this design's estimate (about 4 machines or 12 pickups from the machines row alone) sits at its low end, so the
machines' work-unit prices are a calibration item of the bench (`lod.md` §3.3). The table's budgets above are re-set from these estimates and then from the bench:
- **M1** (1,000 engines on stands, budget 1.2 ms): at 30–60 µs a full-detail engine and stand, **30–60 ms wall,
  25–50× over**. Redefine it as 1,000 engines at LOD1 (pure MVEM, networks on the slow clock, about 3–6 µs: 3.0–6.0 ms
  wall), or about 50 at full detail.
- **M2** (10,000 motors, budget 1.8 ms): a shaft hinge (0.8–1.7 µs), a port (0.33 µs), an AC element (0.2–0.4 µs) and
  its equations (~0.3 µs) are about 2–3 µs a motor a step: **20–30 ms wall, about 11–17× over**, unless stand-mounted
  motors that nothing touches run as lone single-hinge bodies in the packed solver. Test that before keeping M2's size.
- **M3** (20 paralleled 1,250 kVA sets, budget 0.4 ms): 20–46 µs a set, **0.4–0.9 ms wall**: borderline, feasible.
- **M4** (10 tractors and 10 heavy machines, budget 0.8 ms): **about 1.9–3.8 ms wall, 2–5× over** at full detail.
- **M5** (100 EV packs, cold-crank rigs, slosh): cell arithmetic is cheap (9,600 cells at about 30 ns); the packs' DC
  networks and BMS ports dominate. Probably within 2× of its budget; not prototyped.

**Three levers on the hidden network cost**, all exact or near-exact: keep the engine's gas path inside `kn-engine` as
a compiled fixed-topology MVEM (`machines-engines.md` §1), not a general `kn-net` gas network; step coolant, oil and
heat on a 60 Hz or slower clock (`kernels-and-fleets.md` F4; their time constants are seconds); and skip a fuel network
at a verified fixed point (F1).

---

## 6. Crate boundaries and `--lab machines`

### 6.1 Additions to `crates/kn-guard/layers.txt`

Following plan §19.2 and `docs/decisions.md` #9 (strict acyclic ranks, parallel sibling crates, zero Bevy outside
`game`/`app`), machines form a Layer-2 group `machines` independent of `physics` and `networks`, meeting them strictly
in `group couple`:

```text
# Additions to crates/kn-guard/layers.txt (alongside group terrain and group traction)
group machines uses foundation
# couple, stress, game, app and tool: one set of group lines for every design, in consistency.md §1.2

# crate                GROUP      RANK
kn-engine              machines   12
kn-electric-machine    machines   12
kn-drivetrain          machines   12
kn-storage             machines   12
kn-couple-machines     couple     21
kn-lab-machines        game       32
```

*Layering advantage:* All four domain crates share rank 12 and depend **only** on `foundation` (`kn-units`, `kn-math`) —
editing diesel smoke or battery ageing never rebuilds `kn-physics`, `kn-net-*`, or any sibling machines crate! Thin
`Element<f64>`/`Element<Complex>` adapters for new electric machines and batteries live in `kn-net-dc` / `kn-net-ac`
(consuming pure math either via shared `foundation`-free helpers or an opt-in rank-11 `kn-net-machine-math` split if
`kn-net-*` needs shared formulas — see Open Question 2).

| Crate | Purpose | Feature folders (all files ≤ 800 lines) |
| --- | --- | --- |
| `kn-engine` | MVEM air/turbo/EGR/intercooler, fuel/governor, event-resolved per-cylinder cycle and its crank-angle kernel, combustion/knock/Woschni, Chen–Flynn friction, smoke & DPF/SCR | `air/`, `turbo/`, `fuel/`, `combustion/`, `friction/`, `crank/`, `exhaust/`, `governor/` |
| `kn-electric-machine` | Series/shunt/PM DC, claw-pole alternator, Steinmetz + sequence induction, multi-reactance sync gen + AVR + synchroscope, `d–q` PMSM + MTPA/FW inverter, IEC 60034 thermal | `dc/`, `induction/`, `synchronous/`, `avr/`, `pmsm/`, `thermal/` |
| `kn-drivetrain` | Active-set clutches, Kotwicki torque converters, 4 stepped gearbox families + CVT/power-split, torsional shafts & U-joints, diffs/transfer cases, PTOs | `clutch/`, `converter/`, `gearbox/`, `shaft/`, `diff/`, `pto/` |
| `kn-storage` | 2-RC Thevenin cells, KiBaM lead-acid, Li-ion ageing/BMS/runaway, EDLC supercaps, NASA SP-106 baffled tank slosh & time-skip chemistry | `cell/`, `lead_acid/`, `lithium/`, `bms/`, `supercap/`, `tank/` |
| `kn-couple-machines` | Bridges `kn-physics`, `kn-net-core` and `group machines`: 5-phase step, shaft `Drive`/active-set rows, network port sync, telemetry snapshots | `engine_link/`, `electric_link/`, `drivetrain_link/`, `storage_link/`, `step/` |
| `kn-lab-machines` | Bevy `--lab machines` interactive benches, cutaway/flow/smoke overlays, live dyno/synchroscope/BMS HUD, F3 budget panel | `benches/`, `hud/`, `overlay/`, `sim/` |

### 6.2 `--lab machines` for the agent player

`kinetic --lab machines` provides six interactive benches (keys `1`–`6`, `[`/`]` scale, `R` reset, `V` cycles
PBR / cutaway / flow-view / thermal overlays, `P` triggers faults, `F3` performance & budget panel, hover point-and-read):
1. **Bench 1 — Engine Dyno, Cold Start & Exhaust Smoke:** 4.5 L & 6.7 L turbodiesels + 4.0 L V8 petrol on eddy-current
   dyno; step load `0 → 100%` to inspect turbo spool lag, black smoke puff & DPF trapping, `-20 °C` cold-start cranking
   with/without glow plugs, octane knock sweep, mount rocking and 1st-law Sankey energy bar (`MECH-05`).
2. **Bench 2 — Synchronising Genset Farm:** Two 250 kVA + one 1,250 kVA diesel gensets with live synchroscope, sync-check
   relay (25), droop/isochronous toggle, ISO 8528-5 block-load switches and shunt vs PMG fault survival (`MECH-06`,
   `AC-08`, `AC-09`).
3. **Bench 3 — Industrial Motor Starter & EV Traction Rig:** 15 kW induction motor toggleable across DOL / star–delta /
   soft starter / VFD + single-phase fault (`AC-04`–`AC-07`), beside a 120 kW interior-PM e-axle sweeping MTPA → field
   weakening → regen with battery-disconnect OV trip (`EM-05`).
4. **Bench 4 — Driveline, Gearboxes & Tractor PTO Bench:** Side-by-side manual synchromesh, 10-speed planetary auto,
   16-speed compound truck box (air gauge + neutral interlock), and 18F/6R farm tractor powershift driving a 540 rpm
   PTO baler with soft-start, shear bolt and split-`μ` differential comparison (`DT-01`–`DT-07`).
5. **Bench 5 — Battery Cell Lab, Cold Crank & Sloshing Tank Wagon:** 96S Li-ion pack with injectable weak cell, passive
   balancing & fire-barrier runaway test; 12 V lead-acid `−18 °C` Peukert/crank rig (`DC-06`/`DC-07`); half-full 95 m³
   rail tank wagon braking with 0 vs 3 baffles (`ST-01`–`ST-06`).
6. **Bench 6 — Monster Stress Preview (M1–M5):** Live selector across M1–M5 at `1×–8×` with green/red F3 budget lines,
   live RAM readout and 1-vs-10-thread determinism hash check.

---

## 7. Master validation suite summary

All 38 machines validation cases compare directly against closed-form equations, international standards or permissive
offline tools (`ngspice`, MSL 4.x + Rumoca/SciPy — zero golden traces, `CLAUDE.md` R7):

- **Tied directly to `docs/design/validation.md` (14 cases):** `MECH-03`, `MECH-05`, `MECH-06`, `MECH-07`, `DC-06`,
  `DC-07`, `DC-08`, `AC-04`, `AC-05`, `AC-06`, `AC-07`, `AC-08`, `AC-09`, `THM-04` (plus maker gates `MKR-01`,
  `MKR-03`, `MKR-05` in Phase 3).
- **New machines-core CI cases (24 cases):**
  - Engines (`ENG-01`–`ENG-06`): [`machines-engines.md` §7.1](machines-engines.md#71-validation-cases-tied-into-docsdesignvalidationmd)
  - Electric machines (`EM-01`–`EM-05`): [`machines-electric.md` §8.1](machines-electric.md#81-validation-cases-tied-into-docsdesignvalidationmd)
  - Drivetrain (`DT-01`–`DT-07`): [`machines-drivetrain.md` §6.2](machines-drivetrain.md#62-validation-cases-tied-into-docsdesignvalidationmd)
  - Batteries & storage (`ST-01`–`ST-06`): [`machines-storage.md` §6.2](machines-storage.md#62-validation-cases-tied-into-docsdesignvalidationmd)

---

## 8. Phased implementation plan (Phase 1e)

| Sub-phase | Crates & scope | Exit criteria |
| --- | --- | --- |
| **1e.1: Storage & DC upgrades** | `kn-storage` (2-RC Thevenin, KiBaM lead-acid, Li-ion BMS/runaway, supercaps, NASA SP-106 tank slosh) + `kn-net-dc` ZOH RL / series-shunt DC / alternator | `DC-06..08`, `ST-01..06`, `EM-01` passing; M5 within budget; 1-vs-10-thread hash identical |
| **1e.2: AC machines & drives** | `kn-electric-machine` + `kn-net-ac` (Steinmetz + sequence induction, DOL/star–delta/soft-start/VFD, multi-reactance sync gen + COI `ω_ref` + AVR + synchroscope, PMSM + FOC inverter, IEC 60034 thermal) | `AC-04..09`, `THM-04`, `EM-02..05` passing; M2 (10,000 motors) & M3 (20 gensets) within budget |
| **1e.3: Drivetrain core** | `kn-drivetrain` (active-set clutches, Kotwicki converters, 4 gearbox families incl. 18F/6R tractor powershift, CVT/power-split, torsional shafts/U-joints, diffs, PTOs) on the `ExternalRow::Bounded`/`Unilateral` hooks already in `kn-constraint` (landed at the start of Phase 1c, [`consistency.md`](consistency.md) §2) | `MECH-03`, `MECH-07`, `DT-01..07` passing; zero clutch chatter at 240 Hz |
| **1e.4: Combustion engines** | `kn-engine` (MVEM air/turbo/EGR/intercooler, fuel/governor, event-resolved per-cylinder cycle and its crank-angle kernel, combustion/knock/Woschni, Chen–Flynn, smoke & DPF/SCR, cooling/oil coupling, mounts) | `MECH-05`, `MECH-06`, `ENG-01..06` passing; M1 (1,000 engines) within budget |
| **1e.5: Integration, Lab & Stress Gate** | `kn-couple-machines`, `kn-lab-machines` (`--lab machines` Benches 1–6), `kn-stress` M1–M5 (1×–8×), fuzzer + 4-hour soak | All 38 CI/Gate cases green; M1–M5 budgets & `< 6 GB` RAM met; agent player plays `--lab machines` clean with zero open issues |

---

## 9. Technical risks and questions (decided)

### 9.1 Technical risks

1. **Multi-generator AC island stability under violent out-of-phase closing (`M3`):** Closing two 1,250 kVA gensets
   `150°` out of phase produces large instantaneous torque reversals (`~6–10×` rated). *Mitigation:* Include exact
   linearised synchronising damping `D_amort` + angle stiffness in `Drive::Torque` and cap shaft torque at the real
   flexible-coupling / breaker trip threshold so the physics reflects hardware failure rather than numerical blow-up.
2. **Stiff torsional shafts vs substep splitting:** Short steel stub shafts have `f_n > 200 Hz`, which would trigger
   substep splitting if left as explicit torsional springs. *Mitigation:* Fold sub-threshold rigid segments into exact
   `CouplingDesc` constraints with static twist readout (`machines-drivetrain.md` §5.1); reserve explicit torsional DOFs
   for genuinely compliant shafts (`f_n ≤ 23 Hz`: dual-mass flywheels, elastomeric couplings, long half-shafts/prop
   shafts).
3. **10,000-motor AC network Newton count on simultaneous DOL start (`M2`):** Stamping 10,000 motors into a single
   monolithic AC island would exceed the `1.8 ms` budget. *Mitigation:* Rely on `kn-net`'s existing component-parallel
   solve (`decisions.md` #16) across realistic feeders/transformers, plus keeping induction motor admittances linear in
   `V` at fixed slip `s` so each AC step converges in **1 linear solve** (zero Newton iterations!).

### 9.2 Open questions (all decided)

**Answered by the owner on 2026-12-11: see `docs/PLAN.md` §25.** Where §25 is silent, the recommendation below stands.

Questions 1, 2, 3 and 5 are engineering choices and are taken as recommended: (1) `ExternalRow` lands once in the
physics core as the shared seam for brakes, stiction, clutches, synchros, limited-slip differentials and freewheels,
before tyres and machines are built; (2) nonlinear devices (inverter-fed motors, cell-by-cell packs) hand the networks
a per-step Norton equivalent (the one `NortonEquivalent` struct in `kn-net-core`, shared with `kn-lod-net`, `consistency.md` §2) through `kn-couple-machines`, while linear machines stay as elements inside `kn-net-*`;
(3) the gas turbine waits for Phase 7 B (catalogue priority B) with its extension slot kept in `kn-engine`; (5) the single-phase
capacitor-start and capacitor-run motor joins `kn-electric-machine` in Phase 1e. Question 4 (how catastrophic failures
behave in the plain game layer) is answered by the owner in `PLAN.md` §25: real by default with clear warnings, at real
rates. The original questions follow for the record.


1. **Shared `ExternalRow` extension to `kn-physics` / `kn-constraint`:** Both [`tyres-tracks-rail.md`](tyres-tracks-rail.md)
   (brakes, tyre/track/rail stiction) and `machines-drivetrain.md` (dry/wet clutches, synchros, LSDs, freewheels, engine
   stall hold) depend on the exact same `ExternalRow::{Bounded, Unilateral, Compliant}` hook into `kn-constraint`'s
   existing symmetric LDLᵀ active-set block solver. Confirm designing and landing `ExternalRow` once as a shared
   `kn-physics` / `kn-constraint` seam before Phase 1d/1e so traction and machines never invent divergent constraint
   paths. *(Recommended: Yes — single shared API.)*
2. **Crate placement for network-side electric/battery math (`kn-guard/layers.txt`):** Because `group networks`
   (`kn-net-dc`, `kn-net-ac`, rank 12) cannot depend on `group machines` (rank 12), should pure single-element
   electrochemical & electromagnetic math live in small rank-11 helper crates under `networks` (or `foundation`), OR
   should `kn-net-dc`/`kn-net-ac` remain lean generic elements driven by per-step Norton equivalents `(E_eq, G_eq)` /
   `(I_src, Y_abc)` computed by `kn-electric-machine` & `kn-storage` and pushed in Phase 2 by `kn-couple-machines`?
   *(Recommended: Push Norton equivalents from `kn-couple-machines` for complex nonlinear machines like PMSM inverters
   and cell-by-cell BMS packs — zero layer coupling, fastest builds — while keeping simple linear/Steinmetz/generator
   elements directly in `kn-net-dc`/`kn-net-ac`.)*
3. **Gas turbines (`gas_turbine`, `docs/catalogue/engines.md`) timing:** `engines.md` places `gas_turbine` in Phase 7 B (catalogue priority B)
   (players' aircraft/helicopters; none of the planned Phase 3–5 ready-builts use one). Confirm deferring the Brayton-
   cycle spool/surge model out of Phase 1e (`kn-engine` keeps a clean trait/slot extension point so `gas_turbine` drops
   in cleanly later without touching `kn-couple-machines`). *(Recommended: Yes — defer to Phase 7 B (catalogue priority B).)*
4. **Diesel runaway & thermal runaway damage destructiveness defaults:** In the default plain-language game layer
   (§24), should catastrophic failures (diesel runaway on failed turbo oil seal, Li-ion thermal runaway fire spreading
   through a vehicle, hydro-lock bending rods) remain fully active by default with clear warning cues, or have a
   soft-failure workshop toggle for casual builders? *(Recommended: Active by default per PLAN §12.3 "Real by default",
   with clear early warning indicators and quick workshop repair.)*
5. **Single-phase induction motors (`motor_induction` capacitor-start/run; capacitor-start built, `docs/decisions.md` §593):** For maker workshop machines (`MKR-02`,
   `MKR-04` 230 V compressors/saws), should Phase 1e implement full revolving-field double-cage single-phase capacitor
   induction motor physics alongside three-phase Steinmetz, or model single-phase workshop motors initially via a
   calibrated equivalent torque-slip + starting-capacitor relay curve? *(Recommended: Calibrated revolving-field
   single-phase equivalent circuit in `kn-electric-machine` — only ~80 lines on top of the positive/negative-sequence
   machinery already built for three-phase single-phasing!)*

---

## 10. References

Domain-specific references are listed in [`machines-engines.md` §8](machines-engines.md#8-references),
[`machines-electric.md` §9](machines-electric.md#9-references),
[`machines-drivetrain.md` §7](machines-drivetrain.md#7-references) and
[`machines-storage.md` §7](machines-storage.md#7-references). Cross-cutting solver and standards references:

- Catto, E. (2024). *Solver2D* (the soft step solver). Blog post, box2d.org, February 2024.
- Featherstone, R. (2008). *Rigid Body Dynamics Algorithms*. Springer. ISBN `978-0-387-74314-1`.
- Ho, C.-W., Ruehli, A. E., & Brennan, P. A. (1975). The modified nodal approach to network analysis. *IEEE Trans. Circuits Syst.* 22(6), 504–509.
- IEC 60617 / ISO 1219-1. *Graphical symbols for diagrams (electrical) / Fluid power systems and components*.
- Nagel, L. W. (1975). *SPICE2: A Computer Program to Simulate Semiconductor Circuits*. Memorandum ERL-M520, UC Berkeley.

---

## Pre-validation (2026-12-12)

Applied from `docs/research/prevalidate-machines.md` (§6.4, corrections 15–18 and 20). Costs are that report's
estimates priced against the core's measured link, row, port and element costs; none is measured in the real core.
- §2.1: the hooks the machines need (iterate-dependent bound, lash deadband with side bit, zero-stiffness damper row,
  a 6-DOF bushing joint) and the driveline block-merge risk; the converter as a damper row; U-joints as ratio rows
  (corrections 15, 16; their entry in `consistency.md` §2 is outside this scope).
- §4: saved state listed; `teleport` keeps an engine's thermodynamic state; event detection on the committed angle
  (correction 20).
- §5.2: the headroom check replaced with whole-item costs; M1 20–40×, M2 about 10× and M4 2–4× over at full detail; M3
  borderline (correction 17); the three network levers, including the compiled gas path and slow clocks
  (correction 18).
- Correction 19 (`lod-systems.md` §2.1, LOD1's real saving) and correction 8's `validation.md` side are outside this
  scope.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md`, `docs/decisions.md` §27): wall figures
restated on the one divisor, 4.0 P-units (C2); the full-detail count cited from `lod.md` (C4); the crate tables name
the event-resolved per-cylinder cycle (S4); Q4 answered by `PLAN.md` §25; the scene header names the 4.0 P-units (S10);
the report cited at `docs/research/` (N1).
