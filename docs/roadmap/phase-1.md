# Roadmap, Phase 1: the simulation core

Part of [the build roadmap](../roadmap.md). Read its "How to read a step" and "Done, for every step" first: they apply
to each step below and are not repeated.

**The order is the plan's** (`PLAN.md` §17.7, `consistency.md` §4.5): the physics and networks gate, then terrain (1c),
tyres, tracks and rail (1d), machines (1e), air and water (1f), damage and wear (1g), weather (1h), the person's body
(1i) and level of detail (1j), then the whole gate once more. One implementation agent works at a time (`PLAN.md`
§13.1). Phase 1 ends when every scene of every design meets its budget, every issue is closed and every lab is played
clean.

**Where it stands (2026-12-11, `decisions.md` §18):** Phase 0, 1a and 1b are built, and four gate rounds have run. Only
scene H meets its budget. The physics scenes are far off (A 20 ms asleep and 176 ms at ×2 against 1 ms; the fleet
4.7 s and the 100 pickups 330 ms against 6 ms; F 5 s against 8 ms; G 30 ms against 6; I 186 ms against 8). The network
scenes are close (C 1.21 ms against 0.5; D 1.05 against 1; E 0.42 against 0.3). Open issues: #33–#40 and #57 (budgets),
#43 and #44 (chains), #45 and #46 (network convergence), #48 (a rope over a sheave).

Phase 1 total: **about 109–222 agent-days** (3.5 to 7 months at the current pace). The swing is almost all in step 1.01.

**Where it stands** (2026-12-22, read against the code). Every validation case that a step's "Done when" names is in a test, but for four that are times: LOD-06, LOD-12, WTH-20 and TR-08.
Every lab, bench and scene is built, and more besides (`decisions.md` §523 on). What is left:

- **Speed, the last phase:** 1.01, 1.03, the budgets of every step with scenes, those four cases, and the terrain lab's displacement atlas.
- **Long runs:** the four-hour soaks of F, T6, the machines, AW6, DW6, W5, P5 and L5, which want the speed first. 1.02's two hours of fuzzing are run (2026-12-23: 1,057 random
  chains, piles, circuits and coupled worlds on the real ranges, none failed).
- **The owner's Mac:** `just flicker` and the gate's own run. **The owner:** checkpoint CP-3.
- **The quality gate** (owner, 2026-12-24): steps 1.45 to 1.47, at the end of this page. Phase 1 is not left until 1.47 passes.

---

## The physics and networks gate (rounds 5 onward)

### 1.01 Physics throughput

- **Builds:** in `kn-constraint`, `kn-articulation`, `kn-physics`: islands' rows solved in parallel, then trees coloured
  inside an island; wide-lane contacts; the weld frame checked at 60 Hz if the owner allows it (`decisions.md` §18,
  question 2); a nested-dissection ordering for plate-like frames in `kn-sparse`.
- **Spikes first** (see the master's spikes table): **SP-1**, a feasibility bench that runs scene A's topology on a
  permissively licensed reference multibody library, measurement only, nothing copied; **SP-2**, island-parallel rows
  on the B fleet, measured before the rest is built.
- **Implements:** `PLAN.md` §17.1–17.5; `decisions.md` §12–§18 levers 1, 5 and 6.
- **Done when:** A, B (fleet and pickups), F, G and I meet `PLAN.md` §17.3 at ×1 (or the scope the owner sets at
  checkpoint CP-1), grow at most linearly to ×8, and #33, #34, #35, #39, #40 and #57 are closed.
- **Size:** XL, **10–30 agent-days**. Research, not construction: the fleet is about 800 times its budget, and island
  parallelism alone gives at most about 8 times on ten cores. Scene A is two tiers since 2026-12-12 (`PLAN.md` §17.3):
  A, about 250 dynamic bodies at ≤ 2 ms a frame, and A-monster, about 1,000 at ≤ 5 ms, about 1.25 µs per body per
  step, all included. The spikes measured 0.359 ms a step for 250 bodies and 1.22 ms for 994, physics alone
  (`docs/research/spikes/a250-RESULTS.md`, `a1000-RESULTS.md`); the earlier 0.25 ms a step for 1,000 bodies is retired.
- **Owner can try:** `--lab stress`, scenes 1–9, the panel's lines going green.

### 1.02 Solver correctness

- **Builds:** #48, a rope over a sheave: a contact's held force (`λ/h − m Δv/h`), then post-stabilisation in the tree's
  geometric-stiffness metric, or a rope-on-sheave model of its own (Servin, Lacoursière, Nordfelth and Bodin, 2011),
  time-boxed as **SP-3**; #43, an impulse bound for near-locked rows and welded links' self-contacts; #44, the last
  non-finite poses.
- **Implements:** `decisions.md` §17–§19.
- **Done when:** the `#48` test passes un-ignored at 1, 4 and 16 substeps with a 5 t load; the fuzzer's chain, pile,
  circuit and coupled cases run two hours on the real ranges (`decisions.md` §19) with no failure; #43, #44 closed.
- **Size:** L, **4–10 agent-days**. #48 has already beaten four approaches. Every crane, winch and excavator in
  Phase 5 hangs on it.
- **Owner can try:** `--lab physics`: a rope over a bar holding a 5 t block; chains that settle.

### 1.03 Networks to budget and convergence

- **Builds:** in `kn-net-core`, `kn-net-fluid`, `kn-net-dc`, `kn-net-ac`: fewer stamps a step, the hose Newton
  warm-started from its last Reynolds number, the stamp's flows reused for the residual; #45 (random DC circuits) and
  #46 (a coupled pump and cylinder) reduced to tests and fixed; the ×100 tier (C at 2×, E at 16×, the 8,300-cable AC
  grid) in `just stress` (`PLAN.md` §17.1a).
- **Done when:** C ≤ 0.5 ms, D ≤ 1 ms, E ≤ 0.3 ms a network step, no frame over 16.7 ms on a switch, a blown fuse or a
  trip; the ×100 tier within 8 ms; #36, #37, #38, #45, #46 closed.
- **Size:** M, **2–5 agent-days** (C is 2.4 times its budget; D and E are close).
- **Owner can try:** `--lab networks` and the stress lab's scenes 3–5.

### 1.04 Validation of the built core

- **Builds:** the remaining Phase 1a/1b cases of `validation.md` §6.1 (45 CI and 7 gate cases, 18 passing today): DC,
  AC (except AC-04 to AC-09, which come with the AC machines in 1.16), hydraulics including HYD-07 load sensing, the gas
  domain's PNE-01 to PNE-06 (condensation, air-brake timing), thermal, MECH-01 to MECH-04; AC-11 discrimination;
  `tools/validate/` exporting cases to ngspice and to the Modelica Standard Library with Rumoca and SciPy
  (`validation.md` §3; all permissive).
- **Implements:** `validation.md` §2, §3, §6.1; `PLAN.md` §23.4, §24.1.
- **Done when:** every case listed green; the reference-tool comparison within each stated tolerance.
- **Size:** M, **3–5 agent-days**. Pneumatic cases may expose gaps in the gas domain.
- **Owner can try:** nothing new on screen; the report lists each case and its reference.

### 1.05 Closing the gate

- **Builds:** the 4-hour soak of F, determinism at 1 and 10 threads on every scene and scale, the agent player's play
  of the stress lab at ×1 and ×2.
- **Done when:** `PLAN.md` §17.4 holds; zero issues open with the `stress gate` label; checkpoint **CP-1** recorded.
- **Size:** S, **1–2 agent-days**.
- **Owner can try:** the stress lab, all scenes, at any scale.

---

## 1c. Terrain (`terrain.md`)

### 1.06 [1c.0] The core's hooks and machinery

- **Builds:**
  - `ExternalRow { Bounded, Unilateral, Compliant, Crush }` in `kn-constraint`; `BodyDamping`, `set_body_payload` and
    `set_added_inertia` / `AddedInertia` in `kn-physics` (`consistency.md` §2: every physics hook lands here, because
    terrain needs them first);
  - **`kn-limits`** (foundation 1): `kn_physics::limits` moves into it, re-exported, so the person crates (1i) and the
    families (2a) can use it without depending on physics (`consistency.md` §1.1, §1.4);
  - **full-state save and restore** of the physics world and the networks (`PLAN.md` §17.6 point 9), with a
    bit-identical round-trip test; every later domain adds its state to it, and every later gate checks it;
  - **the `kn-couple-lod` schedule skeleton** (couple 22): the one 240 Hz step driver that runs the domain couples in
    their fixed order (`consistency.md` §1.3); the level-of-detail parts join it in 1j;
  - `layers.txt` rewritten to `consistency.md` §1.2's group lines; `kn-stress` moves to rank 27 (done here, since it
    uses the step driver at 22: `decisions.md` §127);
  - flow-view step **F-core**: `throughput()` and `dissipated()` counters in `kn-net-core` elements (`flow-view.md` §8),
    only if it costs nothing measurable (it did not: moved into F1, `decisions.md` §128).
- **Status:** done (`decisions.md` §117, §120, §121, §123, §124, §126, §127, §128).
- **Done when:** a test per hook (a bounded row slips at its bound; a payload moves the centre of mass; added inertia
  passes the heavy-added-mass stability test); save and restore bit-identical on every stress scene; the stress scenes'
  times and hashes unchanged; the counters equal `Σ flow Δt` to 1e-12 over an hour.
- **Size:** M, **2–4 agent-days**.
- **Owner can try:** nothing new; the stress lab is unchanged, which is the point.

### 1.07 [1c.1] Soil

- **Builds:** `kn-terrain-soil`: soil kinds, the exact 625 µg ledger, Bekker–Reece sinkage with unloading hysteresis,
  Janosi–Hanamoto and Wong shear, moisture, frost and compaction, Terzaghi bearing, Culmann stability.
- **Implements:** `terrain.md` §3. **Done when:** `terrain.md` §8's soil cases green (Wong 2008 tables).
- **Size:** M, **1–3 agent-days**. **Owner can try:** nothing on screen yet.
- **Status:** done for every case with published data (`decisions.md` §129); the per-soil numbers with no open
  source yet (unloading slopes, moisture rows for the other kinds) wait in issue #109; frozen strength is Sayles's (§721).

### 1.08 [1c.2] The terrain world

- **Builds:** `kn-terrain-world` and the `kn-terrain` facade: macro tiles, 4 m fine patches at 0.125 m, loose blocks,
  the Morton directory, parallel Jacobi relaxation and Culmann caving with halos, ballistic soil parcels, zstd region
  deltas, macro delta baking, the five-phase deterministic step and the 1 Hz moisture and frost tick.
- **Implements:** `terrain.md` §2, §4.3, §6.5. **Done when:** relaxation conserves the ledger exactly; a region saves
  and reloads bit-identically; 1 and 10 threads agree.
- **Size:** M, **2–4 agent-days**. **Owner can try:** nothing on screen yet.
- **Status:** done (`decisions.md` §130): the ledger stays exact, saves restore exactly, and 1 and 10 threads agree;
  the weather soaks, drains, dries, freezes and thaws each cell's topsoil, and every contact and tool reads the soil
  by it (§721).

### 1.09 [1c.3] Contact patches and tools

- **Builds:** `kn-terrain-contact` (`PatchQuery`, `PatchSample` with `surface_temp` and `deck_velocity`, `PatchCommit`;
  multi-pass, Lyasko slip-sinkage, bulldozing) and `kn-terrain-tool` (Reece–McKyes cutting, Godwin–Spoor, the bucket
  with ISO 7451 and Beverloo discharge, blade, ripper, plough).
- **Implements:** `terrain.md` §4, §5. **Done when:** `terrain.md` §8's tool and contact cases green.
- **Size:** M, **2–4 agent-days**. **Owner can try:** nothing on screen yet.
- **Status:** done for what has public numbers (`decisions.md` §131): §8 tests 6, 11, 14 and 15 pass against closed
  forms, and the contact laws, blade and plough against hand calculations. The plough draws 0.75 of ASABE D497
  in loam at 9 km/h (`decisions.md` §1268) and is not tuned up; Godwin–Spoor's lower zone and the measured halves of tests 5, 7, 8, 9 and 10 wait
  for their data in issue #109.

### 1.10 [1c.4] Coupling, the terrain lab and scenes T1–T6

- **Builds:** `kn-couple-terrain` (tool, ground and rigid height-field rows, payload updates, sorted commits; it
  composes `PatchSample.water_depth`, with zeros for the road film and open water until 1f and 1h supply them);
  `kn-lab-terrain` (benches 1–6, a GPU displacement atlas for dirty patches in the lab only); scenes T1–T6 in `kn-stress`.
- **A seam to know:** machines (1e) and tyres (1d) do not exist yet. T1 and T6's excavators, dozers and tractors are
  rigs built in code with ideal drives, as scene A's crane is; T2 runs on the lab's rigid Bekker test wheel. T2 is
  re-run with brush tyres in 1.14 (scene C1), T1 and T6 with real engines in 1.19 (T1-digger and T6-engines).
- **Implements:** `terrain.md` §6, §7, §9. **Done when:** T1–T6 within `terrain.md` §7.2 at ×1 and linear to ×8; the
  ledger's error exactly zero; save and restore and 1-versus-10 hashes identical; 4-hour T6 soak; lab played clean.
- **Size:** L, **4–8 agent-days**. T2 and T6's "total simulation" rows depend on 1.01: 100 vehicles in mud cost what
  100 pickups cost today plus the soil.
- **Owner can try:** `--lab terrain`: dig a trench with the excavator rig, push a pile with the dozer, drive the test
  wheel through mud, sand and snow and see the ruts, watch a wet clay bank cave.

---

## 1d. Tyres, tracks and rail (`tyres-tracks-rail.md`, `tyres.md`, `tracks.md`, `rail.md`)

### 1.11 [1d.1] Tyres

- **Builds:** `kn-tyre`: the anisotropic brush model with combined slip and relaxation, the gas spring, the three-node
  thermal network, wear and hydroplaning, multi-sample enveloping (kerbs, steps), soft ground through the terrain seam,
  sizes generated from ETRTO, ISO and TRA designations.
- **Done when:** `tyres.md` §7 cases green. **Size:** M, **2–4 agent-days**. **Owner can try:** nothing new yet.

### 1.12 [1d.2] Tracks

- **Builds:** `kn-track`: sprocket, idler, rollers, grease adjuster and recoil spring, NTVPM ground pressure, per-shoe
  grouser shear, skid steering, de-tracking, rubber tracks.
- **Done when:** `tracks.md` §8 cases green. **Size:** M, **2–3 agent-days**. **Owner can try:** nothing new yet.

### 1.13 [1d.3] Rail and the alignment primitives

- **Builds:** **`kn-align`** (foundation 3; built here because `kn-rail-network` is its first user, and `kn-world-road`
  shares it in Phase 3); `kn-rail-network` (graph, arc-length splines, turnouts, check rails); `kn-rail` (contact
  lookup table, Hertz, Polach creep, adhesion and sanding, wheel flats, Nadal derailment, screw couplings with buffers
  and AAR knuckles with draft gear).
- **Done when:** `rail.md` §8 cases green. **Size:** M, **2–4 agent-days**. **Owner can try:** nothing new yet.

### 1.14 [1d.4] Coupling, the traction lab and scenes C1–C4

- **Builds:** `kn-couple-traction` (brakes through zero speed, stiction handoff, standstill without creep, rows and
  implicit damping from the exact Jacobians, brake heat into `kn-net-heat`, the brake pipe in `kn-net-fluid`);
  `kn-lab-traction`; scenes C1–C4; T2 re-run with brush tyres.
- **Implements:** `tyres-tracks-rail.md` §3–§8. **Done when:** C1–C4 within §6.2; the published handling, braking and
  agricultural benchmarks of §5.1 within their tolerances; no phantom derailment in the soak; lab played clean.
- **Size:** L, **3–6 agent-days**. The design's figure for the 42-vehicle train in physics (1.8–2.6 ms a frame) is an
  estimate; scene I's 72-wagon road train costs 186 ms today, so C3 hangs on 1.01.
- **Owner can try:** `--lab traction`: a 4×4 rig on asphalt, gravel, mud and snow, braking to a dead stop on a slope; a
  dozer turning on its tracks and throwing one off its idler; a 40-wagon train through a yard ladder.

---

## 1e. Machines (`machines.md` §8 and its three sub-files)

### 1.15 [1e.1] Storage and DC machines

- **Builds:** `kn-storage` (two-RC Thevenin cells, KiBaM lead-acid cranking, Li-ion packs with BMS, ageing and
  runaway, supercapacitors, sloshing fuel tanks through `set_body_payload`); in `kn-net-dc`, series and shunt DC
  machines and the alternator.
- **Done when:** DC-06 to DC-08, ST-01 to ST-06, EM-01 green; scene M5 within budget.
- **Size:** M, **2–3 agent-days**. **Owner can try:** `--lab networks` gains a cold-cranking battery.

### 1.16 [1e.2] AC machines and drives

- **Builds:** `kn-electric-machine` and `kn-net-ac`: induction motors (DOL, star–delta, soft start, VFD), synchronous
  generators with AVR, synchroscope and droop, rotor angle so sets parallel, PMSM with field-oriented control, IEC 60034
  thermal.
- **Done when:** AC-04 to AC-09, THM-04, EM-02 to EM-05 green; M2 (10,000 motors) and M3 (20 paralleled sets) within
  budget. **Size:** M, **2–4 agent-days**. **Owner can try:** nothing new on screen until 1.19.

### 1.17 [1e.3] Drivetrain

- **Builds:** `kn-drivetrain` on the `ExternalRow` hooks from 1.06: chatter-free clutches, torque converters, the four
  gearbox families with the 18F/6R powershift, CVT and power split, compliant shafts and U-joints, differentials,
  PTOs.
- **Done when:** MECH-03, MECH-07, DT-01 to DT-07 green; no clutch chatter at 240 Hz.
- **Size:** M, **2–4 agent-days**. **Owner can try:** nothing new on screen until 1.19.

### 1.18 [1e.4] Combustion engines

- **Builds:** `kn-engine`: the mean-value air path with turbocharger maps, surge and lag, intercooler, EGR, fuel and
  governor, the crank-angle pulse kernel, combustion with knock and Woschni heat loss, Chen–Flynn friction, smoke, DPF
  and SCR, cooling and oil coupling, mounts.
- **Done when:** MECH-05, MECH-06, ENG-01 to ENG-06 green; M1 (1,000 engines) within budget.
- **Size:** L, **3–6 agent-days**. M1's 1.2 µs per engine per step with crank-angle pulses is the design's estimate and
  likely optimistic.
- **Owner can try:** nothing new on screen until 1.19.

### 1.19 [1e.5] Coupling, the machines lab and scenes M1–M5

- **Builds:** `kn-couple-machines` (the Norton handoff to the grid, `sample_atmo` at the intake mouth, flow-view
  `PowerBalance`); `kn-lab-machines` benches 1–6; M1–M5; T1 and T6 re-run with real engines and hydraulics.
- **Done when:** all 38 cases green; M1–M5 within `machines.md` §5.2 under 6 GB; fuzz and 4-hour soak clean; lab
  played clean. **Size:** L, **3–6 agent-days**.
- **As built:** T1-digger and T6-engines (`kn_stress::machines::{digger, dumper, worksite}`), and C2's dozer, C1's pickups
  and C4's tractors on their own engines too (`Scene::powered`). The dozer lifts its blade on rams by its engine's oil and
  takes a heap ten times its blade's load in slices (§664). Their speed waits for the speed phase.
- **Owner can try:** `--lab machines`: cold-start a diesel at −18 °C and watch the battery sag, take a block load on a
  genset and watch the governor and turbo, synchronise two sets and share load, shift a powershift under load; on bench 3 burn
  out a jammed motor (§589), tow an electric car that brakes itself (§590) and take the capacitor out of a workshop motor (§593); on
  bench 2 cut a set's fuel or its field (§592); on bench 5 boil, starve or freeze a battery (§591); on bench 4 burn a
  truck's clutch (§594) and strip its gears (§595); on bench 1 crank a starter until it
  burns (§611).

---

## 1f. Air and water (`air-water.md` §8.3 and its three sub-files)

### 1.20 [1f.1] Atmosphere and open water

- **Builds:** `kn-atmo` (ISA, moist air, icing water content, boundary-layer and terrain wind, shelter, Dryden and von
  Kármán turbulence) and `kn-water-surface` (the deterministic FFT ocean, rivers, lakes; puddles merged on query).
  `AddedInertia` already landed in 1.06.
- **Done when:** ATMO-01 to ATMO-06 and HYDW-02 green; the two-band IFFT deterministic and under 0.08 ms.
- **Size:** M, **1–3 agent-days**. **Owner can try:** nothing new on screen yet.
- **Added:** run-time surface water and erosion (`air-water-hydro.md` §2.4, RO-1 to RO-7), built in `kn-water-surface`
  `runoff/` and `kn-couple-terrain` (`decisions.md` §544); RO-8's time waits for the speed phase. **Owner
  can try:** `--lab terrain`, key `7`: rain carving heaps of three soils, and a spade to turn the water (§566).

### 1.21 [1f.2] Built-shape aerodynamics, wings and ducts

- **Builds:** `kn-aero-surface` (panel and bluff-body drag from the built shape, 26-direction occlusion, Weissinger
  wings, 360° polars) and `kn-aero-duct` (fans, viscous fan clutch, radiator air side); `kn-couple-air-water` for aero
  and heat. **Done when:** AERO-01 to 03, AERO-09 and 10, THM-01 coupled green; occlusion leaks under 1 %.
- **Size:** M, **2–4 agent-days**. **Owner can try:** nothing new on screen yet.

### 1.22 [1f.3] Rotors and propellers

- **Builds:** `kn-aero-rotor`: blade-element momentum with Pitt–Peters inflow, flapping, swashplate, vortex ring state,
  autorotation through the freewheel. **Done when:** AERO-04 to 08 green; a rig helicopter hovers in and out of ground
  effect, enters and recovers vortex ring state, autorotates after an engine failure.
- **Size:** M, **2–4 agent-days**. **Owner can try:** nothing new on screen until 1.24.

### 1.23 [1f.4] Hydrodynamics, propulsion and flooding

- **Builds:** `kn-hydro` (clipped-mesh buoyancy and Froude–Krylov, Cummins added mass, ITTC 1957, planing, slamming,
  propellers with cavitation and ventilation, rudders, water jets) and `kn-flood` (compartments, hydrolock); intake
  water sampled by `kn-couple-air-water` for `kn-engine`.
- **Done when:** HYDW-01, HYDW-03 to 10 green. **Size:** L, **3–6 agent-days**. **Owner can try:** nothing new until 1.24.

### 1.24 [1f.5] The air-and-water lab and scenes AW1–AW6

- **Builds:** `kn-lab-air-water` benches 1–6; AW1–AW6; the CPU–GPU ocean parity test, which needs a WGSL compute pass
  in the lab: the first renderer-side compute in the project, kept inside the lab.
- **Done when:** AW1–AW6 within `air-water.md` §5.2 under 6 GB; 4-hour AW6 soak; lab played clean.
- **Size:** L, **3–6 agent-days**. AW1 (100 boats in a storm in 3.5 ms) is the design's tightest estimate.
- **Owner can try:** `--lab air-water`: a boat in a Force 8 sea, a rig helicopter in a crosswind and in vortex ring
  state, a truck wading a river until its engine drowns.

---

## 1g. Damage and wear (`damage-wear.md` §8.3 and its three sub-files)

### 1.25 [1g.1] Structure, buckling and the hitch-free re-split

- **Builds:** `kn-structure` extended (sections and warping, plastic hinges, buckling, bolts to VDI 2230, welds, lugs);
  the split computed as data and applied by `kn-physics` (`consistency.md` §1.4); joint rest offsets and clearances.
- **Needs from the owner first:** `decisions.md` §18 questions 1 and 2 (does a weld past ultimate break by itself in
  play; may welds be checked at 60 Hz), at checkpoint CP-0.
- **Done when:** STR-01 to 05, STR-08 and 09 green; scene I's break re-splits under 0.5 ms with mass and momentum exact.
- **Size:** M, **2–4 agent-days**. **Owner can try:** `--lab physics`: a boom loaded until a weld yields and breaks.

### 1.26 [1g.2] Fatigue and accelerated time

- **Builds:** `kn-fatigue`: S–N curves, Goodman, streaming rainflow (ASTM E1049), crack growth, `advance_calendar`.
- **Done when:** STR-06, 07, 10 green; the one-year crane bench deterministic and under 12 s headless.
- **Size:** S–M, **1–3 agent-days**. **Owner can try:** nothing new on screen yet.

### 1.27 [1g.3] Impacts, crush, denting, glazing and fire

- **Builds:** `kn-impact` (axial crush with strain-rate effects, `ExternalRow::Crush`, the `DeformCage` denting and
  tearing with co-deforming colliders, ECE R43 glazing), `kn-fire` (heat release and spread, suppression, lightning
  as an ignition source), `update_sub_collider`.
- **Done when:** IMP-01 to 07 green; a 56 km/h barrier crash conserves energy within 1 %, dents its collider, punctures
  the radiator and blows a fuse. **Size:** L, **4–7 agent-days** (the cage is new ground).
- **Owner can try:** `--lab damage` (first benches): crash a rig into a barrier, crack a windscreen, light a fuel fire.

### 1.28 [1g.4] Wear, corrosion, faults and repair

- **Builds:** `kn-wear` (Archard brakes and clutches, ISO 281 bearings, seals and hoses, filters, oil, tool teeth,
  insulation and contacts), `kn-corrosion` (ISO 9223/9224), `kn-fault`, `kn-couple-damage`.
- **Done when:** WR-01 to 13 green; time-skip parity within 0.1 %; no hidden health bar anywhere.
- **Size:** M, **2–4 agent-days**. **Owner can try:** wear a brake down on a long descent and watch it fade.

### 1.29 [1g.5] The damage lab and scenes DW1–DW6

- **Builds:** `kn-lab-damage` benches 1–6; DW1–DW6.
- **Done when:** DW1–DW6 within budget under 6 GB; save and restore and 1-versus-10 hashes identical; 4-hour DW6 soak;
  lab played clean. **Size:** L, **3–5 agent-days**. DW1 (a 100,000-part collapse) and DW2 (a 100-vehicle pile-up)
  hang on 1.01.
- **Owner can try:** `--lab damage`: a 100-car pile-up, a structure collapsing in a cascade, a year of crane fatigue.

---

## 1h. Weather's effects (`weather.md` §8.3 and its three sub-files)

### 1.30 [1h.1] Synoptic weather and radiation

- **Builds:** `kn-weather-synoptic` (moving lows, highs and fronts on the 256 × 256 grid, the short adjustable year,
  seed-driven career weather with the mild cap; `PLAN.md` §25), `kn-weather-radiation` (sun, moon, clear-sky and cloud
  irradiance, tilted panels, sky longwave, ground and parked-vehicle soak, dew and frost), the `kn-weather` facade.
- **Done when:** WTH-01 to 11 green; a grid tick under 0.12 ms; 24 h time-skip parity.
- **Size:** M, **2–3 agent-days**. **Owner can try:** nothing new on screen yet.

### 1.31 [1h.2] Precipitation, snow, ice and lightning

- **Builds:** `kn-weather-surface` (road water film, evaporation, runoff, snow and melt, black ice, glaze) and
  `kn-weather-lightning` (rolling sphere, arresters and flashover on the AC grid, `LightningStrikeEvent` with its
  channel seed). **Done when:** WTH-12 to 16 green. **Size:** M, **2–3 agent-days**.
- **Owner can try:** nothing new on screen until 1.32.

### 1.32 [1h.3] Coupling, the weather lab and scenes W1–W5

- **Builds:** `kn-couple-weather` (atmosphere, shelter and terrain passed in; snow flux into terrain's layer; the road
  film into `PatchSample.water_depth`), `kn-lab-weather`, `weather.md` W1–W5.
- **Done when:** WTH-17, 18 green; W1–W5 within budget; 4-hour W5 soak; lab played clean.
- **Size:** M, **2–4 agent-days**.
- **Owner can try:** `--lab weather`: rain turning a dirt road to mud, black ice on a bridge, a lightning storm over
  the town grid tripping feeders, a year skipped in a minute.

---

## 1i. The person's body (`person.md` §8.3 and its three sub-files)

### 1.33 [1i.1] Body and balance

- **Builds:** `kn-person-body` (15 segments, de Leva and ISO 7250, on `kn-limits`), `kn-person-balance` (LIPM, ICP and
  ZMP on slopes, ice and moving decks; boot sinkage; wading and swimming; protective falls and getting up),
  `kn-couple-person`.
- **Done when:** PER-01 to 07 green; pushes, stairs, mud, a moving truck bed, a swaying crane, water, falls and get-up
  with no jitter. **Size:** L, **3–5 agent-days**. **Owner can try:** nothing new on screen until 1.36.

### 1.34 [1i.2] Motion, reach and hands on real controls

- **Builds:** `kn-person-motion` (physics-layered motion matching, foot IK), `kn-person-interact` (seven-joint arm IK
  onto real controls, cab doors and belts, three-point climbing, carrying and pushing, hand tools on real ports).
- **Done when:** PER-09 to 14 green; hands track wheels, levers, buttons and probes within 3 mm.
- **Size:** M, **2–4 agent-days**. **Owner can try:** nothing new on screen until 1.36.

### 1.35 [1i.3] Effort, comfort, crowds and the camera

- **Builds:** `kn-person-physio` (effort and fatigue, cold and heat comfort, cab vibration; no hunger or thirst),
  `kn-person-crowd`, `kn-person`, **`kn-camera`** (first person, stabilised, as `PLAN.md` §25 decides).
- **Done when:** PER-08, PER-15 to 18 green; 1,000 crowd people and 10,000 statistical ones seamless and deterministic.
- **Size:** M, **2–4 agent-days**. **Owner can try:** nothing new on screen until 1.36.

### 1.36 [1i.4] The person lab and scenes P1–P5

- **Builds:** `kn-lab-person` benches 1–6; P1–P5. **Done when:** P1–P5 within budget; 4-hour P5 soak; lab played clean.
- **Size:** M, **2–4 agent-days**. P1's 100 people are 1,500 links of physics, so it too hangs on 1.01.
- **Owner can try:** `--lab person`: walk up steps and a ladder, stand in a braking truck bed, climb into a cab and
  take the wheel, wade into a river.

---

## 1j. Level of detail, and the whole gate again (`lod.md` §7.3 and its three sub-files)

### 1.37 [1j.1] The manager

- **Builds:** `kn-lod-core` and `kn-lod-manager` (priority, hysteresis, the `WorkUnits` budget, the transition queue,
  the deterministic off-thread preparation pool), joined to the 1.06 schedule in `kn-couple-lod`.
- **Done when:** the deterministic priority, hysteresis and budget tests pass, and the take-up test passes with
  artificially slow workers. **Size:** M, **1–3 agent-days**. **Owner can try:** nothing new on screen yet.

### 1.38 [1j.2] Mechanical LOD and multi-rate islands

- **Builds:** `kn-lod-mech` and four hooks in `kn-articulation` and `kn-physics` (island rates, joint lock and unlock,
  atomic swap, warm sleep cache). **Done when:** LOD-01 to 06 green; no contact-rate spikes.
- **Status:** LOD-01 to 05 done (`decisions.md` §523, §553, §554, §557); LOD-06 with L2; rates within one world with #40.
- **Size:** M, **2–4 agent-days**. **Owner can try:** nothing new on screen yet.

### 1.39 [1j.3] Network LOD

- **Builds:** `kn-lod-net`, `kn-sparse::Lu::schur_complement`, component cadence and Kron attach and detach in
  `kn-net-core`. **Done when:** LOD-07 to 12 green; the 5,000-bus grid wakes on a fault inside 16.7 ms; oil and charge
  conserved exactly. **Size:** M, **2–4 agent-days**. **Owner can try:** nothing new on screen yet.

### 1.40 [1j.4] Subsystem LOD and the statistical world

- **Builds:** `kn-lod-systems` (macro terrain, one-sample tyres, compiled engine, aero and hydro tables, frozen
  rainflow, dormant cages, crowds, the 10,000-agent statistical tier, visual and audio snapshots).
- **Done when:** LOD-13 to 18 green; no visual pop between LOD0 and LOD2; the statistical tier under 0.15 ms a frame.
- **Size:** M, **2–4 agent-days**. **Owner can try:** nothing new on screen until 1.41.
- **Status:** LOD-13 to 17 done, LOD-18's parity too (`decisions.md` §555, §558); its 0.15 ms waits for the speed phase.

### 1.41 [1j.5] The LOD lab, scenes L1–L5, and the whole-core gate

- **Builds:** `kn-lab-lod`; L1–L5; the shared normal frame **G1** with each system's row measured (`consistency.md`
  §3.1, open item 1); then every scene of every design re-run: A–I, T, C, M, AW, DW, W, P and L.
- **Done when:** every scene within budget at ×1 and linear to ×8 under 6 GB; G1 within 8 / 12 ms with each row within
  its share (the reserve moved where it is needed); save and restore and 1-versus-10 hashes identical everywhere;
  4-hour L5 soak; zero open issues on any core label; every lab played clean.
- **Size:** L, **4–8 agent-days**. Expect the shared frame to hand back time late: the designs' own scenes claimed about
  15 ms between them against 8 (`consistency.md` §3.1).
- **Owner can try:** `--lab lod`: fly from a town of 1,000 vehicles out to the statistical world and back; approach and
  board the 100,000-part vehicle.
- **Status:** L1, L2, L4 and L5 built (`decisions.md` §556, §543, §530, §669); G1 built and measured (§531, `just forge run
  g1`); the lab shows a car left and come back to beside its twin, a 200-bus town, L1, L2, L4 and L5 (§565, §670); L3 (§614 to
  §616), whose machines are in L5 too, is the lab's bench 4; budgets wait for the speed phase.

### 1.42 Phase 1 exit: the forge, contained faults and the contract

- **Builds:** **`kn-forge` v0** (tool 40, the game's command line, headless): run any lab bench or stress scene and
  report, the seed of what later checks vehicle files (2.06), runs computer benches (3.06) and exports schematics
  (2.22); **contained faults and crash reports** (`PLAN.md` §22.4, §22.6: a fault in one vehicle never takes the game
  down, and a crash leaves a report); the fidelity contract (`docs/fidelity.md`) brought into line with the designs.
- **Done when:** 1.43 and 1.44 are done and `just flicker` is clean on every lab; the forge runs every scene headless
  with the same hashes as the game; an injected fault is contained; the owner signs the contract and the gate report
  at checkpoint **CP-3**.
- **Size:** M, **3–5 agent-days**.
- **Owner can try:** the forge from a terminal; every lab, one last time, before Phase 2.

---

## Hold still

Both steps are written out in [`look-and-sound.md`](look-and-sound.md) §2. They change labs, `kn-shell`, the agent
player's side and a new tool, and no core crate, so they can run beside any step above.

### 1.43 The flicker test, on every lab

- **Builds:** the `record` command, `kn-visual-check`'s first checks and `just flicker`: consecutive frames of a held
  scene and of a slow camera move, on every bench of every lab, at the origin and 60 km away.
- **Status:** built (`decisions.md` §532, §821); the faults it finds are filed as they come. One is open: a crane's lattice boom
  far off (#158), which waits for Phase 2's levels of detail.
- **Implements:** `look-stability.md` §4.1. **Done when:** it catches five planted faults, passes a clean scene, and
  every fault it finds on `main` is an issue. **Size:** M, **2–3 agent-days**. **Owner can try:** `just flicker`.

### 1.44 Meshes that hold still

- **Builds:** one way to place, blend, rebuild and remove a drawn mesh, used by every lab; the mesh, pose, coplanar,
  life and culling checks.
- **Status:** built (`decisions.md` §540); on the cloud machine's software renderer `just flicker` has gone through every
  lab's benches and the faults it found are cured (§540, §826, §885, §888) or are #158; a bench built since is filmed by whoever builds
  it. The owner's M4 is to come.
- **Implements:** `look-stability.md` §3. **Done when:** a held scene gives identical frames on every lab, near and far,
  on the owner's M4. **Size:** M, **2–4 agent-days**. **Owner can try:** any lab.

---

## The quality gate

The owner, 2026-12-24: Phase 1 is not left until the engine is rock solid, among the best built, and as fast as we can
make it, even if that takes some weeks more. The order is the owner's too: speed on the cloud machines, then on the
owner's Mac, then the gate, then CP-3.

### 1.45 What the open engines do better

- **Builds:** a trial of each idea in [what the open engines do better](../research/open-engines-2026-12.md), in its order,
  by whoever owns the scene: 22 that leave every number the same, 13 that move the last digits, 3 larger bets. Then two
  pieces of physics that others have and we lack (§1411): a weld that gives way inside the step that breaks it, and a
  car's crush curve held against measured crashes. Ideas and published methods only; the code is ours.
- **Status:** read and ranked 2026-12-24; some of the first ideas are being tried in the speed phase.
- **Done when:** every idea on the page is tried, or turned down with a reason, in one line beside it; R1 holds the two pieces of physics.
- **Size:** L, **10–15 agent-days**, most of it shared with the speed phase. **Owner can try:** nothing new on screen; scenes that run faster.

### 1.46 Beside the best open engines

- **Builds:** `tools/beside/`, small programs that run the same scenes and cases in other engines, kept out of the
  workspace and never shipped: the settling pile, a big stack, a grid of jointed bodies, a many-jointed machine, and the
  cases R2 and R3 of the gate.
- **Needs installed, on one cloud machine, with the owner's yes first:** Box3D (MIT; CMake and a C17 compiler), Jolt (MIT;
  CMake and a C++17 compiler), Rapier (Apache-2.0; cargo), MuJoCo (Apache-2.0; its Python package), Project Chrono
  (BSD-3; CMake and Eigen), ngspice, SciPy and the Modelica library with its open tools for the network cases.
- **Fair means:** the same shapes, masses, friction, threads and machine; each engine once as it comes and once tuned until
  its error equals ours; what each does not model said in the table.
- **Done when:** the table is in the repository with the commands that made it.
- **Status (2026-12-25): done** (§1560, [the report](../research/beside-the-open-engines-2026-12.md)). F4 fails: on loose bodies Kinetic is
  9 to 270 times slower than Box3D at equal error. It is the most accurate on friction and on linkages; R6 fails on the card tower alone.
  ngspice, SciPy and Modelica were not installed: the network cases are held to published answers by R4's tool.
- **Size:** M, **3–5 agent-days**. **Owner can try:** nothing on screen; the table.

### 1.47 The gate

- **Builds:** nothing but what the gate lacks to be run. The rows, their numbers and the reason for each:
  [the quality gate](phase-1-gate.md).
- **Done when:** every row of the page passes on one commit, and the report is ready for CP-3.
- **Size:** L–XL, **8–15 agent-days**. **Owner can try:** the report, and every lab once more.
