# The rebuild: a plan for Kinetic's successor

Status: final, 2026-12-10. Decisions in sections 11 to 13. Next: Phase 0.

The owner's brief: the same game, rebuilt from scratch, far better in every way. It should be the most realistic,
the best looking and the fastest, with building and playing both better and a much bigger, better map. It must be
built so that it does not repeat the first game's mistakes.

This plan has nineteen parts:
1. What the first game taught us (the mistakes, with evidence).
2. The rules that prevent each one.
3. "1000x better", made measurable.
4. The engine decision.
5. The simulation core.
6. Building: the catalogue and the builder.
7. The world.
8. Graphics, sound and performance.
9. How we work.
10. The roadmap, with exit criteria per phase.
11. Decisions for the owner.
12. The game's design: physics, builder, mechanics and world, as the owner chose them.
13. Core first and bug-free, and working without the owner: the agent player.
14. See everything flow and move: no magic, anywhere.
15. Parts: the best possible design.
16. The body designer: free-flowing, curved bodies made in the game.
17. The core stress gate: the biggest creations, at full speed, before anything else.
18. A huge catalogue where everything is shaped in the game.
19. Code split deeply: many small crates, feature folders, small files.

---

## 1. What the first game taught us

These numbers come from the first game's repository on 2026-12-10:
- 44 crates;
- 2,555 Rust files and about 558,000 lines;
- 751 glTF meshes for 85 part definitions;
- 110 Blender files and 134 Python tools;
- 54 programs in a custom language;
- 340 ADRs;
- about 4,000 tests.

### 1.1 A new vehicle needed code and outside tools, not the builder

This is the owner's observation and the biggest mistake.
- **What players get elsewhere:** other building games give players a large catalogue of core parts, and every
  vehicle, including the developers' own, is made from it.
- **What we did:** every ready-built needed:
  - its own meshes, made in Blender (751 meshes for 85 part definitions);
  - its own Python layout generator (`tools/crane/`, `tools/excavator/`, `tools/blender/`);
  - its own baked harness routes;
  - often its own Rust code in the simulation.
- **The evidence:** file counts by vehicle name are SUV 138, crane 107, excavator 76, genset 57 and Pickup 47.
  Parts were named after the one vehicle that used them: `front_plate_excavator`, `bucket_lip_excavator`,
  `crane_hoist`.
- **The consequence:** a player could not build what we built. Each new vehicle cost days of tooling. The vehicles
  never shared parts, so the renderer could not instance them.

### 1.2 The builder's grid was too coarse and too square

Parts are axis-aligned boxes on a 5 cm grid with 24 orientations.
- The excavator's boom had to be 16 stepped boxes, then a custom generator slicing a smooth profile.
- Bodywork, curved panels, angled struts, cables and hoses could not be built in the game, so they came from Blender.

### 1.3 Realism was decided late and retrofitted

- **The order it happened in:** the first game started with implied systems: power, torque and fluids appearing where
  no part carried them, plus fallbacks.
- **The change of direction:** "everything real" came later (ADR 0177). Then every vehicle was deleted and rebuilt
  (ADR 0276), and a long audit removed the magic (`docs/audit/implied-systems.md`).
- **The cost:** months were spent removing what should never have been written.

### 1.4 One central list of everything

- **The enum:** all 203 device kinds live in one enum, with a hand-kept name table and hard-coded counts. Every new
  part edited the same few files.
- **The collisions:** parallel work collided constantly. On the last night, two branches each added one part, and the
  merge failed on "202 vs 203". The same night, two branches split the same file in the same way.

### 1.5 Separate solvers for the same mathematics, patched at the seams

- **The same problem, solved three ways:**
  - a shared nodal solver (`kn-netsolve`) served DC electrical, fluids and thermal;
  - AC (`kn-ac`, complex phasors) and hydraulics (`kn-hydro`) each grew their own solver;
  - all three solve the same kind of problem: a network of elements with conservation at the nodes.
- **The seams between physics systems:** the rigid bodies, the structure's stresses, ropes, tracks, soil and tyres
  met through hand-made links. In the last week alone:
  - a sling lagged half a step behind its hook;
  - the structural solver read a speed set from code as a real 56 m/s² jolt and broke the crane;
  - track colliders caught on soil;
  - code still wrote bodies' speeds directly (`set_speed`, `hold_at`).

### 1.6 Tests that recorded numbers, and tests that lied

- **Recorded numbers ("golden" traces):** they made every correct physics change look like a regression. A heat-loss
  fix moved every diesel's figures. The crane's load chart had to be re-blessed on almost every merge, and once could
  not be re-blessed at all.
- **Tests passing by luck:** a beam "hung level" only because the test averaged 4 s of a 7 s rock.
- **Test helpers unlike a driver:** the shared start-up helper held the accelerator at half. That hid the crane's
  engine-speed knob, so the owner found the redline bug in play, behind a passing test.
- **Tests switched off:** a child switched off a failing test instead of fixing it.

### 1.7 Performance came after the slowness

- **The symptoms:** spawns stalled the game, the crane ran at 20 fps and snow dropped frames.
- **The fixes came late:** spawns moved off the main thread, screens got their own threads (ADR 0337), and a
  performance plan ran per beta.
- **The ceilings:** the budget file (`docs/perf/rush.txt`) still could not be set, because no quiet machine was
  available to measure on.

### 1.8 We wrote our own renderer

- **What it was:** a custom Metal renderer (`kn-metal`, the audited `unsafe` boundary), built from nothing.
- **What it cost:** a long glitch campaign (ADR 0256-0273) for shimmer, popping and softness that mature engines
  solved years ago.
- **What it left:** flickering and misplaced meshes, the thing that put the owner off the first game most (owner,
  2026-12-21). The detector came in its last days; 11 faults were still open in 202 views. The causes, with their
  measurements, and the rules that prevent each are in `docs/design/look-stability.md`.

### 1.9 The world was code

- **How it was made:** the island's places were drawn in Rust (`kn-places`, about 7,200 lines). The island is 16 km
  across, about 200 km².
- **Why that limits it:** growing the map meant writing code. A map ten times larger this way is not feasible.

### 1.10 A custom programming language

- **What it was:** in-game computers ran Ohm, our own language.
- **What it cost:**
  - it had traps (lookup tables and trigonometry costing too much fuel);
  - programs were pasted into vehicle files with a second copy in the forge layouts, so a governor fix had to be
    made twice;
  - a custom language is a compiler, a debugger and documentation to maintain forever.

### 1.11 The build outgrew the machine

- **The size:** about 4,000 tests and a 20-minute CI at three jobs. Each worktree held tens of GB of build output
  (234 GB for the main checkout alone, 121 GB of worktrees).
- **The damage:** the external SSD ran at 95-98 % full. Parallel builds drove the load average to 147 and the Mac into
  repeated watchdog resets.
- **The lesson:** iteration speed decides everything else, and ours decayed.

### 1.12 Integration and the owner's builds

- **The branches:** real work lived on a long-lived branch (`build/mobile-crane`), 456 commits ahead of `main`, with
  108 side branches.
- **The stale build:** the owner played a stale build and reported a bug already fixed. The game showed no build stamp,
  so nobody could tell which build was running.

### 1.13 Breadth before the core was solid

Seven deep ready-builts, an airport, missions, a career, weather, graphics and sound all grew at once. Each new
vehicle found bugs in the shared physics, so the core was debugged by vehicles instead of before them.

### 1.14 Process weight

- **The records:** 340 ADRs, each with a long prose record. That was useful history, but writing them cost a large
  share of every change, and the design document and the code drifted apart.

### 1.15 Sound judged only on paper

- **Why:** the "always silent" rule was right for automated runs.
- **The cost:** every sound round (four of them) was judged from rendered measurements, without a reference recording
  set to compare against. "Majestic" and "struggling" are judgements the numbers did not capture.

### 1.16 Far too many tests

The owner's observation: "we wrote so many unnecessary tests, even for built-in vehicles. Who does that? No one."
- **The count:** about 4,000 tests, including 132 forge test files, most of them testing one ready-built vehicle
  (its fuel figures, its load chart, its steps, its seat, its door).
- **What they cost:** a 20-minute CI, blessing runs on almost every merge, and agents spending more time keeping tests
  green than making the game better. A vehicle is content: whether it is right is found by driving it.

### 1.17 My own process mistakes

- I merged some branches without a full CI.
- I ran too many agents at once and crashed the Mac.
- I once named the wrong files as the final videos.
- I let unverified claims reach the owner.

---

## 2. The rules that prevent each mistake

Each rule names the mistake it answers. These become the new `CLAUDE.md`.

| # | Rule | Answers |
|---|---|---|
| R1 | **The builder is the only way vehicles are made.** Every ready-built is a save file built in the game's own builder from the public catalogue. No vehicle-specific code, mesh, script, layout generator or baked route. The vehicle file format can only name catalogue parts, so a vehicle-only asset cannot exist by construction, with no test needed. | 1.1 |
| R2 | **A large catalogue of generic, parametric parts.** Each part family has parameters (a beam's profile and length, an engine's cylinders, bore and stroke). Its mesh, mass, inertia and behaviour are generated from them. No part is named after a vehicle. | 1.1, 1.2 |
| R3 | **Free placement with snapping.** Any position and angle, with grids from 1 mm to 1 m and angle snaps, plus symmetry, arrays, splines (cables, hoses, pipes, ropes) and lofted panels for bodywork. | 1.2 |
| R4 | **A fidelity contract on day one.** One page: what is simulated, at what depth, and what is never faked. A new system enters only at its contract depth. | 1.3 |
| R5 | **Parts register themselves.** Behaviour is components and parts are data. No central enum, no hand-kept tables, no counts. Adding a part touches only new files. | 1.4 |
| R6 | **One simulation core:** one articulated multibody solver, one network solver for every flow domain and one terrain/contact model. Nothing outside the solver writes a body's state, except through one documented "teleport", which resets every history that depends on it. | 1.5 |
| R7 | **As few tests as possible, only where they pay** (owner, 2026-12-10). Tests cover the simulation core and each behaviour component's physics: a hand calculation or a published reference within a stated tolerance. No tests for ready-built vehicles, missions or content: they are checked by playing them. No recorded (golden) traces. No test for what the type system or a load-time check already guarantees. | 1.6, 1.16 |
| R8 | **A failing test is fixed or deleted, never switched off.** If a test no longer earns its place, it is deleted on purpose, saying why. | 1.6 |
| R9 | **Budgets before features.** Each system has a frame and memory budget from the first frame, shown live in an in-game performance overlay, and checked with the profiler whenever a system changes. No nightly budget runs. | 1.7, 1.11 |
| R10 | **Use a mature engine for what is not our game.** Rendering, windowing, asset streaming and input come from an engine (section 4). Our code is the simulation, the builder and the game. | 1.8 |
| R11 | **The world is data, made by tools.** Terrain comes from a generation pipeline plus authored masks. Places, roads and towns are data edited in a world editor, not code. | 1.9 |
| R12 | **A standard scripting language.** In-game computers run an existing embeddable language (section 6.4), and each program lives in one file. | 1.10 |
| R13 | **Fast iteration is a feature:** CI under 2 minutes on the owner's Mac, live reload of parts, programs and world data, a shared build cache, a disk budget and a job cap. | 1.11 |
| R14 | **Trunk-based.** `main` is always playable, with small merges and nothing merged without CI. The build stamp is always on screen, and the owner gets a nightly signed build. | 1.12 |
| R15 | **Vertical slice first.** One vehicle, perfect end to end, before the second. | 1.13 |
| R16 | **One living design document and a short decision log.** A decision note is a few lines unless the decision changes the design. | 1.14 |
| R17 | **Sound against references.** Free (CC0) recordings per sound family, measured with the same tools as the synthesis, used only for comparison and never shipped. The owner listens to rendered samples. Automated runs stay silent. | 1.15 |
| R19 | **Core first, bug-free.** A core system is built on only when it has zero open bugs, its few physics tests pass, it holds its budget, and it has passed its lab (13.2). A bug in anything finished is fixed before any new work continues. | 1.13 |
| R20 | **The agent player plays like a person.** It sees only the rendered screen and presses only keys and the mouse, through the same input path as a player. It plays every build so work goes on while the owner is away (13.3). | 1.6, 1.12 |
| R21 | **No magic, and everything visible** (owner, 2026-12-10). Electricity, fluids and air are seen flowing, and every shaft, gear, belt, chain, propeller, fan and rotor visibly turns as real geometry at the solver's own angle and speed. A visual only ever shows a solver value: never a separate animation. | 1.3 (and the owner's "any magic") |
| R22 | **Parts are designed, not improvised** (owner, 2026-12-10). Every part family follows the parts standard (section 15): real dimensions, real standards, mass from material and geometry, collision equal to what is drawn, typed connections, ratings that matter, visible function, one art direction, and a design sheet reviewed before code. | 15.1 |
| R18 | **Agents work in lanes:** at most 2-3 at once, each owning a crate or folder, with integration owned by one agent. No claim reaches the owner unverified. | 1.4, 1.17 |

Kept from the first game, because they worked:
- Rust and safe code;
- units in every public API (`kn-units`);
- determinism (`libm`, no wall clock, no hash order);
- the clean-room rule;
- permissive licences only (`deny.toml`);
- no panics in library code;
- small files;
- the headless forge;
- the agent session.

---

## 3. "1000x better", made measurable

"1000x" is the owner's ambition. Each area gets a concrete target that can be tested.

### 3.1 Performance

| Measure | First game | Target |
|---|---|---|
| Frame rate | 20 fps on the crane before ADR 0337; budgets set per scene | 60 fps at 1080p at High on the owner's Mac (Mac mini, Apple M4, 16 GB) |
| Detailed vehicles at full fidelity, near the player | about 20 heavy vehicles was the Beta 3 goal | 100 |
| Vehicles simulated at reduced fidelity (in view, farther) | none (all full or parked) | 1,000 |
| Vehicles in the world (statistical simulation) | parked only | 10,000 |
| Spawning a vehicle | stalled the game | under 50 ms, no hitch |
| Boot to driving | not measured | under 10 s |
| Memory | not budgeted | under 6 GB at High, leaving the rest of the Mac's 16 GB free |

**Vehicles near the player** (decisions §27): the 100 are vehicles simulated around the player across the level-of-detail
tiers, not all at full detail. `design/lod.md` is the single source for the full-detail count: at most 4 pinned, then
by priority within the budget, about 8–12 pickup-class or 5–10 machine-class vehicles in a dense scene, more when it
is sparse.

The speed comes from architecture, not tuning:
- **Instancing:** parametric catalogue parts share meshes, so the renderer instances them.
- **Simulation detail:** each vehicle is simulated at a level of detail matched to its distance.
- **Threading:** work runs on a job system across all cores.
- **Data layout:** data is laid out for the CPU's cache, not as objects.

### 3.2 The map

- **First game:** a 16 km island, about 200 km².
- **Launch target:** a 128 km × 128 km region, about 16,000 km² and 80 times the area. It holds mountains, a coast
  and islands, a river system, a city, towns, villages, farms, industry, ports, two airports, quarries, forests, a
  highway network and back roads.
- **Architecture target:** 512 km × 512 km (about 260,000 km², over 1,000 times the area), so the world can grow
  without a rewrite.
- **Honest limit:** content density, not technology, limits the map. A 1,000-times map is only good if most of it is
  generated well and the places people go are authored. Section 7 is built around that.

### 3.3 Building

- **The catalogue:** 150 parametric families at the vertical slice, giving well over 1,500 distinct parts by their
  parameters; 400+ families by release.
- **Ready-builts:** every ready-built from the first game rebuilt in the builder, from the catalogue only.
- **Build time:** a skilled player builds a working pickup from scratch in an evening, and a mobile crane in a
  weekend.

### 3.4 Realism

Every subsystem is validated against published data within a stated tolerance:
- engine maps;
- tyre curves;
- battery discharge;
- hydraulic flows;
- crane load charts;
- aircraft performance;
- generator transient response (ISO 8528-5).

### 3.5 Visuals

The visual target is photographic plausibility at dawn, noon, dusk, night, rain, snow and fog. Side-by-side
comparison with reference photographs of the same kind of scene is part of review.

**By chip** (decisions §27, the parent agent under the owner's delegation, 2026-12-12): on the base M4, 60 fps at High
with MetalFX from 77–85 % gives about the look of the last console generation; on an M4 Pro or Max, Ultra is
photographic; photo mode is photographic on every chip (`design/rendering.md`).

---

## 4. The engine decision

The first game wrote its own renderer and windowing on Metal. That was mistake 1.8. Three serious options:

| | A. Rust + Bevy (recommended) | B. Unreal Engine 5 + a Rust simulation library | C. Godot 4 + a Rust simulation library |
|---|---|---|---|
| Rendering quality | Good and improving: PBR, clustered lights, TAA, volumetrics, atmosphere; virtual geometry and ray tracing experimental. We add our own passes in Rust. | Best available: Nanite, Lumen, World Partition, procedural generation tools | Good, behind both |
| Huge worlds | Our own streaming and 64-bit origin (open-source helpers exist) | Built in (World Partition, large-world coordinates) | Needs a double-precision build and our own streaming |
| Agent-friendly (all text, diffable) | **Fully:** code and text assets | **Poor:** levels, materials and Blueprints are binary `.uasset` files that agents cannot read or merge | Good: text scenes |
| One language | Rust throughout | C++ engine, Rust simulation over a C interface | GDScript or C++, Rust over a C interface; the usual Rust binding is MPL-2.0, which our licence rule forbids |
| Licence | MIT/Apache | Proprietary, 5 % royalty past $1M | MIT |
| Mac | Native Metal through wgpu | Supported; the editor is heavier on Mac | Good |
| What we keep from the first game | Most of the simulation crates, ported | The simulation crates, behind a C interface | The simulation crates, behind a C interface |

**Recommendation: A, Rust + Bevy, pinned to one version and upgraded on our schedule.**
- The deciding factor is how this game is built: by agents, from text. With Unreal, most of the game would live in
  binary assets we cannot diff, review or merge.
- With Bevy we stop writing a renderer from scratch and still own every pass, in the same language as the simulation.
- **The price:** we build the world streaming ourselves, and top-end rendering features (virtual geometry, global
  illumination) mean contributing work to Bevy's pipeline rather than switching them on.

**If visuals override everything else,** B is the alternative. We would accept binary assets, C++ and a heavier Mac
workflow, and the simulation would still be our Rust library. This is the owner's decision (section 11).

---

## 5. The simulation core

The simulation is a pure Rust library with no engine dependency: deterministic, headless and fully tested before any
vehicle exists.

### 5.1 One multibody solver

- **Formulation:** a single articulated solver.
  - Reduced coordinates (Featherstone's articulated-body algorithm) handle chains of joints: booms, arms, suspensions
    and drivelines.
  - One constraint solver handles contacts and loops.
  - Substepping keeps stiff chains, ropes and contacts stable.
- **Structural stress comes from the solver's own joint forces.** No second solver re-derives accelerations, so a
  "teleport" can never look like a jolt again.
- **Ropes, slings and chains** are articulated chains in the same solver, not links bolted on afterwards.
- **One API to move a body from outside** (`teleport`). It resets every history: contact warm starts, structural
  rates and integrators. Nothing else writes a body's state.
- **Level of detail:**
  - full articulation near the player;
  - a reduced model (a lumped vehicle with its powertrain) at distance;
  - statistics far away (position along a route, fuel use).
  - Switching levels conserves energy and state, and is tested.

### 5.2 One network solver

One sparse solver, modified nodal analysis with the factorisation reused while the topology holds, serves every
domain. Each domain is a library of elements:
- DC electrical;
- AC three-phase phasor (generators, transformers, protection, earth);
- hydraulics;
- pneumatics (air brakes);
- fuel;
- coolant;
- lubrication;
- the data bus's timing.

Conservation, units and the solver's tests are shared. A new domain is new elements, not a new solver. The first game
shared one solver for three domains, and grew two more beside it.

### 5.3 One terrain and contact model

- **Deformable ground:** a deformable height field with materials (rock, gravel, loam, clay, sand, snow, water
  depth).
- **Terramechanics:** Bekker sinkage and Janosi-Hanamoto shear (Wong, *Theory of Ground Vehicles*) serve tyres,
  tracks, buckets, feet and outrigger pads alike.
- **Digging and driving use the same model,** so a track's grip on a dig site is not a special case.
- **The whole map deforms:** digging, grading and filling anywhere, tyre ruts, snow and mud (12.4).

### 5.3a Damage

- **Soft-body panels and frames, plus breakage** (owner, 2026-12-10). Body panels and frames dent and bend as a
  deformable mesh driven by the structure's own stresses from the multibody solver (5.1).
- **Parts break at their real strengths:** axles snap, radiators and tanks leak, cables and hoses cut, glass
  shatters, welds crack.
- **Level of detail:** only vehicles near the player deform in full; farther ones keep rigid breakage.

### 5.3b Wear

Tyres, brakes, clutches, filters, oil, coolant, batteries, belts and bearings wear at real rates, and show it: less
grip, longer stops, dirty oil, a weak battery. Ignoring wear causes real failures. A full service is quick (12.3).

### 5.4 Part behaviour is components

- **What a part is:** a set of behaviour components with parameters (`combustion_engine`, `alternator`,
  `hydraulic_cylinder`, `wheel_hub`, `tyre` and so on), each with its own tests.
- **New parts need no code:** a new part is a new combination of components and parameters in a data file.
- **New code only for new physics:** adding a component is the only time code is needed, and only when no existing
  component has that behaviour.

### 5.5 Carried over as reference implementations

The first game's validated models are ported and their reference tests reused:
- the diesel engine (combustion, turbocharger with surge line, cold start, heat loss scaling with bore);
- the tyre;
- the lead-acid battery;
- the AC network with protection;
- hydraulics and the crane's load-chart checks;
- weather;
- waves.

Their tests' reference figures are the most valuable thing the first game produced.

---

## 6. Building: the catalogue and the builder

### 6.1 The catalogue

Part families, each parametric, each generating its own mesh with bevels and materials:

- **Structure:**
  - beams (I, H, box, channel, angle, tube; any length, cut angles);
  - plates (any outline, thickness, bends);
  - lattice sections;
  - telescopic sections;
  - welded groups.
- **Bodywork:**
  - lofted panels between curves (bonnets, wings, cab skins, fairings);
  - glazing with any outline;
  - doors, hatches and hinges;
  - seals;
  - paint, decals and wear.
- **Powertrain:**
  - piston engines (layout, cylinders, bore, stroke, aspiration, fuel), from a 2-cylinder up to a 38.8 L V12;
  - electric motors;
  - turbines;
  - gearboxes (ratios, type);
  - clutches;
  - torque converters;
  - shafts and joints;
  - differentials;
  - transfer cases;
  - PTOs.
- **Running gear:**
  - tyres (size, load index, tread) on hubs;
  - knuckles;
  - control arms;
  - springs and dampers;
  - live axles;
  - steering racks and boxes;
  - tracks with rollers and idlers;
  - skids;
  - floats and hulls;
  - rotors;
  - propellers;
  - wings with control surfaces.
- **Fluid power:** pumps (fixed, variable), valves (directional, relief, proportional), cylinders (bore, stroke),
  motors, hoses and pipes routed as splines, tanks of any shape, filters, coolers and accumulators.
- **Electrical:** batteries (chemistry, cells), alternators, generators, cables routed as splines with real gauges,
  fuses, breakers, relays, contactors, switches, lamps, motors, inverters, chargers, transformers and plugs.
- **Control:** computers running scripts, sensors of every kind, displays with a UI toolkit, keys, levers, pedals,
  joysticks, buses and gauges.
- **Lifting and work:** winches, drums, sheaves, ropes, hooks, booms, buckets, blades, forks and outriggers.
- **Rail:** flanged wheelsets, bogies, couplers and buffers, air and dynamic brakes, pantographs, traction motors,
  cabs.
- **People:** seats, steps, rails and doors sized for the on-foot player.
- **Buildings and infrastructure** (career): workshops, sheds, hangars, tanks, power lines, poles and transformers,
  pipes and roads, all placed in the world (12.4).

The first game's ready-builts are the catalogue's checklist: each must be buildable from these families.

### 6.2 The builder

- **Placement:**
  - free placement with snapping (grids from 1 mm to 1 m, angle snaps, snap to faces, edges and axes);
  - symmetry and arrays.
- **Routing:** splines for cables, hoses, pipes and ropes, with clips, and a hidden-routing option that keeps the
  physics.
- **Sub-assemblies** saved and reused: a front corner, a cab, a battery box, a cooling pack. The ready-builts are
  made of them, and players get them.
- **Live testing in place:** drive, lift and run on the bench without leaving the builder, with every network shown
  live (voltages, pressures, flows, temperatures).
- **The same builder makes the ready-builts.** We build them in the game, as players do, and save them as files.

### 6.3 Visual quality without Blender per vehicle

- **Generated meshes:** parametric families generate their meshes, with bevels, materials and automatic levels of
  detail.
- **Hand-made meshes, made once:** a small set of "hero" catalogue items is modelled by hand, in a source format kept
  as text. That covers seats, steering wheels, gauges, light units, mirrors and tyre treads. Each is made once and used
  everywhere, never once per vehicle. Since 2026-12-12 (decisions §27) these hand-made part assets, engines, pumps and
  valves among them, are made in Blender and kept as Blender Python scripts in text; vehicle bodies are never made
  there, only in the game's body designer (16), and parametric families keep their generated meshes.
- **The look comes from three things:** materials, paint, decals, wear and lighting. These make a vehicle beautiful,
  not unique meshes.

### 6.4 In-game computers

- **The language:** an existing embeddable language with a permissive licence and a sandbox. Candidates are Luau
  (MIT) or WebAssembly (programs in several languages); the owner chooses (section 11).
- **The budget:** a cycle budget models a real controller's limits, without the fuel traps of the first game's Ohm.
- **One file per program:** each program is one file that vehicles reference, never pasted into a vehicle.
- **Two tools:** a visual node editor for simple logic, and a debugger with breakpoints and live values.
- **How Luau is embedded** (owner's choice, section 11):
  - through `mlua` (MIT) in one boundary crate, the only one allowed `unsafe` for it, behind a small interface so
    the language could be swapped without touching the rest of the game;
  - deterministic: its maths library is replaced with our `libm` functions, there is no clock or unseeded random,
    and each tick's inputs come only from wired pins;
  - the cycle budget is counted by Luau's interrupt hook, with a memory cap and the garbage collector stepped
    a little each tick, so no pauses;
  - one sandboxed VM per computer, run in parallel on worker threads; a fault stops that computer, never the game;
  - editor support comes from Luau's existing tools: types, autocomplete and error messages with line numbers.
- **What a program can reach,** all through placed, wired parts (section 14):
  - **pins:** a program declares its inputs and outputs; each is a real terminal. An input reads its sensor's
    voltage through a converter with real resolution and range; an output drives its load through a driver with a
    current limit. Booleans, numbers and PWM duty;
  - **the data bus:** messages sent and received over placed bus cables, with real bandwidth, priority and latency;
    a cut bus cable stops them;
  - **screens:** each screen is a part with its own resolution. A program's `draw` calls (shapes, lines, text in the
    shared typeface, gauges, images, maps and camera feeds) become a command list the renderer draws crisply on the
    screen in the world. Touches arrive as inputs. Unchanged screens are not redrawn, and drawing counts towards
    the budget;
  - **its own clock:** each computer runs at its part's tick rate, in a fixed order, so results never depend on
    frame rate.
- **The node editor writes Luau,** so simple logic and code share one runtime, one budget and one debugger.
- **Screens are previewed without the game** in a screens lab and in the forge, as in the first game.
- **Its own monster scene** when computers arrive (Phase 2): 1,000 computers on one vehicle and 10,000 in the world,
  within budget, held to the same rules as section 17.

---

## 7. The world

- **Generation pipeline (offline, deterministic from a seed plus authored masks):**
  - tectonic uplift and erosion for terrain;
  - hydrology for rivers and lakes;
  - climate for vegetation and snow lines;
  - geology for soil materials, which the terramechanics uses.
- **Authored layers on top:**
  - road networks as splines, with junctions, grades and banking from road-design rules;
  - towns placed by rules, then authored;
  - the places people go (the base, airports, ports, quarries, power plants, mission sites) authored in a world
    editor as data.
- **Streaming:**
  - tiles of terrain, objects and simulation streamed around the player;
  - 64-bit world positions with a floating origin;
  - far terrain as generated impostors;
  - streaming budgets shown in the performance overlay.
- **A living world:**
  - traffic, aircraft, ships and pedestrians on routes, at simulation levels of detail;
  - the power grid, water and fuel as real networks across the map (section 5.2), so a blackout is a real network
    event.
- **Rail:** a rail network with stations, yards, junctions and signals, carrying AI trains and the player's.
- **Weather and time:** global weather systems moving across the map; seasons; day and night.

---

## 8. Graphics, sound and performance

### 8.1 Graphics

- **Rendering:**
  - physically based materials;
  - a physical sky and atmosphere;
  - volumetric clouds and fog;
  - global illumination at the engine's best;
  - wet, snowy and dusty surfaces from the weather;
  - night lighting from real lamps on their circuits;
  - GPU-driven, instanced drawing.
- **Quality checks:**
  - still-shot and motion-glitch detection, by the first game's method. There it found the faults but came too late to
    fix them all, so here it is built **before** the renderer and run on every lab (21.7);
  - a temporal anti-aliasing softness test;
  - reference-photo review;
  - all run by hand when the renderer changes, not on every merge.

### 8.2 Sound

- **Synthesis from part states,** as in the first game: firing tables, turbochargers, fans, hydraulics, tyres, wind,
  rain.
- **Validated against a reference set** of free (CC0) recordings per family, with the same measures. Where no free
  recording exists (a 1 MW genset, a crane's hydraulics), physics and published noise figures are the reference.
- **Room and distance acoustics** (cabs, engine rooms, outdoors).
- **Owner review:** rendered samples for the owner to listen to; automated runs stay silent.

### 8.3 Performance engineering

- **Threading and data:** a job system with simulation, rendering, audio, streaming and scripts on worker threads,
  and data-oriented storage.
- **Measuring:**
  - a profiler built in (Tracy, BSD) with frame captures from the agent session;
  - every system's budget shown live in the performance overlay;
  - profiling whenever a system changes, by whoever changed it.

---

## 9. How we work

- **Repository:** a new public repository, trunk-based on `main`, with feature flags for unfinished work. GitHub runs
  the same `just ci` on pull requests for contributors, free for public repositories, without slowing the local loop.
- **CI: one tier, under 2 minutes, on the owner's Mac** with the job cap: format, lint and the small test set (R7).
  No app-boot tests in CI. Heavy checks (glitch sweep, sound renders, profiling) are run by hand when their area
  changes.
- **The owner's build:** a signed app in `~/Applications`, rebuilt on every merge to `main`, with its build stamp on
  screen.
- **Agents:**
  - at most 2-3 at once, each owning a crate or folder;
  - one integration owner;
  - no merge without CI;
  - every claim to the owner verified (a hash checked, a figure measured).
- **Machine hygiene:**
  - one shared build cache;
  - worktrees deleted on merge;
  - a disk budget (stop at 80 % full);
  - the job cap built into the scripts;
  - one heavy build at a time, at low priority, so the Mac stays usable for play.
- **Documents:** one living design document plus short decision notes (R16).
- **Definition of done for a system:**
  - a documented model with sources;
  - a few tests of its physics against a hand calculation or published reference;
  - within its budget in the performance overlay;
  - played and reviewed.

  This is far lighter than the first game's: no mutation testing, no coverage targets, no golden traces, no fuzzing
  except where the game parses files players share.
- **Definition of done for a vehicle or mission:** it plays like its real counterpart when the owner drives it. No
  tests.

---

## 10. Roadmap

The build roadmap, every step from now to release drawn from the designs, is [`docs/roadmap.md`](roadmap.md).

Each phase ends on measured exit criteria, not dates. Nothing in a later phase starts before the earlier phase's exit
criteria are met.

| Phase | What | Exit criteria |
|---|---|---|
| 0. Foundations | Repository, Bevy pinned, CI, build stamp, the owner's build in `~/Applications`, the performance overlay, **the agent player** (13.3), GitHub Issues; the fidelity contract; the design document skeleton | CI green in under 2 min; the app opens to an empty scene with the stamp and overlay; the agent player opens it, presses keys, sees the screen and files a test issue; contract signed off |
| 1. Simulation core | The multibody solver, network solver and terrain contact, headless, with the forge and agent session | A handful of core tests pass: a pendulum chain, a boom's stress by hand, a three-phase fault, a hydraulic circuit, a tyre and a track on loam against Wong; 10,000 bodies within budget in the overlay |
| 2. Catalogue v1 and builder | 150 parametric families with generated meshes; the builder (placement, splines, lofted panels, sub-assemblies, bench testing); renderer baseline | A pickup chassis, engine, driveline and body built in the builder by hand; meshes instanced; frame budget held |
| 3. Vertical slice | **The Pickup**, built in the builder only, on a 16 × 16 km generated test region with one town: drive, wire, break, repair, refuel, one job, sound against references, final visual quality | Owner plays it and signs off; every budget held with 100 vehicles in the overlay |
| 4. World at scale | The generation pipeline, streaming, the 128 km region, weather, traffic at simulation levels of detail | Drive edge to edge without a hitch; streaming and memory budgets; 1,000 vehicles in view, 10,000 in the world |
| 5. Breadth | The SUV, gensets and load banks, the piston helicopter, the five-axle crane, the crawler excavator, the 1 MW set, boats, aircraft and a train: each a save file from the catalogue | Each plays like its real counterpart when the owner drives it; no new solver code per vehicle |
| 6. Gameplay | Jobs, career, missions (the airport blackout among them), fleet, photo mode, replays, on foot | Missions playable start to end, as the owner plays them |
| 7. Release | Polish, performance, accessibility, save stability | Release criteria agreed with the owner |

---

## 11. Decisions (owner, 2026-12-10)

1. **Engine:** Rust + Bevy, pinned to one version and upgraded on our schedule.
2. **Map at launch:** 128 × 128 km (about 16,000 km², 80 times the first island), built so it can grow to 512 km.
3. **Platform:** Mac only until release, with portable code.
4. **Multiplayer:** single-player only. The simulation carries no networking or replication, and nothing is built
   for co-op.
5. **Scripting language:** Luau for in-game computers, plus a visual node editor for simple logic.
6. **Name:** Kinetic, in a new repository. The first game's repository is renamed (for example `kinetic-legacy`) and
   kept read-only as the reference for its tested physics models.
7. **Hardware and tests:** the owner's Mac only, with light CI under 2 minutes and the job cap. Tests are kept to the
   minimum needed (R7): none for ready-built vehicles.
8. **Sound references:** free (CC0) recordings only, used for comparison and never shipped.
9. **Open source:** a public repository on the owner's GitHub (`kinetic`). The code is MIT OR Apache-2.0; the
   assets, world data, content and the name "Kinetic" are reserved (`ASSETS-LICENSE.md`). The first game's
   repository is `kinetic-legacy`, private and archived.
10. **A fast loop above all:** in the first game, test runs and checks took about 70 % of the working time. Agents
    compile and test only what they changed while working; `just ci` runs once before a push and stays under 2
    minutes. The first measurement: 6 s.

---

## 12. The game's design (owner, 2026-12-10)

### 12.1 Physics

| Topic | Decision |
|---|---|
| Damage | Soft-body panels and frames that dent and bend, plus parts breaking at their real strengths; full deformation near the player only (5.3a) |
| Wear | Real wear at real rates with light upkeep: a full service is quick, but ignoring it causes failures (5.3b) |
| Vehicle kinds at launch | All four: land (wheels and tracks), air (rotorcraft and fixed wing), water (boats and ships) and **rail (trains, new)** |

### 12.2 The builder

| Topic | Decision |
|---|---|
| Feel | Free placement at any angle with snapping (1 mm to 1 m), parametric parts stretched to size, cables, hoses and pipes drawn as curves, body panels shaped by curves (6.2) |
| System depth | Everything real, as in the first game: an unwired input does nothing. With helpers: auto-route a cable or hose between two ports, ready-made sub-assemblies (an engine with its starter, alternator and cooling), and a live diagnostics view that shows why something does not work |
| Cost and place | Sandbox: unlimited parts, build anywhere. Career: parts cost money; you build in workshops, hangars and docks you own, and their size limits what you can build |
| Sharing and mods | Vehicles and sub-assemblies shared as files, **plus full modding**: mods add part families, maps and missions. Parts as data (R5) and Luau make this natural. The mod interface is versioned and documented, and kept stable once released |

### 12.3 Game mechanics

| Topic | Decision |
|---|---|
| Career loop | A contract-work company: haulage, lifting, digging, power, rescue, flights, shipping and rail freight. Earn money; buy land, workshops and parts. You do the work yourself (no hired drivers). Missions such as the airport blackout are large special contracts |
| Time | Real time by default; sleep or wait to skip time; fast travel only between places you own, paying to move your vehicle there |
| On foot | Fully hands-on: walk, climb ladders and steps, open doors, use tools in your hands (meter, torch, wrench, jump leads, fuel nozzle), work switches and levers in place, carry small items. No hunger or thirst |
| Living world | AI cars, trucks, trains, planes, ships and people on routes. A real power grid, water and fuel supply across the map that fails in storms (outages, floods, landslides), which your contracts fix |
| Controls | Keyboard and mouse only, fully rebindable. No gamepad, wheel or joystick support at launch |
| Realism | Real by default, with optional assists that are real devices where possible (an automatic gearbox, an autopilot, a hover-hold), plus on-screen hints for start procedures. All can be switched off |
| Camera | First-person cab view with your hands on the real controls as the main view; a chase and orbit camera outside; a free camera for building and photos; cameras you place on vehicles, shown on their screens |

### 12.4 World

| Topic | Decision |
|---|---|
| Setting | A fictional temperate coastal region, 128 × 128 km: a coast with islands, a mountain range with snow, rivers, forests, farmland, a city, towns, industry, ports, two airports, rail lines and highways. Four seasons; storms, fog, snow in winter |
| Changing the world | Terrain deforms everywhere: digging, grading, filling, ruts, snow. In career you buy land and place buildings, roads and infrastructure from a catalogue (workshops, sheds, fuel tanks, power lines) |
| Graphics range | Tuned for the owner's Mac only for now (Mac mini, Apple M4, 16 GB, 1080p display): High at 60 fps. The range of supported Macs is decided later |

### 12.5 What these choices add to the roadmap

- **Phase 1:** deformable panels driven by the structure's stresses (5.3a), wear models (5.3b), and rail
  wheel-to-rail contact.
- **Phase 2:** the builder's auto-routing, sub-assemblies, diagnostics view and the rail families.
- **Phase 4:** the rail network, infrastructure networks across the map with storm failures, and terrain deformation
  everywhere with saving of changed tiles.
- **Phase 6:** the contract company, land and building purchase, time skips and paid transport, assists, and the mod
  interface with its documentation.

---

## 13. Core first and bug-free, and working without the owner (owner, 2026-12-10)

The owner's words: "we build the core things first and make them bug free. The mistake in the previous game was
that we did one thing, then later we were fixing a lot of bugs in it and a lot of issues."

### 13.1 The rules

| Topic | Decision |
|---|---|
| When a core system is done | Zero open bugs on it, its handful of physics tests pass, it holds its budget in the performance overlay, and it has passed its lab (13.2). Nothing is built on a core system before that. The core systems are the solver, the networks, terrain and contact, the builder and the renderer |
| Bugs found later | Bugs first, always: any known bug in a finished system is fixed before new feature work continues. A core-physics fix starts with a failing test; a content bug is fixed and checked by playing |
| Agents at once | One at a time through the core phases (0-3), so there are no conflicts and every change lands in order. From Phase 4, up to two in separate areas |
| Bug tracking | GitHub Issues on the new repository, one label per core system. Sign-off needs zero open issues on that system. The agent player files issues itself (13.3) |
| File and interface stability | Formats change freely until Phase 3. From the Pickup slice on, saves and vehicle files are versioned and upgraded automatically, so builds and saves keep working. The mod interface becomes stable at release |
| Builds and reports | The owner's app in `~/Applications` updates whenever a step lands on `main`, with a short plain report: what changed, what to try in which lab, and the open bugs |

### 13.2 Labs

Each core system has a small lab scene in the game, built with it:
- **Physics lab:** stacks, chains, ropes, hinges, a boom under load, collisions and breakage.
- **Networks lab:** wire batteries, lamps, motors, pumps and valves, and watch voltages, currents, pressures and flows
  live.
- **Terrain lab:** dig, grade, drive, sink, ruts, snow and mud.
- **Builder lab:** build, route, stretch, shape and bench-test.
- **Render lab:** the materials, lights, weather and times of day side by side.

A lab is passed when the agent player has played it clean (13.3). The owner plays it when available. Anything the
owner finds reopens the system.

### 13.3 The agent player: working without the owner

The owner is not always available, and work must continue without them. The agent player is built in Phase 0, before
any game system, and grows with each one.

- **It acts exactly as a person:**
  - it sees only rendered frames;
  - it presses keys, moves and clicks the mouse, and scrolls, through the same input path a person's keyboard and
    mouse use;
  - it has no side door into the simulation, so anything it can do, a player can do, and anything that blocks a player
    blocks it.
- **It looks and judges:**
  - it reads the screen as a person does: it sees what is on screen, reads the HUD and the in-game screens, and
    notices a mesh that is stretched, flickering, floating, missing or inside out, a light leak, a hole in the
    terrain, a part through another, a vehicle shaking, a door that will not open;
  - automatic detectors back it up: the still-shot and motion-glitch detectors from the first game, plus frame-time
    spikes.
- **It plays like a skilled player:**
  - it goals-plays each lab and the vertical slice: builds a vehicle in the builder from scratch, starts it by the
    real procedure, drives the route, works the crane or excavator, refuels, repairs, completes a contract;
  - it also explores freely, trying what a curious or careless player would: wrong order, abuse, edge of the map,
    pressing everything.
- **It reports like a tester:** for every problem it files a GitHub issue with:
  - the build stamp;
  - the steps to repeat it;
  - the frames, and a short clip;
  - its position and the time of day;
  - what it expected and what happened.

  It re-plays each fix to close the issue.
- **It runs while the owner is away:**
  - each landed step gets a play session on the owner's Mac, silent, at low priority and within the job cap;
  - long exploratory sessions run overnight.
- **Its record:** its session logs and clips are kept per build, so the owner can watch what it saw.

Its verdict is the sign-off when the owner is not there. The owner's own play, whenever they have time, outranks it.

### 13.4 Autonomy

- **The plan is the mandate.** Agents carry the work forward phase by phase without waiting for the owner.
- **They stop only for:**
  - a decision only the owner can make (spending money, the game's direction, anything outward-facing such as
    publishing);
  - a problem that cannot be resolved within the plan's rules.
- **Those go in the report,** and work continues on anything not blocked.

---

## 14. See everything flow and move: no magic, anywhere (owner, 2026-12-10)

The owner's words: "The previous game did not have a good visual way to see how electricity is flowing or how fluids
are flowing, like hydraulics. I want to be the best at it. If an engine is rotating the propeller or driving
something, or a motor driving something, we should see the shaft rotating, gears rotating like real life, not magic.
I don't want any, and I mean it, any magic in this game."

This is a core pillar, built into the core systems from Phase 1, not added later.

### 14.1 No magic

- **Every effect has a placed cause.** Torque reaches a propeller only through placed shafts, couplings, gears, belts
  or chains. Power reaches a lamp only through placed cables. Pressure reaches a cylinder only through placed hoses
  and valves.
- **Every visual is the solver's own value.** A turning gear is drawn at its body's simulated angle. A flowing
  particle moves at the conductor's simulated speed. Nothing is animated separately from the physics. So if something
  looks wrong, the physics is wrong, and the agent player can see it.

### 14.2 Moving parts, seen as they really move

- **Parts that turn and move:**
  - shafts, couplings, universal and constant-velocity joints;
  - gears with meshing teeth at their true ratio and tooth phase;
  - belts and pulleys, chains and sprockets, clutches;
  - differentials, propellers, rotors, fans, pumps and alternator pulleys;
  - winch drums with rope paying out, valve spools, cylinder rods, pistons.
- **Seeing inside:** a cutaway or X-ray view shows the insides of gearboxes, engines (crank, rods and pistons at their
  crank angle), pumps and valves, in motion.
- **Fast motion stays readable:**
  - motion blur at real speeds;
  - an optional slow-motion and strobe inspection mode, which slows the simulation's clock, never fakes the motion.
- **Everything seen works (owner, 2026-12-22).** The owner's words: "any engine, motor and any torque mechanical thing in
  this whole game if player sees it, it needs to be fully working animated like shafts, belts etc everytihng". So:
  - no visible mechanical part stands still while its physics turns, slides, bends or runs, and none moves while its physics
    stands: a stalled engine's fan stops, a slipping belt lags its pulley, a sheared shaft turns on one side of the break only;
  - no visible part moves by an animation of its own: where a part a player can see has no motion in the physics yet, the
    physics is built, or the part is not drawn;
  - it holds for every machine in the game, whoever drives it and wherever it stands: the player's, traffic, work sites,
    pumps, trains, ships and aircraft. Far off a part may be merged or left out once it is too small to see moving
    (`docs/design/lod-systems.md`), never drawn still;
  - a round smooth part carries something by which its turning shows, as real ones do: a keyway, bolt heads, a balance mark,
    a belt's print, a joint's yoke.

### 14.3 Flows, seen

- **The flow view** is one key that makes bodies translucent and shows every network running live:
  - **Electricity:** cables carry moving pulses whose speed shows current and whose colour shows voltage class, with
    direction from the solver's current. AC shows as alternating pulses per phase. Overloaded conductors glow with
    their temperature.
  - **Fluids:** hoses and pipes carry moving particles at the fluid's simulated velocity, coloured by fluid: hydraulic
    oil, fuel, coolant, lube, water, air. Pressure shows as brightness. Cavitation and air in a line show as bubbles.
  - **Heat:** a thermal overlay shows real temperatures: exhaust, radiator, brakes, motors, cables.
  - **Signals and data:** wires flash with their state, and bus messages travel along the bus.
- **Always-on cues without the flow view:** a sight glass shows its level, gauges read real values, a hose stiffens
  under pressure, a cable sags by its weight, and a leak drips at its rate.
- **Point and read:** hovering a cable, hose, shaft or port shows its live values: V, A, W; bar, L/min, °C; rpm and
  N·m.
- **Diagnostics:** the builder's diagnostics view (12.2) uses the same visuals to show why something does not work:
  an open fuse, a closed valve, a slipping clutch.

### 14.4 Performance and look

- **Rendering:** flow particles and pulses are drawn on the GPU, instanced along each conductor's curve, with levels
  of detail by distance. Their cost is a line in the performance overlay.
- **Clean room:** the look is our own design: clear, beautiful and readable.

### 14.4a The most beautiful way to see what is going on (owner, 2026-12-11)

The owner's words: "The visual way of seeing gases, oils, electricity and everything else that exists in the game, I
want it to be the most beautiful looking and the best. Same for mechanical links like engines, basically everything
that exists in this game, so the user can see what's going on."

The flow view is a showpiece of the game, art-directed to the same bar as its graphics (section 21). Every visual
still comes from the solvers' own values (14.1): beautiful, never fake.

- **The ghosted vehicle:** bodies fade to glass with soft edge outlines, so the systems inside read clearly against
  them, lit by the scene's real light.
- **Electricity:**
  - a glowing core inside each translucent cable, with energy pulses travelling at a speed and density set by the
    current, and a hue set by the voltage class from one palette that colour-blind players can read;
  - AC shimmering per phase; busbars, windings and battery cells lighting as current flows; a battery showing its
    charge level and whether it charges or discharges;
  - real arcs and sparks at a short, a breaker opening or a blown fuse.
- **Liquids:** the real fluid rendered flowing inside clear hoses and pipes, in its real colour (amber hydraulic oil,
  pale diesel, coolant, engine oil, water):
  - smooth when the flow is laminar, swirling when it is turbulent (from the Reynolds number), bubbles where it
    cavitates or carries air;
  - pressure as a soft glow and a taut look in the hose; tanks with their free surface sloshing;
  - cylinders filling chamber by chamber as the rod moves; valve spools opening and the passages they connect lighting.
- **Gases:** intake air, exhaust, compressed air and gas fuels as translucent volumetric wisps moving at their real
  speed, coloured cold blue to hot orange by temperature; a turbocharger's compressor and turbine flows; air-brake
  reservoirs filling.
- **Heat:** real incandescence where parts get hot enough (an exhaust manifold glowing dull red under load), heat haze
  above hot parts, and an optional thermal-camera palette.
- **Mechanical power:**
  - a travelling band along each shaft whose brightness shows the power it carries, from the engine to the wheels;
  - gear teeth highlighted where they mesh; belts and chains showing their tight side; a slipping clutch glowing
    with the heat it makes;
  - the engine cutaway: pistons, rods, valves, the fuel spray and each cylinder's combustion flash in its real firing
    order and timing.
- **Following the energy:** select a wheel, a lamp or a cylinder and the whole chain feeding it lights up, back to the
  fuel tank or the battery. An optional power overlay shows the kilowatts at each stage and the losses turned into
  heat at each part, so efficiency is visible.
- **Readable at a glance:** one key cycles the systems (all, electrical, fluids, gases, heat, mechanical), dimming the
  rest; labels and legends in the shared typeface (22.2) stay minimal and sized to the camera's distance.
- **The bar:** flow-view beauty shots join the set in 21.4 (an engine running in cutaway, a crane lifting with its
  hydraulics shown, a genset taking load, a cold start at night), reviewed by the owner at each gate. The agent
  player's checks (14.5) prove each visual matches the solver. It holds its line in the performance overlay on the
  100,000-part vehicle (17.1a).

### 14.5 In the roadmap

- **Phase 1a:** the solver supports ratio couplings (gear pairs, belts, chains, differentials). The physics lab has a
  gear train turning visibly at its true ratios.
- **Phase 1b:** the networks lab is built around the flow view (electric, hydraulic, fuel and coolant flows seen
  live), with point-and-read.
- **Phase 2:** every drivetrain and fluid-power family in the catalogue is drawn moving: gears, belts, chains,
  shafts, cutaways.
- **The agent player checks it:** two screenshots a known number of frames apart must show each moving part turned
  by its simulated amount, and each flow moved in its simulated direction. It covers every kind of moving part and fails
  one that stands still: the moving test, CK-11 (`docs/design/look-stability.md` §4.4; owner, 2026-12-22).

---

## 15. Parts: the best possible design (owner, 2026-12-10)

The owner asked for honesty: the first game's parts were badly designed. They were.

### 15.1 What was wrong with the first game's parts

The evidence comes from its repository.
- **Hidden lead to make the masses right.** The parts did not add up to real vehicles, so hidden ballast made up the
  difference: 17.7 % of the Pickup's mass, 13.4 % of the SUV's and 18.5 % of the crane's (`ballast_ratchet.txt`). A
  part's mass was not its material and shape.
- **Boxes with pictures on them.** A part was an axis-aligned box on a 5 cm grid with a mesh laid over it. The two
  disagreed: the excavator's counterweight collided 0.27 m beyond what was drawn, and the bucket bore load on a box
  where the real one is curved.
- **Parts named after one vehicle:** `crane_boom`, `crane_cab`, `crane_chassis`, `coupe_body`, `aircraft_cabin`,
  `front_plate_excavator`, `bucket_lip_excavator`. Most of the 751 meshes served one vehicle each.
- **Two ideas for one thing.** A "part" (a box) and a "device" (one of 203 behaviours in an enum) were separate
  concepts, joined by hand.
- **Connections were rules, not objects.** Mount ports "joined the port they met, else bolted to the face they
  touched". Wiring was text lines between labels. Harness routes were baked by a script. Nothing about a connection
  could be seen, chosen or rated.
- **No real standards.** Sizes and ratings were picked per vehicle, not from the sizes real components come in.
- **No visible function.** Gears, belts, pumps and valves did not move; flows were invisible.
- **No single look.** Detail and style varied part to part, made in different tools by different passes.

### 15.2 The parts standard

Every part family meets all of this before it enters the catalogue.

1. **A real component.**
   - It has real dimensions and real geometry.
   - Its mass, centre of mass and inertia are computed from its geometry and materials, never typed in.
   - Vehicles reach their real masses with no ballast at all. Each family's mass model is checked once against a real
     datasheet component of its kind.
2. **Real standards and sizes.** Families take their sizes from the standards real parts are made to, with the common
   sizes as presets and free values in between where reality allows:
   - beam and tube profiles (EN 10365, EN 10219);
   - pipe and hose sizes and pressure classes (ISO 6162, SAE J517);
   - cable cross-sections (IEC 60228);
   - gear modules (ISO 54);
   - roller chains (ISO 606);
   - belts (ISO 4184);
   - hydraulic cylinder bores and rods (ISO 3320);
   - bolts and threads (ISO 261);
   - tyre sizes (ISO 4000, ETRTO);
   - battery and connector types.
3. **What you see is what collides.** Collision shapes are generated from the same parametric source as the drawn
   mesh, by convex decomposition. They never differ by more than a small stated tolerance.
4. **One concept.** A part is its geometry, its materials, its connections and its behaviour components, in one data
   file. No separate device list.
5. **Typed, visible connections.** Every connection is a real interface with a type and a rating:
   - a shaft spline or flange of a size;
   - an electrical terminal of a stud size and current rating;
   - a fluid port of a thread, size and pressure rating;
   - a structural bolt pattern or weld.

   Connections are drawn, snap together only when compatible, and adapters are parts. Fasteners, terminals, clamps and
   clips appear where they are.
6. **Ratings that matter.** Each part has its real limits: current, voltage, pressure, speed, torque, temperature,
   load. Exceeding them has real consequences: heat, wear, failure, fire, burst. A datasheet card shows them.
7. **Visible function:**
   - moving parts move (section 14);
   - lamps light from their own current;
   - gauges read their own sensor;
   - sight glasses show their level.
8. **One art direction.**
   - **Materials:** a single library: painted, galvanised and stainless steel, aluminium, cast iron, rubber, plastics,
     glass, copper.
   - **Generated detail:** bevels, fillets, fasteners, weld beads, casting texture, labels and part numbers in our own
     style.
   - **Wear:** wear, dirt and paint layers driven by the part's own wear state.
   - **Detail levels:** automatic.
   - **Review:** each family is shown in the render lab beside reference photographs of real components.
9. **Usable.**
   - The catalogue is organised by system, with search, preset sizes and a part card: specs, mass, ratings, cost and
     a live 3D preview.
   - Sub-assemblies are made of parts and are the same kind of thing players save.
10. **A design sheet before code.** Each family is first written up and reviewed:
    - its real-world references;
    - parameters and their ranges;
    - presets from the standard;
    - connections and their types;
    - the mass model;
    - behaviour components and their sources;
    - the moving parts and how they are drawn;
    - the failure modes.

    Then it is built. Quality comes before quantity: a smaller catalogue of excellent families beats a large one of
    weak parts.

### 15.3 In the roadmap

- **Phase 2:** the parts standard, the connection system and the material library come first. Then the first 150
  families, each with its design sheet.
- **The Pickup slice (Phase 3):** the first proof. It reaches its real mass with no ballast, and every part on it
  meets the standard.

---

## 16. The body designer: free-flowing, curved bodies made in the game (owner, 2026-12-10)

The owner's words: "We have to design a pickup, an SUV and a sports car. Why do we have to go to Blender to design
parts specific to it? Our game should be able to design free-flowing bodies with curves and everything."

They are right, and this follows from R1: **no vehicle's body is ever made outside the game.** The game carries a
real surface designer, good enough for a sports car's curves. It is a core system of the builder with its own lab,
held to the same bug-free gate.

### 16.1 How a body is shaped

This is the way car designers work, made playable.
1. **Curves first.** Draw the side profile, plan and front section as smooth curves over optional reference images
   the player loads (their own sketches or photos; nothing is shipped), with symmetry on. Points snap to the chassis:
   wheel centres, the seat's eye point, the engine's top.
2. **The surface follows.** The tool skins a smooth surface through the curve network.
3. **Refine.** Refine it as a subdivision surface:
   - push and pull a control cage;
   - crease edges for sharp character lines;
   - soften with fillets;
   - add patches for wheel arches, scoops and vents.

   Curvature is shown live (zebra stripes and a curvature colour map) so the surfaces can be made smooth to a
   designer's standard.
4. **Cut it into panels.** Draw split lines on the surface: bonnet, doors, wings, roof, tailgate, bumpers. Each
   becomes a real panel with:
   - a chosen material and thickness (steel, aluminium, glass fibre, carbon fibre, plastic);
   - flanged edges;
   - a real gap to its neighbours.

   Openings are cut for glass, lamps, grilles and handles. Glazing takes any outline on the surface.
5. **Hang and fix the panels as real parts.** Doors, bonnets and tailgates hang on placed hinges with latches, struts
   and seals. Fixed panels bolt or bond to the frame at real fixing points.
6. **Finish it.** Paint, two-tone, decals, trim, chrome and rubber from the material library (15.2). Wear and dirt
   come from use.

### 16.2 The body is physics, not decoration

- **Mass:** each panel's mass is its area × thickness × density, so a carbon body really is lighter.
- **Strength and damage:** panels are shells in the damage model (5.3a). They dent, crease and tear by their material
  and thickness.
- **Aerodynamics come from the shape itself.** Drag, lift and side force are computed from the actual surface, with a
  fast surface-flow method validated against published drag coefficients for body types; no coefficient is typed in.
  A spoiler's downforce, a pickup's drag and a sports car's lift come from what was drawn. The flow view (14.3) shows
  the airflow.
- **Collision:** the body collides as drawn, from the same surfaces (15.2, point 3).

### 16.3 Beyond outer panels

The same tools shape:
- frames (tube frames and roll cages along splines; ladder frames from beams);
- interiors (dashboards, consoles, door cards);
- hulls for boats;
- fuselages, cowlings and fairings for aircraft.

A hull's buoyancy and an aircraft's drag come from its drawn shape too.

### 16.4 Quality and speed

- **Surface maths:** precise surface maths with adaptive tessellation, so curves stay smooth up close and cheap far
  away.
- **Generated detail:** panel gaps, edge rolls and flanges are generated with the bevels and materials of the
  parts standard.
- **Responsiveness:** editing stays interactive at 60 fps on the owner's Mac.

### 16.5 Our ready-builts are made with it

- **The vehicles:** the Pickup, the SUV, a sports car and every other ready-built body are designed in this tool, by
  us, as players would design them.
- **Clean room:** each is our own design to real proportions, never a copy of a real brand's car.
- **Shared like any vehicle:** bodies are saved and shared as sub-assemblies, and players can mod and share them.

### 16.6 In the roadmap

- **Phase 2:** the body designer is a core system with a **body lab**:
  - shape a car from curves;
  - cut panels and hang doors;
  - see its mass and drag;
  - crash it.
- **The vertical slice (Phase 3):** the Pickup's body is made in the body designer.
- **Phase 5:** a sports car joins the ready-builts.

---

## 17. The core stress gate: the biggest creations, at full speed, before anything else (owner, 2026-12-10)

The owner's words: "Until the core physics and simulation is really polished, don't move to the next things. In the
previous game we built the crane and the fps dropped quite a lot, also on very big electrical or other solvers. This
time optimise everything to the max with the most complex and biggest creations, like really big electrical
circuits, hydraulics and other physics. Once we are sure it is optimised to the max, then move forward. And ensure no
bugs remain."

The first game measured the crane only after building it: 20 fps, and an 18.7 ms main-thread frame. This time the
core is measured against creations bigger than any we plan to ship, before a single catalogue part exists.

### 17.1 The rule

**Nothing after the simulation core starts until every scene below meets its budget, every bug found is fixed, and
the agent player has played the stress lab clean.** This gate is part of Phase 1's exit criteria, and it is re-run
whenever a core system changes. A budget is never loosened to pass. It changes only when the owner says so.

### 17.1a The owner's bar: 100 times the first game's biggest creations

The owner's words (2026-12-10): "I will not push you until we have, let's say, 100x bigger circuits and vehicles in
good performance. You can go on and improve and optimise the core game." There is no deadline on the gate; quality
comes first.

The first game's biggest creations, counted from its vehicle files:

| What | The first game's biggest | 100 times that | Scene that proves it |
|---|---|---|---|
| Parts in one vehicle | the crane: 1,028 parts | 100,000 parts | **New scene 8**, below |
| Power cables in one vehicle | the SUV: 128 cables (and 281 signal wires) | 12,800 cables, 28,000 signals | The DC harness (3) at 2x |
| Hoses in one vehicle | the excavator: 85 hoses | 8,500 hoses | Big hydraulics (5) at 16x |
| Circuits on one AC system | the 1,250 kVA set: 83 cables | 8,300 cables | The town grid (4) |

**"Good performance"** means the 100x size runs at 60 fps on the owner's Mac with the renderer's share left free:
simulation at most 8 ms a frame for the scene alone, no frame over 16.7 ms on a switch, a fault or a part breaking off,
and cost growing linearly with size. The 17.3 budgets still apply at each scene's 1x size; the 100x row above is the
extra target, measured in `just stress` as its own tier.

### 17.2 The monster scenes

They are built in code as benches and as an in-game **stress lab**, where the performance overlay shows each budget
live. They are deliberately bigger than anything we plan to ship:
1. **One machine, in two tiers** (decisions §26–§27): scene **A** is a realistic big machine of about **250 dynamic
   bodies** (a welded group counts as one), at most 30 working cylinders and 10 winches, with real ropes and real
   hydraulic networks; **A-monster** is the same machine family grown to about **1,000 dynamic bodies** and 1,200
   joints. Both are crane-scale articulated machines of real machine, including loops, every body and joint with a
   physical reason, plus their ropes as ropes (decisions §23):
   - a carrier on hydropneumatic axle lines and outriggers, a six-section telescopic boom and a slewing ring;
   - a hoist rope over the boom-tip sheave with hook block and a slung load: since round 7 a rope of straight spans
     between its drum, sheave and hook (`kn-rope`, decisions §22), whose spans do not count toward the bodies;
   - 30 working hydraulic cylinders and 10 winches; the carrier's suspension struts (hydropneumatic, as an
     all-terrain crane's) are a system of their own and do not count among them (decisions §25);
   - a lattice fly jib of welded tubes, its faces crossed-laced where a lattice jib is.
2. **A fleet:** 20 scene-A machines working at once (the realistic tier, about 250 dynamic bodies each), and 100
   pickup-scale vehicles (150 bodies, a 300-node harness each) at once.
3. **A huge DC harness:** 10,000 nodes and 20,000 elements: lamps, diodes, motors, relays and fuses. Switches toggle
   every frame.
4. **A town grid:** a 5,000-bus three-phase AC network, unbalanced, with transformers, protection and faults.
5. **Big hydraulics:** a machine with 40 cylinders, 100 valves and 500 hose segments, plus accumulators. Stiff: short
   hoses and a real bulk modulus.
6. **Everything at once:** all of the above in one world, coupled, at the 240 Hz step.
7. **A collapse:** a 2,000-member structure breaking in a cascade.
8. **A 100,000-part vehicle** (17.1a): parts welded into rigid groups that keep every member's stress, about 1,000
   moving bodies, 13,000 cables and 8,500 hoses. Loading it, editing one part, and a part breaking off each re-split
   the groups without a frame over 16.7 ms.

### 17.3 The budgets

They are measured on the owner's Mac (M4, 16 GB), in the installed build, with the machine's load stated. Simulation
time is per rendered frame at 60 fps, all substeps included. It leaves the renderer the rest of the 16.7 ms frame.

**What a budget means** (decisions §27, the parent agent under the owner's delegation, 2026-12-12):
- **In-game wall time.** A budget is wall time on the simulation thread and its pools, measured under the
  **background-load harness**, which stands in for the render thread, audio and streaming as the game runs them.
  With the frame's thread plan the simulation has about **4.0 P-units**, so a budget of *t* ms is **work ≤ 4.0 *t*
  P-core-ms**: the 8 ms frame is work ≤ 32 P-core-ms plus a **serial chain ≤ 6 ms** (12 ms worst: work ≤ 48, chain
  ≤ 8). The gate also reports each scene's idle-bench number beside it, for comparison only.
- **One substep at 240 Hz** is the basis of every budget: four steps a frame. Moving the core's default from four
  substeps to one, wherever the accuracy tests hold, is a core-round item (the spikes ran one substep with every
  accuracy test passing).
- **Work units:** 1 WU = 1 P-core µs of work. The level-of-detail manager's cap is about 32,000 WU on the base M4, a
  constant per chip and quality setting, never measured time (`design/lod.md` §3.3).

| Scene | Average | Worst |
|---|---|---|
| A: one machine, about 250 dynamic bodies, ≤ 30 cylinders, ≤ 10 winches, real ropes and hydraulics | ≤ 3 ms | ≤ 6 ms |
| A-monster: the same family, about 1,000 dynamic bodies (a stress tier) | ≤ 12 ms | ≤ 24 ms |
| 20 scene-A machines, or 100 pickup-scale vehicles | ≤ 6 ms | ≤ 9 ms |
| 10,000-node DC harness, switching | ≤ 0.5 ms a step | no frame over 16.7 ms on a switch or a blown fuse |
| 5,000-bus AC grid, with a fault | ≤ 1 ms a step | no frame over 16.7 ms when a breaker trips |
| Big hydraulics at 240 Hz | ≤ 0.3 ms a step | stable, conserving to 1e-12 |
| Everything at once | ≤ 8 ms | ≤ 12 ms; no frame over 16.7 ms |
| The collapse | ≤ 12 ms (re-set from 60 Hz's 6 ms; decisions §65) | no frame over 33 ms |
| 10,000 loose bodies settling (Phase 1a) | ≤ 4 ms a step | ≤ 8 ms |

**Where the scenes stand** (decisions §58, and for B, F and G §88's M4 run at commit `10e4e3d`; 2026-12-16, under the
background-load harness: `stress-load`, three runs under load, the average their mean and the worst the work's peak,
each frame's least over the runs; 0 faults). Eight of the eleven are met:

| Scene | Average | Worst (work peak) | Met |
|---|---|---|---|
| A | 1.68 ms | 2.46 ms | yes |
| A-monster | 5.28 ms | 7.74 ms | yes |
| B fleet | 6.43 ms (budget 6) | 8.82 ms (9) | no (average) |
| B pickups | 5.86 ms (6) | 11.42 ms (9) | no (worst) |
| C harness | 0.253 ms a step | hitch 2.77 ms | yes |
| D grid | 0.061 ms a step | hitch 3.00 ms | yes |
| E hydraulics | 0.274 ms a step | — | yes |
| F everything | 7.61 ms (8) | 11.39 ms (12) | yes |
| G collapse | 13.25 ms (12, §65) | 25.03 ms (33) | no (average) |
| H pile | 0.27–0.29 ms a step | 6.70–7.66 ms a step (§59) | yes |
| I vehicle | 6.86 ms | 8.01 ms | yes |

Since then (decisions §66–§68, measured on a 4-core cloud machine, so the figures above stand until the M4 measures
again): G's split steps now give the extra substeps only to the few fast-spinning bodies and those around them, which
made a split step about 15 % cheaper on one thread (0.85); whether G's worst frame is now under 33 ms needs the M4.
The crane's solve has since been made cheaper in five steps (§73–§74, §77–§79), four of them leaving every result
bit for bit as it was and one (§74, the block Cholesky form) changing only the order of its sums: on one thread the fleet's frame is about 6 % less work, the pickups' about 2 % and F's about 8 %
(§80). Two more (§85, §87) stop the crane's joints flipping on and off their stops: each step now starts its stops
from where the last left them, and the fleet's crane solves fell from 10,480 to 6,440 for 4,800 crane steps, its crane
solve about 10 % less work on the profiler. The M4 measured B, F and G again at `10e4e3d`, after all of these
(§88): F is now met, G's worst frame fell from 35.6 to 25.0 ms, and what is left is the fleet's average, the pickups'
worst frame and G's average.

**Scaling:** each scene is also measured at 1×, 2×, 4× and 8× its size. The cost must grow close to linearly, so a
creation twice as big costs about twice as much, never four times.

**Evidence for scene A's tiers** (decisions §26–§27): a realistic 250-dynamic-body crane ran 0.359 ms a step of physics
alone on Spike R's core, about 1.43 ms a frame before ropes and networks, on one thread or ten
(`docs/research/spikes/a250-RESULTS.md`); a 994-dynamic-body, 30-loop machine ran 1.22 ms a step, 4.9 ms a frame, with
no gain from ten threads (`spikes/a1000-RESULTS.md`); a crane's hydraulics are about 0.12–0.15 ms a step
(`spikes/net-RESULTS.md`, `spikes/net2-RESULTS.md`). The worst columns keep the old two-to-one ratio. The owner's 100×
bar (17.1a) and every other budget above are unchanged.

**A and A-monster re-set** (the parent agent, 2026-12-13; decisions §39): A **3 ms (worst 6)**, was 2; A-monster
**12 ms (worst 24)**, was 5. The `asweep` spike put A's floor at about 1.95 ms a frame with perfect parallelism and
free hand-overs, and 2.4–3.5 ms with this Mac's hand-over cost (about 20 a step at 5–20 µs); A measured 3.85–4.03 ms
quietly over 600 frames with no fault (decisions §38). 3 ms is reachable and keeps the serial passes under pressure.
A-monster's 12 ms scales A's serial floor by its larger blocks and longer chains; it measured 14.5–16.8 ms. Both stay
unmet until measured under them with no fault.

### 17.4 No bugs remain

- **Fuzzing:** random networks and machines are run for hours: floating nodes, zero-length parts, stiffness ratios
  of 1e9, singular circuits and broken loops. They must never panic, produce NaN or explode. Each failure becomes a
  failing test, then a fix.
- **Soak:** everything-at-once runs for four hours with memory flat, no drift in conserved quantities, and frame
  times steady.
- **Determinism:** every scene is bit-identical at 1 thread and at all threads.
- **The agent player** plays the stress lab and every other lab clean, with zero open issues.

### 17.5 How the speed is found

Profile first (Tracy and the overlay), then fix what the profile shows. The known levers:
- **Networks:**
  - fill-reducing ordering (AMD) and supernodal factorisation;
  - factorisation reused while the topology holds, and low-rank updates when a switch or fuse changes it, never a
    full refactor in a frame;
  - independent sub-networks solved in parallel;
  - Jacobian reuse in Newton.
- **Multibody:**
  - articulated trees in parallel;
  - loop and limit rows solved in blocks;
  - wide-lane contacts.
- **Coupling:** the coupling between them is never per element per substep where a block will do.
- **Data and threads:** data laid out for the cache, and work spread across all cores, deterministically.

### 17.6 What "the core" means: everything that simulates (owner, 2026-12-10)

The core is every piece of the game that computes physical behaviour. All of it is finished, stress-tested and
bug-free before the builder, parts catalogue, body designer, world or gameplay start. Each item gets a lab, a few
hand-value tests, its monster scene in the stress gate, and the agent player's clean pass.

1. **The three solvers:**
   - the multibody solver: bodies, joints, contacts, ropes, chains, gears, belts, differentials, structural stress
     and breakage;
   - the network solver: DC, three-phase AC with protection, hydraulics, pneumatics for air brakes, fuel, coolant,
     lubrication, heat, and the data bus's timing;
   - terrain and ground: a deformable height field with materials, terramechanics, digging, ruts, snow and mud.
2. **Contact models on those solvers:** tyres (brush model with pressure, temperature, wear and puncture), tracks,
   and rail wheel-to-rail contact.
3. **Machines:**
   - engines: the per-cylinder combustion cycle, turbocharger, cold start and governor;
   - electric motors and generators;
   - the drivetrain: clutches, gearboxes, torque converters and differentials as solver joints;
   - batteries.
4. **Air and water:**
   - aerodynamics per surface: wings, blade-element rotors and drawn bodies;
   - buoyancy from a hull's immersed volume, waves, propellers and rudders.
5. **Damage and wear:** soft-body panels and frames dented by the structure's own stresses; parts breaking at real
   strengths; wear at real rates.
6. **Weather's effect on the physics:** wind on surfaces; wet, icy and snowy grip; temperature in engines and
   batteries.
7. **The person's body:** walking, climbing and reaching, as a physical body.
8. **Level of detail:** full, reduced and statistical simulation, with energy and state conserved when switching.
9. **The core's machinery:**
   - the fixed step;
   - determinism at any thread count;
   - one `teleport`;
   - saving and restoring the simulation's full state;
   - the performance overlay;
   - the flow view and point-and-read, and moving parts drawn from the solver's own values;
   - the agent player.

**Not the core** (built on it afterwards): the parts catalogue, builder and body designer; rendering and graphics;
sound synthesis; in-game computers; the world, traffic and infrastructure; gameplay.

### 17.6a What the first game missed: each is a requirement of the new core (owner, 2026-12-10)

From an audit of the first game's code, ADRs and audit notes. Each item below is built into the core system named,
with a hand-value test or a lab check, and none is left as a workaround.

- **Solver** (the first game patched Rapier's one-pass solver with workarounds):
  - joints and contacts solved together;
  - true static friction, so a parked machine never walks (the crane walked 4.6 m in 12 minutes);
  - motors and cylinders that push at their end stops;
  - bodies that never sink while asleep;
  - joint stops strong enough that no extra spring is needed (the trailer's roll);
  - no phantom loads on spawning;
  - thin parts (keels, legs) that never sink through terrain;
  - continuous collision that stays cheap.
- **Structure and damage:**
  - parts break from force and their real strength, never a "break speed" set as game balance;
  - joints fail under sustained load, not only from a blow;
  - flexible members, so a chassis twists and a boom deflects;
  - fatigue on every member, not only welds;
  - collision shapes dent with the mesh;
  - holes sized by the force and the material;
  - fire with a heat-release and spread model;
  - broken pieces float, sink and burn by their own physics.
- **Towing:**
  - coupled bodies collide, so jack-knife is a real contact;
  - couplings latch by their geometry;
  - coupling strengths are real ratings;
  - overrun brakes and air service lines work a trailer's brakes.
- **Tyres and ground:**
  - a tyre with real shape and width meets the ground (kerbs, steps), never one ray;
  - truck and car tyres differ by their data;
  - wheels sink and rut soft ground;
  - the whole map can be dug, not only dig sites;
  - track and soil values come from cited sources only;
  - a track can come off its idler.
- **Suspension and steering:**
  - wheels and links are real bodies, giving bump steer, toe change, anti-dive, anti-squat and axle wind-up;
  - suspension parts move with the wheel.
- **Brakes:**
  - brake fluid boils (vapour lock) and fades with heat;
  - wheel-speed sensors measure by their tone ring, not the true slip.
- **Drivetrain and engines:**
  - shafts have torsional compliance and backlash;
  - far vehicles use a reduced model with conserved state, never a giant damper;
  - per-cylinder engines with spark knock, octane and ignition timing;
  - oil ages and gets contaminated;
  - fuel sloshes as a dynamic mass;
  - viscous fans;
  - no ballast anywhere (section 15).
- **Electrical:**
  - the chassis and earth are real conductors, with ground loops, earth resistance and bad-earth faults;
  - inverters make real AC;
  - motors include permanent-magnet synchronous machines with field weakening;
  - batteries are cell by cell, with thermal models, balancing and thermal runaway;
  - contacts arc;
  - street and building lights run on real circuits;
  - signal wires are real parts with length.
- **AC:**
  - electromechanical transients and inrush;
  - rotor angle, so sets synchronise, run in parallel and share load;
  - transformers between voltages;
  - exciters that survive faults as real ones do;
  - fast DC charging;
  - time skips that advance chemistry correctly.
- **Hydraulics and pneumatics:**
  - every line is placed: suction, return, drain, cooler water;
  - oil temperature is simulated, never pinned;
  - jet reactions apply;
  - slewing rings and drums are real geared joints with bearing ratings;
  - hoses and lines burst at their rated pressure.
- **Ropes and cranes:**
  - hooks latch by geometry;
  - slings into slings;
  - rope bending losses;
  - load air drag.
- **Aerodynamics:**
  - drag from the actual shape in every direction, so a crosswind pushes the side area (section 16);
  - rotors with blade flapping, H-force, gyroscopic precession and a real swashplate;
  - vortex ring state with its thrust loss and roughness;
  - airframe and rotor icing;
  - wake turbulence.
- **Water:**
  - frequency-dependent added mass and damping;
  - spray drag;
  - tides, currents and shallow water;
  - wakes acting on other boats;
  - propeller ventilation and water-jet cavitation.
- **Weather:**
  - gusts that vary in space, with shelter by terrain and buildings;
  - lightning that strikes and does damage;
  - rain that affects insulation and air intakes.
- **Sensors:** the IMU, GPS and speed sensors read at their mounting point, with real noise, bias and lag.
- **Level of detail:** far vehicles keep running (engines idle, controllers run, fuel burns), at reduced fidelity
  with conserved state. Traffic is simulated, not drawn points.
- **Determinism:** no dropped steps change results. Results are identical on any thread count.
- **Saves and moves:** saves keep the full state:
  - tread, pressure and cuts;
  - pad wear and fatigue;
  - blown fuses and burnt cables;
  - joint poses and speeds;
  - broken pieces.

  Moving a vehicle keeps its trailer and state. A repair is a repair, never a respawn.
- **Performance** (the first game missed every target): the stress gate (17.3) covers it:
  - the AC network factors sparsely and once per topology, never densely every step;
  - water costs a budgeted share;
  - spawning stays under budget.

### 17.7 In the roadmap

- **Phase 1:** the stress gate for the physics and network solvers is run now, before terrain.
- **Terrain (Phase 1c):** it is built against its own monster scenes from the start: an excavator digging a 100 m
  trench, and 100 vehicles in mud.
- **Phase 1 grows** to cover every item in 17.6 and 17.6a, in this order:
  1. physics and networks gate;
  2. terrain;
  3. tyres, tracks and rail;
  4. machines;
  5. air and water;
  6. damage and wear;
  7. weather's effects;
  8. the person's body;
  9. level of detail.
- **Before Phase 2:** the whole gate is run once more across the entire core.
- **The quality gate** (owner, 2026-12-24): Phase 1 is not left until the engine is "rock solid, extremely good enough,
  and the most performant we can go", even if that takes some weeks more. `roadmap/phase-1-gate.md` says what that means
  in rows that pass or fail, and all of them pass on one commit before CP-3.

---

## 18. A huge catalogue where everything is shaped in the game (owner, 2026-12-10)

The owner's words: "The parts catalogue needs to be huge, and 1000x better than the previous game. Each part should
be thought ahead and polished to the max, bug-free in every way: meshes, connecting with each other. The original
game had so many weird parts, and for each new vehicle we were adding new parts. For example, if there is a window,
you should be able to design custom windows that can be stretched, instead of Blender."

This builds on the parts standard (section 15) and the body designer (section 16).

**The full specification is `docs/catalogue/`** (2026-12-11): 369 families in 33 category files, 178 in Phase 2,
4,090 presets and 114 ready sub-assemblies, with the connection standard, all twenty-one planned vehicles as trees of
modules with no special part, and an audit of the first game's 1,250 parts. It is published as a page with
`tools/plan/catalogue.py`.

### 18.1 No part is ever made for one vehicle

- **The rule:** if a vehicle needs something the catalogue lacks, an existing family gains a parameter, or a new
  general family is designed for every vehicle that could use it. A part for one vehicle cannot be added.
- **One family, every vehicle:** a pickup's window and a bus's window are the same family. A crane's boom and a
  bridge's girder are the same structural families.
- **Proof:** the ready-builts are made only from families, and each family is used by several of them.

### 18.1a Modularity is the main focus (owner, 2026-12-11)

The owner's words: "The previous game did not have modularity, so we had so many parts specifically for each
vehicle. In this game modularity should be the main focus: things should be built with modular parts."

**Everything is built from modules joined through standard interfaces,** from a single part up to a whole vehicle:
- **One rule for what is a separate part:** a part is its own module wherever the real thing is a separately
  replaceable unit that a mechanic would unbolt and swap: a wheel, a window, a seat, a starter, an alternator, a
  pump, a valve, a turbocharger, a radiator, a boom section, a door. What lives inside such a unit (pistons, a
  gearbox's gears, a pump's vanes) is simulated inside its family, not placed by hand.
- **Big things are assembled, never single parts:**
  - an engine is its core (block, heads, crank) plus separate modules for its starter, alternator, turbocharger,
    pumps, filters, intake and exhaust;
  - a crane boom is a base, telescopic sections, a head and sheaves; a cab is a frame, panels, windows, doors, a
    seat, a dashboard and controls;
  - an excavator's arm is a boom, a stick, cylinders, pins, a quick coupler and a bucket.
- **Standard interfaces make modules interchangeable** (15.2, `docs/catalogue/connections.md`): any module fits any
  other with a compatible interface. A gearbox bolts to any engine with a matching bell-housing pattern; a pump to
  any matching drive pad; a bucket to any matching coupler. Adapters exist where real ones do.
- **Modules at every scale:** parts form **sub-assemblies** (a front corner, an engine pack, a cooling pack, a
  battery box, a cab), sub-assemblies form vehicles, and any sub-assembly can be saved, shared and placed as one
  piece, then opened and changed.
- **Never tedious:** fine details that are not separate units (bolts, clips, brackets for a cable) are generated by
  the parts that need them, and ready-made sub-assemblies get a player going fast (22.5).
- **The test:** every planned vehicle is built only from catalogue modules, with no part made for it
  (`docs/catalogue/coverage.md`), and swapping a module (a bigger engine, a different gearbox, another bucket) works
  wherever the interfaces match.

### 18.2 Everything is shaped, nothing is a fixed mesh

The owner's words (2026-12-11): "In games, if you have to put a window you can scale it and put it around the blocks
you want. In our game we had windows in fixed sizes for the crane and other vehicles. Same for engines and gearboxes,
fixed sizes and types, and a lot of other parts." The first game's files confirm it: 28 window parts (among them
`crane_cab_windscreen` and four separate `suv_door_glass` parts), 16 engines (`engine_crane`, `engine_excavator`,
`engine_genset`...) and 17 gearboxes (`gearbox_crane`, `gearbox_truck`...). Each of those groups becomes **one
family**, stretched and shaped in the builder: drag handles, draw an outline on any surface, dial in cylinders, bore,
stroke and gear count. Snapping to standard sizes is offered, never forced, and parameters stay within real limits.

A part is never a scaled mesh. Changing a parameter regenerates it, and its features stay real: bolt spacing,
hinges, ribs and fins repeat at their real pitch, wall thicknesses stay real, and fasteners keep their size.
Examples:
- **Windows:**
  - any outline, on a flat or curved surface (drawn on a body, section 16);
  - glass: laminated or toughened, with a thickness and a tint;
  - frame and seal profiles;
  - how it opens: fixed, sliding, hinged, drop-down with a regulator, pop-out.
  - Heating elements, wipers and washers are parts on it.
- **Doors and hatches:** any outline cut from a body, with hinges, latches, handles, checks, seals and regulators.
- **Tanks:** any shape fitted to the space, with baffles, fillers, sender units and drains; liquids slosh.
- **Structure:** plates of any outline and bend, brackets, gussets, frames and cross-members cut and welded as drawn.
- **Lamps:** any lens outline and housing around standard emitters (bulbs and LEDs), lit by their own current.
- **Grilles and vents:** any outline with a chosen pattern.
- **Splines:** ducts and exhausts drawn as splines with real bends.
- **People's parts:** steps, ladders and handrails sized to the person (section 12.3).
- **Interiors:** seats, dashboards and trim shaped in the body designer.

### 18.3 Huge, by covering reality

- **Size from parameters:** "huge" comes from families that each cover their part's full real range: every beam
  profile, every cable size, an engine from 2 cylinders to a V12. It never comes from thousands of one-off meshes.
- **Targets:**
  - about 150 families in Phase 2;
  - 300 or more by release;
  - a large library of ready sub-assemblies: engine packs, corners, cabs, cooling packs, battery boxes.
- **Coverage check:** every real vehicle class in the plan (cars, trucks, cranes, excavators, gensets, helicopters,
  aircraft, boats, trains) can be built from the catalogue.

### 18.4 Polished and bug-free: the family validator

Every family is checked across its whole parameter space, at its corners and at thousands of random points, by one
automatic validator:
- **Meshes:**
  - watertight and manifold, with no self-intersections;
  - bevels and fillets that never invert at small sizes;
  - correct normals, tangents and UVs;
  - consistent detail levels.
- **Collision:** within the stated tolerance of the drawn mesh.
- **Mass:** positive inertia, matching the geometry and materials.
- **Connections:**
  - each lies on the surface, facing the right way;
  - compatible connections mate exactly, with no gap and no overlap;
  - incompatible ones refuse.
- **Physics:** the behaviour components stay stable over the whole range. There is no setting that explodes.

The validator runs on every changed family in CI and on the whole catalogue at each phase gate. In a **parts lab**,
the agent player then:
- stretches every family through its range;
- connects families together;
- looks at each beside reference photographs of real components.

It files anything weird.

### 18.4a Beautiful and consistent: one design language for every part (owner, 2026-12-10)

The owner's words: "The wiring looked really bad visually, same for pipes and other things. I want really good
meshes, same for buttons in interiors, or lamps. Basically I want really beautiful, consistent and really thoughtful
design for each and every part, plus wires, pipes, buttons, everything."

In the first game, cables were plain tubes that kinked, floated and passed through parts, with no connectors or
clips. Pipes had no fittings, and buttons and lamps were simple boxes. Every part was styled on its own.

**One design language, applied by code.** Consistency comes from shared generators that every family uses, not
from careful hand work on each part:
- one style guide: edge bevel and fillet radii scaled to the part's size, one fastener set, one material and finish
  library, one colour palette, one typeface and one icon set for every legend, label and screen;
- real small details on every part: bolt heads, seams, weld beads, rubber boots, casting marks, labels and wear,
  kept at every detail level a player can see them;
- **a lineup render:** every family shown side by side in one scene, so any part that looks out of place stands out.

**Cables and harnesses** are built like real ones:
- the conductor size sets the real diameter, and insulation colours follow the wiring standards;
- cables bundle into looms with tape, braided sleeve or corrugated conduit, held by clips and P-clamps at real
  spacing, and pass through panels in grommets;
- smooth curves that respect the minimum bend radius, sag under gravity between clips, and never pass through a part:
  routing goes around geometry;
- real ends: ring and spade terminals, multi-pin connectors with their boots, fuse and relay boxes.

**Hoses and pipes:**
- hydraulic hose at its real outside diameter for its size and pressure class, with crimped fittings, a minimum bend
  radius, no twist, and protective sleeves where it rubs;
- rigid pipes bent as a pipe bender bends them, with straight runs between bends and flare, compression or flange
  fittings;
- coolant and fuel hoses with their clamps; exhausts with flanges, gaskets and heat shields.

**Controls:** buttons, switches, knobs, levers, pedals and gauges are one family set:
- real travel, detents and press animation, driven by the control's actual state;
- legends backlit by their own current; consistent sizes that suit a hand;
- gauges and screens with crisp faces in the shared typeface.

**Lamps:** lens, reflector and LED or bulb arrays modelled as they are built, lit only by the current reaching them,
with a real light output in lumens that the renderer uses.

**The quality bar:** each family's design sheet (15.2) has reference photographs of real components. The parts lab
shows each part close up on a turntable, at three distances and under day, night and workshop light, beside its
references. The agent player files anything ugly, inconsistent or unlike the real component as a bug with a
`visual` label, and a family is not done until it looks right.

**Performance:** all of this holds the frame budget on the 100,000-part vehicle (17.1a): cables and hoses are
built from instanced segments with generated detail levels, and fine details fade out at distance.

### 18.5 In the roadmap

- **Phase 2, first:** the parts standard, the connection system, the material library, the family validator and the
  parts lab.
- **With them:** the design language (18.4a), and cables, hoses, pipes, controls and lamps among the first families,
  since every vehicle uses them.
- **Then the families:** one design sheet at a time (15.2, point 10), each passing the validator and the agent
  player before the next.
- **The order holds:** the catalogue starts only after the core is solid (section 17).

---

## 19. Code split deeply: many small crates, feature folders, small files (owner, 2026-12-10)

The owner's words: "Since we are starting the new game, the code should be separated really deeply by crates, so
builds remain really fast, and code should be easy to read: really deeply separated into separate crates, then
feature folders, separate files."

### 19.1 Three levels, everywhere

1. **Crates:** one crate per subsystem, and a large subsystem is split into several crates (19.2). A change in one
   recompiles only that crate and the few that depend on it.
2. **Feature folders:** inside a crate, code is grouped by feature (`contact/broad.rs`), never by kind
   (`utils.rs`, `types.rs`). A module is `foo.rs` beside `foo/`.
3. **Small files:**
   - about 400 lines as the target and 800 as the limit;
   - functions under 100 lines;
   - roots (`lib.rs`, `main.rs`, each folder's `foo.rs`) hold only docs, `mod` lines and re-exports;
   - tests in `foo/tests.rs`.

### 19.2 The crate layers

Dependencies point only downward, and a check in CI enforces it from `cargo metadata`:
1. **Foundation:**
   - `kn-units`;
   - `kn-math`;
   - `kn-sparse` (sparse ordering and LU, shared by every solver);
   - `kn-geom` (shapes and collision geometry over parry).
2. **Solvers, no Bevy:**
   - **Physics:**
     - `kn-body` (bodies, materials, mass properties);
     - `kn-articulation` (Featherstone, integrators);
     - `kn-contact` (broad and narrow phase, manifolds);
     - `kn-constraint` (rows, blocks, colouring, the parallel solve);
     - `kn-structure` (member stress, breakage);
     - `kn-physics`, a thin world over them: step, islands, sleep, teleport, readout.
   - **Networks:**
     - `kn-net-core` (network, Newton, element trait, ports);
     - `kn-net-dc`, `kn-net-ac`, `kn-net-fluid`, `kn-net-heat`, `kn-net-protection`;
     - `kn-net`, a thin facade.
   - **Coupling:** `kn-couple`, physics and networks joined (drives, ports).
   - **Later solvers:** terrain, tyres, engines, aero, water and the rest of the core (17.6), each split the same way.
3. **Game, with Bevy:**
   - `kn-shell` (window, stamp, overlay, settings);
   - `kn-agent-host` (the agent player's side in the game);
   - `kn-camera`;
   - `kn-hud` (point and read, panels);
   - `kn-flowview`;
   - one crate per lab (`kn-lab-physics`, `kn-lab-networks`, ...);
   - later, one crate per game feature.
4. **Apps and tools:**
   - `apps/kinetic`, only `main.rs` wiring the plugins;
   - `tools/kn-play`;
   - `kn-agent` (the protocol).

**Rules:**
- Only layer 3 and 4 depend on Bevy.
- Solver crates depend only on layers below them.
- A new subsystem is a new crate from day one.
- A crate stays meaningful: a few hundred lines or more, split by feature when it grows past a few thousand.

### 19.3 Measured build speed

These are measured on the owner's Mac and recorded in `docs/decisions.md`. Each split is checked against them:
- **One-line change in a lab or game-feature crate:** `just check` under 3 s; rebuild and relaunch with `just run`
  (dynamic linking) under 10 s.
- **One-line change in one network domain:** recompiles that domain, the facade and their dependants only.
- **CI:** `just ci` stays under 2 minutes.

### 19.4 In the roadmap

- **Now:** the existing code is split into these crates before the stress gate. The code is small today, so the
  split is cheap.
- **Every later system** is born split.


---

## 20. A world designed properly: terrain, roads, buildings and trees that look and fit like the real thing (owner, 2026-12-10)

The owner's words: "The earlier world looked mediocre at best: graphics, terrain, trees, roads. Roads were not
connecting properly, meshes were acting weird, buildings looked weird. This time I want you to focus really, at the
core, on designing the world properly."

In the first game the island was drawn in code (1.9). Roads were separate pieces placed to meet, so junctions had
gaps, overlaps and flickering surfaces. Buildings were boxes with textures, terrain was a smooth height map with
blended colours, and trees were repeated meshes. Nothing checked that the pieces fit.

### 20.1 The rule

**The world is designed as one connected system, and checked as one.** Roads, terrain, buildings, vegetation and
water are generated from shared data, so they fit by construction rather than by careful placement. A world
validator and the agent player check every kilometre before anything is called done.

### 20.2 Terrain

- Eroded, geologically shaped landforms (7), with detail down to the scale a person walks on: rock outcrops,
  gullies, banks and ruts.
- **Materials from the ground's real state:** rock, gravel, soil, mud, grass, sand and snow, layered by slope,
  moisture, geology and weather, with height-based blending so stones sit in mud rather than fading into it.
- Cliffs and rock formations as real meshes that blend into the ground, never a stretched texture.
- **No seams:** tiles and detail levels stitch exactly; distant terrain matches near terrain in colour and shape.
- Dug, graded and rutted ground (Phase 1c) looks as good as untouched ground.

### 20.3 Roads

- **One road network**, a graph of splines laid out by road-design rules: real lane widths, curve radii,
  transitions, banking, grades and sight distances for each road class.
- **Junctions are generated from the graph as one connected surface:** crossroads, T-junctions, roundabouts,
  slip roads, interchanges and driveways. Pieces never have to meet by placement, so there are no gaps, overlaps or
  flickering.
- **The terrain fits the road:** cuttings and embankments with real slopes, ditches, culverts, retaining walls,
  bridges and tunnels where the ground demands them.
- Markings, kerbs, verges, signs, barriers and street lights placed by the rules of the road class. Street lights
  are real lamps on the grid (14).
- Surfaces from motorway asphalt to gravel tracks and mud lanes, worn where wheels run.

### 20.4 Buildings

- **Generated by an architectural grammar, then authored:** real storey heights, wall thicknesses, and door and
  window sizes. Windows and doors come from the catalogue's own families (18.2), so buildings and vehicles share
  one design language (18.4a).
- Roofs built from the footprint (hipped, gabled, flat with parapets), with gutters, downpipes, chimneys, vents and
  plant.
- **One regional style**, varied by age, use and wealth: houses, shops, farms, warehouses, factories, a city
  centre. Landmarks such as the base, airports, ports and power plants are authored.
- Buildings sit on real foundations on the terrain, never floating or sunk. Enterable buildings (workshops, the
  base) have interiors.

### 20.5 Vegetation

- **Species chosen by climate, soil and elevation.** Trees are grown by a growth model, so every tree is different
  and has a real form, from saplings to old trees, with seasons.
- Forests with edges, undergrowth, clearings and fallen trees; hedges, fields and crops on farmland; grass that
  bends under wheels.
- Detail levels that fade to impostors without visible pops. Wind moves everything, from the weather's real wind.
- Trees are physical: a vehicle can knock down a sapling and is stopped by an old oak.

### 20.6 Water, coast and towns

- Rivers flow downhill along their beds, at the flow the hydrology gives, with banks, rapids and bridges. Lakes are
  level. The sea has waves, foam and wet shorelines.
- Towns are laid out by zoning: a centre, housing, industry, parking and services. Fences, power lines, pipelines,
  bus stops and signs are placed by rule. Power lines are real network lines (7).

### 20.7 Art direction

- **One visual target:** reference photo boards for each biome, season, weather and time of day, with lighting and
  exposure matched to real conditions, and one consistent colour grade.
- Everything at its real scale.

### 20.8 The quality bar

- **A world validator** runs on every generated tile and on the whole map at each gate:
  - every road connects and is drivable at its design speed;
  - no gaps, overlaps, flickering surfaces, floating or buried objects;
  - no seams between tiles or detail levels;
  - grades and drainage within the road rules.
- **The agent player drives every road and flies over the map,** taking shots by day, night and in each weather.
  It compares them with the reference boards and files anything weird as a bug with a `world` label.
- The still-shot and motion-glitch detectors (8.1) run over these routes.
- All of it holds High at 60 fps on the owner's Mac (12.4).

### 20.9 In the roadmap

- **Phase 1c (terrain):** the terrain's data carries what the look needs: materials, moisture and deformation.
- **Phase 3, the vertical slice:** the 16 × 16 km test region with one town is where the world is designed. It must
  meet this whole section, validator and agent player included, before anything is scaled up.
- **Phase 4:** the 128 km region is generated by the same pipeline. The bar stays the same.
- **The order holds:** the world starts only after the core is solid (section 17).

---

## 21. Visuals among the best-looking games of today (owner, 2026-12-10)

The owner's words: "Same for graphics quality. I asked so many times but we were not able to reach really amazing,
unreal graphics of the world, lighting and everything. I want this game to be one of the best visually looking games
present currently."

The first game never got there. Its own renderer (1.8) spent its effort fixing shimmer, popping and softness. It had
no global illumination, flat materials and simple assets, and nothing compared its look with the best games.

### 21.1 What makes a game look top-tier

Features alone do not do it. The best-looking games combine:
1. **Light:** bounced light (global illumination), soft and contact shadows, a physical sky, and real exposure.
2. **Materials:** surfaces with real roughness, layered dirt, wetness, snow, dust and wear, driven by the simulation.
3. **Density of detail:** many small, real details everywhere (18.4a, section 20), not a few large meshes.
4. **Atmosphere:** aerial perspective, height fog, volumetric clouds, light shafts and beams in rain and fog.
5. **Stability:** no shimmer, no popping, no flicker. A still image and a moving one look equally clean.
6. **Art direction:** one consistent look, matched to reference photographs (20.7).

### 21.2 The renderer's features, on Bevy and Metal

- **Global illumination:** dynamic irradiance probes updated by tracing a simplified scene (signed-distance fields
  or voxels), plus screen-space GI and reflections. Hardware ray tracing (the M4 has it) is used as soon as wgpu
  exposes it on Metal.
- **Shadows:** high-resolution cascaded shadow maps, soft shadows that widen with distance from the caster, and
  screen-space contact shadows for small detail.
- **Sky and weather:** physical atmosphere, raymarched volumetric clouds driven by the weather's real coverage,
  sun, moon and stars, height fog, local fog banks and light shafts.
- **Materials:**
  - layered PBR with detail maps and parallax for ground;
  - wetness, puddles, snow build-up, dust and mud from the simulation's state (weather, wheels, work);
  - car paint with clearcoat and metallic flakes; glass that refracts; brushed metals; light through leaves.
- **Geometry:** dense instancing; detail levels that cross-fade without pops; virtual geometry where Bevy supports
  it on Metal; displaced terrain close to the camera.
- **Water:** an FFT ocean with foam and refraction, river flow, and rain ripples on puddles and surfaces.
- **Night:** every lamp is a real light, shaped by its reflector and lens (18.4a), with thousands of lights shaded
  in clusters; lit lenses and signs glow.
- **The camera:** physically based exposure, filmic tone mapping, bloom, auto exposure, motion blur, and depth of
  field in photo mode. Temporal anti-aliasing with upscaling from a lower internal resolution where that buys time
  for better lighting.

We add the passes Bevy lacks ourselves, in Rust, inside its pipeline, and offer them upstream where it helps.

### 21.2a Exhaust smoke and a living engine, from the engine's real state (owner, 2026-12-11)

The owner's words: "Like in the real world, when a load is put on a generator, an excavator or a crane, we see black
smoke coming from the exhaust pipe. Same for diesel cars climbing uphill when they need torque: really high-pressure
exhaust coming out. I want visually good-looking, realistic smoke, with the engine as well."

**Smoke is an output of the engine model, never an effect switched on by a throttle.** The engine model (17.6,
machines) computes each cylinder's air and fuel, and from them the exhaust's flow, temperature and make-up:
- **Black smoke (soot):** a diesel makes soot when fuel outruns air. That happens when load arrives before the
  turbocharger has spooled up (a genset taking a block load, an excavator digging in, a crane lifting, a truck pulling
  away uphill), with a clogged air filter, a worn injector, or a smoke limiter turned up. The puff grows with the fuel
  excess and clears as boost builds, just as a real one does.
- **White smoke:** unburnt fuel at a cold start, and water vapour condensing in cold or damp air (thickest on a winter
  morning, gone once warm). Coolant burning from a failed head gasket also shows white, with its sweet steam.
- **Blue smoke:** oil burning, from worn rings, valve seals or a failing turbocharger seal.
- **Aftertreatment changes it:** a particulate filter catches most soot, so a modern diesel in good order shows
  little black smoke; a full filter raises back-pressure and power falls; a cracked or removed filter lets the smoke
  through; a regeneration burns the soot off with hot, clear exhaust.
- **Clear but visible exhaust:** high-flow exhaust under hard load as a fast, hot jet with heat shimmer, pulsing at
  each cylinder's firing at idle; a vertical stack's rain cap lifting and chattering with the pulses.

**How it is drawn:**
- volumetric smoke lit by the sun, sky and lamps, with self-shadowing and soft edges;
- density and colour from the soot, oil and water in the exhaust; buoyancy from its temperature; carried and torn by
  the weather's real wind; thinning as it mixes;
- leaving the pipe at the exhaust's real velocity, so a hard pull looks like a jet and an idle like lazy puffs;
- soot slowly darkening the pipe's tip and the bodywork behind it.

**A living engine:**
- the engine rocks on its mounts against its torque, shudders at a cold start, settles at idle and kicks at a hard
  load step; you see it through an open bonnet and feel it in the cab camera (22.3);
- fans, belts and pulleys turn at their real speeds; the exhaust manifold and turbocharger glow under sustained load
  (14.4a); heat haze rises from the bonnet and stacks;
- the sound follows the same state (22.1): the turbocharger spooling, the note dropping under load, the governor
  recovering.

**The bar:** beauty shots of a genset taking a block load, an excavator digging, a crane lifting and a diesel pulling
uphill, compared with real footage of the same events, and reviewed by the owner. Smoke holds its budget with a
fleet of engines working at once.

### 21.3 Performance

- **High at 60 fps at 1080p on the owner's Mac** (12.4), with every render pass's GPU time shown in the overlay
  against its budget.
- An **Ultra** setting for photo mode and screenshots, where frame rate matters less.

### 21.4 The quality bar

- **Beauty shots:** a fixed set of scenes rendered on every renderer change and at every gate:
  - a forest road at dawn;
  - a city street at noon;
  - the coast at dusk;
  - a town at night in rain;
  - a snowy mountain pass;
  - a harbour in fog;
  - a workshop interior.
- **Compared side by side** with reference photographs of the same kind of scene, and with screenshots of today's
  best-looking games in similar scenes. The comparison is to measure the gap; nothing from those games is copied
  (rule 1).
- **Glitch detectors:** the still-shot and motion-glitch detectors (8.1) run on every beauty shot and on the agent
  player's routes.
- **The agent player** files anything flat, fake, flickering or wrong as a `visual` bug.
- **The owner reviews the beauty shots** at each phase gate. They decide when the look is good enough.

### 21.5 Honest limits

- Bevy on Metal has no ready equivalent of Unreal's Lumen and Nanite. Global illumination and dense geometry are
  passes we build ourselves.
- The M4 mini's GPU is roughly a current console's class. The top look on it comes as much from lighting, art
  direction and content as from features.
- If visuals must override everything else, Unreal (section 4, option B) is the alternative, with the costs listed
  there. The engine is the owner's decision (section 11). The simulation is a Rust library either way, so the core
  work now is not lost.

### 21.6 In the roadmap

- **Phase 2:** the renderer baseline: the camera, materials, shadows, sky and the beauty-shot harness.
- **Phase 3:** global illumination, clouds, water, night lighting and weather surfaces, built with the vertical
  slice. The beauty bar is part of Phase 3's exit, signed off by the owner.
- **Phase 4 and later:** the same bar across the whole 128 km region.
- **The order holds:** the renderer starts only after the core is solid (section 17).
- **The steps**, part by part with their checks: `docs/roadmap/look-and-sound.md`.

### 21.7 The best-looking game, and meshes that never flicker (owner, 2026-12-21)

The owner's words: "the graphics of game, the sound design i want it to be the best looking game graphically, with sea
water phyiscs, sky, sun clouds, god days, terrain, basically everyingh + really extremely good looking each part
thoughtfully design + other things as well add these to plan as well". And: "the previous game biggest thing that put me
off was meshes acting wierd and we were not able to fix it properly", "they flciekred".

- **Steadiness comes first.** No flicker, no pops, no mesh out of its place, at any distance, hour, weather or quality
  setting. `docs/design/look-stability.md` gives 23 rules, each with the check that catches a breach and the step that
  builds the check. The flicker test compares consecutive frames of a held scene and of a slow camera move, on every
  lab. It is built now (roadmap 1.43 and 1.44), before any visual work, and a visual change that fails it does not
  land.
- **Every part is designed for how it looks**, not only for how it is drawn: sky, sun, moon, stars, clouds, god rays,
  weather, sea, shore, rivers, under water, ground, mud and tracks, plants, roads, town, machines, paint, glass, dirt,
  damage, people, smoke, fire, sparks, light, night, colour, cameras, replays and interface. Each has its look, its
  method, what in the simulation drives it, its cost and a test of "good enough" (`docs/design/look.md` and its
  parts).
- **Measured, not claimed.** Every part is scored from 0 to 4 against the reference games at each gate, and shown to
  the owner with its score. Targets and honest limits are in `look.md` section 1. The base M4 at 60 fps stays the
  promise; the photographic look is Ultra and photo mode (3.5).
- **Sound gets the same care:** `docs/design/sound-direction.md`.
- **Assets** come from our own generators first, then free sources with recorded licences; anything that costs money is
  the owner's choice (`docs/design/assets.md`).

---

## 22. What else the first game missed: sound, interface, feel, stability and the first hour (owner, 2026-12-10)

The owner was asked what else fell short. Their answers:
- **Sound:** every part was weak. Engines sounded fake, the world was quiet, machines lacked sound, and the mix and
  sense of space were off.
- **Menus, HUD and screens:** weak. They chose a **clean, premium** style.
- **Driving and flying feel:** weak.
- **Loading, saving and crashes:** slow start-up and loading, crashes or hangs, and stutters in play.
- **The audience:** **an easy start, with depth later.**

### 22.1 Sound that sounds real

The first game's sound was checked only against numbers (1.15). This time it is judged by ear as well as measured.
- **Engines:**
  - synthesised from the engine's real state: each cylinder's firing, load, intake and exhaust resonance,
    turbocharger whine and blow-off, gear whine, and mechanical noise;
  - blended with short recorded layers where synthesis alone sounds thin;
  - compared with CC0 recordings of the same kind of engine (8.2) at idle, under load, revving and on the overrun.
- **Machines:** every moving part makes its sound from its own state: hydraulic pumps whining with pressure, relief
  valves hissing, cylinders knocking at their ends, relays and switches clicking, motors and fans, tyres by surface
  (asphalt, gravel, mud, snow), suspension knocks, impacts, and parts creaking, cracking and breaking.
- **A living world:** wind by speed and terrain, rain on each surface, thunder, birds and insects by biome and time,
  distant traffic, trains, aircraft and machines, water and surf.
- **Space and mix:**
  - sound travels with distance, direction, the air's absorption and the Doppler shift;
  - cabs, workshops and rooms sound like their size and material; a closed cab muffles the outside;
  - a mix that keeps important sounds clear (warnings, the engine you drive) without being loud.
- **The bar:** reference comparisons by measure, plus **listening tests:** rendered clips of each machine and scene
  for the owner, played next to real recordings, at each phase gate.
- **What each thing should sound like**, part by part, including structures that creak before they fail, and the
  fallback where synthesis sounds thin: `docs/design/sound-direction.md` (2026-12-22).

### 22.2 A clean, premium interface

- **Style:** like a modern premium car or a top simulator: a minimal HUD, clear type, smooth animation, and
  everything readable at a glance. One typeface and one icon set, shared with the parts' labels and screens (18.4a).
- **In-vehicle screens** look and behave like real equipment: crisp, backlit and responsive.
- **Menus and settings:** fast, clear and complete, with every setting explained, and a preview where it helps.
- **The builder's interface:** direct manipulation, clear handles, and undo for everything. Nothing is hidden
  behind text.
- **The bar:** the agent player and the owner review the interface at each gate. Nothing ships that looks
  unfinished or is hard to read at 1080p.

### 22.3 Driving and flying feel

How it feels in the hands is part of the physics bar, not an afterthought:
- **Weight and grip:** vehicles feel their real mass, grip and suspension. A loaded truck feels heavy and planted;
  a car on gravel feels loose.
- **Controls with keyboard and mouse** (12.3): smooth, responsive steering, throttle and brakes, with real rates
  (a steering rack's ratio, a pedal's travel), never lag or twitch. Optional mouse steering and fine control.
- **The camera:** head movement with acceleration, bumps and turns, inertia, vibration from the engine and road,
  and a real sense of speed. Your hands on the real controls in the cab (12.3).
- **Aircraft:** fly like their real counterparts, with real assists (12.3) that make them learnable.
- **The bar:** handling is compared with published real-vehicle tests (lap and lane-change behaviour, braking
  distances, a helicopter's hover and transitions). The agent player drives and flies the test routes, and the
  owner signs off the feel at the Phase 3 gate.

### 22.4 Fast, stable and smooth

- **Start-up and loading:**
  - the game opens to the menu in under 5 seconds;
  - it loads into the world in under 15 seconds;
  - a vehicle spawns without a frame over 16.7 ms (the first game froze on spawns).
- **Never a crash or a hang:** library code never panics (rule 7); a fault in one system is contained and logged,
  never fatal. A crash report is written if it happens anyway, and every crash becomes a bug with a failing test.
- **Saves:** quick and automatic, written in the background without a hitch, and restoring the world and every
  vehicle exactly (17.6a).
- **No stutters:** worst-frame budgets, not averages, in every scene. Streaming, spawning, saving and shader
  compilation happen off the frame; shaders are compiled ahead of time.
- **Measured as the game runs:** every budget is in-game wall time under the background-load harness (17.3), with the
  simulation on its own thread and one QoS thread plan; an idle-bench figure is reported beside it, never instead.
- **The bar:** the soak test (17.4), plus the agent player's long sessions, with zero crashes and no frame over
  budget.

### 22.5 An easy start, with depth later

- **Minutes to fun:** a new player starts in a ready-built vehicle on a guided first job and is driving within
  minutes.
- **Depth opens step by step:** starting an engine, then fixing a fault, wiring a lamp, plumbing a hose, then
  building a sub-assembly and a whole vehicle. Each is taught by doing, in the world, with real devices.
- **Help at any time:** a diagnostics view that shows why something does not work (12.2), hints for start
  procedures, and a manual for every part.
- **Build kits with step-by-step manuals** (owner, 2026-12-11, an idea seen in another building game and taken only as
  an idea): a kit is a ready sub-assembly delivered as its loose parts with a manual the player flips through while
  building it: a starter-motor circuit, a lamp and relay, a hydraulic cylinder rig, an air-brake circuit, a genset with
  its load bank. Each step shows the next part, where it goes and why, checks it is placed and connected right, and
  ends with the kit working on the bench. Manuals are generated from the sub-assembly's own data, so every kit stays
  true to the catalogue. Kits carry the guided lessons (24.3) and career rewards, and players can author and share
  their own.
- **The full depth is always there** for those who want it from the start.

### 22.6 In the roadmap

- **Phase 1:** the stability rules (contained faults, crash reports) and the feel requirements of the tyre, drive
  and aero models are part of the core, under the stress gate.
- **Phase 2:** the interface style and the builder's interface; the sound engine's base.
- **Phase 3, the vertical slice:** the Pickup is the proof. Its sound, feel, interface, loading times and first hour
  are each signed off by the owner.
- **Later phases** hold the same bar for every vehicle and place.

---

## 23. The heart of the game: systems and the machines that use them (owner, 2026-12-11)

The owner's words: "I really love electrical circuits, hydraulic things, pneumatic air-powered things, then gensets,
excavators, cranes, construction equipment, tractors, PTOs, everything like that. Please make this new game focus
more on these as well."

These are the game's heart. Wherever the plan sets priorities (the catalogue's depth, the order of ready-builts, the
contracts, the labs), these come first.

### 23.1 Deepest systems

- **Electrical:** DC and three-phase AC at every scale, from a lamp circuit to a substation:
  - generators run in parallel and synchronised (a synchroscope, voltage and frequency matching, load sharing by
    droop or isochronous control, reverse-power trips);
  - motors started direct, star-delta, by soft starter or by variable-frequency drive;
  - automatic transfer switches, UPS units, protection relays with real curves and discrimination, earthing and
    earth-fault protection, power factor and its correction;
  - control panels built from real devices (contactors, relays, timers, PLC-style controllers), wired in the builder.
- **Hydraulics:** every real circuit type:
  - fixed and variable pumps, load sensing with a priority valve, pressure compensation, horsepower limiting;
  - pilot-operated controls from joysticks; float, regeneration and load-holding (counterbalance and pilot-operated
    check) valves; flow sharing between functions;
  - open and closed-loop hydrostatic drives; accumulators, coolers, filters and their bypasses; cavitation, aeration,
    heat and contamination as real failures.
- **Pneumatics:** compressors (piston and screw), receivers, dryers and drains, air tools (impact wrenches, breakers,
  grinders), air motors and starters, air suspension, air brakes, and air horns; pressure drops along long hoses,
  water in the lines, freezing in winter.
- **Power take-offs:** gearbox, engine and transfer-case PTOs; tractor rear and front PTOs at 540 and 1,000 rpm with
  shear bolts, slip clutches and overrunning couplers; PTO shafts with guards and real angle limits.

### 23.2 The machines, first in line

The ready-builts already planned (the Pickup, the SUV, the gensets and load banks, the 250 kVA and 1 MW sets, the
five-axle crane and the crawler excavator) are joined by machines built around these systems:
- **a farm tractor** with a three-point hitch (draft and position control), rear and front PTOs, remote hydraulic
  valves and a front loader, and its implements: a plough, a rotary mower, a baler, a power harrow, a sprayer and a
  trailer;
- **construction equipment:** a backhoe loader, a wheel loader (powershift box), a bulldozer, an articulated dump
  truck, a telehandler and a towed air compressor with its tools;
- each is built only from the catalogue (section 18), with no special part and no code of its own (Phase 5).

### 23.3 What players do with them

- **Contracts** (12.3) weighted to these systems: power (supplying events, sites and the blackout mission,
  synchronising sets, restoring the grid after storms), construction (earthworks, trenches, lifting, demolition),
  farming through the seasons, and workshop jobs (diagnosing a dead circuit, a slow hydraulic function or an air leak
  with real tools and meters).
- **A workshop:** benches where circuits, hydraulic and pneumatic systems are built and tested before they go on a
  machine, with pressure gauges, flow meters, clamp meters and an oscilloscope as hand tools.

### 23.4 In the roadmap

- **Phase 1 (the core):** the network solver supports every element in 23.1 (synchronising, protection
  discrimination, load sensing, pilot control, compressible air with condensation). Where an element is new, it
  arrives with its hand-value test and joins the stress scenes.
- **Phase 2:** the catalogue's electrical, hydraulic, pneumatic and PTO families are among the first and deepest
  (`docs/catalogue/`).
- **Phase 5:** the machines in 23.2 come first among the new ready-builts.
- **Phase 6:** the contracts in 23.3.

---

## 24. Good enough for real work, and fun to play (owner, 2026-12-11)

The owner's words: "What I want this game to be is like how NASA used Kerbal Space Program. I want this game to be so
good at electrical, hydraulic, air and other kinds of physics and circuits that people even use it for real work, for
simulating or building things, as well as people playing it for fun."

The aim: an engineer, a technician, a teacher or a student can build a real circuit or machine in Kinetic, trust what
it shows within a stated accuracy, and learn or decide something from it. Players who only want fun never see any of
this unless they look for it.

**Who comes first (owner, 2026-12-11): hobbyists and makers.** People designing their own real projects (a
workshop's wiring, a log splitter's hydraulics, an off-grid solar and battery system, a compressor and its air lines, a
trailer's brakes and lights) and checking them before they build. So the tools that come first are: parts from real
datasheets and common shop-bought components, clear schematics and a parts list to take to the shop, cable and hose
sizing with voltage drop and pressure loss shown, protection that trips when the real one would, and plain-language
warnings when a design is unsafe or undersized. Lessons, fault-finding training and deep engineering exports follow.

**Fun first, depth on request (owner, 2026-12-11):** "It does not mean the game should trouble normal players
about this. No normal player wants to read datasheets; they want to have fun playing the game."
- **Two layers over one simulation.** The physics is the same for everyone; only how much of it is shown changes.
- **The default layer is a game:** parts are picked by plain names and sizes ("small", "truck", "heavy"), sensible
  values are filled in, cables and hoses size themselves when auto-routed, and problems show as a short, friendly
  hint with a fix ("this cable is too thin for the winch: use the thicker one?"). No datasheet, unit table or
  schematic ever appears unless the player opens it.
- **The engineering layer is opt-in:** a setting (and per-part "details" buttons) reveals datasheet fields,
  schematics, instruments, exports and stated accuracy. Players who never turn it on lose nothing: their machines
  still behave correctly, because the depth is in the simulation, not in the menus.
- **The test:** a new player finishes the first hour (22.5) without meeting a number they did not ask for.

### 24.1 Trustworthy models

- **Every model states its accuracy and its limits** in the game's manual: what it captures, what it does not, and how
  far its results can be trusted (for example, "steady-state voltage drop within 1 % of IEC 60364 tables; switching
  transients below 1 ms not modelled").
- **A reference validation suite**, run at every core gate, compares each network element and each multibody model
  with published references and established tools, within stated tolerances:
  - electrical: textbook circuits, IEC 60909 faults (already passing), IEC 60364 voltage drop, cable heating to IEC
    60287, motor and generator equivalent circuits, and SPICE results for the same circuits (ngspice, BSD licensed,
    used only offline as a reference, never shipped);
  - hydraulics and pneumatics: textbook and ISO calculations (orifice flow, line losses, valve characteristics,
    cylinder speeds and forces, compressor and receiver behaviour), and the Modelica Standard Library (BSD licensed)
    as a reference;
  - mechanics: the hand-value tests of Phase 1a, plus published vehicle and machine test data.
- **Real data in, real behaviour out:** a part's settings accept real datasheet values: a motor's rated power, speed,
  efficiency and current; a pump's displacement and efficiency curves; a cable's size, insulation and installation
  method; a valve's flow curve; a battery's discharge curves. A part built from a real datasheet behaves as that
  product does, within the model's stated accuracy.

### 24.2 Engineering tools inside the game

- **Schematics:** every circuit can be shown as a standard schematic, drawn automatically from what is built:
  electrical in IEC 60617 symbols, hydraulic and pneumatic in ISO 1219. Editing the schematic edits the build, and the
  reverse.
- **Instruments:** multimeter, clamp meter, oscilloscope, pressure gauges, flow meters, thermometers and a data
  logger, used on foot as tools and also attachable to any point for live plots.
- **Data out:** logged signals export as CSV; schematics as SVG or PDF; a bill of materials with ratings.
- **Test benches:** any sub-assembly can be put on a bench and driven through a scripted test (a load step, a fault,
  a duty cycle) with its results plotted and saved.
- **Headless runs:** the forge (the game's command line) runs the same simulation without graphics, for parameter
  sweeps and batch tests, from text files that can be kept in version control.
- **Reproducible:** results are deterministic (17.4), so the same file and the same inputs always give the same
  answer, on any Mac.

### 24.3 Learning

- **Guided lessons** built on real tasks: Ohm's law with a lamp, a relay latch, star-delta starting, synchronising two
  sets, a load-sensing circuit, bleeding air brakes. Each uses the same parts and solvers as the rest of the game.
- **Explain mode:** point at any part and it shows the equation it follows and its live values in that equation.
- **Kits:** each lesson can be a build kit with a step-by-step manual (22.5), so learning is building.

### 24.4 Honesty about its use

- Kinetic is a simulator, not certified engineering software. The manual says so plainly, and states each model's
  accuracy (24.1). It is for learning, exploring, prototyping and training, with real decisions confirmed against the
  standards and certified tools.

### 24.5 In the roadmap

- **Phase 1 (the core):** each model's stated accuracy and its reference comparisons join the core's exit criteria.
- **Phase 2:** datasheet-driven parameters in the parts standard; schematic views and instruments with the builder.
- **Phase 3:** the workshop bench and data export with the vertical slice.
- **Phase 6:** lessons and explain mode with the career.

---

## 25. The owner's answers to the design questions (owner, 2026-12-11)

The designs in `docs/design/` raised gameplay and direction questions. The owner answered them on 2026-12-11; anything
not listed was taken as each design recommended, and the owner may override it.

| Topic | Decision |
|---|---|
| Engine | Stay on Bevy, with checkpoints: the first measurement, the Phase 2 gate, a lighting test, the Phase 3 gate. A time-boxed Unreal test only if the owner rejects the Phase 3 look after one round of fixes |
| Look | Photographic realism: natural light, real materials, restrained grading |
| Reference games for beauty shots | Red Dead Redemption 2, Death Stranding 2, Microsoft Flight Simulator 2024, Forza Horizon 5 (compared for quality only; nothing is copied) |
| Flow view | The vehicle turns to clear frosted glass; a dark smoked look is a setting |
| Region | Feels like Atlantic Europe (a Brittany, Normandy or Galicia coast) with an Alpine-like range inland |
| Map shape | **One large island**: the sea is the natural edge (this refines 12.4's "a coast with islands") |
| Traffic | Right-hand; metric units and European pictogram signs; present day |
| Settlements | One city, six towns, about twenty villages |
| Storms | A realistic coastal climate: about one or two gales a month, mostly in winter |
| Year | A short year, adjustable (for example 28 game days a season), with days at real length |
| Career weather | From the world's seed, with an optional "mild weather" cap for new players |
| Lightning | Real: tall metal, cranes and trees are struck first; a strike near a player on foot knocks them out and they recover at base; steel cabs are safe |
| Accidents on foot | Light falls: tumble and get up. Severe accidents (a big fall, crushed under an unchocked jack, drowning): wake at the clinic with a small fee and lost time; can be switched off in sandbox |
| Climbing | A forgiving grip assist on by default, which can be switched off; real step heights and ladders still required |
| Music | **Dramatic music in the mood of the first game's genre, plus an ambient adaptive score in the world**: an original commissioned score for menus, big jobs and storms, and a quiet adaptive layer in the world. Clean room: no themes, samples or tracks from any other game |
| Machine loudness | Real relative levels, with an "ear comfort" setting on by default |
| Catastrophic failures and wear | Real by default with clear warnings, at real rates (12.1, 12.3) |
| Camera on foot | First person, as 12.3 already decides |
| Core gate scope (roadmap CP-1) | Scenes A, C, D, E, G, H and I must meet their budgets at full detail before terrain; the fleet scenes B and F are proven at the whole-core gate at the end of Phase 1 with the core's level of detail on, as the game runs them |
| Agents at once | A second building agent is allowed **from Phase 2**, in areas that do not touch the core (sound, computers, the world's foundations); the core stays one agent at a time. This amends 13.1's "one at a time through phases 0-3" |
| Rail families | Phase 5, with the other vehicles and machines (this amends 12.5's "Phase 2 ... the rail families") |
| Fidelity contract | `docs/fidelity.md` signed |

