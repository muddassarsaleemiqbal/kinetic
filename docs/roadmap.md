# The build roadmap

Status: first edition, 2026-12-11. It turns every design in `docs/design/` into one ordered list of build steps, from
today's stress gate to release. `docs/PLAN.md` and the owner's decisions come first, then `docs/design/consistency.md`,
then each design (the precedence rule of `consistency.md`). Where this roadmap makes a choice the designs left open, it
says so in "Choices this roadmap makes" below.

The steps, in full:
- [Phase 1: the simulation core](roadmap/phase-1.md): the remaining gate rounds, then 1c to 1j and the whole gate again.
- [Phase 2: catalogue v1, the builder and the renderer baseline](roadmap/phase-2.md).
- [Phase 3: the Pickup vertical slice](roadmap/phase-3.md).
- [Phases 4 to 7: the world, breadth, gameplay and release](roadmap/phases-4-7.md).
- [The look and the sound](roadmap/look-and-sound.md) (2026-12-22): the lettered parts of the steps above that make the
  game look and sound its best, and the two new Phase 1 steps that keep every mesh from flickering.

---

## 1. Milestones, in a minute

**The calendar, corrected (owner, 2026-12-11: "agents work really fast").** The first edition assumed one agent-day of
work per calendar day, a human pace. Measured pace is far higher: the first game (19 days, 21 November to 10 December
2026) reached 1,541 commits and about 558,000 lines of Rust; the rebuild's first 36 hours delivered Phase 0, 1a, 1b,
five stress rounds and seventeen designs (192 commits, 33,000 lines of Rust, 27,500 lines of design). A stress round
takes three to six hours. So the **agent-days in the phase files are relative sizes**, not calendar days: one agent-day
there is roughly one to two hours of real agent time.

What does not speed up with typing: the hard problems (physics throughput, the rope over a sheave, GI on Metal, the Luau
heap serialiser), the quality bar (budgets met, zero open issues, labs played clean), the owner's sign-offs, and the
Mac's capacity (16 GB, one heavy build at a time). The calendar below weights those. It assumes agents working around the
clock, one building agent in the core, a second from Phase 2 (PLAN §25), and design or content agents alongside.

| Milestone | What the owner can play | Relative size (agent-days) | Calendar (from 2026-12-11) | Gate criteria |
| --- | --- | ---: | --- | --- |
| **Phase 1: the core** | the stress lab, then a lab per system: terrain, traction, machines, air and water, damage, weather, the person, LOD | 109–222 | **2 to 5 weeks**: late December 2026 to mid-January 2027 | every monster scene of every design within budget at ×1 and linear to ×8 (fleets B and F with LOD on, PLAN §25); G1 shared frame ≤ 8 / 12 ms; save and restore and 1-versus-10-thread hashes identical; 4-hour soaks; zero open issues; every lab played clean |
| **Phase 2: catalogue and builder** | the builder, parts lab, body lab, render lab; build the pickup by hand | 108–192 | **2 to 4 weeks** after Phase 1 | 178 families through the validator; B1–B7 within budget (the 100,000-part vehicle loads in ≤ 8 s); BS-02, BS-07, BS-10, BS-11 signed off (engine checkpoint 2) |
| **Phase 3: the Pickup slice** | a new game: the Pickup on a 16 km region with one town; drive, wire, break, repair, refuel, one job | 114–193 | **1 to 3 weeks** after Phase 2: **mid-January to early March 2027** | the owner plays and signs off feel, sound, interface, loading, first hour and look; sixteen beauty shots at ≤ 14 ms GPU; no flicker in any weather or hour; 100 vehicles with every budget held; files versioned from here |
| **Phase 4: the world** | the whole island with traffic, trains, a real grid and storms | 56–95 | **1 to 2 weeks** | edge to edge without a hitch; 1,000 vehicles in view, 10,000 in the world; the beauty bar everywhere |
| **Phase 5: breadth** | the crane, excavator, tractor, construction machines, gensets, SUV, sports car, helicopter, aircraft, boat and train | 96–161 | **2 to 3 weeks** | each drives like its real counterpart for the owner; its listening gate; no new solver code per vehicle |
| **Phase 6: gameplay** | the career: a contract company, workshops, licences, the airport blackout | 54–92 | **1 to 2 weeks** | every mission playable start to end as the owner plays it; a career evening signed off |
| **Phase 7: release** | the release build | 22–40 | **about 1 week** | the release criteria agreed with the owner |

**The look and the sound (2026-12-22).** The agent-day column includes the owner's wish for the best-looking game
([look and sound](roadmap/look-and-sound.md)): about 4–7 in Phase 1, 8–12 in Phase 2, 19–33 in Phase 3 and 11–15 after.
The calendar column was not re-derived; Phase 3 is the one it lengthens.

In short: **the Pickup slice in about five to twelve weeks (mid-January to early March 2027), release in about ten to
twenty weeks (late February to late April 2027).** That is three to six times the first game's three weeks, which is the
deliberate price of the quality bar the first game skipped. What moves it most: how fast the physics gate closes (step
1.01), how much runs in parallel, the Mac staying up, and how quickly the owner can review each sign-off.

---

## 2. How to read a step

Each step in the phase files gives:
- **its number and the design step it implements**, for example `1.10 [1c.4]` or `2.07 [builder 2c]`;
- **Builds:** the crates and features;
- **Implements:** the design sections;
- **Done when:** what is specific to the step (the common part is below);
- **Size:** S (≤ 1 agent-day), M (1–5), L (3–10), XL (more), always with a range in agent-days;
- **Owner can try:** what is new in the owner's app when it lands (`PLAN.md` §13.1 updates the app on every landing,
  with a short report: what changed, what to try in which lab, and the open bugs).

### Done, for every step

A step is done only when all of these hold (`PLAN.md` §9, §13, §17; `consistency.md` §3):
1. its design's validation cases pass, each against a hand value or a published reference within its stated tolerance
   (no golden traces, `validation.md` §1.4);
2. its monster scenes meet their budgets at ×1 and grow close to linearly to ×8, under the 6 GB process cap; once 1.41
   has measured the shared frame, its system also holds its row of `consistency.md` §3.1 (a design's own scene may use
   the whole 8 ms; in the game it gets its share);
3. 1-thread and 10-thread hashes agree, and from 1.06 on, a save and restore round-trips bit-identically;
4. zero open issues on its labels, and a core change re-runs the core gate's scenes it touches (`PLAN.md` §17.1);
5. its lab is played clean by the agent player (`PLAN.md` §13.2, §13.3), whose verdict is the sign-off when the owner
   is away, except where a step names the owner's sign-off (look, sound, feel, the slice);
6. `just ci` stays under 2 minutes, and every automated run is silent with a scratch home;
7. the clean room holds: every model cites public sources, and nothing comes from another game;
8. from 2.08 on, every mechanical part it lets a player see really works: it turns, slides, runs or bends as its physics
   does, checked by the moving test (CK-11, `design/look-stability.md` §4.4; `PLAN.md` §14.2, owner, 2026-12-22).

A budget is never loosened to pass; only the owner changes one (`PLAN.md` §17.1).

---

## 3. The order at a glance

Sizes are agent-days. Bold steps are on the critical path's dependency chain (section 4).

**Phase 1** ([details](roadmap/phase-1.md)), one agent, about 109–222:
- The gate: **1.01 physics throughput (10–30)**, **1.02 solver correctness: #48, #43, #44 (4–10)**, 1.03 networks to
  budget (2–5), 1.04 validation of the built core (3–5), **1.05 closing the gate (1–2)**.
- 1c terrain: **1.06 hooks, `kn-limits`, full-state saves, the step schedule (2–4)**, 1.07 soil (1–3), 1.08 terrain
  world (2–4), 1.09 patches and tools (2–4), **1.10 coupling, lab, T1–T6 (4–8)**.
- 1d traction: 1.11 tyres (2–4), 1.12 tracks (2–3), 1.13 rail and `kn-align` (2–4), **1.14 coupling, lab, C1–C4
  (3–6)**.
- 1e machines: 1.15 storage and DC (2–3), 1.16 AC machines (2–4), 1.17 drivetrain (2–4), 1.18 engines (3–6), **1.19
  coupling, lab, M1–M5 (3–6)**.
- 1f air and water: 1.20 atmosphere and open water (1–3), 1.21 aero (2–4), 1.22 rotors (2–4), 1.23 hydro and flooding
  (3–6), **1.24 lab, AW1–AW6 (3–6)**.
- 1g damage and wear: 1.25 structure and re-split (2–4), 1.26 fatigue (1–3), 1.27 impacts, cage, glazing, fire (4–7),
  1.28 wear and repair (2–4), **1.29 lab, DW1–DW6 (3–5)**.
- 1h weather: 1.30 synoptic and radiation (2–3), 1.31 precipitation and lightning (2–3), **1.32 lab, W1–W5 (2–4)**.
- 1i the person: 1.33 body and balance (3–5), 1.34 motion and hands (2–4), 1.35 effort, crowds, camera (2–4), **1.36
  lab, P1–P5 (2–4)**.
- Hold still ([details](roadmap/look-and-sound.md)): **1.43 the flicker test on every lab (2–3), 1.44 meshes that hold
  still (2–4)**. Neither touches a core crate, so both can run beside any step above. Part of the phase's exit.
- 1j LOD: 1.37 manager (1–3), 1.38 mechanical (2–4), 1.39 networks (2–4), 1.40 systems (2–4), **1.41 lab, L1–L5 and
  the whole-core gate (4–8)**, **1.42 the forge, contained faults, the contract (3–5)**.

**Phase 2** ([details](roadmap/phase-2.md)), one agent, about 108–192: **2.01 the `view` group and UI system (2–4)**,
2.02 renderer budget spike (4–6), 2.03 flow-view spike (2–3), 2.04 Luau spike (3–5), **2.05 parts foundations (4–7)**,
**2.06 builder core (4–7)**, **2.07 lines and routing (5–9)**, 2.08 renderer core, in four parts a–d (8–14), 2.09 flow
view's new pass (4–7), 2.10 design language close up (4–7), **2.11 body designer (7–12)**, **2.12 machine families
(4–7)**, **2.13 the rest of the Phase 2 families (20–40)**, 2.14–2.16 computers C1–C3 (9–17), 2.17–2.18 sound S0–S1
(7–12), 2.19 builder interface (3–5), 2.20 schematics (3–5), 2.21 kits (2–4), 2.22 world foundations (2–4), 2.23
validation (1–2), **2.24 scale and the Phase 2 gate (4–8)**.

**Phase 3** ([details](roadmap/phase-3.md)), one agent, about 114–193: 3.01 GI spike (3–5), 3.02 engine sound (4–7),
3.03–3.07 computers C4–C8 (15–27), **3.08 landforms (3–5)**, **3.09 roads and junctions (6–10)**, **3.10 buildings
(5–8)**, 3.11 vegetation (4–7), **3.12 places and utilities (4–6)**, **3.13 the renderer's full look, in twelve parts
a–l (29–50)**, 3.14 flow view's lenses and cutaways (4–7), 3.15 the slice's families (3–5), **3.16 the Pickup (4–7)**,
3.17 the game's screens (6–10), 3.18 one real contract (2–4), 3.19 on foot (3–5), 3.20 versioned saves (3–5), 3.21 the
world's sound, in four parts (5–9), **3.22 the look pass (4–7)**, **3.23 the owner plays the Pickup (4–8)**.

**Phases 4 to 7** ([details](roadmap/phases-4-7.md)), two agents in two lanes:
- Phase 4 (56–95): **4.01 the region bake and streaming**, 4.02 renderer at region scale, 4.03 weather's region, 4.04
  world sound, 4.05 the big map; **4.06 the living world**, 4.07 the rail network, 4.08 utilities and storms, 4.09
  deformation everywhere, 4.10 career needs, 4.11 the utilities lens; **4.12 the gate**.
- Phase 5 (96–161): lane A **5.01 the crane**, 5.02 the excavator, 5.03 the tractor and implements, 5.04–5.08
  construction machines; lane B 5.09–5.11 gensets and compressor, **5.12 the 1 MW set**, 5.13 trailer, 5.14 SUV, 5.15
  sports car, 5.16 helicopter, 5.17 aircraft, 5.18 boat, 5.19 train; 5.20 machine sound, 5.21 contract measures;
  **5.22 the gate**.
- Phase 6 (54–92): lane A **6.01 economy**, 6.02 workshops and licences, **6.03 special contracts and the airport
  blackout**, 6.04 building in the career, 6.05 balance; lane B 6.06 screens, 6.07 photo, replays, fleet, 6.08 time,
  6.09 assists, 6.10 lessons, 6.11 mods, 6.12 families, 6.13 the score; **6.14 the gate**.
- Phase 7 (22–40): 7.01 release families, 7.02 performance and stability, 7.03 accessibility, 7.04 sound polish, 7.05
  stable formats, 7.06 the release build, **7.07 the release gate**.

---

## 4. The critical path

**Under the one-agent rule, Phases 1 to 3 are one serial queue:** their calendar is the sum of every step in them,
about **331–607 agent-days**, whatever the dependencies. The dependency chain matters for two things: what a second
agent could take off the queue, and the order inside it.

**The longest dependency chain**, step by step:

> physics gate (1.01, 1.02, 1.05) → the core's hooks and saves (1.06) → terrain (1.10) → traction (1.14) → machines
> (1.19) → air and water (1.24) → damage (1.29) → weather (1.32) → the person (1.36) → LOD and the whole-core gate
> (1.41, 1.42) → the `view` group (2.01) → parts foundations (2.05) → builder core (2.06) → lines (2.07) → body designer
> (2.11) → machine families (2.12) → the Phase 2 families (2.13) → the Phase 2 gate (2.24) → landforms, roads,
> buildings, places (3.08–3.12) → the renderer's full look (3.13) → the Pickup (3.16) → the look pass (3.22) → the
> owner plays the slice (3.23) → the region (4.01) and the living world (4.06) → the Phase 4 gate (4.12) → the 1 MW set
> (5.12) and the crane (5.01) → the airport blackout (6.03) → the gates of Phases 5, 6 and 7.

Phase 1's order (1c to 1j) is the plan's rule (`PLAN.md` §17.7), not only a dependency: weather (1h) does not need
machines (1e), but the plan builds them in this order so each is proven on everything below it.

**The step that decides the calendar is 1.01.** It is research, not construction (section 5, R1), it gates everything,
and its range (10–30 agent-days) may still be too short. Spikes SP-1 to SP-3 come first so that its real size is known
within days.

---

## 5. Risks, and the spikes that retire them early

| # | Risk | Where | Why it is serious | Mitigation, and the spike |
| --- | --- | --- | --- | --- |
| **R1** | **The physics budgets.** The fleet scene is about 800 times its budget, the 100 pickups 55 times, scene I 23 times, A about 20 to 170 times (`decisions.md` §18) | 1.01; and every "total simulation" row of T2, C1, C3, DW1, DW2, P1, L1, and the Phase 3 exit's 100 vehicles | Island parallelism gives at most about 8 times on ten cores; scene A at 1 ms a frame is about 0.25 µs per body per step. It may sit at the edge of what any CPU solver does at 240 Hz. Every later domain's monster scene inherits it | **SP-1** (2–3 days, now): run scene A's topology on a permissively licensed reference multibody library, measurement only, to learn what is achievable. **SP-2** (2–3 days): island-parallel rows on the B fleet. Then checkpoint **CP-1** on the gate's scope |
| **R2** | **A rope over a sheave (#48) and near-locked rows (#43)** | 1.02 | Every crane, winch, hook block and excavator in Phase 5 hangs a load over a sheave. Four approaches have failed | **SP-3** (2 days): a rope-on-sheave model of its own (Servin et al., 2011) on the #48 test, beside the held-force fix |
| **R3** | **The 100,000-part vehicle in every system**: physics (scene I 186 ms), builder (B1 ≤ 8 s cold and ≤ 4.8 GB), flow view (49,300 lines), renderer (merged chunks), memory (5.08 GB while building, of a 5.70 GB cap) | 1.01, 1.41, 2.03, 2.05, 2.24, 3.14 | The owner's bar (`PLAN.md` §17.1a). Scene I's first run reached 3 GB as it fell apart; the Mac has rebooted under memory pressure before | **SP-6** in 2.05: generate the road train's parts headless from families before the builder is built on the cost model; F0 (2.03) for the flow view; the 6 GB guards in every bench; distant world rings unload if building nears the cap (`consistency.md` §6, settled) |
| **R4** | **GI on Metal**: wgpu's ray queries are experimental; DDGI leaks through thin panels; the M4's shared bandwidth | 2.02, 3.01, 3.13 | The look is the owner's bar (`PLAN.md` §21), and the Unreal checkpoint depends on it | **SP-4**: a one-day ray-query probe on the M4 as soon as the owner allows (CP-2), not at Phase 2; then 2.02 and the 3.01 lighting test; the SDF tracer as a complete fallback |
| **R5** | **The Luau heap serialiser** (patch P5), the `unsafe` boundary, Luau's C++ in `just ci`, the memory of 10,000 VMs | 2.04, 2.14, 3.04 | Saves of computers must be exact; a slow C++ build breaks the 2-minute CI; a memory miss forces sharding | **SP-5**: C0 (2.04) measures memory, cycles and build time first; P5 built last on a working system; the warm restart as the fallback; shard hosts if memory misses |
| **R6** | **Terrain coupling**: a stiff hydraulic cylinder driving a plastic cutting row into bedrock at 240 Hz; GPU terrain updates; fine-to-macro popping; save growth | 1.06, 1.10 | Digging is the heart of the excavator and the construction contracts | In 1.06, a bounded-row test of a cylinder driving a bucket into bedrock, fuzzed at 1e8 stiffness ratios, before terrain is built on the hooks |
| **R7** | **The serial rule**: one agent through Phase 3 | Phases 2–3 | About 200–340 agent-days of Phases 2 and 3 run one after another, though sound, computers and the world's foundations share no crate with the builder | Checkpoint **CP-2**: a second agent from Phase 2 on disjoint groups; documents and content written in parallel now (section 6) |
| **R8** | **The shared frame**: the designs' own scenes claimed about 15 ms of simulation between them against 8 | 1.41 | It is proved only when every domain exists; a system may have to give time back late | Grow a running G1 scene from 1.10 on, measuring each domain's row as it lands, not only at 1.41 |
| **R9** | **One step driver** (`kn-couple-lod`): its order and cost across all domain couples (`consistency.md` §5 item 3) | 1.06, 1.41 | Every domain couple runs inside it; a nondeterministic order breaks every hash | Its skeleton lands at 1.06, so each domain joins a proven schedule |
| **R10** | **The body designer**: exact subdivision surfaces, fair skinning, and "easy for a non-designer" | 2.11 | The Pickup's and the sports car's bodies depend on it; its quality is judged by eye | Sized XL; the body lab played by the agent player and the owner before 2.12 |
| **R11** | **The world reads as procedural**; junction robustness; the region bake's time on one Mac | 3.08–3.12, 3.22, 4.01 | The owner called the first world mediocre (`PLAN.md` §20) | Authored main roads, towns and places, written ahead as documents; reference boards; the validator; the world beauty shots signed off (CP-10) |
| **R12** | **The machine**: one 16 GB Mac, builds and benches sharing it, past reboots | every phase | Lost runs and lost time; two agents from Phase 4 double the load | The job cap, one heavy build at a time, the 6 GB bench guard, no bake beside a cargo build |
| **R13** | **Bevy upgrades** and experimental wgpu features | Phases 2–7 | Breaking changes every few months | Pinned at 0.20.1, upgraded on our schedule, custom passes behind our own crates |
| **R14** | **The owner's time** for the sign-offs only they can give (look, sound, feel, the slice) | CP-4 to CP-16 | A wait at a gate stops the serial queue | Packets prepared ahead (beauty contact sheets, listening scenes); work continues on anything not blocked (`PLAN.md` §13.4) |
| **R15** | **369 families to one design language** | 2.13, Phase 5 | Content throughput, and quality held family by family | Shared generators and style rules; design sheets and reference boards written ahead (section 6) |
| **R16** | **The commissioned score** has a lead time and costs money | 6.13 | An outward-facing spend, the owner's decision | Checkpoint CP-14 by mid Phase 5 |
| **R17** | **Flicker and misplaced meshes return**, as in the first game, whose detector came last and left 11 faults | every visual step | It is what put the owner off the first game most | The flicker test before the renderer (1.43), exact at rest; 23 rules with a check each (`look-stability.md`); no visual step lands with a fault; the whole sweep of conditions at 3.13l |
| **R18** | **The new look does not fit the base M4**: god rays, shore, living foam, bone wind, order-independent smoke | 3.13 | The frame was already tight | Measured as stand-ins at 2.02a before they are built; each has a smaller form or an Ultra-only place written down |
| **R19** | **Synthesised sound falls short of recordings** for some families; public listening tests show it for thunder | 3.02, 3.21 | The owner judges by ear | A bank of recorded grains ready from 2.18a; a family that fails twice gets grains |

### The spikes

Each is time-boxed, throwaway unless it passes, never merged unfinished, and recorded in `docs/decisions.md`. Spikes
SP-4 and SP-5 build renderer or computer code before the core gate passes, so they run only if the owner allows it at
CP-2, and only between gate rounds, one heavy build at a time.

| Spike | When | Time box | Decides |
| --- | --- | --- | --- |
| SP-1 feasibility bench | now, in 1.01 | 2–3 days | what a 1,000-body machine at 240 Hz can cost on the M4; the evidence for CP-1 |
| SP-2 island-parallel rows | now, in 1.01 | 2–3 days | the first lever's real payoff on the fleet |
| SP-3 rope on a sheave | in 1.02 | 2 days | #48's approach |
| SP-4 Metal ray-query probe | as soon as CP-2 allows | 1 day | whether DDGI with ray queries is viable, months before 2.02 |
| SP-5 Luau C0 | as soon as CP-2 allows, else 2.04 | 3–5 days | per-VM memory, cycle cost, build time; go or no-go |
| SP-6 generation throughput | in 2.05 | 1–2 days | the 100,000-part cost model before the builder rests on it |
| SP-7 path-traced ruler | in 2.02b | 2–3 days | whether Bevy's Solari on the M4 can be our reference picture and photo mode's best quality; whether MetalFX's denoiser and made frames work there |

---

## 6. Parallelism

### Through Phase 3: one implementation agent, plus documents

No second agent touches code before Phase 4 (`PLAN.md` §13.1). Design-only and content work proceeds alongside in
`docs/`, by design agents that never run cargo, so it touches no core code and adds no build load:
- **Family design sheets** (`PLAN.md` §15.2 point 10) for the 178 Phase 2 families, in the catalogue's order, so 2.13
  implements rather than designs.
- **Reference boards**: our own photographs and CC0, public-domain or CC-BY images (attribution recorded, never
  shipped) for every family's turntable review, the twelve beauty shots and the island's Atlantic-Europe look
  (`docs/art/reference-boards/`). Screenshots of the comparison games stay out of the repository (`rendering.md` §4.2).
- **Sound references**: CC0 recordings and the listening scenes for gates L0 to L3.
- **Kits' manuals**: the content and steps of the three Phase 2 kits and the five of Phase 3 (`builder-kits.md`).
- **The slice's world, on paper**: the 16 km region's `WorldDef`: town plan, main roads, places, the base and the
  workshop, written as data for 3.08–3.12.
- **Career data**: contract templates, licence tests and the slice's one job (`career-contracts.md`,
  `career-progression.md`).
- **Shipped Luau programs' specifications**: governors, the crane's load moment computer, the helicopter's stability
  computer, from their decision records (`computers.md` §8.4).
- **The manual**: the stated-accuracy pages (`validation.md` §5), lessons scripts (`flow-view-energy-engineering.md`
  §2.3), and each ready-built's real-life behaviour notes from public sources.
- **Agent-player scripts** for each lab, drafted from the designs' bench lists.
- **The score's brief**, if the owner commissions it (CP-14).

### From Phase 4: two lanes

Each phase is split into two lanes that share no crate (details in [phases 4 to 7](roadmap/phases-4-7.md)):

| Phase | Lane A | Lane B |
| --- | --- | --- |
| 4 | the region bake and streaming, the renderer and sound at region scale, weather's region, the map (`world`, `kn-render-*`, `kn-sound-world`, `kn-map-ui`) | traffic and the living world, the rail network, utilities and storms, deformation everywhere, career needs, the utilities lens (`kn-world-route`, `kn-world-utility`, `kn-lod-*` tuning, `kn-career-*`) |
| 5 | ground machines: crane, excavator, tractor and implements, backhoe, loader, dozer, dump truck, telehandler | power, road, air, water and rail: gensets, compressor, 1 MW set, trailer, SUV, sports car, helicopter, aircraft, boat, train |
| 6 | the career: economy, workshops, licences, special contracts, building, balance (`career` group) | screens, photo, replays, fleet, time, assists, lessons, mods, the score (`kn-ui`, `kn-photo`, mods) |
| 7 | performance and stability, the last families | accessibility, sound polish, stable formats, the release build |

**What the two lanes never do at once:** change a core crate (each core change is made by one agent, re-runs the gate's
affected scenes and lands before the other lane continues), change `kn-couple-lod`'s schedule, or run two heavy builds.

### If the owner allows a second agent earlier (CP-2)

These Phase 2–3 groups share no crate with the builder and the renderer, so a second agent could take them: sound S0
to S3 (2.17, 2.18, 3.02, 3.21), computers C0 to C8 (2.04, 2.14–2.16, 3.03–3.07), the world's W0 and W1 (2.22, 3.08),
and the career's CA0 (3.18). That moves about 60–110 agent-days off the serial queue: two to four months.

---

## 7. Checkpoints with the owner

The agent player signs off labs when the owner is away (`PLAN.md` §13.3). These need the owner. Work continues on
anything not blocked while one waits (`PLAN.md` §13.4).

| # | When | What is shown | What the owner decides |
| --- | --- | --- | --- |
| **CP-0** | now | the fidelity contract (still a draft from Phase 0); `decisions.md` §18's two questions | sign the contract; whether a weld past its ultimate breaks by itself in play; whether welds may be checked at 60 Hz |
| **CP-1** | after SP-1 and SP-2, in 1.01 | the gate's numbers beside the reference library's, scene by scene | the gate's scope: (a) every scene at full fidelity before terrain, as written; (b) **recommended:** A, C, D, E, G, H and I before terrain, and the multi-machine scenes B and F proved at 1.41 with the core's own level of detail on (welded groups, sleeping, multi-rate islands are core, `PLAN.md` §17.6 point 8); (c) a budget changed. Only the owner may choose (b) or (c) |
| **CP-2** | with CP-1 | the calendar with and without a second agent; the spikes' purpose and cost | whether spikes SP-4 and SP-5 may run before Phase 2; whether a second agent may take sound, computers and the world's foundations from Phase 2; whether the rail families stay in Phase 2 (`PLAN.md` §12.5) or move to Phase 5 (the catalogue) |
| Lab plays | as each of 1.10–1.41 lands | each new lab in the owner's app | nothing required: the owner plays when free, and anything found reopens the system |
| **CP-3** | Phase 1 exit (1.42, 1.47) | the [quality gate](roadmap/phase-1-gate.md)'s report: solid, right, fast, well built, row by row | that Phase 2 may start |
| **CP-4** | 2.02 | the renderer's measured budget table on the M4; ray queries and meshlets | **engine checkpoint 1, the first measurement**: stay on Bevy; MetalFX only if High needs upscaling |
| **CP-5** | 2.01 | the type specimen | the typeface (IBM Plex as recommended) |
| **CP-6** | 2.18 | listening gate L0: a drive-by, a tunnel, a cab in and out | the sound of space |
| **CP-7** | Phase 2 gate (2.24) | BS-02, BS-07, BS-10, BS-11 beside references; the lineup and turntable; the body lab; the hand-built pickup | **engine checkpoint 2**; that Phase 3 may start |
| **CP-8** | 3.01 | the workshop and street with DDGI against the path-traced reference | **engine checkpoint 3, the lighting test** |
| **CP-9** | 3.02 | listening gate L1: engines and systems benches beside CC0 references | the engines' sound |
| **CP-10** | 3.22 | the world's beauty shots of the slice, and every part's score (`look.md` §1) | the world's look |
| **CP-11** | Phase 3 gate (3.23) | the Pickup slice, played; the sixteen beauty shots due by then; the clean flicker sweep; listening gate L2 | **engine checkpoint 4**: sign-off of feel, sound, interface, loading, first hour and look; a time-boxed Unreal test only if the look is rejected after one round of fixes (`PLAN.md` §25) |
| **CP-12** | Phase 4 gate (4.12) | an edge-to-edge drive; storms and outages; the region's beauty shots | that Phase 5 may start |
| **CP-13** | each Phase 5 ready-built, and its gate (5.22) | the machine, driven; listening gate L3 | that it plays like its real counterpart |
| **CP-14** | by the middle of Phase 5 | the score's brief and its cost | whether and with whom to commission the original score (spending money) |
| **CP-15** | 6.05 and the Phase 6 gate | a career evening; every mission start to end | the career's balance; that Phase 7 may start |
| **CP-16** | 7.06, 7.07 | the release build, the store pages | the release criteria; anything outward-facing (publishing, store) |

---

## 8. Deletions and replacements

Nothing is kept for compatibility until the Pickup slice (`PLAN.md` §13.1): formats, files and interfaces change
freely until 3.20 versions them.

| What exists today | What happens | When |
| --- | --- | --- |
| `kn_physics::limits` | moves into the new `kn-limits` crate (foundation 1); `kn-physics` re-exports it | 1.06 |
| `crates/kn-guard/layers.txt` group lines | replaced by `consistency.md` §1.2's one set as each crate lands | 1.06 |
| `kn-stress` at rank 21 | moves to rank 27, above every couple crate | 1.10, when `kn-couple-terrain` lands |
| `kn-couple` (rank 20) as the only coupler | stays the generic port coupler; the 240 Hz step order moves into `kn-couple-lod`'s schedule | 1.06 (skeleton), 1.37 (LOD) |
| `kn-structure`'s split applied inside it | the split becomes data that `kn-physics` applies (`consistency.md` §1.4) | 1.25 |
| The fuzzer's old ranges | already narrowed to real ranges (`decisions.md` §19) | done |
| `kn-flowview` (the prototype: one material per conductor, travel integrated from last-step speeds, the `fract(sin)` hash, a linear pulse speed that saturates at 40 A, the HSL heat tint) | rebuilt as `kn-flow-map`, `kn-flow-trace` and `kn-schematic` (view), `kn-couple-flow` and a new `kn-flowview` (game 31): one instanced pass, counter-based travel, an integer hash, the logarithmic and conserving mappings, a perceptual heat map (`flow-view.md` §3.4). The prototype's per-conductor path is deleted | 2.09 |
| `kn-lab-networks`' drawing of flows | moved onto the new pass | 2.09 |
| The overlay, stamp and lab panels in `kn-shell` and the labs | restyled onto `kn-ui`; their ad-hoc widgets deleted | 2.01 |
| Hand-written lab scenes | kept as core benches (`PLAN.md` §17.2); from Phase 2, new benches are built from catalogue families where they exist | from 2.07 |
| Ohm, the first game's language | not in the rebuild, never ported, no converter (`computers.md` §8.4). From the read-only first game we port only our own tested work: the CAN frame and arbitration logic of its `kn-bus` (2.16) and its vector canvas and typeface pipeline (3.03), as reference implementations (`PLAN.md` §5.5) | 2.16, 3.03 |
| The first game's soil, tyre and track crates | read as references by the designs' audits, not ported | — |
| The first game's vehicle files and parts | no converter; every vehicle is rebuilt from families | — |
| Pre-slice save and assembly files | may break at any time | until 3.20; then versioned and upgraded automatically |

---

## 9. Choices this roadmap makes

Where the designs left an order open or two documents differ, this roadmap chose as follows. Each is recorded in
`docs/decisions.md` when the step that needs it is built.

1. **`kn-limits` lands at 1.06**, not at builder step 2a: the person crates (1i) must use it without depending on
   physics (`consistency.md` §1.4), so it must exist before 1.33. Builder 2a's "kn-limits move" is then already done.
2. **`kn-couple-lod`'s schedule skeleton lands at 1.06**: it is "the one 240 Hz step driver" (`consistency.md` §1.3),
   and every domain from terrain on needs it; the LOD parts join it at 1.37.
3. **Full-state save and restore of the core lands at 1.06** (`PLAN.md` §17.6 point 9), because every later domain's
   gate checks save and restore hashes, and no step owned it.
4. **Terrain's scenes before machines and tyres exist** run on rigs built in code (as scene A is) and on the terrain
   lab's rigid test wheel; T2 is re-run with brush tyres at 1.14, and T1 and T6 with real engines at 1.19.
5. **Computers C4 to C8 move to Phase 3** (3.03–3.07): the Phase 2 exit needs only a controller on the bench (C0–C3).
6. **Sound S2 opens Phase 3** (3.02): `sound.md` places it across Phases 2 and 3.
7. **The rail families stay in Phase 5** as the catalogue has them, though `PLAN.md` §12.5 lists them for Phase 2. The
   plan has precedence, so the owner decides at CP-2.
8. **`kn-bus` sits in the core's networks group but is built in computers C3** (2.16), so the networks gate's scenes
   re-run when it lands.
9. **The ocean's CPU–GPU parity test** (1.24) needs a compute pass in the air-and-water lab: the first renderer-side
   code before Phase 2, kept inside the lab.
10. **Phase 5 includes the sports car** (`PLAN.md` §16.6), **the tractor and the construction machines** (§23.2) beside
    `PLAN.md` §10's list, and puts the machines first in each lane (§23.4).
11. **The flow view's F-core counters** go in with 1.06's hooks, since they are a few lines in `kn-net-core`, only if
    they cost nothing measurable (`flow-view.md` §8). They did not (`decisions.md` §128), so they moved to F1.

---

## 10. Keeping this roadmap current

- When a step lands, its entry in the phase file gets the commit, the date, and its actual agent-days beside the
  estimate. After every few steps, the remaining estimates are re-scaled by the measured ratio, and the milestone table
  above is updated.
- A design change that moves a step is made in the design first (`consistency.md`'s precedence), then here.
- A new step is added only for work a design or the plan asks for; anything else goes to the owner first.
