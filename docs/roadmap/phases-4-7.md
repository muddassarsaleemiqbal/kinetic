# Roadmap, Phases 4 to 7: the world, breadth, gameplay and release

Part of [the build roadmap](../roadmap.md). Read its "How to read a step" and "Done, for every step" first.

**From Phase 4, up to two implementation agents work at once, in separate areas** (`PLAN.md` §13.1). Each phase below
is split into two lanes that share no crate. A change to any core crate (physics, networks, terrain and the other
Phase 1 groups) is still made by one agent at a time, re-runs the core gate's affected scenes, and lands before the
other lane carries on (`PLAN.md` §17.1). One agent is the integration owner (`PLAN.md` §9). Two agents also double the
load on the owner's Mac: the job cap and one heavy build at a time still hold, so two lanes give about 1.6 times one
agent's pace, not twice.

| Phase | Lane A | Lane B | Agent-days | Calendar at two lanes |
| --- | --- | --- | ---: | ---: |
| 4. World at scale | the region, its look and sound, the map | the living world: traffic, rail, utilities, storms | 56–95 | 1.5–2.5 months |
| 5. Breadth | ground machines | power sets, road, air, water and rail | 96–161 | 2–4 months |
| 6. Gameplay | the career and its economy | play, tools and mods | 54–92 | 1.5–2.5 months |
| 7. Release | performance and stability | accessibility, polish and the release build | 22–40 | 1–2 months |

**The look and the sound** add lettered parts to 4.02, 4.04, 5.17, 5.18, 5.20, 6.07 and 7.03:
[`look-and-sound.md`](look-and-sound.md) §5.

---

## Phase 4: the world at scale

**Exit** (`PLAN.md` §10): drive edge to edge without a hitch; the streaming and memory budgets held; 1,000 vehicles in
view and 10,000 in the world. Plus the same beauty bar across the whole 128 km region (`PLAN.md` §20.9, §21.6).

| Step | Lane | What it builds | Implements | Done when | Size | Owner can try |
| --- | --- | --- | --- | --- | --- | --- |
| **4.01 [world W7]** | A | Multi-resolution erosion and the whole-region bake (one large island, the sea as its edge, one city, six towns, about twenty villages, `PLAN.md` §25), full streaming rings, HLOD and impostors | `world.md` §4, §11 | WLD-23 to 26; W1's region bake ≤ 60 min and ≤ 6 GB, never beside a cargo build | XL, 8–14 | fly the whole island |
| **4.02 [rendering, Phase 4]** | A | Streaming and mip budgets across 128 km, far terrain and forest impostors, the 100,000-part and 1,000-vehicle flow-view stress, Ultra photo mode; MetalFX or our upscaler only if needed (owner decision, CP-4) | `rendering.md` §7 | the agent player's long routes pass the checks in every biome and weather, no frame over 16.7 ms | L, 6–10 | any view, any weather |
| **4.03 [weather, Phase 4]** | A | The 128 km climate and orography bake, river catchments, the forecast's data for the phone and map | `weather.md` §8.3 | an edge-to-edge drive through a moving storm front without a hitch | M, 3–5 | watch a front come in off the sea |
| **4.04 [sound S4]** | A | Statistical traffic line sources, distant industry and substations, coast and rivers, every biome and season, streaming | `sound.md` §8 | ambient floors within measured ranges; no audible seam between biomes | M–L, 4–6 | drive coast to mountains with sound on |
| **4.05 [interface U3]** | A | The map at 128 km with streamed tiles, the weather layer, the fleet list with last-known positions (no magic) | `interface.md` §11 | UI-09 on the large map; the map opens in one frame; UI-M3 | M, 3–5 | zoom from the island to a street |
| **4.06 The living world** | B | AI cars, trucks, buses, trains, planes, ships and people on the route layer, at simulation levels of detail (`lod.md` L1 at region scale) | `PLAN.md` §12.3, §17.6a; `lod.md`; `world-places-validator.md` | 1,000 vehicles in view and 10,000 in the world within the G1 frame; traffic is simulated, not drawn points | XL, 8–14 | sit at a junction in the city at rush hour |
| **4.07 The rail network** | B | Lines, stations and yards across the island on `kn-rail-network`, trains on them | `PLAN.md` §12.5; `rail.md` §6 | a train runs the network end to end, through every turnout, with no phantom derailment | L, 4–7 | ride a freight train across the island |
| **4.08 Utilities and storm failures** | B | The grid, water mains and fuel supply across the map as real networks; storms that cause outages, floods and landslides; `world.md` W4 (storm forest) with `lod.md` L4 | `PLAN.md` §12.3, §12.5; `world-places-validator.md`; `weather-precip.md` | W4 within budget; a gale takes lines down and the outage is real downstream | L, 5–8 | watch the town go dark in a storm |
| **4.09 Terrain deformation everywhere** | B | Digging, ruts and snow anywhere off paved roads, changed regions saved at scale (`terrain.md` T5) | `terrain.md` §2.5, §10.1 risk 5 | T5 within budget across the region; saves stay small | M, 3–5 | dig a pond far from any town; reload |
| **4.10 [career CA1]** | B | `WorldFacts` from the grid, inventories, breakdowns and work sites; needs collected; the office computer and map pins; unclaimed work completed out of sight | `career.md` §12 | CAR-02 to 04; storms on the region produce outage needs | M, 3–5 | see real jobs appear after a storm |
| **4.11 [flow view F4]** | B | Far-vehicle glows, the world utilities lens (grid and water mains), the 1,000-vehicle stress | `flow-view.md` §8 | FV-M3, FV-M4 at budget | M, 2–4 | the town's grid as a flow, from the air |
| **4.12 The Phase 4 gate** | both | `world.md` W2–W6, `lod.md` L1–L5 on the region; the agent player's long drive, walk and beauty tours | `PLAN.md` §10 | the exit above; zero open issues; checkpoint **CP-12** | L, 4–8 | the whole island |

---

## Phase 5: breadth, the other ready-builts and machines

**Exit** (`PLAN.md` §10): each plays like its real counterpart when the owner drives it; no new solver code per
vehicle. Every vehicle is a save file built from the catalogue, with no part made for it (`PLAN.md` §18.1), wired and
plumbed for real with hidden harnesses and run from screens. **The machines come first** (`PLAN.md` §23.2, §23.4), so
each lane starts with them. Each step includes the new families it needs (146 Phase 5 families in all, `docs/catalogue/`)
and the career measures that use it (`career.md` CA2). No vehicle has tests of its own (`PLAN.md` §9).

| Step | Lane | What it builds | Coverage | Size | Owner can try |
| --- | --- | --- | --- | --- | --- |
| **5.01 The five-axle all-terrain crane** | A | the lifting families (boom sections, winches, ropes, hooks, rigging), real hydraulics, air brakes, outriggers on soft ground, slung loads | `coverage-heavy.md` CR | XL, 8–14 | rig a lift, extend the boom, swing a load in the wind |
| **5.02 The crawler excavator** | A | the track families, the hydraulic families at depth, buckets and couplers, digging | `coverage-heavy.md` EX | L, 6–10 | dig a trench and load a truck |
| **5.03 The farm tractor and its implements** | A | the PTO, three-point linkage, remote valves, front loader; plough, mower, baler, power harrow, sprayer, trailer | `coverage-machines.md` FT, FI | XL, 8–14 | plough a field and bale it |
| **5.04 The backhoe loader** | A | | `coverage-machines.md` BH | L, 4–6 | dig a footing and backfill it |
| **5.05 The wheel loader** | A | powershift box | `coverage-machines.md` WL | M, 3–5 | load a dump truck from a stockpile |
| **5.06 The bulldozer** | A | | `coverage-machines.md` DZ | M, 3–5 | push a pile, rip frozen ground |
| **5.07 The articulated dump truck** | A | | `coverage-machines.md` ADT | M, 3–5 | haul spoil up a muddy ramp |
| **5.08 The telehandler** | A | | `coverage-machines.md` TH | M, 3–5 | lift a pallet onto a roof |
| **5.09 The small generating set and load bank** | B | the AC power families (generators, synchronisers, switchboards, protection) | `coverage-heavy.md` G20 | L, 5–8 | start the set, take a block load |
| **5.10 The 250 kVA set, 300 kW load bank and 400 A cable set** | B | | `coverage-heavy.md` G250 | L, 4–7 | run a load bank test to ISO 8528-5 |
| **5.11 The towed screw compressor and its tools** | B | the pneumatic families at depth | `coverage-machines.md` CP | M, 3–5 | run a breaker and an impact wrench |
| **5.12 The 1 MW generating set** | B | synchronising and paralleling at scale (the airport blackout's set) | `coverage-heavy.md` G1M | L, 4–7 | parallel two sets onto a dead bus |
| **5.13 The trailer** | B | towing families, overrun and air brakes | `coverage.md` TL | S–M, 1–3 | jack-knife it on ice |
| **5.14 The SUV** | B | the plug-in hybrid drive's families (power electronics) | `coverage.md` SUV | M, 3–5 | drive it on electric, then hybrid |
| **5.15 The sports car** | B | a body shaped in the body designer (`PLAN.md` §16.6) | `coverage.md` SC | M, 3–5 | drive it on the mountain road |
| **5.16 The piston helicopter** | B | the aero families (rotors) | `coverage.md` HE | L, 5–8 | hover, land on a slope, autorotate |
| **5.17 The light aircraft** | B | wings, propellers, landing gear | `coverage.md` LA | L, 5–8 | fly a circuit from the airfield |
| **5.18 The boat** | B | the marine families | `coverage.md` BT | L, 4–7 | take it out of the harbour in a swell |
| **5.19 The train** | B | the locomotive, freight wagons and a passenger coach; the rail families | `coverage-heavy.md` TR | XL, 6–10 | drive a freight train up a grade |
| **5.20 [sound S5] Machines** | both | hydraulics, air brakes and tools, the AC system at scale, tracks, digging, cranes, tractors and PTOs, rotors and marine | `sound.md` §8 | each ready-built's listening gate **L3** as it lands; S-M1 at full size within budget | L, 5–8 | each machine with sound on |
| **5.21 [career CA2]** | both | measures for lifting, earthworks, power and farming as each machine lands; plant hire; used-machine histories | `career.md` §12 | each ready-built has a contract kind that uses it, completed by the agent player | M, 3–5 | a lifting job with the crane |
| **5.22 The Phase 5 gate** | both | every ready-built in one session; the core gate re-run on any core change made in the phase | `PLAN.md` §10 | the exit above; zero open issues; checkpoint **CP-13** | M, 2–4 | every ready-built |

**Done, for every ready-built:** it drives like its real counterpart for the agent player and then for the owner
(its real-life behaviour notes, from public sources, are written ahead as documents); its listening gate L3 passes; it uses
only catalogue families, each used by several vehicles.

---

## Phase 6: gameplay

**Exit** (`PLAN.md` §10): missions playable start to end, as the owner plays them. `career.md` CA3–CA6,
`interface.md` U4, `flow-view.md` F5, `world.md` W8.

| Step | Lane | What it builds | Implements | Done when | Size | Owner can try |
| --- | --- | --- | --- | --- | --- | --- |
| **6.01 [career CA3] The economy** | A | prices for all families, land and buildings, insurance, loans, rates; `kn-econ`, `kn-company`, `kn-career-sim` and the milestone curve; the offline balance runs | `career-economy.md` | CAR-20 to 29; the balance report within targets; the arbitrage check finds nothing | XL, 6–10 | a career's first month |
| **6.02 [career CA4] Workshops, licences, reputation** | A | bays with real limits, workshop jobs and maker orders, licences as in-world tests, reputation | `career-workshop.md`, `career-progression.md` | CAR-31 to 39 | L, 5–8 | take a licence test; repair a customer's machine |
| **6.03 [career CA5] Special contracts** | A | the airport blackout (needs 5.12's set and Phase 4's airport) and its kin; lessons in the career; engineering deliverables | `career-contracts.md` | AP-C6; deliverables exported | L, 5–9 | restore the airport's power |
| **6.04 [world W8] Building in the career** | A | placing buildings, roads and lines through the incremental pipeline; work sites at scale | `world.md` §11 | `world.md` W5 within budget | M, 3–5 | build a yard and a road to it |
| **6.05 [career CA6] Balance from the owner's play** | A | balance polish; the mod interface for templates and tests documented | `career.md` §12 | the owner plays a career evening and signs it off (CP-15); AP-C1 to C8 clean | M, 3–5 | an evening of career |
| **6.06 [interface U4]** | B | the contracts board and office computer in full (`kn-career-ui`), workshop management, the replays browser, lessons screens | `interface.md` §11 | UI-11 over the new screens | L, 4–7 | run the company from the office |
| **6.07 Photo mode, replays and fleet** | B | `kn-photo`, replays from the deterministic simulation, fleet management and paid vehicle moves | `PLAN.md` §10, §12.3 | a replay reproduces a session exactly | L, 4–7 | replay a crane lift from any angle |
| **6.08 Time** | B | sleep and wait that stop at events, fast travel only between owned places | `PLAN.md` §12.3; `career-progression.md` | skips match live ticks (CAR-36) | M, 3–5 | sleep until the storm passes |
| **6.09 Assists and hints** | B | assists as real devices (an automatic gearbox, an autopilot, a hover hold) and start-procedure hints, all switchable | `PLAN.md` §12.3, §22.5 | each assist is a placed part; all can be switched off | M, 3–5 | fly with and without the hover hold |
| **6.10 [flow view F5] Lessons and explain mode** | B | the lessons and explain mode with the career | `flow-view-energy-engineering.md` §2.3 | the lessons playable end to end by the agent player | M, 3–5 | a lesson on a starter circuit |
| **6.11 Mods** | B | the mod interface: families, maps and missions as data and Luau, versioned and documented | `PLAN.md` §12.2; `builder.md` §5.4 | a sample mod adds a family, a map and a mission | L, 4–7 | install the sample mod |
| **6.12 The Phase 6 families** | B | the 21 gameplay families (world buildings and infrastructure from the catalogue) | `docs/catalogue/` | each through the validator and the agent player | M, 4–7 | buy and place a fuel tank |
| **6.13 The score** | B | the commissioned original score for menus, big jobs and storms, and the quiet adaptive layer in the world (`PLAN.md` §25) | `sound.md` §9.2 | the owner signs off the music in play | M, 2–4 | play with the score on |
| **6.14 The Phase 6 gate** | both | every mission played start to end by the agent player, then the owner | `PLAN.md` §10 | the exit above; zero open issues | M, 3–5 | every mission |

---

## Phase 7: release

**Exit** (`PLAN.md` §10): the release criteria agreed with the owner at checkpoint CP-16.

| Step | Lane | What it builds | Done when | Size |
| --- | --- | --- | --- | --- |
| **7.01 The release families** | A | the last 14 catalogue families | each through the validator and the agent player | M, 3–5 |
| **7.02 Performance and stability** | A | every budget re-measured in real play; four-hour soaks of real sessions; crash-free runs | every scene and the G1 frame within budget; no crash in the soaks | L, 5–10 |
| **7.03 [interface U5] Accessibility** | B | the full accessibility review, VoiceOver, launch languages if any | the review passed | M, 3–6 |
| **7.04 [sound S6] Release polish** | B | accessibility, settings, surround layouts, final loudness | release criteria with the owner | M, 2–4 |
| **7.05 Stable formats** | B | the mod interface frozen and documented; save stability across versions | an old save and an old mod load in the release build | M, 3–5 |
| **7.06 The release build** | B | signing, packaging and the store pages, outward-facing, so only with the owner's word | the owner approves the build and the pages | M, 3–5 |
| **7.07 The release gate** | both | the owner's release review | checkpoint **CP-16** | M, 2–4 |
