# Roadmap, Phase 3: the Pickup vertical slice

Part of [the build roadmap](../roadmap.md). Read its "How to read a step" and "Done, for every step" first.

**Starts** when the Phase 2 gate (2.24) is signed off. **Ends** on `PLAN.md` §10's Phase 3 exit: the Pickup, built in
the builder only, on a 16 × 16 km region with one town, where the owner can drive, wire, break, repair, refuel and do
one job, with sound against references and the final visual quality; the owner plays it and signs off, and every
budget holds with 100 vehicles in the overlay. It is also the last engine checkpoint (`PLAN.md` §25): a time-boxed
Unreal test happens only if the owner rejects the look after one round of fixes.

**From the Pickup slice on, formats are versioned** (`PLAN.md` §13.1): saves and vehicle files are upgraded
automatically (3.20). Before it, everything changes freely.

**Still one implementation agent.** Phase 3 total: **about 114–193 agent-days** (3 to 5.5 months), plus the owner's
review time at four sign-offs.

**A choice this roadmap makes:** `computers.md` puts all of C0–C8 in Phase 2. The Phase 2 exit needs only a controller
on the bench (C0–C3), so screens, persistence, tools, makers and the computers' gate (C4–C8) are placed here, before the
slice needs them. That moves about 15–30 agent-days off the Phase 2 path without delaying anything that depends on them.

---

### 3.01 [rendering 3.0] The GI spike: the lighting test

- **Builds:** DDGI traced with Metal ray queries, and the SDF fallback, in the workshop (BS-07) and the street (BS-02).
- **Done when:** no leaks in the leak test, within 20 % of the path-traced reference, inside 1.3 ms; else fewer rays
  or the SDF path. The owner sees it at checkpoint **CP-8** (the third engine checkpoint, the lighting test).
- **Size:** M, **3–5 agent-days**. Experimental ray queries on Metal are the renderer's top risk (master, R4).
- **Owner can try:** the workshop and the street with bounce light, beside the reference.

### 3.02 [sound S2] Engines and the heart

- **Builds:** `kn-sound-engine` (petrol, diesel and turbo synthesis from `kn-engine`'s crank clock and cylinder
  pressure, intake and exhaust waveguides from the placed parts), drivetrain sound; `kn-sound-machine` benches for the
  networks the core solves (contactors, transformer hum, a VFD motor, a pump and relief, a compressor).
- **Done when:** `--lab sound` benches 1–3; SND-01 to 03, 09 to 12 pass; listening gate **L1**, the benches against
  CC0 references, judged by the owner at **CP-9**. **Size:** L, **4–7 agent-days**.
- **Owner can try:** `--lab sound`: the Pickup's diesel on a dyno, cold start to full load, with its turbo.

### 3.03 [computers C4] Screens

- **Builds:** `kn-screen-cmd`, `kn-screen-raster` (the first game's vector canvas and typeface pipeline ported,
  `computers.md` §8.4), `kn-screen-render`, touch; camera feeds with the renderer.
- **Done when:** S5 within budget; screens previewed headless in the forge. **Size:** M, **3–5 agent-days**.
- **Owner can try:** a dashboard screen on the bench showing the engine's speed and temperatures.

### 3.04 [computers C5] Persistence

- **Builds:** patch P5 (the Luau heap image), saves, dormancy at the statistical tier. Built last among the patches,
  on a working system (`computers.md` R2); if exactness cannot be reached, the warm restart keeps the game deterministic
  from the load (`consistency.md` §4.4).
- **Done when:** CMP-10; S6 within budget; the four-hour soak flat. **Size:** L, **4–7 agent-days**. The largest and
  subtlest Luau patch (master, R5).
- **Owner can try:** save mid-program, load, and see the program carry on exactly.

### 3.05 [computers C6] Programming tools

- **Builds:** the code editor with a `luau-lsp` host, a debugger with rewind and coverage that cannot change results,
  the logic analyser and oscilloscope, the node editor writing Luau, `@std`, the shipped programs (rewritten in Luau
  from their decision records, never translated), lessons, `--lab computers`.
- **Done when:** CMP-13 to 16; the lab played clean. **Size:** L, **5–8 agent-days**. Priority B for the slice: if the
  slice is late, the node editor and lessons may move to Phase 4 with the owner's agreement.
- **Owner can try:** `--lab computers`: write a governor in Luau or in nodes, debug it, scope its output.

### 3.06 [computers C7] Makers and the maker cases

- **Builds:** forge benches and exports (CSV, VCD, signal database, PLCopen XML), the manual's fidelity and honesty
  pages; all five maker cases MKR-01 to MKR-05 run on the forge (`validation.md` §6.2).
- **Done when:** CMP-17; the five maker cases within their tolerances; the maker pages reviewed.
- **Size:** M, **2–4 agent-days**. **Owner can try:** an off-grid solar and battery day, a workshop sub-panel with RCDs,
  an air compressor running an impact wrench.

### 3.07 [computers C8] The computers' gate

- **Builds:** S1–S6 at ×1 to ×8, 1 and 10 threads, soak and fuzz. **Done when:** every budget met, zero open issues
  (`PLAN.md` §17.1, §17.4); the computers' cost warning above 2 ms a vehicle (`consistency.md` §6, settled).
- **Size:** S–M, **1–3 agent-days**. **Owner can try:** a vehicle with 1,000 computers, and the warning.

### 3.08 [world W1] Landforms and water for the slice

- **Builds:** `kn-world-geomorph`: uplift and stream-power erosion, lakes, rivers, the strata into terrain, for the
  16 km slice of one large island with an Atlantic-Europe feel (`PLAN.md` §25).
- **Done when:** WLD-08. **Size:** M, **3–5 agent-days**. **Owner can try:** fly over the slice's bare landforms.

### 3.09 [world W2] Roads, junctions and earthworks

- **Builds:** `kn-world-road` (the alignment solver on `kn-align` to the Green Book, DMRB and FGSV limits),
  `kn-world-junction` (watertight generated junctions), `kn-world-earthwork` (cuts, fills, walls, bridges, tunnels),
  road furniture; right-hand traffic, metric, European pictogram signs (`PLAN.md` §25); the agent player drives it.
- **Done when:** WLD-02 to 07. **Size:** XL, **6–10 agent-days**. Junction robustness is the world's hardest geometry
  (`world.md` risk 2).
- **Owner can try:** drive the slice's roads: every junction, bridge and cutting.

### 3.10 [world W3] Buildings

- **Builds:** `kn-world-building`: parcels, the split grammar with catalogue openings (windows and doors are the same
  families as a vehicle's), straight-skeleton roofs that drain, real foundations, the enterable workshop and base.
- **Done when:** WLD-09 to 12. **Size:** L, **5–8 agent-days**. **Owner can try:** walk into the workshop and the base.

### 3.11 [world W4] Trees, hedges, fields and crops

- **Builds:** `kn-world-veg`: tree archetypes grown by space colonisation, ecological placement, hedgerows, fields and
  crops, felling with green-wood fracture and root-plate overturning.
- **Done when:** WLD-13 to 15. **Size:** L, **4–7 agent-days**. **Owner can try:** drive a lane between hedges; fell a
  tree and watch it fall by its own physics.

### 3.12 [world W5] Places, utilities, routes and work sites

- **Builds:** `kn-world-places`, `kn-world-utility` (the 33/11/0.4 kV grid, water mains and fuel as real networks),
  `kn-world-route`, `kn-couple-world`, work sites that gate digging on paved ground (`terrain.md` §10.2 Q4); street
  lights on real circuits.
- **Done when:** WLD-16 to 18, WLD-21. **Size:** L, **4–6 agent-days**.
- **Owner can try:** follow a feeder from the substation to a street lamp; open the town's fuel station.

### 3.13 [rendering, Phase 3] The renderer's full look

- **Builds:** DDGI, GTAO, SSR and probes, the local shadow atlas (`kn-render-lighting`); clouds from `CloudFieldTex`,
  froxel fog, rain and snow, lightning, exhaust smoke from the engine's real state, dust and fire
  (`kn-render-atmosphere`); the FFT ocean, rivers and underwater (`kn-render-water`); the terrain atlas, roads,
  vegetation and people (`kn-render-geometry`); meshlets for dense static world; weather's look within its 3.05 ms
  share (`consistency.md` §3.3).
- **In twelve parts, 3.13a to l**, each with its look, checks and order in [`look-and-sound.md`](look-and-sound.md)
  §4: bounced light; sky and clouds; fog and god rays; water; ground; plants; roads and town; people; weather on
  things; smoke to debris; night and colour; the whole sweep.
- **Done when:** every pass within `rendering.md` §3.4; every part at its slice target (`look.md` §1); **3.13l's sweep
  of every view, hour, weather and tier has no fault, twice in a row**.
- **Size:** XL, **29–50 agent-days**: the largest single build step after the gate. The first edition's 12–20 covered
  the techniques only.
- **Owner can try:** the slice at dawn, noon, dusk and night, in rain, fog and snow.

### 3.14 [flow view F3] Every lens, cutaways and energy tracing

- **Builds:** the Gases, Heat, Mechanical and Stress lenses; cutaways (engine combustion from the Wiebe burn, gearbox,
  pump, valve, motor) from the families' own generators; energy tracing and the Sankey; arcs, sparks, relief and
  cavitation as events; the Pickup fully covered.
- **Done when:** FV-15 to FV-30 green; FV-M1 (the 100,000-part vehicle) at budget; BS-12 at budget.
- **Size:** L, **4–7 agent-days**. **Owner can try:** cold-start the Pickup at night in the flow view and watch the
  starter's current, the battery's sag and the first firing strokes.

### 3.15 The slice's own families

- **Builds:** the 10 Phase 3 families (the on-foot tools: meter, torch, wrench, jump leads, fuel nozzle and the rest)
  and the Pickup's extras the catalogue places outside Phase 2 (airbags, tow hitch, recovery points, load restraints,
  the cabin heater, carried items).
- **Done when:** each passes the validator, the turntable and the agent player. **Size:** M, **3–5 agent-days**.
- **Owner can try:** pick up each tool and use it on the bench.

### 3.16 The Pickup

- **Builds:** the diesel Pickup, built in the builder only, its body in the body designer, wired and plumbed for real
  with hidden harnesses, from catalogue families alone (`docs/catalogue/coverage.md`, Pickup); its real mass with no
  ballast (`PLAN.md` §15.3); MECH-08 (straight-line acceleration and braking on dry asphalt).
- **Done when:** MECH-08 within tolerance; it drives like its real counterpart for the agent player, and no part is
  special to it. **Size:** L, **4–7 agent-days** (no tests of its own, `PLAN.md` §9).
- **Owner can try:** start it by the real procedure, drive it, open its bonnet in the flow view.

### 3.17 [interface U2] The game's screens

- **Builds:** the main menu, first run, new game (career, sandbox), load and save, settings (graphics tiers, controls,
  audio, accessibility, assists and hints), pause, loading with real progress (boot under 5 s, loading under 15 s),
  the manual reader, credits and licences; `kn-hud`; the phone with one offer; a minimal map of the 16 km region
  (`kn-map-ui`); probes, plots, explain and export at the workshop bench (`PLAN.md` §24.5).
- **Done when:** every case through UI-15. **Size:** XL, **6–10 agent-days**.
- **Owner can try:** start a new game from the menu, change every setting, save and load.

### 3.18 [career CA0] One real contract

- **Builds:** `kn-career-core` (`Money` in integer minor units, the calendar, `CauseRef`), `kn-contract` with the
  `CargoDelivered` and `FaultCleared` measures and one template, a minimal ledger, fuel bought by the dispenser's
  measured flow, parts bought at a counter, the phone's one offer, the company's save section.
- **Done when:** the slice's one job is a real contract with a cause and a measure; the agent player completes it; no
  unasked readout. **Size:** M, **2–4 agent-days**. **Owner can try:** take the job on the phone and finish it.

### 3.19 On foot in the slice

- **Builds:** the person in the world: getting in and out of the Pickup, hands on its real controls, the tools from
  3.15 used on real ports (jump-starting, refuelling, a repair at the workshop), light falls and the clinic for severe
  accidents (`PLAN.md` §25).
- **Done when:** the agent player refuels, jump-starts and repairs the Pickup on foot. **Size:** M, **3–5 agent-days**.
- **Owner can try:** run out of fuel, walk to the station, carry fuel back.

### 3.20 Saves and versioned files

- **Builds:** full-state saves of everything (tread, pressure and cuts, wear, blown fuses, joint poses, broken pieces,
  terrain deltas, Luau heaps); save and vehicle files versioned and upgraded automatically from here on.
- **Done when:** a save of the whole slice reloads bit-identically; an older file upgrades. **Size:** M, **3–5
  agent-days**. **Owner can try:** save anywhere, reload, carry on exactly.

### 3.21 [sound S3] The Pickup's world

- **Builds:** tyres by surface, wind, rain and thunder at true delay, birds and insects by biome and hour, the town and
  its traffic, reverb from real geometry, the mix and loudness window, haptics, sound LOD; the in-world ambient score
  layer's hooks (the score itself is commissioned, checkpoint CP-14).
- **In four parts, 3.21a to d** ([`look-and-sound.md`](look-and-sound.md) §4): weather and water; living places; mix and
  quiet; structure that talks. Its aim part by part is `sound-direction.md`.
- **Done when:** SND-07, 08, 19 pass; S-M1 at the slice's size within budget; listening gate **L2**, the owner's
  sound sign-off for the slice. **Size:** L, **5–9 agent-days**.
- **Owner can try:** drive the slice with sound on, through rain and into town.

### 3.22 [world W6] The look pass, and streaming in the slice

- **Builds:** materials from the world's real state, the reference boards, the world's beauty shots, streaming inside
  the slice. **Done when:** WLD-20, 22; the world's beauty shots signed off by the owner at **CP-10**.
- **Size:** L, **4–7 agent-days**. **Owner can try:** the slice's views beside their reference photographs.

### 3.23 The Phase 3 gate: the owner plays the Pickup

- **Builds:** 100 vehicles in the overlay with every budget held; the twelve beauty shots and BS-13, 16, 17 and 18
  (`look.md` §6) through `kn-visual-check` at ≤ 14.0 ms GPU and < 6 GB; the agent player's full slice runs (build the
  Pickup from scratch, start it, drive the route, refuel, repair, finish the job) and its free exploration.
- **Done when:** zero open issues on every label; checkpoint **CP-11**: the owner plays the slice and signs off its
  feel, sound, interface, loading times, first hour and look (the fourth engine checkpoint).
- **Size:** L, **4–8 agent-days**, plus the owner's review and one round of fixes.
- **Owner can try:** the whole slice.
