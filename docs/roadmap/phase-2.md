# Roadmap, Phase 2: catalogue v1, the builder and the renderer baseline

Part of [the build roadmap](../roadmap.md). Read its "How to read a step" and "Done, for every step" first.

**Starts** only when the whole-core gate (1.41) and the Phase 1 exit (1.42) are signed off (`PLAN.md` §17.1, §18.5).
**Ends** on `PLAN.md` §10's Phase 2 exit: a pickup's chassis, engine, driveline and body built in the builder by hand,
meshes instanced, the frame budget held; plus the renderer's Phase 2 beauty shots (BS-02, BS-07, BS-10, BS-11) signed
off, which is the second engine checkpoint (`PLAN.md` §25).

**Still one implementation agent** (`PLAN.md` §13.1), so every step below is serial and Phase 2's calendar is the sum
of its steps: **about 108–192 agent-days** (3.5 to 6 months). Checkpoint CP-2 asks the owner whether a second agent may
take disjoint groups (sound, computers) from here; that is the biggest calendar lever in the whole roadmap.

**The order inside Phase 2** follows the dependencies the designs state: the shared `view` group before the builder
and the flow view (`consistency.md` §1.2, §4.4); `kn-limits` is already in place (1.06); the renderer's and the
computers' spikes first, so their findings shape what follows; lines (2c) before the flow view's new pass (F1), which
draws on their segments; the body designer (2e) before the machine families (2f) that sit in a body.

---

### 2.01 [interface U0] The `view` group and the interface's system

- **Builds:** the `view` group (`group view uses foundation`, Bevy-free): `kn-ui-core` with the colour and type tokens,
  the contrast test and **`Readout`** (the one ISO 80000-1 formatter, `consistency.md` §2); `kn-input-map`'s base;
  `kn-ui` (game 29) with text styles, button, toggle, slider, panel, tooltip and keycap; the type specimen (`--lab ui`);
  the shell's overlay and stamp and the labs' HUDs restyled onto it.
- **Implements:** `interface.md` §11 U0, `interface-visual.md`. **Done when:** UI-01's allowlist exists; UI-02 passes;
  the owner reviews the specimen (IBM Plex confirmed) at checkpoint CP-5.
- **Size:** M, **2–4 agent-days**. **Owner can try:** `--lab ui`, and every lab's restyled panels.

### 2.02 [rendering 2.0] The renderer's budget spike: the first engine checkpoint

- **Builds:** a lab scene with Bevy 0.20.1's built-ins switched on one by one (TAA, GTAO, contact shadows, CSM with
  PCSS, atmosphere, volumetric fog, clustered lights, occlusion culling, meshlets); one compute ray query against a
  BLAS on the M4; forward+ against deferred; cold and warm pipeline compile times.
- **Implements:** `rendering.md` §7 step 2.0. **Done when:** every row of `rendering.md` §3.4 re-estimated from
  measurements; ray queries and meshlets confirmed on the M4, or the fallback chosen; a `decisions.md` entry; the owner
  sees the numbers at checkpoint **CP-4** (the first engine checkpoint; MetalFX decided only if High needs upscaling).
- **With it:** 2.02a measures the look's heavy new parts as stand-ins, and 2.02b tries the path-traced reference picture
  (SP-7) ([`look-and-sound.md`](look-and-sound.md) §3).
- **Size:** M, **4–6 agent-days** (the design says about a week), plus 3–4 for 2.02a and b. **Owner can try:** the
  spike's lab scene.

### 2.03 [flow view F0] The flow view's spike

- **Builds:** conductor impostors on the 49,300 lines of the 100,000-part vehicle, the ghost layer and depth halos,
  measured on the M4. **Done when:** `flow-view.md` §6's GPU rows re-estimated; impostors or swept meshes chosen; an
  entry in `decisions.md`. **Size:** S–M, **2–3 agent-days** (the design says about three).
- **Owner can try:** the spike's scene: the giant vehicle as glass.

### 2.04 [computers C0] The Luau spike

- **Builds:** `mlua` with vendored Luau in the workspace behind one crate; `cargo deny`; per-VM memory, tick overhead,
  cycle cost and the compile time added to `just ci`; the safepoints, string hashing and number printing checked;
  prototypes of patches P1 (deterministic maths) and P3 (instruction counter).
- **Implements:** `computers.md` §9 C0, `computers-vm.md`. **Done when:** every (C0) fact recorded; go or no-go on
  per-VM memory (no-go triggers the shard fallback, risk R3 of `computers.md`); `just ci` still under 2 minutes.
- **Size:** M, **3–5 agent-days**. **Owner can try:** nothing on screen.
- **Note:** `kn-luau` is the one audited `unsafe` boundary crate (`consistency.md` §6, settled); the rebuild's
  `CLAUDE.md` is updated in the same commit that adds it.

### 2.05 [builder 2a] Parts foundations and the parts lab

- **Builds:** `kn-mesh`, `kn-standards`, `kn-material`, `kn-style`, `kn-family-core`, the first generators (sweep,
  extrude, bent sheet, revolve, pattern, fastener, weld bead, label), `kn-family`, the family validator; the families
  `beam_rolled`, `tube_structural`, `plate`, `plate_bent`, `bracket`, `gusset`; the parts lab's turntable and lineup.
  Also a headless **generation throughput probe**: the 100,000-part road train's parts generated from families, to test
  `builder-meshgen.md`'s cost model before anything is built on it (spike **SP-6**).
- **Implements:** `builder.md` §10 2a, `builder-families.md`, `builder-meshgen.md`.
- **Done when:** BLD-01, 02, 05, 13–17 for them; the turntable reviewed; the probe's numbers in `decisions.md`.
- **Size:** L, **4–7 agent-days**. **Owner can try:** `--lab parts`: stretch a beam or a plate through its range on the
  turntable under day, night and workshop light.

### 2.06 [builder 2b, interface U1 part 1] The builder's core

- **Builds:** `kn-assembly` (the stable-id document, placement, port-first snapping with refusal reasons, interference,
  undo, mirror, copy), `kn-assembly-file` (canonical text files; formats change freely until Phase 3), `kn-couple-build`
  for structure, `kn-builder` v1, the bench's stand mode; the forge checks assembly files; from the interface, lists,
  tables, docked panels, the part card's shell and the search field.
- **Done when:** BLD-08, 31–33; the agent player builds a ladder frame by hand. **Size:** L, **4–7 agent-days**.
- **Owner can try:** the builder: weld a ladder frame from beams and plates, mirror it, undo it, put it on the stand.

### 2.07 [builder 2c] Lines: cables, hoses, tubes and routing

- **Builds:** `kn-route` (free-space octree, lazy Theta*, trunk-first harnesses, clothoid smoothing and pipe bending,
  elastic rods and flex spans, supports at real spacing, looms, sizing to IEC 60364 and SAE J1273, hidden harnesses);
  the families `cable`, `cable_terminal`, `connector`, `connector_power`, `harness_covering`, `route_support`, `hose`,
  `tube`, `fitting`; the flow-view hook; diagnostics v1; the 21 bench-set families on the bench.
- **Done when:** BLD-19–23; a starter circuit and a cylinder rig routed and working on the bench.
- **Size:** L, **5–9 agent-days**. Routing quality is judged by eye as well as by the cases.
- **Owner can try:** auto-route a harness between two ports, wire a battery, fuse, relay and lamp on the bench and see
  it light; plumb a pump, valve and cylinder and see it move.

### 2.08 [rendering, Phase 2 part 1] The renderer's core

- **Builds:** `kn-render-core`, `kn-render-material` with `KineticSurfaceExt`, merged rigid-group chunks with two-pass
  culling, dithered LOD, sky coupling, CSM with PCSS and contact shadows, TAA, AgX, exposure and bloom;
  `kn-visual-check` and `just beauty`; `--lab render`.
- **Implements:** `rendering.md` §7 (Phase 2), `rendering-lighting.md`, `rendering-materials-geometry.md`.
- **Done when:** `--lab render` clean; the still and motion checks green; the moving test's hook and its bench of planted
  faults (CK-11, `look-stability.md` §4.4) in with 2.08a, each fault found; GPU within `rendering.md` §3.4's rows.
- **In four parts** ([`look-and-sound.md`](look-and-sound.md) §3): 2.08a frame, depth and the torture bench; 2.08b
  surfaces and geometry; 2.08c sun, lamps and shadow; 2.08d the picture. Each lands with `just flicker` clean.
- **Size:** L, **8–14 agent-days**. **Owner can try:** `--lab render`: materials, lights and times of day side by side.

### 2.09 [flow view F1] The flow view's new pass

- **Builds:** `kn-flow-map` (the mapping contract, palettes, colour-vision checks), `kn-flow-trace`, `kn-couple-flow`
  (couple 24), the new `kn-flowview` (game 31) as one instanced pass on the builder's segments, the ghost layer (clear
  frosted glass by default, dark smoked as a setting, `PLAN.md` §25), the Electrical and Fluids lenses, hover read-outs
  in both layers, slow motion, the agent player's flow checks; the networks lab moved onto it. Replaces the prototype
  (see the master's deletions table).
- **Done when:** FV-01 to FV-14 green; CK-11 clean on every machine of the machines, networks and physics labs, whole and
  as glass: every shaft, gear, belt, chain, fan, pump, motor, rod and spool seen working; BS-11 at budget (sign-off at
  the Phase 2 gate).
- **Size:** L, **4–7 agent-days**. **Owner can try:** `--lab networks` with the new flow view; the bench's circuits as
  glass, with current and oil flowing at their real rates.

### 2.10 [builder 2d, rendering part 2] The design language at close range

- **Builds:** the `housing`, `involute_gear`, `helix_coil`, `bellows` and `knurl_grip` generators; controls and lamps
  with internal coordinates and ECE photometry; the `visual` label workflow; in the renderer, the §18.4a look for
  cables, hoses, controls and lamps, lamps with light textures driven by their current, the `DeformCage` binding.
- **Done when:** BLD-09, 10; a turntable review of every family so far, no open `visual` issue; CK-11 clean on every gear, coil,
  bellows, knob, switch and lever they make, which carry a mark, a tooth or a spoke by which their turning shows.
- **With it, 2.10a the asset door:** the manifest and licence check, surface checks, the first fetched surfaces and
  reference boards (`assets.md`), 1 agent-day.
- **Size:** M–L, **4–7 agent-days**. **Owner can try:** the lineup: every family so far side by side, close up.

### 2.11 [builder 2e] The body designer and the body lab

- **Builds:** `kn-surface` (Catmull–Clark with creases and exact evaluation, curves over references and hard points,
  fair curve-network skinning, zebra and curvature), `panel_skin`, `closure_panel`, hinges, latches, `glazing`,
  `seal_profile`, `grille_vent`, lamps on surfaces; templates; aero and buoyancy from the drawn shape; the body lab.
- **Implements:** `builder-body.md`, `PLAN.md` §16. **Done when:** BLD-26–29; a pickup body from a template and one from
  curves; the body lab played clean.
- **Size:** XL, **7–12 agent-days**. The design's plan likely understates it: the mathematics is hard, and "easy for a
  player who is not a designer" is judged by eye.
- **Owner can try:** `--lab body`: shape a car from curves, cut panels and hang doors, see its mass and drag, crash it.

### 2.12 [builder 2f] Machine families and the easy start

- **Builds:** `engine_piston` and its modules (the diesel Pickup's turbocharger, rail pump, glow plugs, EGR cooler),
  the gearbox and drivetrain families with `gear_pair`, sizing recipes and companions, the Phase 2 sub-assemblies, the
  two-layer part card, the first-hour readout counter.
- **Done when:** BLD-03, 04, 07, 34–36; CK-11 clean on the engine pack and its driveline running, idling, stalled and with the
  clutch down: crank, rods, pistons, valves, camshaft, timing drive, accessory belt and each pulley on it, fan, pumps,
  turbocharger, starter, flywheel, clutch, every gearbox shaft and gear, joints, propeller shaft, differential and
  half-shafts, whole and cut away. **Size:** L, **4–7 agent-days**.
- **Owner can try:** place an engine pack, bolt a gearbox to it, stretch the engine from four to six cylinders, run it
  on the bench and watch it in the flow view.

### 2.13 The rest of the Phase 2 families

- **Builds:** the remaining families of `docs/catalogue/` marked Phase 2, to 178 in all (126 A, 52 B), one design sheet
  at a time (`PLAN.md` §15.2 point 10), each through the validator, the turntable and the agent player before the next.
  About 40 arrive with 2.05–2.12; about 140 are left here. Their design sheets and reference boards are written ahead,
  in parallel, as documents (see the master's parallel work).
- **Done when:** every Phase 2 family passes the validator at its corners and 2,000 random points, looks right beside
  its references, and is used by the Pickup or the bench set; and every one with a moving part (motors, alternators, pumps,
  valves, cylinders, winches, chains, belts, brakes, axles, fans) passes CK-11 on the bench, driven by its own physics:
  a hydraulic cylinder's rod, a valve's spool and a pump's shaft are seen to work, not only their hoses.
- **Size:** XL, **20–40 agent-days** (about 0.15–0.3 a family). **Owner can try:** the lineup grows family by family.
- **A conflict to know:** `PLAN.md` §12.5 puts the rail families in Phase 2; the catalogue puts all nine in Phase 5,
  where the train needs them. This roadmap follows the catalogue and asks the owner at CP-2; if §12.5 stands, they join
  this step at about +2–3 agent-days.

### 2.14 [computers C1] The VM boundary

- **Builds:** `kn-luau` (script 10) with patches P1–P4 and P6, the sandbox, cycles with overrun and watchdog, memory
  caps, faults, randomness. **Done when:** CMP-09, 11, 12, 12a green; the hostile corpus fuzzed for an hour clean.
- **Size:** L, **3–6 agent-days**. **Owner can try:** nothing on screen yet.

### 2.15 [computers C2] Hardware and I/O

- **Builds:** `kn-computer-hw`, `kn-computer`, the `kn-net-dc` channel elements, `kn-couple-computers` in the step;
  the `controller` family (Phase 2 A). **Done when:** CMP-01 to 05 green; scene S1 without buses or screens in budget.
- **Size:** L, **3–6 agent-days**. **Owner can try:** a controller on the bench reading a switch and driving a relay.

### 2.16 [computers C3] Buses

- **Builds:** `kn-bus` (networks 10): CAN and CAN FD with physical health, LIN, RS-485 and Modbus, then Ethernet;
  gateways, diagnostics, reflashing. The CAN frame and arbitration logic is ported from the first game's tested
  `kn-bus` (`computers.md` §8.4). `kn-bus` sits in the core's networks group, so the networks gate's scenes re-run.
- **Done when:** CMP-06 to 08 green; S4 within budget; scenes C, D, E unchanged. **Size:** M, **3–5 agent-days**.
- **Owner can try:** two controllers talking over a CAN bus; pull a terminator and watch the errors.

### 2.17 [sound S0] The sound runtime

- **Builds:** `kn-dsp`, the `kn-sound` facade, render and director threads, rings, null, offline and device sinks, the
  silent path, `--sound-render`, the agent player's `audio_capture`, `kn-sound-analysis`, the master limiter;
  `kn-audio-host`.
- **Done when:** an offline render bit-identical twice and at 1 and 2 workers; a silent run provably never constructs
  an audio host; a 1-hour soak with no underrun; SND-15 to 17 pass. **Size:** M, **3–5 agent-days**.
- **Owner can try:** nothing audible yet, by design: every automated run stays silent.

### 2.18 [sound S1] Sound in space

- **Builds:** propagation (retarded time, ISO 9613-1 and -2, ground, barriers), third-order ambisonics, binaural and
  speaker decoding, occlusion, cab transmission, reverb zones and FDN, the modal contact framework, UI sounds,
  `--lab sound` bench 4.
- **Done when:** SND-04 to 06, 13, 14, 18 pass; listening gate **L0** (a drive-by, a tunnel, a cab in and out) judged
  by the owner at checkpoint CP-6. **Size:** L, **4–7 agent-days**.
- **After it, 2.18a the grain bank and `just clicks`** ([`look-and-sound.md`](look-and-sound.md) §3), 1–2 agent-days.
- **Owner can try:** `--lab sound` bench 4, with sound on, by choice.

### 2.19 [interface U1 part 2] The builder's interface, finished

- **Builds:** the command palette, booklet page layout, the bench's plots, the text editor surface, the rebinding
  screen on `kn-input-map`, the UI audit tool. **Done when:** UI-03, 04, 06, 13 on the builder's panels.
- **Size:** M, **3–5 agent-days**. **Owner can try:** rebind any key; search and place any part by its name.

### 2.20 [flow view F2] Schematics

- **Builds:** `kn-schematic` (view 11): circuits drawn to IEC 60617, ISO 1219 and ISA-5.1, linked selection, SVG and
  PDF export; probes and CSV. **Done when:** a trailer-lights circuit and a log-splitter's hydraulics exported and
  checked against hand-drawn references (MKR cases). **Size:** M, **3–5 agent-days**.
- **Owner can try:** open any bench circuit as a schematic, click a wire and see it highlighted on the machine.

### 2.21 [builder 2g] Kits and manuals

- **Builds:** `kn-kit`; manuals by assembly-by-disassembly, step checks, bench goals, the flippable booklet; the first
  kits (lamp and relay, starter circuit, cylinder rig). **Done when:** BLD-37, 38; BLD-39 with three kits.
- **Size:** M, **2–4 agent-days**. **Owner can try:** build the starter-circuit kit from its booklet, step by step.

### 2.22 [world W0] The world's foundations

- **Builds:** `kn-world-core`'s schema (`kn-align` exists since 1.13), `kn-world-cli`, the 1 km fixture region by hand,
  the validator's skeleton with mutation tests, `--lab world`. **Done when:** the fixture bakes and validates in CI;
  WLD-01, WLD-19 (subset), WLD-27. **Size:** M, **2–4 agent-days**.
- **Owner can try:** `--lab world`: walk and drive the 1 km fixture.

### 2.23 Validation for Phase 2

- **Builds:** the stated-accuracy table as the in-game manual's accuracy page (`validation.md` §5, `PLAN.md` §24.1);
  datasheet-driven parameters so MKR-02 (workshop wiring) and MKR-03 (log splitter) build from catalogue parts alone.
- **Done when:** both maker cases built in the builder and within their tolerances. **Size:** S, **1–2 agent-days**.
- **Owner can try:** build a log splitter on the bench and read its cycle time.

### 2.24 [builder 2h] Scale, sharing and the Phase 2 gate

- **Builds:** monster scenes B1–B7 (load, route and edit the 100,000-part vehicle; sculpt a sports car; the lineup of
  about 4,090 presets; the validator over the whole catalogue; the genset kit), sharing archives, mod hooks; the
  memory of building with the world loaded measured (`consistency.md` §5 item 6).
- **Done when:** BLD-11, 24, 41–43 green; B1–B7 within `builder.md` §6.2 (B1 cold load ≤ 8 s, ≤ 4.8 GB); BS-02, BS-07,
  BS-10, BS-11 at budget; the torture bench and every lab clean on `just flicker` at every tier, the moving test (CK-11)
  with it, on the hand-built pickup too; the agent player
  builds the pickup's chassis, engine, driveline and body by hand; zero open issues on the builder and renderer
  labels. Checkpoint **CP-7**: the owner reviews the shots, the lineup, the body lab and the hand-built pickup (the
  second engine checkpoint).
- **Size:** L, **4–8 agent-days**. B1's 8 s and 4.8 GB are the riskiest numbers in the builder.
- **Owner can try:** load and edit the 100,000-part vehicle; build the pickup yourself.
