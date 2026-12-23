# Damage and wear simulation design

Master architecture and cross-cutting specification for Kinetic's structural failure, impacts and crashes, wear,
corrosion, weathering, physical faults and workshop repair core (Phase 1g, step 6 of `PLAN.md` §17.7; plan sections
5.3a, 5.3b, 12.1, 12.3, 15.2, 16.2, 17.1a, 17.6, 17.6a, 18.1a, 21, 22, 23 and 24).

To keep every design document focused and well under 900 lines, the three domain physics specifications live alongside
this master hub:

| Document | Scope | Key models chosen |
| --- | --- | --- |
| **[`damage-wear-structure.md`](damage-wear-structure.md)** | Structural failure, joints, welds & fatigue (`kn-structure`, `kn-fatigue`) | Extended catalogue sections + open-section warping torsion, $M$–$N$–$V$–$T$ Orbison/EC3 yield & pseudo-force plastic hinges, Euler/Johnson & EN 1993-1-1 buckling (column, LTB, local class-4, cylinder rod), VDI 2230 bolted joints (preload, slip, Junker loosening, shear-off), EN 1993-1-8 / AWS D1.1 welds + Al HAZ + spot welds, ASME BTH-1 pin lugs, EN 1993-1-9 / 1999-1-3 S–N + Goodman + Palmgren–Miner + streaming 4-point ASTM E1049 rainflow counting, hitch-free incremental group re-splitting |
| **[`damage-wear-impacts.md`](damage-wear-impacts.md)** | Impacts, crashes, panel deformation, glazing & fire (`kn-impact`, `kn-fire`) | Contact-impulse crush work (`ExternalRow::Crush`), Abramowicz–Jones / Wierzbicki axial super-folding + Cowper–Symonds rate strengthening, coarse `DeformCage` yield-line/membrane denting & shear-plug hole sizing with co-deformed collision shapes, UN ECE R43 toughened dicing vs laminated spiderweb glazing, geometry-driven secondary failures (radiators, pinched hoses/cables, jammed doors, bent rims), Babrauskas pool/surface fire HRR + EN 1993-1-2 steel softening + extinguisher suppression |
| **[`damage-wear-wear-faults.md`](damage-wear-wear-faults.md)** | Wear, corrosion, weathering, faults & repair (`kn-wear`, `kn-corrosion`, `kn-fault`) | Zero-timer wear: tyre/track hand-offs (`tyres.md`, `tracks.md`), temperature-dependent Archard brakes + SAE J866 fade + DOT brake-fluid boiling, clutch slip wear, ISO 281 $L_{10m}$ bearings & Archard $PV$ pin bushes, elastomer/hose ageing → real `kn-net-fluid` orifice leaks, ISO 16889 / 5011 cake-clogging filters & bypass cascade, oil oxidation/soot/ISO 4406 cleanliness, Rabinowicz bucket-tooth wear (`terrain.md`), IEC 60085 Arrhenius insulation + Holm contact erosion, battery/engine/drivetrain hand-offs (`machines*.md`), ISO 9223/9224 corrosion, zero-health-bar workshop diagnosis & service inserts |

**Hardware target:** Apple M4 Mac mini (10 CPU cores: 4P + 6E; 16 GB unified memory), 60 fps (16.7 ms frame) with
physics and networks stepped at 240 Hz (4 steps/frame), total game memory strictly well under 6 GB.

**Clean-room rule:** Every stress law, buckling curve, crush equation, wear coefficient, fatigue rule and corrosion
exponent comes from public engineering textbooks, peer-reviewed papers and international standards (EN, ISO, IEC, ASTM,
ASME, AWS, VDI, SAE, UN ECE, FMVSS, UIC, SFPE). Nothing is derived from any other game, and no GPL code or tool is used.

---

## 1. Requirements from the rebuild plan

Every damage-and-wear gap audited from the first game (`PLAN.md` §5.3a–5.3b, §17.6a, §18.1a, §23) is built into the
core by construction:

- **No fake break speeds or hidden health bars:** Every fracture, dent, leak, short circuit, blown fuse, bearing seizure
  and engine fault comes from real forces, real material strengths, real wear physics and real placed parts.
- **Sustained load, flexibility and fatigue everywhere:** Joints and welded frames yield and fail under sustained load,
  twist/deflect visibly, buckle under compression, and accumulate fatigue on **every** member and weld (not only welds).
  *Not yet designed:* rigid groups do not deflect and the reduced core has no flexible bodies. The design adds (a) a
  quasi-static **rendered deflection** of each welded group from its frame displacements $\mathbf{u}$ (an influence
  table for displacements at the render nodes), and (b) the group's **modal response** (1–3 modes,
  `damage-wear-structure.md` §7.2) for dynamics and fatigue. Long articulated members (crane booms, jibs, excavator
  arms) need a floating-frame flexible body with a few modes (Shabana, *Dynamics of Multibody Systems*, 4th ed., 2013):
  either it is designed in Phase 1g, or `fidelity.md`'s "twist and deflect visibly" is narrowed to the rendered
  quasi-static bend. Boom fatigue under hoisting (EN 13001's dynamic factor $\varphi_2 \approx 1.1\text{–}1.4$, value
  reproduced from memory: verify against EN 13001-2) depends on it.
- **Soft-body deformation & real holes:** Body panels and frames dent, crease and tear by their real material and
  thickness; collision shapes dent with the drawn mesh; holes are sized by the real impact force and material; full
  vertex deformation runs near the player (LOD0) while farther vehicles keep exact rigid breakage and energy absorption.
- **Fire and broken pieces:** Fire follows a real ignition/heat-release/spread/suppression model; broken pieces become
  real `kn-physics` bodies that float, sink, collide and burn by their own physics.
- **Full-state saves and real repairs:** Saves persist every dent, bend, crack, pad/tread/tooth wear, fatigue counter,
  blown fuse, burnt cable, oil state and broken piece. A repair is a real repair, never a respawn.

---

## 2. Multi-rate coupling architecture and solver hooks

### 2.1 Four-cadence execution model

Damage and wear span nine orders of magnitude in timescale—from a `4 ms` crash impulse to `10 years` of coastal steel
corrosion. Running everything at 240 Hz would burn CPU; running impacts at 1 Hz would miss crashes. `kn-couple-damage`
therefore runs four deterministic cadences driven strictly by integer `step_index: u64` (`t = step_index / 240.0`):

| Cadence | What executes | Why this rate |
| --- | --- | --- |
| **240 Hz** (every physics step) | (a) Articulated tree & loop joint fracture + plastic hinge check; (b) `ExternalRow::Crush` plastic force cap & energy accumulation on active contacts; (c) High-impact `Frame` wake promotion; (d) Lightweight `f64` wear/cycle/peak-envelope accumulators (`< 5 ns/part`) | Captures exact crash impulses, shock fracture, and contact energy conservation with zero missed spikes |
| **60 Hz** (`step % 4 == 0`) | (a) Awake rigid-group fracture checks through influence tables + triangle screen, on physical loads (energy-equivalent impact loads and the group's modal response; never one step's λ/h; `damage-wear-structure.md` §7.2); (b) recording each group's mode coefficients for fatigue, evaluated off the critical path and committed every 240 steps; (c) event-to-event breaking by Woodbury under a deterministic work-unit cap, background refactors taken up at a fixed step; (d) LOD0 `DeformCage` plastic projection, collision update & dirty-vertex publish; (e) Glazing fracture & secondary geometry overlap (pinched hoses/cables, radiator punctures); (f) Active `kn-fire` HRR & `kn-net-heat` injection | Aligns 1:1 with rendered frames; eliminates 75% of redundant static frame solves while remaining visually instant |
| **1 Hz** (`step % 240 == 0`) | `kn-wear` state commits: brake pad/disc thickness & DTV, DOT moisture/boil check, clutch bite shift, ISO 281 bearing life & clearance knock, hose/seal Arrhenius ageing → `kn-net-fluid` orifice updates, ISO 16889/5011 filter clogging & bypass, oil oxidation/soot/ISO 4406, bucket-tooth blunting (`terrain.md`), IEC 60085 insulation $R_{\text{ins}}$, Holm contact resistance; `kn-fault` symptom registry update | Wear rates change negligibly over 1 second. The commit is spread over 60 frames by `item_id mod 60` (about 0.01 ms a frame), and idle parts (parked, unloaded, asleep) skip the 240 Hz accumulators; 15,000 active items still cost about 0.3 ms a frame (estimate), so the `0.2 ms` figure holds only with idle parts skipped |
| **0.01 Hz** (`step % 24000 == 0`) & **Time Skip** | `kn-corrosion` ISO 9223/9224 wall thinning, finish chipping/zinc depletion, seized fastener torque, dirt/soot/UV surface weathering, plus closed-form `advance_calendar(dt_secs, env_segments)` over `(duration, rate)` segments (`damage-wear-wear-faults.md` §5.3) for multi-day/year player sleep & accelerated-time stress runs | Exact closed-form analytical power-law/Arrhenius integration; `< 0.05 ms` live, `< 1 ms` for a 1-year skip |

### 2.2 Physics-agnostic solver hooks (`kn-physics` and `kn-net-*` stay clean)

`kn-physics` and `kn-net-*` never depend on `kn-impact`, `kn-wear`, `kn-fatigue`, `kn-corrosion`, or `kn-fire`:
1. **`ExternalRow::Crush` (`kn-constraint`, shared row mechanism with `terrain.md` & `tyres-tracks-rail.md`):** Allows a
   contact on a crushable body to clamp its normal impulse at `λ_n ≤ F_crush · h` while stroke `δ_c < δ_max`, returning
   exact dissipated crush impulse to `kn-impact` without modifying `kn-physics`'s core contact math.
2. **`World::set_joint_rest_offset(joint, Pose)` & `World::set_joint_clearance(joint, f64)` (`kn-physics`):** Applies
   permanent plastic bends (`kn-structure` hinges) and worn pin/bearing backlash (`kn-wear`) cleanly inside Featherstone
   trees without touching body velocities directly. **Built** (`docs/decisions.md` §533, §534): the first as
   `World::bend_joint`, beside members that bend by themselves (`World::set_joint_ductility`); a joint with play leaves
   its tree and is held by rows of its own.
3. **`World::set_mass`, `World::remove_body`, `World::add_body`, `World::break_joint` (already in `kn-physics`):** Used
   directly by incremental rigid-group re-splitting (`damage-wear-structure.md` §6.1), extended only with
   `World::update_sub_collider(body, sub_idx, DeformMeshView)` for LOD0 co-deforming panels.
4. **Standard `kn-net-*` element parameters (zero new solver math):** Leaks are real `Orifice { area }` elements in
   `kn-net-fluid`; clogged filters adjust `Orifice`/`Filter` conductance; vapour lock injects gas compliance into caliper
   `Volume`; pinched cables insert real shunt `Resistor` to chassis earth or open a `Switch` in `kn-net-dc`/`kn-net-ac`;
   degraded insulation lowers a shunt conductance $1 / R_{\text{ins}}$ to PE; fire injects `HeatSource` watts into
   `kn-net-heat`.

---

## 3. Cross-system seams

### 3.1 Physics and structure (`kn-physics`, `kn-structure`)

- Every joint and rigid-group load comes straight from `kn-physics` (`World::joint_load`, `World::body_loads`); `kn-structure`
  never differentiates positions or velocities.
- When `World::teleport` runs, it resets `kn-structure` load histories and clears the current step's contact crush
  accumulators (preserving all permanent plastic dents, bends, cracks and wear!) so teleporting a vehicle never dents
  or breaks it (`PLAN.md` R6).
- Broken pieces spawn as full `kn-physics` dynamic bodies carrying their true `MassProperties`, colliders, materials,
  `AeroPanel`s and `HydroMesh`es (so wooden planks float, steel beams sink, and burning debris keeps burning).

### 3.2 Networks (`kn-net-dc`, `kn-net-ac`, `kn-net-fluid`, `kn-net-heat`, `kn-net-protection`)

- **Open circuits, shorts & arcs:** Severed cables open; crushed cables short to chassis earth (`5–50 mΩ`); Arrhenius
  insulation breakdown lowers $R_{\text{ins}}$ until RCDs trip or arcing faults ignite; corroded earth straps raise $R_c$;
  overloaded contacts weld shut; blown fuses stay open until swapped.
- **Fluid leaks, bursts & clogging:** Aged seals and punctured radiators/tanks open real `Orifice` leaks draining real
  reservoirs; burst hydraulic hoses drop system pressure and fire oil jets (and trigger placed hose-burst valves);
  clogged filters rise in $\Delta p$ and open their bypass valve; boiled brake fluid creates real compressibility in the
  caliper volume.
- **Thermal feedback:** Brake/clutch slip heat, bearing spalling friction heat, $I^2 R_c$ loose-terminal heat and fire
  HRR all flow into `kn-net-heat`, driving EN 1993-1-2 structural softening, elastomer/insulation Arrhenius ageing, and
  visible glowing rotors/exhaust manifolds!

### 3.3 Terrain, traction, machines and air/water seams

- **Terrain & traction:** `tyres.md` owns tread wear, punctures and bead unseating; `tracks.md` owns pin-bush pitch
  elongation; `terrain.md` supplies `PatchSample.abrasiveness` and cutting forces to `kn-wear`'s Rabinowicz bucket-tooth
  wear, which feeds blunted tip radius back into `terrain.md`'s McKyes/Terzaghi cutting resistance!
- **Machines (`machines*.md`):** `machines-engines.md` supplies soot blow-by, cylinder compression, injector erosion and
  DPF state; `machines-drivetrain.md` supplies clutch slip energy, ISO 6336 gear fatigue and shear-bolt loads;
  `machines-electric.md` supplies winding temperatures and brush currents; `machines-storage.md` supplies battery SoH,
  resistance growth and thermal runaway ignition into `kn-fire`.
- **Air & water (`air-water*.md`):** `kn-impact` torn-panel hole area $A_{\text{hole}}$ opens real watertight breaches
  in `kn-flood` (`air-water-hydro.md`) and vent holes in `kn-aero-surface`; wave slamming impulses feed hull-plate
  fatigue (`kn_couple_air_water::Plating`, `decisions.md` §1194) and denting; `kn-water-surface` seawater immersion and `kn-weather` salt/humidity drive `kn-corrosion` C4/C5.

### 3.4 Renderer seam (`PLAN.md` §14.4a, §21)

Every visual change comes strictly from solver state—zero canned "damage states":
- **Mesh deformation:** Only panels modified on frame $k$ stream their compact `DeformCage` displacement buffer (`~1–3 KB`)
  to a GPU storage buffer; the panel vertex shader applies the pre-baked 3-weight barycentric blend and perturbs normals
  + micro-wrinkle crease shading on the GPU (keeping instanced intact parts at zero overhead!).
- **Materials & weathering:** Per-part fields of the one `PartSurfaceState` (`rendering-materials-geometry.md` §1.1): damage writes `(paint_chip, rust_frac, dust, mud, soot, temp_k)`, weather writes wetness and snow;
  drives layered PBR roughness, bare-metal exposure, rust streaks, glowing brake discs/manifolds and scorched burn marks.
- **Cracks, glass & leaks:** Fatigue cracks (`D ∈ [0.75, 1.0]`) and laminated windscreen impacts spawn parametric decals
  at the exact hot-spot / impact UV; toughened glass spawns cubic dice particles; active fluid `Orifice` leaks spawn
  dripping/spraying fluid particles + ground puddles sized to real `Q_leak`; active fires drive volumetric flame/smoke
  plumes scaled by exact HRR $\dot{Q}$.
- **Flow view (`PLAN.md` §14.3, §14.4a):** Adds an optional **Stress & Faults** lens showing live structural von Mises
  utilisation (blue → yellow → red), active fatigue hot-spots, pulsing fault highlights on open fuses / leaking seals /
  clogged filters / hot terminals, and heat-haze/incandescence.

### 3.5 Sound seam (`PLAN.md` §22.1)

Every acoustic event reads its exact physical trigger:
- **Structural:** Yielding steel groans/creaks proportional to plastic hinge rate $|\dot{\theta}_p|$; bolt friction slip
  emits sharp metallic *cracks*; brittle fracture / glass dicing / hose bursts emit impulsive transients scaled by
  released elastic strain energy $U_e$!
- **Impacts:** Metallic crumple bangs and scraping screeches driven by normal plastic power $\dot{E}_p$ and tangential
  sliding power $|\boldsymbol{\lambda}_t \cdot \mathbf{v}_t / h|$, spectrally shaped by material (`steel` clang vs `Al`
  dull thud vs `CFRP` crackle vs `PP` hollow pop).
- **Wear & faults:** Spalled bearings emit shaft-speed-tracked rumble/whine scaled by `spall_level`; worn pin bushes
  clunk on load reversals proportional to `clearance_mm`; worn-to-metal brakes screech/grind; pressurised air/hydraulic
  leaks hiss proportionally to choked/orifice velocity; loose electrical arcs buzz/crackle.

### 3.6 Full-state saves (`PLAN.md` §17.6a, §22.4)

Saving a vehicle or world serialises a deterministic binary/versioned snapshot of **every** non-default state:
- Broken/fractured edge bitsets, plastic hinge rotations $\boldsymbol{\theta}_p$, and detached piece `BodyId` graphs;
- Active `FatigueHotspot` Miner $D$ and 32-entry rainflow stacks (delta-compressed; intact zero-damage edges store `0 B`);
- Non-zero `DeformCage` plastic displacements (quantised to `0.25 mm` `i16` deltas + `tear_mask` — ~1.2 KB per crashed
  panel, `0 B` for undamaged panels!), glazing impact lists, and rim runouts;
- All wear states (tread, pads, discs, clutch, bearings, seals/leaks, filters, oil health, teeth, insulation, contacts,
  fuses) and corrosion/dirt records.
- **Invariant:** Save → load → continue produces **bit-identical** simulation hashes against an uninterrupted run!

---

## 4. Two layers over one simulation (`PLAN.md` §24)

The physics is 100% identical for every player; only presentation and workflow guidance change:

| Aspect | Default Layer (Plain Game) | Opt-In Engineering Layer (`PLAN.md` §24) |
| --- | --- | --- |
| **Damage & crash visibility** | Visually bent beams, dented panels, cracked glass, leaking oil drips, smoke, sparks, warning lamps; plain tooltip ("Radiator punctured — leaking coolant", "Front brake pad worn out") | Full stress & utilisation overlay ($\sigma_{\text{vm}}/f_y$, $\sigma_{w,\text{eq}}$, buckling $\chi$, VDI 2230 preload $F_M$ & slip margin, exact crush energy kJ, tear area $\text{mm}^2$) |
| **Wear & upkeep** | Simple service indicators on the workshop clipboard ("Oil dirty — change soon", "Air filter clogged", "Grease boom pins") + one-click **Quick Service** at owned workshops (executes real swaps & fluid changes, never respawns) | Exact measured values via on-foot tools & live plots: ISO 4406 cleanliness code, remaining ISO 281 $L_{10m}$ hours, ASTM E1049 rainflow histogram & Miner $D$, Archard pad/disc µm, $R_{\text{ins}}$ MΩ, ISO 9224 µm/yr corrosion rate, CSV export |
| **Builder & service inserts** | Plain-name presets ("Standard pads", "Heavy-duty towing pads", "Fine fuel filter", "Standard shear bolt"); friendly red/amber hints if a beam, bolt or hose is undersized | Full datasheet entry: EN 10025 steel grade, EN 1993-1-9 detail category, ISO 898 bolt class & torque spec, SAE J866 friction code, ISO 16889 $\beta_x$ & $M_{\text{cap}}$, IEC 60085 thermal class; headless `kn-forge` fatigue/crash sweeps |

---

## 5. Monster scenes, budgets and memory (100× bar, `PLAN.md` §17.1a)

All six monster scenes (**DW1–DW6**) are built as headless benches in `kn-stress` and interactive views in `--lab damage`,
measured in release mode on the Apple M4 Mac mini (4 P + 6 E cores; the simulation has about 4.0 P-units in the game frame, under the background-load harness, `consistency.md` §3.1; 16 GB RAM, 60 fps = 16.7 ms frame, 240 Hz physics/net +
60 Hz structure/impact + 1 Hz wear).

### 5.1 Scene definitions

| ID | Scene | Size at 1× (aligned with §17.1a 100× bar) | What it stress-tests |
| --- | --- | --- | --- |
| **DW1** | **100,000-Part Structure Collapsing** (`PLAN.md` §17.1a) | A 100,000-part steel industrial truss/bridge + multi-storey crane gantry (grouped into 400 welded `Frame` rigid groups, bolted splice plates, gusset welds, pinned lattice chords) with main support columns blasted/overloaded to trigger a progressive buckling + plastic-hinge + fracture collapse | Large-scale `kn-structure` 8-wide SIMD frame solves, Euler/EC3 buckling cascade, hitch-free incremental group re-splitting under 4 ms refactor cap, exact parallel-axis mass splits, debris collisions |
| **DW2** | **100-Vehicle Pile-Up** | 100 full pickup/truck vehicles (16 closest at LOD0 with full `DeformCage` co-deforming panels & colliders; 84 at LOD1 with `ExternalRow::Crush` + frame plastic hinges + rigid breakage; 100 glazing sets, radiators, harnesses, hydraulic/brake lines) colliding in a motorway chain-reaction pile-up at `25 m/s` | Contact-impulse crush compliance, parallel `DeformCage` plastic projection & collider sync, toughened/laminated glass shatter, secondary radiator leaks & cable shorts blowing real fuses |
| **DW3** | **Crane Fatiguing Over 1 Simulated Year (Accelerated Time)** | 20 all-terrain cranes & 20 excavators (16,000 active structural/weld/bolt hot-spots + 2,400 ISO 281 bearings + 800 hydraulic hoses/filters) run through **1 full simulated year** of lift/dig duty cycles (accelerated duty replay + periodic 24 h / 30-day calendar time skips with coastal C4/C5 corrosion) | Streaming 4-point ASTM E1049 rainflow counting throughput, Miner $D$ crack growth ($0.75 \to 1.0$) & boom fracture, ISO 281 bearing spalling/seizure, filter clogging/bypass cascade, exact calendar corrosion time-skip parity |
| **DW4** | **100-Vehicle Fleet Wear, Leaks & Faults** | 100 working vehicles (400 brakes fading on downhill descent, 100 clutches slipping, 600 bearings, 400 filters clogging, 8,500 hoses ageing/weeping, 12,800 cables thermally ageing) coupled live to `kn-physics` & `kn-net-*` | 1 Hz wear commit throughput, dynamic `kn-net-fluid` leak orifices & bypasses, `kn-net-dc/ac` insulation/contact degradation without topology refactor hitches |
| **DW5** | **Industrial Fire & Structural Softening Cascade** | 10 burning fuel/oil pools + 2 Li-ion thermal-runaway battery racks beneath loaded steel frames, pressurised hydraulic lines and CO₂/foam suppression systems in gusty wind | `kn-fire` Babrauskas HRR, `kn-net-heat` coupling, EN 1993-1-2 high-temperature steel yield collapse, hose thermal burst, extinguisher suppression |
| **DW6** | **Everything-at-Once Damage & Wear** | 25 collapsing/crashing vehicles (16 LOD0) + 1× 25,000-part collapsing structure + 20 fatiguing cranes/excavators + 50 wearing fleet machines + 4 active fires, coupled to `kn-physics`, `kn-net`, `kn-terrain` & `kn-hydro` | Full multi-domain Phase 1g core integration at 240 Hz under simultaneous fracture, crush, wear and fire |

### 5.2 Per-frame CPU budgets (at 1×), 1×–8× scaling and peak memory

Times are **per rendered 60 fps frame** (4 × 240 Hz steps + 1 × 60 Hz damage/structure step + amortized 1 Hz wear).
The bold figures are the design's targets. Where the pre-validation priced them from the core's measured numbers,
its **estimates** are given beside them (`docs/research/prevalidate-damage-wear.md` §1.8); none is measured yet.
Scene I's weld checks alone are estimated at 0.6–1.8 ms with influence tables (8.4 ms measured today). Scene I is a
stress scene, not the shared G1 frame (`docs/decisions.md` §27), so these checks are its own share, not inside G1's
physics row; fatigue must still be deferred off the frame for scene I to fit its 8 ms.

| Scene | Damage+Wear Avg (1×) | Damage+Wear Worst (1×) | Total Sim Avg / Worst (1×) | Peak D+W RAM (1×) | Peak Total Process RAM (1×) | Scaling 2× (D+W) | Scaling 4× (D+W) | Scaling 8× (D+W) | Linear ratio `8×/1×` |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| **DW1 — 100k-Part Collapse** | **≤ 3.5 ms** | **≤ 8 ms (estimate)**, only with a work-unit cap of ~2–3 chassis-size or ~30–60 100-node breaks a frame; one chassis-size break costs 1.2–2.5 ms wall (estimate) | ≤ 7.5 / 14.5 ms | **≤ 72 MB**, which **requires** welded groups capped or substructured over ~300 nodes and full influence tables only for shared shapes (without them 0.15–1.0 GB, estimate) | ≤ 380 MB | ≤ 7.2 ms | ≤ 14.8 ms | ≤ 30.5 ms | ≤ 8.7× |
| **DW2 — 100-Vehicle Pile-Up** | **≤ 2.8 ms** (estimate ~1–3 all at LOD0; ~0.5–1.5 with LOD) | **≤ 6.0 ms** (estimate 4–8 all at LOD0; 3–5 with LOD) | ≤ 7.8 / 12.5 ms | ≤ 24 MB | ≤ 310 MB | ≤ 5.8 ms | ≤ 11.8 ms | ≤ 24.5 ms | ≤ 8.8× |
| **DW3 — Crane Year Fatigue (Accel.)** | **≤ 1.2 ms** (1 yr batch `< 12 s` headless **by duty-rate extrapolation**, $\Delta D = \dot{D}_{\text{duty}} \Delta t$, not by simulation: a year at 240 Hz is 7.6e9 steps; tolerance for non-repeating duty to be stated with the bench) | **≤ 2.2 ms** (1-yr time skip `< 1.0 ms`) | ≤ 4.5 / 7.5 ms | ≤ 18 MB | ≤ 160 MB | ≤ 2.5 ms | ≤ 5.1 ms | ≤ 10.4 ms | ≤ 8.7× |
| **DW4 — 100-Vehicle Wear & Leaks** | **≤ 0.8 ms** | **≤ 1.8 ms** | ≤ 7.2 / 11.2 ms | ≤ 14 MB | ≤ 290 MB | ≤ 1.7 ms | ≤ 3.5 ms | ≤ 7.2 ms | ≤ 9.0× |
| **DW5 — Fire & Softening** | **≤ 0.6 ms** | **≤ 1.5 ms** | ≤ 3.5 / 6.5 ms | ≤ 8 MB | ≤ 110 MB | ≤ 1.3 ms | ≤ 2.7 ms | ≤ 5.5 ms | ≤ 9.2× |
| **DW6 — Everything-at-Once** | **≤ 3.8 ms** | **≤ 7.0 ms** | **≤ 8.0 / 12.0 ms** (no frame > 16.7 ms steady) | **≤ 64 MB** | **≤ 480 MB** | ≤ 7.8 ms | ≤ 16.0 ms | ≤ 33.0 ms | ≤ 8.7× |

**Memory safety against the 16 GB machine / 6 GB cap (`PLAN.md` §3.1, `decisions.md` §17):**
- Peak RAM of all damage-and-wear crates combined (`kn-structure` LU + `kn-fatigue` + `kn-impact` cages + `kn-wear` +
  `kn-corrosion` + `kn-fire`) is **≤ 72 MB** during a 100,000-part collapse (DW1 at 1×) and **≤ 580 MB** at 8×.
  Factors cost **9.4 KB a plate-like node** (scene I measured), not 1.2 KB, so unique welded groups would need
  0.1–0.9 GB for 100,000 nodes (estimate); **capping or substructuring groups over ~300 nodes and keeping full
  influence tables only for shared shapes are therefore requirements** (`damage-wear-structure.md` §7.1), tested by DW1's
  memory figure (decided 2026-12-12, consistency pass C14). With that,
  keeping total process memory (including full physics, networks, terrain and Bevy renderer) **well under 2.5 GB**
  (> 3.5 GB headroom below the 6 GB ceiling).
- As in `decisions.md` §17, `kn-stress` enforces the strict 6 GB process memory guard across all `×1..×8` sweeps and
  caps spawned fracture fragments during pathological collapse fuzzing via minimum-fragment merge thresholds (`< 50 g`
  splinters become GPU debris particles rather than full `kn-physics` rigid bodies).

---

## 6. Strict determinism rules

Every damage and wear crate obeys `PLAN.md` §17.4 (`decisions.md` §17):

1. **Transcendentals:** Every `sqrt`, `pow`, `exp`, `ln`, `log10`, `sin`, `cos`, `atan2`, `tanh`, `hypot` calls
   `kn_math::det` (`libm`). Never `f64::powf`, `f64::exp`, or platform libm.
2. **Zero `HashMap` / `HashSet` iteration:** All structural edges, fatigue hot-spots, crush zones, `DeformCage`s, wear
   states, fire nodes and fault records live in flat `Vec`s indexed by dense deterministic IDs (`EdgeId`, `PartId`,
   `GroupId`, `CageId`). Parallel workers write strictly to pre-indexed output slots and merge/mutate `kn-physics` and
   `kn-net` in sorted ID order!
3. **No wall-clock time:** Fatigue cycles, Arrhenius integration, corrosion age, fire burn duration and the 4 ms
   refactor budget queue never read wall-clock time! (Note: the cascade refactor cap uses a deterministic **operation
   work-unit budget**—e.g. `max_factor_nnz_per_frame = 250_000` calibrated to `~4 ms` on M4—**never** `Instant::now()`,
   so 1-thread and 10-thread runs refactor the exact same groups on the exact same frame!)
4. **Bit-identical verification:** `just stress damage` hashes `(broken_edge_bitset, plastic_hinges, fatigue_miner_d,
   deform_cage_disps, wear_states, corrosion_loss, fire_hrr, body_poses)` at 1 thread vs 10 threads across DW1–DW6 and
   asserts **0 bit difference**, plus exact save/restore round-trip bit equality and a 4-hour DW6 soak test with flat
   RAM and zero NaNs.

---

## 7. Master validation summary and stated-accuracy table

### 7.1 Validation suite (`39` cases: `35` CI + `4` Gate)

- **Structural failure, joints, welds & fatigue (`STR-01`–`STR-16`, 14 CI + 2 Gate):** Defined in
  [`damage-wear-structure.md` §8.1](damage-wear-structure.md#81-validation-table).
- **Impacts, crashes, glazing & fire (`IMP-01`–`IMP-08`, 7 CI + 1 Gate):** Defined in
  [`damage-wear-impacts.md` §8.2](damage-wear-impacts.md#82-validation-table-imp-01-to-imp-08).
- **Wear, corrosion, faults & workshop repair (`WR-01`–`WR-15`, 14 CI + 1 Gate):** Defined in
  [`damage-wear-wear-faults.md` §5.2](damage-wear-wear-faults.md#52-validation-table-wr-01-to-wr-15).

**Permissive offline reference tools (never shipped, zero GPL):** SciPy/NumPy (BSD-3-Clause) for analytical verification
of EN 1993-1-1/1-8/1-9 equations, ASTM E1049 rainflow, Abramowicz–Jones crush, ISO 281 $a_{\text{ISO}}$, and ISO 9224
curves. GPL tools (CalculiX, Code_Aster, etc.) are strictly excluded.

### 7.2 Stated-accuracy table (extension to `validation.md` §5 for the in-game manual)

| Model | What it captures | What it does **not** capture | Stated accuracy (within regime) | Validated by |
| --- | --- | --- | --- | --- |
| **Member stress, plasticity & buckling** (`kn-structure`) | Axial, biaxial bending, shear, warping torsion, Orbison/EC3 plastic hinges, Euler/Johnson & EN 1993-1-1 column/LTB/local buckling, cylinder rod buckling | 3D solid stress-concentration FEM around arbitrary fillets, cyclic Bauschinger softening beyond bilinear kinematic hardening | Linear beam stress & Euler/EC3 buckling: **±0.5 %**; plastic hinge collapse load: **±2–5 %** | `STR-01`–`STR-03`, `STR-08`–`STR-10` |
| **Bolts, welds & pins** (`kn-structure`) | VDI 2230 preload & load factor, friction slip, Junker loosening, EN 1993-1-8 shear/bearing/weld throat, Al HAZ softening, spot-weld peel/shear, ASME BTH-1 lugs | 3D thread-root elastoplastic contact, hydrogen embrittlement delayed fracture | Torque–preload, slip & weld throat strength: **±1 %** vs VDI 2230 / EN 1993-1-8 | `STR-04`, `STR-05` |
| **Fatigue** (`kn-fatigue`) | EN 1993-1-9 / 1999-1-3 S–N curves, Goodman mean stress, Palmgren–Miner sum, exact streaming ASTM E1049 4-point rainflow, macro-crack softening | Non-proportional multiaxial critical-plane rainflow, 3D Paris crack-front LEFM stress intensity factors | Rainflow cycle count: **exact** vs ASTM E1049 until the 32-slot stack flushes (~1e-5 damage error measured in research); Miner life vs S–N spec: **±0.5 %** (real scatter ±3× noted in manual) | `STR-06`, `STR-07`, `STR-10` |
| **Impacts, crush & glazing** (`kn-impact`) | Abramowicz–Jones axial tube folding, Cowper–Symonds rate effect, yield-line + membrane panel denting, shear-plug holes, co-deforming LOD0 colliders, ECE R43 toughened/laminated glass | Explicit microsecond 3D shell-buckling wave propagation, exact airbag/occupant biomechanics | Axial tube crush force: **±10–15 %** vs drop tests (exact `1 %` vs Abramowicz–Jones); crash energy conservation: **±1 %** | `IMP-01`–`IMP-06` |
| **Fire** (`kn-fire`) | Fuel/oxygen/ignition triangle, Babrauskas pool HRR, convective/radiative spread, EN 1993-1-2 steel softening, powder/CO₂/foam suppression | 3D CFD buoyant flame turbulence & flashover enclosure radiation view-factors | Pool HRR & EN 1993-1-2 strength retention: **±5 %** (spread rate qualitative/engineering-order) | `IMP-07` |
| **Wear & corrosion** (`kn-wear`, `kn-corrosion`) | Temperature-dependent Archard brakes/clutches, FMVSS 116 fluid boiling, ISO 281 $L_{10m}$ bearings, ISO 16889/5011 filters, oil oxidation/ISO 4406, Rabinowicz teeth, IEC 60085 insulation, Holm arc erosion, ISO 9223/9224 corrosion | Microscopic tribofilm chemistry, stochastic outlier manufacturing defects | Analytical ISO 281 / IEC 60085 / ISO 9224 / Archard laws: **±1 %** (real-world field scatter noted honestly) | `WR-01`–`WR-15` |

---

## 8. Crate boundaries, `--lab damage` and phased implementation plan

### 8.1 Crate architecture (`crates/kn-guard/layers.txt`)

Following `PLAN.md` §19.2 and `decisions.md` §9 (deep crates, feature folders, ≤ 800 lines/file, zero Bevy outside
`game`/`app`), damage and wear form a clean Layer-2 group `damage` alongside `terrain`, `traction`, `machines` and
`airwater`, meeting `physics` and `networks` strictly in `group couple`:

```text
# Additions to crates/kn-guard/layers.txt
group damage uses foundation physics
# couple, stress, game, app and tool: one set of group lines for every design, in consistency.md §1.2

# crate                GROUP      RANK
# (existing: kn-structure physics 11)
kn-fatigue             damage     12
kn-impact              damage     12
kn-wear                damage     12
kn-corrosion           damage     12
kn-fire                damage     12
kn-fault               damage     13
kn-couple-damage       couple     21
kn-lab-damage          game       32
```

*Layering & incremental-build advantages:*
- `kn-structure` remains at `physics 11` (extended cleanly with new `Section` profiles, plastic hinges, buckling, bolts,
  welds, pin lugs, and incremental group re-splitting) so `kn-physics` (`physics 14`) can use it directly without a cycle!
- All five domain damage/wear crates (`kn-fatigue`, `kn-impact`, `kn-wear`, `kn-corrosion`, `kn-fire`) sit at **rank 12**
  and cannot depend on one another—editing brake Archard wear or ISO 9224 corrosion never rebuilds panel crush, rainflow
  fatigue, or fire!
- `kn-fault` (rank 13) aggregates the unified zero-health-bar physical fault/inspection/Quick-Service ledger across the
  rank-12 crates.
- `kn-couple-damage` (rank 21, above `kn-couple`) is the sole crate joining `damage` to `kn-physics`, `kn-net-*`, `kn-terrain-contact`,
  `kn-tyre`/`kn-track`, the machines crates (`kn-engine`, `kn-electric-machine`, `kn-drivetrain`, `kn-storage`) and `kn-flood`.

| Crate | Responsibility | Feature folders (≤ 800 lines/file) |
| --- | --- | --- |
| `kn-structure` *(extended)* | Extended `Section` library + warping torsion, $M$–$N$–$V$–$T$ plastic hinges, Euler/Johnson/EC3/LTB/local/rod buckling, VDI 2230 bolts, EC3/AWS welds & spot welds, ASME BTH-1 lugs, incremental BFS + parallel-axis group re-splitting | `section/`, `plastic/`, `buckling/`, `joints/`, `frame/`, `resplit/` |
| `kn-fatigue` | EN 1993-1-9 / 1999-1-3 S–N curves, Goodman mean stress, streaming 4-point ASTM E1049 rainflow stack, Palmgren–Miner accumulation, crack-growth softening & accelerated duty skips | `sn/`, `rainflow/`, `miner/`, `crack/` |
| `kn-impact` | `ExternalRow::Crush` Abramowicz–Jones / Wierzbicki + Cowper–Symonds crush zones, `DeformCage` yield-line/membrane denting, shear-plug holes, collider co-deformation, ECE R43 glazing, secondary overlap triggers | `crush/`, `cage/`, `tearing/`, `glazing/`, `secondary/` |
| `kn-wear` | Temperature-dependent Archard brakes & fluid boiling, clutch wear, ISO 281 bearings & Archard $PV$ bushes, seal/hose ageing, ISO 16889/5011 filters, oil degradation, Rabinowicz tool teeth, IEC 60085 insulation & Holm contacts | `brakes/`, `clutch/`, `bearings/`, `seals/`, `filters/`, `fluids/`, `tools/`, `electrical/` |
| `kn-corrosion` | ISO 9223/9224 atmospheric/marine/road-salt corrosion, coating/zinc barrier depletion, galvanic coupling, wall-thinning callbacks, dirt/mud/soot/UV surface weathering & calendar skips | `iso9223/`, `coatings/`, `galvanic/`, `weathering/` |
| `kn-fire` | Fire triangle ignition, Babrauskas pool/surface HRR, wind-tilted plume spread, EN 1993-1-2 structural softening, powder/CO₂/foam suppression | `ignition/`, `hrr/`, `spread/`, `suppress/` |
| `kn-fault` | Unified zero-health-bar physical symptom registry, instrument-readout formatters, service-insert swap logic, Quick Service executor, full-state deterministic serialisation | `registry/`, `diagnose/`, `service/`, `save/` |
| `kn-couple-damage` | 4-cadence deterministic scheduler, `ExternalRow::Crush` + `kn-physics` mutation hooks, `kn-net-fluid`/`dc`/`ac`/`heat` fault injection, terrain/traction/machines/flood hand-offs | `step/`, `physics_hooks/`, `net_hooks/`, `domain_seams/` |
| `kn-lab-damage` | Bevy `--lab damage` interactive benches, live stress/fatigue/fault flow-view overlays, GPU vertex-deformation preview, F3 budget panel | `benches/`, `deform_gpu/`, `overlay/`, `hud/`, `sim/` |

### 8.2 `--lab damage` for the agent player

`kinetic --lab damage` boots into six interactive benches (`1`–`6`, `[`/`]` scale, `R` reset, `V` cycles Stress / Fatigue
/ Fault flow-view overlays, `T` triggers 30-day / 1-year time skip, `F3` budget panel, hover point-and-read):
1. **Bench 1 — Structural Testing Machine:** Cantilever `IPE 200` / `SHS 100×5` plastic-hinge bend, `CHS 60.3` Euler/EC3
   column buckling press, M12 VDI 2230 bolt-torque/slip rig, EN 1993-1-8 fillet-weld shear rig, 12-bay Warren lattice
   jib progressive collapse, and a door skin struck until it tears.
2. **Bench 2 — Crash Barrier & Glazing Rig:** Parametric pickup/car hitting a rigid wall and an offset bollard at
   selectable speeds (`15–90 km/h`) showing live crush-box folding, `DeformCage` co-deforming panels, toughened shatter
   vs laminated spiderweb glass, punctured radiator steam, and pinched cable blowing a real fuse. The post is `P`
   (decision §1240): in the middle, before a rail, outside it.
3. **Bench 3 — Accelerated Fatigue & Corrosion Rig:** Excavator boom and crane jib cycling at `100×` accelerated duty
   showing live ASTM E1049 rainflow stacks, weld-toe crack propagation ($D = 0.75 \to 1.0$) and fracture; side-by-side
   painted vs chipped vs galvanised steel plates aging over 10 coastal C5 years via `T`.
4. **Bench 4 — Wear & Fault Workshop Bay:** Instrumented vehicle on stands with live brake-fade/vapour-lock dyno,
   clogging oil/air filter cascade feeding a `6208` bearing (clean vs bypassed $L_{10m}$), weeping hydraulic hose,
   arrhenius-aged motor winding (`1 kV` tester), and interactive on-foot `multimeter` / `test_gauge_kit` / **Quick
   Service** verification.
5. **Bench 5 — Fire & Suppression Bay:** Diesel pool beneath a loaded S355 steel beam in an enclosure with live HRR
   readout, EN 1993-1-2 sag, and powder vs CO₂ vs foam extinguisher triggers.
6. **Bench 6 — Monster Stress Preview (DW1–DW6):** Live toggle across 100k-part collapse, 100-vehicle pile-up, crane
   year fatigue, 100-vehicle fleet wear, fire cascade, and Everything-at-Once at `1×..8×` with F3 budgets and 1-vs-10-thread
   determinism check.
7. **Bench 7 — The Worn Yard (`decisions.md` §690):** three pairs at the same work, a sound part and a worn one: two rams
   holding two tonnes (a worn piston seal), two flywheels on their bearings (one near the end of its life), two bars over
   the coast (one painted, one bare). `T` skips a year, `Q` fits new parts.

### 8.3 Phased implementation plan (inside Phase 1g)

Each sub-step lands with its CI validation cases green and zero open bugs before the next begins (`PLAN.md` R19):

| Step | Crates & hooks | Exit criteria |
| --- | --- | --- |
| **1g.0 — Valid loads first (#59)** | spawn at rest (static pre-solve), energy-equivalent impact load, group modal response | `STR-13` (step and substep independence) and `STR-16` green. Nothing may break until this passes |
| **1g.1 — Structure, joints, buckling & hitch-free re-split** | `kn-structure` extensions (weld seam model; event-to-event breaking and Woodbury; influence tables and triangle screen; plastic hinges by Woodbury), `World::set_joint_rest_offset` / `set_joint_clearance` | `STR-01..05`, `STR-08..09`, `STR-11..12`, `STR-14..15` green; Scene I 100k-part break: the topological and mass split `< 0.5 ms` with exact momentum/mass conservation; stresses valid at the next check by Woodbury (≤ 2.5 ms, estimate); no group left unchecked while its refactor runs; scene I's checks ≤ 1.8 ms a frame (scene I's own share as a stress scene, outside the shared G1 frame) |
| **1g.2 — Fatigue & accelerated time** | `kn-fatigue` (S–N, Goodman, ASTM E1049 streaming rainflow with `f64` Miner sum, deferred modal evaluation, crack growth) | `STR-06..07`, `STR-10` green; 1-year crane fatigue bench deterministic 1 vs 10 threads `< 12 s` headless (duty-rate extrapolation) |
| **1g.3 — Impacts, crush, `DeformCage`, glazing & fire** | restitution pass first (`docs/research/contact-model.md` §1), then `kn-impact`, `kn-fire`, `ExternalRow::Crush`, `update_sub_collider` | `IMP-01..08` green; 56 km/h rigid barrier crash conserves energy `< 1%`, co-deforms collider, punctures radiator & blows fuse |
| **1g.4 — Wear, corrosion, faults & workshop repair** | `kn-wear`, `kn-corrosion`, `kn-fault`, `kn-couple-damage` | `WR-01..15` green; time-skip parity `< 0.1%` (segment form); zero hidden health bars; Quick Service leaves unrelated crash dents intact |
| **1g.5 — Lab, monster scenes & stress gate** | `kn-lab-damage`, `kn-stress` scenes DW1–DW6 | DW1–DW6 meet 1× budgets & linear 8× scaling under 6 GB RAM; 1-vs-10-thread & save/restore hashes bit-identical; 4-hour DW6 soak clean; agent player passes all 6 lab benches |

---

## 9. Technical risks, technical decisions and gameplay questions (decided)

### 9.1 Technical risks

1. **Cascade collapse fragment explosion (DW1):** A 100,000-part collapse breaking every weld simultaneously could
   spawn 100,000 tiny rigid bodies and blow past the 16.7 ms physics budget and 6 GB RAM cap. *Mitigation:* Minimum
   dynamic-fragment mass/count floor (`< 50 g` or tiny isolated brackets become GPU debris particles), deterministic
   work-unit cap (`250k` factor nnz/frame) on `Frame` LU rebuilds, and rapid sleeping of settled rubble.
2. **Co-deforming collision mesh tunnelling / inverted triangles:** Aggressive panel crushing could invert a `DeformCage`
   triangle and break narrow-phase normals. *Mitigation:* Clamp inward vertex motion against the backing frame envelope
   minus `2 t`, validate positive triangle area before updating `kn-geom`, and tear triangles cleanly past $\varepsilon_f$.
3. **High-frequency contact jitter contaminating fatigue:** Micro-chatter on sleeping/resting tires or tracks could
   inject millions of tiny fake fatigue cycles. *Mitigation:* the group's modal response on frame/joint loads before
   rainflow ingestion (filters chatter physically and keeps first-mode resonance) plus hysteresis deadband at
   `0.25 · Δσ_L`.
5. **Step-dependent loads (#59):** one step's λ/h read as a static load breaks welds on the step size, not the steel
   (5.6 × ultimate at 240 Hz, 22 × at 960 Hz, against a physical 4.4). *Mitigation:* energy-equivalent impact loads and
   modal response (`damage-wear-structure.md` §7.2), `STR-13`, build step 1g.0.
4. **Network topology refactor hitches from dynamic leaks/shorts (DW4):** Adding/removing `Orifice` or shunt `Resistor`
   elements in `kn-net-*` on the fly would trigger symbolic LU refactorisation. *Mitigation:* Pre-allocate dormant
   high-resistance / zero-area leak & fault slots (`G = 0`, `A_leak = 0`) on hoses, seals, radiators and cable zones
   at build time so opening a leak or short is a **pure numeric update** (zero symbolic refactor!).

### 9.2 Technical choices (decided as recommended)

These six engineering decisions are settled here without troubling the owner:

1. **Energy-based crush + coarse `DeformCage` (`32–192` verts/panel) over explicit shell FEM:** Recommended & decided.
   Explicit FEM needs $2\,\mu\text{s}$ steps and exceeds the M4 budget by $200\times$; `DeformCage` works automatically
   on any player-drawn body-designer surface; 100 crashing vehicles are estimated at ~0.5–1.5 ms average and 3–5 ms
   worst a frame with LOD (not prototyped beyond crush).
2. **Deterministic work-unit cap instead of wall-clock timer for breaks and collapse `Frame` rebuilds:**
   Recommended & decided. Breaks are event to event (the worst weld first, re-solved by Woodbury) within the cap;
   refactors run in the background and are taken up at a fixed step. Guarantees exact 1-vs-10-thread bit determinism
   while bounding cascade frames.
3. **Pre-allocated zero-area/zero-conductance leak & fault slots in `kn-net-*`:** Recommended & decided. Eliminates
   symbolic LU refactors during crashes and wear leaks.
4. **Group modal response + `0.25 · Δσ_L` deadband + 32-slot bounded 4-point ASTM E1049 rainflow stack + `f64` Miner
   sum:** Recommended & decided. ASTM E1049 cycle equivalence until the stack flushes (rare) at constant `160 B` per
   active hot-spot, chatter filtered physically. (Replaces the 30 Hz low-pass, which left fatigue 6–11 times too low
   on rough roads.)
5. **Dormant-on-disk `DeformCage` retention across LOD0 ↔ LOD1 transitions:** Recommended & decided. Keeping a crashed
   vehicle's compressed cage (`~200 KB`) when it leaves `80 m` prevents popping or forgetting dents while costing
   negligible RAM.
6. **Mean material strengths ($\gamma_M = 1.0$) for real physical failure, with per-part seeded scatter in career;
   characteristic (minimum specified) strengths and Eurocode/AWS partial factors ($\gamma_{M2} = 1.25$) only in the
   engineering view's design check:** Recommended & decided. Real structural steel's mean yield is about 1.1–1.25 times
   its grade's minimum with a coefficient of variation near 7 % (JCSS *Probabilistic Model Code*, 2001, part 3.2;
   values reproduced from memory: verify before they become test values). Matches `PLAN.md` §17.6a ("parts break at
   their real strengths") and owner question 5 (§9.3), left by `PLAN.md` §25 to this recommendation.

### 9.3 Gameplay and tuning questions (decided)

**Answered by the owner on 2026-12-11: see `docs/PLAN.md` §25** (catastrophic failures and wear real by default with
clear warnings, at real rates). Where §25 is silent, the recommendation below is the decision, confirmed by the parent
agent under the owner's delegation (2026-12-12, `docs/decisions.md` §27).

These five questions materially affect gameplay feel and harshness; they were asked of the owner and are now decided
as above. The original questions follow:

1. **Real-rate wear vs optional wear-rate multiplier in career/sandbox:**
   At true real-world rates, a new pickup's brake pads last ~40,000 km (~500 real driving hours), a crane's boom fatigue
   takes years, and steel corrosion takes months to years. Should career default to **1× real rates** (meaning normal
   driving rarely wears parts out unless abused, overloaded, neglected, or bought used/aged, with time skips advancing
   calendar wear), or should career offer a **starting fleet of used/high-hour machines** and/or a settings slider
   (`1× Real` default, `5×` / `10×` Accelerated Wear option)?
2. **Crash & structural failure harshness on normal players:**
   With real material strengths, hitting a concrete wall at `50 km/h` bends the front rails, punctures the radiator,
   and totals a pickup's front end; overloading a crane jib by 15% past its real buckling limit collapses it. Should
   **Sandbox** include an optional "Damage off / Reset dents" toggle (off by default, realism on by default per
   `PLAN.md` §12.3), while **Career** always enforces full real damage?
3. **Fire lethality & repairability of burnt-out vehicles:**
   A fuel/electrical fire that is not extinguished within 2–3 minutes can anneal structural steel frames (`> 600 °C`) and
   melt entire wiring looms. In Career, should a badly burnt vehicle remain **fully repairable module-by-module** (even
   if economically written off, letting the player salvage good parts or rebuild it as a project), or should insurance/
   scrap buyout automatically offer to replace totalled vehicles?
4. **Workshop panel beating vs module replacement:**
   When a `panel_skin` or `closure_panel` is lightly dented, `docs/catalogue/body.md` mentions "beating out, filling or
   replacing a panel". Should **light dents** (`ε_p < 0.08`, no tear) be pullable/straightenable in the workshop for
   lower cost (restoring the `DeformCage` smoothly toward `0` with bare-metal primer needing repaint), while torn or
   heavily creased panels must be unbolted and replaced?
5. **Random manufacturing/wear scatter vs 100% deterministic identical lifetimes:**
   Two identical bearings (`L_10` is a 90% survival rating in ISO 281) or two identical welds under identical loads fail
   at the exact same second if every part uses `1.0×` nominal life, whereas real machines have deterministic per-part
   Weibull life scatter (seeded from part ID, still 100% deterministic across runs!). Should **Career** enable seeded
   per-part Weibull scatter (so one wheel bearing can fail before its twin, like real life), while **Builder test
   benches / Engineering view / Validation** default to exact nominal (`1.0×`)?

---

## 10. References

Domain-specific references are listed in [`damage-wear-structure.md` §9](damage-wear-structure.md#9-references),
[`damage-wear-impacts.md` §9](damage-wear-impacts.md#9-references), and
[`damage-wear-wear-faults.md` §6](damage-wear-wear-faults.md#6-references). Cross-cutting Kinetic design references:

- [`docs/PLAN.md`](../PLAN.md) §§5.1–5.3b, 12.1, 12.3, 15.2, 16.2, 17.1a, 17.6–17.7, 18.1a, 21, 22, 23, 24.
- [`docs/decisions.md`](../decisions.md) §§4, 9, 12–17.
- [`docs/design/terrain.md`](terrain.md), [`tyres.md`](tyres.md), [`tracks.md`](tracks.md), [`machines.md`](machines.md),
  [`air-water.md`](air-water.md), and [`validation.md`](validation.md).

---

## Pre-validation (2026-12-12)

Corrections from `docs/research/prevalidate-damage-wear.md` (§5.4, items 2, 3, 6, 17–20), applied here: the 1g.1 exit
split into "topological and mass split < 0.5 ms" and "stresses valid at the next check by Woodbury, no group left
unchecked" (§8.3); DW1 memory and the factor cost of 9.4 KB a plate-like node (§5.2); event-to-event breaking under the
work-unit cap instead of all overstressed edges at once (§2.1, §9.2); the 1 Hz commit spread over 60 frames and idle
parts skipped (§2.1); DW3's one-year figure stated as duty-rate extrapolation (§5.2); "real" strength is the mean,
with seeded scatter in career (§9.2, decision 6); "twist and deflect visibly" named as not yet designed, with the
rendered deflection and modal response added and the flexible-boom choice left open (§1). A new step 1g.0 puts valid
loads first and restitution precedes 1g.3. The budget table keeps the design's targets and adds the research's
estimates beside them; none is measured. The structural, impact and wear corrections are recorded in each sub-file's
own note.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md` C14, C16, S10, `docs/decisions.md` §27): DW1
keeps ≤ 72 MB and its 380 MB process total because capping or substructuring welded groups over ~300 nodes is now a
requirement; scene I's weld checks are scene I's own share as a stress scene, outside the shared G1 frame; the scene
header names the 4.0 P-units; §9.3 recorded as decided.
