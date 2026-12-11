# The world as one connected system: design

Master architecture and cross-cutting specification for Kinetic's world: landforms, the road network, junctions,
earthworks, buildings, vegetation, farmland, places, utilities, living routes, streaming, the look, and the world
validator with the agent player (Phase 3 vertical slice and Phase 4 region of [`docs/PLAN.md`](../PLAN.md); plan
sections 3.2, 7, 11.2, 12.3–12.4, 13.3, 17, 18.2, 18.4a, 19.2, 20, 21, 22.4, 23 and 24).

To keep every document focused and well under 800 lines, the three domain specifications live beside this master:

| Document | Scope | Key models chosen |
| --- | --- | --- |
| **[`world-roads.md`](world-roads.md)** | Landforms, road spline graph, generated junctions, earthworks, road strata (`kn-world-geomorph`, `kn-world-road`, `kn-world-junction`, `kn-world-earthwork`) | Uplift + Braun–Willett stream-power + Roering nonlinear diffusion, Lindsay sink breaching, Leopold–Maddock river geometry; one `RoadGraph` of exact Line/Arc/Clothoid alignments with parabolic vertical curves, class limits from the AASHTO Green Book (2018), DMRB CD 109/116/122/123 and FGSV RAA/RAL; one `CrossSectionSpec` driving ribbon, collider, markings, drainage and furniture; watertight junction patches (trimmed arms, kerb-return fillets, biharmonic deck, exact-predicate CDT); cut/fill with Culmann-checked batters, retaining walls, bridges and tunnels; asphalt/concrete/gravel strata diggable only at work sites |
| **[`world-buildings-vegetation.md`](world-buildings-vegetation.md)** | Parcels, architectural grammar, catalogue openings, foundations, grown trees, ecological placement, crops, felling (`kn-world-building`, `kn-world-veg`) | Parish–Müller / Vanegas parcels; Wonka/Müller CGA split grammar whose terminals are catalogue families (`glazing`, `closure_panel`, `roller_door`, `beam_rolled`, `panel_corrugated`, `lamp`); weighted straight-skeleton roofs (Aichholzer, Kelly–Wonka) that drain; stem walls to frost depth; Weber–Penn envelopes + Runions space colonisation + Shinozaki pipe model trees in 4 ages × 8 variants; site-suitability + multi-class Poisson-disk (Bridson, Wei) placement with ecotones and hedgerows; crop state grids driven by GDD and real implements; green-wood MOR and root-plate overturning (Wood Handbook, Coutts, Peltola) |
| **[`world-places-validator.md`](world-places-validator.md)** | Places, utilities, routes, work sites, the world validator and the agent player's world tour (`kn-world-places`, `kn-world-utility`, `kn-world-route`, `kn-world-validate`) | Spatially logical places (quarry on bedrock, farms on alluvium, port in a sheltered deep bay, airport with clear ICAO Annex 14 surfaces); 33/11/0.4 kV grid, water mains and fuel as real `kn-net-ac` / `kn-net-fluid` networks; one route layer for IDM traffic, rail, ships, aircraft and Helbing–Molnár pedestrians; `WorkSiteVolume` gating paved-road digging and checking contracts against real state; 12 validator check families with exact coordinates; Chinese-postman drive tour, on-foot walk tour and aerial beauty sweep |

**Hardware target:** Apple M4 Mac mini (10 CPU cores: 4P + 6E; 10-core GPU; 16 GB unified memory), High at 60 fps at
1080p (`16.7 ms` frame), simulation at 240 Hz, total game memory well under **6 GB**. The offline bake runs on the same
machine within the job cap (at most three heavy jobs, at low priority).

**Clean-room rule:** every design law, algorithm, rating and tolerance comes from public standards, textbooks and
peer-reviewed papers, cited where used. No map, layout, place, formula, constant, mesh or texture comes from any other
game, and no real proprietary map is traced. Only permissively licensed code and tools are used
(no GPL, LGPL, AGPL or MPL); proprietary authoring tools are not part of the pipeline.

---

## 1. Goals and the owner's words

The owner (`PLAN.md` §20): *"The earlier world looked mediocre at best: graphics, terrain, trees, roads. Roads were not
connecting properly, meshes were acting weird, buildings looked weird. This time I want you to focus really, at the
core, on designing the world properly."*

What went wrong in the first game (`PLAN.md` §1.9, §20): the island was drawn in code; roads were separate pieces placed
to meet, so junctions had gaps, overlaps and flickering surfaces; buildings were textured boxes; terrain was a smooth
height map with blended colours; trees were repeated meshes; and nothing checked that the pieces fit.

The rule (`PLAN.md` §20.1): **the world is designed as one connected system, and checked as one.** Each failure above
becomes a goal that is true by construction and then proved by a check:

| # | Goal | True by construction because | Proved by |
| --- | --- | --- | --- |
| G1 | Every road connects and is drivable at its design speed | One `RoadGraph`; alignment solved from class limits, never placed | `V-ROAD-CONN`, `V-ROAD-GEOM`, `WLD-02`, `WLD-03` |
| G2 | No gaps, overlaps or flickering at junctions | One junction patch per node sharing the arms' exact vertex rings; markings are a shader channel, not decals | `V-MESH-WATER`, `V-MESH-ZFIGHT`, `WLD-04` |
| G3 | The ground fits the road | The corridor fitter writes terrain from the road, never the reverse; walls, bridges and tunnels where limits demand | `V-TERR-FIT`, `WLD-06` |
| G4 | Buildings look built, sit on the ground and share the parts' design language | Grammar with real thicknesses and storeys; openings are catalogue families; stem walls to below grade | `V-BLDG-*`, `WLD-09`–`WLD-12` |
| G5 | Every tree is different, sits in its place and is physical | Grown archetypes × per-instance variation; ecological placement; trunk colliders with real strength | `V-VEG-CLEAR`, `WLD-13`–`WLD-15` |
| G6 | Infrastructure is real | Lamps, pumps and signals are network loads on generated `kn-net-*` networks | `V-UTIL-NET`, `WLD-16`, `WLD-17` |
| G7 | No seams, no pops, no hitches | One tile and region key shared with terrain; exact boundary rings; off-thread generation with capped uptake | `V-TILE-SEAM`, `WLD-25` |
| G8 | Top-tier look, owner-approved | Materials from simulation state; reference boards; beauty shots | `PLAN.md` §21.4 sign-off, `WLD-22` |

Out of scope here (owned elsewhere): soil mechanics and deformation (`terrain.md`), open water and waves
(`air-water-hydro.md`), weather state (`weather.md`), rail contact (`rail.md`), the renderer's passes (`rendering.md`,
`rendering-lighting.md` and its sibling documents, being written separately and referenced by name only).

---

## 2. Architecture: one data model, one deterministic pipeline

### 2.1 The world definition

A world is a **`WorldDef`**: a versioned, plain-text, diffable set of authored files plus one `u64` world seed. It is
data, never code (`PLAN.md` §1.9), and it is the same format a mod uses to add a map (`PLAN.md` §12.2). It holds:

- **Control layers** (coarse rasters and splines the author paints): tectonic uplift, lithology, climate and biome
  masks, sea level and chart depths, forest cover intent.
- **Road intents:** a polyline with a road class per edge, plus pinned points (a bridge site, a pass). The alignment
  solver turns an intent into a compliant alignment; the author never draws a curve that breaks the rules.
- **Places:** authored polygons and landmark layouts (base, airports, port, quarries, power plant, mission sites) and
  zoning for towns (centre, housing, industry, parking, services; `PLAN.md` §20.6).
- **Styles:** one regional `DistrictStyle` family varied by age, use and wealth (`PLAN.md` §20.4), species lists per
  ecological zone, material palette.
- **Overrides:** edits to generated results (move a building, delete a tree, change a junction type), keyed by stable
  ids so a regeneration keeps them.

### 2.2 The pipeline

Each stage is a pure function of the `WorldDef`, the outputs of earlier stages and a stage seed. The order is fixed and
each stage only reads what is upstream of it, so the pieces fit because each one is cut to the one before:

```text
 WorldDef (authored files) + world_seed
        │
        ▼
 1 geomorph ──── uplift, stream-power erosion, diffusion, sink breaching ──► base heightfield, strata, LakeDef, RiverReach
        │
        ▼
 2 road ──────── intents → Line/Arc/Clothoid + vertical curves + CrossSectionSpec ──► RoadGraph (+ rail TrackEdges)
        │
        ▼
 3 junction ──── trimmed arms, fillets, biharmonic deck, CDT, LaneConnectors ──► JunctionPatch per node
        │
        ▼
 4 earthwork ─── subgrade stamp, cut/fill batters, walls, bridges, tunnels, ditches, culverts ──► fitted heightfield
        │
        ▼
 5 parcels ───── blocks from the graph, lots, setbacks, driveways (added back to RoadGraph) ──► Parcel set
        │
        ▼
 6 building ──── grammar → BuildingDesc (meshes generated at stream time) ──► buildings, ShelterBoxes
        │
        ▼
 7 vegetation ── masks and suitability; instances generated at stream time ──► vegetation masks, fields, hedges
        │
        ▼
 8 places/utility ── grid, mains, fuel, signals, lamps, work sites ──► network netlists, WorkSiteVolumes
        │
        ▼
 9 routes ────── lane graph, pedestrian graph, shipping lanes, airways ──► route layer for lod-systems.md §3
        │
        ▼
10 bake ──────── per 256 m tile and 1 km region: manifests, colliders, hashes ──► world pack
        │
        ▼
11 validate ──── kn-world-validate over every changed tile (and the whole map at gates) ──► 0 Error findings
```

Rail alignment is designed in stage 2 alongside roads, with the same primitives (§9), so level crossings and
over-bridges are generated from both graphs together.

### 2.3 One owner per fact

The same fact is never stored twice. Where two systems need it, one owns it and the other queries it:

| Fact | Owner | Readers |
| --- | --- | --- |
| Base elevation, strata, moisture, deformation | `kn-terrain` (baked from stages 1 and 4) | everything on the ground |
| Road surface height, normal, cross-slope, surface kind inside the carriageway | `kn-world-road` (`RoadGraph::sample`, analytic) | `kn-terrain` `PatchQuery` on paved cells, `kn-weather-surface`, `kn-lod-systems` |
| Water surfaces | `kn-water-surface` (from `LakeDef`, `RiverReach`, coast) | terrain, hydro, renderer |
| Building envelope, openings, shelter | `kn-world-building` | `kn-atmo` (`ShelterBox`), `kn-person`, physics colliders |
| Tree positions and strength | `kn-world-veg` (deterministic from tile seed + deltas) | physics broadphase, `kn-rail` leaf fall, renderer |
| Electrical and fluid networks | `kn-net-ac`, `kn-net-fluid` (netlists from stage 8) | lamps, pumps, signals, contracts |

At any point in plan there is **at most one walkable or drivable surface layer** (road deck, junction deck, terrain,
building floor, bridge deck), except where geometry is genuinely stacked (bridges, tunnels, building storeys); the
validator checks it.

### 2.4 Incremental rebuild

Every stage output is keyed by `(stage, region or entity id, input hash)`. Editing a road intent dirties that edge, its
end junctions, the corridor tiles it touches, the parcels on adjoining blocks, and the vegetation and utility layout in
those tiles; nothing else reruns. The rule that keeps this honest is `WLD-27`: an incremental rebuild must produce the
same bytes as a full rebuild.

The same incremental path serves career play (`PLAN.md` §12.4): a road, shed or power line a player places runs the
affected stages on a worker thread, validated with the same checks (as warnings to the player, errors to us).

### 2.5 Seeds

Randomness never depends on iteration order or thread count. Every random draw comes from a counter-based generator
seeded by `SplitMix64(world_seed ⊕ stage_id ⊕ stable_id)` (Steele, Lea & Flood 2014), where `stable_id` is a tile key,
edge id, parcel id or tree slot. Deleting one tree changes no other tree; regenerating one block changes no other block.

---

## 3. Authoring: the world is designed, not just generated

`PLAN.md` §7 and §3.2 are explicit: content density, not technology, limits the map; the places people go are authored,
the rest generated well. The split:

| Authored (by hand, as data) | Generated, then reviewed | Generated only |
| --- | --- | --- |
| Main road and rail network intents, town plans and zoning, every landmark and place, coastline shape, uplift and lithology masks, reference boards | Minor and rural roads (proposed by least-cost path search over grade, curvature and earthwork cost, after Galin et al. 2010; accepted by the author), parcels and ordinary buildings, forest edges, field layout | Erosion detail, rivers' fine course, vegetation instances, props, utility routing details, lane and pedestrian graphs |

**The world editor** (`kn-world-editor`, in the game, using the game's renderer; `PLAN.md` §1.1 forbids outside tools
in the loop): paint control layers; draw road intents and watch the solver's alignment, earthworks and junctions update
live; place landmarks; pin overrides; scrub time of day, season and weather; and see the validator's findings on the
tile under edit within `50 ms`, drawn in place with their check codes. Town streets inside a zoned area can be laid out
by a tensor-field street generator (Chen et al. 2008) as a starting point that the author edits.

**Rules in the editor are the validator's rules.** The editor refuses nothing silently: a road that cannot meet its
class limits is drawn red with the limit it breaks, and the author either changes the intent or lowers the class.

---

## 4. Streaming with no hitch

### 4.1 Bake what is coupled, generate what is local

| Baked offline into the world pack | Generated at stream time on worker threads |
| --- | --- |
| Terrain macro tiles (stages 1 and 4), `RoadGraph`, junction patches, corridor walls/bridges/tunnels, parcels, `BuildingDesc`s, vegetation masks and authored trees, netlists, route graphs, cliff meshes | Road ribbon and junction render meshes (from the analytic graph), building meshes (from `BuildingDesc` + style), vegetation instances (from tile seed + masks + deltas), props, impostor atlases are pre-baked per archetype |

Generating vegetation and building meshes at stream time keeps the pack small: storing every tree of a `16,000 km²`
region at `24 B` would be about 2.3 GB (≈ 30 % forest cover at 200 canopy stems/ha), while its masks and deltas take a
few MB. Generation is deterministic (§2.5), so a regenerated tile is the same tile.

### 4.2 Tiles, regions and rings

The world shares `terrain.md` §2.4's keys exactly: **256 m tiles** inside **1 km regions** (the save unit) on a
power-of-two grid (`16.384 km` slice = `64²` tiles; the "128 km" region is `131.072 km` = `512²` tiles). Rings around
the camera and each active vehicle:

| Ring | Content | Physics |
| --- | --- | --- |
| 0–256 m | Full meshes, all props, interiors of enterable buildings within `64 m`, crop grids, grass bend buffer | Colliders: road and junction decks, kerbs, buildings, tree trunks, fences, poles |
| 256 m–2 km | Mesh LODs (dither cross-faded), vegetation LODs | Road graph only (LOD3/LOD2 agents) |
| 2–8 km | Building HLOD clusters per tile, forest canopy as terrain colour and height (tree impostors end at `≈ 140 m`, `rendering-materials-geometry.md`), road ribbons at coarse spacing | — |
| 8 km–horizon | Macro terrain with forest canopy and settlement colour baked into its material, lit windows as point sprites at night | — |

The whole `RoadGraph` and route layer stay resident (≈ 50 MB, §7.3), because LOD3 agents run everywhere.

### 4.3 The hitch rules

- **Nothing generates on the frame.** Workers decode and generate; the main thread only takes up finished tiles, capped
  at `≤ 1.0 ms` of uptake and `≤ 4 MB` of GPU upload per frame (its share of the `8 MB` ring, [`consistency.md`](consistency.md) §3.4). Excess waits for the next frame.
- **Prefetch by motion:** the request horizon is `512 m + 10 s × speed` ahead along the velocity, so a car at
  `130 km/h` asks for tiles `~870 m` ahead and an aircraft at `250 km/h` `~1.2 km` ahead (it also sees coarser rings
  sooner by altitude).
- **The simulation never waits on the disk.** As in `lod.md` §4.2, a physical entity materialises at a fixed take-up
  tick after its request, and its tile colliders are requested at least `2 s` of travel before that tick. If a collider
  tile were ever late,
  the simulation holds that entity at its current tier (LOD2 or LOD3 keeps running on the road graph) rather than
  diverge; the soak counts such holds, and the budget is zero.
- **Loading into the world in under 15 s** (`PLAN.md` §22.4): read the macro terrain (`~106 MB`), the resident graphs
  and the 0–2 km rings from the memory-mapped, zstd-compressed world pack, then show the world while farther rings fill.
  Target 6 s from an SSD; gate `≤ 15 s` (`WLD-26`).
- **Floating origin:** world data is `f64` metres / `i64` mm; the renderer's camera-relative `f32` anchor snaps to
  256 m tiles (`rendering.md` §1.3).

---

## 5. The look (`PLAN.md` §20.7, §21)

The renderer's passes are specified in `rendering.md` and its sibling documents. The world's job is to give them the
right data and the right detail, at real scale, everywhere. The hand-off is `WorldTileManifest` (static, per tile; the
name `rendering.md` §1.3 uses) plus a small `WorldRenderSnapshot` (dynamic: lamp currents from the networks, felled
trees, crop stages, work-site cut masks, open doors).

### 5.1 Art direction

- **One visual target:** reference photo boards for each biome, season, weather and time of day, public-domain or CC0
  only, with exposure matched to real conditions and one colour grade (`PLAN.md` §20.7). The boards live with the
  beauty-shot harness (`rendering.md` §4.2).
- **One regional style** from §2.1's style files, so a town reads as a real place, not an assortment.
- **Everything at real scale:** lane widths, kerb heights, storey heights, door sizes, tree heights and spacing come
  from the standards and data in the sub-files, never from eyeballing.

### 5.2 Materials from the world's real state

| Surface | Layers driven by | Source of the driver |
| --- | --- | --- |
| Terrain | Rock, gravel, soil, mud, grass, sand, snow by slope, moisture, strata, weather; height-blended so stones sit in mud (`PLAN.md` §20.2) | `kn-terrain` strata and moisture, `kn-weather-surface` |
| Roads | Aggregate and binder; polish and slight rutting in wheel paths; oil drip line in lane centres; patch repairs and sealed cracks by age; marking wear by traffic | Traffic flow per lane from LOD3 route counts (annual average daily traffic baked per edge), road age in `WorldDef` |
| Kerbs, gutters, walls | Grime where water runs, moss on shaded faces | Drainage paths from `CrossSectionSpec` and roof downpipes; sun aspect from `weather-radiation.md` |
| Buildings | Rain streaks under sills and copings, staining at downpipes, moss on north roofs, rust on galvanised steel | Geometry (drip edges), `BuildingDesc::age_u8`, ISO 9223 corrosivity by distance from the sea (the same categories `damage-wear-wear-faults.md` uses) |
| Wetness, puddles, snow | Film depth, puddles only in real low spots, snow on roofs by pitch, ploughed roads | Gallaway film and runoff (`weather-precip.md` §1), the junction drainage check (`world-roads.md` §3.2), roof pitch |
| Vegetation | Phenology by growing degree days, wind sway from the real wind, felled and damaged state | `weather.md`, `kn-atmo` (`air-water-atmosphere.md` §3) |

Weathering follows the published flow-and-appearance approach (Dorsey, Pedersen & Hanrahan 1996): where water runs and
lingers is computed from the geometry the world already has, then baked as masks per building kit.

### 5.3 Night

Every street lamp, window, sign and airfield light is lit only by current reaching it: lamps are `lamp` parts on real
`kn-net-ac` circuits (photocells at dusk), windows glow from their building's lighting circuit, and a fault darkens a
district for real (`world-places-validator.md` §2.1).

### 5.4 Beauty shots and the owner's sign-off

`PLAN.md` §21.4 fixes seven shots; `rendering.md` §4.1 extends them to twelve (`BS-01`–`BS-12`). Eight of them are world
shots (forest road at dawn, city street at noon, coast at dusk, town at night in rain, snowy pass, harbour in fog,
workshop interior, construction site). For each, the world provides a fixed authored location in the slice and a fixed
time, weather and season. They render on every world or renderer change, run the still-shot and motion-glitch
detectors, and are compared side by side with the reference boards. **The owner reviews them at each phase gate and
decides when the look is good enough;** the Phase 3 exit includes that sign-off (`PLAN.md` §21.6).

---

## 6. Cross-system seams

| System | The world gives | The world takes | Rate |
| --- | --- | --- | --- |
| **Terrain** (`terrain.md`) | Baked macro tiles (elevation, strata id, moisture), the road subgrade stamp, macro `flags` bits (below), cliff meshes, dig permission per work site | Deformation deltas (dug work-site roads, ruts on unpaved roads, quarries) | Bake; work-site activation; terrain's own rates |
| **Tyres, tracks, feet** (`tyres-tracks-rail.md`, `person.md`) | On paved cells, `PatchQuery` heights come from `RoadGraph::sample` (kerbs climbable, steps real); surface kind and macrotexture depth | — | 240 Hz, through terrain's query |
| **Rail** (`rail.md`) | `TrackEdge`s designed in stage 2 with shared alignment primitives; level-crossing decks and flangeways; leaf-fall density per edge from overhanging deciduous trees (`rail.md` §3.1) | Train positions for crossing barriers (through real track circuits) | Bake; 1 Hz leaf state |
| **Weather** (`weather.md`) | Cross-slope `S` and drainage length `L_drain` per road sample (Gallaway); bridge decks flagged for `G = 0` (`weather-radiation.md` §3.2); catchment ids for Nash runoff; hedges and walls as drift traps | Season, day of year, growing degree days, wetness, snow | 1 Hz |
| **Air and water** (`air-water.md`) | `LakeDef`, `RiverReach`, coast and harbour bathymetry; `ShelterBox`es for buildings, hedges, cuttings, tunnels (`air-water-atmosphere.md` §3.3); airport obstacle surfaces | Wind for vegetation sway and storm loads | Bake; render rate |
| **Networks** (`PLAN.md` §5.2, §23.1; `lod-networks.md`) | Netlists for the 33/11/0.4 kV grid, water mains, fuel; street lamps, signals, pumps as loads; level crossings on DC battery backup | Bus voltages and currents for lamps, signals, pumps | Network rate |
| **Level of detail** (`lod.md`, `lod-systems.md` §3) | The route layer: lane splines with `LaneConnector`s, rail blocks, shipping lanes, airways; materialisation height from `RoadGraph::sample` (it agrees with Macro LOD 0 to `≤ 2 mm`, `WLD-06`) | Traffic counts for road wear | 10 Hz (LOD3) |
| **Person** (`person.md`) | `PedestrianGraph` (footpaths, crossings, dropped kerbs, doors, stairs, ladders), interiors, grip and climb affordances on world parts | — | 10 Hz affordance queries |
| **Physics** (`kn-physics`) | Static colliders in the 0–256 m ring; felled trees and broken fences/poles as dynamic bodies | Impacts on trees, poles, barriers | 240 Hz |
| **Damage and wear** (`damage-wear.md`) | Catalogue parts on buildings and roadsides (glazing, doors, fences, `pole_mast`, EN 1317 barriers) break at their real strengths; ISO 9223 corrosivity map | Broken-part state saved per tile | Event |
| **Sound** (`PLAN.md` §22.1) | Surface kind under tyres; reverb zones from buildings, tunnels, cuttings and forests (from geometry, not hand-placed) | — | Render rate |
| **Gameplay** (`PLAN.md` §12.3, §23.3) | Work sites, contract targets checked against real state, land parcels for purchase | Player-placed buildings, roads and lines (incremental pipeline, §2.4) | Event |

**Macro `flags` byte** (`terrain.md` §2.4 reserves it for road overlay, tunnel cutout and water mask). Assignment:
bit 0 `ROAD_DECK` (height comes from `RoadGraph`), bit 1 `PAVED_PROTECTED`, bit 2 `TUNNEL_CUTOUT`, bit 3 `CLIFF_MESH`,
bit 4 `WATER_MASK`, bit 5 `BUILDING_PAD`, bits 6–7 reserved. A work site clears `PAVED_PROTECTED` through a terrain API
on activation and restores it when the contract closes (`terrain.md` §10.2 Q4).

---

## 7. Monster scenes, budgets and peak memory (`PLAN.md` §17.1a, §17.3)

### 7.1 Scenes

| ID | Scene | What it stresses |
| --- | --- | --- |
| **W1** | **Whole-region bake:** the `131 km` region from `WorldDef` to world pack, then a full validator run | Multi-resolution erosion, graph solve, junctions, earthworks, parcels, bake memory, determinism (1 vs 10 threads) |
| **W2** | **Town at night in rain:** the slice's town (`~1.8 × 1.2 km`, ~2,500 buildings, ~600 street lamps on real circuits), `lod.md` L1's 1,000 vehicles and `person.md` P3's 1,000 pedestrians, `12 mm/h` rain | World uptake while the camera drives a loop, lamp loads on the grid, wetness data hand-off |
| **W3** | **Edge to edge:** a pickup at `130 km/h` and a helicopter at `250 km/h` low level, corner to corner across the region (`PLAN.md` §10, Phase 4 exit) | Prefetch, generation throughput, uptake caps, zero holds |
| **W4** | **Storm forest:** a fully forested `4 × 4 km` ring (~320,000 instances), gale winds, 200 roadside trees uprooted, 50 felled by players, 30 poles down | Vegetation generation, tree physics wake, faults on `kn-net-ac` (with `lod.md` L4) |
| **W5** | **Career builder:** a player lays 2 km of road with two junctions, 10 buildings and 1 km of 11 kV line in one session | Incremental pipeline off-thread, validator per tile, no hitch |
| **W6** | **Work-site city block:** roadworks trench across a junction, utilities exposed, 10 machines, traffic diverted | Dig permission, paved strata, pipe strike, route edits |

### 7.2 Budgets (at 1×; also measured at 2×, 4× and 8× for near-linear scaling)

| Scene | World CPU on the main thread, avg / worst per frame | Worker generation | Wall time | Peak total process RAM (1× / 8×) |
| --- | --- | --- | --- | --- |
| **W1** (offline) | — | 4 threads at low priority | Slice `≤ 3 min`, region `≤ 60 min`; tile re-bake `≤ 200 ms`; validator slice `≤ 8 s`, region `≤ 45 s` (10 threads, gate run) | Bake `≤ 6 GB` (tiled; never alongside a cargo build) |
| **W2** | `≤ 0.3 ms` / `≤ 1.0 ms` | `≤ 2` cores | — | `≤ 4.2 GB` / `≤ 5.6 GB` |
| **W3** | `≤ 0.4 ms` / `≤ 1.2 ms`, zero frames `> 16.7 ms`, zero simulation holds | `≤ 3` cores (generation keeps `≥ 1.5 km` ahead) | — | `≤ 4.0 GB` / — |
| **W4** | `≤ 0.5 ms` / `≤ 1.5 ms` (tree physics counted in `kn-physics`'s budget) | `≤ 2` cores | — | `≤ 4.3 GB` / `≤ 5.5 GB` |
| **W5** | `≤ 0.3 ms` / `≤ 1.0 ms` | `≤ 2` cores; edit visible `≤ 1 s` | — | `≤ 4.1 GB` |
| **W6** | `≤ 0.3 ms` / `≤ 1.0 ms` | `≤ 1` core | — | `≤ 4.2 GB` |

Queries the simulation leans on: `RoadGraph::sample(edge, s, t)` `~30 ns`; point-to-road lookup through the 256 m tile
index `~120 ns`; tree-trunk broadphase through the static BVH, part of `kn-contact`'s budget.

### 7.3 Memory

| Pool | Budget | Notes |
| --- | --- | --- |
| Resident `RoadGraph` + route layer (whole region) | `≤ 60 MB` | ~30,000 km of road at rural-European densities (`~2 km/km²`): primitives, vertical curves, cross-sections, lane graph |
| Junction patches, parcels, `BuildingDesc`s, netlists (whole region) | `≤ 60 MB` | ~150,000 buildings × 64 B ≈ 10 MB; junctions and parcels compact |
| Streamed world data in rings (CPU) | `≤ 200 MB` | Tile manifests, vegetation instances (`≤ 1.5 M` in the 2–8 km ring), crop grids, colliders |
| GPU world geometry | `≤ 200 MB` of `rendering.md` §3.6's `0.55 GB` geometry pool | Road and junction meshes, building meshes and HLODs, tree archetypes and impostors (`~45 MB`), cliff meshlets |
| GPU world materials | inside `rendering.md` §3.5's `1.2 GB` texture pool | Shared material library; per-building masks are small atlases |

World CPU data stays `≤ 320 MB` (its own row in `rendering.md` §3.6), inside the `4.08 GB` budget for the whole process and far under the `6 GB`
ceiling; the scenes in §7.2 peak at `≤ 4.3 GB` at 1×.

---

## 8. Determinism rules (`PLAN.md` §17.4)

1. **Transcendentals through `kn_math::det` (`libm`)**: Fresnel integrals, erosion powers, trigonometry for alignments,
   fillets and roofs. Simulation-relevant world results must be bit-identical across platforms.
2. **No `HashMap`/`HashSet` iteration:** dense `Vec`s and `BTreeMap`s keyed by stable ids, Morton keys or `(stage, id)`.
3. **No wall-clock time** in any stage or at runtime; bake progress never feeds results. Streaming uptake is capped by
   counts and bytes, and simulation take-up by ticks (§4.3).
4. **Order-free randomness:** counter-based seeds per stable id (§2.5); parallel stages write disjoint outputs and merge
   in key order.
5. **Exact geometry:** orientation and in-circle predicates are exact (Shewchuk 1997); footprints snap to a `10 mm`
   grid; ties break by Morton index or stable id; stored positions are integer mm (trees) or `f64` metres.
6. **Fixed reduction order:** sums over cells (erosion drainage area, validator statistics) use a fixed tree order,
   never thread-dependent reductions.
7. **Canonical output:** the world pack and every stage output serialise in sorted order with fixed float formatting,
   so a bake diffs cleanly and hashes stably. The pipeline version is stamped into the pack.
8. **Proof:** the same `WorldDef` baked on 1 and 10 threads gives the same hash (`WLD-08`, `WLD-23`); incremental equals
   full (`WLD-27`); save, load and continue are bit-identical for tile deltas (felled trees, crop state, objects) and for
   terrain's region deltas, which hold every dig including dug roads (`terrain.md`).

---

## 9. Crate boundaries (`crates/kn-guard/layers.txt`, `PLAN.md` §19.2)

The world forms its own headless group, using only foundation, terrain and traction (for `kn-rail-network`'s track
graph). Everything it gives other solvers is plain data; `kn-couple-world` turns that data into colliders, terrain
stamps, water bodies, shelter boxes and netlists, so no solver depends on a world crate and the world depends on no
solver beyond terrain and the track graph.

```text
# Additions to crates/kn-guard/layers.txt (building on the Phase 1c–1j groups)
group world uses foundation terrain traction build      # `build` for kn-family (builder.md §8)
# couple, stress, game, app and tool: one set of group lines for every design, in consistency.md §1.2

# crate                GROUP       RANK
kn-align               foundation  3
kn-world-core          world       10
kn-world-geomorph      world       11
kn-world-road          world       11
kn-world-junction      world       12
kn-world-earthwork     world       13
kn-world-building      world       14
kn-world-veg           world       14
kn-world-places        world       15
kn-world-utility       world       15
kn-world-route         world       15
kn-world-bake          world       16
kn-world               world       17
kn-couple-world        couple      21
kn-world-validate      couple      24
kn-lab-world           game        32
kn-world-editor        game        33
kn-world-cli           tool        40
```

| Crate | Purpose |
| --- | --- |
| `kn-align` | Line/Arc/Clothoid primitives, Fresnel integrals, parabolic vertical curves, arc-length sampling and offsets. Shared by roads and by `kn-rail-network` (§13, T3) |
| `kn-world-core` | `WorldDef` schema and version, stable ids, seeds, tile/region keys (terrain's), dependency keys, `WorldTileManifest` format |
| `kn-world-geomorph` | Uplift, stream-power erosion, diffusion, sink breaching, rivers and lakes, strata assignment (multi-resolution) |
| `kn-world-road` | `RoadGraph`, alignment solver from intents and class tables, `CrossSectionSpec`, `RoadSample` queries, furniture placement |
| `kn-world-junction` | Arm trimming, fillets, roundabouts, slip roads, level crossings, biharmonic deck (on `kn-sparse`), CDT (predicates from `kn-geom`), `LaneConnector`s |
| `kn-world-earthwork` | Subgrade stamp, cut/fill batters with Culmann check, walls, bridges, tunnels, ditches, culverts |
| `kn-world-building` | Blocks, parcels, grammar, straight-skeleton roofs, openings as catalogue references, interiors tiers |
| `kn-world-veg` | Archetype growth (offline), suitability, Poisson-disk placement, hedgerows, fields and crop grids, tree strength |
| `kn-world-places` | Place layouts, zoning, work sites, landmark data |
| `kn-world-utility` | Grid, mains and fuel layout as netlists of catalogue parts |
| `kn-world-route` | Lane, pedestrian, shipping and airway graphs |
| `kn-world-bake` | Stage orchestration, incremental keys, tiling, canonical serialisation, world pack |
| `kn-world` | Thin facade: the runtime world (streaming state, queries, tile deltas, save) |
| `kn-couple-world` | Seams of §6: colliders, terrain stamps and flags, water bodies, shelter boxes, netlists, route hand-off |
| `kn-world-validate` | The checks of `world-places-validator.md` §5.1 and their mutation tests |
| `kn-lab-world` / `kn-world-editor` | `--lab world` for the agent player; the in-game world editor (§3) |
| `kn-world-cli` | Headless `bake`, `validate`, `diff` and `stats` for the world pack |

Changing a roof rule rebuilds `kn-world-building` and its dependants only; no solver crate rebuilds for a world change.

---

## 10. Validation summary and stated accuracy

### 10.1 Validation suite (`27` cases: `19` CI, `1` Bake, `7` Gate)

- **Roads, junctions, earthworks (`WLD-01`–`WLD-08`, 7 CI + 1 Gate):** [`world-roads.md` §7](world-roads.md#7-validation-cases-wld-01-to-wld-08-and-edge-cases).
- **Buildings and vegetation (`WLD-09`–`WLD-15`, 6 CI + 1 Gate):** [`world-buildings-vegetation.md` §4](world-buildings-vegetation.md#4-validation-cases-wld-09-to-wld-15-and-edge-cases).
- **Places, utilities, validator, agent tour (`WLD-16`–`WLD-24`, 5 CI + 1 Bake + 3 Gate):** [`world-places-validator.md` §7](world-places-validator.md#7-validation-cases-wld-16-to-wld-24-and-edge-cases).
- **Cross-cutting, defined here:**

| ID | Case | Method | Tolerance | Tier |
| --- | --- | --- | --- | --- |
| **WLD-25** | Edge-to-edge drive and flight (W3) | Agent player drives and flies the region's diagonals at `130` and `250 km/h` | Zero frames `> 16.7 ms`, zero simulation holds, zero `V-TILE-SEAM` or pop alerts on the route | **Gate** |
| **WLD-26** | Load into the world | Cold start from the menu into the slice and into the region, installed build | `≤ 15 s` (target 6 s) | **Gate** |
| **WLD-27** | Incremental equals full | On the 1 km fixture: 50 random edits (road intent, building override, tree delete, work-site toggle), incremental rebuild vs full rebuild | Bit-identical stage outputs and pack hash | **CI** |

`just ci` runs the CI cases on the `1 × 1 km` fixture region only, keeping CI under 2 minutes (`PLAN.md` §11.10).

### 10.2 Stated accuracy (extension to `validation.md` §5 for the in-game manual)

| Model | What it captures | What it does not capture | Stated accuracy | Validated by |
| --- | --- | --- | --- | --- |
| Road geometry (`kn-world-road`, `kn-align`) | Exact Line/Arc/Clothoid alignments, superelevation, vertical curves, sight distance to the cited standards | Pavement roughness spectra beyond macrotexture; temporary traffic management | Position `≤ 1e-9 m`; heading `≤ 1e-10 rad`; class limits met on 100 % of public roads | `WLD-01`–`WLD-03` |
| Junctions and terrain fit | One watertight surface per junction; earthworks with stable slopes | Settlement of fills over years | Gap `≤ 0.5 mm`; slope match `≤ 0.5°`; road–terrain `≤ 2 mm` | `WLD-04`–`WLD-06` |
| Landforms and hydrology | Stream-power valleys, diffusive hillslopes, flat lakes, downhill rivers | Glacial landforms; sediment transport during play | Lakes flat `≤ 0.1 mm`; rivers monotonic; river widths within Leopold–Maddock scatter (`±30 %`) | `WLD-08` |
| Buildings | Real storeys, thicknesses, openings from the catalogue, draining roofs, foundations | Structural analysis of buildings; interiors of shell-only buildings | Openings fit `≤ 1 mm`; embedment `≥ 0.5 m`; roofs drain 100 % | `WLD-09`–`WLD-12` |
| Trees | Grown form, pipe-model radii, stem fracture and root-plate overturning | Species growth over game years; branch-level breakage | Pipe model `≤ 2 %`; break moment to the Wood Handbook's green MOR (species variability about `±20 %`) | `WLD-13`, `WLD-15` |
| Utilities and routes | Real voltages, protection, pressures; IDM traffic and social-force crowds | Demand forecasting; traffic signal optimisation | Voltages per IEC 60038; trip timing `±1 step`; zero deadlocks | `WLD-16`–`WLD-18`, `WLD-24` |

---

## 11. Phased implementation plan

The order holds (`PLAN.md` §17, §20.9): the world starts only after the core is solid; Phase 1c's terrain already
carries materials, moisture and deformation for the look.

| Step | Phase | Work | Exit |
| --- | --- | --- | --- |
| **W0** | 2 (with the catalogue and renderer baseline) | `kn-align`, `kn-world-core` schema, `kn-world-cli`, the `1 km` fixture region by hand, validator skeleton with mutation tests, `--lab world` | Fixture bakes and validates in CI; `WLD-01`, `WLD-19` (subset), `WLD-27` |
| **W1** | 3 | Geomorph and hydrology for the `16 km` slice; strata into terrain | `WLD-08` |
| **W2** | 3 | Road graph, alignment solver, junctions, earthworks, furniture; agent drives the fixture | `WLD-02`–`WLD-07` |
| **W3** | 3 | Parcels, grammar, roofs, openings, foundations, enterable workshop and base | `WLD-09`–`WLD-12` |
| **W4** | 3 | Tree archetypes, placement, hedges, fields, crops, felling | `WLD-13`–`WLD-15` |
| **W5** | 3 | Places, grid, mains, fuel, routes, work sites | `WLD-16`–`WLD-18`, `WLD-21` |
| **W6** | 3 | The look pass with the renderer: materials from state, reference boards, the world beauty shots; streaming in the slice | `WLD-20`, `WLD-22`; **owner sign-off of the beauty shots** (Phase 3 exit) |
| **W7** | 4 | Multi-resolution erosion and region bake, full streaming rings, HLOD and impostors, edge-to-edge | `WLD-23`–`WLD-26` |
| **W8** | 6 | Career building and road placement through the incremental pipeline; work sites at scale | W5 scene within budget |

---

## 12. Risks

1. **The generated parts still read as "procedural".** *Mitigation:* main roads, towns and every place are authored;
   one regional style; reference boards; ecotones and age variation; the owner's sign-off is the bar, not ours.
2. **Junction robustness** where nodes sit close (two junctions `< 30 m` apart, overlapping fillets, acute skews).
   *Mitigation:* nodes closer than their combined trim lengths merge into one compound junction patch; skews below 60°
   realign (`world-roads.md` §7.1); otherwise the validator raises an `Error` with the place; the junction builder is
   fuzzed with random degree-3 to degree-6 nodes.
3. **Bake time and memory at region scale.** *Mitigation:* multi-resolution erosion (§7, `world-roads.md` §1.1), tiled
   stages with halos, incremental rebuild; the bake never runs beside a cargo build (machine load cap).
4. **Straight-skeleton and CDT degeneracies.** *Mitigation:* exact predicates, `10 mm` snapping, deterministic event
   ties, fuzzing with near-parallel and collinear footprints.
5. **Streaming hitches from generation.** *Mitigation:* generation only on workers, uptake capped per frame, shader
   pipelines compiled ahead (`rendering.md` §3.3), `WLD-25` as a gate.
6. **Vegetation memory.** *Mitigation:* instances generated at stream time from seeds; only deltas saved; impostors
   beyond 2 km and canopy colour in the macro material beyond 8 km.
7. **Incremental and full bakes drift apart.** *Mitigation:* `WLD-27` in CI.
8. **Content density for 16,000 km².** *Mitigation:* `PLAN.md` §3.2's honest limit: the slice is designed to the full
   bar first; the region is generated by the same pipeline and the authored places are where effort goes.
9. **Validator false positives slow authoring.** *Mitigation:* every check has a severity and a precise location;
   exemptions are explicit data (a `Ford` edge, a `Slipway`) with a written reason, reviewed like code.

---

## 13. Technical choices and open questions

### 13.1 Technical choices (decided here)

| # | Choice | Decision and reason |
| --- | --- | --- |
| T1 | World data format | Plain-text, versioned, diffable files with canonical ordering; the same format family as the catalogue's part data once that is fixed, so mods use one toolchain (`PLAN.md` §12.2) |
| T2 | Bake versus generate | Bake what is globally coupled (erosion, graph, junctions, earthworks, parcels, descriptors); generate what is local at stream time (meshes, vegetation instances, props) (§4.1) |
| T3 | Alignment primitives | One `kn-align` crate for roads and rail. Rail's `TrackEdge` adopts it when the world starts; until then `rail.md` §6.1 stands unchanged |
| T4 | Erosion at scale | Global 32 m, regional 8 m, local 2 m per tile (`world-roads.md` §1.1) |
| T5 | Junction surface | Biharmonic deck on an exact-predicate CDT, sharing the arms' vertex rings; nearby nodes merge |
| T6 | Markings | A road shader channel from the cross-section, never decal geometry; player and damage marks use the same mask |
| T7 | Tiles and regions | Terrain's `256 m` tiles and `1 km` regions; no second grid |
| T8 | Minor roads | Least-cost path proposals (Galin et al. 2010) that the author accepts; main roads authored |
| T9 | Seeds | Counter-based per stable id (SplitMix64), never sequential draws |
| T10 | Editor | In the game, on the game's renderer (`kn-world-editor`); no external DCC tool in the loop |
| T11 | Traffic side and signage | Data flags in `WorldDef` (`TrafficSide`, sign set), so the owner's choice (Q2) flips the world without code |
| T12 | CI scope | Fixture region in `just ci`; slice per bake; region per gate (§10.1) |

### 13.2 Questions (decided)

**Answered by the owner on 2026-12-11: see `docs/PLAN.md` §25.** Where §25 is silent, the recommendation below stands.

Already decided in the plan, not reopened: a fictional temperate coastal region of 128 × 128 km (`PLAN.md` §25 refines "a coast
with islands" to one large island, Q5 (a)),
a snowy mountain range, rivers, forests, farmland, a city, towns, industry, ports, two airports, rail and highways, four
seasons (`PLAN.md` §3.2, §11.2, §12.4); paved roads break only at work sites and shallow ruts heal with weather
(`terrain.md` §10.2 Q4, Q5).

1. **Which real-world region should the world resemble?** It sets the architecture, species, road look and signs.
   - (a) **Atlantic continental Europe** (a Brittany, Normandy or Galicia-like coast, hedged farmland, stone and slate
     towns, with an Alpine-like range inland);
   - (b) Britain and Ireland (the same landscape, with British road furniture);
   - (c) the Pacific Northwest of North America (conifer forest, timber buildings, wide roads, US signs);
   - (d) Norway's coast (fjords, red timber houses, heavy snow).
   - **Recommendation: (a).** It fits the species lists, standards (EN, DMRB-style geometry) and hedgerow farmland
     already in the sub-files, gives the mountain range and snow the plan asks for, and keeps one coherent style.
2. **Which side does traffic drive on?** (a) right-hand traffic, left-hand-drive vehicles; (b) left-hand traffic,
   right-hand-drive vehicles. **Recommendation: (a)**, coherent with Q1 (a) and with most players' habits; the world
   flips by data either way (T11), but the ready-builts' cabs follow the choice.
3. **Signs and units:** (a) metric with Vienna Convention pictogram signs; (b) metric with British-style signs; (c) US
   customary with US signs. **Recommendation: (a)**, which follows Q1 (a) and keeps signs language-free.
4. **How many settlements?** (a) one city (a dense centre about 3 km across) + 6 towns + about 20 villages; (b) one city +
   10 towns + about 40 villages; (c) one city + 3 towns + about 10 villages, more wild land. **Recommendation: (a)**:
   enough places for contracts and traffic, few enough that each is authored to the slice's bar.
5. **One large island, or a mainland coast?** (a) a main island about 110 km across inside the region, with offshore
   islets, the sea as the natural map edge; (b) a stretch of mainland coast, with land edges closed by high mountains.
   **Recommendation: (a)**: the edge is natural everywhere (no invisible walls), ships and aircraft make sense, and it
   matches "a coast with islands".
6. **Can buildings be destroyed?** (a) building shells are rigid, while the catalogue parts on them (glass, doors,
   fences, poles, barriers) break at real strengths; (b) as (a), plus demolition of buildings inside work sites as a
   later contract type; (c) full structural destruction everywhere. **Recommendation: (b)**, with demolition after
   Phase 6; (c) costs more than it gives and fights the stress budgets.
7. **Period:** (a) present day (LED and sodium street lights, EV chargers, current vehicles); (b) a recent past such as
   the 1990s. **Recommendation: (a)**, matching the ready-builts and the catalogue.

---

## 14. References

Domain references are in the three sub-files. Added here:

- Chen, G., Esch, G., Wonka, P., Müller, P., & Zhang, E. (2008). Interactive procedural street modeling. *ACM Transactions on Graphics (SIGGRAPH 2008)*, 27(3), Article 103. DOI `10.1145/1360612.1360702`.
- Cordonnier, G., Braun, J., Cani, M.-P., Benes, B., Galin, É., Peytavie, A., & Guérin, É. (2016). Large scale terrain generation from tectonic uplift and fluvial erosion. *Computer Graphics Forum*, 35(2), 165–175. DOI `10.1111/cgf.12820`.
- Dorsey, J., Pedersen, H. K., & Hanrahan, P. (1996). Flow and changes in appearance. *Proc. ACM SIGGRAPH 1996*, 411–420.
- Galin, É., Peytavie, A., Maréchal, N., & Guérin, É. (2010). Procedural generation of roads. *Computer Graphics Forum (Eurographics 2010)*, 29(2), 429–438.
- Galin, É., Guérin, É., Peytavie, A., Cordonnier, G., Cani, M.-P., Benes, B., & Gain, J. (2019). A review of digital terrain modeling. *Computer Graphics Forum*, 38(2), 553–577. DOI `10.1111/cgf.13657`.
- ISO 9223:2012. *Corrosion of metals and alloys — Corrosivity of atmospheres — Classification, determination and estimation*.
- Shewchuk, J. R. (1997). Adaptive precision floating-point arithmetic and fast robust geometric predicates. *Discrete & Computational Geometry*, 18(3), 305–363. DOI `10.1007/PL00009321`.
- Steele, G. L., Lea, D., & Flood, C. H. (2014). Fast splittable pseudorandom number generators. *Proc. ACM OOPSLA 2014*, 453–472. DOI `10.1145/2660193.2660195`.
- UNECE (1968). *Convention on Road Signs and Signals* (Vienna).

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md`): §13.2's questions recorded as decided (`PLAN.md` §25, and the rest as recommended under the owner's delegation, the check's §5 item 17).
