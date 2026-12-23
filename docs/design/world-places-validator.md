# Places, utilities, living traffic, work sites and the world validator

Domain specification for Kinetic's island geography and place layout, real physical utility networks (AC grid, water
mains, fuel supply), traffic and pedestrian route graphs, construction work sites, the automated CI World Validator, and
the Agent Player World Tour (`kn-world-places`, `kn-world-utility`, `kn-world-validate`, Phase 3–7; master hub in
[`world.md`](world.md); plan sections 7, 8.1, 13.3, 17.6a, 20.6, 20.8, 22.5 and 23).

**Clean-room rule:** All spatial zoning rules, utility electrical/hydraulic ratings, aerodrome obstacle surfaces, traffic
models, and geometric validation checks come from public engineering standards and literature (ICAO Annex 14, IEC 60038,
IEC 60364, IEC 61822, IEC 62271, EN 50182, EN 12201, EN 12285-1/-2, AASHTO Green Book, Treiber et al. 2000, Helbing &
Molnár 1995). Nothing is derived from any other game or real proprietary map.

---

## 1. Places and island layout (`kn-world-places`)

A world built for machines, power systems, earthworks, farming, transport, and aviation must be **spatially logical**:
quarries sit on hard bedrock ridges with heavy haul roads down to concrete plants and ports; farms occupy flat alluvial
loam valleys; ports sit in sheltered deep-water bays connected by rail and primary highway; airports sit on low-relief
coastal plains with clear ICAO Annex 14 approach corridors free of hills and masts.

### 1.1 Vertical slice (`16 × 16 km`, Phase 3) → Full world (`128 × 128 km`, Phase 4)

The exact same world-definition schema and generation pipeline builds both scales (`PLAN.md` §20.9):

| Place / District | Phase 3 Vertical Slice (`16 × 16 km`, 1 town) | Phase 4+ Full World (`128 × 128 km`) | Primary machine & systems gameplay (`PLAN.md` §23) |
| --- | --- | --- | --- |
| **Player Base & Workshop** | Authored landmark beside the town's industrial fringe: 2-bay steel workshop (`roller_door`, bridge crane, inspection pit), electrical/hydraulic/pneumatic test benches (`§23.3`), 400 V `switchboard`, yard crane pad, bunded diesel `tank_stationary` | Primary base + unlockable regional yards (farm yard, quarry depot, hangar bay) | Building, wiring, plumbing, diagnosing, bench-testing, launching contracts |
| **Main Town & Suburbs** | Compact coastal/valley town (`~1.8 × 1.2 km`): high street, residential streets, roundabout, retail fuel & EV station (`fuel_dispenser`, `ev_charger_station`), small civic square, bus stops | Regional city centre + 6–10 distinct towns & villages linked by motorway, primary/secondary roads & rail | Traffic, night street lighting, EV charging, urban roadworks, blackout response |
| **Industrial Park & Freight Depot** | 12–18 portal-frame workshops, warehouses with `1.2 m` loading docks, bulk yard, rail siding stub | Multiple industrial estates, container/rail intermodal yards, steel/timber/concrete plants, grain terminal | Heavy haulage, crane lifts, forklift/telehandler loading, rail shunting |
| **Agricultural Valley & Farms** | 1 working farmstead (`EnterableSimple` machinery barns, silos with `discharge_gate`, bunded fuel) + 8–12 arable/pasture fields (`4–18 ha` each) with `6–8 m` gates & hedgerows | Broad river-valley agricultural region with multiple farms, seasonal crop cycles & rural muddy lanes | Tractors, 3-point hitch ploughing, mowing, baling, spraying, bulk grain haulage |
| **Hard-Rock Quarry & Earthworks** | Active tiered bedrock/aggregate quarry (`WorkSiteVolume`), haul ramps (`GravelTrack`), crusher plant (`kn-net-ac` motor load!), aggregate stockpiles & weighbridge | Multiple quarries (granite, limestone, sand/gravel pits) linked by rail/truck to port & construction sites | Excavators, wheel loaders, articulated dump trucks, dozers, rippers, 250 kVA site gensets |
| **Port & Harbour** | Sheltered quay with `-10 m` dredged basin, concrete apron, slipway/boat ramp, coastal fuel tanks, mooring bollards, harbour master office | Deep-water container/bulk port, shipyards, coastal fishing harbours, ferry terminals, offshore channel | Boats, marine crane lifts, fuel tanker deliveries, coastal storms & tides |
| **Regional Airport** | Graded coastal plain stub in Phase 3; full ICAO Code 4C airfield (`1,800 × 45 m` paved runway; ICAO Annex 14 code number 4 starts at a `1,800 m` reference field
length and code 4C needs a `45 m` width; taxiways, apron, `30 m` hangar, ATC tower, fuel farm, `airfield_lighting` 6.6 A CCR circuits, 11 kV substation) in Phase 5–7 | The two airports of `PLAN.md` §3.2 (the main regional airport and a smaller second one) + grass airstrips & helipads (hospital, quarry, harbour) | Fixed-wing & helicopter flying, night landings, the **1 MW genset airport blackout mission** (`PLAN.md` §23.3) |
| **Power Plant & Substations** | Primary 33/11 kV substation + 4–6 packaged 11 kV/400 V substations feeding town, industry, quarry & base | Main generation plant (thermal/hydro/wind/solar `pv_module` farm) + 33 kV ring main + regional 11 kV radial/ring feeders | Synchronising parallel gensets, switching `mv_switchgear`, storm line restoration, blackout physics |
| **Mountain Pass & Forestry** | Upland forestry ridge (`450–650 m` elevation) with switchback `Secondary` pass, `ForestTrack` logging spurs, bridge over river gorge & rock cut | Alpine mountain range (`1,400–2,000 m` with winter snow line!), tunnels, viaducts, alpine passes & forestry zones | Snow clearing, mud/snow traction, hill-climb diesel torque & black smoke, tree felling & timber extraction |

---

## 2. Utilities as real physical networks (`kn-world-utility`)

Per `PLAN.md` §7, §14 and `docs/catalogue/world.md`, infrastructure is **never cosmetic**: power arrives only through
placed lines and switchgear in `kn-net-ac`, water and fuel only through placed pipes and tanks in `kn-net-fluid`, and
every place stops working authentically when its upstream supply trips, breaks, or runs dry.

### 2.1 Regional three-phase AC power grid (`kn-net-ac` + `kn-net-protection`)

The island power grid is generated directly along `RoadGraph` corridors and cross-country forestry wayleaves as a real
three-phase phasor network (IEC 60038 nominal voltages: **33 kV** sub-transmission, **11 kV** MV distribution,
**400/230 V 50 Hz** LV local feeders; impedance per km from EN 50182 ACSR / IEC 60228 copper/aluminium cables):

1. **Hierarchy & catalogue parts:**
   - **Generation / Grid Incomer (33 kV)** → Primary substation (`mv_switchgear` circuit breakers + 33/11 kV Dyn11
     `transformer` with OLTC tap changer);
   - **11 kV MV feeders:** Overhead spans (`pole_mast` every `55–85 m` + `overhead_line` 3-wire 50 mm² ACSR with real
     catenary sag by temperature & ice load, `weather-precip.md` §2.4!) and urban underground XLPE cables, protected by
     pole-mounted auto-reclosers, drop-out fuse cut-outs (IEC 60282-2), air-break isolators, and metal-oxide surge
     arresters (IEC 60099-4, coupled to `kn-weather-lightning`!);
   - **Secondary substations (11 kV / 400 V):** Packaged 500–1,000 kVA Dyn11 substations or pole-mounted 100 kVA rural
     transformers feeding:
     - **Street-light circuits:** 230 V dusk-to-dawn photocell circuits powering real `lamp` luminaires along town streets;
     - **Building switchboards:** Every enterable workshop, hangar, quarry crusher, fuel station, EV charger
       (`ev_charger_station`, up to 150 kW!), and traffic signal controller;
     - **Airport `airfield_lighting`:** Constant-Current Regulators (CCR, 2.8–6.6 A series loops per IEC 61822 / ICAO
       Annex 14) fed from the airport 11 kV/400 V substation (with manual/automatic transfer switch & external 11 kV /
       400 V temporary genset connection bay for the 1 MW blackout contract!).
2. **Real grid physics & performance (`lod-networks.md`):**
   - Outside the player's active work/fault zone, background town/village LV branches collapse cleanly via exact sparse
     **Kron / Ward reduction** (`lod-networks.md` §1–2) to equivalent 3-phase impedances + load current injections at each
     11 kV substation bus, keeping the whole 128 km island grid well under **`1.0 ms/step`** (`PLAN.md` §17.3, 5,000-bus
     AC budget).
   - **Live faults wake exact detail:** If a vehicle knocks down a `pole_mast`, a crane boom flashes over an 11 kV
     `overhead_line`, lightning strikes a transformer, or a storm tree drops across a rural feeder, `kn-lod-net`
     immediately expands that feeder to full LOD0, solves the real IEC 60909 fault current, trips the upstream protection
     relay/fuse/recloser, and plunges the downstream district's street lamps, building lights, traffic signals, fuel pumps
     and EV chargers into genuine darkness until repaired or backed up by a synchronised generator!

### 2.2 Buried water mains, hydrants and drainage (`kn-net-fluid`)

- **Network topology:** Elevated water towers / reservoir pump stations (`tank_stationary` + `pump_liquid` fed by the AC
  grid!) feed buried `pipeline` mains (`110–300 mm` EN 12201 PE / ductile iron) running along `RoadGraph` verges/footpaths
  at real burial cover (`0.9–1.2 m` below road/footpath finished grade — deep enough to sit cleanly below road subbase!).
- **Hydrants & service taps:** Street fire hydrants (`F-FLANGE` / coupling), workshop water taps, and farm irrigation
  standpipes deliver real pressure and flow rate (`3–6 bar` static, dropping realistically with Darcy–Weisbach friction as
  multiple fire pumps draw).
- **Physical digging hazard (`WorkSiteVolume`):** Because buried `pipeline`s and underground HV/LV duct splines are stored
  in the same 64-bit world coordinate database as `kn-terrain`, an excavator digging a street trench **actually uncovers
  the buried pipe mesh**. Striking a pressurised water main with bucket teeth above its pipe crush threshold ruptures
  the node in `kn-net-fluid`, spraying a real water jet into the trench (flooding it via `kn-water-surface` /
  `kn-terrain` moisture!) until the upstream street `valve_line` manhole is shut off!

### 2.3 Fuel supply network (`kn-net-fluid`)

- Harbour fuel terminal (`tank_stationary` bulk storage, EN 12285-2 above ground) → tanker delivery points / depot
  pipelines → retail petrol/diesel station underground tanks (`50,000 L`, EN 12285-1) → submersible pumps (requiring AC mains!) → `fuel_dispenser` nozzles (`catalogue/world.md`).
- Each tank tracks real conserved liquid volume (`L` / `kg`) and water-bottom contamination; an empty station or unpowered
  pump stops dispensing until restocked by a fuel tanker or powered by a backup genset.

---

## 3. Living world: traffic, trains, ships, aircraft and pedestrians

All world life consumes **one unified route layer** generated directly from the world graphs and simulated by the
existing LOD core ([`lod-systems.md` §3](lod-systems.md#3-statistical-world-simulation-lod3-10000-world-agents),
[`person.md`](person.md)):

| Domain | Route graph source | LOD3 (`> 1.5 km`) | LOD2 → LOD0 (`≤ 1.5 km`) | Coupling to world & utilities |
| --- | --- | --- | --- | --- |
| **Road traffic** | `RoadGraph` lane splines + `JunctionPatch` `LaneConnector`s (respecting `TrafficSide` LHT/RHT!) | `StatAgentState` (`128 B`), IDM car-following (Treiber et al. 2000), real slope/wind/fuel burn at `10 Hz` | Materialises seamlessly into `ReducedTree` (LOD2) → full `kn-physics` vehicle (LOD0) with zero drop/pop (`lod-systems.md` §3.2) | Obeys speed limits, give-way/roundabout priority, and **AC-powered traffic signals** (when grid fails, dark signals trigger cautious all-way stop!); slows on wet/icy/snowy road state (`weather-precip.md`) |
| **Rail traffic** | `kn-rail-network` (`rail.md` §6) `TrackEdge` + switches + block signals | `StatAgentState` following block-signal braking curves (`rail.md`) | Full `wheelset` Polach creep + coupler slack + `rail_track` level-crossing barriers lowering automatically as train approaches block circuit! | Electric locomotives draw real traction current from `overhead_line` 25 kV catenary in `kn-net-ac` |
| **Pedestrians & site workers** | `PedestrianGraph` compiled from road footpaths, zebra crossings, building entry doors, bus stops & work sites | `LOD3` statistical commuter schedules (`64 B/person`, `person.md` §5.2) | `LOD2` Helbing–Molnár (1995) social-force capsules (`30 Hz`) → `LOD1`/`LOD0` 15-link articulated physical bodies (`person.md`) | Shelter indoors during heavy rain/storms; stop at red pedestrian crossings and lowered level-crossing gates |
| **Ships & aircraft** | `ShippingLaneGraph` (harbour channels, coastal lanes) & `AirwayGraph` (airport SID/STAR/circuit patterns) | `StatAgentState` real hull/aero drag & fuel burn | Full `kn-hydro` / `kn-aero-surface` / `kn-aero-rotor` physics when within active LOD radius | Harbour lights & airport `airfield_lighting` guide night approaches |

---

## 4. Work sites and contracts (`PLAN.md` §23.3)

A `WorkSiteVolume` is an authored or contract-activated polygonal region (`id`, `polygon_2d`, `site_kind`,
`allow_paved_dig: bool`, `utility_hookup_node`, `fencing_route`, `contract_id`) that connects gameplay directly to the
physical world:

1. **Controlled destructibility (`terrain.md` §10.2 Q4):** Inside an active `WorkSiteVolume` with `allow_paved_dig = true`
   (roadworks trench, quarry, demolition pad, building plot), `kn-terrain` clears `flags::PAVED_PROTECTED` on the
   overlapping macro/fine cells so breakers, rippers and excavators can fracture asphalt/concrete, dig trenches, grade
   embankments, and compact backfill with rollers. Outside active work sites, public roads stay protected.
2. **Site infrastructure:** Activating a construction or emergency contract deterministically spawns `fence_barrier`
   perimeter cones/barriers, portable floodlights, temporary 400 V / 11 kV distribution boards (ready for the player's
   250 kVA or 1 MW generator cables), and spoils/material drop zones.
3. **Physical contract verification (zero fake timers or invisible triggers):** Every contract objective queries the real
   simulation state:
   - *Earthworks / Trenching:* sample `kn-terrain` cells inside target prism → check cut depth within `±0.10 m`, bottom
     drainage grade within `±0.5%`, backfill roller compaction `κ ≥ 0.85`;
   - *Power / Blackout Restoration:* query `kn-net-ac` target buses (e.g., airport CCRs, town substation) → verify voltage
     within IEC 60038 `±10%`, frequency `50.0 ± 0.5 Hz`, zero sustained thermal overload for `T_hold`;
   - *Heavy Lifting:* verify target payload rigid body resting asleep inside landing pad polygon with zero structural
     overstress (`damage-wear`);
   - *Farming:* query field crop grid → `≥ 95%` of arable cells in target state (`Ploughed`, `Seeded`, `Harvested`, or
     bales stacked in barn).

---

## 5. The World Validator (`kn-world-validate`) and Agent Player Tour

The owner's core mandate (`PLAN.md` §20.1, §20.8): **"The world is designed as one connected system, and checked as one.
A world validator and the agent player check every kilometre before anything is called done."**

### 5.1 Automated headless World Validator (runs on every tile/map bake and at each gate)

`just ci` stays under 2 minutes (`PLAN.md` §11.10): it runs the validator on a `1 × 1 km` fixture region that holds every
junction type, road class and building class, plus the negative-mutation proof (`WLD-19`). The full slice (`WLD-20`) runs
on every bake of world data, and the whole region (`WLD-23`) at the Phase 4 gate.

`kn-world-validate` is a headless crate (zero Bevy dependency; group `couple`, see `world.md` §9) that executes deterministically over any
single edited 256 m tile (incremental editor feedback in `< 50 ms`) or the entire region in CI (`< 8 s` on 16 × 16 km
slice across 10 cores; `< 45 s` gate check on 128 × 128 km map). Any `Error`-severity finding **fails CI** and outputs
exact `(x, y, z)` coordinates, offending entity IDs, and check code:

| Category | Check ID | What is checked automatically | Pass criterion |
| --- | --- | --- | --- |
| **Road connectivity & design** | `V-ROAD-CONN` | Directed & undirected reachability from Player Base to every town, place, farm, quarry, port, airport and building parcel | `100%` of named places & buildings reachable; `0` orphan road fragments |
| | `V-ROAD-GEOM` | Every `RoadEdge` curvature $R$, clothoid $L_s$, superelevation $e$, vertical $K_c/K_s$, grade $G$, and SSD against `world-roads.md` §2.1 class limits | `0` violations on public roads; side friction $f \le f_{\max}(V_d)$ at full design speed |
| | `V-ROAD-SWEPT` | Swept-path kinematic simulation of Pickup, WB-20 articulated semi-trailer, and 5-axle crane (`PLAN.md` §23.2) through every junction, roundabout, hairpin, bridge, and tunnel | `0` kerb/island/wall collisions; vertical clearance `≥ 4.5 m` (`≥ 5.0 m` motorway); belly clearance `≥ 150 mm` over crests & level crossings |
| **Surface & mesh integrity** | `V-MESH-WATER` | Boundary-edge matching, winding, non-degenerate area, and T-junction check across all road ribbons, generated junctions, kerbs, bridges, tunnels, and buildings | Max vertex gap `≤ 0.5 mm`; `0` T-junctions; `0` inverted/NaN normals; `0` zero-area slivers |
| | `V-MESH-ZFIGHT` | Spatial BVH query finding coplanar/near-coplanar triangle pairs from distinct surfaces with `|n_a · n_b| > 0.99` and perpendicular separation `< 5 mm` with `> 1 cm²` overlap | **`0` Z-fighting triangle pairs across the entire world** |
| | `V-TERR-FIT` | Road-to-terrain daylight closure, terrain-poking-through-road/floor check, and Culmann cut-slope stability check | Edge height delta `≤ 2 mm`; `0` terrain vertices penetrating road decks or building interior floors; `0` unstable fresh cuts |
| | `V-WATER-DRY` | Compare road & building ground-floor elevations against `RiverReach` normal/flood stage, `LakeDef` elevation, and ocean high-tide surge | `0` unintended submerged roads or buildings (explicit `Ford` / `Slipway` edges whitelisted) |
| **Buildings & accessibility** | `V-BLDG-FOUND` | Check every building foundation corner against underlying `kn-terrain` elevation | All perimeter foundation vertices embedded `≥ 0.50 m` below terrain (`0` floating buildings) |
| | `V-BLDG-DOOR` | Verify every catalogue `closure_panel`, `roller_door`, and `glazing` opening: frame fit, swing-arc sweep collision, step/ramp grade (`≤ 1:12` ramp / IBC 2021 §1011 steps), and link to `PedestrianGraph` | `0` jammed/blocked door swings; `100%` of enterable doors reachable on foot without jumping or clipping |
| **Vegetation & clearances** | `V-VEG-CLEAR` | BVH intersection of every `TreeInstance` trunk + crown against road prisms, rail gauges (`4.5 m`), ICAO runway OLS, `11/33 kV` overhead line wayleaves, and building footprints | `0` interfering trees; `100%` of trunks seated `≥ 0.25 m` below downhill slope (`0` floating trees) |
| **Utilities & networks** | `V-UTIL-NET` | Load-flow & topology validation of `kn-net-ac` (no floating powered buses, no unloaded open-circuit street lamps, nominal voltage within IEC 60038 `±10%`, protection discrimination valid) and `kn-net-fluid` (buried pipe cover `≥ 0.8 m`, every hydrant & dispenser plumbed) | `0` disconnected street lamps/switchboards/dispensers; `0` exposed buried pipes; solver converges cleanly in `≤ 4` Newton iterations |
| **Tile seams & LOD** | `V-TILE-SEAM` | Compare boundary vertex positions & normals across every shared 256 m tile border and Macro LOD 0↔1↔2 boundary | Max position delta `≤ 0.5 mm`; normal dot `≥ 0.999` (`0` visible cracks or lighting seams) |

### 5.2 The Agent Player World Tour (`kn-play`, `docs/agent-player.md`)

Static validation proves geometric invariants; the **Agent Player** proves that the world actually **drives, walks, and
looks** right using strictly human keyboard/mouse inputs and offscreen screenshots (`kn-agent` protocol — zero teleport
cheats, zero state peeking, `docs/agent-player.md`):

1. **Automated Road Drive Tour:**
   - Spawns in the ready-built Pickup (and in a heavy 3-axle/articulated truck for arterial/quarry routes) at the Player
     Base and drives a deterministic Eulerian/Chinese-Postman route covering **every road class and every junction** in
     the 16 × 16 km vertical slice (and sampled regional corridors + every town centre on the 128 × 128 km map) at each
     road's design speed!
   - Watches HUD speed, F3 frame-time/streaming overlay, and captured video/frame sequences for: sudden suspension jolts
     at junction joins or bridge expansion joints, kerb/terrain snags, disappearing decals/flicker, streaming hitches
     (`> 16.7 ms`), or unreadable road signage.
2. **On-Foot Town & Interior Walk Tour:**
   - Walks out of the vehicle on foot (`kn-person` LOD0 physical body), navigates town footpaths, crosses zebra crossings
     and dropped kerbs, opens and walks through every `EnterableSimple` / `AuthoredLandmark` door and `roller_door`,
     climbs workshop stairs, and verifies zero foot snags, zero light leaks inside rooms, and clean door swing.
3. **Aerial Sweep & 7 Beauty Shots (`PLAN.md` §20.8, §21.4):**
   - Flies an overhead visual tour across every tile and captures the world's beauty shots (the seven of `PLAN.md` §21.4,
     part of the twelve in `rendering.md` §4.1) across day, night, rain, fog, and snow, running the **still-shot & motion-glitch detectors** (`PLAN.md` §8.1: temporal flicker variance,
     TAA softness MTF check, stretched UV gradient check, pink/black missing-material pixel check, sky-hole leak check).
4. **Structured Fault Reporting:**
   - Any failure automatically generates a reproducible GitHub issue labelled `world` (and `visual` for look defects),
     attaching the exact build stamp, route timestamp/coordinates, screenshots, expected vs observed behaviour, and the
     `kn-play` replay script so every fix is replayed clean before closing (`docs/agent-player.md`).

---

## 6. Data layouts (`kn-world-places`, `kn-world-utility`, `kn-world-validate`)

```rust
/// Work site polygon controlling paved-road destructibility & contract bounds.
#[derive(Clone, Debug)]
pub struct WorkSiteVolume {
    pub id: u32,
    pub kind: WorkSiteKind,          // Quarry | Roadworks | BuildingPlot | FarmField | StormRepair
    pub allow_paved_dig: bool,       // clears kn-terrain flags::PAVED_PROTECTED inside polygon
    pub active: bool,
    pub bounds_xz: [f64; 4],         // AABB fast reject (min_x, min_z, max_x, max_z)
    pub polygon_xz: Vec<[f64; 2]>,   // deterministic CCW simple polygon
    pub utility_hookup: Option<u32>, // optional AC/water tap node ID
}

/// Deterministic validator finding emitted by kn-world-validate (sorted by code + world_pos).
#[derive(Clone, Debug)]
pub struct WorldValidationIssue {
    pub code: &'static str,          // e.g. "V-MESH-ZFIGHT", "V-ROAD-SWEPT", "V-BLDG-FOUND"
    pub severity: IssueSeverity,     // Error (fails CI) | Warning
    pub tile_xy: [i32; 2],
    pub world_pos: [f64; 3],
    pub entity_ref: u64,             // packed (kind << 32 | id)
    pub measured: f64,
    pub limit: f64,
    pub detail: String,
}
```

---

## 7. Validation cases (`WLD-16` to `WLD-24`) and edge cases

| ID | Validation case | Reference / Standard | Method | Tolerance | Tier |
| --- | --- | --- | --- | --- | --- |
| **WLD-16** | **Full regional AC grid load flow & fault blackout** | IEC 60038; IEC 60909; `kn-net-ac` | Energise 16 × 16 km grid (500+ buses, 33/11/0.4 kV), trip 11 kV feeder via simulated pole knockdown | Steady voltages within `±5%` nominal; tripped feeder de-energises downstream street lamps, traffic lights & fuel pumps within `1` step; backup 1 MW genset restores airport CCR within `±1%` voltage/freq | **CI** |
| **WLD-17** | **Buried water main cover & excavator rupture** | EN 12201; `kn-net-fluid` | Verify burial cover across town; dig work-site trench onto 110 mm PE water main | Cover `≥ 0.80 m` everywhere; bucket strike ruptures pipe node, drops hydrant pressure downstream, and floods trench cells until street valve closes | **CI** |
| **WLD-18** | **Traffic lights & LHT/RHT rule flip** | AASHTO / UK DMRB; `lod-systems.md` §3 | Flip `TrafficSide` (`Left` ↔ `Right`) and run 1,000 IDM traffic vehicles + 100 pedestrians through town roundabout & signalised 4-way for 300 s | `0` wrong-way vehicles, `0` head-on/intersection overlaps; cutting signal AC power switches junction cleanly to all-way stop with zero deadlock | **CI** |
| **WLD-19** | **World Validator negative-mutation proof** | `PLAN.md` §20.8 | Inject 10 deliberate defects into a clean test tile (1 mm road gap, coplanar Z-fight quad, floating house corner, blocked door, tree on road, steep 20% primary grade, unbridged river, dead street lamp, narrow bridge `3.8 m`, tile seam crack) | `kn-world-validate` catches **10/10** injected faults with exact check codes and positions within `0.1 m` | **CI** |
| **WLD-20** | **Vertical slice (`16 × 16 km`) clean CI validation** | `PLAN.md` §20.8, §20.9 | Run full `kn-world-validate` across all 4,096 tiles of the Phase 3 test region (`64 × 64` tiles of `256 m` = `16.384 km` a side) | **`0` `Error` findings**; runtime `≤ 8 s` on M4 (10 threads) | **Bake** |
| **WLD-21** | **Work-site contract earthworks & compaction check** | `PLAN.md` §23.3; `terrain.md` §3.7 | Scripted excavator digs 20 m trench inside `WorkSiteVolume`, lays pipe, backfills and rolls | Validator confirms asphalt cut only inside polygon, trench grade within `±0.5%`, compacted backfill `κ ≥ 0.85`, exact `Δmass = 0` | **CI** |
| **WLD-22** | **Agent Player full road & foot tour (`16 × 16 km`)** | `docs/agent-player.md`; `PLAN.md` §20.8 | `kn-play` drives Pickup + truck over every road class & junction and walks every enterable building in town | `0` snags/scrapes, `0` stuck doors, `0` streaming frames `> 16.7 ms`, `0` still/motion glitch alerts | **Gate** |
| **WLD-23** | **Full `128 × 128 km` world validation & seam audit** | `PLAN.md` §20.9 | Run `kn-world-validate` across all 262,144 tiles of the Phase 4 region (`512 × 512` tiles = `131.072 km` a side, the power-of-two "128 km" of `terrain.md` §2.4; 1 vs 10 threads) | Bit-identical world hash; `0` `Error` findings; runtime `≤ 45 s` | **Gate** |
| **WLD-24** | **10,000-agent world traffic + 1,000-person town soak** | `lod-systems.md` §3; `person.md` P3 | Run 10,000 road/rail/water/air agents + 1,000 town pedestrians + full island AC/water grid for 4 h soak | Memory flat (`≤ 6 GB`), `0` deadlocks, `0` NaN/faults, bit-identical 1-vs-10-thread hash | **Gate** |

### 7.1 Edge cases

- **Emergency blackout cascade & cold-load pickup:** When a player restores an 11 kV substation after a 3-hour winter
  outage, thermostatically controlled building heaters and motors draw real inrush/cold-load pickup current (`kn-net-ac`),
  which can trip an undersized generator unless the player brings feeders online one breaker at a time — turning real
  power-engineering physics directly into unforgettable gameplay!
- **Deadlock prevention on rural single-track lanes:** Single-lane `RuralLane` and `ForestTrack` edges carry explicit
  **passing bays** every `150–250 m` in `RoadGraph`; LOD2/LOD3 traffic reserves directional tokens between bays so AI
  vehicles never nose-to-nose deadlock on narrow lanes.
- **Unpowered level-crossing fail-safe:** Real railway level crossings fail safe — if AC mains fail, the crossing's local
  24 V battery bank (`kn-net-dc`) keeps barriers and flashing red lamps working for ~12 hours; if that battery drains,
  barriers lower under gravity and rail signals drop to red caution!
  - **As built** (`decisions.md` §1105 to §1107): `kn_rail::level::Crossing` is the sequence, amber 5 s, red, the barriers down 7 s on, the train there 37 s after the first amber, and up again once
    it has gone. It fails shut. `kn_stress::machines::Barrier` is one barrier on its own 24 V power pack: down by its weight through a throttle, held up by a coil, up by a pump. The traction
    lab's bench 5 has a car, a train and both. The mains, the rail signals and the world's own crossings are not wired to it yet.

---

## 8. References

- AASHTO (2018). *A Policy on Geometric Design of Highways and Streets* ("Green Book", 7th ed.).
- EN 12201-2:2011. *Plastics piping systems for water supply, and for drainage and sewerage under pressure — Polyethylene (PE)*. CEN.
- EN 12285-1:2018. *Workshop fabricated steel tanks — Horizontal cylindrical single skin and double skin tanks for the underground storage of flammable and non-flammable water polluting liquids*. CEN.
- EN 12285-2:2005. *Workshop fabricated steel tanks — Horizontal cylindrical single skin and double skin tanks for the above ground storage of flammable and non-flammable water polluting liquids*. CEN.
- EN 50182:2001. *Conductors for overhead lines — Round wire concentric lay stranded conductors*. CEN.
- Helbing, D., & Molnár, P. (1995). Social force model for pedestrian dynamics. *Physical Review E*, 51(5), 4282–4286. DOI `10.1103/PhysRevE.51.4282`.
- ICAO (2022). *Annex 14 — Aerodromes, Volume I: Aerodrome Design and Operations* (9th ed.).
- IEC 60038:2009 (*IEC standard voltages*); IEC 60099-4 (*Surge arresters*); IEC 60282-2 (*High-voltage expulsion fuses*); IEC 60909-0 (*Short-circuit currents in three-phase AC systems*); IEC 61822 (*Electrical installations for lighting and beaconing of aerodromes — Constant current regulators*); IEC 62271-200 (*AC metal-enclosed switchgear and controlgear*).
- Treiber, M., Hennecke, A., & Helbing, D. (2000). Congested traffic states in empirical observations and microscopic simulations. *Physical Review E*, 62(2), 1805–1824. DOI `10.1103/PhysRevE.62.1805`.
