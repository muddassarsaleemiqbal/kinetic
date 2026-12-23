# Buildings, architectural grammar, vegetation and farmland

Domain specification for Kinetic's procedural-plus-authored architectural grammar, shared-catalogue building openings,
terrain-fitted foundations, grown vegetation, ecological placement, crop fields, and physical tree felling
(`kn-world-building`, `kn-world-veg`, Phase 3–5; master hub in [`world.md`](world.md); plan sections 18.2, 18.4a,
20.4–20.5, 21 and 23.2).

**Clean-room rule:** Every grammar rule, straight-skeleton roof algorithm, botanical growth law, Poisson-disk sampler,
crop growth curve, and wood failure modulus below comes from published computer graphics, architectural, forestry and
agronomic literature (Parish & Müller 2001; Wonka et al. 2003; Müller et al. 2006; Aichholzer et al. 1995; Kelly &
Wonka 2011; Prusinkiewicz & Lindenmayer 1990; Weber & Penn 1995; Runions et al. 2007; Bridson 2007; Wei 2010;
Forest Products Laboratory *Wood Handbook* 2021; ICC International Building Code 2021). Nothing is derived from any other game.

---

## 1. Buildings via architectural grammar (`kn-world-building`)

In the first game, buildings were textured boxes placed manually on terrain — floating on slopes, lacking wall
thickness, and visually disconnected from vehicles (`PLAN.md` §20). Kinetic generates every ordinary building (and the
structural envelope of authored landmarks) through a deterministic **CGA-style split grammar** (Wonka et al. 2003;
Müller et al. 2006) whose terminals instantiate the **exact same parametric part families** as vehicles
(`docs/catalogue/body.md`, `structure.md`, `lighting.md`, `world.md`).

### 1.1 Street blocks, parcel subdivision and road-facing alignment

1. **Block extraction:** The planar subdivision formed by `RoadGraph` edges (`world-roads.md` §2) plus coast/river/rail
   boundaries yields closed city and village blocks.
2. **OBB / frontage-preserving lot slicing (Parish & Müller 2001; Vanegas et al. 2012):**
   - Each zoned block recursively splits along its longest oriented bounding-box (OBB) edge until parcel area and street
     frontage fall inside the district's target range (e.g., `8–14 m` frontage for town townhouses, `16–28 m` detached
     houses, `30–70 m` industrial workshops/warehouses, `80–250 m` farmsteads).
   - Every parcel retains at least one **street frontage edge** (`front_edge_id`), guaranteeing direct access to a road
     or footpath. Parcels whose aspect ratio exceeds `4:1` or slope exceeds `18%` automatically convert into green pocket
     parks, retaining terraces, or car parks rather than generating deformed sliver buildings!
3. **Setbacks & driveways:** Front, side, and rear setbacks define the legal `BuildableFootprint` polygon. The building's
   primary entrance and vehicle bay align orthogonally to `front_edge_id`, automatically registering a `Driveway` edge
   (dropped kerb + apron) or footpath link in `RoadGraph` so every building is physically reachable by vehicle and person.

### 1.2 Grammar stages: from footprint to real structure

Every building derives from a deterministic `BuildingRecipe` `(parcel_id, district_style, building_class, seed, overrides)`
through six strictly ordered stages:

| Stage | Operation & public method | Structural invariants enforced |
| --- | --- | --- |
| **1. Massing** | Composite footprint (`Rect`, `L`, `U`, `T`, `PortalFrame` + lean-to annex) extruded to real storey heights (`2.7–3.0 m` residential, `3.4–4.2 m` commercial ground floor, `5.0–9.0 m` workshops/warehouses, `8.0–15.0 m` aircraft hangars) | Minimum wing width `≥ 4.5 m` (residential) / `≥ 8.0 m` (industrial); zero self-intersecting polygons; clearances between wings `≥ 3.0 m` |
| **2. Foundation & terrain fit** | Level ground-floor datum $y_{\text{floor}} = y_{\text{street\_entry}} + 0.15\text{ m}$ (above kerb drainage!). Extrude real concrete/stone **foundation stem wall** from $y_{\text{floor}}$ down to $\min_{\text{corner}}(y_{\text{terrain}}) - 0.80\text{ m}$. Stamp level building pad into `kn-terrain` with `1:1.5` perimeter apron or retaining wall. | **Zero floating corners** on slopes up to `18%`; **zero terrain poking through interior floors**; entry steps (`170 mm` rise × `280 mm` tread, within IBC 2021 §1011.5: riser `≤ 178 mm`, tread `≥ 279 mm`) or `≤ 1:12` vehicle apron generated cleanly from $y_{\text{street}}$ to $y_{\text{floor}}$ |
| **3. Structural walls & frame** | Real physical wall thickness: `0.28–0.36 m` masonry/insulated residential walls; `0.18–0.24 m` concrete/steel industrial walls with real `beam_rolled` portal columns/rafters (`catalogue/structure.md`) and `panel_corrugated` / `panel_sandwich` cladding! | Outer wall mesh and inner wall mesh are separated by exact wall thickness $t_w$, connected by true reveals/jambs at every opening — **never single-sided paper quads** |
| **4. Façade split & catalogue openings** | Hierarchical CGA `Split(Y)` (plinth → ground → upper storeys → cornice/parapet) and `Split(X)` (structural bay pitch `2.4–4.8 m`, never stretching openings!). Wall openings cut true boolean portals in both inner and outer wall leaves, trimmed with lintels, window sills with drip grooves, and drip flashings. | Every window instantiates `glazing` (`double-glazed` preset, real frames/seals); every personnel door instantiates `closure_panel` + `closure_hinge` + `latch` + `handle_lock`; every vehicle bay instantiates `roller_door` (with overhead barrel/tracks & `motor_induction` drive); exterior fixtures instantiate `lamp` / `floodlight` and `grille_vent` — **100% shared design language with vehicles (`PLAN.md` §18.4a)** |
| **5. Draining roofs (Straight Skeleton)** | Exact **weighted Straight Skeleton** (Aichholzer et al. 1995; Kelly & Wonka 2011) computed on the eaves polygon (offset outward by eaves overhang `0.35–0.65 m` for pitched roofs, or recessed inside `0.45 m` parapet walls for flat commercial roofs). Supports gabled (zero weight on gable edges: a vertical plane that does not move inward), hipped, mono-pitch, clerestory, and sawtooth industrial roofs. | Every roof plane has pitch $\ge 2^\circ$ (flat membrane to internal scuppers) or $15^\circ\text{–}45^\circ$ (pitched tile/standing-seam/corrugated metal) so roofs **genuinely drain**: extruded half-round/box eaves gutters follow every eaves edge and drop vertical downpipes at corners into ground gulleys! Chimneys, ridge vents, skylights, HVAC units and rooftop `pv_module`s sit level with flashed aprons |
| **6. Interiors, utilities & `ShelterBox`** | Tiered interior generation (§1.3 below), internal AC `switchboard` & lighting wiring (`kn-net-ac`), water tap (`kn-net-fluid`), and `ShelterBox` registration (`kn-atmo` §3.3). | Every enterable interior has collision-tested clear headroom (`≥ 2.4 m` rooms, `≥ 4.5 m` workshop bays), unobstructed door swing arcs, and zero wind/rain leakage while doors are shut |

### 1.3 Building types, enterability tiers and district style language

| Building class | Typical uses | Enterability tier | Key structural & catalogue features |
| --- | --- | --- | --- |
| **Houses & apartments** | Town centre, residential suburbs, farmhouses | `ShellOnly` (high-detail exterior + parallax interior room depth behind real `glazing` + warm night-time circuit-switched window glow) | Brick/render/timber siding by district, pitched tile/slate roofs, chimneys, porches, garden fences (`fence_barrier`), driveways |
| **Shops & town civic** | High street, fuel station forecourt shop, small depot offices | `ShellOnly` or `EnterableSimple` (key shops, fuel station) | Ground-floor shopfront `glazing`, recessed doorways, fascia `plate_marking` signage in Kinetic's typeface, flat parapet or mansard roofs |
| **Workshops, garages & barns** | Player workshop, vehicle repair bays, tractor/implement barns, grain stores | **`EnterableSimple` / `AuthoredLandmark`** | Steel portal frame (`beam_rolled`), `panel_corrugated` / `panel_sandwich` walls, `roller_door` (`4 × 4.5 m` to `6 × 6 m`), concrete slab floor with inspection pit/drains, overhead bridge crane rail, wired `switchboard` + `plug_socket_mains` + `lamp` high-bay luminaires, test benches (`PLAN.md` §23.3) |
| **Warehouses & logistics depots** | Industrial park, port transit sheds, rail freight sheds | `ShellOnly` (background) / **`EnterableSimple`** (contract loading bays) | Raised `1.2 m` concrete loading docks with rubber bumpers & dock levellers, wide apron yards for WB-20 articulated reversing, steel cladding, roof skylights |
| **Farms & agricultural** | Farmhouses, machinery sheds, grain silos (`discharge_gate`), livestock barns, bunded `tank_stationary` fuel tanks | **`EnterableSimple`** (machinery barns, silos, fuel yard) | Wide open-fronted or sliding-door implement sheds (`≥ 6 m` clear height for combines/loaders), concrete slurry/apron yards, grain bins with Beverloo `discharge_gate`s |
| **Airport & port landmarks** | Terminal, control tower, aircraft hangars (`30 m` `roller_door`), fuel farm, substation buildings, lighthouse | **`AuthoredLandmark`** (grammar shell + authored interior layout data) | Clear-span steel truss hangars, glass-walled ATC cab with `glazing`, packaged `mv_switchgear` & CCR rooms for the airport blackout contract (`PLAN.md` §23.3) |

**Consistent district styles (no mismatched boxes):**
Each `DistrictStyle` is a compact data file specifying: wall material palette (`brick`, `lime_render`, `timber_board`,
`precast_concrete`, `galv_corrugated`), roof pitch range & roofing material (`clay_tile`, `slate`, `standing_seam`,
`corrugated_steel`, `bitumen_membrane`), window proportion rules, eaves/cornice detail profiles, and an **age &
weathering distribution** (newer industrial park vs older historic harbour/town centre vs weathered rural barns). Because
every district pulls from one cohesive material library and one architectural grammar, a town reads instantly as a real
built place rather than an assortment of unrelated models.

**No weird meshes — geometric sanity guarantees:**
- Every wall polygon, roof skeleton face, and reveal is triangulated with consistent counter-clockwise outward winding
  (verified by signed volume / normal check in the validator).
- Boolean opening cuts use exact 2D per-face rectangle/polygon slicing on the wall's local $(u, v)$ plane (never brittle
  3D CSG!), guaranteeing manifold, watertight wall solids with zero micro-slivers or inverted bevels.
- All building details (gutters, mullions, door frames, lintels, bolt plates) come from the same shared bevel/profile
  generators used by the parts catalogue (`PLAN.md` §18.4a).

---

## 2. Grown vegetation and ecological placement (`kn-world-veg`)

In the first game, forests looked synthetic because identical low-detail tree meshes were stamped repeatedly across
terrain (`PLAN.md` §20). Kinetic grows botanically faithful trees and shrubs, places them by real ecological rules,
drives their foliage and leaf drop from `weather.md`, and turns trunks into real physical obstacles that can be hit or
felled.

### 2.1 Grown trees and shrubs (Space Colonisation + Pipe Model)

Trees are grown deterministically offline (or cached per world seed at build time) using a **hybrid Weber–Penn
macro-envelope + Runions et al. (2007) Space Colonisation** skeletal growth model, calibrated to each species' real
branching architecture:

1. **Crown attractor envelope & tropism:** Each species defines an age-dependent crown silhouette (conical spruce/pine,
   spreading dome oak/beech, ascending vase birch/ash, weeping riparian willow, multi-stem hazel/hawthorn shrub),
   phototropism bias (upward growth toward light, plus asymmetric leaning away from forest-edge neighbours!), and apical
   dominance parameter (Prusinkiewicz & Lindenmayer 1990; Weber & Penn 1995).
2. **Space colonisation branching (Runions, Lane & Prusinkiewicz 2007):**
   - Seed deterministic crown attraction points (Halton/Sobol low-discrepancy sequence inside the envelope).
   - At each growth step, active branch nodes within influence radius $d_i$ average normalised vectors toward their
     closest attractors, adding species gravitropism and subtle deterministic phyllotaxis twist, and spawn child internodes
     until attractors are consumed within kill distance $d_k$.
3. **Da Vinci's Pipe Model for realistic radii (Shinozaki et al. 1964; Leonardo's rule):**
   Working recursively from terminal twigs ($r_{\text{twig}} \approx 4\text{–}8\text{ mm}$) down to the trunk base:
   ```text
   r_parent^γ = Σ r_child^γ        (γ ∈ [2.0, 2.45] by species; plus buttress root flare below z = 0.8 m)
   ```
   Every trunk smoothly flares into **buttress roots extending `0.45 m` below local datum**, guaranteeing that even on a
   `35°` hillside, no tree trunk ever hovers over a gap!
4. **Archetype bank vs instance variation (memory-safe realism):**
   - **8–10 native species** across 4 ecological zones (coastal pine/alder, lowland oak/beech/birch, upland spruce/larch,
     hedgerow hawthorn/hazel/bramble).
   - Each species generates **4 age classes** (`Sapling` 2–4 m, `Young` 6–10 m, `Mature` 14–22 m, `Veteran` 22–32 m) ×
     **8 distinct grown variants** = `~280–320` unique grown botanical meshes (~45 MB total vertex/index + octahedral
     impostor atlas memory!).
   - Each placed tree instance stores a compact `24 B` `TreeInstance` (position, yaw, uniform scale `±12%`, lean tilt
     vector, crown tint/age seed, wind phase, health/cut bitmask) — giving dense, natural forests with zero visible
     cloning and tiny RAM footprint.
5. **Foliage, seasons and weather coupling (`weather.md`):**
   - Deciduous species track seasonal phenology from `weather.md`'s day-of-year and cumulative **Growing Degree Days
     (GDD)** & autumn chill units: bare winter branches → spring bud-burst light green → summer deep canopy → autumn
     species-specific gold/amber/russet progression → leaf drop (shedding leaf-card alpha coverage cleanly without mesh
     swaps!).
   - **Autumn leaf contamination to rail (`rail.md` §3):** Deciduous trees overhanging within `12 m` of a `TrackEdge`
     contribute real autumn leaf-fall density to `rail.md`'s low-adhesion railhead layer during autumn rain/wind events!
   - **Wind sway:** Branch hierarchy carries baked hierarchical vertex-colour pivot/stiffness attributes (trunk sway,
     primary limb oscillation, twig flutter) driven directly in the vertex shader by `kn-atmo`'s local wind velocity &
     gust packets (`air-water-atmosphere.md` §3.2) — calm inside building/valley shelter, whipping violently in a storm!

### 2.2 Ecological placement rules (never uniform random scatter)

Vegetation placement runs per 256 m tile deterministically from the tile seed, terrain raster, and exclusion masks:

1. **Hard exclusion masks:** Strict clearance buffers around `RoadGraph` carriageway + ditches (`≥ 1.5 m` past hinge),
   `TrackNetwork` rail corridor (`≥ 4.5 m` from track centreline), airport obstacle limitation surfaces (ICAO Annex 14
   approach/transitional slopes — **zero trees penetrating runway approaches!**), `overhead_line` utility wayleaves
   (`≥ 5.0 m` corridor cut through forest under 11–33 kV lines, matching real forestry wayleaves!), building footprints
   (`≥ 2.5 m`), and `LakeDef` / `RiverReach` wetted channels.
2. **Site suitability score $S_{\text{eco}}(x, z, \text{species})$:** Combines elevation lapse temperature, slope (scree/cliffs
   above `38°` reject tall trees, keeping sparse shrubs/lichen), solar aspect (`weather-radiation.md` south vs north
   slopes), soil kind & moisture from `kn-terrain` (`Peat`/wet `Silt` → alder/willow; `Sand` → Scots pine; rich `Loam` →
   oak/beech; upland thin soil → spruce), and riparian proximity.
3. **Multi-class stratified Poisson-disk sampling (Bridson 2007; Wei 2010):**
   - Places `Veteran` and `Mature` canopy trees first with crown-radius exclusion $r_{\min} = 0.85 (R_a + R_b)$ (light
     competition), then `Young` sub-canopy trees in gaps, then `Sapling` and `Shrub` undergrowth.
   - **Forest edges & ecotones:** Within `15 m` of any clearing, field border, or road margin, canopy density tapers
     naturally into dense sun-loving shrubs, saplings, brambles, and tall grass rather than stopping at a razor wall of
     bare trunks.
   - **Clearings & fallen logs:** Deterministic forest clearings (windthrow gaps, rocky outcrops, logging landings) scatter
     mossy boulders, stumps, and horizontal fallen trunks (`1–3` per hectare).
   - **Hedgerows & shelterbelts:** Agricultural field boundaries automatically grow dense linear hedgerows (`hawthorn`,
     `hazel`, intermittent mature `oak`/`ash` standards) and register porous windbreak `ShelterBox`es (`η_min = 0.40`,
     `air-water-atmosphere.md` §3.3) that also trap leeward snowdrifts in winter (`weather-precip.md` §2.2)!

### 2.3 Farmland, fields and crops (`PLAN.md` §23.2)

Because the owner explicitly loves **tractors, PTOs, and agricultural implements** (`PLAN.md` §23.2), farmland is a
first-class interactive system rather than painted green polygons:

- **Field geometry:** Polygonal arable and pasture parcels aligned with valley contours and rural lanes, bordered by
  hedgerows/ditches/fences with **wide `6–8 m` field gates** (`roller_door` swing gate preset) and generous turning
  headlands so a tractor + 4-furrow plough, baler, or sprayer enters and turns cleanly without snagging.
- **Per-field crop state grid (`1.0 m` resolution inside active farm parcels, `4 B/cell` = `400 KB` per 10-ha field;
  furrow and rut detail lives in `kn-terrain`'s `0.125 m` fine patches, not here; a dormant field whose cells share one
  state stores a few hundred bytes run-length encoded):**
  - `stage: u8` (`Untilled | Ploughed | Harrowed | Seeded | Sprouting | Growing | Ripe | Harvested | Stubble | Mowed | Swathed`);
  - `growth_u8` (`0..255` driven by seasonal GDD, `kn-terrain` soil moisture $S_r$, and rainfall from `weather.md`),
    `moisture_u8`, `fertilised_sprayed_bits`.
- **Direct physical implement coupling (`terrain.md` §4.2D, `catalogue/farm.md`):**
  - `ToolKind::Plough` turns `Untilled`/`Stubble` into physical 0.125 m soil furrows in `kn-terrain` and marks field
    cells `Ploughed` (generating real draft force through the tractor's 3-point hitch!).
  - Power harrows smooth clods (`κ → 0.15`, `Harrowed`); seed drills plant rows (`Seeded`, consuming real seed hopper
    mass); sprayers apply inputs along boom width; rotary mowers cut ripe grass/hay into physical swaths (`Mowed`/`Swathed`);
    balers pick up swaths via PTO torque (`540/1,000 rpm`) and eject rigid cylindrical/rectangular bales (`kn-physics`
    bodies that can be speared by a front loader and stacked on a trailer!).
- **Wheel-crushed crops & bending grass:** Active vehicles write wheel tracks into a lightweight rolling GPU bend/crush
  ring-buffer (`256 × 256 m` around the player, `0.25 m` texels = `1 MB`), bending meadow grass elastically behind
  tyres and flattening tall wheat/barley along wheel tramlines persistently.

### 2.4 Trees as physical obstacles and felling (`PLAN.md` §20.5)

Trees are **not** infinitely rigid static cylinders and **not** ghost meshes:

1. **Static until loaded (zero idle physics cost):** Standing trees live in a static spatial BVH (zero `kn-physics`
   bodies at rest). Each tree's stem collider is a tapered capsule matching its real DBH (diameter at breast height
   $d_{1.3}$) and crown limb envelope.
2. **Real wood fracture & root-plate overturning (Forest Products Laboratory *Wood Handbook* 2021, Ch. 5; Coutts 1986):**
   When a vehicle impacts a trunk at height $h_{\text{imp}}$ with impulse/force $F$, the base bending moment
   $M_{\text{base}} = F \cdot h_{\text{imp}}$ is compared against both:
   - **Stem bending fracture moment** (circular cross-section with the species' green (unseasoned) modulus of rupture, $\text{MOR}_{\text{green}} \in [35, 75]\text{ MPa}$
     from *Wood Handbook* Table 5-3; dry-wood values are about 1.5× higher and do not apply to a living stem):
     ```text
     M_stem = (π / 32) · d_base³ · MOR_green
     ```
   - **Root-plate overturning moment** (Coutts 1986; Peltola 2006, softened by `kn-terrain` soil saturation $S_r$ — wet
     clay uproots trees more easily in gales or winch pulls!):
     ```text
     M_root = k_root(soil, S_r) · d_base³       (typically 0.4–1.1 × M_stem)
     ```
   - **Worked physical examples:**
     - *Sapling* ($d = 0.06\text{ m}$, $\text{MOR} = 50\text{ MPa}$): $M_{\text{stem}} \approx 1.06\text{ kN}\cdot\text{m}$ —
       a pickup bumper at `0.6 m` height bends and snaps it cleanly at `~1.8 kN` (`< 0.1 g` deceleration, minor paint
       scratch)!
     - *Young birch* ($d = 0.16\text{ m}$, $\text{MOR} = 57\text{ MPa}$): $M_{\text{stem}} \approx 23\text{ kN}\cdot\text{m}$ — stops a car at low
       speed, pushed over by a 15 t bulldozer or crawler excavator!
     - *Mature oak* ($d = 0.70\text{ m}$, $\text{MOR} = 57\text{ MPa}$): $M_{\text{stem}} \approx 1.92\text{ MN}\cdot\text{m}$ —
       stops a loaded truck dead, transferring full crash impulse into `damage-wear` frontal crush (`damage-wear-impacts.md`)!
3. **Felling & logging gameplay:**
   - Cutting a tree with a chainsaw/feller-buncher reduces its remaining hinge cross-section $I_{\text{hinge}}$ smoothly
     until gravity + wind torque exceeds $M_{\text{hinge}}$, spawning a real dynamic `kn-physics` rigid-body log (with
     exact wood density `500–850 kg/m³` and tapered inertia) while leaving a rooted stump in the tile delta save!
   - A log is cut up where it lies (`kn_tree::Kerf`, `kn_couple_tree::Sawing`, decisions §953): the saw's power sets the pace, and
     the log's own weight closes the kerf on the bar where it sags and opens it where it hangs. Weather lab bench 4 has three.
   - A tree is felled as foresters do it (`kn_tree::Felling`, `kn_couple_tree::Feller`, decisions §1060 to §1062): a notch, a back cut and a hinge. One that leans back closes on the bar until
     wedges lift it over; one that leans far forward and is badly notched splits up its grain and throws its butt back (a barber's chair). Bench 4 has three.
   - Storm gales (`kn-atmo` gust drag on crown area $C_D A_{\text{crown}}$) can uproot weakened roadside trees during
     storm contracts — genuinely blocking roads and snapping `overhead_line` spans for players to clear and repair!
   - Felled logs can be delimbed, cut to length, winched by a tractor/skidder, and loaded onto a timber trailer with a
     hydraulic grapple crane.

**As built (2026-12-22; `docs/decisions.md` §924 to §930).** `kn-tree` has a tree's mechanics: its taper, weight and sway, where
and at what it breaks, what its roots hold by pulling tests (Nicoll and others 2006; Lundström and others 2007), which replace the
`k_root · d³` above, and the wind on a crown that folds. `kn-couple-tree` puts it in the world: no body until something comes near or the wind loads
it, then one body on its roots' springs that snaps, is uprooted or is sawn. The weather lab's bench 4 has a wood with a pickup, a saw
and a gale. A tree that falls across a line is held up by its wires until they part (§930). Growing, placing and drawing trees, logging gear
and the grid's fault under a fallen tree are still to come.

---

## 3. Data layouts (`kn-world-building`, `kn-world-veg`)

```rust
/// Compact persistent building descriptor stored per tile (64 B + small override slice).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct BuildingDesc {
    pub id: u32,
    pub parcel_id: u32,
    pub style_id: u16,          // DistrictStyle index
    pub class: u8,              // House | Shop | Workshop | Warehouse | Barn | Hangar | Landmark
    pub enterable_tier: u8,     // 0=ShellOnly, 1=EnterableSimple, 2=AuthoredLandmark
    pub seed: u64,              // deterministic grammar RNG seed
    pub origin_m: [f64; 3],     // 64-bit world origin at street-entry ground floor datum
    pub yaw_rad: f32,           // aligned to parcel front_edge_id
    pub storeys: u8,
    pub age_u8: u8,             // 0=new .. 255=weathered
    pub roof_kind: u8,          // Gabled | Hipped | Mono | FlatParapet | Sawtooth
    pub _pad: u8,
}

/// Compact tree/shrub instance stored in 256 m tile vegetation chunk (24 B/tree -> 100k trees = 2.4 MB!).
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct TreeInstance {
    pub local_pos_mm: [i32; 3], // mm offset from tile origin (exact 1 mm precision over 256 m)
    pub archetype_id: u16,      // species * 32 + age_class * 8 + variant
    pub yaw_u16: u16,           // 0..65535 -> 0..2pi
    pub scale_u8: u8,           // 0.85..1.15
    pub dbh_cm: u8,             // trunk diameter at breast height (2..255 cm) for M_stem / M_root
    pub lean_i8: [i8; 2],       // subtle phototropic/wind lean (-10..+10 deg)
    pub flags: u16,             // bit 0: felled/stump, bit 1: deciduous, bit 2: hedgerow, bit 3: near_rail
    pub seed_u16: u16,          // wind phase & tint variation
}
```

**Memory check:** A fully forested `4 × 4 km` active ring around the player at `200` canopy stems/ha (plus sub-canopy
and shrubs instanced the same way) holds `~320,000` instances = `~7.7 MB` of instance data; a whole `128 km` region at the
Phase 4 forest cover is in `world.md` §7.

---

## 4. Validation cases (`WLD-09` to `WLD-15`) and edge cases

| ID | Validation case | Reference / Standard | Method | Tolerance | Tier |
| --- | --- | --- | --- | --- | --- |
| **WLD-09** | **Building manifold, winding & wall thickness** | Müller et al. (2006); `PLAN.md` §20.4 | Generate 500 random buildings across all 7 district styles & footprint shapes (`Rect, L, U, T`) | `0` open boundary edges, `0` inverted normals, `0` self-intersecting walls/roofs, min wall thickness `≥ 0.15 m` | **CI** |
| **WLD-10** | **Straight-skeleton roof drainage & integrity** | Aichholzer et al. (1995); Kelly & Wonka (2011) | Verify every roof face normal & gutter chain on all 500 grammar buildings | `100%` of roof faces slope downward (`n_y > 0`, slope `≥ 2°` flat / `≥ 15°` pitched) toward eaves gutters or scuppers; `0` inverted skeleton ridges | **CI** |
| **WLD-11** | **Terrain foundations & door accessibility** | ICC IBC 2021 §1010–1012; `person.md` door clearance | Place buildings on `0%–18%` sloped parcels and verify foundation depth, floor clearance & door swing | Every corner foundation embedded `≥ 0.50 m` below terrain; `0` terrain triangles piercing interior floor; every enterable door swing clear (`≥ 0.90 m` width × `2.05 m` height) and connected to pedestrian graph | **CI** |
| **WLD-12** | **Catalogue opening fit & `ShelterBox` seal** | `catalogue/body.md`, `world.md`; `kn-atmo` §3.3 | Check all `glazing`, `closure_panel` and `roller_door` instances inside grammar walls; test rain & wind inside closed vs open workshop | Opening-to-frame gap `≤ 1 mm`, `0` frame-wall overlap; closed workshop `S_shelter = 0.0` (dry, calm); opening `roller_door` admits wind/rain strictly through aperture | **CI** |
| **WLD-13** | **Grown tree Pipe Model & root seating** | Shinozaki et al. (1964); Runions et al. (2007) | Inspect all `~300` grown archetypes and `10,000` placed instances on steep terrain (`0°–38°`) | Parent radius matches Pipe Model within `2%`; `0` inverted branch collars; `100%` of trunk bases embedded `≥ 0.25 m` below downhill grade (`0` floating trunks) | **CI** |
| **WLD-14** | **Ecological clearance & Poisson-disk spacing** | Bridson (2007); ICAO Annex 14 | Scan entire 16 × 16 km vertical slice vegetation layer against roads, rails, runways, powerlines & buildings | `0` trees intersecting any carriageway, rail clearance (`4.5 m`), runway OLS, building footprint, or `11/33 kV` overhead line wayleave | **CI** |
| **WLD-15** | **Tree impact fracture & farm plough coupling** | FPL *Wood Handbook* (2021); `terrain.md` §4.2D | Drive pickup at `40 km/h` into `6 cm` sapling vs `70 cm` oak; pull 4-furrow plough 50 m across arable field | Sapling snaps cleanly (`M_base > M_stem`, vehicle continues); mature oak halts pickup (`M_base < M_stem`, frontal crush triggered); ploughed strip updates both `kn-terrain` furrows (`Δmass = 0`) and crop grid `Ploughed` state | **Gate** |

### 4.1 Edge cases

- **Non-convex footprints & reflex corners in Straight Skeleton:** Degenerate simultaneous edge-collapse events in `L`/`U`/`T`
  building footprints are resolved deterministically by snapping input footprint vertices to a `10 mm` local grid and
  breaking simultaneous skeleton event ties by lexicographic vertex index (exact `f64` orientation predicates), eliminating
  the infinite spikes that naive straight-skeleton implementations suffer.
- **Steep-slope split-level foundations:** When terrain drops more than `2.4 m` across a building footprint, the grammar
  automatically converts the downhill concrete foundation wall into a **walk-out basement / undercroft garage storey**
  with a real `roller_door` or retained stone arches rather than an ugly 3-metre blank concrete slab!
- **Felling a tree onto a road or power line:** A felled dynamic tree log that strikes an `overhead_line` triggers a
  real conductor tension/clearance fault in `kn-net-ac` (causing the upstream recloser or drop-out fuse to trip!) and
  remains as a physical obstacle on the road until cut up or winched aside.

---

## 5. References

- Aichholzer, O., Aurenhammer, F., Alberts, D., & Gärtner, B. (1995). A novel type of skeleton for polygons. *Journal of Universal Computer Science*, 1(12), 752–761. DOI `10.3217/jucs-001-12-0752`.
- Bridson, R. (2007). Fast Poisson disk sampling in arbitrary dimensions. *ACM SIGGRAPH 2007 Sketches*, Article 22. DOI `10.1145/1278780.1278807`.
- Coutts, M. P. (1986). Components of tree stability in Sitka spruce on peaty gley soil. *Forestry*, 59(2), 173–197. DOI `10.1093/forestry/59.2.173`.
- Forest Products Laboratory (2021). *Wood Handbook — Wood as an Engineering Material* (General Technical Report FPL-GTR-282, Ch. 5 Mechanical Properties of Wood). U.S. Department of Agriculture, Forest Service.
- ICAO (2022). *Annex 14 to the Convention on International Civil Aviation — Aerodromes, Volume I: Aerodrome Design and Operations* (9th ed., Ch. 4 Obstacle Restriction and Removal).
- Beverloo, W. A., Leniger, H. A., & van de Velde, J. (1961). The flow of granular solids through orifices. *Chemical Engineering Science*, 15(3–4), 260–269. DOI `10.1016/0009-2509(61)85030-6`.
- ICC (2021). *International Building Code* (§1010 doors, §1011 stairways, §1012 ramps). International Code Council.
- Kelly, T., & Wonka, P. (2011). Interactive architectural modeling with procedural extrusions. *ACM Transactions on Graphics (TOG)*, 30(2), Article 14. DOI `10.1145/1944846.1944854`.
- Müller, P., Wonka, P., Haegler, S., Ulmer, A., & Van Gool, L. (2006). Procedural modeling of buildings. *ACM Transactions on Graphics (SIGGRAPH 2006)*, 25(3), 614–623. DOI `10.1145/1141911.1141931`.
- Parish, Y. I. H., & Müller, P. (2001). Procedural modeling of cities. *Proc. ACM SIGGRAPH 2001*, 301–308. DOI `10.1145/383259.383292`.
- Peltola, H. M. (2006). Mechanical stability of trees under static loads. *American Journal of Botany*, 93(10), 1501–1511. DOI `10.3732/ajb.93.10.1501`.
- Prusinkiewicz, P., & Lindenmayer, A. (1990). *The Algorithmic Beauty of Plants*. Springer-Verlag. ISBN `978-0-387-97297-8`.
- Runions, A., Lane, B., & Prusinkiewicz, P. (2007). Modeling trees with a space colonization algorithm. *Eurographics Workshop on Natural Phenomena*, 63–70. DOI `10.2312/NPH/NPH07/063-070`.
- Shinozaki, K., Yoda, K., Hozumi, K., & Kira, T. (1964). A quantitative analysis of plant form — the pipe model theory. *Japanese Journal of Ecology*, 14(3), 97–105.
- Vanegas, C. A., Kelly, T., Weber, B., Halatsch, J., Aliaga, D. G., & Müller, P. (2012). Procedural generation of parcels in urban modeling. *Computer Graphics Forum*, 31(2pt3), 681–690. DOI `10.1111/j.1467-8659.2012.03047.x`.
- Weber, J., & Penn, J. (1995). Creation and rendering of realistic trees. *Proc. ACM SIGGRAPH 1995*, 119–128. DOI `10.1145/218380.218427`.
- Wei, L.-Y. (2010). Multi-class blue noise sampling. *ACM Transactions on Graphics (SIGGRAPH 2010)*, 29(4), Article 79. DOI `10.1145/1778765.1778816`.
- Wonka, P., Wimmer, M., Sillion, F., & Ribarsky, W. (2003). Instant architecture. *ACM Transactions on Graphics (SIGGRAPH 2003)*, 22(3), 669–677. DOI `10.1145/882262.882324`.
