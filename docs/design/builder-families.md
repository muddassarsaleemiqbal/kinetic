# Builder: parametric part families

Domain specification for how one part family covers its whole real range, and how one set of parameters drives a
part's geometry, mass, inertia, ports, ratings and simulation values together. Part of the builder design; the master
is [`builder.md`](builder.md). Plan sections 6.1, 15.2, 18.1 to 18.4, 24; catalogue `README.md` ("Terms", "How a
family is defined and validated") and `connections.md`.

Crates: `kn-family-core` (schema, units, expressions, constraints), `kn-family` (evaluation, cache, mass), and
`kn-family-validate` (the family validator). Mesh generation is in [`builder-meshgen.md`](builder-meshgen.md).

---

## 1. One source per part

A part is one family instance: a family id and its parameter values. Everything else about it is computed from those
two things, in one evaluation, by one code path:

```text
FamilyDef (data) + ParamValues
   │  quantise (1 µm, 1e-6 rad, whole counts)
   ▼
Derivations (expression DAG, unit-checked)        ──► the part card's numbers, both layers
   │  Constraints (real limits, kn-limits)         ──► refusal or handle stop, with the reason
   ▼
Features → Generators (kn-meshgen)                 ──► GenSolid per material region, LOD0..3, UVs, attributes
   │                                                ──► collision pieces (convex by construction)
   ├──► Mass properties (integrated from the solids)
   ├──► Ports (frames, codes, sizes, genders, ratings) from the same derived values
   └──► Behaviour bindings (EngineSpec, HoseSpec, SectionProps, ...) from the same derived values
```

No number reaches the simulation that did not come out of this pipeline. A cylinder's swept volume, its piston's
mass, the crank's inertia and the bell-housing bolt circle all derive from the same bore and stroke, so the drawn
engine, the weighed engine and the simulated engine cannot disagree (plan 15.1: "boxes with pictures on them").

Three rules follow from it:
- **Never typed in, always derived.** Mass, centre of mass, inertia, section properties, port positions and ratings
  are outputs. A family that needs a number it cannot derive (a pump's volumetric efficiency) takes it as a parameter
  with a real range and a source, never as a hidden constant.
- **Never scaled.** A parameter change re-runs the generators. Standard features (bolts, fins, ribs, hinges, cells,
  tubes) repeat at their real pitch; thicknesses stay real (catalogue "What stays real").
- **Never per vehicle.** A family is general by construction; a vehicle that needs something new gets a parameter or
  a new general family (plan 18.1).

## 2. Data layout

A family is one data file (plan R5): `families/<category>/<id>.ron`, plus its design sheet `<id>.sheet.md` beside it.
Generators and behaviour components are shared Rust code; nearly every family is data over them. RON is chosen
(technical choice T1, [`builder.md` §12](builder.md#12-technical-choices-and-open-questions)) because it maps onto
serde types exactly, diffs cleanly and is permissively licensed.

```rust
/// One family, loaded and unit-checked at start-up (or at mod load).
pub struct FamilyDef {
    pub id: FamilyId,                 // "glazing", "mymod.tracked_dumper_body"
    pub content_hash: Hash128,        // blake3 of the canonical file; part of every cache key
    pub params: Vec<ParamDecl>,       // what the player sets
    pub derived: Vec<Derivation>,     // name = expression, topologically sorted at load
    pub constraints: Vec<Constraint>, // inequalities with a plain message and a source
    pub features: Vec<FeatureDecl>,   // generator calls with expression arguments
    pub ports: Vec<PortDecl>,         // connection-standard codes, placed by expressions
    pub behaviour: Vec<BehaviourBinding>, // which components, fed by which derived values
    pub options: Vec<OptionDecl>,     // add-ons and service-insert sockets
    pub presets: Vec<Preset>,         // standard presets and plain-name presets
    pub needs: Vec<NeedDecl>,         // companions for auto-completion (builder-editor.md §10)
    pub handles: Vec<HandleDecl>,     // drag handles bound to params
    pub mirror: MirrorRule,           // §10
    pub lod: LodRules,                // detail tiers (builder-meshgen.md §6)
}

pub struct ParamDecl {
    pub id: ParamId,
    pub kind: ParamKind,      // see below
    pub default: Value,
    pub layer: Layer,         // Game (shown by plain name) or Engineering (shown only with details on)
    pub label: TextKey,       // localised; plain words in the game layer
    pub group: Option<TextKey>,
}

pub enum ParamKind {
    Length { min: Meters, max: Meters, step: Meters, series: Option<SeriesId>, snap: SnapPolicy },
    Angle { min: Radians, max: Radians, step: Radians },
    Count { min: u32, max: u32 },
    Ratio { min: f64, max: f64 },
    Scalar { dim: Dim, min: f64, max: f64 },     // any unit, dimension-checked (bar, kW, N·m, A...)
    Choice { series: SeriesId },                  // a standard series or an enumerated mechanism
    Material { allowed: Vec<MaterialClass> },
    Outline { on: OutlineHost },                  // closed 2D curve on a plane or a surface region
    Path,                                         // a route (cables, hoses, tubes, ducts)
    Table { columns: Vec<Dim> },                  // gear ratios, a pump's curve points
}
```

Values carry units in the file as strings parsed by one unit parser (`"84.0 mm"`, `"2500 bar"`), converted to
`kn-units` types at load; a family that writes `"84 kg"` where a length is due is refused at load with the line and
column.

### 2.1 An example (abridged)

```ron
Family(
  id: "beam_rolled",
  params: [
    (id: "profile",  kind: Choice(series: "en10365_ipe_he_upn_upe"), default: "IPE 200", layer: Game),
    (id: "length",   kind: Length(min: "50 mm", max: "24 m", step: "1 mm"), default: "2 m", layer: Game),
    (id: "grade",    kind: Choice(series: "en10025_2"), default: "S355", layer: Engineering),
    (id: "cut_a",    kind: Angle(min: "-60 deg", max: "60 deg", step: "0.5 deg"), default: "0 deg", layer: Game),
    (id: "cut_b",    kind: Angle(min: "-60 deg", max: "60 deg", step: "0.5 deg"), default: "0 deg", layer: Game),
    (id: "finish",   kind: Choice(series: "finishes_steel"), default: "primer", layer: Game),
  ],
  derived: [
    ("h",  "series(profile, h)"), ("b", "series(profile, b)"),
    ("tw", "series(profile, tw)"), ("tf", "series(profile, tf)"), ("r", "series(profile, r)"),
  ],
  constraints: [
    (expr: "length >= 2 * h * abs(tan(cut_a))", message: "beam.cut_too_steep", source: "geometry"),
  ],
  features: [
    (gen: "profile_sweep", args: { profile: "rolled_section(h, b, tw, tf, r, profile_kind)",
                                    path: "line(length)", end_cuts: "(cut_a, cut_b)" }),
    (gen: "stencil", args: { text: "grade_and_heat(grade)", at: "web_mid" }),
  ],
  ports: [
    (code: "M-BOLT", region: "flanges_and_web", pattern: "gauge_lines(profile)", gender: Genderless),
    (code: "M-WELD", region: "all_edges"),
  ],
  behaviour: [
    (component: "flexible_member", feed: { section: "section_props(profile_geometry)", material: "grade" }),
  ],
  presets: [ (name: "IPE 200"), (name: "HE 300 B"), (name: "UPN 160"), (plain: "light beam", map: "IPE 120") ],
)
```

The section properties the structure solver receives (`A`, `I_y`, `I_z`, `I_t`, `I_w`, `W_pl`) are integrated from
the generated profile with its root radii, not copied from the table; the validator checks them against the EN 10365
table values (`BLD-02`).

## 3. The expression language

Derivations, constraints, feature arguments, port placements and behaviour feeds are expressions in one small,
pure language (`kn-family-core::expr`):

- **Types:** scalars with a dimension (exponent vector over SI base units, checked at load), counts, booleans,
  2D and 3D points, frames, and opaque geometric values returned by generator helpers (`profile`, `outline`, `path`).
- **Operators:** arithmetic, comparison, `if c then a else b`, `clamp`, `min` and `max` (deterministic, from
  `kn-units`), `floor`, `ceil`, `round_to(x, step)`, `series(id, key)` and `series_near(id, x)` lookups into standard
  tables, `table(name, x)` piecewise-linear interpolation, and `libm` transcendentals only.
- **No loops, no recursion, no state, no I/O.** Patterns repeat through generator arguments (`pitch`, `count`), not
  through the language. Every expression terminates in bounded time.
- **Compiled at load** to a stack bytecode with constant folding; derivations are sorted topologically and a cycle is a
  load error naming the cycle. Evaluation of a typical family's whole DAG is under 5 µs.
- **Mods** may add derivations as sandboxed Luau functions (catalogue "How mods add families") that receive and return
  typed values, run under an instruction budget, and are checked for determinism by evaluating twice. Geometry is always
  built by the shared Rust generators; mod code never emits vertices.

## 4. Evaluation and caching

`kn-family::evaluate(def, values, lod) -> PartBuild` is pure and deterministic. It runs on worker threads, never on
the frame thread.

```rust
pub struct PartBuild {
    pub key: BuildKey,                 // blake3(family content hash, quantised values, lod) → 128 bits
    pub derived: DerivedTable,         // every derived value, for the part card and diagnostics
    pub solids: Vec<GenSolid>,         // per material region; LOD0 holds full detail
    pub lods: [Option<MeshRef>; 4],
    pub collision: Vec<ConvexPiece>,   // builder-meshgen.md §9
    pub mass: MassProps,               // §5
    pub ports: Vec<PortInstance>,      // frame, code, size, gender, rating, clocking steps
    pub behaviour: Vec<BehaviourSpec>, // typed specs handed to the solvers' component constructors
    pub affordances: Vec<GripAffordance>, // for person-motion-interaction.md
    pub deform: Option<DeformBinding>, // body panels: cage and weights (builder-meshgen.md §10)
}
```

- **Quantise on commit.** Lengths are rounded to 1 µm, angles to 1 µrad, before hashing, so a dragged handle does not
  create a new cache entry per mouse movement, and saved files reproduce the same keys.
- **One cache, shared.** Identical keys share one `PartBuild` (and one GPU mesh). The 72 wagons of the 100,000-part
  scene share almost every key, which is why its build memory does not scale with its part count
  ([`builder.md` §6](builder.md#6-monster-scenes-budgets-and-memory)).
- **Unique geometry** (body panels, glazing on a surface, routes) has keys too; it is simply less often shared.
- **Preview while dragging:** the builder asks for `lod = Preview` (LOD1 detail with fasteners as instances) during a
  drag and for LOD0 on release ([`builder-editor.md` §4](builder-editor.md#4-stretch-and-shape-handles)).
- **Invalidation:** a changed family file changes its content hash, so every dependent key misses naturally. Nothing
  is invalidated by time.

## 5. Mass, centre of mass and inertia from geometry

Plan 15.2 point 1: mass is the material and shape, never typed in, and vehicles reach their real masses with no
ballast.

- **Closed solids:** each material region's LOD0 solid is integrated exactly as a polyhedron by the divergence theorem
  (Mirtich 1996; Eberly 2002), in `f64`, about the region's bounding-box centre to avoid cancellation, then shifted
  with the parallel-axis theorem.
- **Analytic where exact:** generators that know their solid exactly (a tube, a box, a prism) report analytic mass
  properties, and the polyhedral result is used only to check them (`BLD-01`).
- **Curved solids:** the mass tessellation uses a chord tolerance of `min(0.05 mm, 0.1 % of the part's size)`, finer
  than any render LOD, so tessellation error stays below `0.05 %` of volume.
- **Thin shells** (panels, glazing, sheet parts) integrate the offset volume with Steiner's formula for parallel
  surfaces, `V = A t − t² ∫H dA + (t³/3) ∫K dA` (signs by offset direction; do Carmo 1976, §3-5), so a strongly
  curved thick panel weighs right.
- **Internals are real geometry.** The pistons, rods and crank the cutaway shows are generated solids and are weighed;
  cavities (water jackets, oil galleries) are modelled as voids where the design sheet says they matter. Each family's
  mass model is checked once against a real datasheet component of its kind (plan 15.2), to `±5 %` for dry mass
  (`BLD-03`); a family that misses gets a better geometric model, never a correction factor.
- **Fluids are not part mass.** Oil, coolant and fuel are network contents with their own mass (`machines-storage.md`
  slosh); a part declares its internal volumes so the network knows how much it holds.
- **Fasteners and generated details** are weighed by their parent interface: an M12 bolt set adds its real mass.

## 6. Validity: real limits

Every parameter has the range real parts have, and combinations are checked against real constraints (catalogue
"Real limits").

- **Global ranges come from one place.** `kn_physics::limits` (`SMALLEST_PART` 5 mm, density 1 to 22,600 kg/m³,
  `LARGEST_MASS_RATIO` 10,000; `decisions.md` §19) moves to a foundation crate `kn-limits` re-exported by
  `kn-physics` (technical choice T11), so the builder and every family read the same constants the core refuses with.
- **Every feature of every part is at least 5 mm** in its smallest dimension unless it is tagged `detail` (a thread,
  a crimp mark, a label), which is drawn but never becomes a body or collision piece.
- **Family constraints** are inequalities over derived values with a message key and a source: a mean piston speed
  limit, a minimum bend radius, a sheave's D/d, a rod's buckling length (Euler with the end conditions of its mount),
  a propeller's tip Mach number.
- **Mass ratio across moving joints.** When a family's moving element would break `LARGEST_MASS_RATIO` against what
  it is mounted on (a 10 g toggle on a 30 t cab), the element is simulated as an internal coordinate of its family (a
  one-degree-of-freedom state with its spring, detent and stop model), driven by the person through a damped drive, as
  `person.md` §9.1 risk 2 already decides. It is still drawn at its simulated position. This is a family-level choice
  declared in data (`internal_dof`), not a builder trick.
- **Handles stop at the limit and say why.** A drag that would cross a constraint is clamped by bisection on the
  dragged parameter (32 iterations, deterministic) to the boundary, and the cursor shows the message with its numbers:
  "Mean piston speed 26 m/s at 7,000 rpm: above the 25 m/s limit for this stroke."
- **Typed values outside the range** are refused with the same message; nothing is silently clamped.

## 7. How families cover their whole range: worked examples

### 7.1 A window or panel stretched to any outline (`glazing`, `panel_skin`, `plate`)

- **Parameters:** an outline (a closed curve on a body surface or a plane), the glass type (laminated, toughened,
  polycarbonate, acrylic, double glazing) and thickness from its series, tint, frit band width, mounting (bonded,
  gasket, channel), how it opens.
- **Geometry:** the outline trims the host surface ([`builder-body.md` §6](builder-body.md#6-panels-from-the-surface));
  the trimmed patch is offset by the glass thickness; edges get the real edge finish (arrised or C-ground); the frit is
  a material region bounded by a distance-to-edge field in the surface's parameter domain, so it is always its real
  width, at any size; the bond bead or gasket is a profile swept along the outline.
- **Limits:** toughened glass can be bent in one direction only above a minimum radius for its thickness; compound
  curvature needs laminated glass or polycarbonate *(check the glass makers' published bending limits on the design
  sheet)*. A window drawn too curved for its glass says so and offers the material that can.
- **Ports and behaviour:** `M-BOND` or `M-SEAL` along the outline; regulator clamp ports placed by rule on drop glass;
  shell mass by Steiner's formula; the damage shell (`damage-wear-impacts.md`, ECE R43 behaviour) and light
  transmission for the renderer from the same type and thickness; a heated option derives its element resistance from
  its printed area.

The same `outline_shell` generator serves panels, plates, gaskets, lamp lenses and decks; only the profile rules and
behaviour bindings differ.

### 7.2 Beams by section and length (`beam_rolled`, `tube_structural`, `girder_fabricated`)

- The rolled section snaps to its standard series (EN 10365) because rolled sections exist only in those sizes; a free
  cross-section is a `girder_fabricated` or `plate_bent` (catalogue `structure.md`).
- Length and end cuts are free (1 mm steps). Holes sit on the section's gauge lines with EN 1993-1-8 edge and pitch
  distances; a longer beam gets more holes at the same pitch.
- The generated profile includes root radii and flange taper; its integrated properties feed the flexible member in
  `kn-structure` (warping constant for open sections, so an I-beam is weak in torsion as real ones are).

### 7.3 An engine by bore, stroke, cylinders and layout (`engine_piston`)

The derivations, all in the family file, each with its source on the design sheet:

| Derived | Expression (simplified) | Source |
| --- | --- | --- |
| Swept volume | `V_s = (π/4) B² S z` | definition |
| Bore spacing | `s_b = k_s B`, `k_s` 1.15 to 1.30 by liner type | catalogue `engines.md` |
| Crank radius, rod length | `r = S/2`, `L = λ r`, rod ratio `λ` 3.0 to 4.0 | Heywood 2018, ch. 2 |
| Deck height | `r + L + h_c`, compression height `h_c ≈ 0.5–0.65 B` | Heywood 2018, ch. 2 |
| Clearance volume | `V_c = V_s / (z (r_c − 1))`, which sizes the piston bowl or chamber | definition |
| Block length | `n_bank s_b + front and rear allowances` (timing drive, rear main) | design sheet |
| Crank throw angles, firing order | standard patterns for common layouts; otherwise a search for even firing (720°/z) minimising first- and second-order unbalanced forces and moments | Taylor 1985, vol. 2, ch. 8 |
| Mean piston speed limit | `c_m = 2 S n ≤ c_max` (25 m/s sports, 8 to 12 m/s large diesels) | catalogue `engines.md` |
| Head bolts | count and size by bore (M10 to M24) at real pitch | design sheet |

Geometry is generated from these: the block and heads (cast surfaces with draft and parting lines), the crank with
throws at the derived angles and counterweights sized to the balance target, rods and pistons, the valvetrain for the
chosen layout, ports and flanges on each head. The behaviour binding hands `kn-engine` an `EngineSpec` built from the
same derived table: swept volume, compression ratio, bore (for Woschni's bore-scaled heat loss), the rotating and
reciprocating inertias integrated from the generated crank train, valve areas, and friction parameters scaled by
`machines-engines.md`'s rules. A 2-cylinder garden engine and the 38.8 L V12 are two points of one family.

### 7.4 A gearbox by ratios and ranges (`gearbox_layshaft`, `gearbox_compound`, `gearbox_powershift`)

The player dials ratios; the family generates gears with whole tooth counts at a real module and shows the achieved
ratio beside the asked one (catalogue `gearboxes.md`):
1. **Module and face width** from the input torque by a bending-strength sizing (Lewis form, then checked against ISO
   6336-3 tooth root stress and ISO 6336-2 pitting with the family's material), rounded up to the ISO 54 module series.
2. **Centre distance** common to every pair between the same two shafts; for helical pairs the helix angle `β` (15° to
   35°) is the free variable that lets an integer tooth sum fit it: `a = m_n (z₁ + z₂) / (2 cos β)`.
3. **Tooth counts:** for each ratio, enumerate tooth sums that fit `a` within the helix range, then pairs `(z₁, z₂)`
   with `z₁ ≥ z_min` (about 17 for a 20° pressure angle without profile shift, down to about 12 with positive shift;
   ISO 21771) minimising `|z₂/z₁ − i|`, preferring a hunting tooth (`gcd(z₁, z₂) = 1`) for even wear. Enumeration order
   is fixed, so the result is deterministic.
4. **The case** grows around the gears' widths and centres, with real wall thickness, ribs at pitch and bearing bosses
   sized to ISO 15 bearings from the shaft loads.
5. **Behaviour:** each mesh becomes a ratio coupling with its losses (`machines-drivetrain.md`); the synchronisers,
   clutch packs and range sections follow the family's mechanism. The cutaway draws the gears that were sized.

### 7.5 Lines: cables, hoses, tubes

A line's family fixes its cross-section from its standard (IEC 60228 conductor and insulation; SAE J517 or EN 853
construction; EN 10305-4 tube), so its outside diameter, minimum bend radius, mass per metre, burst pressure and
current capacity are derived, never typed. Its length is its route ([`builder-routing.md`](builder-routing.md)). Auto-
routing chooses the size from the load when the player has not ([`builder-routing.md` §10](builder-routing.md#10-sizing-from-the-load)).

### 7.6 A control (`push_button`)

Diameter snaps to the panel cut-out series (16, 22, 30 mm) or stretches within hand-sized limits on vehicle buttons
(at least 9 mm wide); travel, actuation force and detent come from human-engineering tables
([`builder-design-language.md` §10](builder-design-language.md#10-controls)); the legend is an icon from the shared
set; the contact block declares its `E-TERM` or `E-CONN` ports; the backlight is an emitter on its own circuit. The
plunger is an `internal_dof` (§6) whose position the renderer draws.

### 7.7 Gear pairs at any shaft angle (`gear_pair`)

The open `gear_pair` (catalogue `drivetrain.md`) takes any shaft angle, not only 0° and 90°, and must show true
involute meshing at its exact ratio at any speed (owner, 2026-12-11; plan 14.2):
- **Kinds:** spur and helical (parallel shafts); bevel at any shaft angle `Σ` (cone angles from
  `tan δ₁ = sin Σ / (z₂/z₁ + cos Σ)`, `δ₂ = Σ − δ₁`); crossed helical at any angle (`Σ = β₁ ± β₂`); worm (involute
  helicoid worms, ISO/TR 10828 type ZI); rack and pinion.
- **True tooth geometry:** involute profiles with their trochoidal root fillets for spur and helical gears; involute
  helicoids for crossed helicals and ZI worms; a spherical involute generated on each bevel gear's pitch cone (Tredgold's
  back-cone approximation is used only for LOD2 and below); profile shift where the tooth count needs it (Litvin and
  Fuentes 2004).
- **Exact ratio at any speed:** each gear is drawn at its body's simulated angle, and the solver holds the pair as a
  ratio coupling at true tooth phase (`decisions.md` §2, zero-error tooth phase projection), so the drawn teeth stay in
  mesh at 10 rpm and at 6,000 rpm and the ratio never drifts or slips. The mesh's phase offset (which tooth meets which
  at angle zero) is derived from the placement, so the drawn teeth sit in each other's spaces from the first frame.
- **Mounting:** the builder checks the shafts' placement against the pair's geometry: centre distance for parallel and
  crossed pairs, cone apexes meeting for bevels, with the mating tolerance of `M-GEAR` (`connections.md` §2.9), and
  refuses a pair whose shafts do not meet that geometry.

## 8. Presets, plain names and standard series

- **Standard series** are data tables in `kn-standards`, one file per standard, each row cited: IEC 60228 conductors,
  EN 10365 sections, ISO 261 threads, ISO 4038 brake tube, SAE J517 hose dimensions, ISO 3320 cylinder bores, ETRTO
  tyre sizes. A series is shared by every family that needs it.
- **Presets** are named parameter sets inside the family file: the standard ones ("IPE 200", "2SN DN 12") and the
  plain-name ones ("light beam", "truck battery", "log splitter valve") that map onto a standard preset with sensible
  values for the rest (catalogue "Two layers"). Presets are shortcuts, never separate parts.
- **Snap policy per parameter:** `Forced` (a rolled section, a tyre size: exists only in the series), `Offered`
  (snaps to the series within a capture distance, free between: a tube length, a window's corner radius) or `Free`.

## 9. Options, service inserts and generated details

- **Options** add features, ports or behaviour (a heated mirror, a spiral guard, a PTO aperture), each as a
  `FeatureDecl` group enabled by a boolean or choice parameter.
- **Service inserts** (pads, filter elements, bulbs, teeth) are sockets declared by the parent with the insert families
  they accept; the builder's part card lists them under Options (catalogue "Service inserts"). An insert's mass, wear
  state and behaviour are its own; its geometry is generated in the socket.
- **Generated details** (bolts, clips, grommets, weld beads, labels) are produced by interfaces and generators, never
  placed by hand; their state lives on the interface (`connections.md` §1).

## 10. Mirroring and chirality

A mirrored part is a new family instance, not a negative-scale transform (a negative scale inverts normals and
winding, and would mirror threads and text). Each family declares its `MirrorRule`:
- `Symmetric`: the part is its own mirror (a beam, a tube); the mirror is the same key at a mirrored transform with a
  proper rotation.
- `ChiralParam(param)`: the family has a handedness parameter that the mirror flips (`knuckle` left and right, a
  door's hinge side, a helical gear's hand when it must mesh with a mirrored partner).
- `Regenerate`: the outline or path is mirrored and the part regenerated (glazing, panels, routes).

Never mirrored: thread handedness (always right-hand unless the family says otherwise), fasteners, text and labels
(re-laid to read correctly), and connector keying. `BLD-06` checks these.

## 11. The family validator

Every family is checked across its whole parameter space before it enters the catalogue, on every change in CI and on
the whole catalogue at each phase gate (plan 18.4).

- **Sampling:** the default point; every preset; every parameter at its minimum and maximum with the others at
  default; a strength-2 covering array over each parameter's {min, mid, max} (every pair of extremes appears together:
  Colbourn 2004) — far fewer points than all `2^k` corners; and a scrambled Sobol sequence (Joe and Kuo 2008 direction
  numbers) of 200 points in CI and 2,000 at gates. Points the constraints refuse are expected to be refused, with a
  message; points they accept must pass everything below.
- **Checks per accepted point:**
  - meshes watertight and 2-manifold per solid, no self-intersections (exact predicates), consistent winding, no
    degenerate triangles, normals and tangents finite and unit, UVs finite with no flipped charts;
  - bevels and fillets never inverted (every offset curve keeps its orientation, [`builder-meshgen.md` §3](builder-meshgen.md#3-bevels-and-fillets-that-never-invert));
  - every LOD within its geometric error bound of LOD0, and every LOD watertight;
  - collision within tolerance of the drawn mesh ([`builder-meshgen.md` §9](builder-meshgen.md#9-collision-shapes));
  - mass positive, inertia positive-definite and satisfying the triangle inequality, density within `kn-limits`;
  - every port on its surface (within 0.01 mm), normal outward, rating present;
  - stretch rules: features repeat at their pitch (count changes, spacing does not), thicknesses unchanged by outline
    changes, fastener sizes from their standard;
  - design-language rules ([`builder-design-language.md` §2](builder-design-language.md#2-form-rules-by-manufacturing-process));
  - evaluation deterministic: the same `BuildKey` and byte-identical outputs on 1 and 10 threads.
- **Pairwise mating:** for each compatible interface pair across the catalogue, sampled ports mate with zero gap and
  zero overlap; every incompatible pair refuses with its reason (`connections.md` §8).
- **Physics stability:** each behaviour component is stepped for 10 s at 240 Hz at the family's extreme points on the
  lab rig its component defines (no NaN, energy bounded, conserving where it must).
- **Output:** a report per failure with the family, the exact parameter values as a paste-able string, and the check.
  Each failure is a bug (plan R19), fixed before the family's next change merges.

## 12. Edge cases

| Case | Behaviour |
| --- | --- |
| A count changes (4 to 5 cylinders) | Discontinuous regeneration is expected; handles that drive counts step, never interpolate; ports keep stable ids by role (`exhaust_flange[i]`), and connections to ports that no longer exist are listed for the player to re-make |
| A port moves when a parameter changes | Connections follow if the mate is still within tolerance after the partner re-snaps; otherwise the connection is marked broken with the reason, never silently dropped |
| Parameter exactly at a limit | Accepted (limits are inclusive); the validator samples the limit itself |
| A standard series lacks the asked size | `Forced` snap offers the nearest two; `Offered` snap allows the free value |
| Unit mismatch, cyclic derivation, unknown series key | Load error with file, line and column; the family does not load |
| NaN or infinity in an expression | Evaluation error naming the derivation; the part is not built and the builder shows why |
| Family file changed under an open vehicle | Its parts rebuild in the background with new keys; parts that now violate a constraint are flagged, not deleted |
| Mod family fails the validator at load | Refused with the report; vehicles that use it load with those parts shown as missing, named, and nothing else changed |

## 13. Validation cases

| ID | Case | Pass |
| --- | --- | --- |
| `BLD-01` | Mass properties of tube, box, prism and plate families against analytic formulas | mass `≤ 0.05 %`, inertia `≤ 0.1 %`, CoM `≤ 0.01 mm` |
| `BLD-02` | `beam_rolled` and `tube_structural` integrated section properties against EN 10365 and EN 10219 tables, every preset | `≤ 1 %` (`A`, `I_y`, `I_z`, `W_pl`), `≤ 3 %` (`I_t`) |
| `BLD-03` | Each Phase 2 family's dry mass at its datasheet preset against the real component on its design sheet | `±5 %` (Gate) |
| `BLD-04` | `gearbox_layshaft` ratio synthesis: achieved ratios, minimum teeth, centre distance, ISO 6336 margins at rated torque | every ratio within `1.5 %` of asked; `a` exact to 1 µm; safety factors `≥` family minimum |
| `BLD-05` | Family validator over all Phase 2 families (CI: changed families, 200 Sobol points; Gate: all, 2,000) | zero failures |
| `BLD-06` | Mirror rules: chirality flips, threads, text and keying unmirrored, mirrored mass properties exact | exact |
| `BLD-07` | `gear_pair` meshing: spur, helical, bevel at 30°, 90° and 135°, crossed helical at 60°, worm; drawn teeth at the solver's angles over 3 revolutions at 10 and 6,000 rpm | no tooth interpenetration over `0.01 m_n`; gap never over backlash `+ 0.02 m_n`; ratio exact (zero phase drift after 10⁶ revolutions) |

## 14. References

- Mirtich, B. "Fast and accurate computation of polyhedral mass properties." *Journal of Graphics Tools* 1(2), 1996.
- Eberly, D. "Polyhedral mass properties (revisited)." Geometric Tools, 2002.
- do Carmo, M. P. *Differential Geometry of Curves and Surfaces.* Prentice-Hall, 1976 (parallel surfaces, §3-5).
- Heywood, J. B. *Internal Combustion Engine Fundamentals*, 2nd ed. McGraw-Hill, 2018.
- Taylor, C. F. *The Internal-Combustion Engine in Theory and Practice*, vol. 2, rev. ed. MIT Press, 1985.
- ISO 54, ISO 6336-1/-2/-3, ISO 21771, ISO/TR 10828 (gears); ISO 15 (bearings); EN 10365, EN 10219, EN 1993-1-8
  (steel).
- Litvin, F. L., Fuentes, A. *Gear Geometry and Applied Theory*, 2nd ed. Cambridge University Press, 2004.
- Colbourn, C. J. "Combinatorial aspects of covering arrays." *Le Matematiche* 59, 2004.
- Joe, S., Kuo, F. Y. "Constructing Sobol sequences with better two-dimensional projections." *SIAM J. Sci. Comput.*
  30(5), 2008.
