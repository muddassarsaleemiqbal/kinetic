# Builder: generated meshes

Domain specification for the mesh generator that every family uses: the geometry kernel, sweeps, lofts, revolves,
bevels and fillets, booleans where they are safe, tessellation, automatic levels of detail, UVs and material layering,
seam-free and z-fight-free joins, collision shapes, damage cages, caching and instancing, and the cost model that lets
a 100,000-part vehicle build and render within budget. Part of the builder design; the master is
[`builder.md`](builder.md). Plan sections 6.3, 15.2 points 3 and 8, 16.4, 18.2, 18.4, 18.4a.

Crates: `kn-mesh` (foundation: mesh types, 2D toolkit, integrals, validation predicates) and `kn-meshgen` (the
generators). The renderer's side (GPU instancing, Hi-Z culling, dither cross-fade, `DeformCage` vertex deformation) is
[`rendering-materials-geometry.md`](rendering-materials-geometry.md) §3; this document produces what it consumes.

---

## 1. The kernel: analytic construction, not general CAD

**Choice (T2):** a lean kernel of our own in which each generator builds its solid directly from profiles and paths,
with every bevel, hole and opening made in two dimensions before it is lifted to three. There is no general B-rep
modeller and no runtime 3D boolean engine.

Why:
- general 3D booleans on floating-point meshes fail at coincident and near-coincident faces, which a parametric
  catalogue produces constantly (a plate on a beam, a hole on a fillet) — the robustness problem documented by
  Hoffmann (1989) and still the main failure source of mesh booleans;
- the permissively licensed CAD kernels in Rust are immature, and the mature ones are LGPL (forbidden by `deny.toml`);
- our parts are made the way real parts are made — rolled, extruded, bent, cast, machined, moulded — and each process
  has a natural constructive description (§2) that is robust by design.

### 1.1 Representations

```rust
/// A closed 2D region: outer loop and holes; edges are lines, circular arcs or cubic Béziers.
pub struct Region2 { pub outer: Loop2, pub holes: Vec<Loop2> }

/// A generated solid, closed and 2-manifold, one material region.
pub struct GenSolid {
    pub positions: Vec<[f64; 3]>,     // part-local metres, f64 during generation
    pub tris: Vec<[u32; 3]>,
    pub corners: Vec<CornerAttr>,     // per triangle corner: normal, uv, tangent sign, smoothing group
    pub tags: Vec<FaceTag>,           // per triangle: Contact, Detail, Visible, Cutaway, Port(id)
    pub region: MaterialRegion,       // material + finish + paint layer id
    pub exposure: Vec<[u8; 4]>,       // per vertex: convexity, cavity, up-facing, handling (§7.3)
}
```

- Generation runs in `f64` in the part's local frame; the GPU upload converts to `f32` relative to the part's origin
  (parts are at most tens of metres, so `f32` resolves well below 0.01 mm; the renderer's floating origin handles world
  scale, `rendering.md` §1.3).
- `kn-mesh` also carries a half-edge view built on demand for validation and for operations that need adjacency
  (weighted normals, exposure, simplification).

### 1.2 The 2D toolkit

All outline work happens on `Region2`: offsetting (inward and outward, with round, miter or chamfer joins), booleans
(union, difference, intersection) and arrangement, built on exact orientation and in-circle predicates (Shewchuk 1997;
`kn-geom` already provides them) and an integer-snapped intermediate grid of 1 nm for ties, the approach of Vatti
(1992) as made robust by integer coordinates. 2D booleans are robust where 3D ones are not, and that is where we put
all the hard cases.

## 2. The generators

Shared by every family; a family composes them in data ([`builder-families.md` §2](builder-families.md#2-data-layout)).

| Generator | Builds | Used by (examples) |
| --- | --- | --- |
| `profile_sweep` | A `Region2` swept along a path of lines, arcs and clothoids, with parallel-transport framing (Bishop 1975) so it never twists, mitred or coped ends | beams, tubes, extrusions, rails, seals, gaskets, bead and flange profiles, bumper beams |
| `outline_extrude` | A `Region2` extruded to a thickness, with per-edge edge treatments | plates, brackets, gussets, flanges, decks, counterweights |
| `outline_shell` | A trimmed surface patch offset to a thickness (both sides, real edges) | panels, glazing, lenses, shields, fairings |
| `bent_sheet` | Flat pattern plus bend lines; bends at inner radius `≥ t` (material-dependent) with the K-factor neutral axis, so the flat pattern is exact | press-brake parts, brackets, enclosures, ducts |
| `revolve` | A profile revolved about an axis, full or partial, with polar features | shafts, pulleys, wheels, flywheels, pistons, gauges, knobs, lamp reflectors |
| `loft` | A surface through ordered sections with tangent control, closed with caps | intake runners, transition ducts, horns, grips |
| `housing` | A cast or moulded box or cylinder with draft, fillets, bosses, ribs at pitch and a parting line | gearbox cases, pump bodies, connector housings, enclosures |
| `pattern` | Linear, circular, grid or along-path repetition of a feature at a real pitch, count derived from length | bolt patterns, fins, ribs, louvres, cells, slots, lamps in a bar |
| `fin_array` | Plate fins or pin fins on a core, with real fin pitch and thickness | radiators, coolers, finned cylinders, heat sinks |
| `involute_gear` | Spur and helical teeth by the involute construction with root fillet (trochoid), profile shift, helix; bevel teeth as spherical involutes at any shaft angle; crossed helical and ZI worm involute helicoids ([`builder-families.md` §7.7](builder-families.md#77-gear-pairs-at-any-shaft-angle-gear_pair)) | gearboxes, differentials, pumps, winches, open gear pairs |
| `helix_coil` | Coil springs with closed and ground ends, wire section | suspension and valve springs, tension springs |
| `thread_visual` | Thread crests as a `Detail`-tagged helical relief (never a separate body) | bolts, studs, fittings, filler caps |
| `bellows` | Convolutions along a path with real pitch and height | boots, gaiters, air springs, flexible exhaust sections |
| `knurl_grip` | Diamond or straight knurl, rubber grip ribs | knobs, levers, handles, steering-wheel grips |
| `fastener` | The one fastener set (`connections.md` §2.1) as instanced sub-meshes | every bolted interface |
| `weld_bead` | A rippled fillet profile swept along a weld path | every `M-WELD` |
| `route_tube` | Line geometry along a resolved route (cables, hoses, tubes, ducts) | [`builder-routing.md`](builder-routing.md) |
| `label` | An MSDF text or icon region on a surface (no geometry; a decal record) | layline prints, stencils, rating plates, legends |

Each generator emits feature tags (contact faces at ports, detail relief, cutaway sections), material regions,
analytic UVs and, where it knows them, analytic mass properties.

## 3. Bevels and fillets that never invert

Bevels are what make generated parts read as made things rather than boxes (plan 18.4a). They are built into the
profiles and outlines, never cut afterwards by a mesh operator:

- **Profile bevels:** a section's corners are filleted or chamfered in 2D before the sweep, by inward offset by `r`,
  outward offset by `r` (morphological opening), which rounds convex corners only, and the reverse for concave ones.
  The radius follows the process rule of [`builder-design-language.md` §2](builder-design-language.md#2-form-rules-by-manufacturing-process).
- **End and edge bevels:** the swept or extruded solid's end faces get a chamfer or round by sweeping a short inset
  ring (the profile offset inward by `r` over a length `r`), so the edge loop is real geometry with crisp highlights.
- **The clamp that prevents inversion:** a radius is limited to `0.45 ×` the smallest local feature width of the
  region it applies to (measured from the medial axis of the 2D region; Lee 1982). If the process rule asks for more,
  the radius is reduced, never allowed to overlap. The validator checks that every offset loop keeps its orientation
  and does not self-intersect (`BLD-13`).
- **Small parts:** below about 5 mm features, bevels drop to the minimum the process allows, and below the detail
  threshold the edge is represented by normal smoothing only (§7.2).

## 4. Booleans where safe

- **Holes, slots and openings** are 2D differences on the host's outline or surface domain before extrusion or offset:
  a plate's bolt holes, a panel's window opening, a bracket's lightening holes. They cannot fail at coincident faces
  because nothing is coincident in 2D after the predicate-exact arrangement.
- **Drilled holes into a solid** (a tapped hole in a casting) are inserted as cylinder loops on the face domain where
  the hole enters, with a blind or through end generated by the hole feature itself; the host face is re-triangulated
  in its 2D domain (constrained Delaunay with exact predicates).
- **Feature unions** (a boss on a housing, a rib on a wall) are built as attached solids whose contact faces are tagged
  `Contact` and culled (§8), not merged; the mass integration subtracts the contact overlap exactly because attached
  features are generated to touch, not to overlap.
- **General 3D CSG** is used only offline, in the validator's interference checks, never to make a part.

## 5. Tessellation

- **Curved edges** are divided by a chord-error tolerance and an angle tolerance per LOD: LOD0 `0.1 mm` or `5°`, LOD1
  `0.5 mm` or `12°`, LOD2 `2 mm` or `25°`, LOD3 silhouette only. Arc segment counts are rounded to multiples of 4 so
  mirrored and rotated copies line up.
- **Shared boundaries never crack:** where two faces of one solid meet along a curve (a fillet meeting a flat), both
  take the same edge sampling from the curve, decided once per edge.
- **Surface patches** (panels, glazing) are tessellated adaptively by curvature in the patch's parameter domain against
  the same tolerances, with the boundary sampled first and shared with neighbouring panels' flanges and seals
  ([`builder-body.md` §6](builder-body.md#6-panels-from-the-surface)).
- **Triangles are well shaped:** minimum angle 15° in 2D triangulations (Shewchuk's refinement), long thin triangles
  only along sweeps where they follow the path.

## 6. Automatic levels of detail

Two mechanisms, chosen per family by its `LodRules`:

1. **Generator-native LODs (default).** The generator re-runs with the LOD's tolerances and detail tier: fewer
   segments, bevels collapsed into normals beyond LOD1, `Detail` relief dropped, small features (below the tier's
   screen-size threshold at the LOD's switch distance) dropped, fasteners replaced by their LOD1 instance and then by
   nothing. This keeps silhouettes exact and watertight at every level, which simplification cannot guarantee.
2. **Simplification** by quadric error metrics (Garland and Heckbert 1997) with boundary, material-region and hard-edge
   preservation, used for merged chunks and free-form panels, as `rendering-materials-geometry.md` §3.1 specifies.

- **Detail tiers** follow the design language's rule that small details stay "at every detail level a player can see
  them" (plan 18.4a): a detail is kept in a LOD while it covers at least 1.5 pixels at that LOD's nearest distance at
  1080p (the tier's distance band comes from `rendering-materials-geometry.md`; fasteners: real heads within 6 m).
- **Switch distances** are computed from the LOD's geometric error projected to under 0.5 pixel at the switch
  distance, so a switch is invisible before the renderer's dither cross-fade even starts.
- **Every LOD is checked** by the validator: watertight, within its error bound of LOD0 (Hausdorff distance sampled),
  same material regions, same port positions.

## 7. UVs and material layering

### 7.1 UVs

- **Metric UVs everywhere:** one UV unit is one metre on the part's surface, so texel density is uniform across the
  whole catalogue and a 2 m beam and a 20 m beam use the same material at the same scale.
- **Sweeps:** `u` = arc length along the path, `v` = arc length around the profile, seam on a back-facing or concave
  edge chosen by the generator.
- **Extrusions and plates:** planar projection per face group, with box-mapping at the edges; bevels take the face's
  mapping continued across.
- **Revolves:** `u` = angle × radius, `v` = profile length.
- **Panels and glazing:** the surface's parameterisation, conformal by least squares (Lévy et al. 2002) per panel, so
  decals and paint masks do not stretch.
- **Castings and rough surfaces** use triplanar material sampling in the shader and ignore UVs; the `housing`
  generator marks them so.

### 7.2 Normals

Face-area-weighted vertex normals within each smoothing group (`rendering-materials-geometry.md` §2.1) and hard edges
at bevel boundaries, so flat faces stay optically flat and bevels carry the highlight. At LODs where a bevel is
collapsed, its smoothing is folded into the adjacent normals so the edge still catches light.

### 7.3 Material layering attributes

Each vertex carries four 8-bit exposure values computed at generation from the generator's own knowledge (not baked
images):
- **convexity** (from the dihedral angle at bevels and edges): where paint chips and metal polishes;
- **cavity** (from concave corners and a short-range occlusion estimate): where dirt and grease collect;
- **up-facing** (normal against the part's mounted "up", updated when the part is placed): where dust and snow settle;
- **handling** (from the family's grip affordances): where hands and boots wear the finish (pedal pads, handles,
  step treads).

The layered material (`rendering-materials-geometry.md` §1.2) combines these with the part's live wear, corrosion and
dirt state (`PartSurfaceState`), so wear appears where it would really appear, driven by the part's own state.

## 8. Joins without seams or z-fighting

Where parts meet, the first game showed gaps, overlaps and flickering. Here:
- **Mating ports put faces exactly together.** Two mated ports share a frame to the mating tolerance (0.1 mm,
  `connections.md` §1); the faces that touch are tagged `Contact` by their generators.
- **Contact faces are culled** when the rigid group's render chunk is merged off-thread: a `Contact` face is dropped
  if its mate covers it (tested in the port's 2D frame with the exact toolkit); partially covered faces are clipped in
  2D. This removes coplanar overlapping geometry, which is what z-fights, and saves triangles.
- **Visible coplanar neighbours do not overlap.** Flush parts side by side (two plates in a deck) touch at an edge;
  each has its real edge bevel, so a real seam line is drawn, as on a real machine.
- **Designed nesting** (a hose over a spigot, a gasket between flanges, a seal on a pinch weld) is generated with the
  real clearance or compression: the outer part's inner surface is inside the outer part and hidden, never coplanar.
- **Overlap is refused.** The builder refuses two parts interpenetrating by more than 0.05 mm unless they are mated at
  a port that declares nesting ([`builder-editor.md` §5](builder-editor.md#5-interference-and-attachment)).
- **Labels and markings** are decal records sampled in the material, never coplanar quads.
- **Depth precision:** the renderer's reversed-Z depth with the floating origin (`rendering.md` §1.3) leaves a
  0.05 mm separation resolvable at cab distances; the validator's z-fight check (`BLD-16`) renders each mated pair
  type at three distances and counts flicker with the glitch detector of `rendering.md` §3.6.

## 9. Collision shapes

Plan 15.2 point 3: what you see is what collides, within a stated tolerance.

- **Convex by construction.** Generators emit collision pieces with the geometry: an I-beam is three boxes (two flanges
  and a web, with the root radii covered); a tube is a 12- to 24-sided prism ring of convex segments; a housing is its
  main convex hull minus nothing (bosses become pieces); a revolve is its profile's convex parts revolved as cones and
  cylinders.
- **Free-form parts** (panels, lofts) are split into convex pieces: thin shells as one convex slab per tessellation
  cell cluster (16 to 64 per panel, sharing the `DeformCage`'s cells so they co-deform, `damage-wear-impacts.md`);
  lofts by approximate convex decomposition (parry's V-HACD implementation) at a fixed resolution, deterministic.
- **Tolerance:** pieces lie outside the drawn surface by at most `max(2 mm, 1 %` of the part's smallest dimension`)` and
  inside it by at most `1 mm`; the validator measures both by sampling (`BLD-15`).
- **Details do not collide:** `Detail` features (threads, crimp marks, labels) and generated details smaller than the
  tolerance are covered by their parent's pieces.
- **Lines** (cables, hoses) collide as capsule chains only for routing, damage pinches and rope contact; within a rigid
  group they do not add solver contacts.
- **Rigid groups** carry the union of their parts' pieces in one bounding-volume hierarchy (`kn-geom` over parry).

## 10. Damage cages

For each `outline_shell` panel the generator also produces its `DeformCage` binding (`damage-wear-impacts.md` §4):
32 to 192 cage vertices placed by farthest-point sampling over the panel (deterministic seeds by part id), and per
render vertex the enclosing cage triangle and barycentric weights. The binding is part of the `PartBuild`, so a panel
is ready to dent the moment it is built, and the GPU path in `rendering-materials-geometry.md` §3.4 reads it as is.

## 11. Caching, instancing and chunks

- **The build cache** is keyed by `BuildKey` (family content hash, quantised parameters, LOD;
  [`builder-families.md` §4](builder-families.md#4-evaluation-and-caching)). Identical parts share one CPU entry and
  one GPU mesh. LRU eviction under a cap (§12); evicted entries rebuild on demand, deterministically.
- **Instancing:** a placed part is an instance record (transform, `BuildKey`, `PartSurfaceState` index, rigid group).
  Fasteners and clips are instances of the fastener set's sub-meshes; lines are segment instances in one buffer
  ([`builder-routing.md` §13](builder-routing.md#13-performance)).
- **Chunk merging:** within a rigid group, non-moving parts that share a material class are merged off-thread into
  chunks of at most 4,096 triangles, carrying a per-vertex part index so per-part wear and highlighting still work
  (`rendering-materials-geometry.md` §3.2). A chunk is rebuilt when one of its parts changes; the old chunk is drawn
  until the new one is ready, so an edit never hitches.
- **Moving parts** (shafts, gears, pistons, rods, doors, levers) are separate instances bound to their solver body or
  internal coordinate, drawn at the solver's own pose (plan 14.1).
- **Upload** goes through the renderer's staging ring with a per-frame byte cap, so loading a 100,000-part vehicle
  streams over a few seconds without a long frame.

## 12. Cost model for a 100,000-part vehicle

The scene is `lod.md` L2's road train (100,080 parts, 360 rigid groups, 12,800 cables, 8,500 hoses). Most of its parts
repeat; that is the normal shape of big builds (wagons, lattice panels, cells, fasteners), and the cost model leans
on it.

| Quantity | Estimate | Basis |
| --- | --- | --- |
| Unique build keys | about 2,500 | repeated wagons and lattice members; body panels unique per wagon type |
| Generation, cold cache | about 2,500 keys × 4 LODs × ~1.5 ms ≈ 15 s CPU → **≤ 6 s wall** on 3 workers | sweep and extrude generators measured at 0.2 to 1 ms per LOD0 part in the prototype target; engines and gearboxes 5 to 20 ms |
| Generation, warm cache | keys loaded from the on-disk cache: **≤ 1.2 s wall** | binary mesh pages, memory-mapped reads in the asset task pool |
| CPU mesh cache | ~2,500 × ~3,000 tris (LOD0) × 1.6 (LODs) × ~48 B ≈ **≤ 600 MB**, capped at 512 MB with eviction of LOD0 for distant parts | |
| GPU geometry | inside `rendering.md` §3.5's 0.48 GB geometry pool | positions as `f32`, normals and tangents packed |
| Instance records | 100,080 × 64 B ≈ 6.4 MB | |
| Chunks | 120 to 350 draws after culling (`rendering-materials-geometry.md` §3.2) | |
| Collision pieces | ~1.2 M pieces across 360 group BVHs ≈ 110 MB | 12 pieces per part on average |
| Line segments | ~900,000 instances × 32 B ≈ 29 MB | [`builder-routing.md` §13](builder-routing.md#13-performance) |

The scaling tiers (2×, 4×, 8× the train) add parts, not keys: build memory grows with instance and collision records,
about 120 MB per 1×, and generation time stays nearly flat after the first tier.

## 13. Determinism

Geometry feeds mass and collision, so it is simulation input and must be bit-identical everywhere:
- `libm` for every transcendental (`kn_math::det`), deterministic `min`/`max`, no fused multiply-add assumptions (Rust
  does not contract `a * b + c`), no `HashMap` iteration, no wall-clock time;
- parallel generation writes each key's output separately; merges (chunks, BVHs) sort by stable part id;
- random choices (cage sample seeds, decomposition seeds) come from a counter-based hash of `(BuildKey, purpose)`;
- the on-disk cache stores the `BuildKey` and a hash of the output; a mismatch on read is a bug report, and the entry
  is regenerated.

## 14. Edge cases

| Case | Behaviour |
| --- | --- |
| A profile whose bevel would exceed half a feature | Radius clamped by the medial-axis rule (§3); validator confirms orientation |
| A hole too close to an edge | Refused by the family constraint (EN 1993-1-8 edge distance) before generation |
| An outline that self-intersects | Refused by the outline tool with the crossing point highlighted; never generated |
| Two mated parts whose contact faces only partly overlap | Each is clipped in the port frame; the rest stays visible |
| A part smaller than the detail threshold at LOD2 | Dropped from LOD2 by rule, kept in LOD0 and LOD1 |
| Generation exceeds its per-key time budget (pathological parameters) | Abandoned after 250 ms, reported as a validator bug with the parameters; the part shows its LOD3 proxy |
| Cache file from another build | Ignored by its build stamp and rebuilt; never trusted |

## 15. Validation cases

| ID | Case | Pass |
| --- | --- | --- |
| `BLD-13` | Bevels never invert: every generator at the corners of its argument space | zero orientation flips or self-intersections |
| `BLD-14` | LOD chain: every family's LODs watertight, within error bound, ports unchanged | zero failures |
| `BLD-15` | Collision tolerance against the drawn mesh, all Phase 2 families | outside `≤ max(2 mm, 1 %)`, inside `≤ 1 mm` |
| `BLD-16` | Joins: every compatible mated pair type rendered at 0.5, 2 and 10 m; contact faces culled | zero flicker events; zero visible coplanar overlap |
| `BLD-17` | Generation determinism: the Phase 2 catalogue's default points on 1 and 10 threads | byte-identical outputs and hashes |

## 16. References

- Hoffmann, C. M. *Geometric and Solid Modeling.* Morgan Kaufmann, 1989.
- Shewchuk, J. R. "Adaptive precision floating-point arithmetic and fast robust geometric predicates." *Discrete &
  Computational Geometry* 18, 1997; "Delaunay refinement algorithms for triangular mesh generation." *Computational
  Geometry* 22, 2002.
- Vatti, B. R. "A generic solution to polygon clipping." *Communications of the ACM* 35(7), 1992.
- Lee, D. T. "Medial axis transformation of a planar shape." *IEEE TPAMI* 4(4), 1982.
- Bishop, R. L. "There is more than one way to frame a curve." *American Mathematical Monthly* 82(3), 1975.
- Garland, M., Heckbert, P. S. "Surface simplification using quadric error metrics." SIGGRAPH 1997.
- Lévy, B., Petitjean, S., Ray, N., Maillot, J. "Least squares conformal maps for automatic texture atlas generation."
  SIGGRAPH 2002.
- Mamou, K., Ghorbel, F. "A simple and efficient approach for 3D mesh approximate convex decomposition." ICIP 2009
  (V-HACD).
- Litvin, F. L., Fuentes, A. *Gear Geometry and Applied Theory*, 2nd ed. Cambridge University Press, 2004 (involute and
  trochoid construction).
- Chlumský, V. "Shape decomposition for multi-channel distance fields." Master's thesis, Czech Technical University,
  2015 (MSDF labels).
