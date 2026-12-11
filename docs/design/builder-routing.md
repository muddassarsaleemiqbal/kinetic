# Builder: routing cables, hoses, pipes and ducts

Domain specification for how lines are routed in the builder: automatically with full manual control, at real bend
radii, around geometry, bundled into looms, held by supports placed at real spacing, sized from their load, hidden
where the player wants, and shaped by their own stiffness and weight. Part of the builder design; the master is
[`builder.md`](builder.md). Plan sections 6.2, 12.2, 14.3, 17.1a, 18.4a; catalogue `electrical.md` (routing families),
`fluids.md`, `connections.md` §3 to §4 and §8.

Crate: `kn-route` (headless, group `build`). The look of lines up close is in
[`builder-design-language.md` §7 to §9](builder-design-language.md#7-cables-and-harnesses-close-up); their meshes are
`route_tube` instances ([`builder-meshgen.md` §2](builder-meshgen.md#2-the-generators)).

---

## 1. What is routed

| Line | Families | Shape rule |
| --- | --- | --- |
| Electrical cable, signal wire, bus pair, coax | `cable` with `cable_terminal`, `connector`, `connector_power` | Flexible; bundled into looms; minimum bend radius 4 to 10 × diameter by type |
| Loom | `harness_covering` around its member cables | The bundle's centreline; branches at breakouts |
| Hose | `hose` (hydraulic, fuel, coolant, brake, air brake, refrigerant, charge air, water) | Flexible, never twisted, minimum bend radius from its class |
| Rigid tube | `tube` (hydraulic tube, brake pipe, fuel line, air brake tube, refrigerant, workshop air) | Straight runs and bends at the bender's radius, as a pipe bender makes them |
| Duct | `duct` (intake, charge air, cabin air) | Large-radius bends, lofted transitions, flexible sections |
| Exhaust | exhaust pipe families with flanges, flex sections, hangers | Mandrel bends, hangers on isolators, heat shields |
| Control cable | `control_cable` (Bowden cables, push-pull cables) | Flexible with a minimum radius set by its friction and travel loss |

Ropes are reeved through sheaves by the lifting families and simulated by the rope solver; the builder's reeving tool
uses the same path picking but none of the routing below.

## 2. The route record

```rust
pub struct RouteDef {
    pub part: PartId,                 // the line is a part like any other
    pub family: FamilyRef,            // its class and size (builder-families.md §7.5)
    pub ends: [EndRef; 2],            // ports it connects (or a breakout on a loom)
    pub via: Vec<Waypoint>,           // player-fixed points, each with optional tangent and "side" hint
    pub mode: RouteMode,              // Auto, Guided or Manual (§12)
    pub loom: Option<LoomId>,         // bundle membership
    pub hidden: bool,                 // §11
    pub resolved: ResolvedPath,       // stored in the file so loading never re-routes
}

pub struct ResolvedPath {
    pub segments: Vec<Seg>,           // Line, Arc (bend), Clothoid, Cubic; G1 or G2 continuous
    pub frames_twist: f64,            // total material twist end to end (rad), from end clockings
    pub supports: Vec<SupportRef>,    // generated clips, clamps, grommets with arc-length positions
    pub flex_spans: Vec<FlexSpan>,    // spans whose supports are on different moving bodies (§6.3)
    pub length: Meters,               // the line's real length, which the networks use
}
```

The resolved path is stored, not recomputed on load (T8), so a save opens exactly as it was saved even after the
routing heuristics improve; re-routing is an explicit action.

## 3. Free space

Routing needs to know where a line may go.
- **A sparse voxel octree per rigid group** (Laine and Karras 2010), built from the group's collision pieces inflated by
  the line's radius plus a clearance (3 mm for cables, 5 mm for hoses), refined adaptively: 40 mm cells in open bays,
  down to 5 mm near ports, supports and narrow passages. Cross-group routes stitch the groups' trees at the joint.
- **A distance field** on the octree's leaves (fast sweeping, Zhao 2005) gives each cell its clearance to structure, used
  for clearance checks and for the "hug" preference (lines run along structure, as on real machines, not across open
  space).
- **Panels are solid** except at their openings and grommet holes; a route crosses a panel only through one (§7).
- **Keep-out and cost zones,** each derived from geometry and part data, not painted by hand:
  - **heat:** surfaces whose part declares a service temperature above the line's insulation or hose class get a
    clearance (insulation class and temperature from ISO 6722-1 for cables, the class's range for hoses; distances by
    SAE J1292 practice *(check the clause on the design sheet)*); closer routing requires a heat sleeve option;
  - **motion:** the swept volumes of moving parts over their whole range — wheels through steering lock and suspension
    travel, shafts, fans, belts, linkages, booms — computed by sampling each joint's range (§6.3);
  - **sharp edges:** sheared edges without a seal profile are a cost and a chafe warning;
  - **service access:** volumes in front of filters, dipsticks, fillers, drains and connectors that must stay clear;
  - **splash and crush:** low zones under the frame for unsealed connectors, and crush zones (bumper beams, crash
    boxes) for high-voltage cables, which real practice keeps out of them.

## 4. Automatic routing

### 4.1 One line

- **Search:** lazy Theta* (Nash, Koenig and Tovey 2010), an any-angle A* on the octree's leaf adjacency, so paths are
  not staircased. The heuristic is Euclidean distance (admissible). Ties break by Morton code, so the result is
  deterministic.
- **Cost per unit length:** `1 + w_hug · f(clearance) + w_heat + w_zone`, where `f` is lowest at the preferred stand-off
  from structure (the line's radius plus 5 to 15 mm) and rises in open space and at the clearance limit; plus a turn
  penalty per direction change; minus a bundling discount on cells already carrying a compatible loom (§4.2), so lines
  converge into looms on their own.
- **Ends:** each end leaves its port along the port's normal for the straight length its fitting or connector needs
  (§9), then the search starts.

### 4.2 Harnesses: trunks first

Routing 12,800 cables one by one would produce spaghetti. Real harnesses are designed as a tree of trunks and
branches, and so are ours:
1. **Zones:** ports are clustered by place (engine bay, dash, each lamp cluster, the battery box) with a deterministic
   single-linkage clustering at a 300 mm distance.
2. **Trunk tree:** the zones are joined by an approximate rectilinear Steiner tree built from the minimum spanning tree
   of zone centres with each edge routed by §4.1 and merged where routes run within 30 mm of each other (Hwang,
   Richards and Winter 1992 for the approximation's bounds).
3. **Branches:** each cable routes from its port to the nearest allowed trunk node, rides the trunk, and leaves at the
   node nearest its other end. Its resolved path is its real length along that way.
4. **Separation rules,** from real practice: high-voltage class B cables (orange) run in their own conduit and never in
   a class A loom (ISO 6469-3 practice); bus pairs and sensor signals keep a distance from high-current cables or run
   screened; hydraulic and fuel lines never share a clamp with electrical looms.

Hoses and tubes are not loomed, but parallel lines are grouped into twin and multiple clamps (DIN 3015) where they run
together, which the bundling discount produces naturally.

## 5. Smoothing to a real bend radius

The search returns a polyline; a real line is a smooth curve that respects its minimum bend radius.

- **Flexible lines** (cables, hoses, control cables): each corner is replaced by a clothoid–arc–clothoid transition
  whose arc radius is at least the line's minimum bend radius (Walton and Meek 2005 for G2 clothoid fitting), giving a
  G2 curve with no kinks. If the corridor cannot hold the transition, the builder says so with the numbers ("needs a
  60 mm bend radius; the space here allows 35 mm") and offers what a mechanic would do: a smaller or more flexible
  line, an elbow fitting (a real part), or a different way round.
- **Rigid tubes:** straight runs and constant-radius bends at the centreline radius of the bender's die for that tube
  (at least 2 to 3 × the outside diameter for steel; `fluids.md`), each bend in one plane, with a minimum straight
  between bends for the bender's grip and a straight length at each end for the nut and ferrule. The result is
  expressed as a bend table (length, rotation, angle per bend), which the engineering layer exports for the shop
  ([`builder.md` §5](builder.md#5-saves-sharing-and-mods)).
- **Ducts:** large-radius bends from the duct's rule, lofted section changes, and flexible bellows sections where the
  path crosses a joint.
- **Exhausts:** mandrel bends at about 1.5 × the pipe diameter or more, a flexible decoupler next to an engine on mounts,
  and hangers on rubber isolators placed by the span rule of §7.

## 6. The shape: stiffness, weight and twist

Plan 14.3: "a cable sags by its weight". A line's drawn shape between supports is its static equilibrium, computed from
its real properties, never drawn by hand or animated.

### 6.1 Discrete elastic rods

Each span between two supports is a discrete elastic rod (Bergou et al. 2008): 8 to 32 nodes by span length, bending
stiffness `EI` and torsional stiffness `GJ` from the line's construction (conductor class and insulation; hose
reinforcement and cover; tube material and wall), weight per metre from its generated cross-section and contents,
clamped at both supports with their tangents. Equilibrium is found by Newton's method on the rod's energy with a
backtracking line search, warm-started from the smoothed path, with the free-space distance field as a one-sided
constraint so the line rests on structure instead of passing through it. A heavy flexible cable hangs as a catenary; a
stiff tube barely deflects; both by their numbers (`BLD-20`).

### 6.2 No twist

Frames are carried along the line by parallel transport (Bishop 1975), so the material frame of a hose is twist-free
unless its end fittings demand twist. The builder computes the twist the two end clockings impose; a hydraulic hose
asked to twist beyond a small angle is flagged, because a twisted hose fails early (SAE J1273), and the builder offers
to re-clock a fitting or fit a swivel.

### 6.3 Lines across moving joints: flex spans

A span whose supports are on different moving bodies (a hose to a cylinder, a harness across a cab tilt hinge, hoses
along a boom) is a flex span:
- **Range-of-motion check at build time:** the joint (or joints) between its supports is sampled over its full range
  (each degree of freedom at its limits and midpoint, combined by a strength-2 covering array) and the rod's
  equilibrium solved at each pose. The check fails if the line exceeds its length (it would pull its fittings), bends
  tighter than its minimum radius, touches a moving swept volume, or hangs into a hazard. The builder shows the worst
  pose and suggests more length, a different support or a cable carrier (`cable_carrier`).
- **Runtime shape:** the equilibrium shapes at the sampled poses are stored with the span; during play the span's shape
  is interpolated from the nearest samples in pose space (Lewis, Cordner and Fong 2000), about 1 µs a span, and updated
  only when its end poses change by more than 0.5 mm or 0.2°. It is drawn at the joint's simulated pose (plan 14.1).
- **Physics stays real where it matters:** the line's length, contents and ratings are network values; its stiffness
  does not push on the bodies (negligible against the machine) except through the damage system, which treats an
  over-stretched flex span as a pulled fitting (`damage-wear-impacts.md` secondary failures).

### 6.4 Under pressure

A hydraulic hose changes length under pressure (SAE J517 allows about −4 % to +2 %); routes therefore keep a little
slack in every span between fittings, and the builder flags a taut hose. The flow view's stiffening cue (plan 14.3)
comes from the network's pressure.

## 7. Supports placed at real spacing

- **Candidates:** points along the resolved path within reach (a stand-off of at most 30 mm) of a mountable surface:
  frames, brackets, members and panels at least 0.7 mm thick, each declaring which support fixings it accepts (bolt
  hole, weld stud, edge, push-in hole).
- **Spacing rules per line type:** vehicle harnesses 150 to 300 mm (catalogue `route_support`); hydraulic tube by
  outside diameter per DIN 3015 practice; brake pipe and fuel line by their makers' practice *(check: spacing tables on
  the design sheets)*; hoses where they would rub and on long free runs; exhausts at hangers by span and mass.
- **Mandatory supports:** within 100 to 150 mm of each connector for strain relief, on each side of a grommet, and at
  each end of a flex span.
- **Placement** is a dynamic programme over the candidates along the arc length, minimising the support count subject
  to the maximum spacing and the mandatory points; ties break by arc length. Where no candidate exists over a gap, the
  builder generates a stand-off `bracket` from the nearest structure (a real part with its own fixings), or reports the
  gap if there is no structure to bracket from.
- **Fixings are real:** a P-clamp needs a hole; the support adds the hole to its host as an interface, so the host's
  fatigue detail category sees it (`damage-wear-structure.md`).
- **Through panels:** a route crossing a panel uses an existing opening with a grommet, or adds a grommet hole where the
  panel allows one; a cable through a bare hole is the fault the catalogue describes (a missing grommet cuts a cable).

## 8. Looms

- **Bundle size:** the loom's diameter is `D = √(Σ dᵢ² / φ)` with a packing fraction `φ ≈ 0.78` for random dense packing
  of unequal circles, and exact circle-packing radii for seven cables or fewer; conduit snaps up to the next nominal
  width.
- **Coverings:** tape wrapped half-lap at its real pitch, braided sleeve, or corrugated conduit, chosen by zone
  (abrasion, heat, appearance) with the player's override (`harness_covering`).
- **Branches:** breakouts at real positions along the trunk, with Y-transitions taped to a cone, and labels (circuit
  flags in the shared typeface) near connectors.
- **Physics from the bundle:** membership sets each cable's grouping factor for heating (IEC 60364-5-52 grouping
  tables), so a fat loom really runs its cables hotter (`electrical.md`, `harness_covering`); the covering adds mass and
  abrasion protection.
- **Drawn as a bundle:** a loom is drawn as its covering; its cores are drawn at breakouts, in cutaway and in the flow
  view, where each core carries its own pulses.

## 9. Ends

- **Cables:** a crimped terminal with heat-shrink or a boot, or a connector cavity; a backshell and strain relief at
  multi-pin connectors; a service loop of extra length at connectors that must come off; a drip loop below any
  connector whose entry faces up, so water runs off instead of in.
- **Hoses:** the crimped ferrule's straight length, then a straight run before the first bend (SAE J1273: never bend at
  the fitting); a 45° or 90° elbow fitting chosen automatically when the space is too tight, as a real part.
- **Tubes:** the nut, ferrule or flare length straight, then the first bend.
- **Every end mates through its port** (`connections.md` §7); a line never ends in mid-air.

## 10. Sizing from the load

Auto-routed lines size themselves (plan 24, catalogue "Two layers"); a hand-routed line takes the size the player picks,
with its consequences.

- **Cables** (IEC 60364-5-52 and IEC 60364-4-43):
  - the design current `I_b` from the connected device's rated current and duty;
  - the installation method, ambient temperature (from the zone: engine bay, cab, outside) and grouping (from the loom)
    give the correction factors;
  - the smallest IEC 60228 size with `I_z ≥ I_b / (k_θ k_g)` and a voltage drop within its limit at the conductor's
    operating temperature (installations: Annex G limits; vehicles: the family's limit, 3 % for lighting and 5 % for
    other loads by default);
  - the protective device with `I_b ≤ I_n ≤ I_z` and `I₂ ≤ 1.45 I_z`, and the short-circuit check `k²S² ≥ I²t`;
  - vehicle fuses from ISO 8820 ratings.
- **Hoses:** the bore from the flow `Q` and a recommended velocity by duty (suction, return and pressure lines; the
  velocity table and its source on the `hose` design sheet, *check against ISO 4413 guidance*), `d = √(4Q / (πv))`, up
  to the next dash size; the pressure class at or above the setting of the relief valve upstream (found by walking the
  hydraulic network to it), with its transients; fluid and temperature compatibility from the class.
- **Tubes:** the outside diameter as for hoses, the wall from the working pressure by Barlow's formula with the safety
  factor of ISO 10763 *(check)*, snapped to the EN 10305-4 series.
- **Air lines:** by flow and allowed pressure drop; **exhausts and ducts:** by gas velocity.

In the game layer the player sees "sized for the winch"; in the engineering layer, `I_b`, `I_z`, the factors, the volt
drop and the device curve ([`builder-editor.md` §9](builder-editor.md#9-the-catalogue-browser-and-the-part-card)).

## 11. Hidden harnesses

The ready-builts are wired and plumbed for real with hidden harnesses, and players can do the same.
- **Hidden is a routing preference and a visibility flag, never a shortcut.** A hidden route prefers concealed space:
  cells not visible from a ring of exterior and cab viewpoints get a cost discount (visibility sampled once per
  free-space build), so the router finds the inside of members, the space behind trim and under floors.
- It is still placed, still has its real length, supports and grommets, still heats, drops voltage and bursts
  (`connections.md` §1: hidden routing keeps the physics).
- It is drawn when its covering is removed, in X-ray, in the flow view and in the diagnostics view.
- It never passes through a part. If no concealed way exists, the route stays visible and the builder says where it
  shows.

## 12. Manual control

- **Modes:** `Auto` (pick two ports; everything else is chosen), `Guided` (drag waypoints; the route re-solves through
  them), `Manual` (draw the path; bend radius and clearance are enforced live, violations shown red with the number).
- **Edits:** move, add or remove a support; pin a span; choose which side of an obstacle; set the covering and the
  colour; merge into a loom or split out; change the size; re-clock a fitting; tidy (re-bundle a region).
- **Every choice is overridable** and every override is kept in the file; a re-route keeps pinned spans and waypoints.
- **Live feedback:** a single line re-routes within 50 ms of a drag; the old route is drawn until the new one is ready.

## 13. Performance

Target: the 100,000-part vehicle's 12,800 cables and 8,500 hoses (plan 17.1a).

| Step | Cost per line | Notes |
| --- | --- | --- |
| Free-space build | one-off, ≤ 1.5 s wall for the whole vehicle on 3 workers | per rigid group, cached until geometry changes in that group |
| Trunk tree | one-off, ≤ 2 s | per vehicle, then incremental |
| Branch search | ~0.3 ms | short searches from port to trunk |
| Smoothing and rod equilibrium | ~0.5 ms | 8 to 32 nodes a span, warm-started |
| Supports | ~0.05 ms | dynamic programme along the path |
| Flex span pose sampling | ~2 ms per flex span | only for spans across joints |

- **A full auto-route** of 21,300 lines: about 20 s of CPU, **≤ 10 s wall** on 3 workers at low priority, in the
  background with progress, the builder interactive at 60 fps throughout (`BLD-24`).
- **Incremental:** an edit invalidates only lines whose corridor intersects the changed region; an edit that disturbs
  500 lines re-routes them in ≤ 2 s in the background, old routes shown meanwhile.
- **Memory:** resolved paths about 1 KB a line (21 MB); free space up to 200 MB transient during a full route, freed
  afterwards; line segment instances about 29 MB on the GPU (`builder-meshgen.md` §12).
- **Rendering:** segments are uploaded as one instance buffer of line, arc and cubic pieces with radius, profile and
  colour, drawn in one instanced draw (`rendering-materials-geometry.md` §2.2); the flow view draws its pulses and
  particles along the same pieces, so a pulse can never leave its cable.

## 14. Edge cases

| Case | Behaviour |
| --- | --- |
| No path exists (port enclosed) | Error naming the blocking parts, with the nearest reachable point shown |
| Path exists but not at the bend radius | Error with the numbers and the three real remedies (§5) |
| Two ports on the same part, touching | A minimum-length line with its fittings; if shorter than its fittings, refused |
| A route crosses a part being dragged | Re-routes on release; during the drag the old route is drawn dashed |
| A flex span fails at one pose | Warning with the pose shown; the vehicle still builds; in play the line pulls its fitting at that pose |
| A loom grows past the largest conduit | Splits into two parallel looms |
| A hidden route has no concealed path | Stays visible, with a note |
| A line longer than 100 m (cable set on a reel) | Routed to the reel; the coiled length is held by the reel family, which derates it (`electrical.md`, `reel`) |

## 15. Validation cases

| ID | Case | Pass |
| --- | --- | --- |
| `BLD-19` | Every resolved path in the stress harness respects its minimum bend radius and clearance | zero violations (exact curvature check on the segments) |
| `BLD-20` | Rod equilibrium against theory: a flexible cable against the catenary; a stiff tube against Euler–Bernoulli cantilever and simply supported deflection | sag within `2 %`; deflection within `2 %` |
| `BLD-21` | Supports: spacing within each line type's maximum, mandatory supports present, every support on a mountable surface | zero violations |
| `BLD-22` | Auto-sizing against hand calculations of IEC 60364-5-52 examples and a hose sizing example | same size chosen; volt drop within `1 %` of the hand value |
| `BLD-23` | Flex span range-of-motion check on an excavator boom's hoses and a tilting cab's harness | worst pose found matches a brute-force sweep at 1° steps |
| `BLD-24` | Full auto-route of the 100,000-part vehicle's lines; 1 and 10 threads | `≤ 10 s` wall, identical resolved paths, no frame over 16.7 ms (Gate) |

## 16. References

- Bergou, M., Wardetzky, M., Robinson, S., Audoly, B., Grinspun, E. "Discrete elastic rods." *ACM Transactions on
  Graphics* 27(3), SIGGRAPH 2008.
- Bergou, M., Audoly, B., Vouga, E., Wardetzky, M., Grinspun, E. "Discrete viscous threads." SIGGRAPH 2010.
- Pai, D. K. "STRANDS: interactive simulation of thin solids using Cosserat models." *Computer Graphics Forum* 21(3),
  2002.
- Bishop, R. L. "There is more than one way to frame a curve." *American Mathematical Monthly* 82(3), 1975.
- Nash, A., Koenig, S., Tovey, C. "Lazy Theta*: any-angle path planning and path length analysis in 3D." AAAI 2010.
- Laine, S., Karras, T. "Efficient sparse voxel octrees." I3D 2010.
- Zhao, H. "A fast sweeping method for Eikonal equations." *Mathematics of Computation* 74, 2005.
- Hwang, F. K., Richards, D. S., Winter, P. *The Steiner Tree Problem.* North-Holland, 1992.
- Walton, D. J., Meek, D. S. "A controlled clothoid spline." *Computers & Graphics* 29(3), 2005.
- Lewis, J. P., Cordner, M., Fong, N. "Pose space deformation." SIGGRAPH 2000.
- SAE J1273 (hydraulic hose assemblies, recommended practices); SAE J517; SAE J1292 (automobile wiring); ISO 6722-1;
  ISO 6469-3; ISO 8820; IEC 60364-4-43 and 60364-5-52; IEC 60228; DIN 3015; EN 10305-4; ISO 10763; ISO 4413.
