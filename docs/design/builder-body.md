# Builder: the body designer

Domain specification for shaping free-flowing curved bodies in the game: curves first, a smooth surface through them,
refinement as a subdivision surface with creases, curvature shown live, panels cut along split lines with real
thickness, flanges and gaps, closures hung on hinges, glass, lamps and grilles cut in, and the same tools for frames,
interiors, hulls and fuselages. Part of the builder design; the master is [`builder.md`](builder.md). Plan section 16
in full, 18.2, 22.5; catalogue `body.md` and "Body designer surfaces".

Crate: `kn-surface` (headless, group `build`); the interaction lives in `kn-builder`'s `body/` feature folder and the
body lab in `kn-lab-body`. The owner's words (plan 16): *"Why do we have to go to Blender to design parts specific to
it? Our game should be able to design free-flowing bodies with curves and everything."*

---

## 1. The surface model

**Choice (T3):** Catmull–Clark subdivision surfaces (Catmull and Clark 1978) with semi-sharp creases (DeRose, Kass and
Truong 1998), evaluated exactly on their limit surface (Stam 1998), with boundary and crease rules for piecewise smooth
surfaces (Biermann, Levin and Zorin 2000).

Why not trimmed NURBS: a body made of many trimmed NURBS patches is watertight only to a tolerance, needs explicit
continuity constraints across every seam, and fails at the boundaries when trimmed — the long-standing gap problem of
CAD surfacing. A subdivision cage is watertight by construction, handles any topology (n-sided regions at extraordinary
vertices), refines naturally, and is the way people already push and pull shapes. Its weak point, reduced smoothness
near extraordinary vertices, is shown by the curvature tools (§5) and steered by the editor's warnings.

```rust
pub struct BodySurface {
    pub cage: CageMesh,                    // quad-dominant control mesh, stable vertex/edge/face ids
    pub creases: Vec<(EdgeId, f32)>,       // semi-sharp sharpness 0 (smooth) .. 10 (sharp)
    pub corners: Vec<VertexId>,            // sharp corners
    pub symmetry: Option<Plane>,           // the vehicle's centre plane by default
    pub curves: Vec<DesignCurve>,          // the curve network the cage is fitted to (§2, §3)
    pub split_lines: Vec<SurfaceCurve>,    // panel boundaries on the limit surface (§6)
    pub panels: Vec<PanelDef>,             // regions with material, thickness, edge rules
    pub hard_points: Vec<HardPointRef>,    // snapping targets on the chassis (§2)
    pub references: Vec<RefImageRef>,      // the player's own images, never shipped
}
```

- **Symmetry:** with a symmetry plane, only one half of the cage is stored; vertices on the plane are constrained to it
  and the mirrored half is stitched with smooth boundary rules, so the centre line is seamless.
- **Surface coordinates:** a point on the limit surface is `(face, u, v)`; every curve on the surface (split lines,
  outlines for glass and lamps) is stored in these coordinates, so it moves with the surface when the cage is edited.

## 2. Curves first

This is how car designers work, made playable (plan 16.1).
- **Views:** side, plan and front orthographic views plus the perspective view, each with an optional reference image
  the player loads from their own files (sketches or photographs), calibrated by two points (for example the two wheel
  centres to the wheelbase). Images stay on the player's machine and are referenced, not embedded, in shared files.
- **Curves** are cubic B-splines with a handful of control points, drawn with a pen tool. A feature line drawn in two
  views becomes a 3D curve as the intersection of the two view-extruded curves; a curve can also be drawn directly on an
  existing surface.
- **Snapping** to the grid, to other curves (intersections become network nodes), and to **hard points** on the
  chassis: wheel centres and the tyre's envelope through steering lock and suspension travel, the seat's design eye
  point and H-point (SAE J1100 package dimensions; SAE J941 eyellipse), the engine's top, the frame rails, the bumper
  beam's face, the windscreen's base.
- **Packaging checks offered as the curves go down:** ground clearance, approach and departure angles from the wheels
  and the drawn body, the driver's forward field of view past the pillars (UN ECE R125 as the reference test for cars),
  and head clearance from the eyellipse.

## 3. The surface follows: skinning the curve network

- **Patches:** the curve network's cycles (found by walking the network's planar embedding around each node in
  angular order, with the heuristics for general networks of Zhuang et al. 2013) become patches; a 4-sided cycle gets a
  regular quad grid, an n-sided one a grid with one extraordinary vertex at its centre (Bessmeltsev, Wang, Sheffer and
  Singh 2012, design-driven quadrangulation).
- **Fitting:** the cage vertices are solved so that the limit surface interpolates the curves, with a fairness term
  (thin-plate energy) for everything between them — the method of Halstead, Kass and DeRose (1993). It is a sparse
  linear least-squares problem solved with `kn-sparse` (fill-reducing ordering, Cholesky), with a fixed ordering so the
  result is deterministic.
- **Incremental:** editing a curve refits only the patches adjacent to it, warm-started.
- **Failures are explained:** a cycle that cannot form a patch (a curve ending in mid-air, crossing curves without a
  node) is highlighted with the reason; the rest of the surface still forms.

## 4. Refinement

Once skinned, the surface is refined directly on its cage (plan 16.1 step 3):
- **Push and pull** cage vertices, edges and faces with a soft-selection falloff; move along the normal, along a view
  axis or freely; symmetry respected.
- **Topology tools:** loop cut, inset, extrude, bridge, merge, collapse — the standard subdivision modelling operations,
  each a reversible edit in the undo log ([`builder-editor.md` §7](builder-editor.md#7-undo-and-redo)).
- **Creases** for sharp character lines: set an edge loop's sharpness (fractional sharpness gives a controlled, softer
  edge); the edge's apparent radius is shown in millimetres from the limit surface's curvature.
- **Fillets and softening** by semi-sharp creases or added edge loops.
- **Patches:** a wheel arch generated from the tyre's swept envelope plus a clearance, with an optional flare; scoops
  and vents by inset-and-push with blended edges; a grille opening outline.
- **Interactive at 60 fps** on the owner's Mac (plan 16.4; §12 budgets).

## 5. Curvature shown live

Surfaces are made smooth to a designer's standard (plan 16.1):
- **Zebra stripes:** a striped environment reflected in the surface; stripes that break or kink show a curvature
  discontinuity (reflection lines, Klass 1980).
- **Curvature colour map:** mean and Gaussian curvature from the limit surface's exact first and second fundamental
  forms at the tessellation's vertices.
- **Highlight lines** (Beier and Chen 1994) along a chosen light direction.
- **Curvature combs** on design curves.
- **Warnings:** an extraordinary vertex inside a highlight region, a flat spot in a convex region, an inflection where
  none was drawn.

## 6. Panels from the surface

Plan 16.1 step 4: draw split lines; each region becomes a real panel.

1. **Split lines** are drawn on the surface and stored in surface coordinates; where they cross, the regions between
   become panels (bonnet, doors, wings, roof, tailgate, bumpers).
2. **Gaps:** each split line opens into a gap of the panel's real width (3 to 5 mm on cars, larger on machines;
   `panel_skin`): both boundaries are offset along the surface by half the gap, by stepping in the tangent plane and
   projecting back to the limit surface (a geodesic offset to within 0.01 mm). The gap is constant along its length by
   construction (`BLD-27`).
3. **Trimming and tessellation:** each panel region is tessellated adaptively by curvature in each cage face's
   parameter domain, with the boundary sampled once and shared with the neighbouring panel's edge, constrained
   Delaunay triangulation with exact predicates ([`builder-meshgen.md` §5](builder-meshgen.md#5-tessellation)).
4. **Thickness:** the panel is offset inward by its thickness (steel 0.6 to 1.2 mm, aluminium 0.9 to 2.0 mm, GFRP 2 to
   5 mm, CFRP 1 to 3 mm, PP and TPO 2.5 to 3.5 mm). The offset is valid only where the thickness is less than the
   smaller principal radius of curvature; where a crease is too tight for the material, the builder says so with both
   numbers and offers a softer crease or a thinner material.
5. **Edge treatments** per edge (`panel_skin`): a flange turned inward (10 to 15 mm, bent at the sheet's process
   radius), a hem folded over a neighbour's flange (the outer skin of a closure over its inner panel), a rolled edge
   (wheel arches), or an open edge. Each is a profile swept along the boundary ([`builder-meshgen.md` §2](builder-meshgen.md#2-the-generators)).
6. **Openings** for glass, lamps, grilles, handles and fillers are outlines on the panel, cut in its parameter domain as
   2D differences, each with its own edge treatment (a flange for a bonded screen, a pinch weld for a clip-on seal).
7. **Fixing:** fixed panels are spot-welded at pitch along their flanges (`M-WELD`, 25 to 50 mm), bolted, riveted,
   bonded or clipped to the structure behind them. The builder finds the structural members (`body_member`,
   `shell_frame`) under each flange and proposes the fixing pattern; a flange with nothing behind it is flagged.
8. **Material and finish** per panel: paint (two-tone along a split line or a separate paint line), decals, chrome and
   rubber trim from the material library.

Panels are ordinary parts (`panel_skin` instances whose outline parameter references the body surface), so they have
mass, collision, damage and wear like any other part.

## 7. Closures

Plan 16.1 step 5: doors, bonnets and tailgates hang on placed hinges with latches, struts and seals.
- **Make a closure** from a panel: the builder creates a `closure_panel` with its outer skin (the panel), an inner panel
  (offset with lightening holes, beads and reinforcements by the family), and the hem joining them.
- **Hinges:** the player places two or three `closure_hinge`s; their axis must be common, so the builder fits one axis
  through them and adjusts their mounting faces. It offers an axis tilt that keeps the closure clear of its neighbours
  over its whole swing: the closure's collision pieces are swept over its opening angle and checked against everything
  around it with the gap as the minimum clearance (`BLD-29`).
- **Latch and striker** placed on the closing edge and the body (`latch`, `M-LATCH`), with full and safety catch
  positions.
- **Check and support:** a check strap for doors, gas struts or props for bonnets and tailgates (`gas_strut_stay`),
  sized by the closure's mass and hinge moment so it holds open.
- **Seals** along the opening's flange (`seal_profile`), compressed by the gap, which sets the closing effort and the
  wind noise (the seal's behaviour, catalogue `body.md`).
- **Glass and regulators** in doors: drop glass on a `window_regulator` whose travel fits the door's depth.

## 8. Glass, lamps, grilles and handles

- **Glazing** of any outline on the surface (`glazing`; [`builder-families.md` §7.1](builder-families.md#71-a-window-or-panel-stretched-to-any-outline-glazing-panel_skin-plate)),
  following its curvature, with its material's bending limits checked.
- **Lamps:** a lens outline on the surface; the housing is fitted into the space behind it (a free-space query against
  everything placed there), and the optics built inside ([`builder-design-language.md` §11](builder-design-language.md#11-lamps)).
- **Grilles and vents** (`grille_vent`): an outline with a chosen pattern, repeated at its pitch.
- **Handles, mirrors, fillers, badges** placed on surface points with their families.

## 9. Beyond outer panels

The same tools shape (plan 16.3):
- **Tube frames and roll cages:** tubes drawn as splines and bent like the rigid tubes of
  [`builder-routing.md` §5](builder-routing.md#5-smoothing-to-a-real-bend-radius); where tubes meet, the joining tube's
  end is coped to the other's surface (the fish-mouth cut, computed as a cylinder–cylinder intersection curve and
  applied as the sweep's end profile, not a 3D boolean) and welded.
- **Ladder frames** from beams and cross-members (`chassis_rail`, `cross_member`).
- **Interiors:** dashboards, consoles and door cards as subdivision surfaces with trim materials (`trim_panel`); seat
  shells and cushions for the cab families.
- **Hulls:** the hull surface, with chines as creases; the builder shows displacement, the centre of buoyancy and the
  metacentric height for the loaded vehicle from the hull's closed volume (the hydrostatics of `air-water-hydro.md`).
- **Fuselages, cowlings and fairings** for aircraft. Wings are their own lofted family (`aero.md`), not free surfaces.

## 10. Physics from the drawn shape

Plan 16.2: the body is physics, not decoration.
- **Mass:** each panel's mass from its area, thickness and density by the shell formula
  ([`builder-families.md` §5](builder-families.md#5-mass-centre-of-mass-and-inertia-from-geometry)), so a carbon body
  is lighter.
- **Aerodynamics:** the builder assembles the vehicle's outer skin (panels, glass, lamps, grilles as porous regions,
  underbody parts) into a watertight aero mesh, decimated to the size the aero model wants, and hands it to the built-
  shape aero model of `air-water-aero.md`, off-thread, whenever the skin changes. Drag, lift and side force come from
  what was drawn; no coefficient is typed in.
- **Buoyancy:** a hull's closed volume mesh goes to `air-water-hydro.md`'s clipped-mesh buoyancy.
- **Damage:** every panel has its `DeformCage` from generation and is a shell in the damage model
  (`damage-wear-impacts.md`): it dents, creases and tears by its material and thickness.
- **Collision:** panels collide as drawn ([`builder-meshgen.md` §9](builder-meshgen.md#9-collision-shapes)).
- **Sound:** panel area, thickness and material, and the cab's enclosed volume, are published for the sound design
  (`sound.md`): rain on a roof, a door's closing thud, a cab's resonance and how it muffles the outside.

## 11. Templates and the easy start

Most players will not draw a car from nothing, and they should not have to (plan 22.5).
- **Starter bodies** ship as ready sub-assemblies of our own design: a two-box car, a sports coupé, a pickup cab and
  bed, a box van, a truck cab, a machine cab, a boat hull, a light-aircraft fuselage.
- **Fit to chassis:** placing a starter body maps its hard points (wheel centres, track, seat eye point, engine top,
  frame rails) onto the chassis below, and deforms its cage smoothly to fit with a thin-plate radial basis function
  deformation through those correspondences (Bookstein 1989). Panels, closures and glass follow because they live in
  surface coordinates.
- **Big handles first:** length, height, roof line, nose height, bonnet length, wheel-arch size and glass area as a
  few large handles that move many cage vertices smoothly; the cage and curves are there when the player wants them.

## 12. Performance

| Operation | Budget |
| --- | --- |
| Drag a cage vertex on a 5,000-face cage (a detailed sports car) | affected patches (2-ring) re-evaluated and re-tessellated at preview density in `≤ 4 ms` on a worker; drawn the same frame or the next |
| Edit a design curve | affected patches refitted in `≤ 50 ms` |
| Release after an edit | each touched panel re-cut, offset and edged in `≤ 30 ms`; all 40 panels of a body in `≤ 300 ms`, in the background |
| Zebra and curvature display | 60 fps (per-vertex curvature from the tessellation, stripes in the shader) |
| Aero mesh rebuild | `≤ 200 ms` off-thread after a skin change |
| Body document size | under 5 MB for a detailed car (cage, curves, split lines, panel definitions) |

## 13. Edge cases

| Case | Behaviour |
| --- | --- |
| A cage edit makes the cage non-manifold | Refused; the operation is not applied |
| An extraordinary vertex in a highlight region | Warning with the zebra view centred on it; the shape is kept |
| A crease too tight for the panel's thickness | The offset is refused there; the builder names both numbers and offers a softer crease or a thinner material |
| A split line crosses itself or leaves a sliver under 5 mm | Refused with the crossing or sliver highlighted |
| A split line too close to a crease for a flange | Warning; the flange is narrowed to its minimum, or the line must move |
| A closure collides with its neighbour during its swing | Shown at the colliding angle; the hinge axis tilt or gap must change |
| A cage vertex on the symmetry plane drifts off it | Snapped back on commit |
| A template does not fit the chassis (hard points too far) | The fit is refused beyond the deformation's limit, with the hard point named |
| A reference image is very large | Downsampled for display; the original stays on the player's disk |

## 14. Validation cases

| ID | Case | Pass |
| --- | --- | --- |
| `BLD-26` | Exact limit evaluation (Stam) against subdivision to level 7 on regular, extraordinary, creased and boundary configurations | position `≤ 1e-6` of size; normals `≤ 0.01°` |
| `BLD-27` | Panels from a test body: watertight, gaps constant, flanges and hems never inverted, offsets valid or refused | gap `±0.05 mm` along every split line; zero inversions |
| `BLD-28` | Fit to a curve network: the limit surface interpolates every design curve | `≤ 0.05 mm` from each curve at 100 samples per curve |
| `BLD-29` | Closure swing clearance: the builder's check against a brute-force sweep at 0.5° steps for three doors, a bonnet and a tailgate | same pass/fail and the same first-contact angle within 0.5° |

## 15. References

- Catmull, E., Clark, J. "Recursively generated B-spline surfaces on arbitrary topological meshes." *Computer-Aided
  Design* 10(6), 1978.
- DeRose, T., Kass, M., Truong, T. "Subdivision surfaces in character animation." SIGGRAPH 1998.
- Stam, J. "Exact evaluation of Catmull–Clark subdivision surfaces at arbitrary parameter values." SIGGRAPH 1998.
- Biermann, H., Levin, A., Zorin, D. "Piecewise smooth subdivision surfaces with normal control." SIGGRAPH 2000.
- Halstead, M., Kass, M., DeRose, T. "Efficient, fair interpolation using Catmull–Clark surfaces." SIGGRAPH 1993.
- Bessmeltsev, M., Wang, C., Sheffer, A., Singh, K. "Design-driven quadrangulation of closed 3D curves." *ACM TOG*
  31(6), SIGGRAPH Asia 2012.
- Zhuang, Y., Zou, M., Carr, N., Ju, T. "A general and efficient method for finding cycles in 3D curve networks." *ACM
  TOG* 32(6), 2013.
- Klass, R. "Correction of local surface irregularities using reflection lines." *Computer-Aided Design* 12(2), 1980.
- Beier, K.-P., Chen, Y. "Highlight-line algorithm for realtime surface-quality assessment." *Computer-Aided Design*
  26(4), 1994.
- Bookstein, F. L. "Principal warps: thin-plate splines and the decomposition of deformations." *IEEE TPAMI* 11(6), 1989.
- Nießner, M., Loop, C., Meyer, M., DeRose, T. "Feature-adaptive GPU rendering of Catmull–Clark subdivision surfaces."
  *ACM TOG* 31(1), 2012.
- SAE J1100 (motor vehicle dimensions); SAE J941 (driver's eye locations); UN ECE R125 (forward field of vision).
