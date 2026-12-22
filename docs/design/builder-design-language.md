# Builder: the parts design language

Domain specification for one consistent visual standard across every part, cable, hose, pipe, control and lamp: how
it is applied by code, the form rules by manufacturing process, fasteners, materials and colour, labels, wear and
dirt, the close-range standard for lines, controls and lamps, the lineup render, the turntable review against reference
photographs, and how `visual` bugs are filed and fixed. Part of the builder design; the master is
[`builder.md`](builder.md). Plan sections 15.2 point 8, 18.4a, 22.2; catalogue "The design language".

Crates: `kn-style` (the style guide as code and data, group `build`), used by `kn-meshgen` and `kn-route`; the
shading side is `kn-render-material` (`rendering-materials-geometry.md` §1 and §2), the parts lab is `kn-lab-parts`.

---

## 1. Principles

The owner's words (plan 18.4a): *"I want really beautiful, consistent and really thoughtful design for each and every
part, plus wires, pipes, buttons, everything."* The first game's cables were plain tubes that kinked, floated and passed
through parts; pipes had no fittings; buttons and lamps were boxes; every part was styled on its own.

1. **Consistency comes from code, not care.** Every family builds its look through the same generators and the same
   style rules in `kn-style`. A family cannot pick its own bevel radius, fastener, font or colour; it states its
   manufacturing process and materials, and the style crate decides how that looks. Fixing a rule fixes every part.
2. **Real first.** Each rule is how the real thing is made: a casting has draft and a parting line because it came out
   of a mould; a crimped ferrule has six flats because the die has six jaws. Beauty here is the beauty of well-made
   machinery, rendered faithfully.
3. **Readable function.** What a part does should be visible from how it looks: pressure lines look strong, signal
   wires look delicate, controls look touchable. The flow view adds the system colours (§4.3); the world look stays
   real.
4. **Close range is the bar.** Every part is designed to be seen at 0.5 m in a cab or an engine bay (`BS-10` in
   `rendering.md` §4.1), and to stay clean and calm at 10 m.

## 2. Form rules by manufacturing process

Every solid region declares a `Process`; the style crate maps it to edge and surface rules. The rendering design's
default chamfer rule (`r = clamp(0.08 t_min, 0.8 mm, 6 mm)`, `rendering-materials-geometry.md` §2.1) is the fallback
for `Process::Generic`.

| Process | Edges | Surfaces and marks | Sources |
| --- | --- | --- | --- |
| **Machined** | Chamfers 0.3 to 1.0 mm × 45° on outer edges by size; small radii on inner corners (tool radius) | Faces with fine directional or radial lay; bores with a chamfered lead-in; spot faces at ports | ISO 13715 (edges of undefined shape) |
| **Cast** (sand, die) | Fillets 3 to 8 mm (sand) or 1 to 3 mm (die), never sharp | Draft 1° to 3° on walls; a parting line with a slight flash; ribs at pitch; cast lettering raised; machined pads where parts mate, bright against the cast | Campbell, *Complete Casting Handbook*, ch. 9 |
| **Sheet, bent** | Bend inner radius `≥ 1 t` (steel), `≥ 1.5 to 2 t` (aluminium); sheared edges with a small burr-side round | Flat patterns exact (K-factor); hems on exposed edges; stamped beads and lightening holes with flanged lips | DIN 6935 |
| **Moulded plastic** | Radii `≥ 0.5 t` inside, `t + 0.5 t` outside | Draft `≥ 1°`; wall thickness uniform; texture grain (fine, medium, coarse) by use; bosses with ribs | Malloy, *Plastic Part Design*, ch. 3 |
| **Extruded** | The profile's own small radii; saw-cut ends deburred | Die lines along the length; anodised or mill finish | EN 755-9 |
| **Rolled section** | Root radii and toes of the standard section | Mill scale or primer; saw-cut ends | EN 10365 |
| **Forged** | Generous radii, a trimmed flash line | Slightly rough scale where unmachined | |
| **Welded** | Beads at their throat size, rippled, with a heat tint on stainless | Plates with bevel preps hidden under beads | ISO 2553, ISO 5817 |
| **Elastomer** (hoses, boots, seals, grips) | Fully rounded | Matte, with moulded ribs or a fabric impression | |
| **Glass** | Arrised or C-ground edges; a ceramic frit band on bonded glass | | UN ECE R43 practice |

Sizes scale with the part, but never below what the process makes or above what the part's features allow (the
medial-axis clamp of [`builder-meshgen.md` §3](builder-meshgen.md#3-bevels-and-fillets-that-never-invert)).

## 3. Fasteners and generated details

- **One fastener set** for the whole game (`connections.md` §2.1): hex bolts and screws, flange bolts, socket heads,
  button heads, countersunk screws, nuts, washers and studs, each proportioned from its ISO standard (head height and
  width across flats from ISO 4014/4017 and ISO 272, washer faces and chamfers), with the property class stamped on the
  head in our typeface. One set means one look.
- **Generated, never placed:** fasteners at each bolted interface, sized by the connection; clips and clamps along lines
  (§7 to §9); grommets at panel crossings; hose clamps on spigots; weld beads along welds; grease nipples where a pin
  is greased; safety wire where a family needs it; labels (§5).
- **Kept while visible:** real heads within 6 m, simplified to 20 m, then a normal and occlusion cue
  (`rendering-materials-geometry.md` §2.1), always as instances.
- **State shows:** a loose bolt sits proud with its washer free; a missing one leaves a clean hole; a rusted one
  carries corrosion from `kn-corrosion`. These are interface states (`connections.md` §1), so they appear where they
  are.

## 4. Materials, finishes and colour

### 4.1 One material library

Every visible surface comes from the material library (catalogue "The material library") through its finish:
painted, powder-coated, galvanised, zinc-nickel plated, anodised, chrome, mill scale or bare. The renderer's layered
material (`rendering-materials-geometry.md` §1) gives each finish its physically based base and its wear layers. A
family names a material and a finish; it never names a colour or a texture.

### 4.2 Real colour codes, honoured

Colour carries meaning where real standards give it meaning, and nowhere else:
- **Wiring:** IEC 60445 for AC (L1 brown, L2 black, L3 grey, N blue, PE green-and-yellow); our vehicle DC palette (red
  battery positive, black or brown earth, orange class B high voltage; `connections.md` §3.4); two-colour signal codes
  listed on each loom's label.
- **Pneumatic trailer couplings:** red supply and yellow control (ISO 1728).
- **Pipework on ships and plant:** identification bands by content (ISO 14726 for ships; BS 1710 for installations),
  generated as bands at real spacing on the `tube` and `pipe` families where the vehicle class uses them.
- **Safety:** ISO 3864-1 safety colours (red, yellow, green, blue) and yellow-black hazard stripes on moving and
  crushing hazards; emergency stops red on a yellow ground (ISO 13850).
- **Tell-tales:** ISO 2575 colour meanings (red, amber, green, blue, white), drawn in our icon set.
- **Fluids:** drawn in their real colours where they are seen (sight glasses, reservoirs, leaks).

### 4.3 The palette and the system accent

- **The game's palette** is one set of paint colours (the colours vehicles are painted, the moulded colours of plastics
  and connectors, the anodised colours) chosen together so any combination sits well in the lineup. A player may paint
  anything any colour; the palette is the default and the preset set.
- **System colours belong to the flow view.** In the world, a hydraulic line is black hose with silver ferrules, as it
  is in reality. In the flow view (plan 14.4a) and the diagnostics view, the same line glows amber oil or blue
  coolant. No accent appears in the world: real colours only (decided as recommended,
  [`builder.md` §12.2](builder.md#122-questions-decided), Q2).

## 5. Labels, markings, typeface and icons

- **One typeface and one icon set** for every legend, label, screen and UI (plan 18.4a, 22.2), rendered from one MSDF
  atlas (`rendering-materials-geometry.md` §2.1). The typeface: one SIL-OFL neo-grotesque family with tabular figures (`builder.md` §12.2 Q1), IBM Plex Sans,
  Sans Condensed and Mono as the default pick (`interface-visual.md` §2).
- **Diegetic markings are real markings:** a hose's layline (class, size, working pressure, a batch code), a cable's
  print (size, insulation class), a beam's stencil (grade and heat number), a rating plate on every machine (its real
  ratings), a part number on castings, terminal numbers on relays (DIN 72552 numbering), port marks on valves (P, T, A,
  B per ISO 1219), arrows on filters and pumps for flow direction. They are in our own style, never a brand.
- **Placement rules:** a label sits on a flat or gently curved region large enough for its text at its minimum
  legible size (cap height at least 1.2 mm for close reading), aligned to the part's main axis, reading upright from the
  usual viewing side, never across a bevel or a seam; the `label` generator finds the place by searching the family's
  declared label regions.
- **Diegetic text is not a UI number.** It is tiny, in the world, and only legible up close; it does not count against
  the first-hour rule ([`builder.md` §4](builder.md#4-two-layers-and-the-easy-start)).

## 6. Wear, dirt and handling

Wear and dirt come from the part's own state (plan 15.2 point 8): `kn-wear`, `kn-corrosion` and the weather's dirt and
wetness write each part's `PartSurfaceState` (`rendering-materials-geometry.md` §1.1), and the material layers apply
them through the exposure attributes generated with the mesh ([`builder-meshgen.md` §7.3](builder-meshgen.md#73-material-layering-attributes)):
- paint chips and bare metal at **convex** edges as the coating's barrier depletes;
- grime and grease in **cavities**, and oil mist around a weeping seal from the network's leak rate;
- dust and snow on **up-facing** surfaces;
- polish and rubbed-off texture where hands and boots work (**handling**): pedal pads, lever knobs, step treads, door
  handles, steering-wheel rims;
- heat tint on exhausts and turbo housings from their temperature history.

A new vehicle is clean; a worked one shows its work. Nothing is weathered for looks.

## 7. Cables and harnesses close up

The standard a harness must meet at 0.5 m (plan 18.4a):
- **Real diameter and colour** from the conductor size, class, insulation and colour code; the print along the
  insulation; a slight sheen difference between PVC and silicone.
- **Smooth, natural curves** that respect the bend radius and sag between supports by weight
  ([`builder-routing.md` §6](builder-routing.md#6-the-shape-stiffness-weight-and-twist)); never a kink, a float or a
  pass-through.
- **Looms with real coverings:** fleece or PVC tape with a visible half-lap spiral, braided sleeve with its weave,
  corrugated conduit with ribs, Y-transitions taped into cones, end caps on conduit.
- **Supports that look fitted:** rubber-lined P-clamps with their bolt, fir-tree clips seated in panel holes, edge clips
  on flanges, cable ties trimmed flush with their heads all facing the same way along a run.
- **Grommets** at every panel crossing, seated in the panel with their lip.
- **Real ends:** crimped ring and spade terminals with crimp marks and coloured heat-shrink; multi-pin connectors with
  their housings, seals, locking levers and wires entering in order; battery clamps sized to their posts; fuse and relay
  boxes with their lids and legends.
- **Labels** near connectors with circuit identifiers.

## 8. Hoses close up

- **Real outside diameter** for its size and class, with the cover's texture (smooth, wrapped impression, or braid for
  steel-braided PTFE) and the layline print.
- **Crimped fittings** with the ferrule's crimp flats, the swivel nut's hex, the seat form visible (JIC flare, ORFS
  face, 24° cone), and a straight run before the first bend.
- **No twist:** the layline runs straight along the hose (it is how a mechanic checks for twist), which the route's
  twist-free frame guarantees ([`builder-routing.md` §6.2](builder-routing.md#62-no-twist)).
- **Protection where it rubs:** spiral guards, fabric abrasion sleeves, fire sleeves near heat, placed from the routing
  cost zones.
- **Spigot joints** with worm-drive, spring-band or T-bolt clamps oriented for access.

## 9. Rigid pipes and exhausts

- **Bent like a bender bends them:** straight runs and constant-radius bends, the slight ovality of a tight bend at
  close range, flare nuts and ferrules, tube clamps (DIN 3015 twin and single) at their spacing.
- **Coatings:** zinc or zinc-nickel on steel brake pipe, the duller copper-nickel alternative, polyamide colours for air
  brake tube by circuit.
- **Exhausts:** mandrel bends, flanges with gaskets showing a thin edge, V-band clamps, perforated or embossed heat
  shields at their stand-off, rubber hangers, and heat tint from use.

## 10. Controls

Buttons, switches, knobs, levers, pedals and gauges are one family set (plan 18.4a; catalogue `controls.md`). Their
behaviour is real and their look follows from it.

- **Sizes, travel and force** come from public human-engineering data: MIL-STD-1472H, *Human Engineering* (US DoD,
  2020), tables for push buttons (diameter, displacement, resistance), toggle and rocker switches, rotary selectors
  (detent spacing, torque), knobs (diameter by grip), levers and pedals; SAE J1139 for direction of motion; ISO 4040 for
  the location of car controls; ISO 9241-410 for keys and buttons on panels. Each control family's design sheet quotes
  the rows it uses.
- **Force profiles:** a push button's force against travel (pre-travel, snap point, bottoming), a rotary detent's
  torque as a periodic profile over angle with friction, a toggle's over-centre snap, a lever's gate and ratchet. They
  are the internal coordinate's spring, detent and stop model ([`builder-families.md` §6](builder-families.md#6-validity-real-limits)),
  so the hand feels what the solver feels and the drawn position is the simulated one.
- **Press animation is state:** a button is drawn at its plunger's simulated position; a latching button stays down;
  a guarded switch's guard is a hinged part.
- **Backlighting from current:** legends glow only from their own lamp circuit's current (dash illumination dimmer
  included), with the emitter's colour and intensity.
- **Grip affordances** are generated with each control (grip frame, axis, travel, force profile) for the hands of
  `person-motion-interaction.md`, so a hand lands on a knob as a hand would.
- **Consistent families:** one button language across a cab (bezels, legend depth, illumination colour by vehicle),
  sized for a hand, never a box with a picture.
- **Gauges:** crisp faces in the shared typeface, scales generated from the range with ISO-style graduations, needles
  drawn at the sensor's simulated value with their lag and damping, glass with real reflections and a bezel.

## 11. Lamps

Lamps are modelled as they are built (catalogue `lighting.md`):
- **Lens** of any outline on the body surface, with real thickness, optics on its inner face where the function needs
  them (pillow optics for signal lamps), and its material's clarity or colour.
- **Reflector** generated from the lens outline and housing depth: a parabolic or free-form surface whose focus sits at
  the emitter, divided into facets for the function's spread; or a projector module with its lens and cut-off shield;
  or a light guide.
- **Emitters** as built: a filament coil in a bulb on its base, or LED packages on a board at their real pitch.
- **Photometry from the optics:** rays are traced deterministically from the emitter model through the reflector and
  lens (a fixed stratified sample set, offline per lamp design) into an intensity table that the renderer uses as the
  lamp's light distribution (`rendering-lighting.md` §4), and the builder checks it against the function's test points
  (UN ECE R112/R149 for headlamps, R7 for position and stop lamps, R6 for indicators) and shows pass or fail
  (catalogue `lighting.md`).
- **Lit only by current:** the emitter's simulated current and temperature set its output; a dim battery dims a bulb;
  a dead LED is dark (plan 18.4a).

## 12. The lineup render

Plan 18.4a: every family shown side by side in one scene, so any part that looks out of place stands out.
- `kn-lab-parts` builds the lineup from the catalogue: every family at its default and its presets, grouped by
  category on a neutral grid floor with a scale bar, under three lights (day, night with work lamps, workshop), with
  identical camera framings per row.
- It regenerates whenever a generator, a style rule or a material changes, and the agent player reviews the change
  against the previous lineup for regressions (the review is by eye and by the detectors; R7 forbids golden images).
- The lineup is also a performance scene: about 4,090 presets generated in under 60 s and drawn at 60 fps instanced.

## 13. The turntable review against reference photographs

Plan 18.4a: the parts lab shows each part close up on a turntable, at three distances and under day, night and
workshop light, beside its references.

- **References:** each family's design sheet carries reference photographs of real components of its kind: our own
  photographs, or public images under CC0 or CC-BY, kept in a reference store that is never shipped and never traced;
  attribution recorded on the sheet (the licence policy as decided, `builder.md` §12.2 Q4). A real dimensioned drawing or datasheet
  for proportions.
- **The rig:** a turntable turning at 10°/s, cameras at 0.5 m, 2 m and 10 m, the three lights, the reference photograph
  shown beside the live part at the same framing, and a measuring overlay that compares the silhouette's key
  proportions with the datasheet drawing.
- **The checklist per family** (on its design sheet):
  - proportions within `±5 %` of the reference drawing's key dimensions;
  - every required detail present (for a hydraulic hose: ferrule flats, swivel hex, seat form, layline, cover texture);
  - materials read right in all three lights (rubber is not plastic, cast is not machined);
  - consistent with its neighbours in the lineup (bevel scale, fastener size, colour);
  - no shimmer, sparkle, z-fighting or LOD pop (the detectors of `rendering.md` §3.6 run on the turntable capture);
  - moving parts move at the solver's values, and none stands still (the moving test, CK-11, `look-stability.md` §4.4; plan
    14.5).
- **Who signs:** the agent player reviews every family and files what fails (§14); the owner reviews the lineup and the
  beauty shots at each gate (plan 21.4). A family is not done until it looks right.

## 14. `visual` bugs: filing and fixing

- **Filing:** the agent player (or anyone) files a GitHub issue labelled `visual`, with a sub-label `visual:form`,
  `visual:material`, `visual:consistency`, `visual:lod`, `visual:route` or `visual:control`, and:
  - the family id and the exact parameter string (paste-able into the builder);
  - the distance and light, the turntable frame and the reference frame side by side;
  - what the reference shows and what the part shows;
  - the build stamp.
- **Fixing order:** if the fault comes from a shared generator or style rule, fix it there first, because it fixes
  every family that uses it; then re-run the lineup and the validator for regressions; then fix family data. A fault is
  never fixed by a special case in one family that diverges from the language.
- **Closing:** the agent player re-renders the turntable at the same framing and closes the issue only when the
  checklist passes.

## 15. Edge cases

| Case | Behaviour |
| --- | --- |
| A part too small for a legible label | The label is dropped; its content stays on the part card |
| A player paints a safety-coded part (an emergency stop) another colour | Allowed (it is their vehicle), with a gentle warning in the game layer |
| A finish not valid for a material (anodised steel) | Refused in the material picker |
| A control family larger than a hand can use | Refused by its family's human-engineering limits |
| A mod family with a different style | Mods use the same style generators (catalogue "How mods add families"); custom colours stay within the palette rules |

## 16. Validation cases

| ID | Case | Pass |
| --- | --- | --- |
| `BLD-09` | Style rules applied: every Phase 2 family's regions declare a process; fasteners come from the one set; labels from the one atlas | zero exceptions (validator) |
| `BLD-10` | Lamp photometry: three headlamp and three signal-lamp designs against their regulation test points | computed pass/fail matches a hand ray-trace of the same optics at five test points (`±3 %` intensity) |
| `BLD-11` | Turntable review of every Phase 2 family (Gate) | checklist passes, zero open `visual` issues |

## 17. References

- MIL-STD-1472H, *Department of Defense Design Criteria Standard: Human Engineering.* US DoD, 2020.
- SAE J1139 (direction of motion of operator controls); ISO 4040 (location of controls, cars); ISO 9241-410.
- ISO 13715 (edges); DIN 6935 (bending of flat steel); ISO 2553 and ISO 5817 (welds); EN 755-9 (extrusions).
- Campbell, J. *Complete Casting Handbook*, 2nd ed. Butterworth-Heinemann, 2015.
- Malloy, R. A. *Plastic Part Design for Injection Molding*, 2nd ed. Hanser, 2010.
- IEC 60445; ISO 1728; ISO 14726; BS 1710; ISO 3864-1; ISO 13850; ISO 2575; DIN 72552; ISO 1219-1.
- UN ECE Regulations 6, 7, 43, 48, 112, 149.

Consistency pass (2026-12-12; `docs/research/design-consistency-check.md`): the link to `builder.md` §12.2 follows its new heading; Q3 now keeps hand-made part assets as Blender Python scripts in text (`docs/decisions.md` §27), and the parts design language applies to them as to generated meshes.
