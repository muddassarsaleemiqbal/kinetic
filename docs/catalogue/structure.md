# Structure and frames

The members that carry load: rolled and fabricated sections, tubes, plates, brackets, frames, lattice and access
parts. Every structural family is a flexible member in the damage model (plan, 5.3a and 17.6a): it bends, twists,
yields, buckles and cracks by its section and material, never by a strength typed in.

Abbreviations, phases and the block format are explained in `README.md`.

## Sections and tubes

### `beam_rolled`: hot-rolled section

- **Covers:** every hot-rolled open section: I and H beams (IPE 80 to 600, HE A, B and M 100 to 1000), channels (UPN 50
  to 400, UPE 80 to 400), equal and unequal angles (20 × 3 to 250 × 35), T sections. Steel S235 to S460.
- **Parameters:** profile (from the series); length 0.05 to 24 m; end cuts (square, mitre ±60°, cope, notch); holes and
  slots; material grade S235, S275, S355, S460 (EN 10025-2); finish (mill scale, primer, paint, hot-dip galvanised).
- **Stretch and snap:** length and end cuts stretch freely (1 mm steps). The profile snaps to the EN 10365 and EN 10056
  series, because rolled sections exist only in those sizes; a free cross-section is a `girder_fabricated` or a
  `plate_bent`.
- **Presets (180):** IPE 80 to 600, HE A/B/M 100 to 1000, UPN, UPE, the common angles, for example HE 300 B, IPE 200,
  UPN 160, L 80 × 8.
- **Options:** cambered; tapered by cutting and welding (becomes a fabricated girder); lightening or service holes on
  the web, kept within the section's rules (hole depth at most 0.6 of web depth).
- **Interfaces:** `M-BOLT` patterns anywhere on flanges and web (gauge lines per the section's tables); `M-WELD` along
  any edge.
- **Simulation:** multibody flexible member; axial, biaxial bending and torsion with warping for open sections (weak
  in torsion, as real I beams are); yield, lateral-torsional and local buckling (EN 1993-1-1); fatigue at holes and
  welds (EN 1993-1-9); corrosion of bare steel.
- **Look:** true root radii and flange taper (UPN tapered, IPE parallel); mill scale or paint; saw-cut ends with burr
  marks; drilled holes with chamfers; our stencil marks with grade and heat number.
- **Use:** cut, drill, bolt, weld; repaired by cutting out and welding in a section or a fish plate.
- **Vehicles:** TL, CR, G250, G1M, TR, DZ, MK, W.
- **Phase:** 2 A.

### `tube_structural`: structural hollow section

- **Covers:** square, rectangular, round and elliptical hollow sections: hot-finished (EN 10210) and cold-formed
  (EN 10219), 20 × 20 × 2 mm to 400 × 400 × 16 mm; round 21.3 to 508 mm; steel and aluminium 6060/6082.
- **Parameters:** shape; outside dimensions; wall; length 0.02 to 18 m; end cuts (mitre, fish-mouth saddle cut to meet
  another tube at any angle); bends (mandrel-bent round and square, radius at least 2 D); material and finish.
- **Stretch and snap:** length, end cuts and bends stretch freely. Outside size and wall snap to the EN 10219 and
  EN 10210 series by default; free sizes between series are allowed for aluminium extruded tube (EN 755).
- **Presets (120):** SHS 40 × 40 × 3, RHS 100 × 50 × 4, CHS 48.3 × 3.2 (scaffold), CHS 60.3 × 4, and the series.
- **Options:** end caps welded or plastic; tapped inserts; internal sleeve at a splice.
- **Interfaces:** `M-WELD` (saddle joints computed for any intersection); `M-BOLT` through bolts with crush tubes;
  `M-CLAMP`.
- **Simulation:** flexible member with closed-section torsion (stiff, unlike open sections); local wall buckling,
  crushing at bolt holes without crush tubes; ovalisation of bends; fatigue at saddle welds.
- **Look:** cold-formed corner radii (2 to 3 t), weld seam line on the inside, saddle welds with a continuous bead,
  galvanising spangle when galvanised.
- **Use:** cut, bend, weld, bolt; dented tubes lose strength visibly.
- **Vehicles:** PU (bed frame), SUV, TL, CR (cab frame), EX (cab), G20 (frame), G250, LA (gear legs), FT, BH, WL, W.
- **Phase:** 2 A.

### `tube_drawn`: precision and chromoly tube

- **Covers:** cold-drawn seamless precision tube (EN 10305-1) and aircraft tube in 25CrMo4 / 4130 chromoly and
  6061-T6 aluminium, 6 × 0.7 mm to 80 × 5 mm, for roll cages, space frames, light aircraft fuselages, helicopter tail
  frames and control push rods.
- **Parameters:** outside diameter; wall; material (E355, 25CrMo4 normalised, 6061-T6, titanium grade 9 as option);
  path as a spline with bends (bend radius at least 2.5 D on a mandrel bender); end preparation.
- **Stretch and snap:** path, bends and length stretch freely. Diameter and wall snap to the drawn-tube series (metric
  millimetres or inch fractions); free values are refused because drawn tube is sold only in those sizes.
- **Presets (40):** 38 × 2.0 and 45 × 2.5 (motorsport cages), 25.4 × 0.89 (light aircraft), 12 × 1 (push rods).
- **Options:** dimpled or swaged ends; gussets (with `gusset`); rod-end inserts.
- **Interfaces:** `M-WELD` (TIG fish-mouth joints), `M-PIN` through tabs, threaded inserts for rod ends.
- **Simulation:** flexible member; buckling of slender members (Euler and Johnson); weld heat-affected zone in 4130
  (normalised strength near welds); fatigue at cluster joints.
- **Look:** clean TIG bead ripples, heat tint at welds, bends with slight ovality, satin or powder-coated finish.
- **Use:** builders draw a frame along the body designer's curves (plan, 16.3).
- **Vehicles:** SC (cage), LA (fuselage frame), HE (tail boom frame, push rods).
- **Phase:** 5 A.

### `section_formed`: cold-formed open section

- **Covers:** roll-formed and press-braked open sections in sheet 0.8 to 8 mm: C, lipped C, Z, hat (omega), sigma,
  top-hat stiffeners, U channels (EN 10162), in steel up to S700MC and in aluminium.
- **Parameters:** cross-section (from a profile sketch: web, flanges, lips, bend radii); thickness; length; holes
  (punched slots at a pitch); material.
- **Stretch and snap:** length, web depth, flange widths and lips stretch freely within forming limits; thickness snaps
  to sheet gauges (EN 10051, EN 10131); inner bend radius follows the material's minimum for that thickness.
- **Presets (30):** C 150 × 65 × 20 × 2.0 (purlin), hat 40 × 20 × 1.5 (stiffener), U 100 × 50 × 4.
- **Options:** punched hole lines (racking); joggles; swaged ends.
- **Interfaces:** `M-BOLT`, `M-RIVET`, `M-WELD` (spot or fillet).
- **Simulation:** flexible member with effective-width local buckling (EN 1993-1-3), distortional buckling, crippling
  at point loads; thin walls dent.
- **Look:** sharp but radiused bends, punch marks, galvanised or e-coated.
- **Use:** light frames, enclosure framing, floor bearers, body stiffeners.
- **Vehicles:** G20, G250 (canopy frame), TL (floor bearers), TR (hopper roof), W.
- **Phase:** 2 B.

### `extrusion`: extruded profile

- **Covers:** aluminium extrusions of any drawn cross-section that fits a 300 mm circle (EN 755-9 tolerances), and the
  slotted framing profiles of 20, 30, 40 and 45 mm grids for racks, enclosures and jigs.
- **Parameters:** profile (drawn by the player or chosen from the library); wall at least 1.2 mm; alloy 6060-T6,
  6063-T6, 6082-T6; length; cut ends; machining (slots, holes, pockets).
- **Stretch and snap:** profile outline and length stretch freely; walls are kept at least the extrudable minimum for
  the circumscribing circle; slot grids snap to their own pitch.
- **Presets (24):** slotted 40 × 40, 40 × 80, 45 × 90; seat rail; crash box; window channel; sill profile.
- **Options:** anodised, powder coated, raw; end caps; T-nuts and corner brackets for slotted profiles.
- **Interfaces:** `M-BOLT` (T-nuts in slots), `M-WELD` (MIG, with heat-affected zone), `M-BOND`.
- **Simulation:** flexible member; aluminium's lower stiffness (70 GPa) and fatigue without an endurance limit; HAZ
  softening at welds.
- **Look:** die lines along the length, anodised sheen, sharp cut ends.
- **Use:** builders draw their own profile; the library holds common ones.
- **Vehicles:** SUV (crash management), SC, G250 (control panel frame), LA, BT, TR (coach body), MK, W.
- **Phase:** 5 B.

### `girder_fabricated`: welded plate girder and box

- **Covers:** members welded from plates: I girders, box girders, hexagonal and ovoid booms, tapered and curved arms.
  Excavator booms and arms, crane carrier frames, outrigger boxes, bridge girders and machine frames. Depth 0.1 to
  3 m; plates 3 to 60 mm; steels S355 to S960QL (EN 10025-6).
- **Parameters:** section type; section dimensions at stations along a path (so it tapers or curves); plate thickness
  per side; diaphragms and stiffeners at a pitch; bosses and pin lugs (with `pin_lug`); weld type per seam;
  material.
- **Stretch and snap:** path, depth and widths stretch freely at each station; plate thicknesses snap to plate gauges
  (EN 10029: 3, 4, 5, 6, 8, 10, 12, 15, 20, 25, 30, 40, 50, 60 mm); diaphragm pitch is free within the plate's
  buckling limit.
- **Presets (12):** 20 t excavator boom, 20 t arm, 60 t carrier side member, 12 m girder.
- **Options:** cover plates; access holes; internal hose routing; wear strips.
- **Interfaces:** `M-WELD`, `M-PIN` (via `pin_lug`), `M-BOLT`.
- **Simulation:** flexible member assembled from plate elements' section properties; plate buckling between
  diaphragms; weld fatigue (the usual failure of excavator booms, at boss welds and cover-plate ends).
- **Look:** visible weld beads along seams, bevelled plate edges, ground weld toes at highly stressed ends, primer and
  paint.
- **Use:** booms are built in the builder as players would draw them; cracks appear at real hot spots.
- **Vehicles:** EX (boom, arm, upper frame, track frames), CR (carrier frame, outrigger boxes, superstructure), TR
  (underframes, wagon sills), FT, FI, BH, WL, DZ, AD, TH, W.
- **Phase:** 5 A.

### `lattice_section`: lattice section

- **Covers:** trusses and lattice members: crane lattice jibs and fly jibs, towers and masts, pylons, bridges, roof
  trusses; 0.3 to 3 m square or triangular, chords of tube or angle.
- **Parameters:** cross-section (triangle, square, rectangle); width and depth (tapering); length per section;
  chords (`tube_structural` or `beam_rolled` angle); lacing pattern (Warren, Pratt, K, X); lacing members; end
  connections (pin lugs, bolted flanges).
- **Stretch and snap:** length, width, depth and taper stretch freely; the lacing panel count follows the length at a
  panel pitch the player sets (within buckling limits); member sizes snap to their families' series.
- **Presets (10):** 1.2 m square crane jib section, 0.6 m triangular mast, 3 m roof truss.
- **Options:** walkway, ladder, cable trays, aviation light brackets.
- **Interfaces:** `M-PIN` or `M-BOLT` at section ends; `M-WELD` inside.
- **Simulation:** each chord and lacing member a flexible member; global and member buckling; one failed lacing member
  weakens the whole section, as on a real jib.
- **Look:** welded nodes with gusset plates, pin lugs at chord ends, paint with chipped edges.
- **Use:** assembled section by section; transported in sections.
- **Vehicles:** CR (fly jib), W (pylons, masts, bridges, airfield towers).
- **Phase:** 5 B.

## Plates, brackets and joints

### `plate`: flat plate and sheet

- **Covers:** any outline cut from sheet (0.5 to 3 mm, EN 10130 and EN 10131), plate (3 to 150 mm, EN 10029), aluminium
  (EN 485), stainless, chequer plate, perforated plate.
- **Parameters:** outline (drawn, any polygon or spline with fillets); thickness; holes, slots and cut-outs; flanged
  lightening holes; material and finish.
- **Stretch and snap:** the outline stretches freely and holes keep their size and edge distance; thickness snaps to
  sheet and plate gauges; corner radii are at least the cutting process's minimum (laser 0.5 t).
- **Presets (40):** gauges for steel, aluminium and stainless; common plates: base plates, doubler plates.
- **Options:** cut process (laser, plasma, guillotine, waterjet: edge finish differs); countersunk holes; embossed
  pattern.
- **Interfaces:** `M-BOLT`, `M-WELD`, `M-RIVET`, `M-BOND` anywhere on faces and edges.
- **Simulation:** shell element group in the damage model: dents, creases, tears; membrane and bending stresses;
  bearing failure at holes.
- **Look:** cut-edge texture per process, mill finish or paint, chequer pattern at real pitch.
- **Use:** the basic building material; cut and welded in place.
- **Vehicles:** every vehicle.
- **Phase:** 2 A.

### `plate_bent`: press-brake bent part

- **Covers:** sheet and plate bent on a press brake: brackets, channels, boxes, trays, covers and guards, 0.5 to 20 mm.
- **Parameters:** flat outline; bend lines with angle and direction; inner bend radius (at least the material minimum,
  for example 1 t for S235, 2.5 t for S700MC, 1 to 3 t for 5052-H32 aluminium); relief cuts; hems.
- **Stretch and snap:** outline, flange lengths and bend angles stretch freely; thickness snaps to gauges; flanges
  shorter than the die's minimum (about 4 t plus radius) are refused with the reason.
- **Presets (20):** angle bracket, U channel, tray, box cover, bump guard.
- **Options:** hems (open, closed, teardrop); joggles; louvres.
- **Interfaces:** `M-BOLT`, `M-WELD`, `M-RIVET`.
- **Simulation:** shell elements with the bend's work-hardening; springback is a fabrication effect not simulated.
- **Look:** smooth bend radii with slight orange-peel on the outside of tight bends, relief notches.
- **Use:** flat pattern shown with its K-factor.
- **Vehicles:** every vehicle.
- **Phase:** 2 A.

### `bracket`: bracket, tab and boss

- **Covers:** the small structural parts that hold others: angle brackets, clevis brackets, spring hangers, damper and
  bump-stop brackets, weld-on tabs, weld nuts and bosses, P-clamp tabs, battery and box hangers.
- **Parameters:** type; base face (size, bolt or weld pattern); arm geometry (height, offset, angle); hole for a bolt,
  bush or pin; thickness; gussets; material.
- **Stretch and snap:** height, offset, angle and base size stretch freely; hole and bush sizes snap to the bolt or pin
  they take; thickness snaps to gauges.
- **Presets (30):** leaf spring hanger, shackle bracket, damper bracket, radiator mount tab, cable tab.
- **Options:** single or double shear (clevis); with rubber bush (`bushing_elastomer`).
- **Interfaces:** `M-BOLT` or `M-WELD` at the base; `M-PIN` or `M-BOLT` at the hole.
- **Simulation:** shell or solid element group; bearing, tear-out and bending; fatigue at the weld toe.
- **Look:** bent or fabricated form with true bend radii, weld fillets, sharp machined hole edges.
- **Use:** auto-suggested when a part needs mounting to a frame member it does not touch.
- **Vehicles:** every vehicle.
- **Phase:** 2 A.

### `gusset`: gusset and stiffener

- **Covers:** triangular, curved and trapezoid gussets, web stiffeners, doublers, ribs and flanged cross-braces.
- **Parameters:** outline (legs, curve), thickness, chamfered corners (to clear welds), flanged edge.
- **Stretch and snap:** outline stretches freely; corner snipes follow the weld size; thickness snaps to gauges.
- **Presets (8):** 45° triangle, curved knee, web stiffener.
- **Options:** lightening hole; flange.
- **Interfaces:** `M-WELD`, `M-BOLT`.
- **Simulation:** shell element group; reduces stress concentrations as the solver shows.
- **Look:** snipes at corners, continuous weld beads.
- **Use:** dropped into a corner, it fits itself to both members.
- **Vehicles:** every framed vehicle.
- **Phase:** 2 B.

### `pin_lug`: pin lug and boss

- **Covers:** lug plates and machined bosses for pin joints: cylinder eyes on frames, boom foot bosses, bucket ears,
  clevis cheeks; pins 8 to 250 mm.
- **Parameters:** pin diameter; lug thickness and outer radius (from ASME BTH-1 rules); boss width; bush (bronze,
  hardened steel); grease channel; weld preparation.
- **Stretch and snap:** pin diameter snaps to the pin series (`pin_joint`); lug outline stretches freely but cannot fall
  below the minimum net section the standard requires, and the builder says so.
- **Presets (16):** 20 t excavator boom foot (pin about 100 mm), bucket ears, cylinder eye 40 mm.
- **Options:** single, double or cheek-plate lug; replaceable bush; shims.
- **Interfaces:** `M-WELD` to its member, `M-PIN` to its pin.
- **Simulation:** net-section tension, bearing, shear tear-out and dishing; bush wear and pin clearance growing with
  use (the knock of a worn boom).
- **Look:** machined bore with chamfer, bush flange, grease nipple, boss weld ground at the toe.
- **Use:** serviced by greasing; worn bushes replaced.
- **Vehicles:** EX, CR, TL, LA, HE.
- **Phase:** 2 B.

## Frames

### `chassis_rail`: ladder frame side rail

- **Covers:** side rails of ladder frames: pressed C and boxed sections for pickups and SUVs (about 120 to 200 mm deep,
  2.5 to 4.5 mm), and truck and crane C rails (about 220 to 330 mm deep, 6 to 10 mm, S420MC to S700MC), with
  kick-ups and tapers.
- **Parameters:** path in plan and elevation (kick-ups over axles, narrowing at the front); section (C, boxed C, closed
  hydroformed); depth along the path; flange width; thickness; hole pattern (standard-pitch holes for body builders,
  for example 50 mm); inner reinforcement (L or C liners).
- **Stretch and snap:** path, depth and length stretch freely; thickness and steel grade snap to their series; the hole
  pitch snaps to the chosen pattern.
- **Presets (8):** pickup front rail, pickup rear rail, light-truck C 220 × 70 × 6, heavy C 300 × 90 × 8, crane rail.
- **Options:** body-builder hole lines; riveted or bolted liners; spring hanger pads.
- **Interfaces:** `M-BOLT`, `M-RIVET` (lockbolts), `M-WELD` for light frames.
- **Simulation:** flexible member: frame twist between axles is real, cracks start at holes near flange edges.
- **Look:** pressed radii, punched hole lines, e-coat black, riveted cross-members, stencilled frame number.
- **Use:** the backbone a builder starts from.
- **Vehicles:** PU, CR, TL, FT, FI.
- **Phase:** 2 A.

### `cross_member`: frame cross-member

- **Covers:** members joining side rails: tubular, C, hat and boxed cross-members with gusseted, flanged or "alligator"
  ends; engine and gearbox cross-members with mount pads.
- **Parameters:** section; span (between rails, set by the rails); end type; mount pads; drop (cranked to clear a
  shaft).
- **Stretch and snap:** span, drop and pad positions stretch freely; sections snap to their families' series.
- **Presets (8):** gearbox cross-member, rear spring cross-member, tubular cross-member.
- **Options:** removable (bolted) for gearbox removal; tow-hitch receiver pad.
- **Interfaces:** `M-BOLT`, `M-RIVET`, `M-WELD` to the rails.
- **Simulation:** flexible member; its end joints carry frame twist.
- **Look:** as `chassis_rail`.
- **Use:** auto-sized between two rails.
- **Vehicles:** PU, CR, TL, FI.
- **Phase:** 2 A.

### `subframe`: subframe and cradle

- **Covers:** front and rear subframes of monocoque cars (perimeter, H and K frames) in pressed, hydroformed or cast
  construction, with bushed body mounts and arm pick-ups.
- **Parameters:** type; outline; tube or pressed section; pick-up points (placed where the arms need them); body mount
  points; material (steel, cast aluminium A356-T6).
- **Stretch and snap:** outline and pick-up points stretch freely; section and wall snap to series.
- **Presets (4):** front perimeter frame, rear multi-link frame, engine cradle.
- **Options:** solid or bushed mounting; steering rack mounts.
- **Interfaces:** `M-BOLT` to the body through `bushing_elastomer`; `M-PIN` pick-ups.
- **Simulation:** flexible member group; bush compliance changes handling.
- **Look:** hydroformed bulges, e-coat, cast ribs for cast versions.
- **Use:** drops out as a unit with its suspension.
- **Vehicles:** SUV, SC.
- **Phase:** 5 A.

### `body_member`: body-in-white member

- **Covers:** the closed sheet-steel members of a monocoque or a cab: sills, A, B and C pillars, roof rails, rails and
  floor cross-members, made of hat sections with a closing plate, spot-welded along their flanges.
- **Parameters:** a path on the body designer's surface; section (hat, double hat, with or without reinforcement);
  sheet thickness per layer (0.7 to 2.0 mm); steel grade (DC04 mild to 22MnB5 press-hardened); spot-weld pitch.
- **Stretch and snap:** path and section stretch freely; thicknesses and grades snap to their series; spot-weld pitch
  stays real (25 to 50 mm) as the member grows.
- **Presets (10):** A pillar, B pillar with hardened insert, sill, roof rail, front rail with crush zones.
- **Options:** crush initiators (beads); foam fill.
- **Interfaces:** `M-WELD` spot welds to `panel_skin` and other members; `M-BOND`.
- **Simulation:** flexible shell member with crush behaviour; press-hardened parts strong but brittle; crash energy
  absorbed by folding (5.3a).
- **Look:** spot-weld dimples at pitch, flanges, sealer beads.
- **Use:** drawn on the body designer's surface in the builder.
- **Vehicles:** PU (cab), SUV, SC, CR (cabs), EX (cab), TR (hopper, coach), FT.
- **Phase:** 2 A.

### `shell_frame`: shell frame, rib and stringer

- **Covers:** the members inside any skin: fuselage frames and stringers, wing ribs, hull frames, bulkheads and
  longitudinals, door and bonnet inner frames; formed sheet (Z, hat, J, L), laminate, or cut plate.
- **Parameters:** a curve on a body designer surface (or a station plane); section type and size; thickness;
  material (2024-T3, 6061-T6, 5083 for hulls, steel, GFRP laminate schedule); lightening holes; stringer cut-outs
  (mouse holes).
- **Stretch and snap:** the curve, section and spacing stretch freely; thicknesses snap to sheet gauges or laminate
  ply counts; hull scantlings are checked against ISO 12215-5 for small craft and reported.
- **Presets (12):** aircraft Z frame, hat stringer, wing rib, hull frame (aluminium), GRP top-hat stiffener.
- **Options:** flanged lightening holes; joggled flanges; doublers.
- **Interfaces:** `M-RIVET`, `M-WELD`, `M-BOND` to skins.
- **Simulation:** flexible member in the shell's structure; skin buckling between frames.
- **Look:** rivet lines at pitch, flanged holes, laminate weave under gelcoat on GRP.
- **Use:** generated as a pattern over a surface: "frames every 500 mm".
- **Vehicles:** LA, HE (cabin, tail boom), BT, SUV and PU (closure inner frames), SC (spaceframe), TR (locomotive,
  coach).
- **Phase:** 2 B.

### `counterweight`: counterweight

- **Covers:** dense structural masses that are real parts of machines: excavator and crane counterweights, forklift
  rears, slab weights on cranes, wheel loader rear weights, tractor front weights and wheel weights, from 50 kg to
  60 t.
- **Parameters:** outline (drawn, any shape lofted between sections); material (cast iron EN-GJL-200 about 7,200 kg/m³,
  steel plate boxes filled with steel punchings or concrete, concrete about 2,400 kg/m³); lifting points; mounting
  pattern.
- **Stretch and snap:** shape stretches freely; mass follows from volume and density. There is no mass parameter.
- **Presets (8):** 20 t excavator counterweight (about 3.5 to 4 t), crane slab (1 t, 2.5 t, 5 t), tractor front weight
  900 kg (on the front linkage), tractor wheel weight discs.
- **Options:** stackable slabs with locating pins; lights and camera recess.
- **Interfaces:** `M-BOLT` large studs; `R-HOOK` lifting points.
- **Simulation:** rigid body; heavy, so impacts are heavy; can be removed for transport.
- **Look:** cast texture and parting lines, or plate box with welds; machine colour.
- **Use:** the only legitimate "weight" in the catalogue: it is a real component, never ballast standing in for
  missing parts (plan, 15.1).
- **Vehicles:** EX, CR, FT, WL, DZ, TH.
- **Phase:** 5 A.

### `panel_corrugated`: corrugated and profiled sheet

- **Covers:** trapezoidal and sinusoidal profiled sheet: container walls (ISO 668 boxes), roofs, cladding, trailer
  sides; 0.4 to 2 mm, corrugation pitch 50 to 300 mm.
- **Parameters:** outline; profile (trapezoid, sinusoid, custom); pitch and depth; thickness; material (Corten-type
  weathering steel S355J2W, galvanised, aluminium); fixing pattern.
- **Stretch and snap:** outline stretches freely; corrugations repeat at their pitch (never stretch); profile snaps to
  common profiles or is drawn.
- **Presets (6):** container side (trapezoid 36 mm deep), roof sheet, cladding.
- **Options:** door cut-outs; vents.
- **Interfaces:** `M-WELD` (container), `M-BOLT` and self-drilling screws (cladding).
- **Simulation:** orthotropic shell: stiff across the corrugations, flexible along; dents.
- **Look:** profile at real pitch, paint with rust streaks in wear.
- **Use:** with `lifting_point` corner castings it makes container bodies.
- **Vehicles:** G1M (container enclosure), FI, W.
- **Phase:** 5 A.

### `panel_sandwich`: sandwich and acoustic panel

- **Covers:** insulated and acoustic sandwich panels: generator canopies, refrigerated bodies, cabs' floors, building
  walls; 25 to 200 mm thick with steel or aluminium skins, foam, rock wool or honeycomb cores; perforated inner skins
  for sound absorption.
- **Parameters:** outline; core material and thickness; skins (material, thickness, perforation pattern); edge
  profile (tongue and groove, capped); door and vent cut-outs.
- **Stretch and snap:** outline stretches freely; core and skin thicknesses snap to series; perforation repeats at
  pitch.
- **Presets (8):** 50 mm rock wool acoustic panel, 80 mm PIR insulated panel, aluminium honeycomb floor.
- **Options:** cut-outs with framed edges; fire-rated core.
- **Interfaces:** `M-BOLT`, `M-RIVET`, `M-BOND`.
- **Simulation:** shell with sandwich stiffness; thermal conduction; sound absorption coefficients by frequency feed
  the sound system (plan, 22.1).
- **Look:** perforations at pitch, capped edges, rivets, powder-coated outer skin.
- **Use:** canopies built from panels, doors cut with `closure_panel`.
- **Vehicles:** G20, G250, G1M (container lining), W.
- **Phase:** 5 A.

### `deck`: floor and deck

- **Covers:** floors for trailers, decks, walkways and beds: chequer plate, open grating (welded and pressed),
  hardwood planks, phenolic plywood, aluminium planks, steel sheet.
- **Parameters:** outline; type; thickness; plank width and direction; support spacing; tie-down slots.
- **Stretch and snap:** outline stretches freely; planks and grating bars repeat at their pitch; thickness snaps to
  the type's series.
- **Presets (8):** 30 mm hardwood trailer floor, 25 × 3 mm grating, 4/6 mm chequer plate, 18 mm phenolic ply.
- **Options:** anti-slip coating; lashing rails.
- **Interfaces:** `M-BOLT`, `M-WELD`, screws to `section_formed` bearers.
- **Simulation:** shell or plank group spanning its supports; wood's strength and moisture.
- **Look:** grain, chequer pattern at real pitch, worn paths.
- **Use:** walkable surfaces for the person.
- **Vehicles:** TL, CR (walkways), G250, TR, MK, W.
- **Phase:** 2 B.

### `lifting_point`: lifting and lashing point

- **Covers:** welded lifting lugs and padeyes, eye bolts (DIN 580), swivel lifting points, ISO 1161 container corner
  castings, fork pockets, lashing rings and D-rings.
- **Parameters:** type; working load limit (0.5 to 50 t); orientation; weld or bolt base.
- **Stretch and snap:** sized by its working load limit, which snaps to the standard series; geometry follows the
  rating.
- **Presets (20):** padeye 5 t, eye bolt M20, corner casting (top and bottom), fork pocket 260 × 90 mm.
- **Options:** swivel; recessed (flush) lashing ring.
- **Interfaces:** `M-WELD` or `M-BOLT` to structure; `R-HOOK` to rigging.
- **Simulation:** strength from the lug rules; fails in tear-out or weld.
- **Look:** WLL stamped in our typeface, yellow paint on lifting points.
- **Use:** where cranes, helicopters and straps attach (17.6a: hooks latch by geometry).
- **Vehicles:** G20, G250, G1M, EX, CR, PU (bed tie-downs), TL, CP, W.
- **Phase:** 2 B.

## Access for the person

### `step`: step and running board

- **Covers:** steps, step plates, running boards and boarding steps, folding and fixed, sized for the person's body
  (plan, 12.3).
- **Parameters:** width, depth, rise from the one below (at most 400 mm, the person's step limit), tread (grating,
  chequer, rubber), mounting.
- **Stretch and snap:** width and depth stretch freely; rise is held within the person's limits and the builder warns
  when a ladder is needed.
- **Presets (8):** truck boarding step, running board, folding step.
- **Options:** illuminated; folding with a spring.
- **Interfaces:** `M-BOLT`, `M-WELD`.
- **Simulation:** rigid; bends under overload; slippery when wet or icy.
- **Look:** grating or chequer tread, worn paint at the edge.
- **Use:** the person climbs it.
- **Vehicles:** PU, CR, EX, G250, G1M, TR, WL.
- **Phase:** 2 B.

### `ladder`: ladder

- **Covers:** fixed vertical and inclined ladders, folding and hook-on ladders; rung pitch 250 to 300 mm.
- **Parameters:** height, width, angle, rung pitch, rung type, cage and rest platforms.
- **Stretch and snap:** height and width stretch freely; rungs repeat at their pitch.
- **Presets (4):** cab ladder, container ladder, folding ladder.
- **Options:** safety cage; extendable.
- **Interfaces:** `M-BOLT`, `M-WELD`, hooks.
- **Simulation:** rigid; the person's climbing uses it.
- **Look:** square or round rungs with anti-slip serrations.
- **Use:** climbed with hands and feet.
- **Vehicles:** CR, G1M, TR (wagons), W.
- **Phase:** 5 B.

### `handrail`: handrail and guard rail

- **Covers:** grab handles, handrails and guard rails (knee rail and top rail, toe board) for walkways and decks.
- **Parameters:** path; height (guard rails at 1,000 to 1,100 mm); tube size; stanchion pitch; fixing.
- **Stretch and snap:** path and height stretch freely; stanchions repeat at their pitch.
- **Presets (6):** grab handle 300 mm, walkway guard rail, folding rail.
- **Options:** folding stanchions; yellow powder coat.
- **Interfaces:** `M-BOLT`, `M-WELD`.
- **Simulation:** rigid; holds the person's weight within its rating.
- **Look:** bent tube with welded flanges.
- **Use:** the person holds it while climbing.
- **Vehicles:** CR, EX, G1M, TR, BT, WL, W.
- **Phase:** 2 B.

### `adapter_mech`: mechanical adapter

- **Covers:** adapter plates, spacers, flange adapters, spline sleeves, bush reducers: the real parts that join two
  incompatible mechanical connections (`connections.md`, section 7).
- **Parameters:** the two connections it joins; thickness; material.
- **Stretch and snap:** thickness stretches freely; its two faces snap to their connection standards.
- **Presets (10):** SAE J744 B to A adapter, wheel spacer 20 mm, SAE J617 3 to 4 housing adapter.
- **Options:** with pilot; with longer studs.
- **Interfaces:** the two it adapts.
- **Simulation:** adds its compliance and mass; a spacer adds lever arm to wheel studs.
- **Look:** machined faces, our part mark.
- **Use:** the builder suggests one when two ports refuse.
- **Vehicles:** wherever needed.
- **Phase:** 2 B.
