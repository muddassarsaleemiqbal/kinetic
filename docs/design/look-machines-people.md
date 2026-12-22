# Look: machines, people and effects

Part of the [look design](look.md). Form, joints, fasteners and markings stand in
[`builder-design-language.md`](builder-design-language.md); layered materials, decals and dents in
[`rendering-materials-geometry.md`](rendering-materials-geometry.md) §1 to §3; smoke in
[`rendering-atmosphere-effects-flow.md`](rendering-atmosphere-effects-flow.md) §3. How to read a part:
[`look-sky-water.md`](look-sky-water.md), top. Costs are estimates until step 2.02.

Machines are the stars. The camera sits in them, crawls under them and looks at them for hours. If one thing in this
game beats every other game's, it is this.

---

## 1. Vehicles and machines

### 1.1 Shape

- **Look.** Real proportions and stance first; then gaps of even width, edges that catch a line of light, depth
  behind every grille and arch. Nothing hollow: look through a wheel and there is a hub, a disc and a pipe.
- **How.** Everything is built from the same parts the physics uses, so detail is honest: a hose goes where fluid goes.
  Bevels follow size (`builder-design-language.md`). Highlights are checked with the body designer's zebra stripes.
  Within 3 m, bolts, clamps, labels and weld beads are real geometry; past that they fold into the merged mesh's normal
  and occlusion, inside MS-15's one-pixel error.
- **Good enough when.** The turntable lineup passes the one-glance test at 3 m. The silhouette reads as its class at
  50 m.

### 1.2 Paint and metal

- **Look.** Paint with depth: a colour that turns at the edge, fine flakes that spark in sun and go quiet in shade, a
  clear coat with the slight ripple a real spray gun leaves. Work machines have thicker, duller paint than cars. Cast
  iron, machined steel, zinc, stainless, anodised and raw aluminium each look like themselves.
- **How.**
  1. Three-layer paint: pigment, flakes, clear coat. Flakes are a steady grain fixed to the panel with a set size, whose
     sparkle is averaged into roughness with distance, so it never twinkles (MS-19).
  2. The clear coat's ripple is a fine normal layer with real wavelengths (0.1 to 10 mm), stronger on trucks.
  3. Values come from measurements, not taste: metals' colour from published optical constants, paints fitted by a
     public method (car paints measured by Cornell and by RGL at EPFL are public; licences in
     [`assets.md`](assets.md)).
  4. Brushed and turned metal stretches its highlight along the tool marks the part's process left.
- **Cost.** Layered shading (1.20 ms) is never dropped.
- **Good enough when.** Our sphere under a studio light is within a FLIP error of 0.05 of an offline path-traced one,
  material by material. BS-10 signed off.

### 1.3 Glass, screens and lamps

- **Look.** Glass you notice only by its edge, its tint and what it reflects; a film of dust lit by a low sun, with
  clear arcs where the wipers pass. Rain lands as beads, joins, runs back as speed rises, and is swept. Breath mists
  the inside on a cold start and clears from the vents up. Windscreens star and hold; side windows go to grains.
- **How.**
  1. **A water map per pane (new)**: a small height field (256² for the windscreen, 64² elsewhere) that takes drops
     from the rain, moves them by gravity and the air's speed over that pane, and is wiped by the real blade's
     position. It bends and brightens what is behind it. Only the vehicle you are in and the nearest few run it.
  2. Mist comes from the cab's real air, humidity and glass temperature.
  3. **Screens are pictures on the glass, not a mesh in front of it** (MS-5): the first game's flickered because each
     lit pixel was a box a fraction of a millimetre proud. They have a pixel grid seen only up close, glare and a true
     brightness in candela per square metre.
  4. Lamps show their inside: reflector, bulb or LED chip, lens ribs, and a filament that warms and cools with its
     current.
- **Cost.** Glass row (0.10 ms) plus about 0.05 ms for the water maps.
- **Good enough when.** A drive from drizzle into a storm in the cab, filmed beside a real one. Dashboards are readable
  at noon and do not light the cab like a torch at night.

### 1.4 Tyres and tracks

- **Look.** Rubber that is never black: grey, brown with dust, dark when wet, with mould lines and lettering on the
  wall. The contact patch bulges; a flat tyre folds. Mud packs the tread, is flung off as speed rises and dries on the
  wall.
- **How.** The tyre's mesh takes the solver's deflection as a shape at the contact, held within its own volume, never
  stretched as a whole. Lettering is ours: size, load and speed marks from the part's own data. Mud is a fill height in
  the grooves with a thrown-off rate set by speed.
- **Good enough when.** The drawn loaded radius equals the solver's within 1 mm. A wheel at 100 km/h turns without
  flickering spokes: true motion vectors (MS-20), and blur over the exposure.

### 1.5 Dirt, wear and age

- **Look.** A machine's work is written on it. Dust settles on flat tops, spray fans behind the wheels, polished edges
  shine on a bucket, a lever's grip is smooth, rust weeps from a bolt, oil gathers dust under a leak. Rain washes the
  top first and leaves streaks.
- **How.** The per-part state is already designed. Added: **where on the part** it goes, from baked maps of facing,
  exposure, edge and drip direction, so one number per part still lands in the right places. Wheel spray uses the
  wheel's own throw direction. Hands and boots polish the exact controls and steps they use.
- **Good enough when.** The same machine after 0, 10 and 1,000 game hours, in a yard, looks new, used and old to anyone.

### 1.6 Dents, tears and breakage

- **Look.** Metal that has been hit, not a picture of a hit: a sharp crease with paint cracked along it, a panel
  sprung at its seam, a lamp hanging by its wire. A torn edge is thin and bright. Snapped steel is grainy; bent steel
  is not. Aluminium curls. Plastic whitens, then splits.
- **How.** `DeformCage` moves the panel. Added:
  1. Creases: where the cage bends more than the mesh can follow, a normal and height detail sharpens the fold.
  2. Paint flakes off by strain, primer first, then metal, which rusts later.
  3. Rebuilt normals and stitched seams after every change (MS-8, MS-10).
  4. **Broken faces** get a material by how they failed, which the structure solver already knows: ductile, brittle or
     fatigue with its beach marks.
  5. **Pieces** come from the same meshes: when a part splits, both halves together equal the whole in volume.
- **Good enough when.** The crash rig at 15 to 90 km/h beside published crash-test photographs of the same class. CK-3
  clean on every piece of 1,000 random crashes.

---

## 2. People

- **Look.** People you accept without staring at. Real build, real posture and weight, work clothes that crease at the
  elbow and get dirty; hands that close round things. We do not chase film close-ups: nobody talks to the camera from
  half a metre.
- **How.**
  1. **Hands first.** The player sees their own hands and sleeves all day, so they get the most detail: skin with
     pores and light under it, nails, veins, gloves with stitching, and correct contact with every control.
  2. **Bodies** from the MakeHuman base and its CC0 assets, varied in build, age, sex and skin tone, dressed in our own
     clothing, with corrective shapes at the joints.
  3. **Skin and eyes**: light spread in screen space for near faces only; eyes with a wet edge and a real cornea. Hair
     in cards, short styles, hats and helmets. Strand hair is not worth its cost here.
  4. **Movement** is `person-motion-interaction.md`. Added: breathing, blinking, glances at what makes noise, small
     shifts of weight, so no one stands frozen.
  5. **Clothes** use baked creases driven by joint angle and a cheap flutter from the wind; only loose items (a coat's
     tail, a rain cape) are simulated, on the nearest few people.
- **Cost.** Skinning is inside the prepass row; near-face light spread about 0.05 ms when a face is near.
- **Good enough when.** At 3 m and beyond, the one-glance test beside a photograph of the same scene. Hands pass at 40
  cm.
- **Honest limit.** Faces are where a small team falls furthest behind the best games. We plan around it with distance,
  helmets and light. Scanned heads would close part of the gap and cost money ([`assets.md`](assets.md) §6).

---

## 3. Smoke, dust, fire, sparks and debris

Every effect is given off by something the simulation did. No effect plays "because it looks good here".

| Part | Look | How (beyond what is designed) | Fed by | Good enough when |
| --- | --- | --- | --- | --- |
| **Smoke and exhaust** | A dense black kick on load that rolls, thins and is torn by wind; lit through at its rim | As designed: six-way-lit puffs from the engine's real exhaust. The nearest one or two plumes in photo mode are marched as volumes. Puffs are born with the pipe's speed and stretch along it, so a hard pull is a jet | `ExhaustAfterState`, wind | BS-09a and b beside real footage |
| **Dust** | Dry earth lifts behind wheels, hangs gold in low sun and settles on what it touches | Puffs plus a density written into the fog volume, so dust makes shafts and dims lamps by itself | Soil dryness, slip, wind, falling soil | A dry site gets hazy as work goes on, and rain ends it |
| **Fire** | Bright, thin, fast tongues; smoke darker than the flame; light that moves on walls | Flame sheets shaped by heat release and wind, coloured by soot's glow, driving one or more moving lights | `kn-fire` heat release | Flame height within 20 % of Heskestad's formula |
| **Sparks** | White-hot dots that streak, arc, bounce, cool through orange and die; steel's burst into forks | Up to 4,000 simulated points with drag, bounce and cooling; streak length from the exposure; colour from temperature | Grinding, arcs, dragging metal, with their real power | A grinder's fan beside footage. None from aluminium |
| **Electric arcs** | Violet-white, jagged, shaking, with a hum and a stain left behind | The designed ribbon, restarted at the solver's re-strike times, plus a light and a burn mark | Arc power and gap | Matches the sound's timing within one frame |
| **Spray and leaks** | A pinhole at pressure is a fan of mist; a loose joint drips; oil spreads with a sheen, water with a shine | Jet shape from pressure and hole; drops become a stain that is a real, growing decal | Leak flow and fluid | Volume on the ground follows volume lost |
| **Debris** | Chips, bolts, glass grains, bark, stones: they bounce, roll and stay | Pieces over 3 cm are bodies; smaller ones are cheap particles that settle, sleep and fade only out of sight | Fracture, impacts | Nothing sinks, floats or vanishes on screen |

- **Cost.** Transparents' row (1.10 ms, cap 1.50). Sparks and debris are opaque and nearly free. A fire close to the
  camera is the worst case and is a test of its own at 2.02a.
- **Steadiness.** Particles are drawn soft against surfaces, sorted within an effect and blended without order across
  effects (MS-22). They are marked for the temporal filter (MS-20).

---

## 4. References

- Ergun, S., Önel, S., and Öztürk, A. (2016). *A General Micro-flake Model for Predicting the Appearance of Car Paint*.
  EGSR.
- [*Fitting Measured Car Paints to a Game Engine's Rendering Model*](https://unpaywall.org/10.2312%2Fmam.20181196). Workshop on Material Appearance Modeling, 2018.
- Cornell Program of Computer Graphics, [car paint measurements](https://en-cg-web.coecis.cornell.edu/online/measurements/reflectance/carpaints/index.html); RGL at EPFL,
  [material database](https://rgl.epfl.ch/pages/lab/material-database).
- Rakić, A. D., Djurišić, A. B., Elazar, J. M., and Majewski, M. L. (1998). *Optical Properties of Metallic Films for
  Vertical-Cavity Optoelectronic Devices*. Applied Optics 37.
- Jimenez, J., et al. (2015). *Separable Subsurface Scattering*. Computer Graphics Forum.
- Kaneda, K., Ikeda, S., and Yamashita, H. (1999). *Animation of Water Droplets Moving Down a Surface*. J.
  Visualization and Computer Animation.
- Heskestad, G. (1984). *Engineering Relations for Fire Plumes*. Fire Safety Journal 7.
- IO Interactive (2026). *Smolder* (volumetric effects). [SIGGRAPH Advances 2026](https://advances.realtimerendering.com/s2026/index.html).
