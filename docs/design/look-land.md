# Look: land, plants, roads and town

Part of the [look design](look.md). Geometry, levels of detail and streaming stand in
[`rendering-materials-geometry.md`](rendering-materials-geometry.md) §3 and `world*.md`; this document says how each
part should look, adds what those lack, and sets the bar. How to read a part:
[`look-sky-water.md`](look-sky-water.md), top. Costs are estimates until step 2.02.

**The place** (`PLAN.md` §25): Atlantic Europe, like the coasts of Brittany, Normandy and Galicia, with an Alpine-like
range inland. Granite and slate, hedged fields, gorse and heather, pines leaning from the sea wind, wide tidal
beaches; then oak and beech, then spruce and larch, then rock and snow.

---

## 1. Ground

### 1.1 Shape and distance

- **Look.** Hills with a reason: valleys cut by the river in them, spurs, scree under cliffs. From a summit, five or six
  receding ridges, each paler. Nothing round and empty.
- **How.** The eroded landforms of `world-roads.md`, plus three things for the eye. A **shape layer** at 0.5 to 8 m
  (gullies, sheep tracks, terraces, banks) comes from the same water flow as the big shape. A **far colour map** per
  tile carries fields, woods and rock, so distance keeps its pattern. The **horizon map** the long-shaft pass uses
  also gives mountains their correct shade at sunset.
- **Checked against** real ground: France's national laser survey gives a 50 cm height grid under an open licence, and
  the Brittany coast has a land-and-seabed survey ([`assets.md`](assets.md) §4). We compare slope, valley spacing and
  coastline roughness with theirs, so "looks real" has numbers. The island stays invented; no real place is copied.
- **Good enough when.** Slope and curvature histograms of five of our tiles lie within the spread of twenty real tiles
  of the same landform. The owner cannot find a repeated hill from the air.

### 1.2 Surface up close

- **Look.** Ground you could kneel on: grit, roots, stones half sunk, last year's leaves in the hollows, wet dark at the
  bottom and dry pale on top.
- **How.**
  1. **Four layers per pixel, blended by height** (designed), each from a scanned or photographed surface with colour,
     height, normal and roughness.
  2. **Real relief near the eye.** Within 12 m the surface height moves the ground's own points where the grid is fine
     enough and uses parallax with self-shadow elsewhere.
  3. **No visible tiling.** Each layer is sampled as overlapping, randomly turned hexagons that keep the texture's own
     statistics (Heitz and Neyret 2018), with a broad change of tone from the shape layer.
  4. **Small things are real.** Stones over 4 cm, twigs, tufts, shells and litter are scattered instances placed by
     rule: downhill, against edges, along the tide line.
- **Fed by.** Soil kind, compaction, moisture, frost, snow and puddle depth from the terrain solver.
- **Cost.** Terrain's prepass row (0.20 ms) and its share of shading; scatter uses the vegetation row.
- **Good enough when.** It passes the one-glance test ([`look.md`](look.md) §3) beside photographs of the same ground
  at 1.7 m and at 0.3 m.

### 1.3 Mud, digging and tracks

The ground is this game's stage: it must be the best soil in any game.

- **Look.** A tyre leaves its own tread, with sharp lugs in damp clay, a soft trough in sand, a dust print on dry
  loam. Mud shines where it is squeezed, squirts between lugs and stands in ridges that dry pale at the top first. A
  cut bank shows its layers, and roots at the top. Spoil falls as clods that break, then lies at the angle that soil
  lies at.
- **How.**
  1. The solver's 12.5 cm grid gives ruts, piles and cuts their true shape and depth. It cannot hold a tread.
  2. **A track layer (new)** at 1 cm in a 2048² map round each active work area: every tyre, track and boot stamps the
     height print of its real pattern, pressed as deep as the solver says it sank, sheared when it slips, and softened
     by rain. It fades into the coarse grid's compaction when the area sleeps.
  3. **Fresh cuts** show clean soil colour and the layer's stones and roots from the terrain's own strata, then weather.
  4. **Falling soil** is drawn from the solver's parcels as clods and grains with their own dust; a clod that lands
     joins the ground in the same frame it is removed (MS-12).
- **Fed by.** Contact patch, sink, slip, soil state, tread design from the part.
- **Cost.** The map is one 8 MB texture; stamping is bounded by contacts and estimated under 0.1 ms.
- **Good enough when.** Print spacing equals the tread's pitch within 2 mm at zero slip. Volume drawn equals volume in
  the solver's ledger. BS-08a beside footage of a real excavator.

### 1.4 Rock, cliff and beach

- **Look.** Granite in rounded, jointed blocks with orange lichen; slate in tilted sheets; the tide's dark band and weed
  at the foot. Sand rippled by the last ebb, wet and dry with a clean line between.
- **How.** Cliffs are built from a small set of our own rock shapes per rock kind, cut by the same joint directions
  over a whole headland, and joined to the ground by its shared normal and colour near the contact. Lichen, weed and
  stains are placed by height above the tide, facing and shelter.
- **Good enough when.** Bedding runs through a headland without a jump from rock to rock. The one-glance test on BS-03.

---

## 2. Plants

- **Look.** Mixed, uneven and rooted. A hedge is ten species and a gap where cattle push through. Leaves glow with the
  sun behind them, turn pale side out in wind, and thin out at the edge of a crown. Grass is taller by the fence and
  worn by the gate. Each season has its colour, and nothing changes everywhere at once.
- **Species, first set of 24.** Trees: pedunculate oak, beech, sweet chestnut, ash, silver birch, alder, goat willow,
  maritime pine, Norway spruce, larch. Shrubs: gorse, broom, heather, hawthorn, blackthorn, hazel, bramble, bracken.
  Low: meadow grass, marram, rush, reed, ivy, crop rows.
- **How.**
  1. **Real leaves near, cards far.** Within 15 m, leaves are small folded meshes with no see-through edges. Past that,
     clusters; past 90 to 140 m the designed impostors. Fewer cut-out edges is both faster on this GPU and steadier.
  2. **Light through leaves**: thickness per species, plus light bounced inside the crown from a per-tree sky-visibility
     value, so trees are dark inside and bright at the rim.
  3. **Wind as bones, not wobble.** Trunk, branch and twig bend as a chain in a compute pass from the real wind and the
     tree's own stiffness; leaves flutter on top. Remedy skins about 300,000 bones a frame this way; we plan 40,000
     within 30 m, and a simpler sway beyond. The last pose is kept, so motion vectors are true (MS-20).
  4. **Grass as blades** made on the GPU: a curve per blade, clumped, with colour from soil and season, flattened by the
     designed bend map and slow to stand up again.
  5. **Coverage kept with distance.** Small leaves must not thin out as they shrink; the cut-out level is set per mip so
     a crown keeps its density.
- **Fed by.** Wind, wetness, snow load, season, soil, damage (`world-buildings-vegetation.md`).
- **Cost.** 0.15 ms prepass plus shading as designed, and about 0.2 ms for bones, taken from the opaque row. The 7th
  drop thins plants past 60 m only.
- **Good enough when.** A tree of each species beside three photographs in front, side and back light. Crown density
  changes by less than 5 % across every level. A walk through the wood is clean on the glide test: leaves are its
  hardest case.

---

## 3. Roads, town and buildings

### 3.1 Roads

- **Look.** Used roads: a darker line where oil drips, polished wheel paths, patches of newer tar with sealed edges, a
  broken verge with grass in it, a dip at the drain where water stands. Fresh white lines and old ghost ones.
- **How.** One surface with every layer in its material (`rendering-materials-geometry.md` §3.5, MS-5). Patches,
  seams, drains and repairs are placed by road class and age. Kerbs, gullies, reflectors and barriers are meshes. Skid
  marks and mud carried from a site gate are written by the tyres.
- **Good enough when.** No stretched or repeated patch in a 5 km drive. Lines hold steady edge-on (the torture bench).

### 3.2 Buildings and streets

- **Look.** Slate roofs, white and cream render, granite corners, painted shutters, a church you can find your way by;
  concrete, corrugated sheet and brick at the port. Each building has weather on it: green on the north wall, rust
  below a bracket, streaks under a sill, salt near the sea. Streets are full of the small stuff: meters, cables, bins,
  signs, chairs, flowerpots, a van with its doors open.
- **How.**
  1. Kits and rules from `world-buildings-vegetation.md`. **Stains follow water**: the roof's own drainage gives where
     rain runs, and the material darkens and streaks there.
  2. **Windows have rooms.** Near ones are real interiors where the plan needs them. The rest show a flat-cost room
     drawn by ray in the shader (van Dongen 2008), lit when the building's circuit is live, with curtains and
     people-shaped shade.
  3. **Dressing by use**: a baker's, a garage and a harbour office each have a list of what stands outside at which
     hour.
  4. Metal frames, thick walls and deep reveals: windows sit 10 to 20 cm in, as here they do.
- **Cost.** Static world in meshlets (0.20 ms) and merged pieces.
- **Good enough when.** BS-02 and BS-04 signed off. In a five-minute walk the owner finds no two façades alike side by
  side. A power cut darkens the right windows.

### 3.3 The work places

Workshop, port, quarry, building site and wind farm are where the player spends time, so they get hero detail: hand
tools with worn grips, chalk marks, coiled hoses, pallets, oil stains that match what leaked, a calendar, dust in the
light from the door. Reference boards come first for these five. **Good enough when** BS-07 passes the one-glance test
at 2 m.

---

## 4. Living things that are not people

- **Look.** Gulls over the quay that lift when a horn sounds, sparrows in a hedge, rooks at dusk, a heron on the
  mud, cattle at a gate, flies over the water in low sun, moths at a lamp, a bow wave of small fish.
- **How.** Simple flocks and grazing groups with 3 to 5 clips each, placed by the same rule and position the sound uses,
  so a bird heard is a bird seen. They react to noise and to wind. No hunting, no harm: they always get out of the way.
- **Cost.** A few hundred instances in the crowd path (`≤ 0.05 ms`).
- **Good enough when.** Nothing pops in within sight. The harbour at dawn feels empty when they are switched off.

---

## 5. References

- Heitz, E., and Neyret, F. (2018). *High-Performance By-Example Noise using a Histogram-Preserving Blending
  Operator*. HPG.
- Wohllaib, E. (2021). *Procedural Grass in Ghost of Tsushima*. GDC.
- Remedy (2024). [*Large Scale GPU-Based Skinning for Vegetation in Alan Wake 2*](https://schedule.gdconf.com/session/large-scale-gpu-based-skinning-for-vegetation-in-alan-wake-2/899345). GDC;
  [*How Northlight makes Alan Wake 2 shine*](https://remedygames.com/article/how-northlight-makes-alan-wake-2-shine).
- Sucker Punch (2025). [*Ghost of Yōtei: tech deep dive*](https://blog.playstation.com/?p=411201) (over a million trees and
  rocks culled to about 60,000 drawn; terrain that deforms; wind on almost everything).
- van Dongen, J. (2008). *Interior Mapping*. Computer Graphics International.
- Barré-Brisebois, C., and Bouchard, M. (2011). *Approximating Translucency for a Fast, Cheap and Convincing
  Subsurface-Scattering Look*. GDC.
- IGN, [*MNT LiDAR HD*](https://www.data.gouv.fr/datasets/mnt-lidar-hd) (Open Licence 2.0, 50 cm grid); Shom and IGN,
  [*Litto3D Bretagne 2018-2021*](https://doi.org/10.17183/L3D_BZH_2018_2021) (Open Licence 2.0).
