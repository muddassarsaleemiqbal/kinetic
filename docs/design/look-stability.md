# Look: meshes that hold still

Part of the [look design](look.md). The rules that keep every mesh where it belongs, whole and free of flicker, the
checks that catch it when one does not, and the step that builds each check.

The owner's words (2026-12-21): "the previous game biggest thing that put me off was meshes acting wierd and we were
not able to fix it properly", "they flciekred".

**Clean-room rule.** The methods come from public papers and talks (§8). The first game is the owner's own, and its
records (its decision records, "ADR" below) are used as evidence of causes and measurements. No code is ported.

---

## 1. Decision

1. **Stability comes before beauty.** No visual work is built on a scene whose still and moving pictures are not clean.
   A flicker is a bug of the highest class (`PLAN.md` §13), never polish for later.
2. **The checks come first.** The flicker test and the mesh checks are built now, on the labs that exist
   (steps 1.43 and 1.44), before the renderer's first step (2.02). The first game built its detector on 2026-12-04,
   days before it was stopped, and had to hunt 21 causes backwards.
3. **Every cause has a rule that prevents it, a check that catches it and a step that builds the check** (§3).
4. **A rule is kept by construction where it can be:** one function that places a mesh, one owner of a mesh's life,
   one way to draw a marking. A check is the net under it.

**This corrects `PLAN.md` §8.1**, which said the first game's glitch detection "worked". It found the faults; it came
too late to fix them all. Its last full sweep had 192 of 202 views clean and 11 faults left (ADR 0273).

---

## 2. What went wrong in the first game

From its own records. "Dots" are pixels that flash for one frame, counted over a three-second clip; "flicker" is the
mean second temporal difference in the worst 40-pixel cell, in levels of 255 (§4.2).

| What was seen | The real cause | Measured before → after its fix | ADR |
| --- | --- | --- | --- |
| The cabin and its screens flickered in the town | World positions in `f32`, multiplied by a camera matrix that held the far-off eye: 6.6 km from the origin one `f32` step is 0.5 mm, more than the gap between a screen and its bezel | 13,142 dots → 364 | 0256 |
| Walls went black in patches at sunset and at night | Contact shadows marched along a surface nearly parallel to the light and hit that same surface | flicker 12.3 → 0.82; 129,249 dots → 135 | 0258 |
| Thin black marks blinked along edges | Contact shadows hit thin things in some of the eight jittered frames only | 806 dots → 9 | 0264, 0266 |
| The village square flashed through the road | Two paved surfaces in exactly the same plane | flicker 12.96, 10,489 dots | 0260 |
| Road lines broke into crawling dashes | Paint thinner than a pixel, drawn by "is this point inside the line" | flicker 7.16 → 0.83 | 0260, 0263 |
| Distant lamps and windows twinkled | Lights smaller than a pixel, hit in some frames | 98.6 levels → 4.9 | 0261 |
| Roads floated above the land or sank into it | Terrain drawn coarser with distance under a road that was not | gaps up to 1.06 m near and 29 m far | 0257, 0269, 0270 |
| Trees, rocks, lamps and smoke popped in | Hard cut-offs by distance and by count, no fade and no hysteresis | 4 of 15 camera glides had pops → 0 | 0269 |
| Clouds boiled and dropped brightness for a frame | A history that was thrown away the moment one noisy frame disagreed | 13 of 15 glides clean → 15 | 0268, 0272 |
| Edges crawled while nothing moved | The temporal filter followed its own eight-frame jitter | 8-frame saw-tooth 166…195 levels | 0259, 0262, 0273 |
| Sea and beach swapped far away | Ordinary depth, near plane 0.3 m, far 16 km | fixed by reversed depth | 0028 |

Its other mesh faults (smeared slices when a part was resized, panels stretched, parts drawn by hinges that had
moved on, boxes culled while on screen, coarse levels with no hysteresis) are covered by the same rules below.

**What the pattern says.** No single bug made the picture flicker. Many small ones did, most of them only in some
weather, at some hour, far from the origin or with one quality setting on. Looking at a few views by hand could never
find them. A machine that looks at every frame, in every condition, can.

**The same seeds are on `main` today** (checked at `4a476bb`, 2026-12-22):
- every lab turned the solver's `f64` world positions straight into `f32` world positions (`as_vec3()` on a pose),
  the exact cause of the cabin's flicker; the terrain lab's T5 already spreads vehicles kilometres apart. **Cured**
  (`decisions.md` §532): every lab places things through `kn_shell::Placed`;
- the terrain and traction labs deleted the ground's mesh and spawned a new one every half second. **Cured** (1.44);
- only the physics lab blended between two solver steps; the others drew the last whole step, and stepped once a
  picture, so twice as fast on a 120 Hz display. **Cured** (1.44);
- some scenery is laid millimetres apart (a sleeper 4 mm up, a ground plane 15 mm down).

None of this hurts a lab near the origin. All of it would hurt a world.

---

## 3. The rules

"Check" names a check of §4 (`CK`). "Built in" names the step of [`look-and-sound.md`](../roadmap/look-and-sound.md)
that builds the check; the rule holds from that step on.

### 3.1 The mesh is where the physics says it is

| # | Rule | What it prevents | Check | Built in |
| --- | --- | --- | --- | --- |
| **MS-1** | **One function places a mesh.** `kn-shell`'s `Stage` (a thing is given a `Placed` in `f64`) subtracts the camera's anchor in `f64` first and only then narrows to `f32`. No other code turns a world position into `f32`; `kn-guard` refuses `as_vec3()` on one. The anchor is `rendering.md` §1.4's, snapped to 256 m. When the anchor moves, every history (last frame's transform, temporal filter, probes, cached shadows) moves with it in the same frame | Shaking and flicker far from the origin. An `f32` metre steps by 0.015 mm up to 256 m from the anchor, 0.5 mm at 6.6 km, 4 mm at 60 km and 31 mm at 400 km | CK-1, CK-4 | 1.43, 1.44 |
| **MS-2** | **One moment for the whole picture.** Every mesh in a frame is drawn from the same pair of solver steps (the labs': of beats of four steps, a sixtieth of a second), blended by the same fraction (positions straight, turns by slerp). The camera reads the same pair. No system reads "the latest" step on its own | A cab that jitters against its own seat; a wheel that lags its hub; stutter when the display's rate and the solver's do not divide | CK-4 | 1.44 |
| **MS-3** | **Solved poses, never chains.** Each moving part is drawn from its own world pose in the solver, not from its parent's transform times an offset. A part with no body of its own (a bolt, a badge) is baked into its rigid group's mesh | Hinged pieces drifting, one frame of delay per level of parents | CK-4 | 1.44 |
| **MS-4** | **Shapes that stretch are rebuilt from their own nodes.** Hoses, ropes, belts and cables are swept along the solver's nodes with a fixed cross-section and a frame carried along the curve without twist. Track links are rigid copies, one per solved link. A person's skin follows the 15 solved segments (`person.md`), with corrective shapes at elbow, knee, hip and shoulder. A mesh is never scaled to span two moving points | Hoses thinning, tracks turning to rubber, arms twisting like a wrapper | CK-3, CK-4 | 1.44, 2.08b |

### 3.2 Two surfaces never fight for a pixel

| # | Rule | What it prevents | Check | Built in |
| --- | --- | --- | --- | --- |
| **MS-5** | **One place, one surface.** A layer on a surface (paint line, puddle, snow, dirt, a sticker, a gauge's print, a screen's picture) is a layer of that surface's material or a decal, never a second mesh laid on it. Generated meshes cut away what they cover (roads into terrain, a square into its roads, panel into frame) | Z-fighting: the flashing square, the flickering screen | CK-5, CK-1 | 1.44 |
| **MS-6** | **If two meshes must lie close, the gap is written down and checked.** The gap must exceed, at every distance both are drawn, both meshes' level-of-detail error there plus `2⁻²¹` of the distance (0.5 mm at 1 km). Otherwise one of them is not drawn there | Surfaces that are fine up close and fight at 300 m | CK-5 | 1.44, 2.08b |
| **MS-7** | **Reversed, infinite `f32` depth everywhere:** main view, mirrors, screens' cameras, shadow maps, probes and pictures for the interface. Bevy's perspective camera already does this; our own passes must too | Sea and beach swapping at 10 km | CK-1 | 2.08a |

### 3.3 Meshes are whole

| # | Rule | What it prevents | Check | Built in |
| --- | --- | --- | --- | --- |
| **MS-8** | **Edges are shared or stitched.** Two pieces that meet use the same edge points, computed once. No vertex sits in the middle of another piece's edge. A dent moves a point by where it is, not by which panel owns it, so welded panels stay joined as they bend | Cracks with sky showing through; gaps along a dented seam | CK-3, CK-2 | 1.44 |
| **MS-9** | **Terrain levels meet exactly.** Each finer ring slides its odd points onto the coarser ring's edges before the ring ends. Skirts are a hidden net, never the method. Roads and foundations are fitted to the land *as drawn at each level*, not to the exact height function | Cracks between rings; floating and buried roads | CK-2, CK-6 | 3.13e |
| **MS-10** | **After a shape changes, its surface data is rebuilt.** Normals and tangents are recomputed from the new shape, unit length, facing out, the same across a smooth joint. A torn edge gets its own rim. Zero-area triangles are dropped | Black or shiny patches on dented panels; lighting that turns inside out | CK-3 | 1.44, 2.08b |

### 3.4 A mesh's life

| # | Rule | What it prevents | Check | Built in |
| --- | --- | --- | --- | --- |
| **MS-11** | **Swap, never remove and add.** The old mesh is drawn until the new one is on the GPU, then they change places in one frame. Bevy's upload limit can hold a new mesh back a frame or more, so "remove then add" can leave a hole. The entity stays the same, so its last position is known and the temporal filter is not misled | Ground and parts blinking when rebuilt | CK-1, CK-7 | 1.44 |
| **MS-12** | **Each drawn mesh belongs to a body and a generation.** When a body splits, merges, is removed or is handed to another level, the drawn set changes in that same frame. No mesh outlives its body; no body is drawn twice | Ghost parts left behind, a broken part drawn whole and in pieces, memory climbing | CK-7 | 1.44 |
| **MS-13** | **Never write what the GPU is reading.** Buffers that change every frame (terrain patches, dents, hoses, instances) are ringed over the frames in flight. A shader still compiling draws a plain stand-in at the right place, never nothing | Torn meshes for a frame; holes on first sight | CK-1, CK-7 | 2.08a |
| **MS-14** | **The culling box covers what will be drawn.** Bevy refreshes a box when the mesh asset changes, and cannot know what a shader moves. So a mesh bent on the GPU (dents, wind, waves, skin) has its box grown by the most it can move, and shadow views cull with their own boxes | Things vanishing at the screen's edge, shadows cut off | CK-8 | 1.44, 2.08b |

### 3.5 Nothing appears or disappears at once

| # | Rule | What it prevents | Check | Built in |
| --- | --- | --- | --- | --- |
| **MS-15** | **Levels of detail change below notice.** A level is chosen by its error in pixels (at most 1 at High), with a band of at least 10 % between going up and coming down. The change is a slide (terrain, water) or a dithered cross-fade over 0.25 s (everything else). The coarse level keeps the fine one's outline, mean colour and mean brightness | Pops while driving | CK-6 | 2.08b |
| **MS-16** | **Things chosen by a budget fade.** Lamps, decals, puffs, birds and trees that win or lose their place in a count fade in and out, and a winner keeps its place until clearly beaten | Lamps blinking as the camera turns | CK-6 | 2.08c |

### 3.6 The light and the filter hold still

| # | Rule | What it prevents | Check | Built in |
| --- | --- | --- | --- | --- |
| **MS-17** | **Shadows are pinned to the ground.** Sun shadow maps move in whole texels, keep one size per ring, and store depth relative to a fixed anchor. The sun's direction advances only when a ring is redrawn. A moving vehicle is drawn into its own layer, so it does not redraw the town's. Bias follows the slope and the texel's size | Shimmering shadow edges, stripes on lit walls | CK-1, CK-2 | 2.08c |
| **MS-18** | **Contact shadows need a real occluder.** Start off the surface along its normal; none where the light grazes; fade beside a depth edge; count a hit only when the four depth samples round it agree | The first game's worst fault | CK-1 | 2.08c |
| **MS-19** | **Nothing thinner than a pixel is hit or miss.** Wires, rails, antennas and masts are widened to one pixel and faded by the same share (Persson 2012). Distant lamps are held at two pixels and dimmed to the same light. Lines on the road use the share of the pixel they cover. Glints widen their roughness (Kaplanyan et al. 2016). It holds for a lab's own scenery too, not only for what a solver holds: `kn_shell::Slim` is public, and a bench puts one on every post, rail or mast it spawns itself (`decisions.md` §1325) | Twinkling, broken lines, crawling wires | CK-1, CK-2 | 2.08c, 2.08d |
| **MS-20** | **Every moving point has a true motion vector:** wheels, dents, wind in leaves, waves, skin, hoses, the anchor's own jump. What has none (smoke, spray, rain, glass, screens) is marked in the filter's reactive mask | Ghost trails, smears behind wheels, swimming water | CK-4, CK-2 | 2.08d |
| **MS-21** | **The temporal filter is quiet at rest.** Noise changes in step with the jitter. All screen-space effects (contact shadow, occlusion, reflection) run before the filter. When nothing moves, history is clipped widely and let go slowly. A camera cut resets it. The same rules hold when MetalFX does the filtering | The eight-frame crawl, boiling clouds | CK-1 | 2.08d |
| **MS-22** | **See-through things have one order.** Panes are sorted within a vehicle by its own geometry. Smoke, spray and glass overlap through an order-independent blend, so no two swap | Windows and smoke swapping places as you walk round | CK-2 | 2.08d |
| **MS-23** | **A bad number is counted, never hidden.** Each pass that writes light counts values that are not finite before any limit is applied | Black or white squares that come and go | CK-9 | 2.08a |

---

## 4. The checks

All are part of `kn-visual-check` (`rendering.md` §3.7), a tool with no Bevy in it, and `kn-play`. None runs in
`just ci`; `just flicker` is run by hand and by the agent player (`CLAUDE.md`, "The loop must stay fast"). CK-3 and
CK-5 have a few small unit tests of their own arithmetic, which do.

| # | Check | How | Bar |
| --- | --- | --- | --- |
| **CK-1** | **The still test** | Hold the scene and the clock. Record 64 frames in a row from an unmoving camera | **Until a temporal filter exists: every frame identical to the last, bit for bit.** With one: §4.2 |
| **CK-2** | **The glide test** | The same held scene; the camera slides and turns slowly along a fixed path; 96 frames in a row | No steps, no black patches; from 2.08d, the second difference after moving each pixel back by its motion vector |
| **CK-3** | **The mesh check** | Every mesh handed to the renderer in a check run: finite points, indices in range, no zero-area triangle, unit normals facing with the triangle, tangents valid, joined edges truly joined, no T-joints on pieces marked closed, no triangle stretched over 1.5 times its rest length unless its body says so | None |
| **CK-4** | **The pose check** | Each frame, each mesh's drawn transform against the solver's pose at that frame's moment, both in `f64`; and its last transform against last frame's | Within 0.05 mm + 1 part in 10⁶ of the camera's distance, 0.001° |
| **CK-5** | **The coplanar search** | Over all pairs of meshes of different paint in a scene (two materials alike in every field are one paint), find triangles within 1° of parallel that overlap and lie closer than MS-6 allows. Run at bake time for the world | None, or a gap written down with its reason |
| **CK-6** | **The pop test** | A dolly from 5 to 400 m and back past each family, on the glide's detectors, plus each level drawn against the next at its switch distance | `rendering.md` §3.7 check 5 |
| **CK-7** | **The life check** | Break, mend, spawn, remove, and rebuild 1,000 times; count drawn meshes, bodies, GPU buffers and one-frame gaps | Counts return to the start; no gaps |
| **CK-8** | **The culling twin** | Draw a frame normally and with all culling off | Identical, but for a stray pixel where two surfaces cross: they are drawn in another order |
| **CK-9** | **Bad numbers** | Count non-finite values per pass on the GPU | 0 |
| **CK-10** | **The far twin** | Draw the same scene at the origin and moved 60 km away, by whole steps of the anchor's grid | Identical, but for a stray pixel: 60 km out a place is rounded at 7 pm |
| **CK-11** | **The moving test** | Every mechanical motion the solver holds against what is drawn of it, from inside and in two pictures a known number of frames apart (§4.4) | Each seen mover moves as its physics does; none stands still, and none moves on its own |
| **CK-12** | **Nowhere** | From inside, every picture: a drawn mesh whose place is not finite, and a panel's line with a number that is none (`NaN`, `inf`) | None |

### 4.1 The flicker test, now, on every lab (step 1.43)

It needs only what is on `main`: labs, the offscreen picture and `kn-play`.

**Built** (`decisions.md` §532): `tools/kn-visual-check`, `kn-lab-flicker`, `kn-agent`'s `record` and `together`.

1. **`just flicker [lab] [bench]`** starts each lab in agent mode, opens each bench, lets it run two seconds, then holds
   it. Holding is a key every lab shares (`Space`), and `F4` clears the panels, so the agent player still does only what a
   person can.
2. **The game must be the one in hand** (`decisions.md` §1324). `kn_play::Game::start` refuses a `target/debug/kinetic`
   that was built before the newest `.rs` or `Cargo.toml` under `crates`, `tools` or `apps`, and names the file and what
   to build; `--old` starts an older build on purpose. `just flicker` builds `-p kinetic` itself, so it never meets the
   refusal; a hand-rolled script that builds only the tools would otherwise film this morning's labs.
3. **The command `record {frames, path}`** saves each of the next frames in a row. It returns only pictures, like
   `screenshot`, so it keeps the agent player's rule. The run keeps the steady clock: exactly one sixtieth of a second a
   frame, however long saving takes, and every command on a counted frame, so a bench is held at the same moment each
   time.
4. **Three clips a bench:**
   - *still*, 64 frames, everything held;
   - *glide*, 96 frames, everything held, the camera moving 2 m and turning 10° (the lab's own fly keys);
   - *running*, 96 frames, the bench alive, the camera still, for the pose check and for black patches.
5. **Two places:** at the origin, and with the whole lab standing 60 km away (CK-10). It is moved by whole steps of the
   anchor's grid, so the two must be the same, on the still clip and the glide.
6. **The report** lists faults worst first, with the frame number and its cut-outs before, at and after. Clips are kept
   with `--keep`. The build stamp is masked.
7. **The bar at rest is exact.** Labs use no temporal filter and no noise, so a held scene must give identical frames.
   Any difference has a cause, and it is found before anything is built on top.

Every new lab joins by being in the lab list (`apps/kinetic`), and says which keys show each of its benches (its
`benches.rs`), read from the same lists its keys step through; `kinetic --benches` prints them.

**The detectors while there is no temporal filter** (`kn-visual-check`'s own docs have the arithmetic). Each is tested on
films made by hand, and on **the flicker lab** (`--lab flicker`), whose first bench is clean and whose other five have one
fault planted each. `just flicker` fails if a planted fault is missed or anything else is seen there.

| Name | What it is | How it is seen | Planted as |
| --- | --- | --- | --- |
| *unsteady* | A held scene changes | Two frames of the still clip differ in any pixel | — |
| *flash* | There, or gone, for one frame | A pixel outside the range of the nine round the place it moved from, in the frame before and in the frame after; or the same of the two frames round it. On a running bench the picture must be as it was before; one marked as sweeping (`Bench::sweeps`), whose blades go past in steps wider than themselves, is not searched as it runs | A mesh taken away a frame before its next is there; a body drawn half a metre aside for one frame |
| *boil* | A surface that shows something else every frame | Flashes in one place on four frames; or a block that fits neither neighbour and is not on the way from the one to the other, as the view through a narrow slot is | Two boxes with their tops in one plane |
| *step* | A change that stays, though only the camera moved | What a frame has and the one before had not, or the other way round, filling a square wider than the most any two things moved apart: a moving edge can uncover no more | — |
| *hole* | A value that is not a number | A speck of pure black with bright pixels all round | A lamp of 2 cm whose light is not a number |
| *far* | Placed in single precision too soon | The far clip differs from the near one in any pixel | A block placed as every lab once placed everything |
| *culled* | Something in view left out for being out of view (CK-8) | The clip drawn with no culling (`kinetic --uncull`) differs from the near one in any pixel | — |

**From inside the run** (`kn-look-check`, step 1.44): the run without culling is also started with `--check FILE`, and writes
what a film cannot show: a mesh that is not whole (CK-3: points, indices, areas, normals; joined edges and stretch come
with 2.08b's dents and hoses), a drawn thing that is not where its lab put it or that nothing placed (CK-4), two surfaces
of different paint in one plane over more than a square centimetre of a held scene (CK-5), and how many meshes there are
in each picture, which must be the same after the bench is built again five times (CK-7). The agent player has no part in
it. Each has a unit test with its fault made on purpose.

**As built** (`decisions.md` §659): `just flicker --played [lab] [bench]` presses every key on the bench, twice each, and looks at
what each leaves: the game's end, an error, a held picture that changes, a running one that flickers. A picture that shows under
1 % of anything but its background is a fault too (`empty`).

A bar, a rope or a mast under 0.4 m across is drawn at least 1.3 pixels wide (MS-19, `kn-shell` `slim.rs`, `decisions.md` §676),
though not faded for it: a lab's paints are not see-through.

A change one pixel wide is not reported: a face seen edge on comes and goes between a pixel's four samples as the camera
slides, which is MS-19's to cure (2.08c).

### 4.2 Bars once a temporal filter is on (from step 2.08d)

The detectors of the first game, rebuilt from their definitions, which are plain arithmetic on frames:

| Detector | Definition | Bar |
| --- | --- | --- |
| Flicker | Mean of `\|f(k) − (f(k−1) + f(k+1)) / 2\|` over a 40-pixel cell, levels of 255 | < 0.15 on hard surfaces and sky, < 0.5 on leaves and water that is held |
| Dots | A pixel over 25 levels from both the frame before and after, with two neighbours doing the same | 0 clusters |
| Black patches | 16 or more pixels in a cell under a quarter of their own median for 1 to 10 frames | 0 |
| Steps (camera moving) | A 3 × 3 patch that changes over 20 levels in one frame and under 6 in the frames on either side; 9 or more in a cell | 0 |

These sit beside `rendering.md` §3.7's check 4, which stays the measure for reprojected motion. **CGVQM** (Intel Labs
2025), a published full-reference measure of rendered-video faults, is tried at 2.08d against a supersampled
reference, if its code's licence allows; the page we read does not state it.

### 4.3 The sweep of conditions (from step 2.08d, whole from 3.13l)

Most of the first game's faults needed a certain hour or weather. So the sweep is every view × six hours (dawn, noon,
golden, dusk, full moon, no moon) × six weathers (clear, broken cloud, overcast, rain, fog, snow) × Low, High and
Ultra × filter on and off. The agent player's nightly run takes a random tenth; a phase gate takes all of it. A fault
once found stays in the sweep as its own condition.

### 4.4 The torture bench (step 2.08a)

One lab bench holds every classic trigger in one view, so that a new pass meets them at once: a slanted fence and power
lines, chrome bolts, a striped road seen edge-on, a wall the sun grazes, a screen in a bezel, two panes with smoke
between, a wheel at speed, a dented panel, a hose being bent, leaves in wind, lamps at 1 km, a terrain ring boundary.
Each new kind of surface or effect adds its own trigger there in the same change that adds it.

### 4.4 The moving test, CK-11 (`PLAN.md` §14.2, §14.5; owner, 2026-12-22)

Two pictures alone cannot say that everything moves: a part nobody listed is not missed, and a smooth shaft, or a gear turned
by a whole tooth between them, looks the same still. So the list comes from the solver, and the pictures only confirm it.

1. **The list is the physics' own.** Each frame the run lists every motion the solver holds: bodies that turn or slide against
   what carries them, joint angles and rates, crank angle and valve lift, belt, chain, track and rope travel, drum turns, rods,
   spools and plungers, clutch plates, springs, hoses and shafts that wind up, bend or stretch, rotors, propellers, fans,
   impellers and turbines, motor and alternator rotors, brake shoes, pedals and levers. A machine family adds its kinds
   in the change that adds it, and a kind of motion with no drawer named for it fails the run.
2. **From inside, every one of them.** Between two frames each mover's drawn part has moved by what its physics did: within 0.1° or
   0.1 mm, or 1 % of the motion where that is more. It fails a mover with nothing drawn where a person would see it (in the
   cutaway for what is inside), one that stands still or lags, one that runs backwards or at another ratio, and any drawn part
   that moves with no mover behind it. The motion must be seen, not only be in the numbers: the part has a mark, a tooth,
   a spoke or a lump off its axis at least two pixels wide at the distance the part is looked at.
3. **In the pictures, one of each kind.** From the turntable or the bench, two pictures `N` frames apart, `N` chosen from the solver's
   rate so that the part turns between an eighth and three eighths of its own repeat (a tooth, a blade, a link), slowed by
   the simulation's clock where one frame is more than that. The part's patch must differ from itself, and match itself
   turned back by the solver's amount to within a pixel.
4. **At rest too.** With the machine stopped, stalled, declutched or its belt off, nothing past the break moves.
5. **Far off.** At each level of detail a part drawn wide enough to see it move (its mark two pixels wide) still passes; past that it
   may be merged.
6. **It must be able to fail.** The flicker lab gets a bench with one of each planted: a shaft that stands still, a gear at the wrong
   ratio, a belt that runs with its engine stopped, a smooth roller with nothing to see it turn by. The run fails if any is missed.

What it needs from the renderer is one hook: which mover each moving mesh stands for. It comes with 2.08a, runs on the labs'
machines from 2.09, on every family from 2.10, and on every machine in the world from Phase 3.

---

## 5. What a developer does

1. Before a visual change: `just flicker` on its lab, clean.
2. After it: the same, plus the torture bench. A pass that adds a flicker is not merged, however good it looks.
3. A fault is fixed at its cause. Blurring it, lengthening the history or switching an effect off by distance is not a
   fix; the first game's records show how long those take to unpick.
4. When the owner sees a flicker the checks missed, the check is fixed first, then the fault.

---

## 6. Cost

- The checks cost nothing in play: recording, pose checks and mesh checks are compiled into check runs only.
- MS-1 and MS-2 cost one `f64` subtraction and one blend per drawn body, already counted in `rendering.md` §3.5's
  extraction.
- MS-11 keeps two copies of a mesh for up to three frames while it swaps, inside §3.6's staging pool.
- MS-22's order-independent blend is the one new GPU cost. It draws at half resolution inside the transparents' row
  (1.10 ms), and is measured at 2.02a. If it does not fit, glass is sorted and only smoke and spray use it.
- How long a full sweep takes is not known until 1.43 measures it.

---

## 7. Decisions, with reasons

| Decision | Why | Turned down |
| --- | --- | --- |
| Build the test before the renderer, on today's labs | Today's pictures have no filter or noise, so the bar can be "identical", the strictest there will ever be | Waiting for 2.08, as `rendering.md` had it |
| Compare frames, not opinions | Faults lived in some weathers and some frames only | Screenshots by eye, which passed for weeks |
| Camera-relative `f32`, not `f64` on the GPU | Metal has no `f64` in shaders; subtracting first gives 0.015 mm near the camera, and Unreal 5 also recommends camera-relative space for this | Emulated double precision everywhere |
| Two-step blending, one frame's quarter behind at most | Steady motion at any display rate. The delay is under one 240 Hz step, 4.2 ms | Extrapolating ahead, which overshoots at impacts |
| Material layers, not stacked meshes | Removes the cause instead of choosing a gap | Depth bias, which moves the fight to another distance |

---

## 8. References

- Akeley, K., and Su, J. (2006). *Minimum Triangle Separation for Correct z-Buffer Occlusion*. Graphics Hardware.
- Persson, E. (2012). *Graphics Gems for Games* (phone-wire anti-aliasing). SIGGRAPH Advances in Real-Time Rendering.
- Kaplanyan, A. S., Hill, S., Patney, A., and Lefohn, A. (2016). *Filtering Distributions of Normals for Shading
  Antialiasing*. HPG.
- Karis, B. (2014). *High Quality Temporal Supersampling*. SIGGRAPH Advances.
- Strugar, F. (2009). *Continuous Distance-Dependent Level of Detail for Rendering Heightmaps*. JGT 14(4).
- Dudash, B. (2012). [*My Tessellation Has Cracks!*](https://developer.download.nvidia.com/assets/gamedev/files/gdc12/GDC12_DUDASH_MyTessellationHasCracks.pdf) GDC.
- Epic Games. [*Large World Coordinates Rendering in Unreal Engine 5*](https://dev.epicgames.com/documentation/en-us/unreal-engine/large-world-coordinates-rendering-in-unreal-engine-5) (read 2026-12-22).
- Remedy (2024). [*How Northlight makes Alan Wake 2 shine*](https://remedygames.com/article/how-northlight-makes-alan-wake-2-shine) (order-independent transparency at three resolutions).
- [*CGVQM+D: Computer Graphics Video Quality Metric and Dataset*](https://arxiv.org/html/2506.11546v1), Intel Labs, 2025.
- SIGGRAPH [Advances in Real-Time Rendering 2025](https://advances.realtimerendering.com/s2025/index.html) (adaptive
  voxel-based order-independent transparency).
- Bevy 0.20.1 source: `bevy_camera` `visibility/mod.rs` (`calculate_bounds`), `projection.rs`; `bevy_render`
  `render_asset.rs` (`RenderAssetBytesPerFrame`); `bevy_anti_alias` `taa/mod.rs`.
- The first game's decision records 0028 and 0255 to 0273.
