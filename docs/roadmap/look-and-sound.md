# Roadmap: the look and the sound

Part of [the build roadmap](../roadmap.md); read its "How to read a step" and "Done, for every step" first. This page
breaks the look and the sound into steps with their order, dependencies and checks. The designs are
[`look.md`](../design/look.md) and its parts, [`sound-direction.md`](../design/sound-direction.md) and
[`assets.md`](../design/assets.md).

**A letter means a part of the numbered step** (3.13d is part of 3.13), so every older reference to 3.13 still holds.
1.43 and 1.44 are new steps. The order is the core's: building the look starts in Phase 2 as before. Only the two
checks at the top come sooner, because they need nothing that is not on `main` today.

Sizes are first estimates in the roadmap's relative agent-days, not calendar time.

---

## 1. At a glance

| Phase | Steps | What the owner sees at its end |
| --- | --- | --- |
| 1 | **1.43 the flicker test, 1.44 meshes that hold still** | Every lab steady, near and 60 km from the origin |
| 2 | 2.02a, 2.02b, **2.08a to d**, 2.10a, 2.18a | Machines you want to look at, under a real sky; a drive-by with eyes shut |
| 3 | **3.13a to l**, 3.02a, 3.21a to d | The slice in every weather: sea, sky, clouds, god rays, land, town, night, and its sound |
| 4 | 4.02a, 4.02b, 4.04a | The same across the island; photo mode's path-traced stills |
| 5 | 5.17a, 5.18a, 5.20a | Flying through cloud, breakers that throw, a crane that groans |
| 6–7 | 6.07a, 7.03a | Replays that cut themselves; bright-display output |

**The three risks tried first**, before anything rests on them:
1. *Flicker*: 1.43, now.
2. *Does it fit the M4?* 2.02 with 2.02a measures the heavy new parts together: long light shafts, order-independent
   smoke and glass, a fire close up, a mirror, sea and weather at once.
3. *Does synthesis sound real?* 2.18a readies recorded grains before the first listening gate that could need them. The
   engine (3.02) is heard by the owner before the world's sound is built on the same methods.

---

## 2. Phase 1: hold still

### 1.43 The flicker test, on every lab

- **Builds:** in `kn-agent`, `kn-agent-host` and `kn-play`, the `record` command with a fixed clock; `Space` as hold on
  every lab; the lab-wide 60 km offset; `kn-visual-check` (tool 40) with CK-1, CK-2, CK-9 on frames, CK-10, and the
  report; `just flicker [lab] [bench]`.
- **Status:** built (`decisions.md` §532, §821); the faults it finds are filed as they come. One is open: a crane's lattice boom
  far off (#158), which waits for Phase 2's levels of detail.
- **Implements:** `look-stability.md` §4.1. **Needs:** nothing beyond `main`. **Touches no core crate**, so it can run
  beside any Phase 1 step.
- **Done when:** the test runs on all ten labs and every bench of each; its own detectors catch five planted faults (a
  coplanar pair, a one-frame gap, a jumping body, a not-a-number pixel, a far-off shake) and pass a clean scene; each
  fault it finds on `main` is an issue with its crop; the time a full run takes is written down.
- **Expected to find** (from reading the code): shaking far from the origin on every lab; the terrain and traction
  labs' ground blinking as it is rebuilt.
- **Size:** M, **2–3 agent-days**. **Owner can try:** `just flicker`, and the report page.

### 1.44 Meshes that hold still

- **Builds:** in `kn-shell`, the one function that places a mesh (MS-1), the blend between two solver steps for bodies
  and camera (MS-2, MS-3), swap-in for rebuilt meshes (MS-11), and one owner of drawn bodies (MS-12); every lab moved
  onto them; in `kn-visual-check`, CK-3, CK-4, CK-5, CK-7 and CK-8; `kn-guard`'s refusal of stray `as_vec3()` on world
  poses.
- **Status:** built (`decisions.md` §540); on the cloud machine's software renderer `just flicker` has gone through every
  lab's benches and the faults it found are cured (§540, §826, §885, §888) or are #158; a bench built since is filmed by whoever builds
  it. The owner's M4 is to come.
- **Implements:** `look-stability.md` §3.1 to 3.4. **Needs:** 1.43.
- **Done when:** **`just flicker` is clean on every lab at the origin and 60 km out: a held scene gives identical
  frames, bit for bit, on the owner's M4**; CK-3 to CK-8 clean; a truck driven at 100 km/h moves evenly at 60 and at
  an uneven frame rate; each lab's step time unchanged.
- **Size:** M, **2–4 agent-days**. **Owner can try:** any lab. Nothing should shake, blink or be left behind.

**Phase 1's exit (1.42) now includes both.** From here `just flicker` is part of "played clean" for every lab.

---

## 3. Phase 2: machines, light and the first sounds

| Step | Builds | Needs | Done when | Size |
| --- | --- | --- | --- | --- |
| **2.02a The heavy parts, measured** | With 2.02: stand-ins at real cost for the long-shaft pass, order-independent blend, a close fire, a mirror and a vehicle's reflection cube; sea, storm and town in one frame | 2.02 | Each has a measured time on the hot M4 and a decision (keep, reduce, or Ultra only) in `rendering.md` §3.4 | S, 1 |
| **2.02b The path-traced ruler (spike SP-7)** | Bevy's Solari on the M4: a still of the lab scene gathered over many frames, with lamps as glowing lenses; MetalFX's denoiser and made frames tried through `kn-platform-mac` | 2.02 | A reference still of the workshop box agrees with a hand-checked furnace test within 1 %; or the small CPU tracer is chosen. Denoiser: works or not, with its cost | M, 2–3 |
| **2.08a Frame, depth and the torture bench** | Our passes on reversed depth, ringed buffers, bad-number counters, stand-ins while shaders compile; `--lab render` with `look-stability.md` §4.4's bench | 1.44, 2.02 | MS-7, MS-13, MS-23; the bench clean without a temporal filter | M, 2–3 |
| **2.08b Surfaces and geometry** | `KineticSurfaceExt`, three-layer paint, measured metals, baked sky-visibility; merged chunks, levels of detail with bands and fades, dents with rebuilt normals | 2.08a, 2.05 | Material spheres within FLIP 0.05 of the ruler; MS-4, MS-6, MS-10, MS-14, MS-15; CK-6 | M, 2–4 |
| **2.08c Sun, lamps and shadow** | Sky coupling, pinned sun shadows with soft edges, contact shadows by MS-18, lamps from circuits, budget fades | 2.08b | A grazed white wall and a moonlit one clean on the still test; MS-16 to MS-19 | M, 2–3 |
| **2.08d The picture** | True motion vectors for everything, the temporal filter and MetalFX by MS-20 and 21, glass and smoke order, exposure, AgX, bloom; the condition sweep's machinery; `just beauty` | 2.08c, 2.02b | §4.2's bars on every lab and the torture bench, at every tier, filter on and off, with MetalFX | M, 2–4 |
| **2.10a The asset door** | Manifest, licence list, surface, mesh and sound checks; the first 20 fetched surfaces; reference boards for the Phase 2 families and the five work places | 2.08b | `assets.md` §7's checks refuse a planted bad file of each kind | S, 1 |
| **2.17 Sound runtime** | As written, plus the wander every voice has (`sound-direction.md` §2) | — | As written | as 2.17 |
| **2.18a The grain bank and `just clicks`** | Grain storage and laying inside events; the first 12 grain sets with manifests; the sound twin of the flicker test | 2.17, 2.10a | A planted click, step and exact repeat are each caught; grains add no pitch of their own | M, 1–2 |

**The Phase 2 gate (2.24)** adds: the torture bench and all labs clean at every tier; scores for machines, paint and
steadiness on `look.md`'s scale beside BS-02, 07, 10 and 11.

2.08a to d replace 2.08's single size of 5–9 with 8–14.

---

## 4. Phase 3: the slice comes alive

### 3.13 The renderer's full look, in twelve parts

Each part follows `look.md` §4's seven stages, starts with its board, ends with `just flicker` clean, and gives the
owner something to look at. Parts on one line of the order can swap; the arrows cannot.

> 3.01 → **a** light → **b** sky and clouds → **c** fog and god rays → **i** weather on things → **k** night
> 3.08 to 3.11 → **e** ground → **g** roads and town, **f** plants
> **b** → **d** water. **b, c** → **j** smoke, dust, fire. **h** people any time after **a**. **l** last

| Step | Builds | Design | Done when | Size |
| --- | --- | --- | --- | --- |
| **3.13a Bounced light and reflections** | Probe light, occlusion, screen-space reflections and probes, the vehicle's own reflection cube, local lamp shadows, mirrors | `look-light-camera.md` §1 | Within 20 % of the ruler; no leak; BS-07 | M, 3–5 |
| **3.13b Sky, moon, stars, clouds** | Twilight, moon, stars, planets, clouds with rain curtains, near and far cloud shadows, rare sights | `look-sky-water.md` §1, §2 | §1 and §2's checks; an hour's front in a minute; glide at golden hour clean | M, 3–5 |
| **3.13c Fog and god rays** | The fog volume, the long-shaft pass to 16 km, fog banks with edges | `look-sky-water.md` §3, §4.3 | Shafts within 20 % of the ruler, present with the sun off screen, no seam at 240 m; BS-01, BS-13 | M, 2–3 |
| **3.13d Water** | Open sea without repeat, gusts, living foam, the shore wave, wet sand, rivers and falls, wakes, wading, under water | `look-sky-water.md` §5 | Whitecaps, glitter and breaking depth against their formulas; hull and wave agree; BS-03 | L, 4–7 |
| **3.13e Ground** | Terrain rings that meet, height-blended layers without tiling, near relief, scattered stones, the 1 cm track layer, cuts, spoil, rock and beach; the coplanar search over the bake | `look-land.md` §1 | Tread pitch within 2 mm; CK-2, CK-5, CK-6 over the slice; the one-glance test; BS-08a | L, 4–6 |
| **3.13f Plants** | Leaves near and cards far, light through leaves, bone wind, blade grass, constant density | `look-land.md` §2 | Each species beside its board; density within 5 % at every level; a wood walked clean | M, 2–4 |
| **3.13g Roads and town** | Road age and repairs, water stains, rooms behind windows on real circuits, dressing by use, the five work places | `look-land.md` §3 | BS-02; no two façades alike side by side; a power cut darkens the right windows | M, 2–4 |
| **3.13h People** | Hands, skin, eyes, clothes, idle life | `look-machines-people.md` §2 | Hands at 40 cm, people at 3 m, one-glance; BS-18 | M, 2–4 |
| **3.13i Weather on things** | Rain, drips, wetting and drying, windscreen water, wipers and mist, snow relief, drifting snow, frost, lightning | `look-sky-water.md` §4, `look-machines-people.md` §1.3 | Drying at the solver's pace; no rain under roofs; BS-05, BS-18 | M, 2–4 |
| **3.13j Smoke, dust, fire, sparks, leaks, debris** | All of the table in §3 of its design, each from its cause | `look-machines-people.md` §3 | Each row's check; BS-09a and b, BS-16 | M, 2–4 |
| **3.13k Night and colour** | Night eyes, lamp colours by age, the palette and albedo check over the whole slice | `look-light-camera.md` §1.4, §2 | BS-04, BS-17; the chart within ΔE 3 | S, 1 |
| **3.13l The whole sweep** | Every view × 6 hours × 6 weathers × every tier, filter on and off, by night runs | `look-stability.md` §4.3 | **Zero faults**, twice in a row; every part scored | M, 2–3 |

Together 29–50 against the old 12–20: that figure covered the techniques, and this covers what makes them good.

**If time runs short**, the order of what to finish is: a, e, b, c, d, i, g, j, f, k, h. **l is never cut.**

### Sound in Phase 3

| Step | Builds | Needs | Done when | Size |
| --- | --- | --- | --- | --- |
| **3.02a The engine's character** | Cylinder differences, bay and bonnet, shut-down and cooling ticks | 3.02 | `sound-direction.md` §3.1; joins gate L1 | S, 1 |
| **3.21a Weather and water** | Wind by place, rain by surface, drips, thunder with grains and echoes, surf from the drawn breaker, river, harbour | 3.13d, 2.18a | R11 to R13, S4; wave and boom within 50 ms at 10 m | M, 2–3 |
| **3.21b Living places** | Placed callers shared with the eye, town by hour and power, presence of people | 3.12, 3.13g | R14, R15; dawn, noon, dusk and night told apart by ear | M, 1–2 |
| **3.21c Mix and quiet** | The camera's ear, sound-picture timing, S6 and S7, the menu's room | 3.21a, b | Within 20 ms near the camera; S6, S7; the "three things at once" question | M, 1–2 |
| **3.21d Structure that talks** | Joint ticks and groans by load, travel through steel, panel pops, breaking in order | 1.29, 3.02 | Silent at steady safe load; which of two frames is nearer its limit, 8 of 10 | M, 1–2 |

These four are 3.21's own content, now 5–9 instead of 4–7.

**The Phase 3 gate (3.23)** adds: sixteen beauty shots (the twelve, BS-13, 16, 17 and 18), 3.13l's clean sweep, and
every part at or above its slice target on `look.md` §1's scale. Any part under target is shown to the owner as such.

---

## 5. Phases 4 to 7

| Step | Builds | Needs | Done when | Size |
| --- | --- | --- | --- | --- |
| **4.02a The look at 128 km** | Far colour and horizon maps, 64 km cloud shadows, vapour trails, no repeat from the air; the sweep over every biome | 4.01 | Flown edge to edge clean; BS-14, BS-15 | S, 1 |
| **4.02b Photo mode's light** | The tracer gathering behind the photo camera; tried live with MetalFX's denoiser on larger chips; "Cinematic" if 2.02b allowed | 2.02b, 4.02 | A photo-mode still matches the ruler; the live form only if the flicker test is clean | M, 2–3 |
| **4.04a Sound across the island** | Coast, forest and town blends; forest scattering; far machines | 4.04 | Gate L4; no seam between biomes | in 4.04 |
| **5.17a Through the clouds** | The near cloud volume round an aircraft | 5.17 | In and out of a cumulus clean on the glide test, inside the cloud row's cap | M, 2–3 |
| **5.18a The thrown breaker** | The lip sheet, its spray and sound | 5.18, 3.13d | Beside footage of a surf beach; boats still agree with the drawn wave | M, 2–3 |
| **5.20a Big structures' voices** | S1 crane at its limit, S2 timber, S3 shed collapse, S5 harbour | 5.01, 3.21d | Gate L3: 70 or more each | S, 1 |
| **6.07a Cameras that film** | Mounted, placed and moving cameras; the automatic cut | 6.07 | A one-minute replay cut by the game that the owner would send to a friend | M, 2–3 |
| **7.03a Bright and wide displays** | High brightness and wide colour as an option | 7.03 | The same picture, brighter lamps only; the flash limiter obeyed | S, 1 |

---

## 5b. Rules for drawing's own speed (from `research/speed-tricks-2026-12.md`, 2026-12-26)

These bind whoever builds the look, and they are the drawing half of the user's word of 2026-12-25 that a trick is
welcome if the player will not notice it.

- **A screen, gauge or dial is not drawn while nobody looks at it.** Foundry's screen panels took up to a third of
  its frame's drawing time, and caching them into one atlas, re-rendering one a frame, moved its benchmark 27 to
  32 frames a second. Stormworks does the same. The rule is the user's own example, so it holds for every screen
  Kinetic ever draws.
- **What feeds a screen keeps running when something else depends on it.** A gauge that reads a pressure may stop
  being drawn; the pressure itself is a network's state and goes on being solved. Only the drawing stops.
- **A screen that comes back into view shows the state it would have had**, not a stale picture: it is redrawn
  from the current reading on the frame it is seen again, so nothing pops.
- **Near the player, nothing is cached or coarsened.** Foundry's atlas is used "only at far distances and smaller
  resolutions"; ours likewise, and what is near stays exactly as good as it is now.
- Nothing in these rules may change what the simulation computes, because the gate asks for the same bits on any
  machine whether or not anyone is watching.

## 6. What the owner is asked, and when

Nothing here waits before 2.24. The choices are in [`assets.md`](../design/assets.md) §6: own photographs and machine
recordings (free, welcome at any time), and four that would cost money and default to no.

| When | What is shown | What is asked |
| --- | --- | --- |
| 1.44 | Every lab, steady | Nothing; any flicker seen reopens it |
| CP-4 (2.02) | The heavy parts' real cost | Nothing new |
| CP-7 (2.24) | Four shots, the torture bench, scores | Is this the look? |
| CP-9 (3.02) | Engines, blind | How real? |
| CP-10, CP-11 (3.22, 3.23) | Sixteen shots, the sweep, the slice with sound | Sign-off, or what to fix |
