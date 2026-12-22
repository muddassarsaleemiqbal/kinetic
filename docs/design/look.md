# The look: what "the best looking game" means, and how we get there

The art direction and the master of the look designs. The techniques stand in [`rendering.md`](rendering.md) and its
parts; these documents say what each thing should look like, fill what the techniques lack, and say how we know it is
good enough. The build steps are in [`../roadmap/look-and-sound.md`](../roadmap/look-and-sound.md).

The owner's words (2026-12-21): "the graphics of game, the sound design i want it to be the best looking game
graphically, with sea water phyiscs, sky, sun clouds, god days, terrain, basically everyingh + really extremely good
looking each part thoughtfully design + other things as well add these to plan as well". And on the first game: "the
previous game biggest thing that put me off was meshes acting wierd and we were not able to fix it properly", "they
flciekred".

**Clean-room rule** (`CLAUDE.md`). Other games are looked at to measure the gap. Nothing is copied, traced or
colour-picked from them. Methods come from public papers and talks, each named where it is used.

| Document | Covers |
| --- | --- |
| **[`look-stability.md`](look-stability.md)** | **Meshes that never flicker: 23 rules, 10 checks, the flicker test. Read first; it outranks the rest** |
| [`look-sky-water.md`](look-sky-water.md) | Sky, sun, moon, stars, clouds, god rays, rain, snow, fog, storms, wind; sea, shore, rivers, wakes, under water |
| [`look-land.md`](look-land.md) | Terrain, soil, mud, tracks, rock, plants, roads, town, buildings, work places, animals |
| [`look-machines-people.md`](look-machines-people.md) | Vehicles, paint, glass, screens, tyres, dirt, wear, dents, breakage; people; smoke, dust, fire, sparks, spray, debris |
| [`look-light-camera.md`](look-light-camera.md) | Bounced light, shadows, reflections, night, exposure, colour; the path-traced reference and photo mode; cameras, replays; the interface |
| [`sound-direction.md`](sound-direction.md) | What it should sound like, part by part |
| [`assets.md`](assets.md) | Everything we must make or fetch, from where, under which licence, and what would cost money |

---

## 1. What "best looking" means here

Not the most effects. A game looks best when a glance says "that is a real place", a long look finds more, and nothing
ever breaks the spell. In this order:

1. **It holds still.** No flicker, no pop, no swimming. One flashing mesh undoes everything else.
2. **The light is right.** Real sun, sky and lamps in real units, bounced, with real exposure. Right light on plain
   shapes beats fine shapes in wrong light.
3. **Everything is caused.** Mud is on the wheel because the wheel was in mud. The lamp dims because the battery is
   flat. The smoke is black because the turbo has not caught up. **This is where Kinetic can beat every other game**:
   they paint what we calculate.
4. **Detail has a reason**, at every distance, and it is dense where the player works.
5. **It belongs together.** One place, one palette, one scale, one hand.

### Where we aim to win, match, and stay honest

Each part is scored at every gate by the same scale: 0 missing, 1 stand-in, 2 believable, **3 as good as the reference
games, 4 better than them**.

| Part | Target at the slice (High) | Final target | Why |
| --- | --- | --- | --- |
| Steadiness (no flicker, no pops) | **4** | **4** | It is a rule and a test, not a feature |
| Soil, mud, tracks, digging | **4** | **4** | The ground is solved, not painted |
| Machines: detail, wear, movement | **4** | **4** | Built from real parts; the camera lives there |
| Damage and breakage | 3 | **4** | The structure solver knows how each piece failed |
| Smoke, dust, leaks, sparks | 3 | **4** | Fed by the real engine and fluid |
| Night and electric light | 3 | **4** | Every lamp is on a real circuit |
| Weather and its marks | 3 | **4** | One weather moves everything |
| Sea and shore | 3 | 3 to 4 | The waves that push the boat; the shoreline is hard |
| Sky, clouds, god rays | 3 | 3 to 4 | Known methods, tuned with care |
| Terrain and distance | 3 | 3 | Good methods; the best games have hundreds of artists |
| Plants | 2 to 3 | 3 | The heaviest load for this GPU |
| Town and interiors | 2 to 3 | 3 | Much content; density comes with time |
| Bounced light at 60 fps | 2 to 3 | 3 | A base M4 has about a third of a PlayStation 5's compute |
| People's faces | 2 | 2 to 3 | The hardest thing for a small team; planned around |

**The honest limit.** On the owner's base M4 at 60 fps, High is last-generation console rendering at a very high
standard of art (`rendering.md` §9.2 point 5). The photographic look is Ultra: 60 fps on M4 Max, about 25 fps on the
base M4, and photo mode on every Mac. We win on causes, steadiness, light and care, not on raw power.

---

## 2. Art direction

- **The feeling.** A working island in the Atlantic. Salt, diesel, wet granite, big weather, small warm lights.
  Beautiful because it is true, not because it is posed.
- **Light first.** Every place is judged first in plain grey materials under its real light. If it is dull in grey,
  colour will not save it.
- **Colour.** Muted, natural ground: granite greys, slate blue, field greens that lean yellow, heather, wet sand. Strong
  colour belongs to people's things: a yellow digger, a red buoy, a blue door, a warning lamp. So the eye goes to
  what matters.
- **Three scales everywhere.** A clear big shape, a middle layer, and fine detail that rewards coming close. If one is
  missing, the thing looks fake at that distance.
- **Nothing is new.** Every surface has been rained on, driven over, mended or leaned against. New things are rare, and
  noticeable.
- **Weather is the mood.** We never tint the screen. We change the weather.
- **Leave room.** Empty moor, open sea and quiet lanes make the port and the storm count.
- **Never:** lens dirt, heavy vignette, coloured fringes, teal-and-orange grading, glowing outlines in the world, wet
  streets without rain, god rays in clean air, cloned rocks side by side.

---

## 3. What we measure against

**Photographs decide.** Each part has a reference board of 6 to 12 photographs of real things, our own or freely
licensed ([`assets.md`](assets.md) §3), in several lights and at several distances.

**The four games the owner chose** (`PLAN.md` §25) set the level, looked at only to measure the gap:

| Game | What it is best at, for us |
| --- | --- |
| Red Dead Redemption 2 | One light through sky, cloud and fog; mud and snow; weather as mood |
| Death Stranding 2 | Terrain at every distance, rivers and floods, materials in clear light, wind and grains in the sound |
| Microsoft Flight Simulator 2024 | Sky, cloud and distance from the air |
| Forza Horizon 5 | Paint, glass, wet roads, open-world colour; engine sound in space |

Three more are watched for how they were made, since their makers have published it: Alan Wake 2 (plants, glass and
smoke in one order), Assassin's Creed Shadows (bounced light and one shared wind) and Ghost of Yōtei (dense plants,
cloud rays).

**Three tests of "good enough"**, used all through these documents:
1. **The machine's test:** stability checks, numbers against a formula or a path-traced ruler.
2. **The one-glance test.** Ten pairs, our picture and a photograph of the same kind of thing, matched in size and
   exposure, each shown for two seconds in random order. The viewer picks the photograph. Eight or more right means
   ours is still given away; seven or fewer passes. Between gates a fresh agent session that has not seen the work
   takes it; at gates, the owner does.
3. **The owner's eye.** Final, at each gate.

---

## 4. How one part gets made

The first game added features and hoped. Here each part goes through the same seven stages, and none is skipped:

1. **Board**: photographs, five words for the feeling, the real physics behind it.
2. **Grey**: shape and light only, in its lab.
3. **Surface**: measured materials, one at a time, against the board.
4. **Cause**: joined to the simulation; no hand-set value is left where a solved one exists.
5. **Still**: `just flicker` and the torture bench are clean (`look-stability.md`).
6. **Cost**: inside its row of `rendering.md` §3.4 at High, on the M4, hot.
7. **Judged**: scored on §1's scale beside its board. The lowest score in the game is worked on next.

---

## 5. Tiers

`rendering.md` §2.1 governs. Two rules are added:
- **Every tier obeys every stability rule.** Low is plainer, never less steady. The first game was clean at High and
  flickered at Ultra; each tier is therefore tested by itself.
- **Reduce size before kind.** A lower tier uses fewer steps, fewer things and a smaller picture, but the same method,
  so the look keeps its character.

What the base M4 cannot do at 60 fps, and where it goes instead: path-traced light → photo mode and M4 Max; clouds as
full volumes → near an aircraft only; the thrown breaker, live reflections in every mirror, volumetric hero smoke →
Ultra; strand hair → left out.

---

## 6. More beauty shots

`rendering.md` §4.1 has twelve. The owner's new list needs six more, captured and signed off the same way:

| ID | Shot | Proves | First due |
| --- | --- | --- | --- |
| **BS-13** | Sun through broken cloud over the bay, from the cliff | God rays at every size, moving cloud shadows, sea at distance | Phase 3 gate |
| **BS-14** | A gale on the cliffs, breakers and spray, lightning far out | Shore, storm light, spray, wind on everything | Phase 4 gate |
| **BS-15** | Under the quay with a torch, a hull above | Under water, light nets, silt | Phase 4 gate |
| **BS-16** | A crashed car at the roadside, at 1 m | Dents, torn metal, glass, leaks | Phase 3 gate |
| **BS-17** | Full moon, a farm in a power cut, the lit town beyond | Moonlight, night eyes, real circuits, stars | Phase 3 gate |
| **BS-18** | Hands on the wheel, rain on the windscreen, dusk | Hands, glass, water on glass, dashboard light | Phase 3 gate |

Each shot is also a ten-second clip, because most faults only show when something moves.

---

## 7. Decisions, with reasons

| Decision | Why |
| --- | --- |
| Stability outranks beauty, and its tests are built first | The owner's strongest complaint, and the first game's records show why it was never finished |
| Photographs first, games second | A photograph cannot teach us another game's mistakes, and it is clean-room safe |
| Everything caused by the simulation | The one thing no rival can copy quickly |
| Detail goes to machines, soil and hands first; faces last | It is where the player looks, and where we can win |
| One grade, one tone curve, one palette | Mixed sources look like one world |
| A path-traced ruler from Phase 2 | Turns "looks a bit off" into a number |
| No new crates | The parts fit the renderer's crates in `rendering.md` §6.1; the checks fit `kn-visual-check` and `kn-play` |

## 8. For the owner to choose

Nothing waits on these; the plan's default is written after each. Details and what each would buy are in
[`assets.md`](assets.md) §6.
1. **Paid scans or heads** for people and plants. *Default: none; free and own work only.*
2. **Your own photographs** of machines, mud, rust and stone, taken on your phone. They are the best references there
   are, and entirely ours. *Default: free pictures.*
3. **The composer** (already CP-14).
4. **Which Mac is the promise.** High at 60 fps on the base M4 stays the target. *Default: unchanged.*

---

## 9. Sources and what was checked

- Links in these documents were read on 2026-12-21 and 22, some through stored copies whose dates are given. Papers
  named without a link are cited from memory. The step that builds on one opens it first and corrects this design if
  it differs.
- Every millisecond here is an estimate until step 2.02 measures it on the M4.
- Kojima Productions on Death Stranding 2, and reviews of it: [GamingBolt's analysis](https://gamingbolt.com/death-stranding-2-ps5-graphics-analysis-a-true-current-gen-visual-showcase).
- The first game's records: its decision records 0028 and 0255 to 0273, its art guide and asset plan. It is the
  owner's own work, archived and read-only.
