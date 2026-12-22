# Sound direction: what Kinetic should sound like

The sound's counterpart of [`look.md`](look.md). The engine, sources, propagation and mix stand in
[`sound.md`](sound.md) and its five parts; this document says what each thing should sound like, fills what they lack,
and says when it is good enough. Build steps: [`../roadmap/look-and-sound.md`](../roadmap/look-and-sound.md).

The owner's words (2026-12-21): "the graphics of game, the sound design i want it to be the best looking game … each
part thoughtfully design + other things as well".

**Clean-room rule** as in `sound.md`. Other games' sound is listened to, never sampled or copied.

---

## 1. Direction

**You can close your eyes and still know what is happening.** The load on the engine, the surface under the wheels, the
hose that is about to go, the weather an hour out: a good operator hears all of it before any gauge shows it. That is
Kinetic's sound, and no game that plays recordings can follow, because here the sound is made by the thing itself.

1. **Weight.** Big things are slow and low, and they arrive through the floor as well as the air.
2. **Close and far are different worlds.** Up close: grit, ticks, breath of air. Far: a soft shape, late, turned by
   wind.
3. **Room for quiet.** The strongest moment is the one after the engine stops: metal ticking as it cools, a lark, wind
   in wire. We protect these moments.
4. **Nothing cries wolf.** A warning sounds like a warning because nothing else does.
5. **Rough, not hi-fi.** Real machines rattle, wander in pitch and never repeat. Too clean sounds false. Listeners in a
   2022 study called synthetic thunder "a little too perfect to be real".
6. **Honest dynamics.** A crash is loud since the road before it was not.

---

## 2. The biggest risk, and the plan for it

All of our sound is synthesised, and v1 ships no recordings (`sound.md` §9.1). It is what makes §1 possible, and it is
also the biggest risk to how good it sounds. What public listening tests say:

| Sound | Result |
| --- | --- |
| Objects swinging through air, from physics (Selfridge, Moffat and Reiss 2017) | Rated as plausible as recordings for most objects |
| Thunder (Fineberg, Walters and Reiss 2022) | Recording 8.17 of 10, best synthesis 6.15, others 5.04 and lower |

So some families will pass by synthesis alone and some may not: **thunder, surf, birds, leaves, crowds and complex
breakage** are the ones to watch.

**Decision.** The rule stays: state decides pitch, rhythm and level. But the way out is made ready before it is needed,
so that a failed gate costs days and not a redesign:
1. **A grain bank from the start (step 2.18a).** Short pieces of recorded texture (gravel, splinter, spray, leaf, sheet
   metal, air) that synthesis can lay inside an event it has already shaped. Never a loop, never pitched to a speed.
2. **A family that fails its listening gate twice gets grains.** It is not tuned a third time.
3. **Where grains come from:** our own recordings first, then CC0, then the free Sonniss bundles, whose licence allows
   use inside a game without credit. All are listed with licences in [`assets.md`](assets.md) §5. The reference
   recordings of R17 stay separate and are still never shipped.
4. **Imperfection is a parameter.** Every voice has small, slow wander in pitch, timing and tone, sized from
   measurements of real machines and not from taste.

---

## 3. Part by part

*Sounds like* is the aim; *adds* is what this document puts on top of the existing design; *good enough when* is the
test. R-numbers are the scenes in `sound-runtime.md` §5.4, and S-numbers below are new.

### 3.1 Engines

- **Sounds like.** Each engine is a character. The pickup's diesel clatters cold and smooths out as it warms; it digs
  in and drops its note on a hill before the turbo answers. A genset takes a load like a person taking a punch. A V8
  is uneven at idle and a wall at full throttle.
- **Adds.** *Cylinder differences*: each cylinder's own small, steady error in fuel and compression, so idle has a
  beat that belongs to that engine and tells of its wear. *The engine bay*: bonnet open or shut changes tone, from the
  real opening. *After shutdown*: run-down, a last rock on the mounts, the fan, oil draining, then ticks as the
  exhaust cools, their rate from its real temperature.
- **Good enough when.** R1 to R3 at 70 or more in the blind test. With eyes shut, the owner can say in five clips out
  of six whether the engine is cold, idling, pulling or overheating.

### 3.2 Drivetrain, tyres and road

- **Sounds like.** Gears you can count by their whine, a clunk of slack when the pull reverses, a diff that hums on
  the overrun. Coarse tar roars, smooth tar whispers, wet tar hisses behind you, gravel spits into the arches, mud
  sucks and slaps, snow squeaks when it is cold and hushes when it is not. A bridge joint goes *tock-tock*, front and
  rear, at your wheelbase and speed.
- **Adds.** Stones thrown by the real tread hitting the real panel; water drumming in the arch in a puddle; ABS and
  spinning wheels as changes in slip, not samples.
- **Good enough when.** R9. Six surfaces told apart by ear, five of six right.

### 3.3 Hydraulics, air and electrics

- **Sounds like.** A pump's whine that tightens as pressure climbs, then the relief valve's scream at the end of the
  stroke. Air brakes that sneeze. A contactor's clack you feel, the transformer's hum behind the wall, a motor drive's
  song as a crane slews. A bad terminal that fizzes.
- **Adds.** *Pressure in pipes*: a valve shut fast knocks the line (water hammer, from the network's own pressure
  jump), and the knock is heard where the pipe is clamped. *The mains as a place*: in a power cut the hum, fridges and
  lamps' buzz stop, and you notice they had been there.
- **Good enough when.** R4, R7, R8. A player told "something is wrong with this machine" finds which of three faults
  it is by ear.

### 3.4 Structure: creaks, groans and breaking

The least designed part until now, and one of the most dramatic. The structure solver knows every joint's load, so a
frame can warn you.

- **Sounds like.** A crane near its limit speaks: ticks, then a groan as pins take up, then a long low complaint when
  the load swings. Wood cracks in small steps long before it goes. Sheet metal booms as it pops through. A weld lets
  go with one flat bang and the whole frame rings after it. Glass is a tick, then a rush of grains.
- **Adds.**
  1. **Talking under load.** A bolted, pinned or riveted joint slips in tiny steps as its load changes. Each step is a
     tick, and many close together are a groan, by friction models already used for bearings and brakes
     (`sound-machines.md` §9). Rate follows the change of load; loudness follows how near the joint is to slipping.
     **At a steady safe load a structure is silent**, so creaks always mean something.
  2. **The warning is physical**: below 60 % of strength almost nothing, from 80 % clearly. An operator can learn it.
  3. **Travel through steel.** A blow is heard first through the frame you stand on (about 5,000 m/s) and then by air.
  4. **Panels that pop**: a sheet that buckles through gives a boom set by its size and thickness.
  5. **Breaking in order**: the crack's snap, the ring of both halves, the fall, the settling dust and grit. The gaps
     between them come from the simulation, and they are what makes size.
- **Good enough when.** New scenes S1 (a crane taken to 95 % and back), S2 (a timber beam bent to failure) and S3 (a
  shed collapsing) at 70 or more. Listeners pick which of two lifts is nearer its limit, 8 of 10.

### 3.5 Impacts, loose things and tools

- **Sounds like.** Size and stuff at once: a spanner on concrete, a full drum, an empty drum. Rattles that belong to the
  thing left in the tray.
- **Adds.** Impacts take hollow or full from the real contents; a chain and a rope pile up instead of hitting once;
  tools have a grip, a bite and a slip.
- **Good enough when.** Ten dropped objects named by ear, seven of ten right.

### 3.6 Wind

- **Sounds like.** Wind has no sound of its own; the place gives it one. Hiss in pine, rush in oak, whistle at a door
  gap, moan in lattice, flap of a loose sheet, thrum in wire. It comes in gusts you hear crossing the valley towards
  you.
- **Adds.** The gust field the eye sees is the one the ear hears, late by its distance. Wind at the ears themselves,
  quieter behind a wall or in a hood.
- **Good enough when.** In S4 (a gust crossing field, trees and yard) sound and sight arrive together at each.

### 3.7 Rain, thunder and snow

- **Sounds like.** First drops, single and far apart, on the roof. Then density. Each roof, bonnet, leaf and puddle
  has its own voice, and under a tin roof you must raise yours. Near thunder tears, then booms; far thunder rolls
  round the hills. Snow takes the world away: closer, duller, your own breath.
- **Adds.** Gutters and drips that run on after the rain. Thunder's echoes from the real ridges. Because its test
  results are poor everywhere, thunder gets grains from the start.
- **Good enough when.** R11, R12.

### 3.8 Water

- **Sounds like.** A calm harbour slaps and clinks. Surf has three parts, and all matter: the boom of the break, the
  long hiss up the sand, the drag back through shingle. A river is a chord, higher over stones. Under water there is a
  low closeness; your own bubbles, a propeller from nowhere in particular.
- **Adds.** Each breaker's sound comes from the same wave that is drawn (`look-sky-water.md` §5.2), with its size and
  place along the beach, so a set can be heard coming. Shingle beaches rattle by stone size. Halyards, chains and
  fenders in a harbour move with the boats. Caves and slots boom from the swell inside.
- **Good enough when.** R13, plus S5 (harbour at night, no engine). Sight and sound of a breaker within 50 ms at 10 m,
  and rightly late further off.

### 3.9 Living things, town and people

- **Sounds like.** Dawn builds from one bird. Gulls argue over the quay. Cattle, a dog two farms off, bees in heather,
  a church bell that carries further in cold air, a shutter, a radio through a wall. A town at three in the morning
  has one car in it.
- **Adds.** Each caller is a placed thing you can walk up to and see (`look-land.md` §4). Town sound follows the hour
  and power: shops, school, market day. People are heard as presence (steps, work, a laugh, a cough). No words are
  recorded until gameplay needs them (`sound.md` §9.2).
- **Good enough when.** R14, R15. From sound alone the owner can tell dawn, noon, dusk and night.

### 3.10 Inside: cabs, rooms, workshops

- **Sounds like.** The door shuts, and the world steps back. A new cab is tight and low; an old one lets in air, rattles
  at one speed and squeaks at the dash. A workshop rings; a bathroom slaps; a barn full of straw is dead.
- **Adds.** *Seals age*: wind noise at the door grows with wear and dents. *Trim rattles* at the engine speed that
  shakes them, a different one in each vehicle. *Small rooms* take furniture and open doors into account.
- **Good enough when.** R10, R16.

### 3.11 Distance and landscape

- **Sounds like.** Far things are late, low and moving on the wind. Upwind you hear nothing; at dusk over cold water you
  hear a voice across the bay. The first game had no such thing. Here a digger at 3 km is a dull knock that belongs to
  the picture.
- **How.** Already designed to a high standard (delay, air, ground, wind bending, diffraction, echoes). Microsoft's
  Triton solves waves ahead of time for each place. We don't, because our walls move and break. Battlefield 6's team
  describes the same choice for destruction.
- **Adds.** *Forest scattering*: a wood blurs a bang into a wash. *Reverb that opens*: when a wall falls, the room's
  sound changes in that same half second.
- **Good enough when.** S6: one hammer blow heard at 20, 200 and 2,000 m, by day and on a still night, ordered rightly
  by the owner, unseen.

### 3.12 Music

The owner's decision stands (`PLAN.md` §25): an original commissioned score for menus, big jobs and storms, and a
quiet layer in the world. Its brief for CP-14:
- **Character.** Wide, patient, a little rough: low strings, breath, bowed metal, a piano in a big room, and sounds of
  iron and wire from our own machines. Not heroic brass, no wall of percussion.
- **In the world it is nearly not there**: single long notes and two- or three-note thoughts, in the key set by the hour
  and the weather, with minutes of nothing between. It steps out whenever an engine runs near you.
- **When it matters it earns it**: the first ferry crossing, a night storm repair, power returning to the town street by
  street. It follows the job's real state (load, danger, light), never a timer.
- **Delivered** as layers and short phrases that can join at any bar, with rights for the game, its videos and its
  soundtrack, and no themes, samples or tracks from another game.
- **Off by one switch**, and the game is complete without it.

### 3.13 Interface and silence

- Interface sounds stay as designed: few, soft, one family. Added: the menu's room is the player's workshop, heard as
  it is now, with rain on its roof if it rains.
- **Silence is a designed state.** When the last engine in earshot stops, the loudness window opens over six seconds and
  small sounds come up. A test scene, S7 (engine off on the moor at dusk), guards it.

---

## 4. The mix

`sound-space-mix.md` §6 governs: real levels, one adaptive window, no per-sound sliders. Three rules are added:
1. **The camera's place is the ear's place.** A chase view hears the machine from outside, plus a trace of the cab so
   the player keeps the feel of the engine. The trace is one setting.
2. **Three things at once.** In any second a listener should be able to name what matters most, what it stands in, and
   one detail. The audibility score already ranks sources; the listening test asks this question.
3. **Sound and picture are one event.** Same step, same cause. A flash and its spark, a wave and its boom, a footfall
   and its dust agree within 20 ms near the camera and are late by distance beyond.

---

## 5. How sound is made good

The same seven stages as the look (`look.md` §4), with the ear in place of the eye:
1. **Reference**: three real recordings per family, and five words.
2. **Bare**: the source alone, dry, at 1 m.
3. **State**: every number from the solver; it must pass through its whole range without a jump.
4. **Place**: at 5, 50 and 500 m, in a cab, a shed and a street.
5. **Steady**: no clicks, steps or repeats. The sound twin of the flicker test (`just clicks`, step 2.18a) holds each
   bench still for a minute, and sweeps each input slowly, and looks for sudden jumps and exact repeats.
6. **Cost**: within `sound-runtime.md` §2.
7. **Judged**: blind, against the recording, at the gate. Lowest score is worked on next.

**The owner listens at five gates** (L0 to L4), under 20 minutes each. Between them a fresh agent session compares by
measure and by spectrogram; it cannot judge beauty, and says so.

**New scenes** for `sound-runtime.md` §5.4: S1 crane at its limit, S2 timber beam, S3 shed collapse, S4 crossing gust,
S5 harbour at night, S6 hammer near and far, S7 the moor after the engine stops. S4, S6 and S7 join gate L2; S1 to S3
and S5 join L3 and L4.

---

## 6. Decisions, with reasons

| Decision | Why |
| --- | --- |
| Synthesis leads; a grain bank stands ready from Phase 2 | Listening tests show some families fall short; preparing costs little |
| Structure sound becomes a full part, tied to load | It is dramatic, it is useful, and only a game with a structure solver can do it |
| Creaks only when load changes | If everything creaks, nothing warns |
| Thunder starts with grains | The published gap is two points in ten |
| No wave solver for rooms | Walls here move and break; the present method follows them at once |
| No speech for now | It would need actors and a script, and gameplay does not ask yet |

---

## 7. References

- Selfridge, R., Moffat, D., and Reiss, J. D. (2017). [*Sound Synthesis of Objects Swinging through Air Using Physical Models*](https://www.mdpi.com/2076-3417/7/11/1177). Applied Sciences 7(11).
- Fineberg, E., Walters, J., and Reiss, J. (2022). [*Advances in Thunder Sound Synthesis*](https://arxiv.org/pdf/2204.08026.pdf). AES 152nd Convention.
- Tavares, G. (2026). [*The Acoustics of Battlefield 6*](https://schedule.gdconf.com/session/the-acoustics-of-battlefield-6/914997). GDC (session page read; the talk itself was not open to us).
- Microsoft Research. [*Project Triton*](https://www.microsoft.com/en-us/research/project/project-triton/): wave acoustics solved ahead of time.
- [*Forza Horizon 5's new vehicle audio*](https://www.gtplanet.net/fh5-new-audio-20210713/) (eight or more microphones a car, over 320 new cars recorded, grains for all cars); [*How Forza Horizon 5's audio brings Mexico to life*](https://www.nme.com/features/how-forza-horizon-5s-audio-brings-mexico-to-life-3093696).
- Kojima Productions, [interview with the Death Stranding 2 sound team](https://www.sony.jp/inzone/special/INZONE_H6_Air/interview/) (wind in the gaps of the cargo, straps, footing by ground; in Japanese).
- Akay, A. (2002). *Acoustics of Friction*. JASA 111(4).
