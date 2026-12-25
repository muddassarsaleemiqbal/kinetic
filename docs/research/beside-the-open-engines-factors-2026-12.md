# Why Box3D is faster on loose bodies, cause by cause (2026-12-25)

Follows [Kinetic beside the open engines](beside-the-open-engines-2026-12.md), which found Box3D 270 times faster at equal error on its
pyramid of 5,050 cubes and 79 times on 5,120 tumbling cubes. Here that gap is taken apart. Every cause was measured by switching it off in
a private copy of Kinetic (main at b65ab46) or of Box3D, on the same machine: 4 threads of an Intel Xeon at 2.3 GHz, 48 kB, 2 MB and 504 MB of cache.
No engine code was changed on main.

## In short

- **Three changes take most of the gap away and keep Kinetic's accuracy.** Two plain sweeps on 16 even substeps, in place of up to 32 on 4 to 20 uneven ones, and search boxes that
  follow a body's motion. The pyramid goes from 1,606 to 138 ms a frame and the cubes from 237 to 31.
- **That leaves Box3D 25 to 30 times faster on the pyramid and 11 on the cubes.** What is left is the cost of one contact: Kinetic spends some 1,100 instructions
  on solving a contact point once, and Box3D 73.
- **Two shortcuts that Box3D takes looked as if they broke Kinetic's lead in accuracy, and do not** (corrected the same day). Friction solved for each point alone let a block slide 3 m down a slope it should stand on, and rows made once a step dropped the stone arch and the big card tower.
  Both were faults of the trial. Done right, in [the design in single precision](../design/loose-contacts.md), both keep every case, and the pyramid falls to 24 ms, the cubes to 13.
- **Fewer sweeps alone are not safe.** One sweep on two substeps is 3 to 4 times faster than today, but a block just under its friction angle then
  creeps 34 mm in five seconds, where today it creeps 0.07.

## The ladder

Milliseconds a frame, 4 threads, the better of two runs. Each rung keeps those above it. The error is the main report's: how far the pyramid's top sinks, and the root mean square
overlap of the cubes.

| | Pyramid, 60 frames | Error | Cubes, 360 frames | Error | Keeps slope, plate, arch and tower |
|---|---|---|---|---|---|
| Kinetic as it is | 1,606 | 64 mm | 237 | 38 mm | yes |
| Search boxes along the motion, cells of 8 m | 1,562 | 64 mm | 163 | 37 mm | yes |
| At most two sweeps, without the coarse, coupled and Newton steps | 245 | 74 mm | 67 | 37 mm | not tried |
| 16 even substeps a frame, one biased pass, contacts of 120 Hz found once a frame | **138** | **40 mm** | **31** | **43 mm** | **yes**, but for the slope's 8.5 % |
| One sweep in place of two | 103 | 41 mm | 26 | 36 mm | the slope slides 16 % too far, the plate turns 6 % too far |
| Each point's friction alone | 65 | 45 mm | 21 | 35 mm | the block slides 3 m: the trial's fault, see above |
| Rows made once a step | 50 | 49 mm | 18 | 39 mm | the arch needs 0.25: the trial's fault, see above |
| Box3D: 16 substeps, contacts of 120 Hz | 4.7 | 43 mm | 2.8 | 50 mm | see the main report |

## The causes, by what each buys

| Cause | Pyramid | Cubes | How it was measured | What takes it away |
|---|---|---|---|---|
| **1. Sweeps** | 6.4 | 2.4 | 32 against 2 plain ones. Kinetic solves each point 18.3 million times a frame, Box3D 2.0 million | A cap of 2 with the other settings of cause 2 |
| **2. Uneven substeps** | 1.8 | 2.2 | The load split (§125) off, 16 even substeps on. The pyramid ran 19 a frame already, but 4 contact searches, 2 biased passes and 30 Hz contacts with them | Contacts of 120 Hz, 16 substeps, one biased pass and one search a frame, where a scene is loose bodies |
| **3. Numbers: width and precision** | 3 to 4 | about 3 | In cache, Kinetic's shortest pass takes 22 ns a point and Box3D's 5.8. Box3D without its vectors is 3.2 times slower | Kinetic holds 2 numbers of 64 bits in a register, Box3D 8 of 32. See below |
| **4. Friction of a whole face** | 1.6 | 1.3 | A pass of its own with each point's friction alone | Each point's friction on its own disk, which stops the plate where it should as well ([the design](../design/loose-contacts.md)) |
| **5. Rows made again every substep** | 1.3 | 1.2 | Skipped after the first substep. `Bundle::refresh` is 14 % of all instructions, 28 % with its helpers | **Keep it, in lanes.** It works one contact at a time in plain numbers; four at a time changes no bit |
| **6. Search boxes** | 1.0 | 1.4 to 1.6 | `Broad`'s boxes grow by speed × time on every side, and its cells are 2 m where the cubes are 2.3 m | Boxes along the motion; cells of about four bodies. The cells alone change no result and give 1.3 |
| **7. Memory** | 1.5 | small | The same pass on 210, 1,035 and 5,050 cubes: 22, 45 and 52 ns a point in Kinetic, 5.8, 5.9 and 9.3 in Box3D | 810 bytes a contact against 436. The step's constant parts apart from what the passes write; anchors in 32 bits |
| **8. One more sweep, and its bookkeeping** | 1.3 | 1.2 | Two plain sweeps against one | Leave it: the second sweep is what holds the slope |
| **9. Old contacts reused** | 1.1 | 1.0 | Box3D with its reuse off: finding contacts takes 2.2 ms in place of 0.6. Kinetic takes 4.2 on the pyramid | Kinetic keeps manifolds of bodies that did not move; keep them for those that moved little too |
| **10. Colouring, sleeping and the step's end** | 1.05 | 1.1 | 6 ms of the pyramid's 138: colouring 2.3, reading back 1.9, sleep 1.3, turns 0.6. Box3D 1.0 | Colours kept from step to step while the pairs stand |
| **Threads** | 1 | 0.6 | 1, 2 and 4 threads: Kinetic 440, 235, 112 ms, Box3D 17.0, 10.3, 5.1. On the cubes Kinetic gains 3.1 and Box3D 2.0 | Nothing. Kinetic shares its work as well or better |
| **Sleeping bodies** | 1 | 1.1 | Off in both on the pyramid. Box3D's cubes with sleep off take 2.3 ms against 2.0 | Nothing |

The causes multiply, but not exactly: a cheap sweep makes the search boxes matter more, and a small contact makes memory matter less.

### On numbers

Kinetic computes in 64 bits and its packed solver works 4 contacts in two registers of 2. Three trials say what that costs here:

- **Wider registers alone buy nothing.** With 4 numbers of 64 bits in a register the pyramid went from 96 to 88 ms and the cubes from 33 to 38: making the rows and reading the bodies is still
  done one at a time, and that is where the time then goes. Cause 5 comes first.
- **32 bits in the packed solver** took the shortest pass from 22 to 15 ns a point in cache, and from 50 to 40 ms on the pyramid. With the whole face's friction it blew up at once, so that
  arithmetic would have to stay in 64 bits.
- **On the Mac the gap is half as wide.** An M4 has registers of 128 bits: 2 numbers of 64 bits for Kinetic and 4 of 32 for Box3D, not 8.

Whether contacts may be solved in 32 bits is a question about the engine's design, not about its settings. It is worth asking only when causes 1, 2, 5 and 6 are done.

## What was checked beside speed

Each setting on the cases of gate row R3. "Creep" is a block 0.1° under its friction angle for 5 s, "slide" the same block 0.1° over it.

| Setting | Creep | Slide | Plate's way and turn | Thinnest arch | Card tower, ten times larger |
|---|---|---|---|---|---|
| Kinetic as it is | 0.07 mm | +0.03 % | −0.02 %, +0.5 % | 0.14 | 1.8 mm |
| 1 sweep, 2 substeps (tried first) | 34 mm | +32 % | −0.02 %, +0.5 % | 0.14 | 1.6 mm |
| The same with contacts of 60 Hz | 34 mm | +31 % | −0.04 %, +0.5 % | 0.13 | 0.4 mm |
| 2 sweeps, 2 substeps, 60 Hz | 19 mm | +13 % | −0.02 %, +0.3 % | 0.13 | 0.4 mm |
| 1 plain sweep, 16 even substeps, 120 Hz | 25 mm | +16 % | +0.1 %, +6 % | 0.12 | 0.3 mm |
| **2 plain sweeps, 16 even substeps, 120 Hz** | **1.2 mm** | **+8.5 %** | **0.0 %, +0.5 %** | **0.12** | **0.4 mm** |
| 4 plain sweeps, 16 even substeps, 120 Hz | 0.09 mm | +2.4 % | −0.03 %, −0.8 % | 0.12 | not run |
| Box3D, 32 substeps, 30 Hz | 0.10 mm | +5.4 % | −8 %, −69 % | 0.115 | 63 mm |

So the setting in bold is as good as today's or better on every case but the slope, where it still sticks and slips on the right side.
Four plain sweeps are the choice if the slope is to be right within 3 %; they cost a tenth to a quarter more.

## In what order

1. **Search boxes** (`kn-contact` `broad.rs`, `bounds_of` and `CELL`): the cubes 1.4 times faster at once, the pyramid and Kinetic's pile keep the same error in every digit printed, the cubes' moves by 1 mm.
2. **Two plain sweeps on 16 even substeps, for worlds or islands of loose bodies.** The pyramid 11 times faster, the cubes 5 times. It moves every such scene's hash, so it wants a decision, and scene G must be
   read first: there, fewer sweeps cost time, because bodies left deeper in each other split the step more often (§1564). Kinetic's own pile gains nothing, because nearly all its contacts settle in one sweep.
3. **Rows in lanes** (`Bundle::refresh`, `ContactPoint::arms`, `BodyMass::swing`): up to 1.3, with no bit changed.
4. **A pass without the leftovers.** Once there are only two sweeps, the residual, the copies taken to undo a lane and the settled flags have nothing to decide.
5. **Smaller contacts in memory**, up to 1.5 on large piles.
6. **Then** the question of 32 bits.

Steps 1 and 2 are measured. If 3 to 5 bought all they could, the pyramid would stand near 50 ms, 10 times Box3D's. That is an estimate. Gate row F4 asks for equal time at equal error, and nothing measured here gets there in 64 bits. In 32 the solver nearly does, and contact finding is what is left ([the design](../design/loose-contacts.md)).

## To run it again

`tools/beside/factors/knobs.patch` is the private copy: it applies to b65ab46 and reads its switches from the environment. Build the runner from it into `$BESIDE/target-knob`, then

```
python3 tools/beside/factors/ladder.py pyramid     # some 5 minutes; also cubes, pile
```

The counts of instructions are callgrind's, on a pyramid of 465 cubes for 60 frames: 11.6 thousand million in Kinetic (at one plain sweep and 16 substeps) and 0.75 in Box3D, for the same 10.25 million solves of a point.
The machine is shared with others and a run can read a fifth higher; the ladder takes the better of two.
