# Loose bodies' contacts in single precision (2026-12-25)

A design for `kn-constraint`, first tried in a private copy of main at b65ab46 and measured beside Box3D. It answers the question that
[why Box3D is faster](../research/beside-the-open-engines-factors-2026-12.md) ended on: must each contact be paid for in 64 bits? **It need not.** Decision §1610.

**Built** since, in `crates/kn-constraint/src/lone/single.rs` and `single/`, with what the building changed in decision §1611. The measurements below are the private copy's;
the engine's own are in §1611. Where the two differ, the engine is right, and [what changed](#what-the-engine-does-otherwise) says how.

## In short

- **Loose contacts solved in 32 bits, eight at a time, with every place kept relative, make a frame 2.5 to 5 times shorter than the same recipe in 64 bits, and no case of row R3 got worse but the slope's slide, which a third sweep more than makes good.**
  The pyramid goes from 125 to 24 ms a frame, the cubes from 32 to 13, Kinetic's pile from 6.8 to 2.1.
- **On a pile that fits the cache, solving takes the time that Box3D's takes** (0.54 ms against 0.56, or 0.69 with registers as wide as Kinetic's; one thread, one sweep, 590 contacts). On 15,000 contacts it takes 1.4 times as long as Box3D with registers of that width.
- **Bits are the same** on 1, 2 and 4 threads, and with 128-bit and 256-bit registers.
- **An Earth's radius from the origin changes nothing** that it does not change in 64 bits.
- **Gate row F4 still fails:** Box3D is 5.4 times faster on the pyramid, 4.8 on the cubes and 2.7 on the pile. Half of what is left on the pyramid and three quarters on the cubes is no longer solving. It is finding contacts and the lists around them.

## What was measured

One machine (4 threads of an Intel Xeon at 2.3 GHz), 128-bit registers in Kinetic as on the Mac, 256-bit in Box3D. Milliseconds a frame, best of four, each version run in turn.
Every row but the first is 60 frames a second, 16 even substeps, contacts of 120 Hz found once a frame, search boxes along the motion.

| | Pyramid, 60 frames | Error | Cubes, 360 frames | Error | Pile, 300 frames | Error |
|---|---|---|---|---|---|---|
| Main at b65ab46 | 1,606 (an earlier run) | 64 mm | 277 | 38 mm | 8.7 | 0.15 mm |
| 64 bits, two sweeps | 125 | 40 mm | 31.9 | 43 mm | 6.8 | 0.02 mm |
| **32 bits, two sweeps** | **23.7** | **41 mm** | **13.0** | **34 mm** | **2.1** | **0.02 mm** |
| 32 bits, three sweeps | 26.0 | 41 mm | 14.2 | 38 mm | 2.3 | 0.02 mm |
| 32 bits, one sweep | 20.8 | 45 mm | 12.1 | 40 mm | 2.4 | 0.05 mm |
| Box3D | 4.4 | 43 mm | 2.7 | 50 mm | 0.77 | 0.07 mm |

| Row R3's cases | 64 bits, two sweeps | 32 bits, two | 32 bits, three | 32 bits, eight |
|---|---|---|---|---|
| Slope 0.1° under the friction angle, creep in 5 s | 1.2 mm | 1.1 mm | 0.42 mm | 0.13 mm |
| 0.1° over, slide against exact | +8.5 % | +12.8 % | +4.7 % | +0.8 % |
| Plate, way: 2 m/s with 2 rad/s; 0.5 with 6 | 0.0 %, +0.2 % | 0.0 %, +0.2 % | 0.0 %, −0.8 % | 0.0 %, −0.9 % |
| Plate, turn | +0.5 %, +0.1 % | +0.4 %, +0.1 % | −0.8 %, 0.0 % | −0.9 %, −0.1 % |
| Sliding ball's speed once it rolls | 1e-14 | 5e-6 | 5e-6 | 5e-6 |
| Thinnest arch that stands (thicknesses in steps of 0.005 to 0.01) | 0.12 | 0.12 | 0.12 | 0.12 |
| Card tower, ten times the size, ten minutes | 0.36 mm | 0.60 mm | 0.53 mm | 0.54 mm |
| Ten to one, ten minutes | 0.34 mm | 0.34 mm | 0.34 mm | 0.34 mm |
| 30 to 1; 100 to 1, 20 s | 1.2; 10.7 mm | 0.9; 12.4 mm | 1.1; 3.5 mm | not run |

**Three sweeps** are the choice where a slope matters: they halve its error for a tenth more time.

**Far away.** The tower, the arch, the ten-to-one stack and the plate at 0, 10, 100, 1,000 and 6,378 km from the origin. Arch, stack and plate move by what they move at home (6.4 to 7.4 mm, 0.339 mm, 444.2 mm) in both.
The tower falls at 10, 1,000 and 6,378 km and stands at 0 and 100, in 64 bits and in 32 alike: how its edges were found decides it (mended since, §1580).

## How

**What is kept in 32 bits.** For a body, 64 bytes: its velocity and spin, and how far it has moved and turned **since the step began** (a vector and a quaternion). For a contact, nothing that is a place in the world: arms from the
bodies' centres, the gap at the step's start, impulses. The world's poses stay in 64 bits and are read once at the start, where two of them are subtracted before anything is rounded, and written once at the end.

**Rows once a step.** Arms, effective masses and directions are made at the step's start in 64 bits and rounded. In each substep the gap and the sticking anchor's error are read again from how far the two bodies have moved and turned since the step's start:
`d = (moved_b − moved_a) + (turned_b r_b − r_b) − (turned_a r_a − r_a)`, the exact turn and not its first order.

**A substep:** speeds from gravity and forces; warm start; the biased pass; places; the relaxing pass. In a pass each contact takes its normals in order and then its friction point by point: stopped outright by the two rows' own 2 × 2 block if the disk `μ λn` allows it,
otherwise a step at the block's larger eigenvalue brought back to the disk, whose rest has the friction straight against the slip. The anchor draws back a quarter of its error a substep, in the biased pass only.

**Two mistakes to avoid,** both made here and both read at first as limits of the method:
- *The half step of free fall,* `−½ g h²`, belongs beside the push as a speed, `−½ g h`, and not in the gap, where the contact's give takes most of it away. In the gap, the big card tower fell within a second.
- *An anchor's error kept from the step's start* and applied again in every substep pulls sixteen times. It must be read again with the gap. Put in here on purpose, that mistake alone gives the earlier report's failures back: the arch needs 0.25 and the tower falls.

**In memory.** A bundle of eight contacts of up to four points is one block in reading order: indices, inverse masses and inertias in the contact's frame, directions, the arm from a to b (one for all its points, since both sides' rows act at one place), then all arms, all normals' numbers, all friction's.
3,040 bytes, 380 a contact, where Kinetic has 810 today and Box3D 436. A second kind holds five to eight points. The order alone gave a tenth.

**On threads.** Each colour is cut into blocks of eight bundles. A worker takes the same share of a colour in every pass, then what others have left, so that a block is still in its own cache. That took 34 ms to 29 on the pyramid. Colours keep the bits free of the number of threads, as today.

**No `unsafe`.** The workspace forbids it. The private copy uses it to share bodies between threads. Bodies as four 64-bit atomics for each half, read and written without ordering, were tried in its place: 1 to 10 % slower. Bundles can be handed out as exclusive slices.

**Arithmetic.** Only +, −, ×, ÷ and √, never a fused multiply-add, so an M4 and an Intel give the same bits. Not run on the Mac.

## What the engine does otherwise

- **Heap by heap.** A heap is what touches: bodies joined by their contacts, the ground joining nothing. It is solved here from four bodies up, if nothing in it is jointed, roped, welded, a composite or shared with a machine. The rest keeps
  `lone/solve.rs`, exact for a few bodies.
- **Substeps of its own** (`kn-physics` `world/step.rs`, `step_heaps`): at least 960 a second with contacts of 120 Hz, more where bodies spin, strike or are pressed hard. The rest of the world takes what it needs, to the same bits as alone.
- **A substep** is free motion, warm start, two pushing passes with one sweep a contact in each, and places. **The stopping pass comes once,** as the step ends, and what it does is not kept as load.
- **Half a load at each end of a step.** Within the step speeds are those at each substep's middle, so what rests has none. The step's last loads are given by half as it ends and by half as the next begins. In the copy each stopping pass took half a load more and each
  substep gave it back. That shake walked card towers off their feet (144 of 192; now none) and made most of the slope's error (8.5 % then; 2.5 % now).
- **The free motion is exact.** A body's 64-bit state takes from the substeps only what contacts did to it, so a body that nothing touches ends where the exact motion takes it, to the last bit.
- **A point tells its mean force over the step** (`ContactPoint::force`), so that a blow within the step is told whole to what reads it, damage above all.
- **Files:** `single.rs` (choice, colours, stages, threads), `single/body.rs`, `single/bundle.rs`, `single/eight.rs` (eight 32-bit numbers).

## What is left for row F4

Milliseconds a frame at 4 threads, with two sweeps.

| | Pyramid | Box3D | Cubes | Box3D |
|---|---|---|---|---|
| Finding contacts (search, faces) | 3.7 | 0.5 | 7.5 | 1.1 |
| Lists and rows for the solver | 4.2 | 0.5 | 1.4 | 0.1 |
| Substeps | 12.3 | 4.0 | 3.2 | 1.7 |
| After (impulses back, anchors, sleep) | 4.3 | 0.4 | 1.3 | 0.4 |

- **The cubes wait on contact finding.** Box3D keeps what it last found between two bodies: on the pyramid 14,576 of 14,950 pairs are not looked at again, and on the cubes 12,415 of 15,710 begin from the axis that parted them before. Kinetic's narrow phase is the next thing to take apart.
- **Two sweeps are what Kinetic's friction costs** over Box3D's one: a quarter of the substeps' time.
- **Row F4 asks for equal time at equal error.** With the solver done, that is no longer a question of precision.

## To run it again

`tools/beside/factors/single.patch` is the private copy and applies to b65ab46. `KN_SINGLE=1` turns this on, beside the recipe's `KN_PLAIN=1 KN_PUSHES=1 KN_NOSPLIT=1 KN_SWEPT=1 KN_CELL=8` and the runner's `hz=60 substeps=16 detect=1 stiff=120 iters=2`.
