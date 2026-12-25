# A stranger builds a machine (the gate's row W5)

What the row asks: a session given only the repository builds a small machine that is in no scene,
through public functions alone, in a day, and its readings match a hand calculation within 5 %.

The machine is in `crates/kn-couple-machines/tests/stranger.rs`, which is an integration test, so the
compiler enforces the row's condition: an integration test can reach a crate's public API and
nothing else. It is a hand pump filling a tipping bucket on a hinged arm: a 40 mm piston of 200 mm
stroke with a check valve each side of it, drawing from a 20 L tank and delivering into the bucket,
which is a tank of its own; the bucket hangs at the long end of an arm on a hinge, a counterweight
at the short end, and the hinge's upper stop holds the arm level until the water beats the
counterweight's moment.

## What it reads, against the hand calculation

| Reading | Hand calculation | The engine | Out by |
| --- | --- | --- | --- |
| A stroke's delivery | `pi/4 d^2 s` = 0.2513 L | 0.2492 L | 0.8 % |
| The water that tips the arm | `M L_w / L_b - m_bucket` = 1.125 kg | between 1.001 and 1.252 kg | within the stroke |
| The stroke it tips on | the fifth (4.49 strokes) | the fifth | exact |
| Where it comes to rest | the hinge's lower stop, 0.87 rad | 0.8700 rad | exact |

The arm holds dead level, to four decimal places of a radian, through the four strokes under the
threshold, and swings the moment the fifth passes it. A separate sweep, water added a quarter of a
kilogram at a time, puts the threshold between 1.00 and 1.25 kg, which brackets the hand value.

## Where the repository left a newcomer guessing

1. **`Network::solve` against `Network::step`.** This one cost the most. `solve` solves the step but
   commits nothing, so every element's reading stays at zero, tanks never fill and a moving piston
   displaces nothing, and it returns `Ok` with no complaint. `step` is the one to call, and it hands
   back a report whose `converged` flag the caller must check. Nothing a newcomer reads first says
   so, and the names do not tell them apart. The validation tool's own rig wraps `step` for exactly
   this reason.
2. **No water.** The liquids are hydraulic oil, diesel and coolant. A pump that moves water, surely
   among the first things anyone builds, needs a `Fluid` written out by hand. Its fields are public
   and documented, so this is a minute's work, but it is a minute spent on the obvious.
3. **No constructor for `MassProperties`.** `MassProperties::of(shape, material)` gives a solid
   body's, but a body whose mass you simply want to state has to be written out as a struct, with
   the inertia as three `KilogramMetersSquared` and a `volume` whose only reader (buoyancy) a
   newcomer cannot guess.
4. **Mass has no centre of mass.** Each body's origin is its own centroid, so water collecting in a
   bucket cannot be added to the arm's mass where the water sits: the bucket must be its own body,
   welded to the arm. That is the right model anyway, but nothing says it until the first attempt
   comes out balanced about the wrong point.
5. **No public source element for a fluid node.** To hold a node at a pressure or push a flow into
   one, the validation tool writes its own `Emf` and `Current` elements. A tank serves instead, as
   it did here, and it is the better model, but a newcomer looking for the fluid equivalent of a
   voltage source will not find one.

6. **The no-panic rule reaches into `tests/`.** The workspace allows `expect` in a test, but only
   inside a `#[test]` function; the moment a newcomer factors the machine's building out into a
   struct, as anyone would, clippy denies every `expect` in it and the file needs an allow of its
   own with a reason. Clippy also denies `as`, which is right, but a newcomer writing
   `strokes as u32` in a test meets it with no hint in the documents.

## What went right, and is worth keeping

The hinge's limits held the arm against its stop with no jitter and no drift. `JointKind::Fixed`
welded the bucket and the counterweight on, and `set_mass` with `wake` changed a body's mass
mid-run without disturbing the tree. The check valves cracked and sealed as their documentation
says, and the delivery matched the swept volume to within a per cent without a single constant being
tuned. The whole machine is 240 lines, and the four hours the gate allows were spent mostly on
reading, not on fighting the API: the six notes above are the only places a newcomer is left
guessing, and the first is the only one that wastes an afternoon.
