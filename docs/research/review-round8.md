# Review: core stress gate, round 8

Scope: `bffcfef`, `5149abc`, `ad36fbb`, `48e7561`, `6f9053a`, `aa0bcbd`, `a1637c8`, read at HEAD `31a0659`.
Method: reading only. Nothing was built, run or edited, so every scenario below is worked out by hand from the code
and none was reproduced. Line numbers are those of the files at HEAD.

**Verdict:** no bug was found by reading. The valve limiter, the sectional valve and the exact anchor drift are sound
as far as the code shows. There are four risks (two of them older than this round) and several tests and comments
that claim more than they check.

| # | Severity | Where | In one line |
| --- | --- | --- | --- |
| 1 | risk | `kn-constraint/src/lone/solve.rs:192-208`, `bundle.rs:245` | A round lone body (sphere, cylinder, capsule) spinning about a horizontal axis loses its normal support for part of every step. Older than round 8; #60 widens it. |
| 2 | risk | `kn-constraint/src/drift.rs:41-48` | Rows of the general solver still take a lone body's drift to first order (#60's defect, left where it was). |
| 3 | risk | `kn-net-fluid/src/counterbalance.rs:49-51, 162-163` | The new landing rule can, in a coupled network, join the old limits in a five-point cycle; it also costs three iterations a crossing. |
| 4 | risk | `kn-constraint/src/lone/solve.rs:225-238` | The relaxing pass reads separations from a second-order series whose comment assumes a quarter radian a substep. |
| 5 | risk | `kn-net-fluid/src/sectional.rs:54-59` | The open-centre passage has the work ports' area, and the return path is fully open throughout a stroke. |
| 6–12 | nit | tests and comments | Claims in docs that the test does not check; two wrong figures. |

---

## 1. risk: a spinning round body is not held up (older than round 8, widened by `6f9053a`)

**Where.** `crates/kn-constraint/src/lone/solve.rs:192-208` (the biased row), `crates/kn-constraint/src/lone/bundle.rs:239-245`
(anchors and drift), `crates/kn-constraint/src/lone/state.rs:159-169` (`Swing`).

**Defect.** A contact's anchors are material points (`kn-contact/src/point.rs:12-15`), found once a step. The exact
drift is right for a material point, but on a round shape the separation that matters is the shape's, and its lowest
point is a different material point every substep. A point that was at the bottom when the step began rises by
`R (1 − cos φ)` after the body has turned `φ`. The row reads that rise as the contact opening.

**Scenario (worked by hand, not run).** A lone sphere of radius 0.25 m rolls at 3 m/s on flat ground, so 12 rad/s. At
60 Hz with four substeps the turn is 0.05 rad a substep, and the new drift adds `R (1 − cos 0.05) = 0.31 mm` to the
predicted separation. The row is then satisfied unless the centre approaches faster than `0.31 mm / 4.17 ms = 7.5 cm/s`.
Gravity gives `g h = 4.1 cm/s`. So no normal impulse is applied in any substep; the centre falls freely for the whole
step, about 1.4 mm, and the next step's biased pass pushes it back out. The body sinks and is lifted every step.
Before `6f9053a` the first substep of each step still held it (about 0.8 mm a step); the last three substeps were
already affected the same way, because the anchor had left the bottom.
The threshold from the same arithmetic is `ω² > 2 g / R`: about 8.9 rad/s for this sphere, 2.2 m/s of rolling speed.
Chain links are capsules too, but at `R = 20 mm` the effect is a fraction of a millimetre.

**Test that would expose it.** A lone sphere of 0.25 m radius, rolling at 3 m/s and 10 m/s on flat ground for 1 s.
Assert that its centre stays within 0.2 mm of `R`, that its mean vertical velocity is under 1 cm/s, and that its
kinetic plus potential energy never rises. Expected from the reading: the height assertion fails.

**Fix direction (not made).** Box2D anchors a circle's contact at its centre, not at the point on its rim. Either do
the same for round shapes (no swing term on the normal row, separation from the shape's distance), or find the
manifold's anchors again at each substep.

## 2. risk: the general solver's rows still take the drift to first order

**Where.** `crates/kn-constraint/src/drift.rs:41-48` (a lone body's side: `BodyMass::drift`, which returns
`Δθ − h ω` with no swing), `crates/kn-constraint/src/lone/state.rs:180-182`.

**Defect.** `6f9053a` fixed the packed solver only. A contact between a lone body and a tree that holds forces, or
any general row, still predicts the anchor's motion as `(Δθ − h ω) × r`. `docs/decisions.md` §23 says so and says
there is no failing case yet. That is correct as far as the code goes, but nothing guards it.

**Scenario.** The member of issue #60 (12 kg at 103 rad/s, turning 0.22 rad a substep at eight substeps a step) lands
on a two-link chain lying on the ground instead of on the ground itself. Its side of each row misses
`½ Δθ × (Δθ × r)`, about 2 % of `r`, 3 mm on a 130 mm half-diagonal. Whether that gains energy was not determined.

**Test that would expose it.** Repeat `a_spinning_member_striking_the_ground_gains_no_energy` with a two-link chain
(ball joint, steel) on the ground under the member, and again with the member dropped on an articulated tree.

## 3. risk: the valve's landing rule may cycle in a coupled network, and it costs iterations

**Where.** `crates/kn-net-fluid/src/counterbalance.rs:49-51` (`into_shut`), `:156-163` (the limits), with the
convergence test at `crates/kn-net-core/src/network/component.rs:295-309`.

**What was checked and holds.** Within a knee width the poppet's flow grows as the square of its drop
(`TRANSITION` equals `KNEE`, so the orifice's smoothing is linear there). With the valve port held, Newton's method
from above a root cannot overshoot it. The landing rule halves strictly, `K/2, K/4, K/8`, then lets the step through,
so it cannot stall on its own. The poppet's and the check's rules cannot both fire (they need opposite signs of the
drop). The line search still ends at its smallest fraction. Rodrigues' and the quaternion forms of the rotation were
not involved here.

**Defect (not certain).** If a Newton step from within an eighth of a knee width lands in the shut band while the
root is open, the next step starts from a slope of `5e-16 m³/(s·Pa)` (the seat's leak), is clamped to two knee
widths, is landed at `K/2`, and walks down to `K/8` again: a five-point cycle to the end of the 100 iterations. With
the valve port held this cannot happen (see above). Scene A couples the port to the tank gallery through the spool,
so it may.

**Cost, from §23.** Scene A's median went from about 17 to about 20 Newton iterations a solve. Each crossing into the
shut band now spends three iterations on the ladder.

**Test that would expose it.** Take `a_counterbalance_valve_piloted_open_from_its_shut_band_converges` and replace
the held line by a line of its own: a volume of 0.1 to 1 L feeding the valve port through a conductance of 1e-9 to
1e-7 m³/(s·Pa), sweeping the discharge from 1e-6 to 1e-3 m³/s. Assert that every step converges, and print the
iteration counts.

## 4. risk: the relaxing pass's separations are a second-order series

**Where.** `crates/kn-constraint/src/lone/solve.rs:225-238`.

**Defect.** `separations` expands the anchors' turn to second order. Its error is `|θ|³ |r| / 6`. The comment says a
quarter radian is the most a body turns in a substep; the world's splitting enforces that only for rates known at the
step's start. §23 and the commit describe a strike that turned a member 0.9 rad in a substep.

**Scenario.** At 0.9 rad on a 130 mm half-diagonal the error is up to 1.6 cm: the pass reads a touching contact as up
to 1.6 cm open, or the reverse. After `6f9053a` the member leaves at 137 rad/s, about 0.29 rad a substep at eight
substeps a step, where the error is 0.4 % of `r`, 0.5 mm. A harder strike is the case to worry about.

**Test that would expose it.** A unit test on `separations` against the exact rotation of the anchor at 0.5, 0.9 and
1.2 rad; and the #60 test with the member's start speed and spin scaled by 1.5 and 2.

## 5. risk: the sectional valve's passages are sized like its work ports

**Where.** `crates/kn-net-fluid/src/sectional.rs:54-59` (`openings`), `:26` (`LEAK`).

- The open-centre passage `C→N` opens to the same `area` as the work paths. In a real bank every section's passage
  carries the whole pump flow with every spool centred. In scene A a 40 L/min section has `2.5e-5 m²`; at the pump's
  rated 150 L/min the drop across one such section is
  `(Q / (Cd A))² ρ / 2 = (2.5e-3 / (0.61 × 2.5e-5))² × 435 = 117 bar`. A few small sections in series put the centred
  bank's inlet at its relief. The pump's speed in the scene was not read, so the pressure the scene reaches is not
  known.
- For `s > 0` the return `B→T` is `s + (1 − s) = 1`: fully open from the first bit of stroke to the last. A real motor
  spool closes its neutral float passage as the return land opens. Uncertain: I have no source to hand for the areas.
- A closed land leaks 0.1 % of full area (copied from `DirectionalValve`). At 200 bar across a 1.2e-4 m² land that is
  `0.61 × 1.2e-7 × √(2 × 2e7 / 870) = 0.94 L/min` a land. Manufacturer figures are tens of mL/min a land.

**Test that would expose the first.** One small section and one big one in series, centred, fed 150 L/min from a held
pressure; assert the inlet pressure against a stated real figure (a few bar).

## Nits

6. **Test does not check what its comment says** (`crates/kn-net-fluid/src/tests/hydraulic.rs:209-236`). The comment
   claims 6 to 8 iterations "for feeds from 1e-13 to 1e-9 and pressures from −93 kPa to 100 bar". The test runs one
   feed (1e-9) and two pressures. Loop over the ranges it claims.
7. **The cavity test's "2 mL" is not what the model holds** (same lines). By `compress.rs:27-38` the cavity at the
   floor is `CAVITY × WIDTH × ln 2 = 0.35 L`, not 2 mL. The 2 mL is roughly what the node draws in its 20 steps.
   The assertions do not depend on it.
8. **Test checks only convergence** (`crates/kn-net-fluid/src/tests/counterbalance.rs:229-270`). "The poppet must
   meter it with a drop of a few kilopascals across its knee" is not asserted. Add: at the last step
   `0 < p_chamber − p_line < 10 kPa`, and the poppet's flow equal to the discharge within 1 %.
9. **The energy test does not assert that a strike happened**
   (`crates/kn-physics/src/tests.rs:701-740`). If the member missed the ground or passed through it, the test passes
   with nothing tested. Add: the linear velocity changed by more than 1 m/s within the 15 steps, and the member's
   final height is at least 0.
10. **The stroke time is not pinned** (`crates/kn-net-fluid/src/tests/sectional.rs:48`). Fifteen steps at 240 Hz reach
    full stroke for any `STROKE` from 56 to 62.5 ms. Check the spool's position after 7 steps to 1e-6 against `7/14.4`.
11. **Chain figures** (`crates/kn-stress/src/scenes/machine/winches.rs:142-188`). The leg is 1.224 m, which rounds to
    19 links, not the 18 of the comment, the commit and §23 (the body count, 112 → 172, is 4 × 15 more, which agrees
    with 19). And the capsule's hemispherical caps add 41 % over its cylindrical part: 0.90 kg and 13.9 kg/m by
    centreline length, against the "9.9 kg/m" of the comment. The mass is computed from the shape, so the scene is
    self-consistent; only the figure is wrong.

## Checked and found sound

- `Swing` (`state.rs:159-169`, `318-333`): the matrix is the same exponential map `BodyState::pose` uses, so the
  predicted and the final poses agree for the free turn. The quaternion is unit to rounding and needs no
  normalising. A turn of zero gives the identity; a NaN turn is swallowed as the identity, which only hides a body
  that is already NaN. The signs are right: `h J v + drift` is `(Δx_b + R_b r_b − r_b) − (Δx_a + R_a r_a − r_a)`.
- Determinism: `det::sin_cos`, exact `sqrt`, `abs`, and plain arithmetic; the swing is found per lane from values no
  thread writes during the pass. Nothing depends on thread count or hash order in these commits.
- Code rules in the library files of this round: no `unwrap`, `expect`, indexing or `as` casts; out-of-range access
  goes through `get`. Indexing and `unwrap` appear only in tests.
- The cavity test (`ad36fbb`) is sound: the node settles near −91 kPa with a cavity of about 2 mL, which the 4.2 mL
  a step of the 100 bar feed collapses in its first step.
- The sectional valve's five paths and their openings match their documentation, and the two hand tests compute the
  right sums (including the leak directions).
- Scene A's bank is a true parallel circuit: pressure gallery on the pump's node, the open-centre passages in series
  to the tank, one tank gallery with its own hose.
- Energy: no path was found by which these commits add energy. The remaining first-order term in the contact-induced
  turn (`dth_free + h Δω` as a rotation-vector sum, anchors linear in `Δω`) is the usual limit of an impulse solver
  and is corrected by the next substep; it is not quantified here.
