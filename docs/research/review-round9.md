# Review: core stress gate, round 9

Scope: `55edf3f`, `31a0659`, `d6170e5`, `ac9e9cb`, `5017ad0`, `417aace`, `d1832b0`, `928b4e6`, `08e60a4`, `01e799f`.
Method: reading only. Nothing was built, run or edited. Every scenario below was worked out by hand from the code and
none was reproduced. Line numbers are those of the files at `01e799f` (round 9's last code commit). Later commits up
to `4554eec` were checked: none of them changes the lines cited here, except that `step.rs`'s `turning` is now at line 372.

**Verdict:** three bugs, two of them in the rope bookkeeping and one in the rigid-loop skip. Five risks, and some tests
that claim more than they check. The symmetric pivoting (`d6170e5`) is correct as written: the permutation, the
`L` rows, the early stop and `least_norm` agree, and the pivot order depends only on the matrix values and the rows'
model order, so it is deterministic. Its limit is that it removes only the *basis* artefact of #61. A *genuine* near-dependency still
falls off the same cliff (risk 6).

| # | Severity | Where | In one line |
| --- | --- | --- | --- |
| 1 | bug | `kn-rope/src/rope.rs:281-287` | When the drum runs out, it keeps turning under the rope's full tension while paying out nothing: energy from nothing. Older than this round, and `55edf3f` did not fix it. |
| 2 | bug | `kn-constraint/src/block/tie.rs:51`, `kn-rope/src/capstan.rs:39-47` | A span tight to both its rims: the "held" second rim still moves rope, by the first rim's slide. |
| 3 | bug | `kn-constraint/src/rows.rs:296`, `held.rs:41`, `kn-physics/src/world/readout.rs:35` | A loop that becomes rigidly joined at run time keeps its last impulse forever: a stale load and a stale held force. |
| 4 | risk | `kn-articulation/src/tree.rs:265-279` | The spin exemption takes in hinges with limits or springs, whose angle does enter the dynamics and the rows. |
| 5 | risk | `kn-articulation/src/rk4.rs:91`, `step.rs:348` | A heavy rotor on a light two-axis carrier: gyroscopic nutation is no longer resolved (uncertain). |
| 6 | risk | `kn-constraint/src/dense.rs:86` | The cliff at `DEPENDENT` remains for real near-dependency (a linkage at toggle). Near toggle, a loaded row is dropped. |
| 7 | risk | `kn-rope/src/rope.rs:176-181`, `tangent.rs:70` | The wrap at creation is `arc ∈ [0, 2π)`. A rope that grazes a rim can latch a full turn forever. |
| 8 | risk | `kn-rope/src/rope.rs:279, 289` | Two of `give`'s callers ignore what it took, so rope is made or lost at `SHORTEST`. This contradicts the commit's claim. |
| 9 | risk | `5017ad0`, `928b4e6` | A welded lattice's loads all run along the tree's spanning welds. Scene A's 532 bodies include 360 that are one rigid lump. |
| 10–15 | nit | tests, docs, rules | Tests that pass without their change; a stale doc line; an unvalidated `centre_for`. |

---

## 1. bug: a drum that has run out of rope spins under load (older than round 9; `55edf3f` left it)

**Where.** `crates/kn-rope/src/rope.rs:281-287` (the drum branch of `read`), and `crates/kn-constraint/src/ropes.rs`
(the span row, whose rate includes the drum's material velocity at the tangent point).

**Defect.** The span row is `Ċ = −u · (v_B(b) − v_A(a))`, with `a` taken as a material point of the drum. So a drum
turning to pay out reads as the span going slack, and the solve lets the drum turn. Afterwards `read` pays
`min(−rope, spooled)` into the span. Once `spooled` is 0 it pays nothing. `C = free − |b − a|` is then unchanged,
because the tangent point is geometric. In the next substep the same thing happens again. Nothing models the rope's dead
end on the drum, so the end never binds.

**Scenario (by hand).** A drum with 0.2 m of rope left hangs 500 kg on a hinge driven by a motor coupling, or with no
brake at all. The operator lowers past the end. Every substep, the row treats the drum's surface speed `rω` as relief,
and the spring term, from an unchanged `C`, still pulls at about `mg`. The drum is driven by about `T r` and accelerates. The load does
not descend, because the free length never grows. The drum (or the hydraulic motor turned pump) gains `T r ω` of power
from nothing. A real drum stops at its dead end or rewinds over the top and lifts the load.

**Test.** A drum on a free hinge with `spooled` = 0.2 m, a 500 kg load, stepped for 4 s. Assert that
`½ I ω²_drum + ½ m v² + m g y` never rises above its start by more than 1 J, and that the drum's angle stops growing
within 0.2 m / r of rope. Expected from the reading: the drum's speed grows without bound.

**Fix direction.** When `spooled` would go negative, model the dead end: the span's rate from the drum's rotation
should go into the row as a bilateral stop. Simplest is to make the drum's material velocity count as zero along `u`
once `spooled ≤ 0` and paying out, and add a limit row on the drum's hinge.

## 2. bug: a span tight to both its rims; the second rim slides anyway

**Where.** `crates/kn-constraint/src/block/tie.rs:47-55` (the second tie is skipped) and
`crates/kn-rope/src/capstan.rs:37-47` (`slip` reads the slide from the tight span).

**Defect.** `ties` drops the second tie of a span that is tight to both rims. Its comment says "the second rim holds for this
substep, its slide unrecorded, so it stops slipping". But the slide is stored on the *span*, and the span is shared.
`record_slides` writes the first rim's slide into the row, `solve.rs` copies it into `segments[tight].slide`, and
`capstan::slip` for the second rim reads `segments[tight].slide`. The second rim's `node.slip` is still non-zero, `slid > 0` and
`pulled` hold, so it moves the first rim's amount out of *its own* slack span into the shared tight span, and stays
slipping. The solve held that rim, so the bookkeeping now disagrees with the solve. The total rope is conserved, but it
is put in the wrong spans.

**Scenario.** A rope over two sliding-grip pegs with a heavy pulley block on the middle span and light weights on the
two ends: the rope slides over both pegs towards the middle. In the solve the first peg slips (middle tied to
span 1) and the second holds (span 3 holds its own length). Then the middle span gains `2 × −w_mid` of free
length a substep instead of `−w_mid`, and span 3 loses rope it never gave in the solve. The middle goes slack by that excess
every substep: the block drops in jerks, and the end weight on span 3 is drawn up while its peg was meant to hold.

**Test.** That rig, symmetric, stepped for 1 s with `μ = 0.2` and a quarter turn on each peg. Assert that the middle span's
free length grows at the rate its geometric length grows (to the stretch), within 1 %, and that the two end weights
move equally. A unit test is cheaper: a three-span rope with both rims `slip` towards span 1, `segments[1].slide` set,
and `advance` called. Assert that span 2's free length is unchanged.

## 3. bug: a loop that becomes rigidly joined keeps its last impulse

**Where.** `crates/kn-constraint/src/rows.rs:296` (rows skipped), `crates/kn-constraint/src/held.rs:41-47` (every
`Loop` with `lambda_step > 0` is held as a force), `crates/kn-physics/src/world/readout.rs:35` and `loop_load` (the
load read from `j.lambda`).

**Defect.** Skipped rows never write `j.lambda` or `j.lambda_step`, and nothing resets them when a loop goes from having rows
to having none. `break_joint` and `forget` clear them, but the change can come from the other direction. `add_joint`
grafts a free tree (`topology.rs:119`) and can make two bodies one rigid part around a loop that was already
carrying load. From then on, `loop_load` reports `lambda / h` every step, `break_members` judges a member by that
load, and `hold_forces` applies it as a held force on both links. The moment roughly cancels within the rigid part,
but it enters the tree's transmitted forces, and so the *tree* welds' reported loads.

**Scenario.** Three bodies: A in tree T1, B a free root with C welded to it, and a loop weld A–C (C is not a root, so
it is a loop). Step under gravity: the loop weld carries C and B, say 2 kN. Then `add_joint(A, B, Fixed)`: B
is grafted, and A, B and C are one rigid part. The loop weld's rows go, but `joint_load` stays at 2 kN forever. If it holds a
member, its utilisation stays frozen, and so does the tree welds' share of the held force.

**Test.** That rig: step for 1 s, weld A–B, step for 1 s more. Assert that `joint_load(loop weld)` is zero and that the A–B
weld's load equals the static weight it carries, within 1 %. **Fix:** in `loop_rows` (or once a step) zero `lambda` and
`lambda_step` of a loop that `rigidly_joined` skips.

## 4. risk: the spin exemption takes in limited and sprung hinges

**Where.** `crates/kn-articulation/src/tree.rs:265-279` (`spins_on_its_axis` matches any `Hinge { .. }`), used at
`rk4.rs:91` and `kn-physics/src/world/step.rs:348`.

**Defect.** The rule rests on "its angle enters no link's dynamics". That is false for:
- a hinge with `limits`: `joint_rows` (`rows.rs:240-266`) builds a stop row from `q` only when `q` is within
  `LIMIT_MARGIN` = 0.1 rad at the substep's start;
- a hinge with `angular_stiffness`: `dynamics.rs:48-61` gives `τ = −k q − …`.

`read_bodies` marks contacts, loops and ropes, but not stops or springs. Before `d1832b0` the world split so that nothing
turned more than 0.25 rad a substep. Now an exempt leaf turns `ω h`: at 150 rad/s and 240 Hz, 0.63 rad.

**Scenario.** A balanced disc valve or a round flap (axisymmetric, on a hinge through its centre, with stops at ±1 rad)
is slammed by a 100 N·m drive to 150 rad/s. It starts a substep 0.2 rad short of its stop, so no stop row is built, and
it ends 0.43 rad *through* the stop. The next substep's stop row has `c = −0.43`, and the bias pushes it back at about
`0.43 / h` = 100 rad/s. That is a bounce with up to half its energy again, where the split world would have caught it
within 0.25 rad. A sprung rotor (a torsional damper or recoil drum) loses accuracy but stays stable, thanks to the armature.

**Test.** That disc, its drive and stops, run for 0.5 s at 60 Hz / 4 substeps. Assert that the angle never passes a stop by more
than 0.05 rad, and that the kinetic energy after the first impact is at most the energy before it. Expected: the overshoot assertion
fails. **Fix:** exclude `Hinge { limits: Some(_) }` and non-zero `angular_stiffness` in `spins_on_its_axis`.

## 5. risk: gyroscopic nutation on a light carrier (uncertain)

**Where.** The same rule, `rk4.rs:91` and `step.rs:348`.

**Defect.** The angle is indeed absent from the dynamics, but the *rate* is not. A rotor's angular momentum `I_s ω` couples a
carrier that is free about two transverse axes into nutation at `ω_n ≈ I_s ω / I_t`. For a disc in a light two-axis gimbal,
`I_s / I_t ≈ 2`, so `ω_n ≈ 2ω`. Neither the world split nor the RK4 step length now sees `ω`. The carrier's own `q̇` is tiny
at first, so the RK4 step stays at `h`. Explicit RK4 is unstable for `ω_n h > 2.83`: about `ω` > 340 rad/s at 240 Hz.
By the step-length formula, the wobble then grows until `A ≈ 0.1 / (ω_n h)²` (about 0.7° here) and is sustained, gaining energy.
Not reproduced, so the magnitude is uncertain. Scene A's pump rotors sit on a heavy machine and are far from this.

**Test.** A free gyroscope: a 10 kg disc (0.15 m radius) at 400 rad/s in two 0.5 kg gimbal rings on a fixed post, tipped by
0.1 rad, run for 2 s. Assert that the total energy stays within 1e-4 of its start, and that the precession rate matches
`m g l / (I_s ω)` within 1 %. Compare with the same run with the exemption disabled.

## 6. risk: the cliff at `DEPENDENT` remains for real near-dependency

**Where.** `crates/kn-constraint/src/dense.rs:86` (and the same solve in `project.rs:192`).

**Defect.** The pivoting fixes the case where the dependency is exact and only the *row basis* hid it: what is left is
rounding, far below 1e-6. Where the set is *really* nearly dependent, the smallest share sweeps through `DEPENDENT`. That
happens with a four-bar at toggle, an over-centre latch, a bucket linkage passing dead centre, or hinge axes deliberately a few mrad
out of parallel. Close to the threshold the row is still kept with a pivot near `1e-6 · r`, and its error is amplified about
1e6 times: the #61 failure. Below the threshold the row is dropped. At toggle the row's right-hand side (the load) is
*not* in the span of the kept rows, so dropping it is not harmless. The pin carries nothing, and the linkage separates
at the pin until it leaves the window, about ±1 mrad of crank angle. It is then pulled back by the drift term at full
amplification. This was there before round 9, and pivoting neither causes nor cures it.

**Test.** A planar four-bar (crank, coupler, rocker; the pin closing the loop) driven through toggle at 0.5, 2 and
10 rad/s, with 2 kN on the rocker. Assert that the pin's separation never exceeds 0.1 mm, that the step-to-step load never jumps
by more than 10 times its quasi-static value, and that nothing faults. A smooth filter (damped least squares, `d / (d + ε r)`) would
remove the cliff.

**Determinism.** This was checked: `share` uses only matrix entries and `reference`, the comparison is strict (`>`)
and ties keep the rows' order. The choice depends on the model, not on threads. Near a tie, the dropped combination can flip from
step to step as the bodies turn. For an inconsistent right-hand side this changes which residual is discarded, so expect small
impulse jitter there, not a blow-up.

## 7. risk: a rope that grazes a rim can latch a full turn

**Where.** `crates/kn-rope/src/rope.rs:176-181` (`wrap = TAU · turns + arc` at creation), `tangent.rs:68-71`
(`arc ∈ [0, 2π)`).

**Defect.** An arc that is truly 0, where the rope runs straight past the rim, gets a signed angle of ±rounding. If the rounding is
negative, it maps to `2π − ε`. Before `55edf3f` the wrap was read fresh each time. Now the starting error is latched and
carried by increments forever, and `wrap(i)` clamps only *below* 0. On a builder grid of 5 cm cells, a guide roller or bar laid exactly on the
line between its neighbours is a normal build, not a corner case. The test `a_rope_wound_whole_turns_round_a_bar_wraps_them_all`
checks the level case only along the axes, where the rounding happens to be exact. `a_wrap_kept_through_a_swing…`
(tests.rs:175) asserts that a rope built just *above* level, which in reality would clear the bar, wraps `2π − 0.02`.

**Scenario.** A sliding-grip guide bar (`μ = 0.3`, `turns = 0`) placed in line with a tag rope, the whole rig turned 37° about
the vertical. If the arc rounds to `−1e-17`, the wrap is `2π`, the capstan ratio is 6.6 and not 1, and the rope holds on the bar instead of
running freely.

**Test.** `round_a_bar(0, level)` with the whole rig rotated by 1,000 random turns. Assert `wrap(1) < 1e-9` for each one. Then
`turns = 1` rotated the same way, asserting `|wrap − 2π| < 1e-9`. **Fix:** snap arcs within `ε` of 0 or 2π to 0 (a
grazing rope wraps nothing), or take the starting arc as `(−π, π]` clamped at 0.

## 8. risk: rope made or lost at `SHORTEST` on sheaves

**Where.** `crates/kn-rope/src/rope.rs:279` and `:289`. `give` returns what it took, and these two calls drop it.

**Defect.** The conservation stated in the module is `Σ free + Σ r · wrap + spooled`. At the arrival and departure sides of a rim (not
a drum), `wrap` changes by the full `moved`, while `give` may take less if the span is at 1 mm. The commit message
and `give`'s doc say "no rope is made or lost at the limit", but only the drum and capstan paths honour that.
**Scenario:** a hook block hauled against its sheave (two-blocking) while the hook swings, so the arrival tangent moves
onto the rim. The span stays at 1 mm and the arc grows: rope is made each substep. The amounts are small, because the tension resists, but
it is the same class of error that round 7's finding 3 fixed elsewhere. **Test:** a span at `SHORTEST + 0.1 mm` over a fixed rim, its
end moved so that the arrival point moves 0.01 rad onto the rim. Assert `Σ free + r · wrap` is unchanged to 1e-12.

## 9. risk: lattice load paths, and what scene A's body count means

**Defect.** With the loop welds skipped (and before that, dropped as dependent), every load in a welded lattice runs
through the tree's welds. In `lattice.rs` these are the four chords, each a chain welded to the root. So each chord is reported as a 45 m
cantilever, and the battens and diagonals carry nothing. The motion is right, because the structure is rigid either way, but
`joint_load`, `joint_stress` and member breaking are wrong once anyone gives the welds a `member`. The lattice's welds have none today, so
nothing breaks. **Gate honesty:** scene A grows from 172 to 532 bodies, and 360 of them are one rigid part that adds no degrees of freedom and no rows
(0.63 ms). The "A: 532 of ~1,000 bodies" figure in decisions §24 should say so, or count degrees of freedom or articulated
links. **Test:** a two-bay lattice cantilevered under a tip load, with members on every weld. Assert that a chord's weld load is
within 20 % of a frame analysis (for example by the stiffness method), not the full cantilever moment.

---

## Nits

10. **`5017ad0`'s test `a_welded_lattice_swings_as_one_rigid_body`** (`kn-physics/src/tests/welds.rs:81`) says "its loop welds hold
    with no rows of their own", but it asserts only rigid motion. The tree welds guarantee that with or without the
    change, so the test passes on the parent commit. Assert a row count, or `joint_load(second) == 0`.
11. **`ac9e9cb`'s tests passed before the #61 fix** (the commit says so), so they guard the coupling, not the pivoting.
    "Guards for #61" overstates them. The energy they measure (`couple/tests.rs:47`) leaves out rotational energy and the
    gas's stored energy, so a gain that went into the arms' rotation or the accumulators would pass.
12. **`dense.rs:16`** still says "`m` is left as scratch", but `m` is no longer written. `solve_symmetric` now allocates
    an `n × n` copy every call, up to `MAX_CHANGES` = 32 times an active-set solve. That is cheap now that welded lattices skip
    their rows, but worth reusing a buffer.
13. **`rope.rs:294`** has `turned[1] - turned[0]`: constant indexing into a `[f64; 2]`. Clippy allows it, but rule 5 says no
    indexing, and the lines around it use `.get`.
14. **`SectionalValve::centre_for`** (`kn-net-fluid/src/sectional.rs:61`) does not check its drop. A drop of 0 gives
    `flow / (Cd · MIN_POSITIVE)`, about 1e305 m². A negative drop gives `sqrt(NaN)`, then whatever `det::max` makes of NaN. Return
    `Option` or clamp. The closed-centre leak is now 0.1 % of the larger passage, 2.7 times the old leak, which the module doc does not
    mention.
15. **`31a0659`** is correct. The sweep is one way, so a block solved *before* the block that touches its tree keeps its
    answer for this iteration. That is ordinary Gauss-Seidel and the next iteration catches it, but the doc's "is solved again"
    holds only for later blocks.

## Checked and found sound

- **`d6170e5`:** `swap_symmetric` (only the lower triangle is read afterwards, and the trailing block is kept symmetric); the
  early `break` (Schur diagonals only fall); `least_norm` (all dropped rows come after all kept rows, and their `L` entries are complete);
  the right-hand side permuted in and out.
- **`5017ad0` and `417aace`:** `rigid_part` follows only `Fixed` tree joints, which have no coordinate or compliance. `break_joint`
  splits the tree at once, so the test never reads a stale tree after a break. A split cannot *create* a rigid pair. `World/World` across
  different statics is safe: neither side can move, so the rows had no effect anyway.
- **`55edf3f`:** capstan slip (`given = −give(slack, −slid)`), the drum winding in, `free` flags at bounds, and chained
  offsets and slides (the rope's whole length is held on a free chain, so `Σ w` = 0 and the slides are consistent).
- **`d1832b0` and `01e799f`:** the early return is equivalent (`plain ≥ fastest`). `par_iter` with `det::max` reductions is order-free.
  Contacts are found before `substeps_needed`, so a rotor touching in this step is seen.
- **`08e60a4`:** the orifice sizing and its test are right. The test's 1.5 % tolerance is explained.
