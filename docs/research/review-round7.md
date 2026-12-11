# Round 7 review

Reviewed `896ab4e`, `144dc5c`, and `3a7c424` by reading the commit diffs and surrounding solver code. No builds or tests were run. Findings are ordered most severe first.

## 1. Bug — chained capstan ties drop earlier offsets and can bind a row to the wrong unknown

**Location:** `crates/kn-constraint/src/block/tie.rs:73-80`, `crates/kn-constraint/src/block/tie.rs:85-96`, `crates/kn-constraint/src/block/tie.rs:118-123`

`kept` removes every row that is tight in any tie. `follow` then looks up each tight row's slack row in `kept`, but a slack row may itself be tight at an adjacent slipping rim. In that case `position` returns `None` and `unwrap_or(0)` silently selects reduced unknown 0. The offset is not accumulated through the earlier tie either.

Concrete case: three consecutive rope spans, with both intervening rims slipping toward the following span. The ties are

- `x1 = x0 + f0`;
- `x2 = x1 + f1`.

Span 1 is tight in the first tie and slack in the second, so it is removed from `kept`. Span 2 consequently falls back to unknown 0 and is reconstructed as `x2 = y0 + f1`, rather than `x2 = y0 + f0 + f1`. If unknown 0 is not the first tie's root, even its matrix column is wrong.

For a numerical example, with ratios 2 and 3 and previous slack impulses 100 N·s and 200 N·s, the physical relations give `f0 = 100 N·s`, `f1 = 400 N·s`, and `x2 = x0 + 500 N·s`; the code gives `x2 = x0 + 400 N·s`. This breaks the capstan tension ratio and produces the wrong transformed right-hand side whenever adjacent sliding rims are active.

The existing capstan tests exercise only one rim, so they cannot reach this case.

**Suggested test:** Add a two-adjacent-capstan integration test with three loaded spans and both rims slipping in the same direction. Check the steady tight-to-slack impulse relation through both rims. Also unit-test the reduced transformation directly and assert `x2 - x1 == f1` and `x1 - x0 == f0`; include an unrelated row before the rope rows to expose the fallback to unknown 0.

## 2. Bug — branch splitting lets the relaxing pass skip a block after an earlier block changed its tree

**Location:** `crates/kn-constraint/src/solve.rs:202-257`, `crates/kn-constraint/src/block.rs:190-200`, `crates/kn-constraint/src/block.rs:231-239`

The relaxing pass marks `touched` for contact impulses, then `solve_blocks` uses those flags to reuse biased answers. Applying a joint-block impulse does not mark any tree as touched.

Before branch splitting, two blocks coupled through a tree were necessarily in the same whole-tree block. After splitting, they can be separate. A concrete failing arrangement is:

1. Tree A has a contact that changes its velocity, so A is marked touched.
2. An early loop row joins A to light branch B0 of tree B, forming block 1.
3. A later active row on separate light branch B1 of tree B forms block 2.
4. B has no contact and starts untouched.

Block 1 solves because it reads A and applies an impulse to B. Block 2 then sees B as untouched and skips, retaining impulses computed before block 1 changed B. The exact whole-tree solve, and a correct block-Gauss-Seidel pass, would recompute block 2 from the new velocity. This can leave stale joint forces and incorrect post-relaxation velocities.

The see-saw test uses one tree and therefore does not cover this cross-tree ordering case.

**Suggested test:** Build the two-tree arrangement above, with the cross-tree loop ordered before the second branch's active stop or loop. Step once with `branch_blocks` on and off and compare both positions and velocities. A focused solver test should also assert that solving block 1 invalidates every later block reading any tree to which block 1 applied an impulse.

## 3. Bug — clamping each span independently creates rope during spooling and capstan slip

**Location:** `crates/kn-rope/src/rope.rs:257-280`, `crates/kn-rope/src/capstan.rs:39-46`

`give` clamps the recipient span to `SHORTEST`, but callers do not reduce the corresponding removal from the donor span or drum by the amount rejected by that clamp. Rope length is therefore not conserved at the 1 mm limit.

Concrete capstan case: the slack span's free length is 1 mm and the tied solve reports 10 mm of slide. `give(slack, -0.01)` leaves it at 1 mm, while `give(tight, 0.01)` adds the full 10 mm. The two spans' total free length increases by 10 mm.

The drum path has the same defect while winding: if the straight span is already at 1 mm and the drum winds 10 mm, `spool.length` grows by 10 mm while the span remains at 1 mm. This is independent of the acknowledged absence of two-blocking contact: even with a minimum free length, both sides of the transfer must use the same accepted amount. The newly created rope can subsequently store elastic energy and produce unphysical tension.

**Suggested test:** Parameterise rope-bookkeeping tests around a span already at `SHORTEST`. For capstan slip and drum winding, assert that every metre added to the tight span or spool is exactly a metre removed from the donor, and that total free plus spooled length is conserved. Include a slide larger than the donor's available length above `SHORTEST`.

## 4. Bug — a slipping capstan transfers rope even when the tied solve has zero tension

**Location:** `crates/kn-constraint/src/block/tie.rs:46-58`, `crates/kn-rope/src/capstan.rs:39-46`

A tied solve at the zero-impulse bound can leave a positive residual on the slack row. `record_slides` stores that residual as `slide`, and `Rope::slip` moves rope whenever `slide * lambda_step > 0`; it does not require either span to carry tension.

A minimal linear-system example is a single active tie with identity effective-mass matrix, zero previous slack impulse, `base_slack = 1 m/s`, and `base_tight = 0`. The reduced row stays at its lower bound with both impulses zero and a positive total residual. The slack row's recorded slide is nevertheless `1 m/s`, so the next `advance` removes `h` metres from the slack span and adds them to the tight span.

Thus, if a rope that was slipping becomes slack, its free lengths can continue changing with no tension and no sliding friction. The one-sided rows correctly switch off force, but the free-length update does not switch off with them.

**Suggested test:** Start a capstan slipping, then move the endpoints so the tied rows go slack and both solved impulses are zero. Assert that the slip state clears and both free lengths remain unchanged. Add a direct tied-solve test for the zero-impulse/positive-residual case above.

## 5. Bug — exactly one full wrap has zero capstan friction

**Location:** `crates/kn-rope/src/tangent.rs:65-77`, `crates/kn-rope/src/capstan.rs:28-35`

`wrap` reduces the signed angle to `[0, 2π)`. Coincident arrival and departure radial directions therefore always produce 0, and neither `Circle` nor `RopeDesc` stores a turn count with which to distinguish zero turns from one full turn.

For a rope laid through exactly `2π` on a sliding rim with `μ = 0.3`, the Euler–Eytelwein ratio should be `e^(0.3 · 2π) ≈ 6.59`. The code computes `e^0 = 1`. A 2:1 tension ratio should hold in this layout but instead starts slipping. Approaching `2π` gives a large ratio, so the friction also discontinuously collapses at the exact configuration.

**Suggested test:** Lay a rope through zero, half, one full, and slightly more than one full turn on an otherwise identical capstan. Verify the stored wrap and the holding threshold for each. The full-turn case needs an explicit winding representation; testing only the two radial directions cannot distinguish the required angle.

## Additional notes

- No concrete defect was found in scene A's conversion in `144dc5c` during this pass.
- The branch key construction itself uses ordered containers and model topology/masses; no thread-count- or hash-order-dependent partition was found.
- The stretch and soft-row coefficients, pull-only row sign, drum layer-radius calculation, and single-rim capstan direction match their stated hand calculations in the cases inspected.
- No new library-code `unwrap`, indexing, `as` cast, or explicit panic was found in the reviewed commits. The `unwrap_or(0)` in finding 1 is safe from panic but numerically incorrect.
