# Review: round 11, part a

Scope: `7fd2803`, `97043db`, `79f89b0`, `3bacdd8`, `5b12350`, `55cd577`, `9fb9960`, `cf094e8`, `296ce40`, `025c659`, `411c8b6`, `8fc71bc`.

Method: reading only, against the commit snapshots. I built nothing, ran nothing and changed nothing in the repo. Line numbers are at `8fc71bc`. Every scenario below is derived from the code by hand; none was reproduced. Uncertain consequences are marked as such.

**Verdict:** three bugs and two risks. The wake fix misses wakes through the public API; the drum's new clamp can wind rope without the drum turning; and the rope bookkeeping still makes rope when an arc unwinds through zero. The network budget itself is deterministic and reports giving up. The #70 time-base fix is sound, but its fuzz oracle still cannot bound the rotational divergence that motivated it.

## Findings, most severe first

### 1. BUG: a body woken through the public API keeps the impulse solved against it as a wall

**Where:** `crates/kn-physics/src/world/step.rs:31`, `:354-365`; one public path that bypasses the intended filter is `crates/kn-physics/src/world/api.rs:247-261` (`apply_force`). `set_joint_drive` through `wake_joint` is another.

**Defect:** `forget_walls` infers that a tree was asleep from the snapshot taken at the start of `step_once`. A public call that wakes a sleeper before `World::step` has already set `t.asleep = false`, so that snapshot says it was awake. Its pair with a genuinely awake neighbour therefore fails both `woken(...)` tests and none of its kept or held impulses is cleared. This is the same stale wall impulse that `8fc71bc` removes only for wakes performed inside `wake_touched` / `wake_islands`.

**Concrete failing scenario:** Use the seed-301389 situation: a light foam box asleep under a heavy awake body whose contact has built a large normal or friction impulse against the sleeping box as an immovable side. Before the step that would wake the foam box through `wake_islands`, call `apply_force` on the foam box with a small finite force. It is now awake before the snapshot, so the old wall impulse is used as its warm start rather than dropped. The fling that the commit fixes for an internal wake remains possible for an external one. A NaN drive that clears a joint and wakes it through `set_joint_drive` reaches the same hole.

**Test:** Reproduce the heavy-awake-body/light-sleeper state (or replay seed 301389 to just before its wake), then wake the sleeper with `apply_force` one step before `wake_islands` would. Assert that its linear and angular speeds stay below the fuzzer's limits and that the pair does not warm-start from the pre-wake impulse. Repeat with `set_joint_drive` on a joint in the sleeping tree. The current filter clears nothing in either variant.

### 2. BUG: the drum clamp mistakes motion of the other rope end for drum rotation

**Where:** `crates/kn-rope/src/rope/clamp.rs:45-70`, especially the `leaving` computed from the current span at `:49-54` and its integration into `past` at `:57-67`. `crates/kn-rope/src/rope.rs:367-380` also leaves the clamp's tracking history untouched by `forget`.

**Defect:** While clamped, `follow_clamp` measures `raw` from the rim's current geometric leaving tangent to the fixed end. That leaving tangent changes when the hook or next node moves, even if the drum's pose is exactly unchanged. The code adds every such change to `past`, and when `past` crosses zero it removes free rope and adds it to the spool. Thus a stationary drum can release the clamp and wind rope merely because the other end swung. The documented release condition is the drum turning back, not the other end moving.

The public `forget` path does not rebase `Clamp::raw`, either. A teleport of the hook can therefore produce the same spurious winding on the next read, despite `forget`'s contract that an external move is not rope moving on a rim.

**Concrete failing scenario:** Run a drum out until it clamps with a small positive `past`, for example 0.01 rad. Hold the drum fixed and move the hook so that the geometric leaving direction reduces `raw` by 0.02 rad. `past` becomes negative, `self.clamp` is cleared, and `spool.length` grows by the rope removed from the span although the drum never turned. Teleporting the hook to produce that same tangent change also works because `Rope::forget` preserves the old `raw`.

**Test:** With a clamped rope and fixed drum pose, move only the hook around the drum and call `advance`. Assert that the spool stays at zero and that no rope is wound unless the drum itself turns back. Repeat the move through `World::teleport` / `Rope::forget`; the assertion fails for the same reason. A sound test needs to distinguish the drum's material rotation from a change in the other span endpoint.

### 3. BUG: unwinding an arc through zero still creates rope

**Where:** `crates/kn-rope/src/rope.rs:298-324` and the public clamp at `:408-413`.

**Defect:** `cf094e8` correctly limits an arc increment to what the neighbouring span gives at `SHORTEST`, but it does not limit an unwinding increment to the arc actually left on the rim. `n.wrap` is allowed to become negative while the span's free length keeps increasing. `Rope::wrap` then hides that negative value with `max(n.wrap, 0)`. Consequently the physical accounting used by the module and its tests, `Σ free + Σ r·wrap`, grows: rope leaves an arc that was already empty.

**Concrete failing scenario:** Start a fixed sheave with a rope exactly level over its top, so its arrival and departure points coincide and its wrap is zero. Move the free end slightly above level. The departure tangent's signed move is negative; the departure branch adds rope to the following span and makes `n.wrap` negative. The public wrap remains zero, so `Σ free + r·wrap` is larger than before. Continuing the motion keeps adding free rope. This is the graze case adjacent to the new tests, not a non-finite or extreme input.

**Test:** Construct the level, zero-wrap sheave, record `Σ segments.free + radius·rope.wrap(1)`, then move the end above level in small increments. Assert conservation to 1e-12 m and assert that the free lengths do not grow after the arc reaches zero. The present code fails both assertions. The new `cf094e8` test covers only a donor span at its minimum; it does not cover an empty donor arc.

### 4. RISK: minmod is a predictor heuristic, not a physical support or energy guarantee

**Where:** `crates/kn-contact/src/point.rs:92-103`, `:117-132`; its use as the whole row warm start is at `crates/kn-constraint/src/rows.rs:222-237`, and as the free-motion force at `crates/kn-constraint/src/held.rs:50-58`.

**Defect:** The smaller-of-two rule does suppress the specific new-impact case, but the cited minmod limiter does not establish a contact-force model. For normal impulses 1 and then 2, the next free motion holds 1 even when the load that produced 2 persists. Support is therefore definitely under-held for that free-motion interval; the later velocity solve is relied on to repair it. Friction is limited independently per tangent component, so its result also depends on the chosen tangent basis.

I did not find a proof here that this cannot add energy, and I have not reproduced an energy gain. What is verified is that a sustained load can lose its held support for a substep. For a chain or light articulated link, that reopens the geometric-stiffness interval for which the held force was introduced. The Roe citation is not evidence of stability for this use.

**Concrete failing scenario:** A general-solver link at rest on a contact receives impulses `λ, 2λ, 2λ` on three successive substeps. On the third, the held normal impulse is only `λ`, so the free motion begins with half the support it needs. Whether the subsequent solve prevents visible sag or an energy rise depends on the linkage.

**Test:** An articulated chain resting across a bar, with its load stepped once and then held constant, at 60 Hz / four substeps and 240 Hz / one. Record motion and energy at substep boundaries, not only at whole-step boundaries. Assert that the persistent post-step load does not produce a one-substep sag or any positive energy increment. Also repeat with the contact normal rotated across the tangent-basis seam to expose friction's componentwise basis dependence.

### 5. RISK: #70's regression oracle still places no bound on angular speed

**Where:** `crates/kn-stress/src/fuzz/physics.rs:139-150` (`bounded`), used by the coupled trial at `crates/kn-stress/src/fuzz/circuits.rs:294-306`.

**Defect:** The commit correctly explains that a spinning rotor can reach enormous angular speed with almost no linear speed, but the fuzz check still requires only angular *finiteness*. Its magnitude check is solely `v.length() > limit`. The six-seed regression therefore detects the original divergence only indirectly if it also causes a network miss, a tree fault, non-finite state or imbalance. A stiff drive that rings rotationally while its network continues to converge can pass every coupled invariant.

The actual time-base change is not a bench-only disguise: `Stage::new` now derives the network step from the world, so the port mean rate and network integration use the same interval. Restricting these coupled trials to 240 Hz agrees with the coupling decision. This finding is about the test's ability to prove the resulting physics sound.

**Concrete failing scenario:** The commit's light rotor on a stiff motor, at the supported 240 Hz world step, diverges in `ω` but happens to leave the network residual at or below one and every pose finite. `bounded` accepts it regardless of whether `ω` is 1e4 or 1e8 rad/s.

**Test:** Add a direct coupled regression for that rotor which asserts both a stated angular-speed bound and `angle_end - angle_start ≈ mean_rate·dt`. Run it at one and four substeps. Keep the network-residual check, but do not use it as the only detector of rotational divergence.

### 6. NIT: new library code uses direct array indexing despite the repository rule

**Where:** `crates/kn-contact/src/point.rs:62-65`.

**Defect:** `ContactPoint::friction` reads `self.lambda_t[0]` and `self.lambda_t[1]`. Rule 5 prohibits indexing in library code even where a fixed two-element array makes the index statically safe. This was introduced with `7fd2803`; the surrounding change otherwise uses safe getters.

**Test:** The repository's no-indexing lint or source guard should reject these two expressions. Destructure the array or use the established getter pattern instead.

## Checked and found sound

- **`7fd2803`:** `carried_to` reconstructs the old world friction vector and orthogonally projects it onto the new tangent plane, so projection cannot increase its magnitude. With an unchanged normal impulse it cannot take a vector outside the true friction cone. The normal row is solved before its friction rows, which then clamp each tangent impulse to `μ λ_n`; I found no new cone violation from the carry itself. The solver, held force and load readout now use the same tangent basis.
- **`97043db`:** keeping sleeper/sleeper and sleeper/static pairs makes the contacts available before the wake without a second detection pass. Pair generation and manifold joining remain ordered, and the new sleep snapshot is collected in tree order. No thread-count-dependent reduction was introduced. Finding 1 is the remaining external-wake hole.
- **`3bacdd8`:** rigid loops have both `lambda` and `lambda_step` cleared before held forces are gathered or loads are read, so the identified stale-force path is closed.
- **`55cd577`:** the new `slip < 0 && solved[i - 1] == 1` condition matches exactly the case in which the preceding rim owns the shared tight span in `ties`; the second rim no longer moves that slide a second time.
- **`9fb9960`:** a small negative signed arc now maps to zero rather than almost `2π`, while explicit whole turns remain separate. The creation-time full-turn latch is fixed.
- **`296ce40`:** a non-finite drive now clears both effort and damping, wakes the joint, increments a deterministic refusal counter and includes that counter in the full state. The former persistent-force path is closed.
- **`025c659`:** the 64-attempt cap is a fixed per-component counter, independent of scheduling and wall clock. Exhausting it returns `None`, increments `gave_up` and leaves `converged = false`; it does not silently report success. A singular component no longer returns an error that discards healthy components' solves. The final residual is taken from the resulting component states rather than left at the failed whole-step value. I found no deterministic or reporting bypass in the budget itself.
- **`411c8b6`:** deriving `Stage::dt` from `World::settings().step` fixes the demonstrated factor-of-four rate/time mismatch rather than merely weakening a physics assertion. The remaining issue is the oracle in finding 5.
- **`5b12350`:** the original pay-out-with-an-empty-spool path is removed: the free span can receive only the rope actually left on the spool, after which a material end point applies the rope force to the drum. Finding 2 is a separate defect in following that end point. The module explicitly acknowledges that reverse wrapping after half a turn is not modelled; I did not count that acknowledged approximation again as a new finding.
