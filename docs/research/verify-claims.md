# Adversarial verification of architecture-review and model-reduction

Scope: the two reports named in the brief, plus their prototypes, checked against the game
code (`kinetic-rebuild/crates/`) and `docs/decisions.md` §12–§23. Nothing in the game repo was
edited and no build was run.

Method: every Python prototype in `architecture-review/` (5 files) and `model-reduction/`
(7 files) was re-run one at a time with `env -u HOME nice -n 10 python3`, each well under the
2-minute cap. All 12 ran to completion and reproduced the numbers the reports quote. The grade
below is about whether those numbers *support the claim*, not whether the printouts match.

---

## 0. Reproduction status

| Prototype | Reproduces? |
|---|---|
| `architecture-review/proto1_sparsity_flops.py` | Yes |
| `architecture-review/proto2_maximal_direct_accuracy.py` | Yes |
| `architecture-review/proto2b_tournier_implicit.py` | Yes |
| `architecture-review/proto3_structural_reduction.py` | Yes |
| `architecture-review/proto4_budget_and_nd.py` | Yes |
| `model-reduction/hydraulic_hose_reduction.py` | Yes |
| `model-reduction/multirate_cosim.py` | Yes |
| `model-reduction/cosim_nonlinear_stress.py` | Yes |
| `model-reduction/event_driven_valves.py` | Yes |
| `model-reduction/spinning_gyro_scene_g.py` | Yes |
| `model-reduction/verify_cayley_and_cbv_accuracy.py` | Yes |
| `model-reduction/electrical_and_structural_reduction.py` | Yes |

The quoted baseline measurements are also genuine: `decisions.md` records Scene I = 112.6 ms
physics + 30.5 ms networks + 8.4 ms welds (§21–22, line 1521), A = 3.4 + 6.9 ms, G = 24.0 ms
(worst 75), E = 0.296 ms, C = 0.435 ms, H = 1.84 ms. None of the *baselines* are fabricated.

---

## 1. Graded claims

### 1.1 "Featherstone makes wheel contacts O(W²) serial on the train" — PARTLY HOLDS (misattributed)

**What it describes is true of this code.** `kn-articulation/src/sparse.rs` implements the
pending-impulse scheme where `span`/`push_impulse`/`pending_at`/`row_mass` each walk a row's path
to the tree root (O(depth)), and `kn-constraint/src/solve.rs::row_mass` calls `t.span` +
`t.respond` per row. Scene I is one 360-link tree of depth 73 with ~1,728 contact rows at mean
depth ~37, so a sweep is O(rows × depth) = O(W²). The proto1 operation-count model (65 MFLOPs a
substep, serial) matches this picture.

**But it is not inherent to reduced coordinates.** The one-huge-island report (rank 1) shows the
apparent inverse inertia Ω satisfies an O(n) outward recursion
(`Ω_i = Q_i X Ω_parent Xᵀ Q_iᵀ + S_i D_i⁻¹ S_iᵀ`), after which a row's mass costs O(1) and rows
batch into subtrees — the *same* Gauss-Seidel order, the *same* answer to rounding, still serial.
That is the standard operational-space-inertia result (Mirtich 1996 ch. 4; Featherstone 2008
ch. 7), not a new solver. So the architecture-review's framing — that reduced coordinates *cause*
O(W²) and therefore the core must be replaced — overstates the case. The O(W²) is an
implementation choice in `sparse.rs`, and it is fixable inside the current method at
O(rows + links) without touching the reduced-vs-maximal representation.

**Corrected number:** O(W²) per sweep today → O(rows + links) with an Ω pass, same answer. The
architecture-review presents this as forcing a maximal-coordinate switch; it does not.

### 1.2 "PGS gives 17.7 % torque error on a 27:1 gear train" — HOLDS numerically, NOT RELEVANT to this code

`proto2` Test 2 reproduces exactly: 100-iteration PGS on a 3-stage 27:1 stop gives 222.16 N·m
vs the exact 270.0 N·m (17.72 %). This is a real property of iterative PGS on high reflected
inertia.

**But the current code does not use PGS for gears.** `kn-constraint/src/block.rs` documents this
exactly: *"A gear train's rows link shafts whose reflected inertias differ by the square of each
stage's ratio, so Gauss-Seidel sweeps barely converge (a 27:1 train hitting its stop bounced off
it instead of holding). The joint rows are few, so each connected block is solved directly"* — a
dense `L D Lᵀ` on `A = J M⁻¹ Jᵀ`, exact in reduced coordinates. The architecture-review's own
table even labels the baseline "Exact in dense block" (line 115).

So the 17.7 % figure correctly discredits *Alternative 1 (pure maximal-coordinate PGS)*, which the
report already rejects. It is not an argument for replacing the current core, because the current
core already solves gears exactly.

### 1.3 "sparse LDLᵀ solves the 72-wagon train exactly in 0.27 MFLOPs, with 29.7× parallelism" — PARTLY HOLDS (conflates two orderings; train has no contacts)

Three numbers are bundled into one sentence and they come from **different, incompatible**
experiments:

* **0.27 MFLOPs factor / 0.13 MFLOPs solve / "0 fill"** — from `proto1`'s *minimum-degree* KKT.
  Reproduced: 271.3 kFLOPs factor, 128.6 kFLOPs solve, fill = 0. But that ordering has
  **parallelism 8.32× and elimination-tree depth 146**, not 29.7× and depth 8.
* **29.7× / etree_depth = 8** — from `proto4`'s *nested dissection*. Reproduced: par = 29.7×,
  depth 8. But that ordering has **fill = 60 and a 247.9 kFLOPs factor**, not "0 fill" and not
  0.27 MFLOPs.

"0 fill" and "29.7× / depth 8" are mutually exclusive: they describe different eliminations of the
same graph. The report cites `proto1, proto4` for the sentence, which concedes the mixing, but the
headline presents them as one factorization.

* **"exactly ... 0.000 mm stretch"** — from `proto2` Test 5, which is a **1-D chain of 72 point
  masses** (10,911 kg each, 40 kN pull). It has no wheels, no hinges, no ground contacts, no
  friction, no rotation. Any direct solver gets 0 stretch on a linear 1-D chain; this tests
  nothing about a "train". The full train (288 wheel hinges, 288×4 frictional ground contacts)
  that the decisive experiment names (line 146) is never actually simulated by any prototype.

* **29.7× is not achievable on the hardware anyway.** The M4 has 10 cores (4P + 6E). 29.7× is a
  critical-path/FLOPS ratio, i.e. an ideal speedup on ~30 processors. The report's own budget
  model (`proto4`) silently uses 5× (25 GFLOP/s across 10 cores ÷ 5 GFLOP/s a core), not 29.7×.

**Corrected picture:** the train factor is ~0.25–0.27 MFLOPs at best, parallelism is ≤ ~8× with
the 0-fill ordering and ~30× theoretical (≈8–10× real) with a slightly worse, 60-fill ordering;
and "exact" has been demonstrated only for a stripped 1-D chain, never for a wheeled train with
frictional contacts.

### 1.4 "zero fill-in with soft contacts folded into diagonal blocks" — PARTLY HOLDS, and misstates contact physics

For the *primal* body graph (soft contacts `Σ_c > 0` folded into the 6×6 diagonal
`M̃_i = M_i + Σ J_cᵀ Σ_c⁻¹ J_c`), `proto1` does report fill = 0 — because the wagon body graph is a
tree and trees are perfect-elimination graphs. So "no fill" is trivially true for a tree-shaped
mechanism, independent of contact folding.

The load-bearing problem is that **folding soft contacts into the diagonal is not an exact solve of
the contact problem**:

* A compliant contact (`Σ_c > 0`) is a spring, not a rigid unilateral constraint. It permits
  penetration proportional to compliance, and its stiffness enters the effective mass
  `M̃_i = M_i + J_cᵀ Σ_c⁻¹ J_c`. Choosing `Σ_c` large enough to be "rigid" raises the condition
  number; choosing it small enough to be "soft" changes the contact accuracy/stiffness. This is
  exactly the soft-vs-hard trade-off the report elsewhere rejects in MuJoCo's primal penalty
  (line 75) while quietly adopting it for its own ground contacts.
* Friction and the unilateral (normal-force ≥ 0, stick/slip cone) complementarity are an LCP,
  not a symmetric positive-definite diagonal fold. The FLOP model (`proto4`: "4 Newton/active-set
  iterations per substep") charges 4 refactorizations but never the cost of the active-set /
  friction-cone solve itself, and assumes the diagonal fold is valid throughout, which it is only
  for the currently-sticking, currently-pressing contacts.

**Corrected:** "zero fill-in" is true and mostly meaningless (a tree). The soft-contact diagonal
fold trades accuracy/stiffness for sparsity and hides the LCP/friction active-set, which the FLOP
count does not price in.

### 1.5 The "0.000 %" and "95 %" accuracy/confidence claims (model-reduction) — PARTLY HOLDS (exact-in-arithmetic statements, over-stated confidence and scale)

* **"0.000000 % dynamical difference" for welded-subtree aggregation** (Proposal 3) is *true in
  exact arithmetic*: a maximal connected set of `JointKind::Fixed` links is a rigid body
  (`kn-articulation/src/dynamics.rs:52` sets `Fixed => (0.0, 0.0)`). The one-huge-island report
  independently reaches the same conclusion (rank 2). This one holds as mathematics.
* **"0.072 % pressure error" hose lumping** (Proposal 2) is *measured but on a toy*:
  `hydraulic_hose_reduction.py` simulates a single 18-node / 45-element ram, not Scene E's
  637-node / 1,682-element network. The 0.072 % error (and the 0.595 % and 28.0 % rejection
  numbers) reproduce, and the report honestly discloses that 0.072 % is 490× smaller than the
  240 Hz Backward-Euler temporal error (36.26 bar vs the 1200 Hz reference). Good.
* **The "637 → 225 nodes / 1,682 → 354 elements" reduction is not measured at all.** Those
  figures are hard-coded arithmetic in `verify_cayley_and_cbv_accuracy.py` (comments + a
  `lumped_elems = 92 + 92 + 40 + ...` line), not a prototype result. They are extrapolated from a
  single-ram toy to the full scene.
* **"95 % confidence" is not a confidence interval.** It is a subjective belief number attached to
  Proposals 2, 3 and 5; nothing is sampled, measured, or bounded to produce 95 %. It reads as
  precision without evidence. The same applies to "85 %", "90 %", "75 %" elsewhere.
* **Selective metric choice.** `cosim_nonlinear_stress.py` prints a 16.0 % *extension*-velocity
  error at the current 240 Hz (`v_ext_err=16.028%`), but the report's co-simulation tables surface
  only `osc_v` and `v_ret` (1.06 % → 10.1 %) while its fidelity section claims "steady speeds ...
  within 1–2 %". The 16 % extension error is real, present in the current model, and not improved
  by the proposal; it is simply not shown.

### 1.6 Cayley gyroscopic integrator — HOLDS for the Cayley map specifically; "Catto loses 78 %" — HOLDS (worst case, off-axis)

* **Cayley Implicit Midpoint conserves KE and all three components of world angular momentum to
  ~1e-14.** `verify_cayley_and_cbv_accuracy.py` reproduces `|ΔKE|/KE ≈ 1e-14` and
  `|ΔL_world|/|L| ≈ 1e-14` at `hω = 0.43` and even `hω = 7.33`. The conservation is a real property
  of the *Cayley* map (Lewis–Simo / Moser–Veselov): it is the momentum map of the discrete flow.
* **Important caveat — it is specific to the Cayley map.** The *other* prototype,
  `spinning_gyro_scene_g.py`, implements "implicit midpoint" with an *exponential* rotation update
  (`q_from_rotvec`), and that variant does **not** conserve the world-frame angular-momentum
  *direction*: its own table shows `dL_vec% = 2.61 %` at `hω = 0.43` (103 rad/s, 240 Hz) and
  20.3 % at `hω = 1.72`, with 23°–140° orientation error. Both files are cited together for the
  "10⁻¹⁴ conservation" claim, but only the Cayley implementation achieves it. The report's
  equation (line 247) is the Cayley map, so the claim is right, but the "midpoint conserves L" is
  *not* a general property of midpoint — it is a property of midpoint + Cayley.
* **"Catto's GDC 2015 implicit Euler loses 78 % KE"** reproduces (78.49 % at h = 1/60, 78.47 % at
  h = 1/240, off-axis 5:1-inertia bar; −78.0 % on the Dzhanibekov bar). This is a genuine,
  well-known property of Backward Euler on tumbling rotation — dissipative at any step size for a
  fixed off-axis spin. It is a **worst case**, not typical (near-principal-axis spin damps far
  less), and the current code does not use Catto's step (it uses RK4-MK, which the same prototype
  shows conserves to 0.0000 %). The 78 % figure is a fair reason to reject Catto's step; it is not
  evidence against the current core.

---

## 2. Cross-cutting methodological patterns (why the case is weaker than it reads)

1. **FLOP counts are dressed as wall-clock.** `proto4` converts FLOPs ÷ GFLOP/s into ms
   ("0.27 MFLOPs → 0.05 ms"). This is an estimate, not a measurement, and it is calibrated to a
   single anchor (the `kn-sparse` `solve_block` timing). The SYNTHESIS's first rule — "accept a
   change only on its measured result" — applies verbatim.
2. **Toy → full-scene extrapolation is the norm, not the exception.** 1-D chain → 72-wagon train;
   single ram → 637-node Scene E; 2-D 80-node frame → 3-D 1,330-node chassis; a 1-D gear train →
   "the driveline". The accuracy numbers are all verified at the small size and asserted at the
   large one.
3. **Linear stand-ins for nonlinear parts.** The train "exactness" test is a linear 1-D tridiagonal
   system. The gear test is 4 scalar shafts. The contacts (friction, complementarity, stick/slip)
   are either absent or folded into SPD diagonal blocks that cannot represent them exactly.
4. **Missing physics in the headline tests.** No prototype solves a wheeled train with frictional
   ground contacts, no prototype solves the gear train *and* the chain *and* contacts together,
   and no prototype measures determinism (1 vs N threads) — which the design doc makes
   non-negotiable and which the maximal-coordinate switch claims to deliver "bit-for-bit".
5. **Accuracy sometimes measured against the method itself.** Hose lumping is scored against the
   240 Hz 6-segment model, not the 1200 Hz reference (the report discloses this; it is a mild
   case). The CBV "0.0000 % steady-state error" is trivial — a first-order pilot lag has zero
   steady-state effect by construction; only the transient error (0.083–0.127 mm, disclosed)
   carries information.

---

## 3. Overall verdict

**The case for switching the core does not hold up as stated.**

* The *diagnoses* are mostly sound and mostly shared: the code's row-walk is O(W²) on deep trees
  (confirmed in `sparse.rs`/`solve.rs`), welds are simulated as 0-DOF mechanisms (confirmed
  `dynamics.rs:52`, and Scene G), the substep clock is global, and the hydraulic/electrical
  networks dominate the frame budgets (confirmed in `decisions.md`). None of that is in dispute.
* The *specific quantitative pillars* of the architecture-review's recommendation are weaker than
  advertised: the "0.27 MFLOPs / 0 fill / 29.7× / depth 8" bundle mixes two incompatible
  orderings; the "exact train solve" was on a wheel-less 1-D chain; "zero fill-in" is trivial for a
  tree and the soft-contact fold is not an exact contact solve; and 29.7× parallelism is unattainable
  on 10 cores (the report's own budget uses 5×).
* The *"we must switch to maximal coordinates"* conclusion is undercut by the one-huge-island
  report, which shows the O(W²) row cost is fixable *inside* the current reduced-coordinate method
  via an O(n) Ω pass (same Gauss-Seidel, same answer), and by the fact that the current code
  already solves gears and loops exactly in blocks — the two things the architecture-review uses
  PGS's 17.7 % to scare away.
* The model-reduction report's *per-proposal* physics claims (hose lumping 0.072 %, welded
  aggregation exact, Cayley conservation, pilot-lag de-folding, Kron reduction, inductance
  ZOH) are individually **reproduced and largely sound at toy scale**, but its "0.000 %" and
  "95 % confidence" framing overstates both the exactness and the evidence: the reductions are
  extrapolated from single-element toys, the confidence numbers are subjective, and one real
  accuracy cost (16 % extension-velocity error at 240 Hz) is omitted from its tables.

**Bottom line:** the correct next step is the one both the parent synthesis and the one-huge-island
report already prescribe — **measure before building**: land the zero-risk, method-preserving wins
(per-island substeps, welded-subtree aggregation, the Ω pass, hose/volume lumping, tank split), and
treat a maximal-coordinate `LDLᵀ` switch as a hypothesis to be beaten by a *standalone Rust spike*
on the real Scene I train and Scene A machine, measured on time, accuracy (gear train, whipping
chain, 10,000:1 ratio) and 1-vs-N determinism — not as a 5–8-round plan justified by FLOP arithmetic
and Python prototypes that never simulated a wheeled train with frictional contacts.
