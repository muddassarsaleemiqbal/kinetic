# Network solvers: where a 5–10× breakthrough is

Research only: no product code was written and no build was run. Repo paths are relative to the rebuild repository's
root. The prototypes are in `network-solvers/` beside this file (Python with numpy, single-threaded, each under a
minute).

## Verdict

**Best single bet: run Newton only on the nonlinear part of the network.** About 90 % of a hydraulic network's elements
are exactly linear in their present regime: laminar hose segments, oil volumes above the cavity's knee, and cylinder
chambers. Today they are all marked nonlinear and evaluated at every stamp. Their part of the matrix stays the same
from step to step while `dt` and the regimes hold. Factorise that linear part once, condense it onto the nodes the
nonlinear elements touch (a Schur complement; Dommel's compensation method in EMTP), and iterate Newton only on that
small system.

On scene E's real topology (the model reproduces the measured 629 unknowns exactly), a Newton iteration then:
- evaluates **140 elements instead of 1,669** (11.9×);
- solves **169 unknowns instead of 629**;
- factorises with **2.3× fewer** multiply-subtracts.

Expected gain:
- **2.5–4× of CPU on E-type and A-type hydraulics**, and 1.5–3× on scene C;
- **6–12× of wall clock on E**, combined with the cheapest lever (#2, one tank port per line). Today one shared tank
  node glues each hydraulic network into one serial component.

Confidence:
- about 70 % for ≥ 2.5× CPU on E;
- about 40 % for ≥ 5× CPU;
- about 75 % for ≥ 5× wall clock on E with #2.

The rule stays deterministic: the partition and the orders depend only on the model. Results move only by rounding and
by within-tolerance Newton differences.

Approaches the measurements argue against:
- **Jacobian reuse:** chord Newton diverged on the prototype; a kept Jacobian needed 25 element passes a step against
  today's 11.
- **Linearly implicit stepping:** one solve a step is accurate (5 bar, against backward Euler's own error of about
  26 bar), but it makes or loses litres of oil.

## 1. What a step costs today (the cost model the ranking rests on)

**Scene E** (0.296 ms a 240 Hz step, one hydraulic component of 629 unknowns, 1,682 elements):

| Part | Count a step | Unit cost | Share |
|---|---|---|---|
| Element passes (stamp or residual) | ≈ 6 (decisions §18: 6.14 stamps; §21: "four to solve, two at the commit") × 1,682 | ≈ 20 ns each, dispatch and buffers included | ≈ 200 µs, 65 % |
| Numeric factorisations | ≈ 4–5 × 2,820 multiply-subtracts | 15.5 µs each (§21: "the work is the bookkeeping") | ≈ 70 µs, 25 % |
| Triangular solves, 46 port lines, commit | about 4 solves; 46 lines in 16 µs (§18); 1,682 commits | | ≈ 30 µs, 10 % |

- Everything in E is serial: one component, because every line returns to the one tank node. Parallel element
  evaluation was measured slower (§21).
- Element mix (`kn-stress/src/scenes/hydraulics.rs`, `parts::hose`):
  - 1,008 `Volume`s (two at every hose node, one from each adjoining segment), linear above −56 kPa gauge (`compress::FAR`);
  - 504 `Hose` segments, exactly linear while laminar (`f = 64/Re`);
  - 40 `Cylinder`s, linear in pressure above the knee;
  - 40 valves, 40 checks, 24 reliefs, 8 accumulators and 4 pumps, nonlinear.
- Every hydraulic element returns `nonlinear() == true` unconditionally, so none of it reaches the linear-stamp cache
  (ab2fc44).

**Scene A's network** (6.9 of 10.3 ms a frame, about 1.7 ms a step on roughly 300–380 nodes, one component through the
tank):
- it costs about 6× E's step on half E's nodes, so it is iteration-bound: about 50–90 stamps and trials a step, at
  about 20 µs a stamp. That is the convergence work another agent is on.
- The levers here multiply onto whatever that work achieves:
  - a cheaper iteration (#1, #4, #5);
  - only the circuit that struggles iterating (#2).

**Scene D** (0.976 ms, four 5,157-node AC components side by side):
- a linear component's step evaluates every element three times:
  - the stamp;
  - `scaled_residual` after the solve (`component.rs`, the `!nonlinear` branch);
  - the commit's check (`network.rs`). `residual_here` is never set on the linear path, so `pick` evaluates again.
- Then every element commits.
- Each 8-terminal `Line` zeroes and stamps a dense 8×8 complex Jacobian (1 KB) for its 16 non-zeros. Each evaluation
  also does one complex division per conductor.
- About 97 % of D's steps change nothing. The faults come every 120 steps and last 3. Generators turn steadily, and
  the phasor loads and lines are stateless.

**Scene C** (0.435 ms, 44 zones side by side, 138 stamps a step):
- the diodes are its only nonlinear elements: about 550 of 15,067;
- each `Cable`'s heat node is joined into its electrical component by the union-find. The cable's Jacobian couples
  nothing to it (`kn-net-dc/src/cable.rs`: the heat is explicit, from the last commit). About 2,250 of C's 10,623
  unknowns are thermal nodes carried through every electrical factorisation and solve.

### What the prototypes measured

`network-solvers/hydro_group.py` models one scene-E group:
- a pump, reliefs, accumulators, ten 100 mm cylinders lifting 4 t;
- 6-segment 16 mm lines, tandem-centre valves and checks;
- 156 nodes plus the rods' mass equations, solved together.

It runs at 240 Hz by backward Euler, from a settled state, with every valve cycling (60 steps):

| Method | Factorisations a step | Element passes a step | Max pressure difference from today | Oil made or lost |
|---|---|---|---|---|
| Today: Newton and line search to 1e-10 m³/s | 6.05 | 11.15 | 0 | 3.8e-6 mL |
| Backward Euler at 480 Hz (half its own error at 240 Hz) | | | 13.2 bar | |
| Linearly implicit Euler (one iteration) | 1 | 1 | 5.2 bar | **3.2e5 mL** |
| Two Newton iterations, fixed | 2 | 2 | 2.3 bar | 2.8e3 mL |
| Chord Newton (Jacobian of the step's start) | 1 | 28.7 | **diverged** | |
| Jacobian kept across steps, refreshed on poor contraction | 1.0 | 24.7 | 3.2 bar | 950 mL (hit the 30-iteration cap) |

`network-solvers/schur_structure.py`, on scene E's topology as the scene builds it:

| Case | Unknowns | Factor multiply-subtracts | Elements a Newton iteration |
|---|---|---|---|
| Today (scale 1) | 629 (measured: 629) | 3,252 (measured: 2,820) | 1,669 hydraulic |
| Line hoses laminar: Schur system on the nonlinear nodes | 169 | 1,412 | 140 |
| 30 % of line segments turbulent | 314 | 1,992 | 285 |
| Every segment turbulent (volumes still linear) | 629 | 3,252 | 620 |
| Scale 8, lines laminar | 5,025 → 1,345 | 26,016 → 11,296 | 13,345 → 1,120 |

The eliminated linear nodes (460 at scale 1) cost 1,840 multiply-subtracts once per regime change, plus about 2,300
multiply-adds a step to carry the right-hand side through them.

`network-solvers/bypass_share.py` measured the share of nodes that move less than 1 Pa in each Newton iteration on the
same group: 1.5 %, 22 %, 48 %, 78 %, 92 %, 93 % in iterations 1 to 6. From the fourth iteration on, most elements could
be bypassed.

## 2. The ranked list

Gains are for the network step at ×1 unless stated. "CPU" is work, and "wall" is the gate's measure on ten cores. Every
item keeps the solve's order a function of the model alone, so 1-thread and N-thread results stay bit-identical. "Hash
changes" means today's hashes move by rounding or within-tolerance differences and must be re-recorded, as rounds 5–6
did.

### 1. Newton only where the network is nonlinear: regime-linear condensation onto a bordered-block Schur system

**What.**
- An element states whether it is linear at its present operating point, and over what range of its terminal
  potentials. This would be a new `Element::linear_range` (or `regime`), next to `nonlinear()`.
  - a laminar `Hose` is linear while `|Δp| < 2300 · 64 · scale`;
  - a `Volume` and a cylinder chamber are linear above `FLOOR + FAR · WIDTH`;
  - a lamp is linear within a solve already;
  - an AC line and load always.
- At a component's build, and when a regime changes, nodes touched only by linear-in-regime elements are ordered
  first (minimum degree among them) and the rest after. This is a constrained minimum-degree order; `Lu::ordered`
  already takes a caller's order.
- Because the nonlinear stamps touch only the trailing rows and columns, the leading rows' factors are constant. So
  is the leading elimination's contribution to the trailing rows, `A₂₁ A₁₁⁻¹ A₁₂`. Keep that "Schur base" `S_lin`.
- Per step: forward-substitute the linear elements' history terms through the constant `L₁₁` (about 2,300
  multiply-adds for E).
- Per Newton iteration:
  - evaluate only the nonlinear elements;
  - form `S = S_lin + their stamps`, then factor and solve `S`.
- At the end: back-substitute for the linear nodes. Their equations hold exactly, so no residual pass over them is
  needed.
- `S` is naturally bordered-block-diagonal: a 3–4-node block per valve circuit (P, A, B, sometimes the cap port),
  bordered by the shared manifold, return and tank nodes. A dense per-block kernel avoids the sparse bookkeeping
  entirely.
- **Exceptions.** An element that leaves its range in mid-solve is handled in one of two ways:
  - as a low-rank correction (#8, Woodbury on `A₁₁` through `solve_at`'s elimination-tree paths);
  - or by falling back to today's path for that component for the step, and re-partitioning at the next.

**Expected gain.** E per iteration:
- 140 evaluations at about 25 ns, about 3.5 µs, against about 34 µs;
- `S` factor of 1,412 operations, about 5–8 µs at today's bookkeeping or about 2 µs as dense blocks or #5's op list,
  against 15.5 µs;
- solve, about 1 µs.

That is about 8–12 µs an iteration, against about 50–55 µs.

Per step: about 6 iterations (the commit's check now evaluates only the nonlinear elements), plus about 5 µs of
right-hand-side work, plus the commit (about 25 µs, cut by #4) and the ports (16 µs). In total about 100–120 µs:
**2.5–3× CPU on E**, about 4× once #4 and #5 shrink the fixed parts.

With 30 % of line segments turbulent the gain falls to about 1.8–2.2×, so hose laminarity matters. It holds in the
scene: 16 mm lines below about 50 L/min are laminar, and a group of ten shares the pump's 122 L/min. The prototype found
64 % of its elements linear at a step's first stamp, with its volumes already merged per node; it would be about 80 % in
E's element count.

Other scenes:
- **A:** its sectional valves and counterbalances are nonlinear, but its hose segments and volumes are not. Expect a
  3–5× cheaper iteration, multiplying whatever the convergence work leaves.
- **C:** only the diodes are nonlinear. A zone's Newton would run on about 2 nodes a rectifier circuit plus the bus,
  with the zone's linear backbone factorised once a step, not about 3 times. Expect 1.5–2×.

**Accuracy and determinism.**
- The same equations are solved to the same tolerances, and the linear equations are now solved exactly by a direct
  solve rather than to tolerance. The differences are rounding and Newton's stopping point: hashes change.
- The linear flows reach the residual through a product, so the 61e2b1b hazard (rounding of carried flows through
  gigohm paths) reappears. The same fix applies: re-stamp the linear part when the residual is within tolerance but
  the step is not.
- The order is a function of the model: deterministic. Components still run side by side; within one, the work is
  serial and in a fixed order.

**Risks.**
- Regime flicker can churn the partition and with it the symbolic work. A hose near Re 2,300, or a volume at the
  cavity knee, would do it. Mitigations:
  - a hysteresis band on the regime test;
  - a structural classification ("this hose can never pass Re 2,000 at its pump's full flow" stays linear for good);
  - the Woodbury exception path, so the order never changes in play.
- A cavitating hose interior is the hard case. Fall back to today's path for that step.
- The design is new code in `kn-sparse` (a two-level factor) and in `component.rs`, the most delicate file.

**Sources.**
- Dommel, "Digital computer solution of electromagnetic transients in single- and multiphase networks", *IEEE Trans.
  Power Apparatus and Systems* PAS-88(4), 1969; and "Nonlinear and time-varying elements in digital simulation of
  electromagnetic transients", *IEEE Trans. PAS* PAS-90(6), 1971. The compensation method: a fixed-conductance
  linear network factorised once, nonlinear branches solved against its Thévenin equivalent.
- Alsaç, Stott and Tinney, "Sparsity-oriented compensation methods for modified network solutions", *IEEE Trans.
  PAS* PAS-102(5), 1983.
- Rabbat, Sangiovanni-Vincentelli and Hsieh, "A multilevel Newton algorithm with macromodeling and latency for the
  analysis of large-scale nonlinear circuits in the time domain", *IEEE Trans. Circuits and Systems* CAS-26(9), 1979.
- Duff, Erisman and Reid, *Direct Methods for Sparse Matrices* (Oxford, 1986; 2nd ed. 2017), on bordered block forms
  and partial refactorisation.
- Vlach and Singhal, *Computer Methods for Circuit Analysis and Design* (Van Nostrand Reinhold, 1983; 2nd ed. 1994),
  on node tearing and reduced systems.

**Experiment.**
1. Add counters behind the existing `profile` feature, as experiment 0, so the cost model above is measured rather
   than estimated:
   - element passes by element type;
   - factorisations and multiply-subtracts;
   - solves;
   - Newton iterations and line-search trials;
   - time in eval, factor, solve, commit and ports.
2. Implement `linear_range` for `Hose`, `Volume` and `Cylinder` only, with E's partition fixed at build (a static
   classification).
3. Run a **shadow test**:
   - from today's state at each of 240 steps, take one step with both solvers;
   - compare every node's potential (≤ 10 × its `potential_tolerance` + 1e-9 relative) and every port's effort
     (≤ 1e-6 relative);
   - then run 2 s free and compare the rods' travel (≤ 0.1 mm) and the tank's contents (≤ 1e-9 m³).

**Acceptance.**
- E's network step ≤ 0.12 ms at ×1 on a quiet machine (load stated);
- no unconverged solve;
- conservation ≤ 1e-12 at every commit;
- the 1-thread and 10-thread hashes agree;
- `just fuzz` coupled and circuit failure counts no worse than today's (40 coupled, 0 circuits in 4 min from seed
  200000).

**Files.**
- `crates/kn-net-core/src/element.rs` (the regime API);
- `crates/kn-net-core/src/network/component.rs` (partition, `S_lin`, the iteration on `S`);
- `crates/kn-sparse/src/lu.rs` plus a new `lu/schur.rs` (a two-level factor: leading once, trailing each call; split
  solves);
- `crates/kn-sparse/src/order.rs` (constrained minimum degree);
- `crates/kn-net-fluid/src/{hose,volume,cylinder}.rs`.

### 2. Tear hydraulic networks at the reservoir: one tank port per line

**What.**
- Today's `Tank` has one outlet node, and every pump inlet and return in E and A joins it. So each machine's
  hydraulics is one component, solved serially, and any circuit's hard step makes every circuit iterate. That is §11's
  lesson about C's zones, again.
- The tank's head is already explicit within a step: `Tank::flow` reads `contents` from the last commit.
- A real reservoir has a port for each line. Give each line its own port, a Norton source at the step's head through
  the fitting's conductance. Then sum the ports' flows into the contents at commit.
- The union-find then splits a machine into one component per pump circuit (E: 4 × k; A: 4), solved side by side, each
  iterating alone.
- Implementation options:
  - **(a)** `TankPort` elements whose head the scene's coupling layer sets each step from a reservoir it owns, adding
    their flows back at commit;
  - **(b)** better, a general `Element::couples(i, j)` pattern. The union-find and the symbolic pattern use it, so
    a multi-port tank (and a cable's heat terminal, waste item W4) declares that its terminals are uncoupled within a
    step. The element's evaluation must then be split per component. Option (a) is simpler.

**Expected gain.**
- Wall clock: about `min(circuits, cores)` × load balance. **E ×1: 3–3.5× (4 equal groups); E ×8: about 7–8× (32
  groups on 10 cores); A: 2–4×**, more if one counterbalance's knee is what drives A's iteration count.
- CPU: unchanged, or slightly lower: a circuit that converges stops early.
- At the owner's 100× bar (8,500 hoses, about E ×16, extrapolated 4.6 ms a step today), this alone is about 8×.

**Accuracy and determinism.** The tank's head lags by one step within the step, as it already does. The tank node's own
pressure, about 2e4 Pa above the head at 2e-3 m³/s through `OUTLET`, becomes each port's own. Conservation is exact: the
contents advance by the summed port flows. Components already run deterministically side by side.

**Risks.** It is a model change: hashes change, and the A and E scenes must re-wire their returns. If the tank is ever
modelled as pressurised or sealed (a bootstrap reservoir), its compliance is small and tearing is wrong. The rule must be
stated: tear only at a store whose time constant `C / ΣG` exceeds 100 steps. The vented tank's is about 2e4 s.

**Sources.**
- Sangiovanni-Vincentelli, Chen and Chua, "An efficient heuristic cluster algorithm for tearing large-scale networks",
  *IEEE Trans. Circuits and Systems* CAS-24(12), 1977 (tearing at nodes).
- Merritt, *Hydraulic Control Systems* (Wiley, 1967), on reservoir and port practice.

**Experiment.** Re-wire `scenes/hydraulics.rs` and `scenes/machine/oil.rs` to one port a line, then compare:
- **(i)** component counts;
- **(ii)** E ×1, ×2 and ×8 network steps against today's, interleaved at the same load;
- **(iii)** A's network share and unconverged count.

**Acceptance.**
- E ×1 ≤ 0.1 ms;
- E ×8 ≤ 0.4 ms;
- the tank's contents conserved to 1e-12 m³ a step;
- hashes agree at 1 and 10 threads;
- the cylinder trajectories within 0.1 mm of today's over 2 s. The tank's pressure moves by at most `Q / OUTLET`,
  about 0.2 bar, which sets this tolerance.

**Files.**
- `crates/kn-net-fluid/src/tank.rs` (ports and reservoir);
- `crates/kn-stress/src/scenes/{hydraulics.rs,machine/oil.rs}`;
- for option (b), `crates/kn-net-core/src/network/newton.rs` (`ensure_components`) and
  `crates/kn-net-core/src/element.rs`.

### 3. Change tracking and latency: do not re-solve what did not change (SPICE bypass, at three levels)

**What.**
- **(a) Component level, exact.** A component is skipped when all of these hold:
  - no element was touched through `get_mut` (the network already sees every touch: it clears `residual_here` there);
  - no port's rate moved;
  - `dt` is unchanged;
  - no element's stamp depends on committed state (`Element::history()`, true for volumes, inductors, capacitors and
    batteries; false for AC lines, loads, transformers and closed breakers);
  - its last solve converged.

  A skipped component keeps its potentials and residual; only stateful elements (a breaker's thermal memory, a fuse's
  heat) commit.
- **(b) Component level, with a tolerance (SPICE latency).** An element reports how far its stamp has drifted since
  the component's last solve, in flow units (`|ΔG · v| + |Δi|`): a lamp's warming, a cable's resistance with
  temperature. The component is latent while the summed drift stays below 0.1 of its flow tolerance. Measured
  against the last *solved* parameters, the error cannot accumulate.
- **(c) Element level in Newton.** From the second iteration, an element whose terminals moved less than a threshold
  since its last evaluation (1 Pa hydraulic, 1e-5 V electric) contributes `f_last + J_last Δv` and `J_last`. This is
  Nagel's bypass. The prototype measured 78–93 % of nodes moving under 1 Pa in iterations 4–6.

**Expected gain.**
- **D: ≥ 10× on average** (97 % of its steps are unchanged); event steps unchanged.
- C: 1.3–2× (about half its zones see no toggle in a step, and warm lamps drift below tolerance).
- E: (c) saves about 2 of 6 passes, about 1.3–1.5× on its evaluations. (a) and (b) give E nothing: every valve moves.
- A: 1.2–2× from (b) on idle circuits once #2 splits them.

**Accuracy and determinism.**
- (a) is exact. A recomputed solve would differ only by the last bits of one iterative-refinement step on an exact
  solution, so hashes change in their last bits.
- (b) and (c) carry a bounded error below tolerance.
- All decisions are functions of state, so they are deterministic.

**Risks.**
- (a) misses a change that bypasses `get_mut` (an element mutated through its own interior state). The `history()`
  contract must be strict, with a debug check that recomputes and compares.
- (c) needs per-element storage of the last `f` and `J`: about 50 bytes a two-terminal element.
- The worst frame is not improved, and the gate's hitch budget is the worst frame.

**Sources.**
- Nagel, *SPICE2: A Computer Program to Simulate Semiconductor Circuits*, UC Berkeley ERL-M520, 1975 (bypass,
  section 4).
- Rabbat, Sangiovanni-Vincentelli and Hsieh, 1979 (latency), above.
- Newton and Sangiovanni-Vincentelli, "Relaxation-based electrical simulation", *IEEE Trans. Computer-Aided Design*
  3(4), 1984 (event-driven latency).

**Experiment.**
- (a) on D first. Shadow-compare skipped against recomputed potentials: ≤ 1e-12 relative.
- Acceptance: D's average ×1 network step ≤ 0.15 ms, with the worst frame no worse than today's.
- (c) on E: count bypassed evaluations, then run the shadow test of #1.

**Files.**
- `crates/kn-net-core/src/{element.rs,network.rs,network/newton.rs,network/component.rs}`;
- `crates/kn-net-ac/src/*.rs` (`history`: false);
- `crates/kn-net-dc/src/{lamp,cable}.rs` (drift).

### 4. Typed, structure-of-arrays element kernels and sparse stamp patterns

**What.**
- Today each element is a `Box<dyn Element>`. Every evaluation:
  - clears and refills `Vec` buffers;
  - zeroes an `n × n` Jacobian;
  - goes through `terms: Vec<Vec<usize>>`, `slots: Vec<Vec<usize>>` and `linearised: Vec<Vec<S>>`.
- A laminar hose's arithmetic is one multiply, yet it costs about 20 ns.
- Keep elements of a kind in flat arrays: an optional `Kernel` per type that evaluates a slice and writes flows and
  stamp values straight to precomputed slots.
- Let an element declare its stamp pattern: a 4-conductor line is four 2×2 branches, not an 8×8 block. Cache values
  that are fixed through a step, such as a line's `1/Z` at the step's `ω`.
- NEON gives two f64 lanes on the M4. Most of the gain is from removing overhead, not from SIMD.

**Expected gain.**
- Per-element cost from about 20 ns to about 2–4 ns for linear kinds and about 10–15 ns for orifices and hoses.
- E: 1.4–1.8× (more before #1, less after it).
- D: 2–3× on each pass (dense 8×8 complex zeroing is about 1 KB a line a pass).
- C: about 1.3×.
- The commit pass benefits as much.

**Accuracy and determinism.** Summation into the node sums follows the kernels' order instead of the element order, so
hashes change. The order is fixed, so the results are deterministic.

**Risks.** It is the largest refactor of the list, it touches every domain crate, and the clean dynamic interface
(`Element`) must stay as the reference implementation. A kernel's results can be checked against the `dyn` path.

**Sources.**
- Kundert, "Sparse matrix techniques", in Ruehli (ed.), *Circuit Analysis, Simulation and Design* (North-Holland, 1986)
  (stamp pointers precomputed per element).
- Vlach and Singhal, 1983/1994, on element stamps.

**Experiment.**
- Kernels for `Hose`, `Volume`, `Cylinder`, `DirectionalValve`, and for AC `Line` and `Load`, behind a flag.
- A micro-benchmark per kind: ns per evaluate-and-stamp. Acceptance: ≤ 4 ns for linear kinds.
- E and D steps in one binary, flag on and off, interleaved.

**Files.**
- `crates/kn-net-core/src/{element.rs,stamp.rs,network/component.rs}`;
- `crates/kn-net-fluid/src/*`;
- `crates/kn-net-ac/src/{line,load}.rs`.

### 5. A compiled numeric refactorisation: the elimination recorded once as an operation list

**What.**
- The pattern and the order are fixed per topology. Record §21's sparse-accumulator elimination at symbolic time as a
  flat list of `(target slot, multiplier slot, source slot)` and pivot-inversion steps, in exactly today's order.
- The numeric factor then becomes one tight loop over the list, with no scatter, gather or range lookups. This is
  SPICE2's code-generated LU (Nagel 1975) done as data.
- It is the KLU-style refactorisation on a fixed pattern. KLU's other parts give nothing new here:
  - **BTF:** on a symmetric pattern its blocks are the connected components, already found by the union-find;
  - **AMD:** fill quality is the same as the existing exact minimum degree; AMD only orders faster;
  - **supernodes:** these matrices average about 5 entries a row, so supernodes are trivial.

**Expected gain.** §21 measured 15.5 µs for 2,820 multiply-subtracts (5.5 ns each); an op list runs at about 1 ns each.
- **Factorisation 3–5× faster, bit for bit the same as today** (same operations in the same order), so **hashes are
  unchanged**.
- E: about 1.2–1.3× overall; more where factorisations dominate (C's zones refactor every iteration; D's fault frames).
- After #1, it speeds up the `S` factor too.

**Accuracy and determinism.** Identical bits.

**Risks.** Memory is 8–12 bytes an operation: small for networks, but too large for `kn-structure`'s weld frames
(2.08 M stored entries). Use it only below a size threshold.

**Sources.**
- Davis and Palamadai Natarajan, "Algorithm 907: KLU, a direct sparse solver for circuit simulation problems", *ACM
  Trans. Math. Software* 37(3), 2010 (refactorisation on a fixed pattern; read the paper, not the LGPL code).
- Nagel, 1975 (code-generated LU).
- Gustavson, 1978.
- Amestoy, Davis and Duff, "An approximate minimum degree ordering algorithm", *SIAM J. Matrix Anal. Appl.* 17(4),
  1996.
- Pothen and Fan, "Computing the block triangular form of a sparse matrix", *ACM Trans. Math. Software* 16(4), 1990.

**Experiment.** A `Program` built in `Lu::ordered`, and `factor` run from it.

**Acceptance.**
- every `kn-sparse` test and every stress hash unchanged bit for bit;
- E's factorisation ≤ 4 µs at ×1;
- C's network step improved, interleaved.

**Files.** `crates/kn-sparse/src/lu.rs`, plus a new `crates/kn-sparse/src/lu/program.rs`.

### 6. Multirate by physics: slow domains out of the fast matrix

**What.**
- **(a) Thermal nodes.** A cable's heat node is numerically decoupled already (its heat is explicit from the last
  commit) but structurally joined (waste item W4).
  - Split it out by declared coupling (#2's `couples`), or keep cable heat in its own small network.
  - Step it at 60 Hz, or exactly: a single node of capacity `C` and loss `UA` has the closed-form exponential update
    `T ← T_air + (T − T_air − P/UA) e^{−UA·h/C} + P/UA`.
  - Its time constant is about 90 s for a 1 mm² PVC cable (`kn-stress/src/scenes/parts.rs`'s figures).
- **(b) AC phasors.** They are quasi-static. Their answer changes only with topology, loads or speed. #3(a) makes them
  event-driven at no extra design cost.
- **(c) Classic multirate integration** (Gear and Wells) of hydraulics against electrics is not needed. They share no
  matrix: the pump motors couple through the multibody ports.

**Expected gain.** C: 1.2–1.4× (about 21 % fewer unknowns, and about 30 % fewer element evaluations in the linear cache);
more on harnesses with more cables. The owner's 100× bar is 12,800 cables, so this matters there. E, A, D: none beyond #3.

**Accuracy and determinism.** A cable's temperature lags by at most 1/60 s against a 90 s time constant: below 2e-4 of
any change. It is deterministic.

**Risks.** A fuse's or cable's protection law that reads temperature must read it at the same rate. Thermal couplings
that are genuinely implicit (a radiator's coolant against its air) stay in the fast matrix.

**Sources.**
- Gear and Wells, "Multirate linear multistep methods", *BIT* 24, 1984.
- Incropera and DeWitt, *Fundamentals of Heat and Mass Transfer*, 6th ed. (lumped capacitance).

**Experiment.** C's unknowns a zone, before and after, and its step, interleaved.

**Acceptance.** Cable temperatures within 0.01 K of today's over 60 s of scene C; C's ×1 step ≤ 0.35 ms.

**Files.**
- `crates/kn-net-core/src/network/newton.rs`;
- `crates/kn-net-dc/src/cable.rs`;
- `crates/kn-net-heat/src/elements.rs`;
- `crates/kn-stress/src/scenes/parts.rs`.

### 7. A conservative commit, so the commit's Newton finish can be skipped

**What.**
- About 2 of E's 6 passes a step are the commit's check and finish. They are paid because the port correction is
  linear and the network is not.
- If every store's content were advanced by the fluxes at the committed potentials (`held ← held + h Σ inflow`)
  rather than set from the pressure, oil would be conserved by construction whatever Newton's residual. A finish
  error would then be a pressure slightly off its content, corrected by the next step's solve, not oil made or lost.
- It needs every hydraulic node to hold some oil. Today a check-to-valve passage has none, so it is algebraic: its flux
  mismatch cannot be absorbed. Giving such nodes their real passage volume, a few cc, is also more faithful.

**Expected gain.** 1.3–1.5× on E and A (2 of about 6 passes), plus a structural conservation proof that no longer
depends on the tolerance.

**Accuracy and determinism.** The pressure carries the finish's error for one step. Its size must be measured first:
the experiment records the commit correction's magnitude today. At 1/60 s §4 found up to 60 % of pump flow committed
along the line; at 1/240 s it is unmeasured.

**Risks.**
- The prototype's version, `lic` in `hydro_group.py`, fed each node's correction into one store. It drifted further
  from today's results (16 bar) than plain one-step linearisation, because the algebraic nodes had no store.
- This one needs every node to hold oil before it can work. It is a physics change, and needs the owner's or parent
  agent's sign-off under the "conserving to 1e-12" rule, whose meaning it changes: the oil is exact, the node law is
  not.

**Sources.** Merritt, section 2.3. Wylie and Streeter, *Fluid Transients in Systems* (Prentice Hall, 1993), on
conservative lumped volumes. LeVeque, *Finite Volume Methods for Hyperbolic Problems* (Cambridge, 2002), on the flux
form.

**Experiment.** Instrument today's commit: the infinity norm of the potentials' change in the finishing Newton, per
step, in E and A.
- If it stays below about 1 kPa on 99 % of steps, build the flux-form stores behind a flag and shadow-test them.
- Acceptance: passes a step ≤ 4.5; oil exact to rounding; rods within 0.1 mm over 2 s.

**Files.**
- `crates/kn-net-core/src/network.rs` (commit);
- `crates/kn-net-fluid/src/{volume,cylinder,accumulator,compress}.rs`;
- the scenes, which would add the passage volumes.

### 8. Rank-k updates (Sherman–Morrison–Woodbury) and partial refactorisation

**What.** Not a general speed lever for these networks. Valuable in two roles:
- **(a) The exception path of #1.** An element that leaves its linear range is a rank-1 or rank-2 change to `A₁₁`. It
  is solved through `solve_at`'s elimination-tree paths, so the order and the Schur base need not be rebuilt in play.
- **(b) Event frames for the hitch budget.**
  - A fault at one bus of D's 5,157-node grid is a rank-3 change. Solve it by Woodbury with three `solve_at` calls
    rather than a refactor.
  - A switch in a C zone is rank 1, but a zone is small (about 240 unknowns): refactoring costs microseconds, and
    Woodbury gains nothing there.
- §18 found the ×8 hitches are "ordinary frames of four network steps, not rebuilds", so (b) helps only once #3 and #4
  shrink those.

**Expected gain.**
- (a) enables #1 without partition churn.
- (b) brings D's fault frames to about the solve cost: a 5–20× cut of the event frame's network part at ×4 and ×8.

**Accuracy and determinism.** Woodbury's rounding grows with the update's conditioning. Cap k (say 8), refactor beyond
it, and refactor at the next quiet step. It is deterministic.

**Sources.**
- Hager, "Updating the inverse of a matrix", *SIAM Review* 31(2), 1989.
- Alsaç, Stott and Tinney, 1983 (compensation is Woodbury with sparse vectors).
- Tinney, Brandwajn and Chan, "Sparse vector methods", *IEEE Trans. PAS* PAS-104(2), 1985.
- Davis and Hager, "Modifying a sparse Cholesky factorization", *SIAM J. Matrix Anal. Appl.* 20(3), 1999.

**Experiment.** D at ×8 with Woodbury for faults: the worst frame and the bus voltages against a full refactor (≤ 1e-9
relative).

**Files.** `crates/kn-sparse/src/lu.rs` (`solve_at` reused), `crates/kn-net-core/src/network/component.rs`.

### 9. Jacobian reuse: chord and Shamanskii Newton (measured: negative here)

**What.** Keep the factorisation across iterations (chord) or across k iterations (Shamanskii), saving factorisations at
the price of linear convergence.

**Evidence.** On the prototype:
- chord Newton from each step's start Jacobian **diverged**;
- a Jacobian kept across steps, refreshed on poor contraction, needed **24.7 element passes a step against today's
  11.2**, and refreshed nearly every step.

The causes are the valves' orifices near zero pressure drop, nodes with no oil whose pressure jumps tens of bar in a
step, and spools moving every step. Today's factorisation is about 25 % of E, and an element pass about 11 %, so trading
one for several is a loss.

**Expected gain.** Negative on E, A and C. D needs none: it reuses already when the stamp is identical.

**When to revisit.** After #1 and #4, a pass costs about 3 µs and the `S` factor about 2 µs. Shamanskii with a refresh
every 2 iterations might then break even. Not worth an experiment before then.

**Sources.** Kelley, *Iterative Methods for Linear and Nonlinear Equations* (SIAM, 1995), chapter 5; Kelley, *Solving
Nonlinear Equations with Newton's Method* (SIAM, 2003).

### 10. Linearly implicit steps, companion models linear per step, and explicit schemes (measured: not without #7)

**What.** One linear solve a step, with the Jacobian at the step's start: Rosenbrock–Euler, or a W-method such as ROS2
(already chosen for stiff trees in §15). Or make every stiff element a per-step linear companion.

**Evidence.** On the prototype:
- one solve a step stays within **5.2 bar** of today's pressures, a fifth of backward Euler's own error at this step
  (about 26 bar);
- two solves stay within **2.3 bar**;
- but the node laws are left with an error equivalent to **3.2e5 mL** (one solve) and **2.8e3 mL** (two) of oil made
  or lost in 60 steps, against today's 3.8e-6 mL.

That breaks the gate's "conserving to 1e-12" outright, unless #7's flux form and real passage volumes come first.

Explicit integration is impossible for the hydraulics: a 1 m, 16 mm segment's `C/G` is about 1e-5 s against a 4.2 ms
step, a stiffness ratio of about 400. It is fine for the thermal nodes (#6).

**Expected gain.** It would be 3–6× on E if conservation is solved structurally. Confidence that it can be made to pass
the gate: low (about 20 %).

**Sources.**
- Hairer and Wanner, *Solving Ordinary Differential Equations II* (Springer, 2nd ed. 1996), sections IV.7 and VI.3
  (Rosenbrock and W-methods, index-1 DAEs).
- Verwer, Spee, Blom and Hundsdorfer, *SIAM J. Sci. Comput.* 20, 1999 (ROS2).

**Experiment.** Only after #7: ROS2 on the flux-form network, shadow-tested as in #1.

### 11. Hose lines as transmission lines (TLM): rejected at 240 Hz

**What.**
- Model each hose as a lossy delay line whose delay is one step: the bilateral delay line, or transmission line
  modelling, used by fluid-power simulators.
- Every component is then solved locally against the lines' waves from the last step. There is no global matrix, and
  everything is parallel.

**Why not here.**
- The delay must equal the step. A 1 m line at about 1,070 m/s has a delay of 0.93 ms, against 4.2 ms at 240 Hz.
- Stretching it adds parasitic inductance `Zc · h`, about 4.5× the line's real oil inertance. That creates resonances
  that do not exist in the machine. "Everything real" rules it out.
- It would be the right tool at a 0.1–1 ms step.

**Sources.**
- Auslander, "Distributed system simulation with bilateral delay-line models", *J. Basic Engineering* 90(2), 1968.
- Krus, Jansson, Palmberg and Weddfelt, "Distributed simulation of hydromechanical systems", 3rd Bath International
  Fluid Power Workshop, 1990.

### 12. Waveform relaxation, and parallel elimination inside one component: low

**Waveform relaxation.** It iterates subsystems over a time window and converges fast only for weak coupling. The
networks' strong couplings are inside a circuit. Across circuits they already couple only through the multibody ports,
which their explicit-with-damping drives handle. Source: Lelarasmee, Ruehli and Sangiovanni-Vincentelli, "The waveform
relaxation method for time-domain analysis of large scale integrated circuits", *IEEE Trans. Computer-Aided Design*
1(3), 1982.

**Elimination-tree-parallel factorisation.** It is bit-identical: each row's operations keep their order, and only
independent subtrees run together. But a row costs a few nanoseconds, and §21 measured that work this fine loses to
task hand-off. It is worth it only for a single very large component, which #2 removes from the hydraulics; D's grids
are already four components.

**The port coupling's rate.** 240 Hz is the floor for stiff cylinders (§4: `ω h` = 6 at 60 Hz). Resolving cylinders
less often is the same explicit coupling that rang. The gain at the ports is in #7 (skipping the finish), not in a
slower rate.

## 3. Combined estimate by scene

| Scene | Today, ×1 | Order of work | Estimated after | Gain (wall) | Confidence |
|---|---|---|---|---|---|
| E hydraulics | 0.296 ms a step | #5, #2, #1, #3c, #4 | 0.025–0.06 ms | 5–12× | medium |
| E ×16 (8,000 hoses, the 100× bar) | about 4.6 ms a step (extrapolated from ×8's 2.31) | the same | 0.15–0.35 ms a step (0.6–1.4 ms a frame) | 13–30× | medium-low |
| A's networks | about 1.7 ms a step | the convergence work (other agent), #2, #1, #4 | 0.1–0.4 ms a step | 4–15× | low (iteration-bound; unmeasured) |
| C harness | 0.435 ms | #5, #6, #3b, #1, #4 | 0.12–0.25 ms | 2–3.5× | medium |
| D grid | 0.976 ms (event frames: about 1 ms) | #3a, #4, #8b | average ≤ 0.1 ms; event about 0.3 ms | ≥ 10× average, about 3× event | high (average) |

The gains do not simply multiply. #1 shrinks what #4 and #3c work on. The ranges above discount for that overlap.

## 4. What is fundamentally wasteful in the current design

- **W1. One tank node glues each machine's hydraulics into one serial component.**
  - A vented tank is a near-ideal head: its compliance `A/(ρ g)` is about 2.3e-4 m³/Pa, against a hose node's 1e-13.
    Its pressure is already explicit within the step.
  - Yet the single outlet node makes every circuit iterate when any one does, on one core: §11's lesson about C's
    zones, again (#2).
- **W2. `nonlinear()` is a static flag.**
  - Every hydraulic element returns `true`, though about 90 % are exactly linear in their present regime: laminar
    hoses (`f = 64/Re` is exact), and volumes and chambers 40 widths above the cavity's knee (the code's own cutoff).
  - None of them reaches the linear cache, and every Newton iteration and line-search trial evaluates all 1,669 (#1).
- **W3. Two `Volume` elements at every interior hose node**, one from each adjoining segment (`parts::hose`).
  - They double E's largest element class, 1,008 where about 510 would do.
  - Merging them changes the cavity model, whose compliance, `CAVITY`, is per element, not per litre. A merged
    node's cavitation would be half today's. That is a modelling question (it is arguably a bug that the cavity's size
    does not scale with the volume) and should be settled first.
- **W4. Terminals with no Jacobian coupling are still coupled structurally.**
  - A cable's heat terminal joins its electrical component (union-find over all terminals; symbolic pairs over all
    terminal pairs), though the stamp writes zeros there.
  - About 21 % of C's unknowns are thermal nodes carried through every electrical factorisation and solve.
  - Elements should declare their coupling pattern (#2(b), #6).
- **W5. A linear component evaluates every element three times a step** (stamp, the post-solve residual, the commit's
  check), then commits it.
  - The linear solve is exact up to rounding, so neither residual pass is needed.
  - D, which changes nothing on 97 % of steps, pays all four passes on every step (#3, and drop the redundant passes
    outright).
- **W6. Dense `n × n` Jacobians per element.**
  - A 4-conductor AC line zeroes and stamps an 8×8 complex block, 1 KB, for 16 non-zeros, and recomputes `1/Z` (a
    complex division a conductor) on every evaluation.
  - `between` and `shunt` patterns should be declared, not materialised (#4).
- **W7. Per-element overhead far above per-element arithmetic.**
  - `Box<dyn Element>`, `Vec<Vec<…>>` for terminals, slots and linearisation points, and per-evaluation buffer clears.
  - A laminar hose's law is one multiply but costs about 20 ns to evaluate and stamp (#4).
- **W8. The sparse factorisation spends about 5.5 ns per multiply-subtract on bookkeeping** (§21), on a pattern that
  never changes between topology events. Record the elimination once (#5).
- **W9. The commit evaluates every element's law again** (a hose's inner Newton on its Reynolds number, the orifices'
  square roots) at the point the last stamp already evaluated them, whenever the potentials did not move after it.
  Flows could be kept from that stamp.
- **W10. Everything steps at 240 Hz and to full Newton tolerance**, including:
  - heat nodes with about 90 s time constants;
  - quasi-static AC phasors that change only on events;
  - linear nodes whose equations a direct solve satisfies exactly (#1, #3, #6).
- **W11. Conservation is proved through Newton's tolerance, not by construction.**
  - Oil is conserved only because every node's law is solved to 1e-10 m³/s, so the commit must finish Newton (about a
    third of E's passes).
  - A flux-form store would make conservation structural (#7). It needs every node to hold some oil, which is also the
    real machine.

## 5. Notes on the prototypes

- `network-solvers/hydro_group.py [steps] [methods]`:
  - one E-like group solved together with its rods' mass equations, with the laws written from the crates' cited
    sources (Merritt, White, Haaland);
  - the check valves and reliefs are simplified smooth laws, and the accumulator a smooth isentropic law;
  - the valve periods are 1–3 s, more active than E's 6–14 s, so its Newton starts farther from the answer than E's
    (iteration 1 moved a node about 9e5 Pa, against E's about 6.5 kPa). Its iteration counts are an upper bound on E's.
- `network-solvers/schur_structure.py [scale] [turbulent share]`:
  - scene E's graph as `scenes/hydraulics.rs` builds it;
  - the minimum-degree rule of `kn-sparse/src/order.rs`;
  - multiply-subtracts counted as `d²` a pivot, which overstates the measured 2,820 by about 15 %.
- `network-solvers/bypass_share.py`: per-iteration node movement on the same group.
- Not measured here, and needed before any of the above is built: experiment 0's counters in the real code. The
  per-item gains above rest on §18 and §21's figures and on operation counts, not on a profile of the current binary.
  The first implementation round should start by recording them.
