# Pre-validation: damage and wear (Phase 1g)

Research only, 2026-12-12. No product code, no builds. Prototypes are in `prevalidate-damage-wear/` (Python 3 and
NumPy; each runs in under 30 s; their outputs are saved beside them as `*.out`).

**Every number here is an estimate.** The estimates come from operation counts priced from the core's measured
numbers (scene I's weld checks, its factor sizes, the plates' factor times in `decisions.md` §18–§21), NumPy
prototypes, and closed forms. None was measured in the real core. Treat each as a hypothesis until the stress bench
measures it. Reference values marked **[memory]** were reproduced from memory and must be checked against the source
before they become test values.

Designs reviewed (in `kinetic-rebuild/docs/`):
- `design/damage-wear.md`, `design/damage-wear-impacts.md`, `design/damage-wear-structure.md` and
  `design/damage-wear-wear-faults.md`;
- `design/consistency.md`, `design/lod.md`, `design/lod-systems.md` and `design/README.md`;
- `PLAN.md` §17, §17.6a and §25, `fidelity.md`, and `decisions.md` §12–§25 (welds: #56, #59, the 60 Hz check).

Other inputs:
- the core crate `kn-structure` (`member.rs`, `frame.rs`, `check.rs`), read only;
- `SYNTHESIS.md`, `spikes/reduced/RESULTS.md`, `contact-model.md`, `model-reduction.md`, `architecture-review.md`
  and `gpu-compute.md`.

---

## Verdict

The models the designs choose are the right ones, and their hand values are right. I recomputed STR-02, -04, -05,
-06 and -07, IMP-01, and WR-01, -03, -07 and -10, and each matches to the printed digits. Archard pads with the
design's coefficients last 36,000–61,000 km on a mixed drive, which is what real front pads do.

The structure side is costed too low, though, and it has two stability faults. Scene I has 1,330-node welded groups.
For groups that size:

**Cost.**
- A break costs 7–14 thread-ms, not "< 0.05 ms". That is 1.2–2.5 ms on the frame, plus an 86 ms refactor off it.
- A factor costs 9.4 KB a node, not 1.2 KB.
- The pseudo-force plastic hinge needs 128–7,100 solves to converge, not zero refactors.
- Influence matrices cut scene I's 8.4 ms of weld checks to about **0.6–1.8 ms**. The research's 0.05–0.15 ms is 4–30×
  too optimistic. Its Cauchy–Schwarz screen flags every weld; a triangle-inequality bound flags 11 %.

**Stability.**
- Today's check takes one step's contact force, λ/h, as a static load. So whether a weld breaks depends on the step,
  not on the steel. A 400 kg drop reads 5.6 times ultimate at 240 Hz and 22 times at 960 Hz. The physical answer is
  4.4.
- Breaking every overloaded weld at once turns one break into 5–11 bodies.
- Together these are the signature of #59.

**Fidelity gaps.**
- A weld today is a beam of a declared section checked against the material's ultimate strength. It has no throat,
  so it never yields and never hinges.
- Rigid groups have no structural dynamics, so fatigue comes out 6–11 times too low on rough roads.
- An `f32` Miner sum counts 0–179 % of high-cycle damage.
- IMP-03's expectation contradicts its own formula.
- The Cowper–Symonds constants change IMP-01 by 1.65×.

**With the fixes, the design can be built within budget:**
- energy-equivalent impact loads;
- event-to-event breaking;
- Woodbury updates for breaks and hinges;
- a weld-throat model;
- modal fatigue, computed off the critical path;
- an `f64` damage sum.

---

## 1. Cost

### 1.1 Method

Prices come from the core's own measurements, not from flop rates guessed for the machine:
- **Back-solve.** Scene I's checks take 8.4 ms a frame on 10 threads for 72 chassis frames (plus 288 small wheel
  frames). That is **1.17 thread-ms a chassis back-solve**, everything included (`decisions.md` §21). A chassis
  factor is 1.04 M stored entries for 7,980 unknowns, about 12.5 MB with indices.
- **Numeric factors.** A 900-node plate factors in 48 ms and a 1,600-node plate in 240 ms (`decisions.md` §20). They
  are scaled as n^1.5 for plate-like groups.
- **Dense arithmetic** (influence tables) is priced at 2–6 GFLOP/s a thread. The low end matches the core's measured
  sparse back-solve, about 1.8 GFLOP/s; the high end is a contiguous `f64` GEMV that auto-vectorises in safe Rust.

The accuracy prototypes use a 30 × 19 plate of scene I's pitch and section (0.1 m, 60 mm square welds, 1,091 welds),
because a dense 70 × 19 frame does not fit NumPy comfortably. Its port layout is scene I's: four wheel hinges and two
hitches, 6 × 6 + 6 centrifugal = **42 load modes** (`weld_cost.py`).

### 1.2 Weld and member checks: the 100,000-part vehicle (scene I)

| Method | Operations a chassis a check | Scene I, a frame (10 threads) | Source |
|---|---|---|---|
| Today: sparse LU back-solve, 60 Hz with sharp-load checks | 2 × 1.04 M (2.1 MFLOP) + gather | **8.4 ms measured** | `decisions.md` §21 |
| Influence table, every weld evaluated (42 modes × 2,571 welds × 8 components) | 1.73 MFLOP | 2.1–6.2 ms | `weld_cost.py` |
| Influence table + triangle screen at 0.5 of ultimate (11 % evaluated) | ~0.41 MFLOP | **0.5–1.5 ms**, ~0.6–1.8 ms with the load gather | `weld_cost.py` |
| Influence table + Cauchy–Schwarz screen (architecture review) | flags 100 % of welds | no gain | `weld_cost.py` |
| Research claims | — | 0.05–0.15 ms (architecture review), 0.25–0.5 ms (model reduction) | 4–30× optimistic |

**Findings.**
- The influence table is exact: 7.6e-13 relative against direct solves over 12 states, crash-like ones included.
- The triangle bound, Σⱼ wⱼ |Gᵦⱼ| · |c|, is a median 4.1 times loose.
- With the load scaled so the worst weld sits at scene I's 0.34 of ultimate, it sends to full evaluation:
  - 51 % of welds at a 0.3 threshold;
  - 11 % at 0.5;
  - 1 % at 0.8.
- The Cauchy–Schwarz bound, ‖Gᵦ‖ ‖c‖, flags every weld at every threshold: the modes mix newtons, newton-metres and
  rad²/s², and its norm cannot separate them. Drop it.

**Three limits on influence tables:**
1. **Contacts at arbitrary nodes** (a crash, a rock under the frame) are not ports. A struck group falls back to an LU
   back-solve on that check: 1.17 thread-ms for a chassis-size group, microseconds for a small one.
2. **Memory.** A table holds a group's welds × 8 components × its modes, in `f64`:
   - 6.9 MB for one unique scene I chassis, shared by its 72 copies;
   - about **270 MB for 100,000 welds in unique groups**.

   A player's 100,000-part vehicle is mostly unique groups. Keep full tables only for shared shapes and groups with few
   ports. Elsewhere store the per-weld bound row (welds × modes) and evaluate flagged welds by back-solve.
3. **Fatigue cannot use the fracture screen.** A weld's fatigue matters from its cut-off upward: Δσ_L = 32 MPa for
   category 80, a utilisation of about 0.07. Nearly every loaded weld passes a 0.07 screen. §1.4 covers fatigue.

### 1.3 Breaks: refactor, Woodbury, and the collapse

`weld_cost.py` breaks welds on the held factor by Sherman–Morrison–Woodbury, as `damage-wear-structure.md` §6.1
proposes. Against a refactor, the stresses agree to 4–5e-11. The cost the design leaves out is the extra back-solves:
one for each rank column.
- **A weld whose loop survives:** rank 6, since a beam's 12 × 12 stiffness has rank 6.
- **A part that detaches** (two welds): rank 18. The detached piece is singular in the old factor and must be
  grounded with 6 more columns, or split into its own group.

| Break in a group of | Woodbury (extra back-solves) | Refactor (numeric, scaled) | Design claim |
|---|---|---|---|
| 1,330 nodes (scene I chassis) | 6–18 solves = **7–21 thread-ms; 1.2–2.5 ms wall** on 6–10 threads | **86 ms**: background only | SMW "< 0.05 ms"; re-split "< 0.5 ms" (1g.1 exit) |
| 300 nodes, plate-like | ~1.5–4 thread-ms | 9 ms | — |
| 100 nodes, plate-like | ~0.3–1 thread-ms | 1.8 ms: refactor in frame is fine | — |
| A lattice member group (tree or chain, ≤ 50 nodes) | — | µs; or tree statics, no factor at all (#65) | — |

- **What stays cheap.** The topological split and the parallel-axis mass split stay cheap: scene I measured 0.08 ms.
  The 0.5 ms exit criterion is right for those and wrong for "stresses valid again".
- **A rank budget.** After k breaks in one group, each later solve pays 2 n (6k) extra flops. At about 5–10 breaks
  (rank 30–60) that doubles the solve. So a background refactor starts and is taken up at a fixed step count, as
  frames met in play are today (480 steps). Woodbury keeps every weld checked in between. Today's design leaves the
  group's welds **unchecked** for those 2 s, just when a cascade would happen.
- **The collapse (DW1).** A frame's budget, after the rest of the scene, buys:
  - about **2–3 chassis-size breaks**, or
  - about **30–60 breaks in 100-node groups**.

  The rest wait for the next check, in priority order, which the event-to-event rule (§3.2) needs anyway.
- **Keep welded groups small.** Over about 300 plate-like nodes, split the group into substructures joined at
  interface nodes: Guyan or Craig–Bampton condensation (Guyan 1965; Craig and Bampton 1968). A break then refactors one
  substructure and the small interface system.

### 1.4 Fatigue

- **Rainflow is cheap.** A turning-point filter is about 5 ns a sample, and the four-point stack only works at
  reversals: about 0.1–0.2 ms a frame for 16,000 hot-spots.
- **Stresses at every hot-spot are not.** They are the influence table's full evaluation, **2.1–6.2 ms a frame** for
  scene I at 60 Hz.
- **Two levers remove that from the critical path:**
  1. **Skip what cannot damage.** Track each weld's long-horizon bound on its stress range. Below its cut-off Δσ_L it
     takes no damage, exactly, for steel (EN 1993-1-9 §7.1). Aluminium has no cut-off, so its 2 MPa deadband is an
     approximation, stated.
  2. **Defer the rest.** Fatigue is not latency-critical. Record each awake group's 42 mode coefficients a check
     (336 B; about 20 KB/s a group). Evaluate the hot-spots' stresses and rainflow in a background job, and commit the
     damage at fixed step boundaries (every 240 steps). This is deterministic, it costs the same CPU off the frame, and a
     crack still appears within a second of its cause.
- **On-frame cost.** About 0.1 ms (recording) plus 0.2–3 ms of background CPU, depending on how many welds see
  ranges above the cut-off: **measure it** on scene I.

### 1.5 Impacts, crush and denting

- **A crush row is a capped contact row.** The cap and the stroke cost about 50 ns more a crushing row. In
  `dent.py`, a 1,400 kg car at 10 km/h on two crash boxes gives:
  - 41.9 mm of residual crush at 240 Hz and 45.9 mm at 2,400 Hz;
  - a 12 g peak at both rates.

  240 Hz is adequate, within 9 % in this simple integrator. The real solver must do better for IMP-02 (§2.4).
- **`DeformCage` cost** is the design's own figure, not prototyped: 8 µs a struck panel. That is 16 vehicles at LOD0
  × about 5 struck panels × 8 µs ≈ 0.6 ms in a crash frame, plus the collider refit and the GPU upload.

### 1.6 Wear and corrosion

- **Accumulators:** 15,000 active items × 5 ns × 4 steps = **0.3 ms a frame**. The design's "< 0.2 ms for 100,000
  parts" holds only if idle parts are skipped (parked, unloaded or asleep).
- **The 1 Hz commit:** 0.3–0.6 ms if done in one frame. Spread it over 60 frames (item id mod 60): about 0.01 ms a
  frame, deterministic.

### 1.7 Memory

| Item | Design | Estimate | Basis |
|---|---|---|---|
| Sparse factor a node | ~1.2 KB | **9.4 KB** plate-like, ~1–2 KB lattice or chain | 1.04 M entries × 12 B / 1,330 nodes |
| 100,000 nodes in unique welded groups | 25–60 MB | **0.1–0.9 GB** (lattice to plate) | same |
| Influence tables, 100,000 welds, unique groups | 5.2 MB a shared chassis | 270 MB (`f64`), 135 MB (`f32`) | `weld_cost.py` |
| DW1 damage-and-wear peak | ≤ 72 MB | 0.15–1.0 GB unless groups are capped or substructured | above |
| Fatigue hot-spots, 20,000 active | 3.2 MB | 3.2 MB (agree) | — |

### 1.8 The cost table

These are per 60 fps frame: four 240 Hz steps, one structure check and the wear amortised. Rows marked "with LOD"
assume LOD0 for the 16 nearest vehicles; at LOD1 and beyond there is no `DeformCage`, a fracture screen only, and
frozen rainflow (`lod-systems.md` §2.3).

| Scene or item | Design (avg / worst) | Estimate, all at LOD0 | Estimate, with LOD | Basis |
|---|---|---|---|---|
| Scene I weld fracture checks | today 8.4 measured | **0.6–1.8 ms** | same (one vehicle) | §1.2 |
| Scene I fatigue, every weld | not stated | 2.1–6.2 ms on frame; **~0.1 ms on frame + 0.2–3 ms background** if deferred | frozen beyond LOD0 | §1.4 |
| One break, chassis-size group | < 0.05 ms; < 0.5 ms | **1.2–2.5 ms** wall (7–21 thread-ms); refactor 86 ms off-frame | — | §1.3 |
| Plastic hinge onset, indeterminate group | 0 refactors | pseudo-force 128–7,100 solves; **Woodbury 1–2 solves a hinge** | — | §2.2 |
| DW1 collapse | 3.5 / 7.5 ms, cap 4 ms | ≤ 8 ms only with a work-unit cap of ~2–3 big or ~30–60 small breaks a frame | — | §1.3 |
| DW2 pile-up, damage and wear | 2.8 / 6.0 ms | ~1–3 / 4–8 ms (not prototyped beyond crush) | ~0.5–1.5 / 3–5 ms | op counts |
| Crush rows | — | ~50 ns a crushing row | same | §1.5 |
| Wear accumulators + commits, 15,000 items | < 0.2 ms | 0.3 + 0.01 ms | less (idle skipped) | §1.6 |
| Rainflow ingestion, 16,000 hot-spots | — | 0.1–0.2 ms | 0 beyond LOD0 | §1.4 |
| DW3 one simulated year | < 12 s headless | only by duty-rate extrapolation, ΔD = Ḋ Δt, not by simulation (a year at 240 Hz is 7.6e9 steps) | — | — |

**Where it lands in the shared frame.** `consistency.md` §3.1 puts structure inside the physics core's 2.30 ms. Scene
I's checks alone (0.6–1.8 ms) take most of it, so fatigue must be deferred for scene I's whole frame to fit beside
Spike R's physics (about 4 ms) and its networks.

---

## 2. Fidelity

### 2.1 Welds are not welds yet

`kn-structure/src/member.rs` checks a weld as a straight beam of a declared section (scene I's are 60 mm squares). It
takes `σ_vm` at the outer fibre against the material's **ultimate** strength:
- it is elastic until it snaps;
- the weld's throat plays no part;
- yield is reported but changes nothing.

`cantilever.py` builds an SHS 100 × 100 × 5 S355 cantilever, 1.0 m long, welded all round to a plate by a fillet of
throat *a*. The weld group is treated as a line (Blodgett 1966; Shigley table 9-2: S_w = b d + d²/3) and checked by
EN 1993-1-8's directional method (`β_w = 0.9`, `f_u = 470 MPa`):

| Throat a | Weld fracture moment | First yield | Plastic hinge | What happens |
|---|---|---|---|---|
| 3 mm | 14.77 kN·m | — | — | weld breaks at 14.72 kN, before the tube yields |
| 4 mm | 19.69 kN·m | — | — | weld breaks at 19.63 kN, just before yield (20.35 kN) |
| 5 mm | 24.62 kN·m | 20.35 kN | 24.05 kN | hinge forms; weld fractures after 2.0 mrad |
| 6 mm | 29.54 kN·m | 20.35 kN | 24.05 kN | hinge rotates 22 mrad before the weld goes |
| Today's core | — | never | never | snaps at 26.94 kN (`W_el f_u`), whatever the weld |

**Hand checks.**
- Elastic: tip deflection 11.0774 mm against P L³/(3EI) = 11.0774 mm, an error of 6e-13.
- Section: M_el = 20.35 kN·m and M_pl = 24.05 kN·m, as STR-02.
- Weld: q/a at fracture = (f_u/β_w)/√2 = 369.3 MPa, so M_w = 24.62 kN·m at a = 5 mm.

This is the behaviour players will build against: an undersized weld fails brittle, a right-sized one lets the member
bend. The sections are the sharp-corner idealisation STR-02 uses. EN 10219 catalogue values with corner radii are
about 5 % lower **[memory]**.

**Weld stiffness and weld strength must come from different places.**
- **Stiffness from the parts.** A space-frame beam runs from one part's centre to the other's, so its stiffness is
  mostly the parts'. Use the parts' own sections (each half-length its part's).
- **Strength from the seam.** Check the beam-end wrench at the seam against its geometry:
  - its line properties (A_w, S_w and J_w per unit throat);
  - its throat a;
  - its ISO 5817 quality factor;
  - EN 1993-1-8 §4.5.3.2 at the seam's corners;
  - and, for heat-treated aluminium, the base metal's HAZ check.

**Real strengths.** The design breaks parts at the characteristic (minimum specified) strength, `γ_M = 1`. Real
structural steel's mean yield is about 10–25 % above its grade's minimum, with a coefficient of variation near 7 %
(JCSS Probabilistic Model Code, 2001, part 3.2 **[memory]**). So "real" means the mean, and per-part seeded scatter
in career (owner question 5, which §25 left to the design's recommendation). Keep the minimum for the engineering
view's design check.

### 2.2 Plastic hinges: no pseudo-force iteration

`damage-wear-structure.md` §3.1 applies plastic rotation as a pseudo-force on the held elastic factor: "zero
refactorisations". For a statically indeterminate group, that is the initial-stress method. It converges at the rate
`1 − k_structure / k_local` an iteration, and every iteration is a full back-solve.

On a propped cantilever loaded to 1.4 times first hinge (`cantilever.py`):

| Root spring (hinge zone) | Hardening E_t/E | Pseudo-force solves | Woodbury solves | θ_p agreement |
|---|---|---|---|---|
| 1,000 EI/L (welded to a rigid part) | 0.03 / 0.02 / 0.005 | 6,117 / 6,494 / 7,139 | 3 | 1e-12 rad |
| EI/L_p, L_p = d/2 | 0.03 / 0.02 / 0.005 | 128 / 136 / 150 | 3 | 1e-12 rad |

- **The hand value.** θ_p = (3PL/16 − M_p)/(3EI/L + k_h) = 4.69 mrad (rigid root, E_t/E = 0.02). The prototype gives
  4.65 mrad; the difference is the finite spring.
- **Woodbury does it in three solves.** A hinge is a rank-1 change of the factored stiffness (one rotational
  release, with spring k_h): one extra back-solve when it forms, after which every solve stays exact. Unloading
  reverts the rank. Hinges count toward the same rank budget as breaks.
- **The visible bend.** The design's rest-offset idea for it (`set_joint_rest_offset`) is sound.

### 2.3 Fatigue

**Verified** (`fatigue.py`):
- **The S–N curve.** EN 1993-1-9 category 80 gives N = 592,593 at 120 MPa and 11,385,093 at 50 MPa, and nothing
  below 32.38 MPa.
- **STR-06.** Block 2 needs 1,778,921 cycles to failure (the design gives 1,778,900).
- **STR-07.** The four-point streaming counter and ASTM's three-point method give the same spectrum, `{3: 0.5,
  4: 1.5, 6: 0.5, 8: 1.0, 9: 0.5}`, on the ASTM E1049 example. The example's sequence is from memory; check it
  against the standard.
- **A random history.** On 400,000 samples, narrow-band and wide-band, the streaming counter matches offline ASTM
  rainflow to 1e-5 relative, with and without the 0.25 Δσ_L gate.

**Gaps.**
1. **Rigid groups have no dynamics.** The frame is quasi-static (inertia relief), so a group's elastic modes are never
   excited. On a road-like input through a 2 %-damped first mode, the dynamic stress damage is **6.5, 9.4 and 11.4
   times** the quasi-static damage for modes at 25, 12 and 6 Hz. Chassis, booms and jibs have their first modes in
   that band, and fatigue is where it matters most. The design's 30 Hz low-pass filters chatter but cannot add
   resonance.

   Replace it with a modal response per group: 1–3 lowest modes, from a Lanczos or subspace solve on the held factor
   at build time. Each mode is a 2nd-order filter on its modal force, integrated exactly (zero-order hold), with
   damping 1–3 % for welded steel. Stress = static influence × loads + Σ (q_k − q_k,static) × the mode's stress shape.
   This adds about one column of the influence table a mode.
2. **`EdgeState.fatigue_damage: f32` loses damage** (`miner_precision.py`). Adding 1/N = 1e-8 a cycle to D ≥ 0.25 in
   `f32` adds **nothing** (0 % counted). At N = 3e7 it counts 89–179 %, by rounding. High-cycle damage near the knee
   and cut-off is exactly what decides a crane's life. Use `f64`.
3. **The bounded stack is not exact.** The narrow-band run flushed the 32-slot stack 35 times in 400,000 samples, an
   error of 8e-6. That is negligible, but "provably identical" and "rarely exceeds 12–16" should be restated.
4. **What it predicts is nominal stress.** EN 1993-1-9 categories are for nominal stress at the detail, which is what
   a weld's seam check gives. Hot-spot stress (IIW) is not needed if categories are assigned per seam type.
5. **One numerical spike decides a weld's life.** A single 872 × ultimate one-step reading (#59's) gives Miner
   D = 6.7e4, and even a 10 × spike gives 0.10. Fatigue must read the same physically filtered loads as fracture
   (§3.1).

### 2.4 Impacts and denting

**The 10 km/h front** (`dent.py`): 1,400 kg into a rigid barrier, on two 70 × 70 × 1.8 mm crash boxes with
σ₀ = 280 MPa.
- **Abramowicz–Jones:** P_m = 40.1 kN a box (static) and H = 20.5 mm.
- **The result:** residual crush 29–46 mm and a 12–17 g peak.
- **Against Campbell (1974):** b₀ ≈ 8 km/h and b₁ ≈ 0.72 km/h per cm give 14–40 mm at 10 km/h for b₀ = 7–9 km/h
  **[memory: the values]**.

The model lands in or near the published band. The box dimensions dominate, so this cannot discriminate
Cowper–Symonds constants.

**Cowper–Symonds constants.** The design attributes D = 6844 /s, q = 3.91 to high-strength steel. As I recall, these
are the constants Abramowicz and Jones fitted to their own mild-steel square tubes **[memory]**. D = 40.4 /s, q = 5 is
Symonds's classic hot-rolled mild steel.
- At 10 m/s, IMP-01's dynamic mean force is **117.85 kN with 40.4/5 and 71.54 kN with 6844/3.91**: a factor of 1.65.
- At 10 km/h the factor is 1.97 against 1.26.

Choose per sheet grade from published high-rate tensile data, and state the choice in IMP-01.

**The panel dent formula.** U(w) = π M_p w (2 + c) + (π/3) N_p w².
- **IMP-03 contradicts its own formula.** At 100 J it gives 25.0 mm for 0.7 mm steel and 17.0 mm for 1.4 mm, a ratio
  of **0.68**. IMP-03 expects "< 0.55". In the membrane regime the ratio tends to 1/√2.
- **The formula has no panel span, curvature or indenter radius**, and `k_loc` (its elastic threshold, E_el,max) is
  never defined. With `k_loc` from Reissner's point load on a shallow shell **[memory: constant]**, k = 4Et² /
  (R √(3(1−ν²))), the threshold scales as σ_y² t² R. That is DiCello and George's dent-resistance form, W ∝ σ_y² t⁴/S
  with S ∝ t²/R **[memory: form]**. For a 0.7 mm outer panel it gives k = 83–249 N/mm and a 0.08–0.24 J threshold,
  inside the range of measured panel stiffnesses **[memory]**.
- **Calibrate the depths before stating a tolerance.** At 10 km/h after the threshold, the formula gives:
  - 3.9 mm for a 1 kg stone;
  - 9.0 mm for a 4.5 kg headform;
  - 22 mm for a 25 kg loaded trolley.

  The rigid-plastic point-load assumption likely overstates small blunt dents. Check them against published
  quasi-static and dynamic dent tests (SAE J2575-type data).
- **Two accounting errors in §2.1:**
  1. E_el,max is subtracted from ΔE_p on **every step**. It belongs once a contact event.
  2. Crush work should be counted as λ · ½(v⁻ + v⁺), exact for one row, not λ v⁻ − ½ λ²/m_eff (which assumes the row
     acts alone).
- **The crush cap applies to the zone, not to each point.** A crush zone met by a 2–4-point manifold must cap the
  manifold's sum. Scale the block's λ uniformly when the sum exceeds F_crush h; otherwise four points give four times
  the force. With two crushable bodies, the cap is the weaker zone's and the stroke goes to it.
- **IMP-02's ±1 % energy balance needs restitution.** The core has no restitution yet (`contact-model.md` §1;
  `SYNTHESIS.md`), so a rebound's energy goes into the contact's damping and cannot be audited. My simple implicit
  integrator also lost 7–10 % to integration. The test must count the solver's own dissipation, so land restitution
  first.

### 2.5 Wear and corrosion

**Archard pads are real at the design's coefficients** (`wear.py`). On the drive mix (40 % urban, 35 % rural, 25 %
motorway), the brakes take 188 kJ/km, 33 kJ/km a front pad.
- k = 1.5e-14 m³/(N·m): **36,400 km** to 9 mm.
- k = 0.9e-14: **60,700 km**.

Real front pads last about 30,000–70,000 km **[memory: service data]**. WR-01 matches: 3.80 mm³ and 0.760 µm.

**ISO 281 and IEC 60085 match.** WR-03 gives a_ISO 3.435 and 0.592 (L10m 4,771 and 823 h). WR-07 gives B = 11,545.2 K
and L(150 °C) = 5,167 h. Note that the Arrhenius form gives 0.2583 of rated life at +20 K where the halving rule gives
0.25. Both are "the standard"; name which one the test uses.

**The corrosion time skip is not exact as specified.** ISO 9224's power law with a changing rate is path-dependent.
Over 10 years alternating half-years of C3 and C4:
- live 100 s ticks with equivalent age: 179.52 µm;
- one skip with the mean rate: 175.05 µm (**−2.5 %**);
- one skip a season at a time by equivalent age: 179.52 µm (exact).

`advance_calendar(dt_secs, env_summary)` must take a list of (duration, rate) segments, not a summary. WR-10's 0.1 %
holds only then.

### 2.6 Gaps against the fidelity contract and §17.6a

- **"Joints and welded frames … twist and deflect visibly."** Rigid groups do not deflect, and the reduced core has no
  flexible bodies. The frame's own displacements u can drive a quasi-static rendered bend, at the cost of an influence
  table for displacements at the render nodes. Dynamics need the modal response in §2.3, and for long articulated
  members (crane booms, jibs, excavator arms), a floating-frame flexible body with a few modes (Shabana, *Dynamics of
  Multibody Systems*, 4th ed., 2013). Today neither is designed. Fatigue of a crane boom under hoisting (EN 13001's
  dynamic factor φ₂ ≈ 1.1–1.4 **[memory]**) depends on it.
- **"Fatigue on every member."** Articulated joints' loads at 240 Hz carry contact chatter, so they need the same
  modal or filtered loads as welds. Their members' stresses still need a section; `Member` exists for this.
- **"Parts break from force and their real strength."** Today's welds break on step-dependent readings (§3.1) at the
  minimum, not the mean, strength (§2.1).
- **"Collision shapes dent with the mesh."** Only for the 16 nearest vehicles. That is fine by the LOD rule ("simpler,
  never different") as long as the crush rows conserve the same energy, which needs the accounting fixes in §2.4.
- **Fire** was not prototyped. Its hand value is plausible: a 0.5 m² diesel pool gives about 0.6–0.7 MW by
  Babrauskas (kβ ≈ 2.1 /m for diesel **[memory]**), against IMP-07's 680 kW.

---

## 3. Stability and determinism

### 3.1 One step's contact force is not a load

`decisions.md` §20 checks a group at once when its sharpest force rises by 1.25×. The force is λ/h, a contact's
impulse over its step. For a stiff impact, the impulse is fixed by the momentum, so λ/h grows as 1/h, and so does the
reading. In `impulse_spike.py`, 400 kg dropped 2 m on SHS 100 × 5 fixed–fixed over 2 m (the core's own test case):

| Contact | h = 1/240 | 1/480 | 1/960 |
|---|---|---|---|
| Rigid (stopped in a step) | 5.62 | 11.20 | 22.36 |
| Soft, 60 Hz, ζ = 4 | 5.27 | 9.78 | 17.15 |
| Soft, 30 Hz, ζ = 4 | 4.91 | 8.59 | 13.79 |
| **Reference** (two masses, steel contact, 1 µs) | **4.45** | | |
| **Energy-equivalent load** | **4.40** (99 %) | step-independent | |

Values are utilisation against ultimate, as an elastic check.

**Consequences.**
- The break decision depends on the step, on the substep count, and on the contact's tuning. Per-island substeps
  (#40), if built, would make the same crash break differently on different islands.
- #59's first-second readings (872 times ultimate, a thousand times the steady loads) are this effect: rigid rims
  landing on rigid ground with redundant points.
- A real SHS beam here would not snap. Its plastic collapse load is 8 M_p/L = 96 kN. It would absorb the 7.85 kJ by
  bending about 80 mm and keep its welds, if they are full strength (§2.1).

**The fix: physically meaningful loads for every check, fracture and fatigue alike.**
1. **On impact.** A contact closing at speed v_n with effective mass m_eff (both known to the contact row) loads its
   group with the energy-equivalent static load F = k_s δ, where δ = m_eff v_n / √((m_eff + m_s) k_s). Here k_s and m_s
   are the group's local stiffness and modal mass at the contact node, read once from the held factor (the diagonal of
   its flexibility). This is Gere and Goodno's impact load (§2.8) with the shared-momentum correction. It does not
   depend on h.
2. **Sustained loads.** Feed them through the group's modal response (§2.3), never as raw per-step peaks. The modal
   filter also removes contact chatter physically: structure above its first modes does not respond.
3. **Spawn at rest on the ground** (a static pre-solve), so loading a scene is not a drop. Give wheels the real tyre's
   compliance (`SYNTHESIS.md`: #59 may be rigid redundant supports).

### 3.2 Break one weld at a time

The design breaks "all overstressed edges … immediately on the exact step". In `impulse_spike.py`, a chain of 10
welded parts is cantilevered and spiked at its tip:

| Spike at the root | All at once | Event to event (break the worst, re-solve the free piece under inertia relief) |
|---|---|---|
| 1.5 × ultimate | 4 welds, 5 bodies | 1 weld; worst remaining 0.22 |
| 3 × | 7 welds, 8 bodies | 1 weld; worst remaining 0.45 |
| 10 × | 10 welds, 11 bodies | 1, then 4 more (still 1.49 after the first) |

All-at-once breaking keeps the load on welds whose load path the first break already cut. This is the 1,005 welds
into 857 pieces of `decisions.md` §20.

**The rule.** For each group on each check:
1. Break the weld with the highest utilisation past 1.
2. Re-solve by Woodbury (§1.3).
3. Repeat while any weld is past 1, within the group's work units.

Work units are deterministic, never wall-clock (`damage-wear.md` §6). What remains waits for the next step, in
`(utilisation quantised, group id, weld id)` order. A crack front then runs at most a few welds a step (4 ms), which is
physical for ductile tearing and harmless for brittle failure. A real cascade, like the 10× case above, still happens,
over a few steps.

### 3.3 Determinism

- **Structural solves.** Woodbury columns are solved in sorted rank order and the small capacitance system is solved
  in fixed order, so they are bit-identical at any thread count, as `solve_block` already is. The background refactor
  is taken up at a fixed step count (the existing 480-step rule).
- **Fatigue and wear.**
  - The Miner sum is `f64` (§2.3).
  - Rainflow takes reversals in step order.
  - Deferred fatigue commits at fixed step boundaries.
  - The wear commit is spread by `id mod 60`.
  - Corrosion skips integrate segment by segment (§2.5).
  - Every `pow`, `exp` and `ln` (S–N slopes, ISO 281's −9.3 power, Arrhenius) goes through `kn_math::det`. Slopes 3
    and 5 can be exact multiplications.
- **Limits and extremes.**
  - At standstill a group sleeps and costs nothing.
  - At start-up, see §3.1 (3).
  - A teleport resets load histories but keeps damage, as the design says.
  - At very high speed, the energy-equivalent load is valid until the impactor's own crush caps it. That is the
    crush row's job, and the two must use the same F_crush.

---

## 4. Integration

- **Where loads come from.** With Spike R's reduced core, a rigid group's loads are its rows' impulses over the step
  (contacts, joints, loops) and the tree's transmitted forces. The core gathers them through `World::body_loads`, as
  today.
  - With composite welded links (#65), a contact must keep the id of the part it touches inside the composite;
    otherwise the frame cannot place the load.
  - Tree-shaped welded subtrees get their weld loads by tree statics (model reduction): no factor, no break hitch.
- **Crush rows** are bounded contact rows (`ExternalRow::Crush`, `consistency.md`).
  - In Spike R's exact per-face normal blocks, solve the block, then scale the manifold uniformly to the zone cap.
    This keeps the Gauss–Seidel order and determinism.
  - Restitution (`contact-model.md` §1) must skip the plastic part: e is then set by the elastic energy, ½F²/k.
- **Plastic bends and clearance.** `set_joint_rest_offset` (a plastic bend in an articulated joint) and
  `set_joint_clearance` (worn pins) are joint-frame and limit changes at 1 Hz or on an event, with no new rows. A worn
  clearance is a two-sided limit with a gap. Watch it for chatter at 240 Hz, and test a worn pin knocking under load
  reversal.
- **Networks (MNA at 240 Hz).**
  - **Pre-allocated dormant leak and short slots** are numeric changes, not topology changes, as the design decides.
  - **An orifice at A = 0 has an infinite slope at Δp = 0.** It needs the laminar orifice law near zero, already a
    known hydraulic gap (`SYNTHESIS.md`).
  - **A short to chassis earth** inside one component is a numeric change. A fault joining two components (for
    example the HV and LV systems) changes the component split: a topology event, measured at 2.8–4.4 ms (scene C).
  - **A burst** (A_leak jumping to half the bore) is a large but implicit change: stable.
  - **Wear's 1 Hz parameter steps** (areas, conductances, clamp forces) are small. No coupling instability is
    expected; test a burst during a boom lift.
- **Thermal coupling.** Brake, clutch and fire heat goes into `kn-net-heat` as sources. Steel softening (EN 1993-1-2)
  then changes f_y and E in the frame. E changes the stiffness, so a heated group needs a Woodbury update or a
  refactor too: treat a temperature step over about 50 K as a stiffness event.

---

## 5. Recommendations

### 5.1 The models

| Area | Model |
|---|---|
| Weld seams | Line properties of the seam (Blodgett), EN 1993-1-8 §4.5.3.2 at the seam's corners, ISO 5817 quality factor, Al HAZ check; stiffness from the parts' sections |
| Members | Today's section stresses, plus Orbison/EC3 yield and buckling as designed; plastic hinges by rank-1 Woodbury release with hardening, never pseudo-force iteration |
| Strengths | Mean strengths with per-part seeded scatter (career); minimum specified strengths only in the engineering view's design check |
| Loads | Energy-equivalent impact loads; modal response (1–3 modes a group) for everything sustained; never raw λ/h |
| Breaking | Event to event, by Woodbury, under a deterministic work-unit cap; background refactor at a fixed step once rank > ~30–60; groups over ~300 plate-like nodes substructured |
| Fracture screening | Influence tables with the triangle bound at 0.5 of ultimate; LU fallback for contacts off the ports |
| Fatigue | `f64` Miner; four-point streaming rainflow; steel cut-off skip; deferred evaluation from recorded mode coefficients |
| Crush | Abramowicz–Jones with per-grade Cowper–Symonds constants; zone cap on the manifold sum; work λ·½(v⁻+v⁺); elastic energy once a contact event |
| Denting | Yield line and membrane, with `k_loc` from Reissner (curved) or plate (flat) theory and R_dent bounded by stiffeners; calibrated against published dent tests |
| Wear and corrosion | As designed; corrosion skips by (duration, rate) segments; commits spread over 60 frames |

### 5.2 Build order

1. **Valid loads first** (#59). Spawn at rest, the energy-equivalent impact load and the modal filter, and the
   step-independence test (AT-3). Nothing should break until this passes.
2. **The weld seam model** and the stiffness and strength split (AT-1).
3. **Event-to-event breaking and Woodbury**, with the background refactor at a fixed step (AT-4, AT-6, STR-09).
4. **Influence tables and the triangle screen** on scene I (AT-5): target 8.4 → ≤ 1.8 ms.
5. **Plastic hinges by Woodbury** (AT-2, STR-02).
6. **Fatigue**: `f64`, streaming, deferred, modal (AT-7, AT-8, STR-06, STR-07).
7. **Restitution** (`contact-model.md`), then crush rows and IMP-01/02 (AT-9). Then `DeformCage`, calibrated (IMP-03
   corrected).
8. **Wear, corrosion and faults.** They are independent and cheap, and can follow the core directly (AT-10, AT-11).
9. **Fire.**

### 5.3 Acceptance tests (with tolerances)

| ID | Test | Expected | Tolerance |
|---|---|---|---|
| AT-1 | SHS 100×5 S355 cantilever, 1 m, all-round fillet a = 3/4/5/6 mm | Weld breaks at 14.72 / 19.63 / 24.54 / 29.45 kN; at 3 and 4 mm before yield (20.35 kN); at 5 mm after the hinge (24.05 kN) and 2.0 mrad | ±0.5 % on loads; exact event order |
| AT-2 | Propped cantilever, mid-span load 1.4 × first hinge, E_t/E = 0.02, rigid root | θ_p = (3PL/16 − M_p)/(3EI/L + k_h) = 4.69 mrad; ≤ 3 back-solves | ±1 % |
| AT-3 | 400 kg dropped 2 m on SHS 100×5, fixed–fixed, 2 m span | Same utilisation at h = 1/240, 1/480 and 1/960 and 1 or 4 substeps; within 10 % of the 1 µs reference (4.45, elastic) | ±5 % between runs |
| AT-4 | Ten welded parts in a chain, spiked at the tip to 3 × ultimate at the root | Exactly 1 weld breaks | exact |
| AT-5 | Scene I, influence against direct back-solve on 1,000 random and crash-like states | Agreement; the screen never passes over a weld above its threshold; checks ≤ 1.8 ms a frame | ≤ 1e-10 relative; zero misses |
| AT-6 | Woodbury break against refactor (interior weld; detaching corner part) | Same stresses; 1 and 10 threads bit-identical; the deferred refactor taken up at the fixed step | ≤ 1e-9 relative |
| AT-7 | Rainflow and Miner | ASTM E1049 example exact; 1,000 cycles at 120 MPa (category 80): D = 1000/592,593; streaming against offline on a 400,000-sample random history; `f64` sum | exact / 1e-6 / 1e-4 |
| AT-8 | Modal response | Harmonic dynamic load factor of a group's first mode against 1/√((1−r²)² + (2ζr)²) (Clough & Penzien) | ±1 % |
| AT-9 | 1,400 kg car, 10 km/h, rigid barrier | Residual crush 15–45 mm (Campbell band, to be verified); 240 Hz and 2,400 Hz within 5 %; crush work + rebound + solver dissipation = KE | ±1 % energy |
| AT-10 | Organic front pads, mixed drive | 30,000–70,000 km to the 9 mm limit | in band |
| AT-11 | Corrosion skip, seasonal C3/C4, 10 years | Skip by segments equals live ticks | ≤ 1e-6 relative |

### 5.4 Corrections to the design documents

1. **`damage-wear-structure.md` §6.1, step 1.** The Woodbury update is "< 0.05 ms": for a 1,330-node group it is
   6–18 extra back-solves, **7–21 thread-ms** (1.2–2.5 ms on the frame). A detached piece needs 6 grounding columns or
   its own group. Add the rank budget: background refactor past rank ~30–60, taken up at a fixed step.
2. **`damage-wear.md` §8.3, 1g.1 exit.** "Re-splits < 0.5 ms" should read: the topological and mass split < 0.5 ms;
   stresses valid at the next check by Woodbury (≤ 2.5 ms); no group left unchecked while its refactor runs.
3. **`damage-wear-structure.md` §7.1 table, and `damage-wear.md` §5.2 (DW1 memory).** Factors cost **9.4 KB a node**
   for plate-like groups (scene I measured), not 1.2 KB. DW1's ≤ 72 MB becomes 0.15–1.0 GB unless groups are capped or
   substructured. Add substructuring over ~300 nodes.
4. **`damage-wear-structure.md` §3.1, item 1.** Replace the pseudo-force method ("zero refactorisations") with a
   rank-1 Woodbury hinge release. The pseudo-force method needs 128–7,100 solves to converge on an indeterminate
   beam.
5. **`damage-wear-structure.md` §4.2.** Specify how the beam-end wrench becomes σ⊥, τ⊥ and τ∥: the seam's line
   properties (Blodgett), checked at its corners. State that a weld's stiffness comes from the parts and its strength
   from the seam. Note that today's `member.rs` check has no throat and breaks elastically at `W_el f_u`.
6. **`damage-wear-structure.md` §6.1, item 4, and `damage-wear.md` §2.1.** "All overstressed edges fracture
   immediately on the exact step" becomes event to event: the worst first, re-solved, within a deterministic work-unit
   cap.
7. **`damage-wear-structure.md` §7.2, and the 60 Hz rule (`decisions.md` §20).** No check may take one step's λ/h as a
   static load. Impacts load by the energy-equivalent rule; sustained loads go through the modal response. Add AT-3
   (step and substep independence) to the STR table.
8. **`damage-wear-structure.md` §5.2 and §8.2 (the 30 Hz low-pass).** Replace it with the group's modal response.
   Without it, fatigue is 6–11 times too low on road input.
9. **`damage-wear-structure.md` §7.1, `EdgeState`.** `fatigue_damage: f32` becomes `f64`. In `f32`, increments of
   1e-8 vanish at D ≥ 0.25.
10. **`damage-wear-structure.md` §5.2, items 3 and intro.** "Provably identical" becomes "identical until the 32-slot
    stack flushes (rare; ~1e-5 damage error measured)".
11. **`damage-wear-structure.md` §7.2.** Fatigue is evaluated off the critical path from recorded mode coefficients,
    committed at fixed steps. Welds whose range bound stays below Δσ_L are skipped (exact for steel).
12. **`damage-wear-impacts.md` §3.1.** Correct the attribution of D = 6844 /s, q = 3.91 (as recalled, Abramowicz and
    Jones's mild-steel tubes, not S700 or 22MnB5; verify). State which constants IMP-01 uses: 117.85 kN with 40.4/5,
    71.54 kN with 6844/3.91.
13. **`damage-wear-impacts.md` §8.2, IMP-03.** "1.4 mm dents < 0.55× the 0.7 mm dent" contradicts the formula (0.68 at
    100 J). Define `k_loc` (Reissner or plate), R_dent and c_crease, and calibrate against published dent tests before
    stating a tolerance.
14. **`damage-wear-impacts.md` §2.1.** Subtract E_el,max once a contact event, not every step. Count crush work as
    λ·½(v⁻ + v⁺). Cap the crush zone's manifold sum, not each point. With two crushable bodies, the weaker zone
    crushes.
15. **`damage-wear-impacts.md` §8.2, IMP-02.** The ±1 % energy balance needs the restitution pass
    (`contact-model.md` §1) and the solver's own dissipation counted. Make restitution a prerequisite of 1g.3.
16. **`damage-wear-wear-faults.md` §5.3, and `consistency.md`'s `advance_calendar`.** `env_summary` must be a list of
    (duration, rate) segments integrated by equivalent age. A mean-rate summary is 2.5 % off over 10 seasonal years,
    and WR-10's 0.1 % parity needs the segment form.
17. **`damage-wear.md` §2.1 and `damage-wear-wear-faults.md` §1.** Spread the 1 Hz commit over 60 frames by id. Skip
    idle parts' 240 Hz accumulators, or the 0.2 ms figure does not hold (15,000 active items cost 0.3 ms).
18. **`damage-wear.md` §5.2, DW3.** "1 year < 12 s" is by duty-rate extrapolation (ΔD = Ḋ Δt), not simulation. Say
    so, and state its tolerance for non-repeating duty.
19. **`damage-wear.md` §9.2, decision 6.** "Real" strength is the mean (about 1.1–1.25 times minimum for structural
    steel, **[memory]**, JCSS), with seeded scatter in career. The minimum is for the engineering view's check.
20. **`damage-wear.md` §1 and `fidelity.md`'s "Structure" row.** "Twist and deflect visibly" is not designed for
    rigid groups or articulated members. Add quasi-static rendered deflection from the frame. Add a few-mode flexible
    body for long booms and jibs, or narrow the contract's wording.

**Corrections to the research figures** (not design documents):
- `architecture-review.md`: weld checks "8.4 → 0.05–0.15 ms" with Cauchy–Schwarz culling. The bound flags every weld;
  with a triangle bound, 0.6–1.8 ms. Breakage "0.4–6 ms" holds only for small groups; a chassis-size group needs
  1.2–2.5 ms on the frame plus a background refactor.
- `model-reduction.md` Proposal 6: 0.25–0.5 ms is about 2–4 times optimistic. Its influence-table memory for unique
  frames is right in form (~500 MB for 100 unique 1,330-node frames).

---

## References

- Abramowicz, W., & Jones, N. (1984). Dynamic axial crushing of square tubes. *Int. J. Impact Eng.* 2(2), 179–208.
- Archard, J. F. (1953). Contact and rubbing of flat surfaces. *J. Appl. Phys.* 24(8), 981–988.
- ASTM E1049-85 (2017). *Standard Practices for Cycle Counting in Fatigue Analysis*.
- Blodgett, O. W. (1966). *Design of Welded Structures*. James F. Lincoln Arc Welding Foundation.
- Budynas, R. G., & Nisbett, J. K. (2020). *Shigley's Mechanical Engineering Design*, 11th ed. McGraw-Hill.
- Campbell, K. L. (1974). Energy basis for collision severity. SAE 740565.
- Clough, R. W., & Penzien, J. (1993). *Dynamics of Structures*, 2nd ed. McGraw-Hill.
- Cowper, G. R., & Symonds, P. S. (1957). Brown University Technical Report 28.
- Craig, R. R., & Bampton, M. C. C. (1968). Coupling of substructures for dynamic analyses. *AIAA J.* 6(7), 1313–1319.
- DiCello, J. A., & George, R. A. (1974). Design criteria for the dent resistance of auto body panels. SAE 740081.
- Downing, S. D., & Socie, D. F. (1982). Simple rainflow counting algorithms. *Int. J. Fatigue* 4(1), 31–40.
- EN 1993-1-1, -1-2, -1-8 and -1-9 (2005). Eurocode 3. CEN.
- Gere, J. M., & Goodno, B. J. (2013). *Mechanics of Materials*, 8th ed. Cengage.
- Guyan, R. J. (1965). Reduction of stiffness and mass matrices. *AIAA J.* 3(2), 380.
- Hager, W. W. (1989). Updating the inverse of a matrix. *SIAM Review* 31(2), 221–239.
- IEC 60085:2007. *Electrical insulation — Thermal evaluation and designation*.
- ISO 281:2007; ISO 9223:2012; ISO 9224:2012; ISO 5817:2023.
- JCSS (2001). *Probabilistic Model Code*, part 3.2: static properties of structural steel. Joint Committee on
  Structural Safety.
- Jones, N. (2012). *Structural Impact*, 2nd ed. Cambridge University Press.
- McGuire, W., Gallagher, R. H., & Ziemian, R. D. (2000). *Matrix Structural Analysis*, 2nd ed. Wiley.
- Miner, M. A. (1945). Cumulative damage in fatigue. *ASME J. Appl. Mech.* 12(3), A159–A164.
- Reissner, E. (1946). Stresses and small displacements of shallow spherical shells. *J. Math. Phys.* 25, 80–85.
- Shabana, A. A. (2013). *Dynamics of Multibody Systems*, 4th ed. Cambridge University Press.
- Zienkiewicz, O. C., & Taylor, R. L. (2000). *The Finite Element Method*, vol. 2, 5th ed. Butterworth-Heinemann.
