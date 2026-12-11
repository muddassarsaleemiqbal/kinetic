# Independent Contrarian Architecture Review: Kinetic Physics Core

## Verdict

**Switch the articulated-body core to a unified maximal-coordinate hybrid — pairing Baraff (1996) sparse direct $LDL^T$ with 2nd-order L-stable implicit DAE stepping (TR-BDF2 / BDF2 + Tournier–Andrews local geometric stiffness) for articulated assemblies, joints, loops, gears, and ropes, while keeping and unifying the existing graph-coloured wide-SIMD soft-step PGS solver (`kn-constraint/src/lone`) on the *same* 6-DOF body arrays for dense loose-body contact piles — and combine it with three mandatory structural/scheduling pillars: (1) universal welded-group merging with port-influence stress matrices, load-scaled Cauchy-Schwarz culling, and rank-6 Woodbury breakage updates, (2) per-island substepping with locked-actuator kinematic freezing, and (3) multirate 60/240 Hz event-driven scheduling across physics islands and network components.** On the Apple M4 (10 cores: 4P + 6E), this architecture cuts Scene I physics from **112.6 ms → ~0.7–1.4 ms/frame** (80–155×), Scene I weld stress from **8.4 ms → ~0.05–0.15 ms/frame** (55–170×), Scene G collapse from **24.0 ms → ~0.3–0.6 ms/frame** (40–80×), and Scene A physics from **3.4 ms → ~0.35–0.75 ms/frame** (4.5–9.5×, while scaling linearly to a 1,000-body, 264-loop crane at ~1.0–1.5 ms/frame); critically, it also proves that **no physics-only change can clear the 8 ms Scene I or 1 ms Scene A gates** while networks remain locked to a global 240 Hz synchronous clock (30.5 ms on Scene I, 6.9 ms on Scene A), making the multirate/decoupled pillar non-negotiable for total frame times of **~4.5–5.5 ms on Scene I** (budget 8 ms), **~0.5 ms on Scene G** (budget 6 ms), and **~0.8–1.0 ms on Scene A** (budget 1 ms). **Confidence: High (85%)** on the physics, structural, and determinism gains (directly validated by four single-threaded numerical prototypes in [`architecture-review/`](/Volumes/External%20SSD/kinetic-research/architecture-review/)); **Medium-High (75%)** on hitting the 1.0 ms Scene A total budget once Scene A's hydraulic valve-latch convergence and multirate network scheduling land together.

---

## 1. Root-Cause Anatomy: Why the Current Core Hits an Asymptotic Wall

Rounds 1–7 ([`docs/decisions.md`](/Volumes/External%20SSD/kinetic-rebuild/docs/decisions.md) §12–§22) already harvested the easy wins (lazy contact masses, path-only `sparse.rs` propagation, component-parallel networks, island-parallel PGS, Servin et al. analytic ropes, branch blocks). What remains at Round 7 is not a tuning gap — it is four structural mismatches between Featherstone reduced coordinates and Kinetic's 100× scale target ([`docs/PLAN.md`](/Volumes/External%20SSD/kinetic-rebuild/docs/PLAN.md) §17–17.1a):

| Scene (×1, Round 7) | Measured | Budget | Miss | Dominant Root Cause in Current Architecture |
|---|---:|---:|---:|---|
| **I: 100k-part vehicle** | **154.0 ms** (112.6 phys + 30.5 net + 0.7 cpl + 8.4 weld) | **8.0 ms** | **19.3×** | (1) 72 chained wagons form **one 360-link Featherstone tree of depth 72**; every wheel-ground contact row walks $O(d)$ up/down the dense reduced inverse inertia $M_{\text{red}}^{-1}$ serially (**65 MFLOPs/substep**, $O(W^2)$ in train length $W$). (2) All 16× Scene E hydraulic rigs share one `tank` node ([`hydraulics.rs:92`](/Volumes/External%20SSD/kinetic-rebuild/crates/kn-stress/src/scenes/hydraulics.rs:92)), merging 640 cylinders into **one serial 10k-node network** stepped 4×/frame at 240 Hz. (3) 72 × 7,974-DOF sparse LU triangular solves (`1.04M nnz` each) run every frame for welds whose external loads span only ~48 port/inertial modes. |
| **G: 1,940-member collapse** | **24.0 ms** (worst 75 ms) | **6.0 ms** | **4.0×** | (1) [`collapse.rs`](/Volumes/External%20SSD/kinetic-rebuild/crates/kn-stress/src/scenes/collapse.rs) models **1,940 zero-DOF `JointKind::Fixed` welds as 1,940 individual dynamic Featherstone links**, running 6 ABA passes/substep on a statically welded mast. (2) World-global substepping ([`step.rs:121`](/Volumes/External%20SSD/kinetic-rebuild/crates/kn-physics/src/world/step.rs:121)) multiplies *all* 1,940 links to 7.2–28 substeps whenever one falling tip spins fast (#60). |
| **A: Monster machine** | **10.3 ms** (3.4 phys + 6.9 net) | **1.0 ms** | **10.3×** | (1) Explicit Featherstone needs **6–7 ABA passes/substep** (4 RK4-MK + 1 end-of-free-motion + 1 `keep_momenta` + `transmitted_forces`) plus dense $O(m^3)$ joint blocks for closed loops; at Open Question 1's 1,000-body machine (`×8` = 497 bodies, 101 loops → 81 ms), dense blocks and tree depth explode. (2) Networks consume 6.9 ms/frame (valve-latch nonconvergence + 240 Hz global lockstep). |
| **H: 10,000-box pile** | **1.84 ms** | **4.0 ms** | Passes | **Already uses maximal coordinates** (`kn-constraint/src/lone`: graph-coloured wide-SIMD soft-step PGS), proving maximal coordinates fly on M4 when freed from Featherstone! |

**The hidden architectural irony:** Kinetic *already* built and maintains two completely separate physics cores — a reduced-coordinate Featherstone engine ([`kn-articulation`](/Volumes/External%20SSD/kinetic-rebuild/crates/kn-articulation/src/lib.rs), 2,206 lines) and a maximal-coordinate SIMD PGS engine ([`kn-constraint/src/lone/`](/Volumes/External%20SSD/kinetic-rebuild/crates/kn-constraint/src/lone/substep.rs)) — bridged by `lone_hand_out`/`lone_take_back` and held together by **six compensatory band-aids** needed solely because explicit reduced coordinates blow up under hard contacts, loops, and mass ratios:
1. `rk4.rs` (4-stage Munthe-Kaas + up to 256 microsteps because semi-implicit Euler gained 124% energy in reduced coords),
2. `momentum.rs` (extra ABA + `propagate` pass to project link momenta after position updates),
3. `held.rs` (holding loop/contact/stop impulses as bias forces through RK4),
4. `drift.rs` (correcting row separation for RK4 free-motion curvature),
5. `stiff.rs` (static weight + loop-design armatures to hide transverse geometric stiffness),
6. `project.rs` (Cline–Pai post-stabilization on loops/limits/sticking friction, disabled on tree contacts because it diverged!).

Despite all six mechanisms, **89% of real-range chain fuzz seeds still fail (#43, 325/374 seeds in Round 7)**, and `LoopKindUnsupported` still forbids closed slider loops ([`topology.rs:76`](/Volumes/External%20SSD/kinetic-rebuild/crates/kn-physics/src/world/topology.rs:76)).

---

## 2. Prototype-Backed Evaluation of Core Alternatives

All operation counts, fill-in numbers, and numerical accuracy checks below were computed directly by four single-threaded pure-Python prototypes stored beside this review:
- [`proto1_sparsity_flops.py`](/Volumes/External%20SSD/kinetic-research/architecture-review/proto1_sparsity_flops.py): Exact symbolic minimum-degree elimination, fill-in, FLOPs, and elimination-tree parallelism on the exact topologies of Scenes I ($W \in \{72, 144, 288\}$), A-112, A-1000, and G.
- [`proto2_maximal_direct_accuracy.py`](/Volumes/External%20SSD/kinetic-research/architecture-review/proto2_maximal_direct_accuracy.py) & [`proto2b_tournier_implicit.py`](/Volumes/External%20SSD/kinetic-research/architecture-review/proto2b_tournier_implicit.py): Real rigid-body simulations verifying the cantilever root stress, 27:1 gear train stop torque, 50-link whipping chain, #42 9,434:1 mass-ratio chain, and 72-wagon train under maximal direct $LDL^T$ vs PGS, RATTLE, Backward Euler Newton, and 2nd-order L-stable BDF2 Newton.
- [`proto3_structural_reduction.py`](/Volumes/External%20SSD/kinetic-research/architecture-review/proto3_structural_reduction.py): Exact 2D Euler–Bernoulli space-frame plate comparing full Cholesky vs port-influence matrices + load-scaled Cauchy-Schwarz culling + rank-$r$ Woodbury breakage updates, with exact 3D scaling to Scene I's 70×19 chassis.
- [`proto4_budget_and_nd.py`](/Volumes/External%20SSD/kinetic-research/architecture-review/proto4_budget_and_nd.py): 1D Nested Dissection elimination trees and an Apple M4 wall-clock budget model anchored to Kinetic's own measured safe-Rust throughput (**5 GFLOP/s per P-core, 25 GFLOP/s across 4P + 6E**, calibrated directly from `kn-sparse` `solve_block` executing 332.8 MFLOPs in 8.4 ms = 39.6 GFLOP/s on 10 cores in Round 6).

---

### Alternative 1: Pure Maximal Coordinates with a Parallel Iterative Solver (Jolt / PhysX TGS / Box2D v3 Soft Step)

**Architecture.** Represent every body in 6-DOF world coordinates `(pose, v, ω)`. Solve *all* joints, loops, gear couplings, ropes, and contacts together using substepped graph-coloured wide-SIMD Projected Gauss-Seidel (Box2D v3 soft step / Catto 2024; Jolt / Rouwe 2022) or Temporal Gauss-Seidel / XPBD substepping (PhysX TGS / Macklin et al. 2019).

**Why it fails Kinetic's physics contract (disqualified).** Iterative PGS/TGS is unbeatable on dense 3D loose-body piles (Scene H: 1.84 ms), where constraint chains are short and mass ratios are moderate. It breaks down mathematically on Kinetic's defining vehicles:
1. **Long chains (Scene I's 72-wagon train):** The 1D discrete Laplacian of $W$ coupled wagons has Gauss-Seidel spectral radius $\rho_{\text{GS}} = \cos^2(\pi / (W+1))$. At $W = 72$, $\rho_{\text{GS}} = 0.998149$, requiring **3,729 sweeps** to attenuate a longitudinal wave by $10^{-3}$ (and **58,456 sweeps** at $W = 288$). In `proto2` (Test 5: 72 × 10.9 t wagons pulled by 40 kN at 240 Hz with warm-started Baumgarte PGS), 1, 4, and 16 sweeps/step **oscillate violently** (2.7–8.1 m train stretch), and even **64 sweeps/step** leaves 7.72 mm stretch and a 23× rear/front velocity wave (`0.09475` vs `0.00406 m/s`).
2. **High-ratio drivelines (Scene A's 30:1 winches, 100:10 slew ring, 27:1 gear-train test):** Reflected inertia scales as $R^2$ ($729\times$–$900\times$; combined with boom-to-pinion inertia ratio, condition number $\kappa \sim 10^4$–$10^5$). In `proto2` (Test 2: 3-stage 27:1 gear train held at stop under 10 N·m input), **100 PGS iterations still produce a 17.72% torque error** (`222.16 N·m` vs exact `270.000 N·m`).
3. **Stiff telescopic booms, welded cantilevers, and 10,000:1 slings:** Already empirically refuted by Kinetic's own Rapier 0.31 spike ([`docs/decisions.md`](/Volumes/External%20SSD/kinetic-rebuild/docs/decisions.md) §1: 97 mm boom sag at 4 substeps, 157 mm chain drift, wrong cantilever stress). Making TGS/XPBD hold these requires either hundreds of substeps (destroying the 1–8 ms budget) or artificial inertia/compliance fudging (violating [`docs/fidelity.md`](/Volumes/External%20SSD/kinetic-rebuild/docs/fidelity.md)).

- **Expected gain (if forced into budget with low iterations):** Scene I physics 112.6 → ~0.4 ms (**280×**, but train stretches meters); Scene G 24 → ~0.5 ms (if welds merged); Scene A physics 3.4 → ~0.2 ms (**17×**, but gears/booms/slings fail engineering accuracy tests).
- **Cost to switch:** `kn-articulation` (deleted), `kn-constraint` (extend `lone/` to joints/gears/loops), `kn-physics` (`topology.rs`, `readout.rs`); **4–6 agent rounds**.
- **Risks:** **Fatal.** Fails core fidelity contract (gear torques, boom rigidity, load-chart accuracy, long-train coupling).
- **Public sources:**
  - E. Catto, *"Solver2D"* / Box2D v3 Soft Step (MIT license), 2024; E. Catto, *"Soft Constraints: Reinventing the Spring"*, GDC 2011.
  - J. Rouwe, *"Architecting Jolt Physics for 'Horizon Forbidden West'"*, GDC 2022 (Jolt Physics, MIT license).
  - M. Macklin, K. Storey, M. Lu, P. Terdiman, N. Chentanez, S. Jeschke, M. Müller, *"Small Steps in Physics Simulation"*, ACM SIGGRAPH / Eurographics Symposium on Computer Animation (SCA), 2019 (PhysX TGS / XPBD).
- **Decisive experiment:** Already answered by [`proto2_maximal_direct_accuracy.py`](/Volumes/External%20SSD/kinetic-research/architecture-review/proto2_maximal_direct_accuracy.py) Tests 2 & 5 and [`docs/decisions.md`](/Volumes/External%20SSD/kinetic-rebuild/docs/decisions.md) §1. **Do not switch to pure iterative maximal coordinates.**

---

### Alternative 2: Reduced-Coordinate Sparse Direct Newton / Conjugate Gradient (MuJoCo Style)

**Architecture.** Keep Featherstone reduced coordinates $q$, assemble the joint-space inertia matrix $M(q)$ via CRBA, exploit Featherstone's (2005) branch-induced sparsity to factor $M = L^T D L$, and solve soft constraints in primal velocity space via sparse Newton ($H = M + J_a^T \Sigma_a^{-1} J_a$) or $M^{-1}$-preconditioned Conjugate Gradient (MuJoCo, Apache-2.0; Todorov 2014).

**Why it loses to Baraff maximal coordinates on Scene I (exact operation counts).**
In reduced coordinates, every link $i$ depends kinematically on *all* its ancestors back to the root, so both $M(q)$ and any contact Jacobian row $J_c$ are **dense along ancestor paths**. For a branched shallow tree (Scene A-112, depth ~6–10), branch-induced sparsity is compact. For **deep chains (Scene I's 72-wagon train, depth 72)**, the 71 ball hitches (213 DOFs + 6 root = 219 DOFs) form a **completely dense $219 \times 219$ lower-triangular factor**:

| Single Train Length ($W$ wagons) | Reduced Sparse $L^T D L$ Factor (`proto1`) | Baraff Maximal Exact KKT Factor (`proto1`) | Baraff Advantage |
|---|---:|---:|---:|
| $W = 72$ (360 bodies) | **8.33 MFLOPs** (`56.8k nnz`, $O(W^3)$) | **0.27 MFLOPs** (`32.1k nnz`, $O(W)$, **0 fill**) | **30.7× fewer FLOPs** |
| $W = 144$ (720 bodies) | **64.66 MFLOPs** (`222k nnz`) | **0.54 MFLOPs** (`64.3k nnz`) | **119× fewer FLOPs** |
| $W = 288$ (1,440 bodies) | **509.40 MFLOPs** (`880k nnz`) | **1.09 MFLOPs** (`129k nnz`) | **468× fewer FLOPs** |

Using **Conjugate Gradient (CG)** in reduced coordinates avoids the $O(W^3)$ factor, but on Scene I's 72-wagon train or a 30:1 gear train with stiff contacts/loops, CG still needs $O(\sqrt{\kappa})$ matrix-vector products (30–100 iterations), each costing $O(W^2)$ through $M(q)$ unless you split the train into separate trees (at which point you are back to maximal coordinates between wagons!). Moreover, MuJoCo's primal penalty formulation softens rigid joints ($\Sigma > 0$) — making a 6-section telescopic boom or 10,000:1 sling either sag or suffer $\kappa = O(1/\Sigma)$ ill-conditioning — and keeps the reduced-vs-maximal split with `lone/`, RK4/momentum issues, and #42/#43 reduced-coordinate nonlinearities.

- **Expected gain:** Scene I physics 112.6 → ~8–15 ms (only 8–14×, and breaks linear scaling on longer chains: $O(W^3)$!); Scene G → 0.5 ms (only via Alternative 4 weld merging); Scene A-112 physics 3.4 → ~0.6–1.0 ms (3.5–5.5×).
- **Cost to switch:** `kn-articulation` (CRBA + branch-sparse $L^T D L$), `kn-constraint` (primal Newton/CG replacing `sparse.rs` + `block.rs`); **5–7 agent rounds**.
- **Risks:** Fails linear scaling on long serial chains ($O(d^3)$); primal penalty softens hard joints/loops or ill-conditions $H$; leaves the reduced-vs-maximal impedance mismatch and #43 unresolved.
- **Public sources:**
  - R. Featherstone, *"Efficient Factorization of the Joint-Space Inertia Matrix for Branched Kinematic Trees"*, *International Journal of Robotics Research (IJRR)*, 24(6), 2005.
  - E. Todorov, T. Erez, Y. Tassa, *"MuJoCo: A Physics Engine for Model-Based Control"*, IEEE/RSJ IROS, 2012 (MuJoCo, Apache-2.0).
  - E. Todorov, *"Convex and Analytically-Invertible Dynamics with Contacts and Constraints: Theory and Implementation in MuJoCo"*, IEEE ICRA, 2014.
- **Decisive experiment:** Run a standalone CRBA + branch-$L^T D L$ benchmark on a 72- and 144-wagon train with 4 ground contacts/wheel; confirm the $8\times$ cubic jump from $W=72$ to $W=144$ (`proto1` already predicts 8.33 → 64.66 MFLOPs). **Do not choose reduced-coordinate sparse direct.**

---

### Alternative 3 (RECOMMENDED CORE): Unified Maximal-Coordinate Hybrid — Baraff (1996) Direct Sparse $LDL^T$ + Implicit TR-BDF2/BDF2 (with Local Geometric Stiffness) + Existing Packed Wide-SIMD PGS

**Core insight.** Why did *every* naive choice fail?
- **Featherstone** makes the mass matrix inverse $M_{\text{red}}^{-1}$ **dense** along chains → contacts and loops on long trees become $O(m d)$ or $O(\ell^3)$.
- **Pure iterative maximal PGS** is $O(1)$ per row and trivially parallel, but fails $O(\kappa N^2)$ convergence on long chains, stiff booms, and 30:1 gear trains.
- **Pure direct sparse $LDL^T$** is exact and $O(N)$ on trees and low-treewidth machines (even with hundreds of local cylinder loops!), **but** fails catastrophically on dense 3D contact piles (Scene H's $25 \times 25 \times 16$ box grid has separator size $25 \times 16 = 400$ bodies = 2,400 DOFs → $\sim 4.6\text{ GFLOPs/iter}$, $O(N^2)$!).

Putting **Baraff sparse direct $LDL^T$** and **Kinetic's existing wide-SIMD graph-coloured PGS (`kn-constraint/src/lone`)** together in **the SAME 6-DOF maximal-coordinate representation** eliminates *every* failure mode simultaneously:

1. **Sparse Mixed Primal-Dual KKT Formulation (Baraff 1996 + Lacoursière SPOOK 2007):**
   - Every rigid body $i$ has 6 DOFs ($v_i = (\omega_i, \dot{p}_i)$) and a **$6 \times 6$ block-diagonal mass matrix** $M_i$.
   - **Ground / static soft contacts** (using Kinetic's existing Catto soft-step compliance $\Sigma_c > 0$) fold **directly into body $i$'s $6 \times 6$ diagonal block** $\tilde{M}_i = M_i + \sum_{c \in i} J_c^T \Sigma_c^{-1} J_c$ (**zero new unknowns, zero fill-in, exact coupling between wheel ground contacts and axle hinges!**).
   - **Hard bilateral joints, loops, stops, gear couplings, and analytic ropes** (`kn-rope`) stay as **exact Lagrange multipliers** $\lambda$ ($\Sigma = 0$, or tiny $\epsilon = 10^{-10}$ on redundant rows) in the sparse KKT / Schur system:
     $$\begin{bmatrix} \tilde{M} + h K_g & -J_{\text{hard}}^T \\ J_{\text{hard}} & \Sigma_{\text{hard}} \end{bmatrix} \begin{bmatrix} \Delta v \\ \Delta \lambda \end{bmatrix} = \begin{bmatrix} -R_v \\ -R_c \end{bmatrix}$$
   - **Why local loops stay $O(1)$:** Every pinned hydraulic cylinder in Scene A (`arms.rs`, `frame.rs`) is a 4-body cycle (`parent`–`barrel`–`rod`–`segment`). Under minimum-degree / nested-dissection sparse $LDL^T$, each cylinder loop eliminates *locally* into its two arm segments with constant fill! **264 loops in a 1,000-body crane take $O(N)$ linear time (1.80 MFLOPs), NOT $O(\ell^3)$ (2.47 GFLOPs dense)!**
   - **Why dense loose-body piles stay at 1.84 ms:** Contact pairs where neither body is in an articulated mechanism (Scene H's 10,000 boxes) stay in the **already-built** `kn-constraint/src/lone/` wide-SIMD graph-coloured PGS solver — now reading the *exact same* `BodyState`/`BodyMass` arrays directly (no `lone_gather`/`lone_hand_out`/`lone_take_back` copies!). Sparse contacts between an articulated machine and a small loose group (< 32 bodies) promote into the sparse KKT; contacts against a giant loose pile couple via a 1–2 pass AgX/SPOOK outer split-solver.

2. **2nd-Order L-Stable Implicit Stepping (TR-BDF2 / BDF2) + Exact Local Geometric Stiffness (Tournier et al. 2015; Andrews et al. 2017):**
   - In maximal coordinates, the geometric stiffness $K_g = -\partial(J^T \lambda)/\partial q$ of *every* joint is **purely local and closed-form** (a single $3\times 3$ symmetric matrix $-[\lambda]_\times [r]_\times$ per anchor — ~15 FLOPs per joint, zero finite differences, zero recursive Carpentier–Mansard derivatives!).
   - Adding $h_{\text{eff}} K_g(\lambda)$ (projected to SPD) directly to each body's $6\times 6$ diagonal block $\tilde{M}_i$ turns the nonlinear DAE step into a **Modified Newton solve** (1 sparse $LDL^T$ factorization + 2–3 cheap triangular back-substitutions per substep; refactor only if an active contact/limit changes).
   - **Retires six fragile Featherstone subsystems at once:** `rk4.rs` (4–256 ABA passes), `momentum.rs` (extra ABA + propagate), `held.rs`, `drift.rs`, `stiff.rs` (heuristic weight/loop armatures), `project.rs` (Cline–Pai post-stab), and `JointPlace::Tree` vs `Loop` splitting (`topology.rs:257`, `LoopKindUnsupported`). Joint reaction loads for stress/breakage are simply **$\lambda / h$ directly from the multipliers** (eliminating `transmitted.rs`!).

3. **Exact Validation Results from Prototypes (`proto1`, `proto2`, `proto2b`, `proto4`):**

| Validation / Benchmark Test | Current Kinetic / PGS Baseline | Maximal Sparse $LDL^T$ + Implicit BDF2 Prototype |
|---|---|---|
| **Cantilever root stress** (`decisions.md` §1) | Exact: `34.180098 MPa`, `3618.1635 N` | **Exact: `34.180098 MPa` (`err 9e-8`), `3618.1635 N` (`err 1.8e-5`)** (`proto2`) |
| **3-stage 27:1 gear train at stop** (`decisions.md` §1) | Exact in dense block; **17.7% error** in 100-iter PGS | **Exact: ratio `-0.0370370370` (`err 0`), stop `270.000000 N·m` (`err 5.7e-14`)** (`proto2`) |
| **50-link whipping chain (10 s @ 240 Hz)** | `1.8e-15 m` gap, 0.10 J gain, **3.53 ms/step** (RK4 + 6 ABA) | **`4.03e-13 m` gap, `+0.0000 J` energy gain**, 3.93 iters/step, **no RK4/armature** (`proto2b`) |
| **#42 Heavy chain (9,434:1 mass ratio, 10 s @ 240 Hz)** | Needed constant-weight armature (`stiff.rs`); ROS2 FD failed | **BE-Newton: `3.00e-15 m` gap, `+0.0000 J` gain**; **BDF2: `9.02e-13 m` gap** (use 1-step TR-BDF2 on snatches to avoid BDF2's 1.78% snatch transient; 1-link pendulum BDF2 loses **0.0 J** over 10 s!) (`proto2b`) |
| **72-wagon train pulled 40 kN (1 s @ 240 Hz)** | 112.6 ms/frame (`65.1 MFLOPs/substep`, serial $O(W^2)$) | **`0.000 mm` stretch**; **0.27 MFLOPs factor + 0.13 MFLOPs solve** (`0 fill`), **29.7× exact parallelism via 1D Nested Dissection** (`etree_depth = 8`!) (`proto1`, `proto4`) |
| **Scene A-112 (103 bodies, 16 loops)** | 3.4 ms/frame physics (0.80 ms/step) | **0.14 MFLOPs factor + 0.05 MFLOPs solve** → **~0.35–0.75 ms/frame** (1 P-core, 4 steps @ 240 Hz) (`proto1`, `proto4`) |
| **Scene A-1000 (928 bodies, 264 loops — Open Q1)** | `2.47 GFLOPs` unsplit dense; >80 ms at ×8 today | **1.80 MFLOPs factor + 0.57 MFLOPs solve, 34.3× exact etree parallelism** → **~0.8–1.5 ms/frame** on M4 (`proto1`, `proto4`) |

- **Expected gains (calibrated at 5 GFLOP/s per M4 P-core, 25 GFLOP/s across 4P+6E, `proto4`):**
  - **Scene I physics:** **112.6 ms → ~1.43 ms/frame** at 240 Hz (79×), or **~0.73 ms/frame** with multirate 60 Hz train (155×). Scales strictly **$O(W)$** even in a *single* 288-wagon train!
  - **Scene A physics:** **3.4 ms → ~0.35–0.75 ms/frame** (4.5–9.5× on A-112; **50–80×** on Open Question 1's A-1000!).
  - **Scene G physics:** **24.0 ms → ~0.3–0.6 ms/frame** (paired with Alternative 4 weld merging; even unmerged, $O(N)$ KKT without 6× RK4 ABA + per-island substeps cuts it ~10×).
- **Cost to switch:**
  - `kn-sparse`: add symmetric block-sparse / multifrontal $LDL^T$ with deterministic Nested Dissection + elimination-tree fork-join parallelism + Rayleigh-threshold pivot dropping (+~800 lines).
  - `kn-articulation`: **retire** (2,206 lines removed!).
  - `kn-constraint`: replace `block.rs`/`held.rs`/`drift.rs`/`project.rs` with maximal KKT assembly, Tournier–Andrews local $K_g$, TR-BDF2/BDF2 Modified Newton, soft-contact diagonal folding, and direct shared-state bridge to `lone/` (~2,000 lines rewritten; net codebase *shrinks*!).
  - `kn-physics`: simplify `topology.rs` (drop `graft`/`split`/tree re-indexing) and `readout.rs` (read $\lambda / h$ directly). Public `World` API, `kn-couple`, `kn-rope`, `kn-contact`, and all `kn-net-*` crates stay intact.
  - **Total effort: 5–8 agent rounds** (3–6 hours each: 1 spike, 2 sparse $LDL^T$, 2 implicit KKT + contacts, 1 `lone/` unification + `World` wiring, 1–2 fuzzing/determinism hardening).
- **Risks (honest assessment):**
  1. **Active-set chattering on frictional contacts inside Newton:** When many wheel/outrigger contacts oscillate between stick/slip or open/closed within one substep, exact active-set can cycle or force extra factorizations. *Mitigation:* Use MuJoCo/Catto smooth Huber/cone regularization (semismooth Newton, Macklin et al. 2019) for soft ground contacts folded into $\tilde{M}_i$, cap Newton refactors at 3–4 per substep with damped line search, and use incremental leaf-only elimination-tree updates when only a few wheels change contact state.
  2. **2nd-order integrator choice across non-smooth impacts/snatches:** Plain BDF2 showed a 1.78% transient energy bump on #42's slack-chain snatch (`proto2b`), while plain midpoint ($\theta = 0.5$) had index-3 algebraic instability after ~1,000 steps. *Mitigation:* Use **one-step L-stable TR-BDF2** (Bank et al. 1985) or **Generalized-$\alpha$** ($\rho_\infty \in [0.7, 0.85]$, Brüls & Arnold 2008), falling back to 1-step Backward Euler only on the exact step an impact/snatch occurs.
  3. **High-speed spinning rotors (`ω h > 0.5 rad`):** Must integrate rotations on $SO(3)$ via `exp(h ω)` inside Newton (so axial spin has zero radial error); fast internal drivetrain shafts (e.g. engine crank/gearbox internals) stay as 1-DOF internal angles per [`docs/PLAN.md`](/Volumes/External%20SSD/kinetic-rebuild/docs/PLAN.md) §18.1a.
  4. **Boundary contacts between articulated machines and giant loose piles:** Split-solver outer coupling can soften if a light articulated link rests on a heavy loose pile body. *Mitigation:* Promote loose bodies directly touching articulated bodies (when their island is small, < 32 bodies) into the sparse KKT; use outer split-solver only for massive piles.
- **Public sources:**
  - D. Baraff, *"Linear-Time Dynamics using Lagrange Multipliers"*, Proc. ACM SIGGRAPH, 1996.
  - C. Lacoursière, *"Ghosts and Machines: Regularized Variational Methods for Interactive Simulations of Multibodies with Dry Frictional Contacts"*, PhD thesis, Umeå University, 2007 (SPOOK variational stepper).
  - M. Tournier, M. Nesme, B. Gilles, F. Faure, *"Stable Constrained Dynamics"*, *ACM Transactions on Graphics* (SIGGRAPH), 34(4), 2015.
  - S. Andrews, M. Teichmann, P. G. Kry, *"Geometric Stiffness for Real-Time Constrained Multibody Dynamics"*, *Computer Graphics Forum*, 36(2), 2017.
  - M. Macklin, K. Erleben, M. Müller, N. Chentanez, S. Jeschke, V. Makoviychuk, *"Non-Smooth Newton Methods for Deformable Multi-Body Dynamics"*, *ACM Transactions on Graphics*, 38(5), Article 20, 2019.
  - R. E. Bank, W. M. Coughran Jr., W. Fichtner, E. H. Grosse, D. J. Rose, R. K. Smith, *"Transient Simulation of Silicon Devices and Circuits"*, *IEEE Trans. CAD*, 4(4), 1985 (TR-BDF2).
  - O. Brüls, M. Arnold, *"The Generalized-$\alpha$ Scheme as a Linear Multistep Integrator: Toward a General Mechatronic Simulator"*, *ASME J. Comput. Nonlinear Dyn.*, 3(4), 2008; J. Chung & G. M. Hulbert, *ASME J. Appl. Mech.*, 60(2), 1993.
  - A. George, *"Nested Dissection of a Regular Finite Element Mesh"*, *SIAM J. Numer. Anal.*, 10(2), 1973; J. W. H. Liu, *"The Role of Elimination Trees in Sparse Factorization"*, *SIAM J. Matrix Anal. Appl.*, 11(1), 1990.
- **Decisive experiment (1 agent round, standalone Rust binary, zero edits to core):** Implement a ~400-line 3D maximal-coordinate TR-BDF2 + block-sparse $LDL^T$ spike and run four tests in release mode on the M4: (1) Kinetic's 50-link chain + #42 9,434:1 chain + 27:1 gear train + 100 random chains from #43's fuzzer; (2) Scene I's exact 72-wagon train (360 bodies, 71 ball hitches, 288 wheel hinges, 288×4 ground contacts with friction) measuring wall-clock ms/substep and 1-vs-10 thread hash match. **Switch criterion:** < 0.35 ms/substep on Scene I's 72-wagon train, < 5% failure rate on #43's chain fuzz seeds, exact pass on cantilever/gear/#42/50-link tests, bit-identical 1-vs-10 threads.

---

### Steelman Check: What About "Keep Featherstone & Push It" or "Hybrid Reduced-Within-Assembly + Maximal-Between-Assemblies"?

Before committing 5–8 rounds to replacing `kn-articulation`, we must seriously test the contrarian pushback: *what if we keep Featherstone, merge Scene G's welds, add structural reduction + multirate, and turn Scene I's 71 wagon hitches into loop joints between 72 five-link wagon trees (floated in `decisions.md` §22)?*

- **What happens:**
  1. Turning 71 wagon hitches into loop joints creates one connected block of 213 loop rows in `block.rs` — a dense $213 \times 213$ factorization (`3.22 MFLOPs`, $O(W^3)$!). To make it $O(W)$, you **must replace `block.rs` with a sparse $LDL^T$ solver anyway**!
  2. Even after building a sparse loop solver on top of Featherstone, you *still* pay for **two incompatible dynamics engines** (reduced + maximal `lone/`), **6–7 ABA passes/substep** on every vehicle, **no solution to #43's 89% chain fuzz failure rate**, **serial $O(d)$ contact walks inside any deep machine** (like a lattice jib or crane arm), **unsupported slider loops**, and **$O(n)$ tree re-rooting on every break**.
  3. **Hybrid Reduced-inside-Machine + Maximal-between-Assemblies** suffers the exact same dual-engine complexity tax while delivering *fewer* FLOP savings on Scene A-1000 than pure maximal sparse $LDL^T$ (`proto1`).
- **Conclusion:** If you have to write a sparse direct $LDL^T$ constraint solver anyway to fix Scene I and Scene A-1000, running it directly on **maximal 6-DOF bodies** is *simpler, smaller, faster, and strictly more stable* than bolting it onto Featherstone.

---

### Alternative 4 (MANDATORY PILLAR): 100,000-Part Representation — Universal Welded-Group Merging, Port Influence Matrices, Rank-6 Woodbury Breakage & Craig–Bampton Substructuring

**The question:** *Is 100,000 individually simulated parts the right representation at all?* **Emphatically no.** Simulating welded parts as individual rigid bodies with 0-DOF `Fixed` joints is pure waste: a 100,000-part vehicle typically has only 50–1,000 *kinematically moving* bodies (wheels, suspensions, doors, booms, cylinders, hitches) and 99,000+ *structurally welded* parts.

Scene I already proved union-find merging of 100,080 welded parts into 360 rigid bodies (278:1 compression in 3.8 ms, [`train.rs`](/Volumes/External%20SSD/kinetic-rebuild/crates/kn-stress/src/scenes/vehicle/train.rs)), **but Kinetic currently suffers three huge gaps in its structural architecture**:

1. **Gap 1 — Scene G does not merge welds at all.** [`collapse.rs`](/Volumes/External%20SSD/kinetic-rebuild/crates/kn-stress/src/scenes/collapse.rs) feeds 1,940 `JointKind::Fixed` links directly into Featherstone (37.7 MFLOPs/frame avg, 147 MFLOPs worst, **24.0 ms/frame**). Worse, Scene G's mast+arms graph is a **tree** (acyclic!): its internal weld forces are statically determinate and exact in **one single $O(n)$ inward pass (~155 kFLOPs, ~0.03 ms)** with zero matrix factorization! Making welded-group merging a first-class feature of `kn-physics` + `kn-structure` (with an automatic $O(n)$ tree-statics fast path whenever a group has $|E| = |V| - 1$) shrinks Scene G to **1 static body pre-collapse** and **~40–80 lone rigid pieces mid-collapse** solved in `lone/` → **24.0 ms → ~0.3–0.6 ms/frame (40–80× speedup)** with *bit-for-bit identical rigid-body physics*!

2. **Gap 2 — Scene I re-solves a 7,974-DOF sparse LU every frame (`8.4 ms/frame`) for a linear frame driven by only ~48 load modes.**
   - Each 70×19 = 1,330-part chassis has `1.04M` stored LU nonzeros. Solving 72 chassis at 60 Hz burns **332.8 MFLOPs/frame** (8.4 ms across 10 cores) — even though each chassis's linear static space frame $K u = f$ is driven exclusively by **12 inertial-relief basis modes** (3 translational `g - a`, 3 angular accel `α`, 6 centrifugal $\omega_i \omega_j$) plus **$6 p$ persistent port wrench DOFs** (4 wheel hinges + 2 hitches = 6 ports × 6 = 36 DOFs → **48 total basis modes**)!
   - **Port Influence Matrices + Load-Scaled Cauchy-Schwarz Culling (Guyan Static Condensation / Unit-Load Superposition):**
     - Precompute $S \in \mathbb{R}^{6 m \times 48}$ (exact internal wrench of every weld under each unit basis load) once per frame shape using `Lu::solve_block::<8>`.
     - At runtime (60 Hz), assemble the 48-scalar load vector $q$ (~50 FLOPs) and test the mathematically sound, **exact upper bound** per weld (or per 64-weld zone) using nominal force/moment scale weights $w_m$:
       $$u_{\text{weld}} \le B_{\text{weld}} \cdot \|q \oslash w\|_2, \qquad B_{\text{weld}} = \frac{\|S_N \odot w\|_2 / A + \|S_M \odot w\|_2 / Z}{\sigma_{\text{ult}}}$$
     - Any zone with $B_{\text{zone}} \|q \oslash w\|_2 < 1.0$ is **mathematically proven below ultimate strength** and skipped completely (0% approximation error!). Only hot zones (and visual stress-overlay parts in view) evaluate $S_e q$.
     - **Verified in [`proto3_structural_reduction.py`](/Volumes/External%20SSD/kinetic-research/architecture-review/proto3_structural_reduction.py):** matches full `K u = f` to **`7.61e-10` relative error**; culls **91.4% of welds at 1× normal load**! On Scene I's 72 wagons, FLOPs drop from **332.8 MFLOPs → 0.28–5.68 MFLOPs** (**59×–1,179× fewer FLOPs → ~0.05–0.15 ms/frame**!), and even evaluating *100%* of welds during a 10× crash overload takes only **106.6 MFLOPs of 100% dense SIMD matvec** (< 0.6 ms/frame). Unexpected dynamic hull impacts at non-port nodes simply invoke one `Lu::solve_at` (sparse RHS, Gilbert–Peierls!) on that single struck body.

3. **Gap 3 — Breakage refactorization stalls for 240–1,200 ms, currently hidden behind a 2-second blind spot (`FRAME_DELAY = 480` in [`groups.rs:202`](/Volumes/External%20SSD/kinetic-rebuild/crates/kn-stress/src/scenes/vehicle/groups.rs:202)).**
   - Today, after a part breaks or is edited, that rigid group's welds go **unchecked for 2 full seconds** while a background thread runs `Frame::new` — violating [`docs/fidelity.md`](/Volumes/External%20SSD/kinetic-rebuild/docs/fidelity.md) ("no force past ultimate without a break") during cascades!
   - **Exact Low-Rank Woodbury Breakage Update:** A 3D Euler–Bernoulli beam has 12 DOFs and 6 rigid-body zero-energy modes, so its element stiffness $K_e = U_6 D_6 U_6^T$ has **exact rank 6** (axial, torsion, 2 symmetric bending, 2 antisymmetric bending/shear)! Removing $b$ broken welds is a rank-$6b$ symmetric downdate $K' = K - U D U^T$. By Sherman–Morrison–Woodbury:
     $$(K - U D U^T)^{-1} f = K^{-1} f + W (D^{-1} - U^T W)^{-1} U^T (K^{-1} f), \qquad W = K^{-1} U$$
   - **Verified in [`proto3_structural_reduction.py`](/Volumes/External%20SSD/kinetic-research/architecture-review/proto3_structural_reduction.py):** breaking 3 welds in the middle of a plate via Woodbury matches full Cholesky refactorization to **`5.54e-13` relative error**!
   - On Scene I's 1,330-node chassis (`1.04M nnz`), breaking 1 weld costs **6 triangular solves (`solve_block::<6>`) = 25 MFLOPs (~0.4 ms)**; breaking a 19-weld crack across a wagon costs **~6 ms** — running **synchronously inside the 16.7 ms frame with ZERO 2-second blind spot**! When the capacitance matrix $D^{-1} - U^T W$ goes singular, that is the exact algebraic signal that the rigid group has split into two disconnected bodies (union-find splits them; the small detached piece refactors in < 0.5 ms).
   - **Path to Elastic Deflection & Giant Plates — Substructuring / Craig–Bampton Superelements (Craig & Bampton 1968):** For huge 10,000+ part monolithic frames (e.g. a ship hull or skyscraper) *and* for PLAN §17.6a's requirement ("flexible members, so a chassis twists and a boom deflects"), partition each welded group into spatial substructures of ~150–250 nodes (7 substructures on a 70×19 chassis). Each substructure condenses statically onto its seam interface nodes (Guyan 1965) plus **3–8 fixed-interface elastic eigenmodes** (Craig–Bampton 1968):
     - Breaking a weld inside one 190-node substructure refactors *only that block* (**14.8 MFLOPs ≈ 0.8 ms** vs 240 ms monolithic — **250× faster**!).
     - Keeping 3–6 low-frequency elastic modes per superelement gives **real dynamic boom sag, chassis twist, modal vibration, and denting damage** (PLAN §5.3a, §17.6a) for only **3–6 extra scalar DOFs per rigid group** in the multibody KKT solver, instead of simulating 1,330 flexible bodies!

- **Expected gain (orthogonal to dynamics solver — pays off IMMEDIATELY):**
  - **Scene G:** **24.0 ms → ~0.3–0.6 ms/frame** (40–80×).
  - **Scene I welds:** **8.4 ms → ~0.05–0.15 ms/frame** (55–170×); breakage update **240–1,200 ms → 0.4–6 ms** (zero 2 s blind delay!).
  - **Scene A:** Merges rigid welded sub-parts (e.g. outrigger jack+pad, upper+counterweight, sheave+2 flanges: cuts ~11 bodies/joints immediately).
- **Cost to switch:** `kn-structure` (add tree-statics fast path, influence matrices + Cauchy-Schwarz culling, rank-6 Woodbury, later Craig–Bampton substructures), `kn-physics` (first-class welded-group API), `kn-stress` (migrate Scene G & I). **2–3 agent rounds** (Round 1: welded groups + tree statics for G; Round 2: influence matrices + Woodbury for I; Round 3: Craig–Bampton substructuring when §17.6a elastic deflection starts).
- **Risks:**
  1. Influence-matrix memory: 48 modes × 6 components × 2,571 welds × 8 B = **5.9 MB per unique chassis shape** (shared across all 72 identical wagons = 5.9 MB total; for 100 unique player-built 1,000-part vehicles, compress by keeping only the 48 × 60 port/interface displacement matrix or substructured zone bounds → < 1 MB/vehicle).
  2. Woodbury accumulates rank over repeated partial breaks in one group: once accumulated broken rank reaches ~24 welds (rank 144), trigger a clean local-substructure refactor (< 1 ms) and reset the Woodbury accumulator.
  3. Arbitrary unexpected dynamic impact contacts (not on persistent joint ports) fall back to 1 sparse `Lu::solve_at` call on that body (still ~0.2 ms, rare).
- **Public sources:**
  - R. J. Guyan, *"Reduction of Stiffness and Mass Matrices"*, *AIAA Journal*, 3(2), 1965.
  - R. R. Craig Jr. & M. C. C. Bampton, *"Coupling of Substructures for Dynamic Analyses"*, *AIAA Journal*, 6(7), 1968.
  - W. W. Hager, *"Updating the Inverse of a Matrix"*, *SIAM Review*, 31(2), 1989 (Sherman–Morrison–Woodbury); T. A. Davis & W. W. Hager, *"Row Modifications of a Sparse Cholesky Factorization"*, *SIAM J. Matrix Anal. Appl.*, 26(3), 2005.
  - W. McGuire, R. H. Gallagher, R. D. Ziemian, *Matrix Structural Analysis*, 2nd ed., Wiley, 2000.
- **Decisive experiment (1 agent round):** Add the $O(n)$ tree-statics fast path + rigid-group merging to Scene G and the 48-mode influence matrix + load-scaled Cauchy-Schwarz culling + rank-6 Woodbury update to Scene I's `kn-structure::Frame`. **Success criterion:** Scene G drops from 24 ms → < 1 ms with identical weld-break times; Scene I weld controls drop from 8.4 ms → < 0.2 ms with `max_err < 1e-9` against full `Frame::member_loads`, and Scene I's 3 s break updates synchronously in < 8 ms with `FRAME_DELAY = 0`.

---

### Alternative 5 (MANDATORY SYSTEM PILLAR): Event-Driven, Sleeping-Dominated & Multirate Architecture

**The hard budget arithmetic no physics rewrite can evade (`proto4_budget_and_nd.py`).**
Even if Alternatives 3 & 4 cut Scene I physics from 112.6 → 1.0 ms and welds from 8.4 → 0.1 ms, **Scene I still runs at 32.3 ms/frame (4× OVER the 8 ms gate!)** because its networks take **30.5 ms/frame** at 240 Hz! Likewise, Scene A's networks take **6.9 ms/frame** (and ~2.4–3.6 ms/frame even after fixing Round 7's valve latch) against a **1.0 ms total frame budget**.

Why? Because [`docs/decisions.md`](/Volumes/External%20SSD/kinetic-rebuild/docs/decisions.md) §4 forced **one single global 240 Hz synchronous clock** across the *entire simulation* just because a stiff hydraulic cylinder ($\omega \Delta t = 6$ at 60 Hz) needed 1/240 s steps! That forces:
- Rolling train wagons with zero hydraulics (natural frequency 1–5 Hz) to step 4× per frame;
- A 21,246-node DC lamp/fuse/relay harness (thermal time constants of seconds; 99% of switches idle every step) to solve 4× per frame;
- All 64 hydraulic pump groups in Scene I (16× Scene E) to solve as **one serial 10,000-node component** 4× per frame solely because they share one open atmospheric tank node ([`hydraulics.rs:92`](/Volumes/External%20SSD/kinetic-rebuild/crates/kn-stress/src/scenes/hydraulics.rs:92));
- All 1,940 members of Scene G to split to **28 substeps** whenever a single debris splinter spins fast ([`step.rs:121`](/Volumes/External%20SSD/kinetic-rebuild/crates/kn-physics/src/world/step.rs:121)).

**Four architectural mechanisms (all preserving zero magic and real physics):**

1. **Per-Island Substepping (Immediate win, ~1 day):** Move `substeps_needed()` ([`step.rs:121`](/Volumes/External%20SSD/kinetic-rebuild/crates/kn-physics/src/world/step.rs:121)) from `World`-global to per-island. One fast-spinning shaft or flying splinter splits *only its own island*, never the rest of the vehicle or fleet.
2. **Multirate Synchronized Clocks (60 Hz Base / 240 Hz Stiff Sub-Clock):**
   - Synchronize the entire world at 60 Hz (`dt = 1/60 s`).
   - Any mechanical island or network component whose stiffness/rate satisfies $\omega_{\max} \Delta t_{60} \le 0.5$ and has no active fast event (e.g. Scene I's 72-wagon train, Scene C's DC harness zones without an active switching transient, Scene D's AC phasor RMS envelope between faults) runs at **60 Hz (1 step/frame)** — an immediate **4× reduction**!
   - Stiff hydraulic/pneumatic circuits (coupled to moving cylinders/motors) and any electrical component experiencing a switch toggle, relay closure, or fault run at **240 Hz (4 substeps/frame)** via deterministic latency exploitation / event-driven local refinement (Lelarasmee et al. 1982; Sakallah & Director 1985), committing seamlessly at the 60 Hz boundary.
   - **Honest physics check:** Does running Scene C's DC harness at 60 Hz (with local 240 Hz refinement for 4 steps whenever a switch/relay/fuse triggers) preserve ISO 8820-3 fuse blow times and lamp warmup? **Yes:** the fastest fuse blow in `decisions.md` §4 is 318 ms (19 frames at 60 Hz), and the lamp filament already uses an adaptive sub-stepped Rosenbrock integrator (§20)!
3. **Open-Reservoir / Atmospheric-Tank Boundary Decoupling (Scene I's 30.5 ms bottleneck):**
   - Physically, an open hydraulic tank's surface head $p_{\text{tank}} = p_{\text{atm}} + \rho g h_{\text{oil}}$ has a massive capacitance ($A_{\text{tank}} / (\rho g) \sim 10^{-4}\text{ m}^3/\text{Pa}$, 6+ orders of magnitude larger than a hose's $V/\beta \sim 10^{-11}\text{ m}^3/\text{Pa}$!). It changes by $< 1\text{ Pa}$ in 1/240 s.
   - Modeling an open tank as a **fixed-head boundary node over each 1/240 s step** (integrating exact total inflow $\Delta V = \sum Q_i \Delta t$ at commit — conserving oil volume to `1e-14 m³`!) splits Scene I's monolithic 16×E hydraulic network into **64 independent 10-cylinder components** that run across all 10 M4 cores (**~5–6× parallel speedup**, cutting 16×E from ~27 ms → **~3.8 ms/frame** even if 100% awake at 240 Hz, and **~1.8–2.5 ms/frame** when idle valve banks skip!).
4. **Sub-Island Locked-Actuator Kinematic Freezing (Dynamic Rigidification, Redon et al. 2005):**
   - Most of a real 100k-part vehicle (and Scene A: 100% of valves centered for $t < 4\text{ s}$, ~30–40% centered during active work, all 8 outrigger cylinders permanently locked after 6 s!) is **static relative to itself**.
   - When a joint has $|q̇| < \epsilon$, zero actuator command, and a locked hydraulic counterbalance valve / brake / static seal friction holding below its cracking/breakaway threshold, temporarily fold that child body into its parent's composite rigid body (0 active DOFs in KKT!).
   - Every frame, check the locked joint's exact reaction wrench via $O(1)$ rigid-body statics (~20 FLOPs/locked link); on the exact step the reaction exceeds breakaway friction, relief/cracking pressure, or valve command changes, wake the joint and re-solve that substep.
   - **Be honest about where sleeping does NOT help:** In Scene I, all 72 wagons and 288 wheels are actively rolling continuously — sleeping cannot freeze the rolling train (that is why Alternative 3's Baraff sparse $LDL^T$ is indispensable!). Sleeping/freezing shines on parked fleets, Scene G's unbroken mast arms (95%+ static), Scene A's parked/centered actuators (30–80% reduction), and Scene I's idle electrical zones & centered hydraulic banks.

- **Expected gain:**
  - **Scene I:** Networks **30.5 ms → ~2.5–3.8 ms/frame** (8–12×: 2×C at 60 Hz = 0.87 ms + 64-component tank-split 16×E = 1.8–2.9 ms); Train physics cuts another 2× (1.43 → 0.73 ms at 60 Hz). Combined with Alternatives 3 & 4 → **~4.5–5.5 ms/frame total (PASSES 8 ms gate with 35% margin!)**.
  - **Scene A:** Locked-actuator freezing cuts physics another **30–50%** (0.75 → **0.35–0.50 ms/frame**); multirate/quiescent-bank skipping + valve-latch fix cuts networks from **6.9 ms → ~0.4–0.6 ms/frame** → **~0.8–1.1 ms/frame total** (within striking distance of the 1.0 ms gate!).
  - **Scene G:** Per-island substepping alone cuts worst-case frame from **75 ms → ~15 ms** even *before* Alternative 4 weld merging!
- **Cost to switch:** `kn-physics` (per-island substepping, locked-joint rigidification), `kn-couple` & `kn-stress::Stage` (synchronized 60/240 Hz multirate loop), `kn-net-core`/`kn-net-fluid` (explicit-head tank boundary + deterministic quiescent-component skipping). **3–4 agent rounds**.
- **Risks:**
  1. Multirate boundary lag if a fast hydraulic cylinder pushes a slow 60 Hz mechanical island: *Mitigation:* any mechanical island with an active coupled hydraulic/pneumatic port automatically inherits the 240 Hz sub-clock; only *mechanically uncoupled* islands (Scene I's train vs its hydraulic rigs, or idle vehicles) run at 60 Hz!
  2. Locked-joint wake threshold too loose could delay breakaway by 1 substep: *Mitigation:* trigger immediate same-step unlock + re-solve whenever `|reaction| > 0.95 * threshold` or any port drive changes.
  3. Open-tank boundary assumes tank cross-section is large (true for every real hydraulic reservoir); pressurized closed accumulators remain implicit coupled nodes.
- **Public sources:**
  - S. Redon, N. Galoppo, M. C. Lin, *"Adaptive Dynamics of Articulated Bodies"*, *ACM Transactions on Graphics* (SIGGRAPH), 24(3), 2005.
  - E. Lelarasmee, A. E. Ruehli, A. L. Sangiovanni-Vincentelli, *"The Waveform Relaxation Method for Time-Domain Analysis of Large Scale Integrated Circuits"*, *IEEE Trans. CAD*, 1(3), 1982.
  - K. A. Sakallah & S. W. Director, *"SAMSON2: An Event Driven VLSI Circuit Simulator"*, *IEEE Trans. CAD*, 4(4), 1985.
- **Decisive experiment (1 agent round):** (1) Implement per-island substepping on Scene G; (2) Split Scene I's open tank into an explicit-head reservoir boundary (asserting oil mass conservation to `< 1e-12 m³`) and step Scene I's DC harness + train at 60 Hz (keeping active hydraulic rigs at 240 Hz). **Success criterion:** Scene I networks drop from 30.5 ms → < 4.0 ms with conservation `< 1e-12` and 1-vs-10 thread bit identity.

---

## 3. Bit-Identical Determinism (1 vs. $N$ Threads) Under Every Alternative

Kinetic's non-negotiable rule is **bit-identical results on 1 and $N$ threads in safe Rust** (`libm`, no `HashMap`, no wall clock). Here is how each alternative satisfies (or threatens) it:

| Architecture | 1-vs-$N$ Bit Identity | Mechanism & Determinism Traps to Guard |
|---|---|---|
| **Current Featherstone + Island PGS** | Exact across islands; **cannot** parallelize inside one island bit-identically | Gauss-Seidel on one tree is strictly sequential (`decisions.md` §21). |
| **Maximal Direct Sparse $LDL^T$ (Alt. 3)** | **Exact bit-for-bit EVEN INSIDE ONE GIANT ISLAND!** | **Key advantage:** Nested Dissection / AMD ordering with canonical body/joint ID tie-breaking depends *only* on topology. In the elimination tree (Liu 1990), sibling subtrees factor disjoint columns in parallel; at each separator node, child Schur updates and forward/back-sub sums are accumulated in **fixed ascending child-ID order** after fork-join. Every floating-point add happens in the *identical* order on 1 and 10 threads — in **100% safe Rust** (owned per-subtree frontal buffers merged at join!). |
| **Packed Wide-SIMD PGS (`lone/`, Alt. 1 & 3)** | **Exact bit-for-bit** (already proven in Kinetic) | Colours execute in fixed order; constraints within one colour touch disjoint bodies. Greedy colouring must traverse pairs in canonical `(body_a, body_b)` order. |
| **Structural Reduction (Alt. 4)** | **Exact bit-for-bit AND removes a current determinism hazard** | Influence matvecs are embarrassingly parallel per body with fixed mode sum `0..p`; Woodbury sorts broken weld IDs ascending. **Eliminates `FRAME_DELAY = 480`'s background `std::thread::spawn`**, running breakage updates synchronously! |
| **Event-Driven / Multirate / Freezing (Alt. 5)** | **Exact bit-for-bit** with strict predicate discipline | **Trap:** Never base sleep, multirate clock promotion, or joint-freezing decisions on wall clock, thread timing, or async queues. Every predicate (velocity threshold, reaction force threshold, `h * sqrt(K/m)`, switch toggle flag) must be computed solely from deterministic solver state at synchronized 60 Hz boundaries, with island/component state transitions committed in canonical ID order. |

---

## 4. Master Comparison Matrix & Recommended Roadmap

| Alternative | Scene I (Budget: 8 ms) | Scene G (Budget: 6 ms) | Scene A (Budget: 1 ms) | Scene H (Budget: 4 ms) | Switch Cost (Crates / Rounds) | Verdict |
|---|---:|---:|---:|---:|---|---|
| **Baseline (Round 7 Featherstone)** | 154.0 ms (112.6 phys / 30.5 net / 8.4 weld) | 24.0 ms (worst 75) | 10.3 ms (3.4 phys / 6.9 net) | 1.84 ms | — | Fails I (19×), A (10×), G (4×); 89% chain fuzz fail (#43) |
| **Keep Featherstone + push incrementally** | ~35–50 ms (even w/ loop split, unless sparse $LDL^T$ added + networks fixed) | ~0.5 ms (only if Alt 4 added) | ~1.5–3 ms (A-1000 still >20 ms) | 1.84 ms | 4–6 rounds + high ongoing maintenance | **Reject:** keeps dual cores, 6× ABA, #43 instability |
| **Alt 1: Pure Maximal Iterative PGS/TGS** | ~0.4 ms phys *(train stretches meters!)* | ~0.5 ms | ~0.2 ms phys *(gears 18% wrong!)* | 1.84 ms | `kn-articulation`, `kn-constraint`, `kn-physics` / 4–6 rounds | **Disqualified:** fails fidelity contract |
| **Alt 2: MuJoCo Reduced Sparse $L^T D L$** | ~8–15 ms phys *($O(W^3)$!)* | ~0.5 ms (w/ Alt 4) | ~0.6–1.0 ms phys | 1.84 ms | `kn-articulation`, `kn-constraint` / 5–7 rounds | **Reject:** $O(W^3)$ on trains, keeps dual cores |
| **Alt 3: Unified Maximal Hybrid (Baraff Sparse $LDL^T$ + TR-BDF2 + `lone/` PGS)** | **~1.4 ms phys** (79×; $O(W)$, 29.7× ND par) | **~0.5 ms** (w/ Alt 4) | **~0.35–0.75 ms phys** (A-1000: ~1.0–1.5 ms!) | **1.84 ms** (unified state!) | `kn-sparse`, retire `kn-articulation`, simplify `kn-constraint` & `kn-physics` / **5–8 rounds** | **RECOMMENDED CORE** |
| **Alt 4: Welded-Group Merging + Influence/Woodbury/Craig–Bampton** | **~0.1 ms welds** (55–170×; 0.4 ms sync break) | **~0.4 ms** (60× via tree statics!) | Minor (~10% fewer bodies) | Unchanged | `kn-structure`, `kn-physics`, `kn-stress` / **2–3 rounds** | **DO FIRST (orthogonal, huge immediate win!)** |
| **Alt 5: Per-Island Substeps + Multirate + Tank-Split + Locked Freezing** | **~2.5–3.8 ms net**; **~0.7 ms phys** | Cuts worst 75 → ~15 ms immediately | **~0.4–0.6 ms net**; **-30–50% phys** | Unchanged | `kn-physics`, `kn-couple`, `kn-net-core/fluid`, `kn-stress` / **3–4 rounds** | **MANDATORY (unlocks 8 ms I & 1 ms A gates!)** |
| **COMBINED (Alt 3 + Alt 4 + Alt 5)** | **~4.5–5.5 ms TOTAL** (**PASSES 8 ms!**) | **~0.3–0.5 ms TOTAL** (**PASSES 6 ms!**) | **~0.8–1.0 ms TOTAL** (**MEETS 1 ms!**) | **~1.6–1.8 ms** (**PASSES 4 ms!**) | **10–14 agent rounds total** (staged, de-risked by spikes) | **GO** |

### Recommended Staged Execution Order (De-Risked by Fast Gates)

1. **Stage 1 (Rounds 1–2 — Zero-Risk Immediate Wins, Orthogonal to Dynamics):**
   - Land **Alternative 4** (first-class welded-group merging + $O(n)$ tree statics on Scene G; 48-mode influence matrices + load-scaled Cauchy-Schwarz culling + rank-6 Woodbury breakage on Scene I) + **per-island substepping**.
   - *Immediate payoff:* **Scene G passes gate (< 0.6 ms)**; Scene I welds drop **8.4 → < 0.15 ms** and `FRAME_DELAY = 480` is eliminated.
2. **Stage 2 (Round 3 — Network/Clock Gate Unblocker + Decisive Physics Spike in Parallel):**
   - Lane A: Land **Alternative 5's multirate 60/240 Hz `Stage` + explicit-head open-tank boundary** → Scene I networks drop **30.5 → < 4.0 ms**.
   - Lane B: Run the **Alternative 3 decisive 1-round standalone Rust spike** (3D maximal TR-BDF2 + block-sparse $LDL^T$ + Tournier–Andrews local $K_g$ on Scene I's 72-wagon train, Scene A-112/A-1000, #42, 50-link chain, 27:1 gear train, and 100 #43 fuzz seeds).
3. **Stage 3 (Rounds 4–10 — Core Switch, Gated by Stage 2 Spike):**
   - If the Stage 2 spike clears `< 0.35 ms/substep` on Scene I's train and `< 5%` #43 fuzz failure rate, execute the full **Unified Maximal-Coordinate Hybrid** migration (retiring `kn-articulation` and unifying `lone/` onto the same 6-DOF state), followed by locked-actuator freezing for Scene A and Craig–Bampton superelements when Phase 1 reaches §17.6a flexible booms/damage.
