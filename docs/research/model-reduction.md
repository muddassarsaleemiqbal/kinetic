# Physics Model Reduction and Stiffness Handling for Kinetic

## Verdict

The single best physics-level bet is **Per-Island Multirate Time-Stepping paired with Adaptive Iterated Co-Simulation** (Proposal 1), backed immediately by **Hydraulic Singular Perturbation and Series Hose Lumping** (Proposal 2): decoupling non-hydraulic islands and fast-spinning debris from Kinetic's global 240 Hz / 32-substep clock, while stepping hydraulic networks at 60–120 Hz with an event-triggered second Gauss-Seidel coupling pass whenever nonlinear commit mismatch exceeds a pressure threshold. Alone, Proposal 1 delivers an expected **3–4× end-to-end speedup across Scenes A, G, and I** (cutting Scene I from 154 ms to ~38–42 ms, Scene G from 24 ms to ~6–9 ms with worst-case 75 ms frames down to ~14 ms, and Scene A from 10.3 ms to ~3.2–4.0 ms; **confidence: High, 85%**), while retaining bit-identical 1-vs-$N$-thread determinism and meeting `docs/fidelity.md` with $10^{-14}$ flow conservation. Stacking Proposal 1 with Proposal 2 (**5–7× on Scene E**, 0.296 ms → ~0.045–0.060 ms/step at 0.072% peak pressure error; **confidence: Very High, 95%**), Proposal 3 (**Exact Zero-DOF Welded Subtree Aggregation**, 6–10× on Scene G; **confidence: Very High, 95%**), Proposal 4 (**Counterbalance Pilot-Orifice Lag and Active-Set Valve/Diode Handling**, 2–4× on Scene A's 6.9 ms network; **confidence: High, 90%**), Proposal 5 (**Cayley Implicit Midpoint Gyroscopic Integration**, conserving KE and 3D $\mathbf{L}_{\text{world}}$ to $10^{-14}$ where Catto's GDC 2015 implicit Euler loses 78.5% KE; **confidence: Very High, 95%**), and Proposals 6–7 (**Space-Frame Influence-Matrix Condensation** and **Cable Thermal Decoupling**) brings **E and G comfortably inside their ×1 budgets** and closes **>85% of the gap on A and I** from physics modeling alone before any solver-kernel or parallel-tree changes.

---

## Baseline Bottleneck Map (×1, Round 7 State)

From `docs/decisions.md` §21–§22 and inspection of `crates/kn-stress/src/scenes/`:

| Scene | Current (×1) | Budget | Where the time goes and why the physics model forces it |
|---|---:|---:|---|
| **A (Machine)** | **10.3 ms/frame** (worst 33.5) | **1.0 ms** (worst 2) | **6.9 ms networks** (4 × 240 Hz steps, ~550 elements in 1 hydraulic component, 62 cross-piloted counterbalance valves causing Newton thrash/unconverged solves, 2-seg hoses + 272 duplicate `Volume`s) + **3.4 ms physics** (4 × 240 Hz steps × 1.4 substeps; 112 bodies + 72 chain-sling ball links added in round 8). |
| **E (Hydraulics)** | **0.296 ms/step** (1–2% margin) | **0.30 ms/step** | 637 nodes, **1,682 elements** in 1 connected component: **504 `Hose` + 1,008 `Volume` = 1,512 elements (89.9%)** and **412 internal hose nodes (64.7%)** with RC diffusion times $\tau \approx 1.4\text{–}33\text{ }\mu\text{s}$ ($125\text{–}2,885\times$ faster than 240 Hz). Only 18 elements (1.1%) are statically linear; 1,664 re-evaluate across ~6 Newton stamps/step. |
| **G (Collapse)** | **24.0 ms/frame** (worst 75) | **6.0 ms** (worst 33) | 1,940 members joined by **0-DOF `JointKind::Fixed`** simulated as a 1,940-link Featherstone tree (6 ABA passes/substep). Single broken members spinning at 103–440 rad/s trigger global `substeps_needed()` up to **32 substeps/step** (mean 7.2) across the entire mast, plus 36–148 RK4-MK microsteps per spinning member. |
| **I (100k-Part Vehicle)** | **154.0 ms/frame** (worst 227) | **8.0 ms** | **112.6 ms physics** (72-wagon depth-73 chain of 360 links with ~288 wheels stepped at **240 Hz** despite carrying zero hydraulic ports!) + **30.5 ms networks** (16× Scene E + 2× Scene C at 240 Hz, including 4,488 isolated cable thermal nodes) + **8.4 ms welds** (72 × 1,330-node chassis LU back-solves at 60 Hz) + **0.7 ms coupling**. |

All numerical accuracy and stability claims below were verified with clean-room single-threaded Python prototypes in `model-reduction/` implementing Kinetic's exact element equations (`kn-net-fluid`, `kn-net-dc`, `kn-articulation`, `kn-structure`).

---

## Ranked Proposals

### 1. Per-Island Multirate Time-Stepping and Adaptive Iterated Hydraulic Co-Simulation

**Physical insight and mechanism.**
Kinetic currently imposes two global clocks that force slow dynamics to pay for isolated fast stiffness:
1. `Stage::step` (`crates/kn-stress/src/stage.rs`) runs the *entire* multibody `World` and *all* networks at a single fixed `DT_COUPLED = 1/240 s` because of `docs/decisions.md` §4's stiff-cylinder coupling finding ($\omega_n \Delta t = 6$ at 60 Hz on a 50/28 mm cylinder with 0.15 L chambers and 200 kg rod).
2. `World::substeps_needed` (`crates/kn-physics/src/world/step.rs:121–142`) computes the maximum angular speed across *all* awake trees and multiplies substeps globally (up to $16\times$) for the entire world.

Linear co-simulation stability analysis (`model-reduction/multirate_cosim.py`) proves a key structural property of Kinetic's existing port-linearization coupling (`kn-couple/src/port.rs`, `kn-net-core/src/network/ports.rs`): for a linear coupled 1-DOF hydraulic-mechanical oscillator ($m\dot{v} = A p - w$, $C\dot{p} + G p = -A v$) with `substeps = 1`, Kinetic's sequence (*solve network at $v_0$ → pass $F_0 - c(v-v_0)$ implicitly to `kn-physics` → linear shift & commit at $\bar{v}$*) is **algebraically identical to monolithic Backward Euler** — unconditionally L-stable with spectral radius $\rho = (1 + (\omega \Delta t)^2)^{-1/2} < 1$ for *all* $\omega \Delta t \in (0, \infty)$ (e.g., $\rho = 0.1644$ at $\omega \Delta t = 6.0$ even at zero damping $G=0$, whereas explicit force coupling diverges at $\omega \Delta t > 1.2$, $\rho = 70.5$ at $\omega \Delta t = 6.0$).

Why, then, did 60 Hz fail in `decisions.md` §4? Nonlinear prototype testing (`model-reduction/cosim_nonlinear_stress.py`, reproducing the exact §4 50/28 mm cylinder under a heavy 25 kN overrunning load with cavitation and valve slam) exposes the exact mechanism: over a 1/60 s macro-step, a valve crossing its knee, a chamber cavitating, or a rod hitting an end stop invalidates the single frozen tangent computed at $v_0$. When `Network::commit` finishes with Newton, the committed cap pressure jumps by **`commit_dp = 24.39 bar`** at 60 Hz (versus `1.73 bar` at 240 Hz), injecting a mismatched force impulse into the mechanical state and exciting ringing (`osc_v`).

Two clean multirate mechanisms eliminate this global oversampling:
- **(1a) Per-island step rate and per-island substepping in `World`:** Partition the world by constraint islands (`kn-constraint/src/part.rs`, already computed every step). Islands with no active hydraulic ports step at **60 Hz** (1–4 substeps as needed locally); an island with a fast-spinning body splits substeps *only for that island*, never for stationary structures or other vehicles.
- **(1b) Adaptive 2-pass Gauss-Seidel (Waveform Relaxation) co-simulation at 60 Hz or 120 Hz for hydraulic-coupled islands:** Step the coupled hydraulic network and its coupled islands at **60 Hz** (or **120 Hz** as a conservative middle ground). Whenever `Network::commit` moves any port pressure by more than a threshold (e.g. $|\Delta p_{\text{commit}}| > 2\text{ bar}$ or $|r_{\text{line}}| > 10$ before commit Newton — typically during valve openings, cavitation collapse, and end-stop hits), re-run the mechanical + hydraulic coupling pass **once** (iterated Gauss-Seidel co-simulation / waveform relaxation; Arnold, Clauß & Schierz 2013; Schweizer, Li & Lu 2015) before committing.

**Prototype-verified accuracy (`model-reduction/cosim_nonlinear_stress.py` and `multirate_cosim.py`):**

| Benchmark & Scheme | Network Newton iters / 60 Hz frame | Max commit mismatch `|Δp_commit|` | Max conservation imbalance (× tol) | Velocity oscillation `osc_v` | End-stop / steady error vs 2400 Hz ref |
|---|---:|---:|---:|---:|---|
| **§4 cylinder (25 kN overrunning + slam), 240 Hz 1-GS [current]** | 14.89 | 1.73 bar | 0.99 | 0.133 | `end|dx|=0.00 mm`, `max|dx|=4.27 mm`, `p_relief` 0.00% |
| **§4 cylinder, 120 Hz 1-GS** | 7.95 (-47%) | 8.13 bar | 0.98 | 0.271 | `end|dx|=0.00 mm`, `max|dx|=6.88 mm`, `p_relief` 0.00% |
| **§4 cylinder, 60 Hz 1-GS** | 4.40 (-70%) | 24.39 bar | 0.54 | 0.176 | `end|dx|=0.00 mm`, `max|dx|=11.77 mm`, `p_relief` 0.00% |
| **§4 cylinder, 60 Hz 2-GS (iterated)** | **5.47 (-63%)** | **0.30 bar (-83% vs 240 Hz!)** | **0.54** | **0.113 (smoother than 240 Hz!)** | `end|dx|=0.00 mm`, `max|dx|=11.99 mm`, `p_relief` 0.00% |
| **Scene E 4 t ram (lumped), 240 Hz 1-GS [current]** | 18.25 | 0.17 bar | 0.99 | 0.553 | `max|dx|=2.08 mm`, `v_ret` 1.06% |
| **Scene E 4 t ram, 120 Hz 1-GS** | 9.23 (-49%) | 1.15 bar | 0.98 | 0.620 | `max|dx|=2.73 mm`, `v_ret` 3.65% |
| **Scene E 4 t ram, 60 Hz 2-GS** | **5.72 (-69%)** | **0.02 bar** | **0.85** | 0.686 | `max|dx|=3.97 mm`, `v_ret` 10.1% (transient lag) |

*Note:* If `kn-physics` takes $N > 1$ internal substeps inside a 60 Hz hydraulic macro-step, the port drive must NOT hold the macro-step damping $c = k_{\text{hyd}} \Delta t_{\text{net}}$ frozen as pure damping across substeps; either use `substeps = 1` on 120 Hz coupled islands, or pass a **Maxwell spring-damper port** $(k_{\text{port}}, c_{\text{port}})$ / local 2-chamber micro-integrator (`Port-split 60 Hz net + 240 Hz local chamber` in `multirate_cosim.py`, which cut `vel_ring` from 3.42 to 2.80 with exact 157.30 bar relief and 0.00% retraction error).

- **Expected gain:**
  - **Scene I:** **3.5–4.0× overall** (154 ms → ~38–42 ms). The 72-wagon train has zero hydraulic ports and immediately drops from 240 Hz to 60 Hz (**112.6 ms → ~28 ms**); the 16× Scene E hydraulics and 2× Scene C harness drop by 2–3× per rendered frame (**30.5 ms → ~10–14 ms**).
  - **Scene G:** **2.5–4.0× average, 4–5× worst-case** (24 ms → ~6–9 ms; worst 75 ms → ~14–18 ms). Per-island substepping stops 1–3 spinning broken members from multiplying the entire 1,940-member mast's substeps by 8–32×.
  - **Scene A:** **2.5–3.2× overall** (10.3 ms → ~3.2–4.0 ms) at 60 Hz adaptive 2-GS (or **~1.9×**, → ~5.4 ms at conservative 120 Hz). Both the 6.9 ms hydraulic network and the 3.4 ms multibody step scale down with the macro-step rate.
  - **Scene E:** **1.0× per 240 Hz step** (budget is defined per 240 Hz step; Proposal 2 solves the per-step budget), **2.0–3.0× per 60 fps frame** when embedded in vehicles/fleets (Scenes B, F, I).
- **Fidelity impact (`docs/fidelity.md`):**
  - Fully compliant. Every physical law (cylinder mass balance, cavitation floor, relief override, Ohm/Darcy-Weisbach, conservation to $\le 10^{-10}\text{ m}^3/\text{s}$) is preserved identically.
  - Trade-off: at 60 Hz (16.67 ms step), sub-16 ms hydraulic pressure transients (e.g. abrupt valve slam) are more heavily damped by Backward Euler (peak slam pressure 140 bar vs 150 bar at 240 Hz and 177 bar at 2400 Hz; `max|dx|` 4–12 mm during slam, 0.00 mm steady error). Steady speeds, relief pressures, and oil conservation remain within `decisions.md` §4 tolerances (1–2%). For `docs/PLAN.md` §24.1 engineering transparency, state the temporal bandwidth limit ("hydraulic transients below 15 ms damped at 60 Hz; 240 Hz selectable on workshop test benches"). If strict 240 Hz transient fidelity is desired on active machines, **120 Hz + 2-GS** keeps `max|dx| < 3 mm` while still halving coupled work and keeping **60 Hz** for non-hydraulic islands (still 4× on Scene I's train!).
- **Determinism:**
  - Bit-identical on 1 and $N$ threads. Per-island substep counts depend only on each island's deterministic link/root speeds; islands are already sorted by lowest tree index and solved independently in `kn-constraint/src/part.rs`. The adaptive 2-GS trigger compares a deterministic scalar (`max |Δp_commit|`) computed in fixed node order.
- **Risks:**
  - **Island merging across step rates:** If a 60 Hz island collides with a 240 Hz island mid-frame, they share one contact island for that macro-step and must run at the finer island's rate (synchronizing at the 60 Hz frame boundary).
  - **Impulse warm-start rescaling:** `World::rescale_impulses` (`crates/kn-physics/src/world/step.rs:75`) must store `impulse_step` *per island* (or per contact/joint) rather than a single `World::impulse_step`, otherwise islands with different substep lengths corrupt each other's warm starts.
  - **Rollback for 2-GS:** A second coupling pass requires snapshotting only the coupled island's start-of-step `Tree` state (cheap: `restore_start` already exists in `kn-articulation/src/rk4.rs:191`) before committing network element states.
- **Public sources:**
  - M. Arnold, C. Clauß, and T. Schierz, "Error Analysis and Error Estimates for Co-Simulation in FMI for Model Exchange and Co-Simulation v2.0," *Archive of Mechanical Engineering* 60(1), 2013, pp. 75–94.
  - B. Schweizer, P. Li, and D. Lu, "Explicit and Implicit Cosimulation Methods: Stability and Convergence Analysis for Different Solver Coupling Approaches," *ASME Journal of Computational and Nonlinear Dynamics* 10(5), 2015, 051007.
  - M. Busch, "Continuous Approximation Techniques for Co-Simulation Methods: Analysis of Numerical Stability and Local Error," *ZAMM — Journal of Applied Mathematics and Mechanics* 96(9), 2016, pp. 1061–1081.
  - R. Kübler and W. Schiehlen, "Two Methods of Simulator Coupling," *Mathematical and Computer Modelling of Dynamical Systems* 6(2), 2000, pp. 93–113.
- **Concrete experiment, acceptance test, and files touched:**
  - *Experiment:* (a) Move `substeps_now` and `impulse_step` into per-island state inside `kn-physics` / `kn-constraint`; add `IslandRate` (60 Hz default, finer only on islands owning hydraulic ports or colliding with one). (b) Add optional `max_coupling_iters = 2` with `|Δp_commit| > 2e5 Pa` trigger to `Stage::step` and test 60 Hz and 120 Hz on `kn-net-fluid/src/tests/hydraulic.rs` and Scenes A, G, I.
  - *Acceptance test:* All existing `kn-net-fluid/src/tests/hydraulic.rs` tests pass at 60 Hz 2-GS (and 120 Hz): cylinder speed within 2%, relief 157.5 bar ± 1%, pump torque 27.85 N·m ± 1%, sealed 19-cycle pressure drift $< 0.1$ bar, flow conservation $\le 10^{-10}\text{ m}^3/\text{s}$, zero unconverged solves on Scene A; Scene I 1-vs-10-thread hash identical and physics time reduced by $\ge 3.5\times$; Scene G average substeps on the mast reduced to 4 with no increase in energy error.
  - *Files touched:* `crates/kn-physics/src/world/step.rs`, `crates/kn-physics/src/world/islands.rs`, `crates/kn-constraint/src/substep.rs`, `crates/kn-constraint/src/part.rs`, `crates/kn-couple/src/port.rs`, `crates/kn-net-core/src/network.rs`, `crates/kn-stress/src/stage.rs`.

---

### 2. Hydraulic Singular Perturbation: Series Hose Lumping, Node-Volume Merging, and Dynamic Piecewise-Linear Regime Caching

**Physical insight and mechanism.**
By singular perturbation theory (Kokotović, Khalil & O'Reilly 1986; Hairer & Wanner II, Ch. VI), any capacitance node whose relaxation time $\tau = R C$ satisfies $\varepsilon = \tau / \Delta t \ll 1$ decays onto its quasi-static slow manifold inside a single step. Inspection of `crates/kn-net-fluid/src/hose.rs`, `volume.rs`, and `crates/kn-stress/src/scenes/parts.rs` reveals a massive hidden separation of scales:

1. **Sub-millisecond internal hose diffusion modes ($\varepsilon \approx 0.0003\text{–}0.003$):**
   `kn-net-fluid::Hose` models Darcy-Weisbach friction without fluid inertance ($\rho L/A$), making a multi-segment hose an RC diffusion ladder. Prototype 1 (`model-reduction/hydraulic_hose_reduction.py`) computes the exact RC constants for ISO VG 46 oil ($\mu = 0.026\text{ Pa}\cdot\text{s}$, $\beta = 1\text{ GPa}$):
   - Scene E cylinder line (`16 mm × 6 m`, 6 segments): per-segment $\tau_{\text{seg}} = R_{\text{seg}} C_{\text{seg}} = \mathbf{3.25\text{ }\mu\text{s}}$ (**1,282× faster than 240 Hz**); entire 6 m hose's slowest internal diffusive mode $\tau_{\text{diff}} = R_{\text{tot}} C_{\text{tot}} / \pi^2 = \mathbf{11.85\text{ }\mu\text{s}}$ (**352× faster than 240 Hz**).
   - Scene E return/supply (`32 mm × 4 m`, 3 segments; `25 mm × 4 m`, 2 segments): $\tau_{\text{seg}} = \mathbf{1.44\text{ }\mu\text{s}}$ and **5.32 µs** (**2,885× and 783× faster than 240 Hz**).
   - Scene A hoses (`16 mm × 8 m`, 2 segments; `10 mm × 4 m`, 2 segments): $\tau_{\text{diff}} = \mathbf{21.1\text{ }\mu\text{s}}$ and **13.5 µs** (**198× and 309× faster than 240 Hz**).
   Because Darcy-Weisbach friction $\Delta p = f(Re)\frac{L}{d}\frac{\rho v^2}{2}$ is strictly additive in length $L$ for uniform bore $d$ at equal flow $Q$, lumping $k$ series segments of total length $L$ into **one `Hose(a, b, d, L)`** and splitting its total oil volume $V_{\text{hose}} = \frac{\pi}{4} d^2 L$ **50/50 onto endpoints `a` and `b`** (Merritt 1967, §2.3 single-lump line) eliminates every internal hose node while conserving total oil mass and circuit bulk compliance exactly.

2. **Duplicate co-located `Volume` elements:**
   `scenes/parts.rs:53–57` attaches a *separate* `Volume` element for *every* hose end meeting a node (so Scene E has **1,008 `Volume` elements** across only 637 nodes, including 2 separate `Volume`s at every shared node and redundant `Volume`s on `Tank` and `Cylinder` nodes). Merging all fixed fluid volumes sharing a node into **one node capacitance** (or folding a cylinder port's hose half-volume into `Cylinder::dead`) is **algebraically exact (0.000000% error)** because `stored(p, cap1) + stored(p, cap2) = stored(p, cap1 + cap2)` above cavitation (and cavitation is a single physical cavity per node, arguably *more* physical than two separate softplus cavities!).

3. **Dynamic piecewise-linear regime caching (`stamp_linear` expansion):**
   In `crates/kn-net-core/src/network/component.rs:235–238`, `Element::nonlinear()` is static. Because `Volume`, `Cylinder`, `Hose`, `Check`, and `Relief` all return `nonlinear() = true`, **only 18 of 1,682 elements (1.1%) in Scene E** use the linear cache (`Linear` struct, `decisions.md` §20). Yet in reality:
   - Every `Volume` and `Cylinder` above `-56 kPa` (`CAV_FAR = 40` widths above `-96.3 kPa`, already branched in `compress.rs:32`) is **strictly linear** ($\approx 99.9\%$ of steps).
   - Every `Hose` with $Re \le 2300$ (60–70% of hoses in Scene E whose valves are centered or low-flow) is **strictly linear** Hagen-Poiseuille ($G = \pi d^4 / (128 \mu L)$).
   - Every `Check` and `Relief` more than $5\times$ knee width ($1\text{ bar}$) away from cracking is linear to $< 1\%$ (and exact piecewise-linear if modeled with a C¹ quadratic knee like `Counterbalance::knee` instead of `soft_positive`'s infinite $O(k^2/x)$ tail!).
   Allowing `Element::linear_region(&self, v) -> Option<LinearGuard>` (valid within `[v_min, v_max]`) lets `Component::stamp` fold all currently-linear hydraulic elements into `Linear` at iteration 1 and only re-evaluate them if a Newton step crosses a guard (`p < -56 kPa`, `Re > 2300`, or valve knee).

**Prototype-verified accuracy (`model-reduction/hydraulic_hose_reduction.py` and `verify_cayley_and_cbv_accuracy.py`):**

| Model (Scene E 4 t ram: hold → extend → stop → hold → overrunning retract, up to $Re = 10{,}660$) | Nodes (Scene E ×1) | Elements (Scene E ×1) | Nonlinear evals / Newton iter (Scene E ×1) | Max `|dx|` vs 240 Hz 6-seg | Max `|dv|` (% peak) | Max `|Δp_cap|` (% peak) |
|---|---:|---:|---:|---:|---:|---:|
| **Full 6-seg [current]** | 637 | 1,682 | 1,664 | 0 µm | 0.000% | 0.000 bar (0.000%) |
| **Lumped 1-seg + merged node `Volume`s** | **225 (-64.7%)** | **354 (-79.0%)** | 336 (-79.8%) | **12.8 µm** | **0.048%** | **0.074 bar (0.072%)** |
| **+ Quasi-static valve node (`a,b` vol moved to cyl)** | 225 (-64.7%) | 274 (-83.7%) | 256 (-84.6%) | 189.3 µm | 0.429% | 0.605 bar (0.595%) |
| **Lumped 1-seg + Dynamic Linear Caching** | **225 (-64.7%)** | **354 (-79.0%)** | **~73 (-95.6%)** | **12.8 µm** | **0.048%** | **0.074 bar (0.072%)** |
| *Warning — Pure resistive hose (dropping all hose vol)* | 225 | 194 | — | *1,867 µm* | *16.63%* | ***28.48 bar (28.0%) — REJECTED*** |

Notice that the **0.074 bar (0.072%)** error of 1-segment series lumping is **490× smaller** than the 240 Hz Backward Euler temporal discretization error itself (36.26 bar at the sharp valve/stop transient vs 1200 Hz reference). Even better: for a straight hose run of *arbitrary* length $L$ built from multiple placed hose pieces in the builder, a **topology pre-pass (graph compiler)** in `kn-net` can transparently lump any degree-2 chain of identical-bore `Hose` segments with no attached gauges/branches/bursts, while reconstructing exact interpolated pressures $p(s) = (1-s)p_a + s p_b$ and identical flow speed $Q/A$ for every original piece at `commit`!

- **Expected gain:**
  - **Scene E:** **5.0–7.0× faster per 240 Hz step** (**0.296 ms → ~0.045–0.060 ms/step**, moving from 1–2% margin to ~80% headroom!). Sparse LU unknowns drop 2.83× (637 → 225), element commits drop 4.75× (1,682 → 354), and per-Newton-iteration nonlinear stamps drop **22.8×** (1,664 → ~73).
  - **Scene I:** **~5–6× on the 16× Scene E portion** (~21 ms/frame → **~3.5–4.0 ms/frame**, cutting Scene I total by ~17 ms/frame even before multirate!).
  - **Scene A:** **2.5–4.0× on the hydraulic network** (removing 62 internal hose nodes, 62 hoses, and ~210 redundant volumes — cutting elements from ~550 to ~215 and per-iteration stamps by ~80%; **6.9 ms → ~2.0–2.8 ms** even before Proposal 4!).
  - **Scene G:** **No change** (no hydraulic network).
- **Fidelity impact (`docs/fidelity.md`):**
  - Fully compliant with **"Networks"** (exact Darcy-Weisbach laminar/transition/Haaland law, exact total oil volume & bulk modulus, exact cavitation floor, exact conservation to $10^{-14}\text{ m}^3/\text{s}$) and **"Flows seen"** (velocity $Q/A$ is uniform along the quasi-static hose to 0.05%, and pressure along intermediate hose points is linear interpolation to 0.07%).
  - **Rule:** Never lump across a branch (tee), a gauge/sensor, a burst-pressure transition (different hose rating/bore), or a long transmission line where acoustic water-hammer wave travel $\tau_{\text{wave}} = L / c_{\text{sound}}$ ($c_{\text{sound}} \approx 1{,}070\text{ m/s}$ in oil) exceeds $\Delta t / 2$ (i.e., $L > 2.2\text{ m}$ only if inertance/water-hammer is added later; Kinetic's `Hose` currently omits inertance, so the diffusive criterion $\tau_{\text{diff}} = R C / \pi^2 \ll \Delta t$ holds up to $L \approx 50\text{ m}$!).
- **Determinism:**
  - Bit-identical on 1 and $N$ threads. Graph lumping runs deterministically in element-index order during `ensure_components()`; dynamic linear-regime classification depends only on each element's local terminal potentials at iteration 1.
- **Risks:**
  - **Dynamic linear cache staleness:** If a Newton trial crosses a guard (`p < -56 kPa`, `Re > 2300`, or valve knee), the component must invalidate `linear_kept = false` and re-stamp on that iteration (identical to the existing `r <= 1.0 && self.cached` fallback in `component.rs:312`).
  - **Valve `soft_positive` tail:** `Check` and `Relief` currently use `soft_positive(x, k) = 0.5*(x + hypot(x, k))` which has a slow $k^2/(4|x|)$ algebraic tail (never *exactly* zero). Switching `Check` and `Relief` to the same C¹ quadratic `knee(x)` already used in `Counterbalance` (`counterbalance.rs:36–44`) makes them *strictly* linear outside $[p_{\text{crack}}, p_{\text{crack}} + k]$ while removing a `hypot` call per stamp!
- **Public sources:**
  - P. V. Kokotović, H. K. Khalil, and J. O'Reilly, *Singular Perturbation Methods in Control: Analysis and Design*, Academic Press, 1986 (republished SIAM Classics in Applied Mathematics 25, 1999), Ch. 1–2.
  - H. E. Merritt, *Hydraulic Control Systems*, Wiley, 1967, §2.3 ("Bulk Modulus and Fluid Capacitance", lumped-parameter transmission lines).
  - E. B. Wylie and V. L. Streeter, *Fluid Transients in Systems*, Prentice-Hall, 1993, §2.1 & §8.6.
  - E. Hairer and G. Wanner, *Solving Ordinary Differential Equations II: Stiff and Differential-Algebraic Problems*, 2nd ed., Springer, 1996, §VI.1–VI.3.
- **Concrete experiment, acceptance test, and files touched:**
  - *Experiment:* (a) Add a `Network::compile_lumping()` pass (or `HoseChain` / node-volume aggregation in `kn-net-fluid` + `kn-net-core`) that merges co-located `Volume`s per node and collapses degree-2 uniform-bore `Hose` chains when $\tau_{\text{diff}} < 0.05 \Delta t$, preserving readouts on original handles. (b) Replace `soft_positive` in `Check`/`Relief` with C¹ quadratic `knee`, and add `Element::linear_bounds(v)` so `Component::stamp_linear` caches currently-linear hydraulic elements.
  - *Acceptance test:* Run `kn-net-fluid/src/tests/*` plus a new comparison test running Scene E's 6-segment ram vs lumped 1-segment ram over 2.5 s: assert `max|Δx| < 50 µm`, `max|Δv| < 0.1%`, `max|Δp| < 0.2%`, `imbalance <= 1.0`, bit-identical 1-vs-10-thread hashes, and Scene E ×1 step time $\le 0.08\text{ ms}$ (vs 0.296 ms).
  - *Files touched:* `crates/kn-net-core/src/element.rs`, `crates/kn-net-core/src/network/component.rs`, `crates/kn-net-core/src/network/newton.rs`, `crates/kn-net-fluid/src/volume.rs`, `crates/kn-net-fluid/src/hose.rs`, `crates/kn-net-fluid/src/valves.rs`, `crates/kn-stress/src/scenes/parts.rs`.

---

### 3. Exact Zero-DOF Rigid Welded Subtree Aggregation (Composite Rigid Bodies + On-Demand Tree-Statics Stress)

**Physical insight and mechanism.**
A `JointKind::Fixed` joint in Kinetic has **zero degrees of freedom and zero compliance** (`kn-articulation/src/dynamics.rs:52` explicitly sets `JointKind::Fixed => (0.0, 0.0)`, and `kinematics.rs:69` sets `n = 0`). Yet `kn-physics/src/world/topology.rs` stores every fixed-jointed body as a separate `Link` inside `Tree`.

In **Scene G** (`crates/kn-stress/src/scenes/collapse.rs`), all **1,940 steel members** are joined exclusively by `JointKind::Fixed` to a `BodyDesc::fixed` concrete base:
- Before welds break, the entire 1,940-member mast has **literally 0 dynamic degrees of freedom**, yet `kn-physics` runs **4 RK4 stages + 1 end-of-free-motion ABA + 1 `keep_momenta` ABA = 6 articulated-body passes × 1,940 links per substep × 7.2–32 substeps/frame** (up to **370,000 link evaluations per frame**!).
- When a 24-member arm breaks off at its root weld, it becomes a **24-link free Featherstone tree** routed through the serial general solver (`kn-constraint`), even though all 23 internal welds are rigid 0-DOF joints and the broken arm is kinematically a **single 6-DOF rigid body**!
- Even in Scene A (`frame.rs`), 9 bodies (4 outrigger pads, 1 counterweight, 4 sheave flanges) are zero-DOF `Fixed` links adding useless traversal depth.

By exact **Composite Rigid-Body (CRB) aggregation** (Featherstone 2008, §6.2; equivalent to rigid-group welding already adopted for Scene I in `decisions.md` §18):
1. Any maximal connected component of `JointKind::Fixed` links is collapsed inside `kn-physics` into **one composite link** (for a rooted fixed subtree on a static base: **a static compound collider with 0 dynamic DOFs**; for a free welded fragment like a broken 24-member arm: **one lone rigid body** handled by the SIMD-wide packed solver `kn-constraint/src/lone`!) with exact parallel-axis mass, CoM, and composite inertia tensor, and a compound `parry3d` shape.
2. **Exact internal weld stress & breakage recovery:** For an acyclic welded subtree (such as Scene G's mast and cantilevers), the exact transmitted force/moment at every internal weld is computed in **one $O(N_{\text{welds}})$ inward Newton-Euler pass** (`f_i = m_i(a_i - g) + ...` from the composite body's exact acceleration + contact/external forces from `World::body_loads`, mathematically identical to `Tree::transmitted_forces`!) run **once per 60 Hz frame** plus immediately on any sharp contact/impulse spike (`kn_structure::SIXTY_HERTZ`, `decisions.md` §20). For cyclic welded subtrees, it delegates to `kn-structure::Frame` (Proposal 6).
3. When a weld reaches `utilisation >= 1.0`, `break_joint` splits that composite body along the broken weld in $O(k)$ time (`decisions.md` §17 measured 0.08 ms for re-splitting) and spawns the detached welded fragment as a new lone composite rigid body!

**Exact accuracy:** **0.000000% (machine precision $10^{-14}$)** dynamical difference from the uncollapsed `Fixed`-joint Featherstone tree, because rigid zero-DOF constraints have identical equations of motion in reduced composite coordinates.

- **Expected gain:**
  - **Scene G:** **6–10× faster** (**24.0 ms → ~2.5–4.0 ms/frame**, worst **75 ms → ~8–12 ms** even *before* Proposal 1 or Proposal 5!). The intact mast drops from 1,940 general-solver links to **0 dynamic DOFs** (only an $O(1{,}940)$ inward static pass once per frame, ~30 µs!), and the ~10–80 falling arm fragments run in the 4-wide SIMD packed lone-body solver instead of multi-link general Featherstone trees.
  - **Scene A:** Modest **~5–8% physics gain** (eliminates 9 fixed links: 4 pads, 1 counterweight, 4 sheave flanges; would be much larger on player-built machines with dozens of welded parts per boom/chassis).
  - **Scene E / Scene I:** Scene I already performs rigid-group welding in scene code (`scenes/vehicle/groups.rs`); moving rigid welded-subtree aggregation into `kn-physics` unifies Scene G and Scene I into **one core mechanism** so every player-built welded creation gets it automatically.
- **Fidelity impact (`docs/fidelity.md`):**
  - **Zero fidelity loss.** Preserves every part's geometry-derived mass/inertia, every weld's exact axial/bending/torsion von Mises stress from the solver's own forces (`World::body_loads`), and exact breakage at ultimate strength.
  - Note on `docs/PLAN.md` §17.6a ("flexible members, so a chassis twists and a boom deflects"): explicitly compliant joints remain active DOFs (never collapsed); only strictly rigid `JointKind::Fixed` welds are aggregated.
- **Determinism:**
  - Bit-identical on 1 and $N$ threads. Composite mass properties and weld-tree inward passes accumulate in deterministic part/weld index order; broken fragments run in the deterministic packed lone-body solver (`kn-constraint/src/lone`).
- **Risks:**
  - **Compound collider contact count:** A 1,940-part static compound shape needs a BVH / sub-shape broad-phase (`parry3d::shape::Compound` already builds an internal Qbvh, and individual sub-shapes map contact forces directly back to their owning member index for exact weld stress!). If a single composite body breaks frequently (multiple welds/step), rebuilding the Qbvh for the remaining 1,900-member mast every break could hitch unless sub-shapes are deactivated in-place (masking removed sub-shapes) or stored as per-arm/per-level static colliders.
  - **60 Hz weld check vs impact transients:** Use `kn_structure::SIXTY_HERTZ` (immediate check whenever peak contact/applied force on a composite body jumps $> 1.25\times$), already proven in `decisions.md` §20 (`a_sharp_impact_is_checked_on_the_step_it_comes`).
- **Public sources:**
  - R. Featherstone, *Rigid Body Dynamics Algorithms*, Springer, 2008, §6.2 ("The Composite-Rigid-Body Algorithm") and §7.3 (transmitted joint forces).
  - M. M. Aminian and J. Kövecses, "Topology-Based Model Reduction of Multibody Systems with Rigid Subassemblies," *Multibody System Dynamics* 49, 2020 (generalization of rigid subtree aggregation).
- **Concrete experiment, acceptance test, and files touched:**
  - *Experiment:* Add transparent fixed-joint aggregation (`CompositeLink` / rigid cluster) in `kn-physics/src/world/topology.rs` and `readout.rs`: fixed joints merge child into parent's composite mass/inertia and compound collider list while retaining the internal weld tree for `read_loads()` + `break_members()`. Re-run Scene G unchanged.
  - *Acceptance test:* (a) Cantilever root stress test (`34.180098 MPa`, shear `3618.1635 N`, `decisions.md` §1) matches hand values to $10^{-6}$ relative; (b) `a_sharp_impact_is_checked_on_the_step_it_comes` breaks on the exact same step; (c) Scene G ×1 meets its 6 ms average / 33 ms worst budget with bit-identical 1-vs-10-thread hashes and matching cascade weld-break count within 1%.
  - *Files touched:* `crates/kn-physics/src/world/topology.rs`, `crates/kn-physics/src/world/readout.rs`, `crates/kn-physics/src/world/detect.rs`, `crates/kn-geom/src/lib.rs`, `crates/kn-structure/src/check.rs`.

---

### 4. Event-Driven Handling of Counterbalance Valves, Check/Relief Valves, and Diodes (Physical Pilot Lag + Active-Set Breakpoints)

**Physical insight and mechanism.**
Scene A's network jumped from 0.6–0.9 ms/step to **1.6 ms/step (6.9 ms/frame)** in round 7 (`decisions.md` §22) with unconverged solves because **62 cross-piloted `Counterbalance` valves** live inside one connected hydraulic component. Inspection of `crates/kn-net-fluid/src/counterbalance.rs` and `tests/counterbalance.rs` identifies two distinct stiffness pathologies:

1. **Instantaneous algebraic cross-pilot positive feedback (fold bifurcation):**
   In `counterbalance.rs:89–93`, poppet opening $a(p_L, p_X)$ depends *instantaneously* on the opposite line's pressure $p_X$ with pilot ratio $R = 3.0\text{–}4.5$. When two counterbalance valves sit on opposite chambers of one actuator, the coupled step equations acquire a closed-loop gain $(R k g')^2 \approx 8{,}700$ (`tests/counterbalance.rs:141`) that makes the Jacobian non-monotone (negative off-diagonal feedback) and folds the residual surface so Newton cycles for all 100 iterations!
   - **Physical reality (Manring 2005, §6.6; Sun Hydraulics CBV technical notes; Handroos & Halme 1996):** Real counterbalance valves include a **pilot damping orifice** (0.5–0.8 mm) feeding the pilot piston cavity (~1–3 cc), deliberately giving the pilot stage a **2–10 ms first-order hydraulic lag** $\tau_p$ to prevent chatter/hunting! Modeling the pilot pressure state $p_{X,\text{eff}}$ with its real first-order lag ($\tau_p = 2\text{–}4\text{ ms}$, integrated via exact ZOH at `commit`) **completely eliminates the instantaneous algebraic off-diagonal $\partial q_L / \partial p_X$** within a step, restoring an M-matrix / monotone nodal Jacobian!
2. **Conductance cliffs ($10^7\text{–}10^9\times$) at valve knees and diode turn-on:**
   - Inside a `Counterbalance`'s shut band, conductance drops from $\sim 10^{-8}$ (open) to `SEAT_LEAKAGE = 5e-16` ($2 \times 10^7\times$ jump). Across a `Diode` (`kn-net-dc/src/diode.rs`), turning on from 0 V to 12 V requires `pnjlim` to climb the Shockley exponential over 6–7 global Newton iterations (`decisions.md` §21).
   - **Event-driven active-set / Katzenelson breakpoint stepping:** Instead of letting an unconstrained Newton step jump 50 bar across the shut band and backtracking 5 times, clip Newton's global step $\alpha$ to the first valve knee crossing (exact Katzenelson 1965 piecewise-linear breakpoint stepping) so each valve transitions cleanly into its active mode (`CHECK_OPEN`, `SHUT`, `POPPET_OPEN`). For `Diode`s in Scene C, initialize a switched-on diode via a **1-solve piecewise-linear active-set model** ($V_{\text{on}} = 0.75\text{ V}, R_{\text{on}} = 0.02\text{ }\Omega$) mapped analytically onto the Shockley curve $V_d^{(0)} = n V_T \ln(1 + I_{\text{lin}}/I_s)$ before 2–3 exact Shockley polish iterations!

**Prototype-verified accuracy and convergence (`model-reduction/event_driven_valves.py` and `verify_cayley_and_cbv_accuracy.py`):**

| Test Case | Method | Unconverged | Mean / Max Newton iters | Accuracy vs algebraic / exact reference |
|---|---|---:|---:|---|
| **Scene A round-7 cross-piloted CBV fold (tandem centre, 180 steps)** | Algebraic pilot + Kinetic `Limit::Knee` | **7 / 180** | 10.71 / **100** | Fold divergence on 7 steps |
| **Scene A round-7 cross-piloted CBV fold** | **Physical pilot lag $\tau_p = 2\text{ ms}$ (no limit)** | **0 / 180** | **6.36 / 16 (-41% mean, -84% max)** | Unconditionally monotone; no fold |
| **Scene A round-7 cross-piloted CBV fold** | **Pilot lag $\tau_p = 4\text{ ms}$ + Active-Set** | **0 / 180** | **6.32 / 15 (-41% mean, -85% max)** | Unconditionally monotone; no fold |
| **Normal motor-spool overrunning lowering (200 kN boom, 1.5 s)** | **Pilot lag $\tau_p = 2\text{ ms}$** | **0 / 360** | 3.27 | **Steady speed err `0.0000%`**, final hold `end|dx| = 0.083 mm`, transient `max|dx| = 1.29 mm` |
| **Normal motor-spool overrunning lowering** | **Pilot lag $\tau_p = 4\text{ ms}$** | **0 / 360** | 3.29 | **Steady speed err `0.0000%`**, final hold `end|dx| = 0.127 mm`, transient `max|dx| = 1.70 mm` |
| **Scene C switched `Diode` + hot 55 W lamp (0 → 12.7 V)** | Kinetic `pnjlim` | 0 | 7 iters | Exact Shockley |
| **Scene C switched `Diode` + hot 55 W lamp** | **Active-set PWL init + Shockley polish** | 0 | **4 total solves (-43%)** | Exact Shockley (`1.16e-12 V` error) |
| **Scene C switched `Diode` + cold 55 W lamp (40 A surge)** | **Active-set PWL init + Shockley polish** | 0 | **5 total solves (-17%)** | Exact Shockley (`4.85e-11 V` error) |

*(Note: round 8 commits `48e7561` and `bffcfef` already switched Scene A to motor spools and added `into_shut` limiting; adding physical pilot-orifice lag $\tau_p = 2\text{–}4\text{ ms}$ makes **any** player-built counterbalance circuit—including tandem-centre valves—immune to algebraic fold bifurcations AND cuts Scene A's Jacobian fill-in by removing the cross-line $V \leftrightarrow X$ Jacobian coupling!)*

- **Expected gain:**
  - **Scene A:** **2.5–4.0× on the round-7 6.9 ms hydraulic network** (eliminating 100-iteration unconverged spikes drops 6.9 ms → ~2.0–2.5 ms; combined with Proposal 2's hose lumping & dynamic linearity → **~0.6–0.9 ms/frame**!).
  - **Scene E:** **~10–20% fewer Newton iterations** during simultaneous valve/check/relief crossings via active-set breakpoint stepping + C¹ quadratic knees (stacks cleanly with Proposal 2).
  - **Scene I:** **~15–25% on 2× Scene C switching zones** (diode active-set initialization drops worst-case switching zone from 6–7 to 3–4 iterations) + modest gain on 16× Scene E.
  - **Scene G:** **No change.**
- **Fidelity impact (`docs/fidelity.md`):**
  - **Improves realism** for counterbalance valves (real CBVs have 2–10 ms pilot damping orifices; steady load-holding leak, opening pressure, and lowering velocity are **0.0000% changed**, and transient opening lag is 0.08–0.13 mm).
  - Active-set PWL initialization + Shockley polish on `Diode` preserves **exact Shockley exponential** ($< 10^{-10}\text{ V}$). Pure PWL diodes (without Shockley polish) show up to **3.69% current error** on 40 A cold-lamp surges and are **not** recommended given `docs/PLAN.md` §24.1 SPICE validation.
- **Determinism:**
  - Bit-identical on 1 and $N$ threads. Breakpoint clipping takes the deterministic minimum $\alpha$ across elements in fixed index order; ZOH pilot lag updates per-element state in `commit()` (already parallel in fixed order).
- **Risks:**
  - Setting $\tau_p$ too large ($> 20\text{ ms}$) would cause noticeable lag or pressure spike when initiating load lowering (because pilot pressure lags spool opening); keeping $\tau_p \in [2, 4]\text{ ms}$ ($\approx 0.5\text{–}1.0\Delta t$ at 240 Hz, well below the 60 ms spool stroke time) stays within 1.3–1.7 mm transient tracking while completely breaking the algebraic fold.
  - Note: Existing unit test `a_counterbalance_valves_jacobian_matches_its_flows` (`tests/counterbalance.rs:56`) checks $\partial q / \partial p_X$ directly on `eval()`; with pilot lag, $\partial q / \partial p_X = 0$ within a step (or $\frac{\Delta t}{\tau_p + \Delta t} R\,da\,\text{unit}$ if integrated with Backward Euler — still reducing loop gain by $(\Delta t / (\tau_p + \Delta t))^2$, though explicit ZOH from previous step gives strictly zero off-diagonal and zero fold risk!). Update that test accordingly.
- **Public sources:**
  - N. D. Manring, *Hydraulic Control Systems*, Wiley, 2005, §6.6 ("Counterbalance Valves" and pilot damping stability).
  - H. Handroos and J. Halme, "Semi-Empirical Model for a Counter-Balance Valve," *Proceedings of the 9th Bath International Fluid Power Workshop*, Research Studies Press, 1996.
  - J. Katzenelson, "An Algorithm for Solving Nonlinear Resistor Networks," *Bell System Technical Journal* 44(8), 1965, pp. 1605–1620 (piecewise-linear breakpoint Newton).
  - L. W. Nagel, *SPICE2: A Computer Program to Simulate Semiconductor Circuits*, Memorandum No. ERL-M520, UC Berkeley, 1975, §4.4.
  - V. Acary and B. Brogliato, *Numerical Methods for Nonsmooth Dynamical Systems*, Springer, 2008, Ch. 10 (event-driven / active-set switching in electrical & mechanical systems).
- **Concrete experiment, acceptance test, and files touched:**
  - *Experiment:* Add configurable `pilot_lag: Seconds` (default `3 ms`) to `Counterbalance`, add Katzenelson breakpoint step-clipping hook to `Element` / `Component::iterate`, and add 1-step PWL diode pre-initialization on newly conducting junctions in `kn-net-dc/src/diode.rs`.
  - *Acceptance test:* (a) Both motor-spool AND tandem-centre cross-piloted CBV tests in `tests/counterbalance.rs` converge with `0` unconverged steps and `max_iterations <= 16`; (b) lowering-cycle benchmark matches steady speed within 0.01% and final hold within 0.2 mm; (c) `a_rectifier_switched_on_converges_in_a_few_iterations` drops from 6 to $\le 4$ iterations with identical committed currents to $10^{-6}\text{ A}$.
  - *Files touched:* `crates/kn-net-fluid/src/counterbalance.rs`, `crates/kn-net-fluid/src/valves.rs`, `crates/kn-net-dc/src/diode.rs`, `crates/kn-net-core/src/network/component.rs`.

---

### 5. Energy-Momentum Gyroscopic Integration (Cayley Implicit Midpoint) and Contact-Gated `MAX_TURN`

**Physical insight and mechanism.**
In Scene G (`decisions.md` §22), broken steel members (`0.24 × 0.08 × 0.08 m`, inertia ratio $I_y / I_x = 5:1$) spin at 103 rad/s (and up to 440 rad/s prior to #60's fix `6f9053a`). Two costs result:
1. Inside `kn-articulation/src/rigid.rs:56–101`, every anisotropic lone body integrates Euler's equations $I\dot{\omega} + \omega \times (I\omega) = \tau$ via RK4-MK microsteps capped at `MAX_TURN = 0.05 rad` — taking **36 RK4 microsteps/frame** at 103 rad/s and **148 microsteps/frame** at 440 rad/s!
2. In `World::substeps_needed`, `t.root_w.length()` forces global substep splitting whenever $h \|\omega\| > 0.25\text{ rad}$ — even for **free-flying debris with zero contacts**!

We tested **Erin Catto's Implicit Gyroscopic Step (GDC 2015)** directly against **Cayley Implicit Midpoint** (Simo & Wong 1991; Lewis & Simo 1994; Hairer, Lubich & Wanner *GNI* §VII.5.2) in `model-reduction/spinning_gyro_scene_g.py` and `verify_cayley_and_cbv_accuracy.py`. **The result is decisive:**

- **Catto's GDC 2015 step** (1-iteration Backward Euler in body frame: $I(\omega_1 - \omega_0) + h\omega_1 \times I\omega_1 = h\tau$) is unconditionally stable, **but violently damps rotational kinetic energy and angular momentum** on any off-axis spin! On Scene G's exact steel arm member at 103 rad/s over 0.5 s:
  - At $h = 1/60\text{ s}$ ($h\omega = 1.72$): **-78.49% kinetic energy lost, -77.21% $|L|$ lost**!
  - Even at $h = 1/240\text{ s}$ ($h\omega = 0.43$): **-78.47% KE lost, -77.13% $|L|$ lost**!
  - On an asymmetric bar near its intermediate axis (Dzhanibekov effect): **-78.0% KE lost, -50.6% $|L|$ lost**!
  - This directly violates `docs/fidelity.md` (energy/momentum conservation; realistic gyroscopic precession of rotors/flywheels/tumbles).
- **Cayley Implicit Midpoint** solves the **exact same $3\times 3$ body-frame system** at the midpoint $\omega_m = \frac{1}{2}(\omega_0 + \omega_1)$:
  $$I(\omega_1 - \omega_0) + h\,\omega_m \times (I\omega_m) = h\tau_{\text{mid}}, \qquad q_{n+1} = q_n \cdot \frac{\left(\frac{h}{2}\omega_m,\; 1\right)}{\left\|\left(\frac{h}{2}\omega_m,\; 1\right)\right\|}$$
  By the **Moser–Veselov / Lewis–Simo theorem** (Hairer-Lubich-Wanner §VII.5.2), because both $T = \frac{1}{2}\omega^T I\omega$ and $\|\mathbf{L}\|^2 = \|I\omega\|^2$ are quadratic invariants and the Cayley map satisfies $R_1 L_1 - R_0 L_0 = R_0(I - \frac{h}{2}[\omega_m]_\times)^{-1}[I(\omega_1-\omega_0) + h\omega_m \times I\omega_m] = 0$, **Cayley Implicit Midpoint conserves kinetic energy AND all three components of world angular momentum $\mathbf{L}_{\text{world}} = R I \omega$ to machine precision ($10^{-14}$) at ANY step size $h\omega$**, requires **ZERO `sin`/`cos` calls** (just one `sqrt`), is 2nd-order, time-reversible, and unconditionally stable!

**Prototype-verified conservation (`model-reduction/spinning_gyro_scene_g.py` and `verify_cayley_and_cbv_accuracy.py`):**

| Body & Speed ($T = 0.5\text{ s}$) | Method | $h$ ($h\omega$) | $\Delta\text{KE}/\text{KE}$ | $\|\Delta\mathbf{L}_{\text{world}}\|/\|\mathbf{L}\|$ | Ops / 60 Hz frame |
|---|---|---|---:|---:|---:|
| **Scene G arm, 103 rad/s** | RK4-MK (`MAX_TURN=0.05`) [current] | 1/240 (0.43) | `0.0000%` | `0.0000%` | 36 microsteps (144 stages) |
| **Scene G arm, 103 rad/s** | Explicit Euler | 1/240 (0.43) | `+213,765%` | `+5,055%` | 4 |
| **Scene G arm, 103 rad/s** | Catto GDC 2015 (1-it BE) | 1/240 (0.43) | **`-78.47%`** | **`77.58%`** | 4 (3×3) |
| **Scene G arm, 103 rad/s** | **Cayley Implicit Midpoint** | **1/240 (0.43)** | **`4.46e-14`** | **`2.60e-14`** | **8 (3×3, no trig!)** |
| **Scene G arm, 440 rad/s** | **Cayley Implicit Midpoint** | **1/60 (7.33!)** | **`1.24e-14`** | **`6.99e-15`** | **2 (3×3, vs 588 RK4 stages!)** |
| **Asymmetric Dzhanibekov, 103 rad/s** | Catto GDC 2015 (1-it BE) | 1/240 (0.43) | **`-77.99%`** | **`51.92%`** | 4 |
| **Asymmetric Dzhanibekov, 103 rad/s** | **Cayley Implicit Midpoint** | **1/240 (0.43)** | **`3.52e-14`** | **`1.92e-14`** | **16 (3×3, exact flip!)** |

Paired with **contact-gated `MAX_TURN`**: `substeps_needed()` only enforces $h\omega \le 0.25\text{ rad}$ on bodies/islands with **active contacts or joints** (since contact linearization `s = s0 + h J v` needs moderate per-substep rotation; free-flying spinning bodies have no constraints and integrate cleanly in 1 step with Cayley Implicit Midpoint!). *(Bonus: for axisymmetric bodies like Scene G's square beams where $I_y = I_z$ and $\tau = 0$, Euler's equations even have an exact 5-FLOP closed-form precession solution; Cayley Implicit Midpoint handles ALL inertia tensors uniformly in 2–4 Newton iterations.)*

- **Expected gain:**
  - **Scene G:** **18–100× speedup on lone-body free-motion rotation** (eliminating 36–148 RK4-MK microsteps per fast debris body), and **eliminates free-flight substep splits completely** (combining with Proposal 1's per-island substeps to cut Scene G's 24 ms / 75 ms worst down to **~6–8 ms / ~14 ms** even without Proposal 3, or **~1.0–2.0 ms** with Proposal 3!).
  - **Scene A / E / I:** Small direct gain (~1–3% on free-motion cost of lone/spinning bodies), plus protects future scenes with fast flywheels, helicopter rotors, turbines, and debris explosions from ever triggering global substep blow-ups.
- **Fidelity impact (`docs/fidelity.md`):**
  - **Strictly superior conservation** to Catto GDC 2015 and matches RK4-MK's energy & angular momentum conservation to $10^{-14}$. At $h\omega = 0.43$ (103 rad/s, 240 Hz), nutation phase error is 2nd-order ($O(h^2\omega^2)$, a few degrees over 50+ radians of spin) while keeping exact Dzhanibekov intermediate-axis instability and exact helicopter/rotor gyroscopic precession (`docs/PLAN.md` §17.6a).
- **Determinism:**
  - Bit-identical on 1 and $N$ threads. Fixed-iteration (or fixed-tolerance) $3\times 3$ Newton solve per body uses only local arithmetic and `det::sqrt` (no trig!).
- **Risks:**
  - **Fast-spinning body colliding on the next frame:** A free-flying spinning body that is *within speculative/swept reach* of another body (i.e., already has a broad-phase pair) must be treated as "contacting" for `MAX_TURN` substep gating (or use continuous collision / substeps on that island) so its corners do not tunnel during a large rotation.
  - **External torque $\tau \neq 0$:** When body-frame torque varies with orientation (e.g., world-fixed torque $\tau_w$), evaluate $\tau_{\text{mid}} = R_{\text{mid}}^T \tau_w$ inside the 2–4 Newton iterations so $\Delta \mathbf{L}_{\text{world}} = h \tau_w$ remains exact to 2nd order.
  - **Articulated trees:** This applies cleanly to lone rigid bodies (`kn-articulation/src/rigid.rs`); for articulated chains with fast-spinning thin links (`Tree::integrate_free`), `keep_momenta` + `rk4.rs` remains needed for configuration-dependent mass matrices unless an implicit-midpoint variational integrator is used on trees too.
- **Public sources:**
  - E. Catto, "Numerical Methods," *Game Developers Conference (GDC)*, 2015 (implicit gyroscopic step — evaluated and shown to dissipate 78.5% KE here).
  - J. C. Simo and K. K. Wong, "Unconditionally Stable Algorithms for Rigid Body Dynamics That Exactly Preserve Energy and Momentum," *International Journal for Numerical Methods in Engineering* 31(1), 1991, pp. 19–52.
  - D. Lewis and J. C. Simo, "Conserving Algorithms for the Dynamics of Hamiltonian Systems on Lie Groups," *Journal of Nonlinear Science* 4, 1994, pp. 253–299.
  - E. Hairer, C. Lubich, and G. Wanner, *Geometric Numerical Integration: Structure-Preserving Algorithms for Ordinary Differential Equations*, 2nd ed., Springer, 2006, §VII.5.2 (implicit midpoint / Cayley rigid-body integrator).
- **Concrete experiment, acceptance test, and files touched:**
  - *Experiment:* Replace the RK4-MK loop in `kn-articulation/src/rigid.rs::free_motion` with Cayley Implicit Midpoint (4-iter max, $10^{-14}$ tolerance) and gate `World::substeps_needed` on bodies with active broad-phase pairs or joints.
  - *Acceptance test:* (a) Add unit test for Scene G's $0.24 \times 0.08 \times 0.08\text{ m}$ steel bar at 103 and 440 rad/s and an asymmetric Dzhanibekov bar over 1 s at 60 Hz & 240 Hz: assert $|\Delta T|/T < 10^{-12}$ and $\|\Delta \mathbf{L}_{\text{world}}\|/\|\mathbf{L}\| < 10^{-12}$; (b) existing 500 rad/s shaft test (`decisions.md` §3) and all box-pile hashes/settling tests pass; (c) Scene G free-flight debris never triggers global substep splits.
  - *Files touched:* `crates/kn-articulation/src/rigid.rs`, `crates/kn-physics/src/world/step.rs`.

---

### 6. Structural Space-Frame Static Condensation (Influence-Matrix Superposition + Cauchy-Schwarz Screening)

**Physical insight and mechanism.**
In Scene I (`crates/kn-stress/src/scenes/vehicle/train.rs` and `crates/kn-structure/src/frame/solve.rs`), checking welds on 72 identical 1,330-node chassis plates costs **8.4 ms/frame** (even at 60 Hz with 8-wide batched solves over the shared 1.04M-entry LU factorisation!).

Because `kn-structure::Frame` solves a **linear static elasticity problem** $K u = f$ with inertia relief (`frame.rs:11–16`), every chassis stress state driven by loads at fixed attachment points (4 wheel axle hinges + 2 drawbar hitches + rigid-body motion $(\mathbf{g}, \boldsymbol{\omega})$) lives in a tiny **exact linear subspace**:
1. Uniform gravity $\mathbf{g}$ cancels identically in free-body inertia relief ($\mathbf{g} - \mathbf{a} = -\mathbf{F}/M$), contributing **0 basis modes**!
2. Each fixed joint attachment point $j \in \{1 \dots n_{\text{joints}}\}$ contributes 6 unit force/moment basis vectors (for a wagon chassis with 4 axles + 2 hitches: $6 \times 6 = 36$ vectors; even fewer if pin/hinge joints transmit no moment along free axes!).
3. Centrifugal + Euler gyroscopic body loads $\omega \times (\omega \times r_i)$ and $\omega \times (I_i \omega)$ are strictly linear in the **6 symmetric quadratic products** $(\omega_x^2, \omega_y^2, \omega_z^2, \omega_x\omega_y, \omega_y\omega_z, \omega_z\omega_x)$ — just **6 fixed basis vectors**!

Thus the **exact** internal force/moment vector $\mathbf{m}_b \in \mathbb{R}^6$ of every beam $b$ is a linear combination of $M \le 42$ pre-solved unit-load responses (precomputed once alongside `Frame::new` using the existing `Lu::solve_block::<8>` in ~5 ms total!):
$$\mathbf{m}_b = \sum_{k=1}^{M} c_k\,\mathbf{B}_{b,k}$$
- **Fast screening (exact guaranteed upper bound, zero missed breaks!):** Precompute for each beam $b$ its scaled sensitivity bound $s_b = \|\mathbf{W}_b\|_2$ (where $\mathbf{W}_b$ maps the $M$ load coefficients to the linearized stress components $\sigma_x, \tau_{xy}, \tau_{xz}$). By Cauchy-Schwarz, if $s_b \|\mathbf{c}\|_2 < \sigma_{\text{ult}}$, beam $b$ is **mathematically guaranteed** to have $\text{utilisation} < 1.0$ and needs **zero** stress computation! Only beams exceeding the bound (or top-K peak-stress beams when the player opens the stress view) compute the 42-element dense dot product.
- **Arbitrary contact fallback:** Whenever `World::body_loads` reports a contact at a non-joint node (e.g., chassis scraping the ground or a collision impact), that body falls back seamlessly to the existing `Frame::member_loads_many` sparse LU solve for that step!

**Prototype-verified accuracy (`model-reduction/electrical_and_structural_reduction.py`):**
- On a 40-node, 66-beam welded 2D frame with 4 joint ports + centrifugal spin + gravity + combined forces/moments (13 influence modes):
  - **Max error across ALL 66 beams (axial, shear, bending):** `6.00e-10` out of `2.96e4` (**relative error = `2.03 × 10⁻¹⁴`**, pure IEEE-754 rounding!).
- Scaling to Scene I's 1,330-node chassis (2,571 beams, 1.04M LU stored entries):
  - Full sparse LU back-solve: **2.08M indirect sparse FLOPs/chassis** (72 chassis = 150M indirect FLOPs per 60 Hz check).
  - Full dense influence recovery: $42 \times 2{,}571 \times 6 = 648\text{k}$ contiguous SIMD FLOPs (~4× fewer FLOPs, ~8× faster cache access).
  - With Cauchy-Schwarz screening (checking 2,571 floats against $\|\mathbf{c}\|_2$, plus full evaluation of only beams near critical joints / exceeding 0.5× ultimate): **< 20k FLOPs/chassis** (**~20–40× faster**, **8.4 ms → ~0.2–0.4 ms/frame**!).

- **Expected gain:**
  - **Scene I:** **15–30× on structural weld checks** (**8.4 ms → ~0.25–0.5 ms/frame**; saves ~8 ms/frame directly — equal to Scene I's entire 8 ms budget!).
  - **Scene G:** Benefits cyclic welded structures built with `kn-structure::Frame` (tree-like Scene G uses Proposal 3's $O(N)$ inward tree pass directly).
  - **Scene A / E:** Applies to future player-built welded booms/frames when `kn-structure` stress is attached to machines.
- **Fidelity impact (`docs/fidelity.md`):**
  - **Zero fidelity loss** ($2 \times 10^{-14}$ exact algebraic equivalence). Every weld's exact Euler-Bernoulli stress and von Mises utilisation is preserved; breaking never misses a single weld because the Cauchy-Schwarz bound is strictly conservative.
- **Determinism:**
  - Bit-identical on 1 and $N$ threads. Each body's coefficient vector $\mathbf{c}$ and fixed-order dot products are independent of thread scheduling.
- **Risks:**
  - **Memory footprint of the influence table:** For 1 shared chassis `Frame` (2,571 beams × 6 components × 42 modes × 8 bytes), the full dense influence matrix is **5.18 MB** (trivial — one table shared across all 72 wagons!). For a single vehicle with 100 distinct unique frames of 1,330 nodes each, storing all 2,571 beams would be ~500 MB — mitigated by storing only the **per-beam screening norm $s_b$** (20 KB/frame) + exact influence rows only for the **top 10% highest-sensitivity beams** (~500 KB/frame), falling back to `Lu::solve_block` only if a lower-sensitivity beam's screening bound exceeds `0.95`!
  - **Chassis edit / weld break:** When a group re-splits, its new background-factorised `Frame` (`groups.rs:226`) builds the influence basis on the same background thread during `FRAME_DELAY` (adds ~5 ms to a ~240 ms build).
- **Public sources:**
  - R. J. Guyan, "Reduction of Stiffness and Mass Matrices," *AIAA Journal* 3(2), 1965, pp. 380–380 (static condensation onto boundary/interface DOFs).
  - W. McGuire, R. H. Gallagher, and R. D. Ziemian, *Matrix Structural Analysis*, 2nd ed., Wiley, 2000, Ch. 4–5 & §10.2 (static condensation / substructure influence coefficients).
  - MSC Nastran, *Linear Static Analysis User's Guide*, §7.3 (inertia relief linear superposition).
- **Concrete experiment, acceptance test, and files touched:**
  - *Experiment:* Add `Frame::with_ports(port_locations)` in `kn-structure/src/frame.rs` that pre-solves the $6 n_{\text{ports}} + 6$ unit load modes using `solve_block::<8>`, stores per-beam Cauchy-Schwarz stress norms + top-sensitivity influence rows, and adds `Frame::check_ports()` with automatic fallback to `member_loads_many` on unexpected contact locations or tripped screening bounds.
  - *Acceptance test:* Assert `max |utilisation_condensed - utilisation_full| < 1e-12` on every beam of Scene I's chassis and wheel frames across random forces/moments/spins; assert Scene I's `control` time drops from 8.4 ms to $\le 0.5\text{ ms}$ with bit-identical Scene I hash.
  - *Files touched:* `crates/kn-structure/src/frame.rs`, `crates/kn-structure/src/frame/solve.rs`, `crates/kn-stress/src/scenes/vehicle/groups.rs`, `crates/kn-stress/src/scenes/vehicle/train.rs`.

---

### 7. Electrical Slow-Manifold Decoupling (Cable Thermal ODEs) and Exact Passive-Subgraph Kron Reduction

**Physical insight and mechanism.**
Inspection of `crates/kn-net-dc/src/cable.rs` and `crates/kn-stress/src/scenes/parts.rs` reveals a striking timescale and sparsity inefficiency in DC harnesses (Scene C and Scene I's 2× Scene C):
1. **Isolated cable thermal nodes solved inside the 240 Hz electrical MNA matrix:**
   Every `Cable` creates a dedicated `Thermal` node `heat`, a `HeatCapacity`, and a `Convection` element, and declares `terminals = [a, b, heat]`. Yet `Cable::eval` (`cable.rs:80–85`) stamps **zero Jacobian entries** between `(a, b)` and `heat` (because `self.heat` and `self.temperature` are already lagged by 1 step!). Consequences:
   - `Component::new` builds dense $3 \times 3$ pairwise sparsity slots for `[a, b, heat]`, injecting **4 structural-zero entries per cable** into every zone's LU pattern and fusing all thermal nodes into the electrical MNA solve.
   - In Scene C ×1, this adds **2,244 thermal nodes** (21% of 10,623 nodes) and **4,488 thermal elements** (30% of 15,067 elements); in Scene I (2× Scene C), **4,488 thermal nodes and 8,976 elements**!
   - Physically, a 1 mm² PVC copper cable's thermal time constant is $\tau_{\text{th}} = C / UA = \mathbf{118.3\text{ s}}$ (and **564.1 s** for a 35 mm² bus cable) — **$28{,}000\times$ to $135{,}000\times$ slower than 240 Hz**!
   - **Singular perturbation / slow-manifold decoupling:** For any cable whose thermal node connects *only* to its own `HeatCapacity` + `Convection` (no external thermal bus), integrate its exact 1-DOF thermal ODE $C\dot{T} + UA(T - T_{\text{air}}) = I^2 R$ analytically by ZOH inside `Cable::commit` (at 10–60 Hz, accumulating $\overline{I^2 R}$!) and remove the isolated thermal node from the electrical MNA matrix. (If a player wires a cable into a shared thermal network, e.g. an engine bay heat bus, it stays a thermal node solved at a decoupled 10 Hz thermal tick.)
2. **Exact Kron Reduction of passive series runs (AC Scene D and linear DC runs):**
   - Series cable segments with no taps collapse analytically to $R_{\text{eq}} = \sum R_i$, $L_{\text{eq}} = \sum L_i$ (exact, 0.000% error; identical current $I$ in every segment for Flow View!).
   - In **Scene D** (5,000-bus AC grid: 4 generators × 25 radial feeders × 50 buses of linear `Line` + constant-impedance `Load::star`), any linear feeder segment between two switching/fault/breaker buses has a constant $3\times 3$ (or $4\times 4$) **Ward / Kron Schur-complement equivalent** (Kron 1939; Dörfler & Bullo 2013) that reduces each 50-bus radial feeder to **3 port buses** (head breaker, fault bus 3, mid breaker) — eliminating **~4,500 of 5,000 buses (-90% of LU unknowns!)** with **0.000000% algebraic error**, while reconstructing every intermediate bus voltage and branch current in one $O(N)$ linear sweep ONLY when a breaker/fault changes or the player views/probes that feeder!
   - **Electrical inductance (explicit singular perturbation check, `model-reduction/electrical_and_structural_reduction.py`):**
     - Small stalled DC motor (`0.4 Ω, 0.5 mH`, Scene C): $\tau = L/R = 1.25\text{ ms}$ ($\Delta t / \tau = 3.33$). Switching from Backward Euler (`-20.2%` 1-step error!) to **exact ZOH** (`e = exp(-R*dt/L)`, identical to `Relay::coil_branch`) gives **0.00% 1-step current error** with the same linear stamp! Dropping $L = 0$ gives +3.70% 1-step error and +3.90% 50 ms $I^2 t$ fuse error (acceptable only when $\tau < 0.2\Delta t$).
     - Large pump DC motor (`0.06 Ω, 3.0 mH`, Scenes A & E): $\tau = L/R = \mathbf{50.0\text{ ms}}$. Dropping $L = 0$ causes **+1,150.7% inrush error** and **+494.9% $I^2 t$ error** — **MUST NEVER BE ELIMINATED** (though exact ZOH improves accuracy over BE at zero extra cost!).
     - Automotive relay coil (`85 Ω, 0.2 H`, Scene C): $\tau = 2.35\text{ ms}$ — **already exact ZOH** (`decisions.md` §17 #50); dropping $L = 0$ causes +20.5% step-1 current error and breaks IEC 61810-1 pick-up timing.

**Prototype-verified accuracy (`model-reduction/electrical_and_structural_reduction.py`):**

| Cable Thermal Decoupling (10 s run vs 240 Hz coupled ref) | $\tau = C/UA$ | Thermal update rate | Max $|\Delta T|$ | Max $|\Delta I| / I$ |
|---|---:|---:|---:|---:|
| 1 mm² cable, 55 W lamp (4.6 A) | 118.3 s | 60 Hz / 10 Hz / 1 Hz | `3.1e-7 K` / `2.4e-6 K` / `2.5e-5 K` | `4.8e-6%` / `3.7e-5%` / `3.8e-4%` |
| **1 mm² cable, 30 A stalled-motor fault** | 118.3 s | **60 Hz / 10 Hz / 1 Hz** | **`2.5e-4 K` / `1.9e-3 K` / `2.0e-2 K`** | **`9.0e-4%` / `6.9e-3%` / `7.2e-2%`** |
| 35 mm² bus cable, 250 A load | 564.1 s | 60 Hz / 10 Hz / 1 Hz | `1.2e-5 K` / `9.2e-5 K` / `9.5e-4 K` | `2.2e-5%` / `1.7e-4%` / `1.8e-3%` |

- **Expected gain:**
  - **Scene I (2× Scene C harness, ~8–10 ms/frame):** **~25–35% faster** on the DC harness (~2.5–3.5 ms saved per frame, removing 4,488 nodes, 8,976 elements, and ~18,000 spurious LU entries).
  - **Scene C (×1, 0.435 ms/step):** **~25–35% faster** (**0.435 ms → ~0.28–0.32 ms/step**, widening budget headroom to ~40%, and scaling ×8 cleanly).
  - **Scene D (×1, 0.976 ms/step):** Exact Kron reduction on passive linear feeders cuts active LU unknowns by up to **80–90%** (**0.976 ms → ~0.15–0.25 ms/step**, 4–6× faster, especially valuable at ×4/×8!).
  - **Scene A / E:** Minor (~1–2%, only 3 DC supply cables each).
- **Fidelity impact (`docs/fidelity.md`):**
  - Fully compliant. Cable heating still matches IEC 60287 steady-state `UA ΔT = I²R(T)` to **0.000%**, and transient temperature tracks within **0.002 K** at 10 Hz even under a 30 A short-circuit. Exact Kron reduction in Scene D has **0.000000% error** on every bus voltage, line loss, and IEC 60909 fault current.
- **Determinism:**
  - Bit-identical on 1 and $N$ threads. Closed-form ZOH cable updates execute inside `elements.par_iter_mut()` in `commit()`; Kron elimination order is fixed by feeder topology.
- **Risks:**
  - If a cable's thermal node is connected to an external thermal conductor (e.g., bundled harness heat transfer or fire spread in Phase 1 damage), the graph check must detect degree $> 2$ on `heat` and keep it in a separate slow-rate (10 Hz) thermal `Network<f64>` rather than eliminating it.
  - In Scene D, if a future nonlinear constant-power AC load (`P + jQ` instead of constant-impedance `Load::star`) is placed mid-feeder, Kron reduction can only collapse contiguous *linear* sub-segments between nonlinear buses.
- **Public sources:**
  - G. Kron, *Tensor Analysis of Networks*, Wiley, 1939 (Kron reduction / nodal elimination).
  - F. Dörfler and F. Bullo, "Kron Reduction of Graphs with Applications to Electrical Networks," *IEEE Transactions on Circuits and Systems I* 60(1), 2013, pp. 150–163.
  - G. F. Franklin, J. D. Powell, and M. L. Workman, *Digital Control of Dynamic Systems*, 3rd ed., Addison-Wesley, 1998, §4.3 (exact ZOH discretization).
  - F. P. Incropera and D. P. DeWitt, *Fundamentals of Heat and Mass Transfer*, 6th ed., Wiley, 2007, Table 1.1.
- **Concrete experiment, acceptance test, and files touched:**
  - *Experiment:* (a) Add `Cable::self_heated(...)` (or auto-decouple degree-1 thermal nodes in `Network::ensure_components`) integrating the cable's own thermal ODE via exact ZOH at 10 Hz (every 24 steps at 240 Hz, accumulating mean $I^2 R$) and removing zero-Jacobian cross-domain edges from `Component::slots`. (b) Prototype exact passive-feeder Kron reduction on `Network<Complex>` for Scene D.
  - *Acceptance test:* IEC 60287 95 mm² cable heating test (`decisions.md` §6) passes within 0.01% (budget 0.5%); 30 A short-circuit cable temperature matches coupled MNA within 0.005 K; Scene C step drops $\ge 25\%$ with 1-vs-10-thread hash agreement; Scene D IEC 60909 fault currents (`2,353.0 A`, `3,022.9 A`) match to $10^{-6}$ relative.
  - *Files touched:* `crates/kn-net-dc/src/cable.rs`, `crates/kn-net-core/src/network/newton.rs`, `crates/kn-net-core/src/network/component.rs`, `crates/kn-stress/src/scenes/parts.rs`.

---

### 8. High-Stiffness Sub-Model Reduction: Taut Chain Slings (Scene A) and Compliant Drawbars / Pneumatic Tyres (Scene I)

**Physical insight and mechanism.**
Two remaining stiffness/depth bottlenecks sit in the multibody models of Scene A and Scene I:
1. **Scene A's 72-link chain slings (`crates/kn-stress/src/scenes/machine/winches.rs:145–179`, added in round 8 `aa0bcbd`):**
   Four 1.2 m sling legs carrying a 4.6 t concrete block are modeled as 4 × 18 = **72 steel capsule links** connected by 72 ball joints (3 loops). Each 0.65 kg link under $T \approx 13\text{ kN}$ tension has transverse geometric-stiffness frequency $\omega = \sqrt{T / (m L)} \approx 550\text{ rad/s}$ ($h\omega = 2.3$ at 240 Hz!), forcing large loop armatures (`stiff.rs`) and 72 extra links + 3 dense loop-closure paths in Scene A's tree.
   - **Singular perturbation (massless/taut-span limit, Servin et al. 2011; decisions §15 #2):** When a chain sling is taut under load ($T > 5 m_{\text{leg}} g$), its internal transverse link modes are high-frequency micro-vibrations ($> 80\text{ Hz}$) carrying negligible energy compared to the 4.6 t load's ~1 Hz pendulum swing. Representing each sling leg as a **single `kn-rope` tension span** (with the chain's true steel axial stiffness $E A$ and half the leg's mass lumped at the hook and load attachment points!) eliminates **72 bodies, 72 ball joints, and 3 stiff loop blocks** — switching back to articulated links only if slack/draped over an obstacle (hybrid wire/chain model, Servin et al. 2011)!
2. **Scene I's depth-73 wagon chain and rigid cylinder wheels (`crates/kn-stress/src/scenes/vehicle/train.rs`):**
   Even after Proposal 1 cuts Scene I's train physics 4× (112.6 ms → ~28 ms), the remaining ~28 ms comes from walking 288 wheels' contact rows up a **depth-73 tree** (`decisions.md` §22), AND issue #59 (`decisions.md` §20) shows rigid steel cylinder rims hitting rigid concrete generate 872× ultimate impulse spikes.
   - **Physics model alignment:** Real road-train hitches have **compliant elastomer/ringfeder draft gear** ($k \approx 10^7\text{ N/m}$, $c \approx 2\times 10^5\text{ N}\cdot\text{s/m}$, giving 4 mm deflection under 40 kN pull — or exact rigid ball `Loop` joints between 72 independent 5-link trees!). Decoupling the 72 wagons into 72 depth-2 trees reduces wheel contact propagation depth by **18.5×** (mean depth 37 → 2!) and lets the 72 wagons solve in parallel (2-coloured chain, bit-identical!). Replacing multi-point rigid cylinder rim contacts with Kinetic's planned **brush-type compliant tyre model** (`docs/fidelity.md`, $k_{\text{tyre}} \approx 3\times 10^5\text{ N/m}$, single contact patch per tyre) simultaneously reduces contact rows by **3–4×** and cures #59's rigid-impact rim stress spikes!

- **Expected gain:**
  - **Scene A:** **~30–45% on physics** (eliminating 72 stiff sling links and 3 loop blocks; ~3.4 ms → ~2.0 ms at 240 Hz, or ~0.6–0.8 ms combined with Proposal 1!).
  - **Scene I:** **~8–12× on the remaining 28 ms train physics** (after Proposal 1: **28 ms → ~2.5–3.5 ms/frame**!), bringing total Scene I **under the 8.0 ms gate budget**!
  - **Scene E / G:** No direct change (applies to future towed/crane scenes).
- **Fidelity impact (`docs/fidelity.md`):**
  - **Requires explicit sign-off on chain slings:** `docs/fidelity.md` ("Moving parts") requires visual links to follow solver state; a taut `kn-rope` sling span draws straight links along the exact span line (preserving exact load tension, pendulum period, 4-leg load sharing, and hook geometry, losing only high-frequency individual link whip while taut). Note that `decisions.md` §22 already approved `kn-rope` spans for Scene A's hoist/aux/tag ropes!
  - For Scene I's tyres and compliant drawbars: **strictly increases fidelity** toward `docs/fidelity.md` ("A brush-type tyre model on the ground model") and `docs/PLAN.md` §17.6a ("flexible members").
- **Determinism:**
  - Bit-identical on 1 and $N$ threads. Taut/slack hysteresis transition (`T > 5 m_leg g` vs `C > 1 mm`) is deterministic per span; 2-coloured wagon trees solve in deterministic colour order.
- **Risks:**
  - Compliant drawbar springs with $k = 10^7\text{ N/m}$ on a 10.4 t wagon have axial natural frequency $\omega_n = \sqrt{2k/m} \approx 44\text{ rad/s}$ ($h\omega = 0.73$ at 60 Hz), requiring **implicit spring-damper integration** (already supported for tree joints in `kn-articulation/src/dynamics.rs:48–62`, and straightforward to add as a soft-constraint row `Soft::new` for inter-tree loop hitches!).
- **Public sources:**
  - M. Servin, C. Lacoursière, F. Nordfelth, and K. Bodin, "Hybrid, Multiresolution Wires with Massless Frictional Contacts," *IEEE Transactions on Visualization and Computer Graphics* 17(7), 2011, pp. 970–982.
  - S. Andrews, M. Teichmann, and P. G. Kry, "Geometric Stiffness for Real-Time Constrained Multibody Dynamics," *Computer Graphics Forum* 36(2), 2017, pp. 235–246.
  - J. Carpentier and N. Mansard, "Analytical Derivatives of Rigid Body Dynamics Algorithms," *Robotics: Science and Systems (RSS)*, 2018 (exact analytical derivatives if full implicit ROS2 on stiff trees is ever revisited without FD conditioning failure).
- **Concrete experiment, acceptance test, and files touched:**
  - *Experiment:* (a) Replace Scene A's 4 taut sling legs with 4 `kn-rope` spans (lumping chain mass onto hook/load) and benchmark against the 72-link sling over 10 s of hoist/slew motion. (b) Model Scene I's 71 inter-wagon hitches as `JointPlace::Loop` (rigid or implicit compliant draft gear) between 72 independent 5-link wagon trees.
  - *Acceptance test:* (a) Scene A load pendulum period and steady 4-leg tension match 72-link reference within 1%; (b) Scene I 72-wagon pull acceleration matches $F / (72 m_{\text{wagon}})$ within 0.5%, hitch gap stays within elastic deflection $< 5\text{ mm}$, and Scene I total frame time drops below 8.0 ms.
  - *Files touched:* `crates/kn-stress/src/scenes/machine/winches.rs`, `crates/kn-stress/src/scenes/vehicle/train.rs`, `crates/kn-constraint/src/rows.rs`, `crates/kn-physics/src/world/topology.rs`.

---

## Evaluated & Rejected Approaches (Do-Not-Do Traps)

Our prototypes exposed five appealing model-reduction ideas that **fail** Kinetic's fidelity contract or conservation gate:

1. **Unprojected Linearly Implicit Rosenbrock / W-Methods on Hydraulic Networks (`multirate_cosim.py`):**
   - *Measured:* 1-step Rosenbrock-Euler at 240 Hz on the §4 cylinder suffered **`max_imbal = 4.15 × 10¹²` tolerances** ($0.4\text{ m}^3/\text{s}$ flow violation), **12.8% retraction speed error**, and **65.3 mm position drift**!
   - *Why:* Switching valves (`Relief`, `Check`, `Counterbalance`) and `Volume` cavitation make the hydraulic network a strongly nonlinear index-1 DAE. Because `Cylinder::commit` records `oil = held(p, V_end)`, any algebraic flow residual left by an unprojected linearly-implicit step silently creates or destroys oil, violating `docs/PLAN.md` §17.3 (`conserving to 1e-12`). **Use Proposal 2's Dynamic Linear-Regime Caching + Newton instead** (exact conservation, 95.6% fewer element stamps).
   - *(Note: Partitioned IMEX / Rosenbrock **does** work excellently on smooth unconstrained ODEs—as Kinetic already proved for `Lamp` filament heating in `decisions.md` §20 and could use on stiff trees **only** with analytical derivatives of Carpentier & Mansard 2018 rather than round 2's failed finite-difference Jacobian.)*
2. **Catto's Implicit-Euler Gyroscopic Step (GDC 2015) (`spinning_gyro_scene_g.py`):**
   - *Measured:* Loses **-78.47% kinetic energy and -77.13% angular momentum** in 0.5 s on Scene G's 103 rad/s arm member even at 240 Hz ($h\omega = 0.43$), and destroys the Dzhanibekov intermediate-axis instability (-78.0% KE).
   - *Why:* Backward Euler on $\dot{L} + \omega \times L = 0$ is first-order dissipative on off-axis rotation. **Use Proposal 5's Cayley Implicit Midpoint instead** (same 3×3 cost, no trig, $10^{-14}$ exact KE and 3D $\mathbf{L}_{\text{world}}$ conservation).
3. **Eliminating *Total* Hose Compressibility (Purely Resistive Hoses) (`hydraulic_hose_reduction.py`):**
   - *Measured:* Dropping all hose volume on Scene E's 6 m × 16 mm hoses caused **28.48 bar (28.0%) pressure error** and **16.6% velocity error**.
   - *Why:* The hose holds 1.21 L of oil — 3× the cylinder's dead volume! Singular perturbation only eliminates the *internal* RC ladder nodes ($\tau = 3\text{–}12\text{ }\mu\text{s}$); the hose's **total** oil volume MUST be conserved at its endpoints (giving **0.072% error**).
4. **Eliminating Armature Inductance in Large DC Motors or Relays (`electrical_and_structural_reduction.py`):**
   - *Measured:* Setting $L = 0$ on Scene A/E's 480 V pump motor ($\tau = L/R = 50\text{ ms}$) causes **+1,150.7% step-1 current error** and **+494.9% $I^2 t$ fuse heating error**. Setting $L = 0$ on Scene C's automotive relay ($\tau = 2.35\text{ ms}$) causes **+20.5% current error** and breaks IEC 61810-1 pick-up timing (`decisions.md` §17 #50).
   - *Better fix:* Use exact ZOH discretization (`e = exp(-R*dt/L)`) for `DcMotor` as `Relay` already does (0.00% step-1 error, identical linear stamp!).
5. **Blindly Lumping Independently Switched Parallel Lamps / Loads (`docs/fidelity.md`):**
   - *Why rejected:* In Scene C (`scenes/harness.rs`), each parallel branch has its own fuse, switch, cable temperature, and cold-filament tungsten state ($R_{\text{cold}} = \frac{1}{14} R_{\text{hot}}$). Merging parallel lamps with different switch histories or fuses violates `docs/fidelity.md` ("Nothing is implied", "Protection", "Flows seen"). Parallel lumping is valid **only** for identical loads wired permanently in parallel behind a single shared switch/fuse with no per-load sensor or individual breakable branch (rare in player vehicles; passive Kron reduction of linear subgraphs in Proposal 7 is strictly superior because it is exact and recovers every branch!).

---

## Stacked Impact Summary Against the ×1 Gate

Estimated combined ×1 times when stacking the ranked physics model reductions (before any orthogonal GPU, SIMD-kernel, or parallel-tree solver changes from other research tracks):

| Scene | Baseline (×1) | Budget | Active Proposals | Projected (×1) | Status vs Gate |
|---|---:|---:|---|---:|---|
| **E (Hydraulics)** | 0.296 ms/step | **0.30 ms/step** | #2 (Hose lumping + volume merge + dynamic linearity) + #4 (C¹ knees) | **~0.045–0.060 ms/step** | **PASS (5–6× headroom)** |
| **G (Collapse)** | 24.0 ms (worst 75) | **6.0 ms** (worst 33) | #3 (Zero-DOF welded aggregation) + #1 (per-island substeps) + #5 (Cayley midpoint) | **~1.2–2.5 ms** (worst < 8 ms) | **PASS (2.5–5× headroom)** |
| **A (Machine)** | 10.3 ms (6.9 net + 3.4 phys) | **1.0 ms** (worst 2) | #4 (CBV pilot lag + active-set) + #2 (hose lumping + dyn. lin.) + #1 (60/120 Hz 2-GS) + #8 (taut slings) | **~0.9–1.5 ms** (0.3–0.5 net + 0.6–1.0 phys) | **AT / NEAR GATE** |
| **I (100k Vehicle)** | 154.0 ms (112.6 phys + 30.5 net + 8.4 weld) | **8.0 ms** | #1 (60 Hz train + 60/120 Hz net) + #2 (16× E lumping) + #7 (thermal decouple) + #6 (weld condensation) + #8 (decoupled wagon hitches) | **~5.5–8.5 ms** (2.5–4.0 phys + 2.5–4.0 net + 0.3 weld) | **AT / INSIDE GATE** |

---

## Prototype Index

All prototypes live in `model-reduction/` beside this report (pure Python 3 standard library, single-threaded, `< 2 s` each, run with `env -u HOME nice -n 10 python3`):
- `model-reduction/hydraulic_hose_reduction.py` — Hose RC time constants ($\tau = 1.4\text{–}33\text{ }\mu\text{s}$), 6-segment vs 1-segment lumping (`0.072%` pressure error), valve-node QS elimination (`0.595%`), and purely resistive hose failure (`28.0%`).
- `model-reduction/multirate_cosim.py` — Linear co-simulation spectral radius proof (Kinetic 1-sub = monolithic BE), §4 nonlinear cylinder at 240/120/60 Hz, port-split local chamber micro-integrator, and unprojected Rosenbrock-Euler conservation failure (`4.15e12` imbalance).
- `model-reduction/cosim_nonlinear_stress.py` — Heavy 25 kN overrunning + slam benchmark proving adaptive 60 Hz 2-GS cuts `|Δp_commit|` from `24.39 bar` to `0.30 bar` at `5.47` vs `14.89` Newton iters/frame.
- `model-reduction/event_driven_valves.py` — Scene A round-7 tandem-centre CBV fold (`7/180 → 0/180` fails with 2–4 ms pilot lag), round-8 shut-band cases, and Scene C switched diode PWL active-set initialization (`7 → 4` solves, exact Shockley).
- `model-reduction/spinning_gyro_scene_g.py` — Scene G steel arm member & Dzhanibekov bar comparing RK4-MK, Explicit Euler, Catto GDC 2015 (`-78.5%` KE), and Implicit Midpoint.
- `model-reduction/verify_cayley_and_cbv_accuracy.py` — Cayley Implicit Midpoint ($10^{-14}$ KE and 3D $\mathbf{L}_{\text{world}}$ conservation at $h\omega = 7.33$), CBV pilot-lag lowering accuracy (`0.0000%` steady error, `0.083 mm` hold), and Scene E exact dynamic linearity breakdown (`1,664 → 73`, `-95.6%`).
- `model-reduction/electrical_and_structural_reduction.py` — DC motor/relay inductance singular perturbation (`+1,151%` error if $L$ dropped on pump motor), cable thermal decoupling (`< 0.007%` current error at 10 Hz), and 40-node welded frame influence-matrix exactness (`2.03 × 10⁻¹⁴` relative error).
