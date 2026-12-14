# Kinetic | Final physics core plan

13 December 2026 · Decision for the next engineering phase · Apple M4, 16 GB · Reference ec9402e

**Status — research and planning only.** Implementation, experiments and game feature development are paused. This document sets the direction for a future implementation phase. It starts no jobs. [Architecture study and source review](CORE-STRATEGY-2026-12-13.md) supplies the technical background and regression list.

## 0. Completion order (owner, 2026-12-15)

The goal, in this order, and one phase is not done until the next begins.

1. **Close the budget gap.** Get `G-collapse`, `H-pile` and `I-vehicle` green on **both** average **and** worst — every one of the eleven scenes (plan §17.3) passes its budget, with no worst-frame or hitch miss. Nothing else is worked on ahead of this.
2. **Make the core stable and clear the issues.** Fix every open issue, present or found along the way, so the core runs clean — no known defects left, no red tests.
3. **Push toward the absolute max.** Do the remaining 2–4× optimization work (packed solver, island parallelism, articulation factorization) to move each scene toward its realistic ceiling, on the current architecture.
4. **Stabilize, fix and finalize.** Re-stabilize against the faster core, fix any bug that surfaces, and finalize.
5. **Build every missing system to 100 %.** Pneumatics (compressed air), water and weather, damage and wear, and terrain/digging — the systems still only on paper — plus any other system the game needs that is not on paper yet (research those and write them up first). Each must be fully working, stable and performant, so the whole main physics set is super stable, defined properly and ready: very few or no bugs, every GitHub issue resolved plus any found, and performance at the absolute max this architecture reaches. This is what actually runs the game, so it is done before anything else.
6. **Restructure to idiomatic, performant Rust, then stop.** With the systems complete, stop feature work. Use the [BeautifulRust](https://github.com/morganlinton/BeautifulRust) and [rewrite-rs/skills](https://github.com/rewrite-rs/skills) agent skills to drive the codebase deeply into properly-thought-out crates — as many as it genuinely warrants, never random — until the Rust is the most idiomatic and performant it can be. The gate: the game core is ready to go — stable, performant, issue-free. Later work (the rest of the game) starts only after this.

The acceptance bars in §5 still apply at each phase; the final phase ends at "zero open issues, every lab played clean, `just ci` green, and the core declared ready".

## 1. Mandate and decision

The owner grants full engineering freedom for the core redesign. Any implementation can be replaced, including the physics engine, coordinate system, numerical methods, tick internals, data layout, threading model, language, dependencies, build pipeline, CPU/GPU split and subsystem interfaces. A clean-sheet replacement is in scope. Retain the old engine as an executable control and make changes reversible. The present authorization is to research and plan only. No implementation, publication, deletion or spending is implied by this document.

**Build the next core around the number of independent motions and changing physical interactions.** A machine can travel at speed while most of its internal parts move together. A parked machine can still have active pressure waves. The scheduler must distinguish those cases. Replace the assumption that every awake link demands every general-purpose pass.

Success means fast, physically trustworthy simulation of arbitrary player builds. Keep all connections, mass, forces, failure thresholds, controls and instruments meaningful. Preserve the [fidelity contract](../kinetic-rebuild/docs/fidelity.md). Change numerical methods freely against independent physical evidence. Keep each accepted method deterministic across worker counts. No prerecorded trajectories, scene recognition, invisible deletion of cargo, moving the goalposts or substituting distant-world timing for active performance.

## 2. Work backwards from the deadlines

The [combined experiment](spikes/fleetcombined/RESULTS.md) measured 58.78 to 49.10 ms for the active fleet across two opposite-order pairs. That buys 1.197×. The 20× and 30× stretch targets use the original 58.78 ms denominator. They mean 2.94 and 1.96 ms respectively. These are goals, not forecasts.

| Test | Existing headless evidence, ms/frame | Required average / worst, ms | Remaining average factor |
|---|---:|---:|---:|
| One crane | 4.05 | 3 / 6 | 1.35× |
| Large crane* | 15.5 | 12 / 24 | 1.29× |
| 20 active cranes | 49.10 | 6 / 9 | 8.18× |
| 100 loaded pickups* | 194.2 | 6 / 9 | 32.37× |
| Mixed world | 56.65 | 8 / 12 | 7.08× |
| Collapse | 12.445 | 6 / 33 | 2.07× |
| 100,000-part vehicle* | 20.5 | 8 / 16.7 | 2.56× |

Asterisks denote older [round 23 measurements](../kinetic-rebuild/docs/decisions.md#L4911), before later changes. Rebaseline all tests. Only the fleet had repeated pairs in the combined study. Enforce [all project gates](../kinetic-rebuild/docs/PLAN.md#L1144), including network, pile, scaling and event limits. The 60 fps target applies to installed gameplay with renderer, audio and streaming active. Report time per 240 Hz tick separately.

### The design budget that decides the architecture

With the project's provisional four performance-core equivalents available, a 6 ms fleet frame provides 24 core-ms for four ticks. That gives **300 µs of single-performance-core work per crane per tick** or **60 µs per pickup per tick**, including shared costs. Actual available capacity must be measured under load. These are necessary work targets under that assumption. Parallel imbalance and serial work can still make a design miss.

| Proposed allocation per tick | 20-crane case, per crane | 100-pickup case, per pickup |
|---|---:|---:|
| Moving mechanisms and integration | 85 µs | 12 µs |
| Contacts, loops, ropes and chains | 75 µs | 18 µs |
| Networks and power coupling | 45 µs | 9 µs |
| Collision discovery and updates | 25 µs | 6 µs |
| Stress, loads and published state | 30 µs | 6 µs |
| Scheduling, transitions and reserve | 40 µs | 9 µs |
| Total | 300 µs | 60 µs |

These are allocations to test, not measurements. Reallocate between rows without increasing the total. Even the [earlier simplified crane](spikes/a250/RESULTS.md) took 359 µs for physics alone on one thread. The full design must do less work. The 20× stretch target gives roughly 147 µs per crane per tick and 30× gives 98 µs under the same assumptions. Measure work and the longest serial dependency independently.

## 3. Three architectural bets

### A. Recognize rigid motion inside an active world

Each [pickup](../kinetic-rebuild/crates/kn-stress/src/scenes/pickups.rs) carries 96 loose crates and a 40-link chain. That means 9,600 crates and 4,000 chain links before counting the trucks. If each load moves as a single rigid group, **9,600 cargo bodies could become 100 dynamic groups** for that interval. This 96× ratio applies only to the cargo representation. The cost of internal checks and the fraction that qualify are unknown. A loose or rattling load may offer no gain.

Start with a shadow calculation that changes no motion. Find connected sticking regions, preserve every original shape and identity, derive aggregate inertia and test whether internal reactions can support the proposed motion. Require compressive contact, admissible friction forces, no opening, no incompatible rolling, acceptable relative motion, valid force and torque balance and agreement with the actual material law. A feasible force solution alone cannot establish the actual pressure distribution or prove the next tick safe. Use conservative bounds for impacts and margins. Preserve internal stresses, compliance energy and histories. Split or reject ambiguous groups. Include the cost of verifying them.

Checkpoint before advancing. On a cut-in, impact, slipping edge, new load, uncertain fracture or failed error bound, restore the affected coupled region and solve in detail before publishing any event. If the interaction extends outside that region, expand rollback or rerun the tick. Use deterministic hysteresis to avoid repeated regrouping. Test sudden braking, side impact, tipping, crate extraction, a moving bed, an empty bed, continuous bouncing and mixed friction. Measure first-slip time, which crate falls, impulse, cargo shift and wheel loads. No bundling of a taut or whipping chain into a rigid rod.

Treat merging as an approximation unless equivalence is demonstrated. Keep an all-detail score and a separate bounded-reduction score. Only a method that meets the applicable full-detail contract can count toward the full-detail gate. The concept has precedent in [Servin and Wang's adaptive granular simulation](https://www.sciencedirect.com/science/article/pii/S219643862500823X). Its benefit here must be measured.

### B. Compile a machine from its connections

Build an editable graph, then partition it at physical interfaces. A six-axle crane includes repeated suspension and steering linkages, telescoping sections, a closed hydraulic drive and a hoist. Detect these patterns from connectivity and constraints. Never rely on part names. Share generated arithmetic plans between identical structures, retaining independent state per instance. Rebuild only affected regions after edits.

1. Eliminate rigid welds exactly, keeping full inertia, load sites and member stress reconstruction. Where geometry uniquely determines dependent coordinates, solve local linkage coordinates and recover reactions. At singularities, branch ambiguity, backlash, changing limits or damage, fall back to the general constrained solve before committing.
2. Compare recursive constrained dynamics and a sparse body/joint system against the existing small dense blocks. Preserve the sparse connections before assembling the dense response. Test the [closed-loop articulated algorithms](https://simple-robotics.github.io/publications/lcaba/) and retain the fastest valid method for each measured topology class. The prior census found zero skippable entries in 389 million assembled coefficients.
3. Compare velocity-implicit integration for damped machinery with constrained midpoint for conservative motion and the current RK4 control. Measure energy, phase, stiffness and cost per simulated second. Keep the same external events and observation cadence. Use smaller internal steps only for affected interacting regions.
4. Keep persistent contact manifolds and test a dedicated loose-body solver, including [AVBD](https://graphics.cs.utah.edu/research/projects/avbd/), against the current packed solver. Couple pile and machine through equal and opposite impulses with consistent velocities in the same tick. Include the worst cost of a pile striking a moving crane.
5. Evaluate adaptive joint reduction for unobserved distant machines separately using [adaptive articulated dynamics](https://doi.org/10.1145/1186822.1073294). Player-operated, instrumented and closely viewed equipment stays at full detail under the [existing policy](../kinetic-rebuild/docs/design/lod.md#L29).

### C. Exchange forces and power at the boundaries

For a hydraulic cylinder, the machine needs a force response to piston motion, and the circuit needs the corresponding flow. Solve that interaction in the current tick. Partition the circuits into passive interiors and active boundaries. Condense fixed linear interiors algebraically where profitable. Reconstruct internal variables for loads, gauges, protection and heat. Keep all storage history. Recompute only changed nonlinear contributions and solve the coupled boundary residual. Preserve live valve decisions, switching, cavitation and saturation. A changing boundary can invalidate an entire reduction.

For large passive subsystems, compare a structure-preserving reduced model with full transient integration. [Port-Hamiltonian reduction](https://arxiv.org/abs/1601.00527) motivates preserving energy behavior. It cannot guarantee Kinetic's event timing or internal pressures. Monitor both local errors and exchanged work using [power-bond residuals](https://arxiv.org/abs/1602.06434). Require full resolution near threshold events and use the full model whenever bounds are uncertain. Preserve the exact integrated balance of energy storage, supply and loss within the established numerical tolerances.

Stream active data through assembly-local storage, reuse temporary buffers and publish stable ordered snapshots. Schedule independent coupled regions in parallel. Include hoses, ropes and electrical connections in dependency discovery. Never defer a detected cross-region collision to a later visible tick. Test CPU f64 first. GPU or alternative backends are welcome if they beat the loaded CPU baseline including synchronization, deterministic output and rendering contention. [Metal lacks native double](https://developer.apple.com/metal/Metal-Shading-Language-Specification.pdf#page=25), so test conservative candidate generation before moving authoritative integration.

## 4. Spend the next research budget on decisive tests

**First future experiment — measure what can actually disappear.** Record full-detail B, pickups, G and I without changing the simulation. Measure active constraint modes, motion relative to neighboring bodies, stability of loaded contacts, repeated local topology, port counts, time between invalidations and per-phase work. Separate setup, continuous motion, impacts and edits. For each proposed reduction, identify the union of work it could remove. Count overlapping opportunities once. Compute the optimistic remaining critical path and aggregate work. Use a whole-frame result, never a ratio of body counts.

A useful rejection rule is Tnew = Tfixed + Teligible / speedup + Toverhead, for disjoint serial costs. Recompute the dependency graph for overlapping work. From 49.10 ms, even an infinitely fast eligible section must cover at least 87.8% of time for 6 ms with zero overhead. A 10× method must cover about 97.5%. If the unchangeable remainder already exceeds the target, widen the scope immediately. Do not spend a full benchmark cycle polishing a losing kernel.

| Order | Deliverable | Decision before spending more |
|---|---|---|
| 0 | Reproducible baseline, independent physical references, known failure ledger and validation that deliberately broken cases fail | Incomplete, capped or inaccurate runs cannot qualify. Keep comparison data even for a failed baseline. |
| 1 | Shadow measurements above and a cost ledger for one loaded crane and one loaded pickup | If cargo grouping rarely survives or validation consumes its savings, discard it. If full-budget feasibility requires further subsystem changes, specify them before implementation. |
| 2 | Smallest complete vertical slice from control input through actuator, mechanism, contact, reaction and readout | Compare old core, four-patch control and fundamentally different math on matched inputs. Include fallback and edits. Reject options dominated on both cost and error. |
| 3 | Full 20-crane and 100-pickup runs, including all-active controls, synchronized stops, moving piles and inter-vehicle impacts | Enforce 6/9 ms under load. Identify work or serial-path shortfall. No promotion on average alone. |
| 4 | Integrated mixed world, collapse, network scaling and connected 100,000-part vehicle with genuine overload fracture | Each project budget must pass independently. Include a second strike one tick after fracture and all delayed jobs. |
| 5 | Installed game, repeatable comparisons with other engines, fuzzing, four-hour soak and replay dossier | Resume feature development only after every mandatory quality and performance gate passes. |

Use Astra medium for one isolated, falsifiable question per future run. Reuse trace formats and compiled controls where valid, retain raw evidence and stop early on mathematical rejection. No concurrent benchmark builds. Do not launch an unattended queue from this plan.

## 5. Non-negotiable acceptance

- Every known core defect gets a reproducer and a regression. Resolve heavy sleepers losing support loads, ladder creep, the rope projection question, the steering impact regression, unexplained rim stress and all ignored tests by evidence. Distinguish fixed regressions from open hypotheses. The [study](CORE-STRATEGY-2026-12-13.md) links the source locations. Record no unresolved core defects at handoff. Unknown defects cannot be ruled out by a finite suite.
- Treat contact residuals and iteration caps as first-class results. Explain the 10,582 unsettled events in G. Track magnitude, persistence, penetration, drift, slip and artificial energy. Do not count a run as stable solely because the separate fault counter is zero.
- Require bit-exact reference replay for arithmetic-preserving changes. New algorithms must match independent analytic, experimental or converged references within tolerances frozen before timing. Require bit-identical replay within each method on 1, 2, 4 and 10 workers, including events, outputs, restore, edits and transitions. Preserve abrupt inputs, material laws and real load paths.
- Use multiple seeds and at least five counterbalanced paired trials per finalist. Measure full wall time, first frame, worst event, p95, p99, p99.9, memory and long-term drift. Run long enough for meaningful tails and all late events. No incomplete test counts as passing. Check 1×, 2×, 4×, 8× and the larger circuit and hose tiers. Run multi-hour fuzzing, four-hour mixed soak and player lab checks.
- Benchmark against [Jolt](https://github.com/jrouwe/JoltPhysics/blob/master/Docs/PerformanceTest.md) and [MuJoCo](https://mujoco.readthedocs.io/en/stable/computation/) for equivalent tasks on the same hardware. Publish matched-error throughput and latency, complete scene descriptions and unsupported features. Claim performance leadership only where reproducible.

**Final decision.** The 6 ms active fleet and 8 ms mixed world are release gates. The 20–30× gain remains a stretch goal. Keep the original baseline fixed. If all candidates fail, retain the evidence and change the architecture again. Do not weaken the test or quietly resume game features.
