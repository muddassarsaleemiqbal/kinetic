# Performance research synthesis (parent agent, 2026-12-11)

These are the parent agent's conclusions from seven research reports and three reviews:
- research: one-huge-island, kernels-and-fleets and network-solvers (Claude); architecture-review, gpu-compute and model-reduction (Gemini);
- reviews and audits: review-round7 (Kimi), audit-determinism-safety (GLM), audit-physics-sources (DeepSeek).

Every number in the reports is an estimate from operation counts and Python prototypes. None was measured in the real code. Treat each as a hypothesis, and accept a change only on its measured result.

## Decided

- **No GPU for the simulation core** (gpu-compute). The M4's Metal has no f64, and f32 breaks welds and the MNA networks. wgpu's Metal shaders use fast-math with no safe switch, the sync cost at 240 Hz is too high, and the render budget is already 13–14 ms. Revisit only for loose f32 debris at very large counts.
- **Measure before building** (all three Claude reports). Add `profile`-feature counters per step:
  - element passes, factorisations and Newton iterations per component;
  - substep and microstep counts, and what sets them;
  - link visits per sweep;
  - CPU per task, and P-core against E-core residency.

## Stage 1: agreed by two or more reports independently, exact or nearly so (rounds 10–11)

1. **Welded subtrees as composite bodies** (island, model-reduction, architecture). Scene G's mast is 1,940 fixed links run as a mechanism. Merge each into one body and get the weld loads by tree statics or inverse dynamics. Broken arms go to the packed loose-body solver. Expected: G from 24 ms to a few ms.
2. **Per-link row batching through Ω or a 6×6 inverse inertia** (island and kernels, found independently). One outward pass per substep, rows solved against their link, one push up the tree. Same Gauss-Seidel order, so it stays deterministic, and the pile hashes should not change. Expected: I's prepare plus sweeps from 10.6 to about 1–2 ms a substep.
3. **Per-island substeps**, and stop wheel spin from splitting the whole world (island, kernels, model-reduction, architecture). Log what sets I's and G's counts first. Look at a gyroscopic integrator for spinning debris: model-reduction's Cayley implicit midpoint conserved energy and momentum in its prototype, and Catto's implicit Euler lost 78 % of the energy.
4. **One tank port per hydraulic line** (network-solvers, architecture, gpu-compute's breakdown of I). The shared tank node serialises every pump circuit, so splitting it is exact. Expected: E 3× at ×1 and 8× at ×8, A 2–4×, and much of I's 30 ms network.
5. **Newton only on the nonlinear part,** plus hose series lumping (network-solvers and model-reduction). Factorise the linear part once and solve a bordered Schur system. Lump hose interior nodes; verify that cavitation and fidelity still hold.
6. **Cheap code fixes** (kernels):
   - the pool gives worlds under 4,000 trees only half the threads;
   - a joint drive keeps its island awake forever;
   - the two end-of-step passes run serially;
   - LU bookkeeping runs about 40× below scalar speed; record the operation list once, with the same hashes.
7. **Weld checks by influence-matrix condensation** with load screening (model-reduction and architecture). Expected: I's 8.4 ms to under 1 ms, with rank-k updates on breakage.

## Stage 2: a decisive spike before any core switch (round 12)

- **The disagreement.** The architecture review recommends replacing the reduced-coordinate core with a maximal-coordinate sparse LDLᵀ and an implicit DAE stepper (Baraff 1996), with nested dissection for exact parallelism inside one island; it estimates 5–8 rounds. The island research says the existing core, with Ω batching, gets I's physics to about 6–8 ms without a switch.
- **The decision.** After stage 1, build a standalone Rust spike of maximal sparse LDLᵀ on scene I's train and scene A's machine. Measure it against the stage-1 core on time, accuracy (gear train, whipping chain, mass ratio 10,000) and determinism. Switch only if the spike wins clearly on the measured numbers.

## Correctness work, queued alongside

- **The five round-7 rope and branch-block bugs** (Kimi). Given to round 9.
- **Widen the determinism hash** to the full state on a coupled scene (GLM). Today only body positions in a box pile are compared.
- **Fail loudly** on LU solves after a failed factorisation, on dt ≤ 0, and on non-finite inputs and constructor values (GLM).
- **Save the loop armature,** or derive it (GLM).
- **Restitution per material pair:** none exists today (DeepSeek, a fidelity gap).
- **Two hydraulic fidelity gaps** (DeepSeek): a laminar orifice law with viscosity, and a bulk modulus that varies with air and pressure.
- **#59 may be an artefact** of rigid redundant supports (island). Real tyre compliance decides the load split, so test that before chasing it further.

## Rejected, with evidence in the reports

- Splitting one tree's Gauss-Seidel in parallel bit-identically (round 6).
- Jacobian reuse (measured worse) and a single linear solve per step (breaks oil conservation).
- Transmission-line hoses at 240 Hz.
- Catto's implicit-Euler gyroscopic step (loses energy).
- Replacing the chain slings with rope spans (real chain was intended).
- f32 in the core.
- Docs: `docs/design/lod.md` assumes 250–600 µs a vehicle at full detail, but about 7–10 ms is measured. Correct it.
