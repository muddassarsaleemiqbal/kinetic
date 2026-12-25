# Research reports

Research written for the rebuild from 2026-12-11 to 2026-12-12: performance studies, audits, core-stress-gate reviews,
the pre-validation of each Phase 1 area, the verified reference data and the design consistency check. They are copies.
Links between copied files are pointed at the copies; one game title quoted in a hardware review's benchmark table
(`verified-reference-data-B.md` row 45) is replaced by "a game benchmark". The prototypes, spike crates and their `target/`
folders were left out on purpose. A report that names a prototype folder means one beside the original report.
These are inputs to the design, not the design. Where a report and a design document under `docs/design/` disagree,
the design is the source of truth. Each design file records the corrections it took in a "Pre-validation" note.

## Synthesis and briefs

- [SYNTHESIS.md](SYNTHESIS.md): the parent agent's conclusions from the performance research and reviews.
- [PREVALIDATE-BRIEF.md](PREVALIDATE-BRIEF.md): the shared brief every pre-validation agent worked from.
- [PARENT-DECISIONS-2026-12-12.md](PARENT-DECISIONS-2026-12-12.md): the parent agent's decisions of 2026-12-12, under
  the owner's delegation (recorded in `docs/decisions.md` §27).

## Performance and architecture research

- [architecture-review.md](architecture-review.md): contrarian review of the articulated-body core (maximal-coordinate hybrid proposal).
- [verify-claims.md](verify-claims.md): adversarial check of the architecture review and model-reduction claims.
- [model-reduction.md](model-reduction.md): model reduction and stiffness handling (multirate, singular perturbation).
- [kernels-and-fleets.md](kernels-and-fleets.md): where the core's time goes and how fleets fit their budgets.
- [one-huge-island.md](one-huge-island.md): where a 10× speed-up for one large island could come from.
- [network-solvers.md](network-solvers.md): where a 5–10× speed-up for the network solvers could come from.
- [contact-model.md](contact-model.md): design of a physical, fast, bit-deterministic contact model.
- [gpu-compute.md](gpu-compute.md): why the deterministic simulation stays off the GPU.
- [open-engines-2026-12.md](open-engines-2026-12.md): what the open-source physics projects do better than Kinetic,
  ranked for trial (roadmap step 1.45), and where Kinetic is already as good (2026-12-24).
- [beside-the-open-engines-2026-12.md](beside-the-open-engines-2026-12.md): Kinetic beside Box3D, Jolt, Rapier, MuJoCo and
  Chrono on the same scenes: accuracy and speed, won and lost (step 1.46, 2026-12-25).
- [beside-the-open-engines-factors-2026-12.md](beside-the-open-engines-factors-2026-12.md): why Box3D is faster on loose bodies,
  cause by cause, each measured, and what takes each away (2026-12-25).
- [crate-audit.md](crate-audit.md): build-versus-buy audit of every subsystem against permissive crates.

## Audits

- [audit-determinism-safety.md](audit-determinism-safety.md): determinism and safety audit of the simulation core.
- [audit-physics-sources.md](audit-physics-sources.md): the core's physics checked against its cited sources.
- [digging-bar-2026-12.md](digging-bar-2026-12.md): what players expect from digging, from public descriptions only.
- [verified-reference-data-A.md](verified-reference-data-A.md): the pre-validation's reference values for vehicles,
  machines and terrain, checked against their sources (15 confirmed, 2 corrected, 2 unverifiable).
- [verified-reference-data-B.md](verified-reference-data-B.md): the same for damage, the person, air, water, weather and
  the frame budget (34 confirmed, 6 corrected, 6 unverifiable).
- [design-consistency-check.md](design-consistency-check.md): every design read against the plan and each other after
  the pre-validation edits (36 findings; each is resolved in the designs, `docs/decisions.md` §27).

## Core stress gate reviews

- [review-round7.md](review-round7.md): round 7 review.
- [review-round8.md](review-round8.md): round 8 review.
- [review-round9.md](review-round9.md): round 9 review.
- [review-round10a.md](review-round10a.md): round 10 review, part a.
- [review-round11a.md](review-round11a.md): round 11 review, part a.

## Pre-validation (Phase 1 areas)

- [prevalidate-terrain-digging.md](prevalidate-terrain-digging.md): terrain and soil, digging (Phase 1c).
- [prevalidate-tyres-tracks.md](prevalidate-tyres-tracks.md): tyres, tracks and rail (Phase 1d).
- [prevalidate-machines.md](prevalidate-machines.md): engines, electric machines, drivetrain, storage (Phase 1e).
- [prevalidate-air-water-weather.md](prevalidate-air-water-weather.md): air, water and weather (Phases 1f and 1h).
- [prevalidate-damage-wear.md](prevalidate-damage-wear.md): damage and wear (Phase 1g).
- [prevalidate-person.md](prevalidate-person.md): the person's body (Phase 1i).
- [prevalidate-lod.md](prevalidate-lod.md): level of detail and fleets (end-of-Phase-1 gate, scenes B and F).
- [prevalidate-frame-budget.md](prevalidate-frame-budget.md): the whole frame on the M4 (rendering, simulation, sound, streaming, UI, scripting).

## Core method spikes

- [spikes/SPEC.md](spikes/SPEC.md): the shared benchmark spec both spike families were built against.
- [spikes/maximal-RESULTS.md](spikes/maximal-RESULTS.md): Spike M, maximal coordinates with a direct sparse LDLᵀ.
- [spikes/maximal2-RESULTS.md](spikes/maximal2-RESULTS.md): Spike M2, Spike M's core with a convergent contact solve.
- [spikes/reduced-RESULTS.md](spikes/reduced-RESULTS.md): Spike R, reduced coordinates with Ω per-link row batching.
- [spikes/a1000-RESULTS.md](spikes/a1000-RESULTS.md): Spike A-1000, a 994-dynamic-body, 30-loop machine on Spike R's
  core (1.22 ms a step, no gain from ten threads): the A-monster tier's evidence.
- [spikes/a250-RESULTS.md](spikes/a250-RESULTS.md): Spike A-250, a realistic 250-dynamic-body crane on 128 wheels
  (0.359 ms a step of physics alone): scene A's evidence.
- [spikes/wheelspin-RESULTS.md](spikes/wheelspin-RESULTS.md): Spike W, spinning wheels in reduced coordinates (the
  cyclic-hinge rule and the friction disk; 10.4× on the slipping train).
- [spikes/net-RESULTS.md](spikes/net-RESULTS.md): Spike N, fixed-size hydraulic element stamps (crane 1.19×, E 1.04×).
- [spikes/net2-RESULTS.md](spikes/net2-RESULTS.md): Spike N2, hydraulic Schur reduction (crane 1.01×, E 1.07–1.17×).
