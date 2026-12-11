# Research reports

Research written for the rebuild from 2026-12-11 to 2026-12-12: performance studies, audits, core-stress-gate reviews
and the pre-validation of each Phase 1 area. They are copies. The prototypes, spike crates and their `target/`
folders were left out on purpose. A report that names a prototype folder means one beside the original report.
These are inputs to the design, not the design. Where a report and a design document under `docs/design/` disagree,
the design is the source of truth. Each design file records the corrections it took in a "Pre-validation" note.

## Synthesis and briefs

- [SYNTHESIS.md](SYNTHESIS.md): the parent agent's conclusions from the performance research and reviews.
- [PREVALIDATE-BRIEF.md](PREVALIDATE-BRIEF.md): the shared brief every pre-validation agent worked from.

## Performance and architecture research

- [architecture-review.md](architecture-review.md): contrarian review of the articulated-body core (maximal-coordinate hybrid proposal).
- [verify-claims.md](verify-claims.md): adversarial check of the architecture review and model-reduction claims.
- [model-reduction.md](model-reduction.md): model reduction and stiffness handling (multirate, singular perturbation).
- [kernels-and-fleets.md](kernels-and-fleets.md): where the core's time goes and how fleets fit their budgets.
- [one-huge-island.md](one-huge-island.md): where a 10× speed-up for one large island could come from.
- [network-solvers.md](network-solvers.md): where a 5–10× speed-up for the network solvers could come from.
- [contact-model.md](contact-model.md): design of a physical, fast, bit-deterministic contact model.
- [gpu-compute.md](gpu-compute.md): why the deterministic simulation stays off the GPU.
- [crate-audit.md](crate-audit.md): build-versus-buy audit of every subsystem against permissive crates.

## Audits

- [audit-determinism-safety.md](audit-determinism-safety.md): determinism and safety audit of the simulation core.
- [audit-physics-sources.md](audit-physics-sources.md): the core's physics checked against its cited sources.
- [digging-bar-2026-12.md](digging-bar-2026-12.md): what players expect from digging, from public descriptions only.

## Core stress gate reviews

- [review-round7.md](review-round7.md): round 7 review.
- [review-round8.md](review-round8.md): round 8 review.
- [review-round9.md](review-round9.md): round 9 review.
- [review-round10a.md](review-round10a.md): round 10 review, part a.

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
