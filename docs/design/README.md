# Design documents

Technical designs for Kinetic's core subsystems, written before implementation starts. Each document defines the
mathematical models with public scientific sources, data layouts, solver interfaces, crate boundaries, monster scenes
with budgets, and validation tolerances.

| Document | Subsystem | Status |
| --- | --- | --- |
| [`terrain.md`](terrain.md) | Terrain, soil mechanics, earthmoving tools, soft-ground interface and streaming | Ready for implementation (Phase 1c) |
| [`tyres-tracks-rail.md`](tyres-tracks-rail.md) | Master architecture for tyres, tracks and rail: terrain seam, stiction, 240 Hz coupling, feel, monster scenes and crates | Ready for implementation (Phase 1d) |
| [`tyres.md`](tyres.md) | Anisotropic brush tyre model, gas spring, 3-node thermal network, wear, enveloping, soft ground and ETRTO/TRA sizing | Ready for implementation (Phase 1d) |
| [`tracks.md`](tracks.md) | Steel and rubber crawler tracks, running gear, NTVPM ground pressure, skid steering and de-tracking | Ready for implementation (Phase 1d) |
| [`rail.md`](rail.md) | Wheel–rail contact LUT, Polach creep forces, adhesion/leaves, Nadal derailment, couplers and track network | Ready for implementation (Phase 1d) |
| [`validation.md`](validation.md) | Reference validation suite, permissive reference tools, maker cases and stated-accuracy manual page | Design (Phase 1–3 gates) |
