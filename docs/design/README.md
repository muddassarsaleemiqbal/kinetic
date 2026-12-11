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
| [`machines.md`](machines.md) | Master architecture for machines core: Featherstone/network coupling, two-layer UX, monster scenes (1,000 engines / 10,000 motors), determinism and crates | Ready for implementation (Phase 1e, step 4) |
| [`machines-engines.md`](machines-engines.md) | Combustion engines: MVEM + crank-angle pulses, turbo maps/surge/lag, intercooler, EGR, Chen–Flynn, knock, Woschni heat, ISO 8528-5 governing, smoke & DPF, mounts | Ready for implementation (Phase 1e, step 4) |
| [`machines-electric.md`](machines-electric.md) | Electric machines & drives: DC (PM/series/shunt) & alternator, Steinmetz induction (DOL/star–delta/soft-start/VFD), sync gens + AVR/sync/droop, PMSM + FOC, thermal | Ready for implementation (Phase 1e, step 4) |
| [`machines-drivetrain.md`](machines-drivetrain.md) | Drivetrain: chatter-free active-set clutches, torque converters, 4 gearbox families (incl. 18F/6R tractor powershift) + CVT/hydrostatic, compliant shafts, diffs & PTOs | Ready for implementation (Phase 1e, step 4) |
| [`machines-storage.md`](machines-storage.md) | Energy storage: 2-RC Thevenin cells, KiBaM lead-acid cranking, Li-ion packs/BMS/ageing/runaway, supercapacitors, NASA SP-106 sloshing fuel tanks & time skips | Ready for implementation (Phase 1e, step 4) |
| [`air-water.md`](air-water.md) | Master architecture for air and water: Featherstone/terrain/weather/renderer/sound seams, two-layer UX, monster scenes, determinism and crates | Ready for implementation (Phase 1e) |
| [`air-water-atmosphere.md`](air-water-atmosphere.md) | ISO 2533 ISA, moist air, icing LWC, ABL/terrain wind, building shelter, MIL-HDBK-1797 Dryden/von Kármán turbulence, downwash and wake vortices | Ready for implementation (Phase 1e) |
| [`air-water-aero.md`](air-water-aero.md) | Built-shape panel/bluff aero, 26-dir occlusion, Weissinger wings & 360° polars, BEMT + Pitt–Peters rotors, VRS, autorotation, fans and radiators | Ready for implementation (Phase 1e) |
| [`air-water-hydro.md`](air-water-hydro.md) | Deterministic CPU–GPU FFT ocean (JONSWAP/PM), rivers/lakes/puddles, clipped-mesh buoyancy, Cummins added mass, ITTC 1957, planing, slamming, props/rudders/waterjets, flooding and hydrolock | Ready for implementation (Phase 1e) |
| [`validation.md`](validation.md) | Reference validation suite, permissive reference tools, maker cases and stated-accuracy manual page | Design (Phase 1–3 gates) |
