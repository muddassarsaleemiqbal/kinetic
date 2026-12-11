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
| [`damage-wear.md`](damage-wear.md) | Master architecture for damage and wear: multi-rate coupling, physics/structure/network/renderer/sound/save seams, two-layer UX, monster scenes (100k collapse, 100-car pile-up, crane year), determinism and crates | Ready for implementation (Phase 1f, step 6) |
| [`damage-wear-structure.md`](damage-wear-structure.md) | Structural failure: extended sections & warping, plastic hinges, Euler/Johnson/EC3/LTB/local buckling, VDI 2230 bolts, EC3/AWS welds, ASME BTH-1 lugs, S–N/Miner/ASTM E1049 rainflow fatigue and hitch-free group re-splitting | Ready for implementation (Phase 1f, step 6) |
| [`damage-wear-impacts.md`](damage-wear-impacts.md) | Impacts and crashes: Abramowicz–Jones axial crush + Cowper–Symonds, `DeformCage` panel denting/tearing & co-deforming colliders, ECE R43 glazing, secondary crash faults and Babrauskas fire/suppression | Ready for implementation (Phase 1f, step 6) |
| [`damage-wear-wear-faults.md`](damage-wear-wear-faults.md) | Wear, corrosion and repair: Archard brakes/clutches, ISO 281 bearings, seal/hose leaks, ISO 16889/5011 filters, oil degradation, Rabinowicz tool teeth, Arrhenius insulation/Holm contacts, ISO 9223/9224 corrosion and zero-health-bar workshop repair | Ready for implementation (Phase 1f, step 6) |
| [`weather.md`](weather.md) | Master architecture for weather and its effects: synoptic/radiation/surface/lightning seams, renderer & sound hand-off, forecasts, two-layer UX, monster scenes, determinism and crates | Design (Phase 1g, step 7; owner gameplay questions open) |
| [`weather-synoptic.md`](weather-synoptic.md) | Regional weather state: deterministic moving lows/highs & fronts on 256×256 grid, geostrophic/friction wind feeding `kn-atmo`, 4 seasons, Bolton LCL, 3-layer clouds, orographic rain, Koschmieder visibility/fog, time skip & 72 h forecasts | Design (Phase 1g, step 7) |
| [`weather-radiation.md`](weather-radiation.md) | Sun, sky & surface energy: NOAA/Meeus sun & moon, Ineichen–Perez clear-sky & 3-layer cloud irradiance, HDKR tilted POA (`pv_module`), Brutsaert sky longwave, Deardorff ground/road/bridge & parked-vehicle thermal soak, dew & hoarfrost | Design (Phase 1g, step 7) |
| [`weather-precip.md`](weather-precip.md) | Precipitation effects & cross-domain physics: Gallaway road water film, Penman evaporation, Nash basin runoff, Hedstrom–Pomeroy snow & melt, black ice & freezing-rain glaze, IEC 62305 rolling-sphere lightning & AC arrester/flashover coupling | Design (Phase 1g, step 7) |
| [`validation.md`](validation.md) | Reference validation suite, permissive reference tools, maker cases and stated-accuracy manual page | Design (Phase 1–3 gates) |
