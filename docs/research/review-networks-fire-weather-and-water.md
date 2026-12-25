# A fresh review of the network solver, the controllers, fire, high-level weather, open water, crash reports and their couplings (quality gate row W3)

Read whole by a session that wrote none of them (the main build), 2026-12-25, reading the code against the laws it cites: `kn-net-core`, `kn-net-control`, `kn-fire`, `kn-weather-synoptic`, `kn-water-surface`, `kn-crash`, `kn-couple-fire` and `kn-couple-air-water`. The laws were derived again by hand; the books themselves were not to hand, so constants were compared with memory and not
with the printed page.

`kn-fire` and `kn-weather-synoptic` were being read by session 5 at the same time (`review-small-crates.md`). Both readings found the powder extinguisher that kept its gas by the gauge, and its mend is the one kept; what this one missed there, the two numbers of a spark's boundary, that one has.

**`kn-net-control`, `kn-weather-synoptic`, `kn-crash` and `kn-couple-air-water` have no fault found here. `kn-net-core` passed a current that nothing gave it for one step where a fuse's arc struck; `kn-couple-fire` and `kn-water-surface` had one small fault each. All are mended with this review.**

## 1. Faults, mended

- **A fuse's arc was solved as a plain wire in the step it struck** (`kn-net-core/src/network/component/bends.rs`, `standing.rs`). A circuit that is a tree about one node, as a machine's wiring is, is solved outward without the general matrix, by a plan of which elements bend that was made when the circuit was built. A blown fuse turns from a straight element into one that
  bends, and the plan did not hear of it: one linear step took its arc past all its curve, and 18,434 A went into a node that nothing took out. The plan is now made again whenever an element changes in that way. `an_arc_passes_no_more_than_it_is_given_from_the_step_it_strikes` (`kn-net-dc`), which fails without the mend.
- **A bridge pier's nose still counted where the river came at it askew** (`kn-water-surface/src/scour.rs`). HEC-18's equation takes the nose's factor as 1 past 5°, where the length says it all: a sharp nose had saved it a tenth, a square one cost it a tenth.
- **Smoke swung round whole when the wind turned** (`kn-couple-fire/src/smoke.rs`): each puff was put where the wind of the moment would have carried it from the start, so a plume 300 m long jumped to its new line in a step. A puff now goes on from where it is. `a_turning_wind_bends_it`.

## 2. Notes

- **A radial part of a network is one by the elements as they stand when it is built.** An element whose count of branches changes with its state (`Norton::branches`) falls back to the general matrix each step it does not fit, which costs time and not truth.
- **A transfer switch's windows** (`kn-net-control`) have no hysteresis of their own; its timers keep it from hunting.
- **A fire panel's battery** is not charged again once the mains are back. A brand thins as it flies but falls at the speed it had. The dust that vents from a duct is held to the air's pressure by the size of its steps alone.
- **A METAR's time** is the world's local one, though marked `Z`. A headline names the drizzle and not the fog where there are both.
- **The flame's lean** (`kn-couple-fire/src/flame.rs`) takes air's density where the American Gas Association's correlation, as recalled, has the fuel vapour's: for a hydrocarbon two or three times as dense the lean begins at up to 1.4 times less wind.
- **A comment put right:** the hand calculation in `smoke.rs`, which had a radiant share the code no longer uses.

## 3. What was checked by hand

- **`kn-net-core`:** Newton's method with its line search and its shorter steps; what a port and a row over two parts give; which parts are left as they stand and what wakes them; the outward solve and its way back; the update of a factored matrix by one element.
- **`kn-net-control`:** IEC 61131-3's three timers and the relay's others; the power-factor regulator's steps; the instruction list and its scan; the transfer switch and its times.
- **`kn-fire`:** Babrauskas's pools; what lights a fuel; spills by their thickness, on ground and on water; a thick solid warmed to its ignition; Rothermel's model term by term, with Byram's flames and Anderson's ellipse; Van Wagner's crown, brands and Schroeder's likelihood; EN 1993-1-2's steel; aluminium hot and after; Huggett's oxygen and Peatross and Beyler's rate; Alpert's jet
  and the heads under it; a gas or a dust lit in a closed room, and its vent; a vessel's burst and Kinney and Graham's blast; cells that run away; water's cooling.
- **`kn-weather-synoptic`:** Bolton's height, Stull's wet bulb and the moist lapse rate; the geostrophic and gradient winds; Bourgouin's areas; lows, highs and fronts from birth to filling, and the exactness of their sub-steps; Smith and Barstad's rain over hills, Queney's flow and the föhn; breezes; cold pools and their fog; Koschmieder's range; the year's climate and the sea's lag; METAR, TAF
  and Beaufort.
- **`kn-water-surface`:**
  - *Waves:* dispersion with depth and its group speed; Pierson and Moskowitz's and the JONSWAP spectra; the spreading's normalization; the ocean's bands from their spectra, with their slopes, their motion and its fall with depth; Barber and Ursell's swell; shoaling, breaking and the shore.
  - *Tides and streams:* the two constituents; an inlet's mouth against its basin; the depth-mean stream as a potential that fills what lies past it.
  - *Rivers:* Manning's flow and its spread across the channel; the flooded land beside it; a flood's way down a reach; riprap by Isbash's form; scour by HEC-18; ground water by Dupuit and Boussinesq.
  - *Run-off over the ground:* the HLL flux and its dry fronts; the step in the bed by Chen and Noelle; Manning's friction solved within the step; Heun's step and its limit; water and soil shared out in whole numbers to the unit; WEPP's detachment, capacity, settling and splash; Ferguson and Church's fall speed; Marshall and Palmer's drops; hollows filled to their rims.
- **`kn-couple-fire`:** Heskestad's flame, plume and its width; Modak's source; Briggs's rise and rural spread; fire from square to square; a spark's `½ L I²`; a pack's case between flame and cells.
- **`kn-couple-air-water`:**
  - *Air:* the damping's positive part by Jacobi's rotations; wings in one another's wash; Theodorsen's terms on a strip against Kirchhoff's; the pitot's isentropic flow and what ice makes it read; control cables in the cold; the swashplate's rods and boost; a propeller's governor both ways; blades meeting things as hinged rods; a crank's jolt; mats and boots.
  - *Water:* the added inertia in a stream and in waves; Froude and Krylov's pressure with its fall; Savitsky's bottom with Martin's moving part; a transom's drag; the slap's momentum; free surfaces and the first sloshing mode; plating's stress and cracks; a lake's ice; fenders by their air, lines and cleats; the bilge pump by its affinity laws; water drawn into a cylinder.

## 4. What was not

No experiment was repeated. The tables of the climates and of the fuels were read for sense and not against their sources. The estimates that the files mark as such belong to row R9.
