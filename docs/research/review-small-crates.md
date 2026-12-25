# A fresh review of seventy-five crates (quality gate row W3)

Static review at 12e2142b by a session that wrote none of them (session 5), reading the code against the sources it cites and working the
limits by hand. Locations are under each crate's `src/`.

**Nine small faults in the first round, all mended, and eighteen notes; the later rounds, with theirs, stand at the end.** The rest agrees with its sources. An air conditioner's coil gained heat as its frost thawed; a relay had two reset times of another
standard; a weld already broken said that it had broken before a time skip began; in very clear air the light doubled in the last minutes before sunset; a panel in the shade of a building still got the bright ring round the
sun; a shut, holed room lifted out of the sea never drained; air that bubbled from one shut room into the next was lost; the size a hot fleck must have to light a fire missed one of the two tests it is drawn through; and a powder extinguisher's gas forgot the air's own pressure.

## kn-fatigue

**1. Fault, small — a hot-spot already broken, skipped through time, says it broke before the skip began.** `hotspot.rs`,
`advance_calendar`: at a damage of 1 or more `(1 − damage) / rate` is negative, and minus infinity where the recorded rate is nought.
MENDED: it is broken as the skip begins, and nothing else changes.

**2. Note — the curves are the standard's design curves, not the mean of what welds stand.** EN 1993-1-9's categories are what 95 % of
details survive (§7.1(2)), so an average weld lasts two to three times as many cycles. `Curve::lasting` is there for the scatter; whoever
wants a fleet's welds to fail as real ones do sets its share above one.

Checked and right: `Δσ_D = (2/5)^(1/3) Δσ_C`, `Δσ_L = (5/100)^(1/5) Δσ_D`, the shear curve's `(2/100)^(1/5)`, aluminium's `m₂ = m₁ + 2`; the 60 %
of a relieved detail's compression, taken from the part of the range under nought; Goodman's line with its floor; the four-point count's closing rule (the middle
range no larger than either neighbour), its gate, and a full stack's oldest range shed as a half cycle, which in a residue is one of its smallest; Miner's sum in `f64`; a skip's crossing of 0.75 and
1 in closed form.

## kn-corrosion

**1. Note — aluminium's loss grows by steel's exponent.** `surface.rs` gives the base layer `STEEL_EXPONENT` (0.523) whatever its metal. The design
means the aluminium shares as pitting beside steel's loss (`damage-wear-wear-faults.md` §3.1), and pits deepen slower than that (about the cube
root of time), where ISO 9224 gives aluminium's even loss 0.728. After twenty years the three differ by three times. It is a choice, and the crate's words
should say that it is pit depth and not wall that an aluminium part loses.

**2. Note — past twenty years ISO 9224 goes on in a straight line.** The power law is given to twenty years, and from there at the rate it had then: at
fifty years 10 % more loss than `layer.rs` gives. Nothing in the game is that old yet.

**3. Note for row R9** — `UNDER_PAINT` (2 %), `GALVANIC` (4 times) and the depths of `grime.rs` are the design's choices, and only the last say so.

Checked and right: ISO 9223's dose-response function, term by term, and its bands for steel and zinc; ISO 9224's exponents for steel and zinc; growth by equivalent age, exact
for any split of the time; zinc spent to the hour before the steel begins; 50 mg/m² of chloride as 82 mg of salt; salt's 75 % humidity and its brine's −21 °C; the washing
law `dm/dW = c − m / h` and its closed form; a Florida year's 280 MJ/m² of ultraviolet.

## kn-net-heat

Nothing found. Checked: the cross-flow effectiveness (Incropera's eq. 11.32), its limit at `C_r → 0`, and nought where a side stands still; the exchanger's heat, which leaves the liquid
and enters the air to the last bit; `4 ε σ T³` as the derivative of a surface's glow; backward Euler's stored heat, which balances exactly.

## kn-align

**1. Note — a point beyond a curve's centre is projected onto its far side.** `plan/alignment.rs`, `project`: Newton's slope `1 − κ d·n` turns negative there, and the
step goes to the farthest foot and not the nearest. A vehicle on the road or the track is never that far off; a caller that asks for a place across a
tight bend should know.

Checked and right: the chord of an arc through `sinc`, five-point Gauss–Legendre's nodes and weights, panels by the greatest curvature, the parabola of a vertical curve, a ramp's ends held.

## kn-aero-duct

**1. Note — wind from behind gives the core nothing.** `duct.rs`, `ram_pressure` takes only air that meets the grille. A parked car with the wind behind it in truth has
its flow pushed back a little; the fan still draws.

Checked and right: the fan's parabola and its affinity laws, the operating point in closed form with the stopped fan as a resistance, Altshul's contraction (one at a
full opening, so an open shutter costs nothing), the sunk segment's share and centroid, a blade's bend and moment integrated by hand, and the thin arc's `4 c t f² / 45` with its edges the farthest fibre.

## kn-net-protection

**1. Fault — two of the relay's three reset times are another standard's.** `relay.rs` gave IEC 60255-151's curves A, B and C the reset times 12.1, 21.6 and 29.1 s; the last two are
IEEE C37.112's, for its own very and extremely inverse curves. Makers print 9.7, 43.2 and 58.2 s with the IEC curves (GE's T60 manual, table 5-33, after BS 142). A relay therefore forgot
a fault's heat twice as fast as it should. MENDED. The standard itself is a paid one and was not read.

Checked and right: the three curves' `k` and `α`; the inverse-time law's closed form and each device's times at its standard's gates, by hand; the residual device's bands; Nusselt's running film and
Jeffreys' draining one; IEC 60507's salinity; a sphere's conductance `σ √(4π A)`; a box's fill and drain, whose root of the head falls evenly.

## kn-refrigeration

**1. Fault — frost warmed the coil it thawed on.** `circuit/coil.rs`, `cools`: the heat that melts the frost was added to what the fins take and not taken from it, so an evaporator that stood to thaw gave its
refrigerant 0.67 MJ for each kilogram of frost too much. MENDED, with a test that the fins lose what the frost takes.

Checked and right: the saturation line, density, enthalpy and latent heat against Çengel's table by the module's own test of his example 11-1; Magnus' coefficients over water and ice; the
clearance's share of a stroke; the choked leak's 0.63; the bypass factor on heat and vapour alike.

## kn-crop

Nothing found. Its laws are its sources' own fits, and what is fitted to one number is tested on another (the peak of Tremblay's baler sets it, and its mean follows). The thin net's balance `T = p r` and the foot's
area by weight over pressure are right.

## kn-dust

Nothing found. Checked: Shao and Lu's threshold, Fécan's moisture, White's flux, Marticorena's `α` and its units, AP-42's equation in its pounds and miles and its moisture curve at two and five times;
a grain's shadow `3 C / (ρ d)`; Stokes' fall; the puff's image, what it lays down, rain's `3 E R / 2 D`, the light through it along any line; whitecaps and saltating snow.

## kn-terrain-contact

**1. Note — in ground without friction the weight of the wedge counts nine times.** `bulldoze/hegedus.rs`: as `φ → 0` Vesić's `N_γ / tan φ` goes to 4 and `K_pγ` to 9, where a passive wedge in such ground
pushes back with its weight once (Rankine). In wet clay, 20 cm ahead of a wheel, that is 3 kN too much for each metre of width beside a cohesion's 30, and Wong's chart has no such value to read; a tenth of the push at the worst.

Checked and right: Hegedus and Bekker's two coefficients, Holm's share, Lyasko's slip-sinkage and its cap, the grouser's sides with Jaky's `K₀`.

## kn-weather-radiation

**1. Fault — in clear air the light grew as the sun set.** `clear.rs`: Ineichen and Perez's factor `exp(0.01 m^1.8)` for the bright ring round a low sun outgrows the air's own dimming past an air mass of 15 or so. At a turbidity of 2 the
global light fell to 73 W/m² with the sun 3° up and rose to 127 at half a degree; at 1.5 to 230. The usual codes leave the factor out, which gives 31 W/m² where 49 were measured 5° up. MENDED: it is held at what it is there; from there
down the light falls to nothing, and in ordinary air it is within 12 W/m² of Kasten and Czeplak's measured clear sky.

**2. Fault — a shaded panel got the light of the sky round the sun.** `plane.rs`, `hdkr`: the circumsolar share of the diffuse light comes from beside the sun, so what hides the sun hides it. A flat panel in a building's shade at noon got 130 W/m²
where the dome gives 58. MENDED: it goes with `lit`, as the beam does.

**3. Note — a full deck of thin high cloud takes as much light as stratus.** `cloud.rs`, `through` dims the global light by the cover alone, 75 % of it at a full one. Kasten and Czeplak's own table lets 61 % of the light through a sky of
cirrus against 25 % through one of stratocumulus. The beam goes by each deck's water and is right.

Checked and right: Spencer's series, Kasten and Young, Ineichen's 2008 turbidity with Gueymard's water, Hay–Davies–Klucher–Reindl, Brutsaert, Alduchov and Eskridge over water and ice and their slopes; Meeus' sun, equation of time, refraction and distance;
the Almanac's moon with its parallax, the phase angle, Krisciunas and Schaefer's light; the column's tridiagonal solve and the latent heat it gives back when nothing is left to dry; the rail's plate.

## kn-atmo

**1. Source put right** — `wind/profile.rs` called 0.03 m EN 1991-1-4's category II, whose roughness is 0.05 m. It is Davenport's "open" class, and the value is right for a wind measured at a weather station.

**2. Note — humidity below freezing means two things.** `moist.rs` takes it over ice there, `kn-weather-radiation` over water, as weather stations report it. At −20 °C the two differ by a fifth of the vapour, which weighs nothing in the air's density; a
frost point read from the one is a degree or two off the other's.

**3. Note — a wall's shelter ends in a step.** `wind/shelter.rs`: at eight heights behind a solid wall the wind is still 9 % down, and at eight heights and a centimetre not at all.

**4. Note — a wake over the ground blows through it.** `wake/trail.rs` moves the pair of vortices by their images in the ground, and `VortexSegment::velocity_at` leaves the images out of the wind that others feel there.

Checked and right: the standard atmosphere in each layer, up and down, and its density altitude inverted; the inversion's pressure; Sutherland; the Dryden filters' gains against their variance; the frozen field's unit variance through its trilinear lookup, and
`k × ξ`; 0.634 for the dissipation; Leishman's wake and Verhoff's jet; Lamb's pair over the ground; Sarpkaya's link times, which meet at 0.0121 and 0.2535; the Burnham–Hallock segment; Oseguera and Bowles' downburst, its 0.2357 and its continuity; the
wind's veer, clockwise with height.

## kn-weather-lightning

**1. Note — whether wood is left burning goes by the median flash's charge.** `timber.rs`, `struck`: so no negative flash ever lights a tree, though one in six carries the 20 C it takes. The strike's event has the charge that was drawn, and whoever strikes the
world's trees with this should pass it. The text said that a tenth of the steam's work stays shut in, where the number is a twentieth; put right.

Checked and right: Price and Rind twice, CIGRE's current and steepness, Berger's charges, IEC 60949's strap (5.9 and 37 MA²s), Dwight's rod and its breakdown, the rolling sphere and its ties, IEEE 80's step voltage, IEC 62305-4's loop, term by term, the shield wire's
share, the arrester's charge, the melted hemisphere.

## kn-flood

**1. Fault — a shut room lifted out of the sea kept its water for good.** `air.rs` let air bubble out of a room and never in: a holed hull with its hatches shut, hoisted clear, hung on to its water like a bottle with a finger on it, however wide the hole. MENDED: air comes in past the water at
the hole's top, so the hole's own height drives the water out. Holes of a centimetre or two, which water's skin does stop, are not told apart.

**2. Fault — air that bubbled from one shut room into another was lost.** The room it left was set to the water's pressure over the door, and the other gained nothing. MENDED: the two share it, the one harder pressed by the water's depth over the door.

Checked and right: the pairwise step in all four regimes and the volume at which each ends; Villemonte's drowned weir; the flat grate's change of law at `1.5 A / P`, where the two flows meet; the compartment's sounding by the divergence theorem; the fixed beam's `2 σ_y Z`; the first mode's static share `4B/π²` and
the centre's shift; the righting arm's sign; the slider-crank both ways, and the rod's force.

## kn-tree

Nothing found. Checked: the stem's mass, moments, bow and the height at which it breaks, each by its integral; the roots' `2x/(1 + x²)`, what they keep, and the root of its cubic; Tada's cracked strip and Sih's 2.35 for spruce; the split's released energy; the wedge; the roots' wood against the three pines dug up.

## kn-impact

Nothing found. Checked: the clamped strip's collapse and Jones' two branches with the work under them; Forrestal's `S`, the penny and the through crack; Abramowicz and Jones' box and tube; the dent's quadratic; the pane's drift and winding; the latch's ellipse; the door's diagonal, 5.7 mm; the handle's 35 g; the wedge's beams
with `π/8 − 8/9π`.

## kn-weather-surface

**1. Note — snow settles by its weight alone.** `snow.rs`: Anderson's other term, by which fresh snow's grains round and it packs by a fifth a day whatever lies on it (2.8 × 10⁻⁶ a second at 0 °C, under some 100 kg/m³), is left out, so 10 cm of powder is 86 kg/m³ after
a day at −5 °C where it would be about 100. The viscosity's own three numbers are nobody's set: SNTHERM (and VIC after it) have 3.6 × 10⁶ Pa·s with 0.08 and 0.021, against 3.7 × 10⁶ with 0.081 and 0.018 here, 2.4 times as soft at 300 kg/m³. Models differ among
themselves by more than that.

**2. Note — a fence's drift is not quite the snow it holds.** `drift.rs`: what a fence holds grows as the 2.2 power of its height and the shape drawn as the square, so 3 m of fence shows a fifth less snow than it took, and a solid wall half as much again; `reach` shortens a part-full drift and
`behind` does not.

**3. Note — snow above freezing.** `snow.rs`: `119.2 + 45 T` is the design's and not Hedstrom and Pomeroy's, who have one expression for every temperature; at 2 °C it is 209 kg/m³ against 179.

Checked and right: Kelvin's functions by their series, the plate's sag and moment, the critical speed; `1.5 / 6^⅓`; Li and Pomeroy, Pomeroy and Gray, the suspended snow's 1.546; Penman's units; Gallaway's 0.01487; the brine's quadratic and the salt's deepest; Jones' glaze; Stefan's ice under its
blankets; the linear reservoirs; Föhn's skier.

## kn-aero-rotor

Nothing found. Checked: momentum on each annulus with Prandtl's loss; the flap's exact step in its three branches and the series that takes over; Pitt and Peters' matrix against its closed inverse, term by term, and the mass flows; the quartic, whose lowered `k₄` meets the
windmill brake at 1; the lift's and drag's directions; the drag hinge's pendulum and what it hands the hub; Cheeseman and Bennett; the ice's bond, 9.1 kPa where its line gives way.

## kn-net-control

Nothing found. Checked: the three timers through their edges, a pulse asked for again while it runs, a reset; the list's stack as it is read against how it is run, blocks left over, a rung that has ended; the capacitor steps' two thirds, their draining and their turns; the transfer switch with either supply lost in every position.

## kn-suspension

Nothing found. Worked again by hand: the damper's force from its two chambers' pressures, in and out, and where it cavitates; the anti-roll bar's twist and bend one after the other; a cranked rod's hinge in a push and in a pull; the leaf stack's friction and its two given shares; the coil's set, its creep over ten years (4.0 %), its life's line and what a break leaves of its length; a wound spring's life from the book's 0.53; the foam's slope; the steering valve's two edges with the rack moving; the vane pump's leak and what an open hose holds.

## kn-track

Nothing found. Worked again by hand: the belt over soft soil (its equation's sign, the half cell's sum, the brackets of both searches); a chain's sag against its slack, and a rubber band's with its cords; the recoil spring's balance at its two ends; a stone's and mud's longer way round; the sprocket's seat, flanks and tips, and how many teeth hold what; the flange's normal and its crest; the belt of pins round its circles; a joint's drag over a wheel, its wear, and that a greased chain does come to about 3 % in the 4,000 hours it is set by; the flat on a stuck roller; the shoe's share of the ground as it comes and goes; the shear's exact step and the brittle soil's hump; the turn's three closed forms.

## kn-fire

Two faults, both mended:

- **The boundary of what a hot fleck lights** is said to run through Urban's two ends, 2 mm at 1,100 °C and 11 mm at 600, and did not: at 11 mm it asked 673 °C, and its test had been written to the number and not to the words over it. Through both ends it is `489 + 1,222 / d` °C, `d` in mm: an 8 mm fleck lights dry grass from 642 °C, where it took 708.
- **A powder extinguisher's gas** was kept as the pressure its gauge shows times its room. A gas keeps `p V` over nothing: emptied, its gauge stands at 3.3 bar and not 4.0, and a slow leak brings it to the air's pressure and no lower. Its jet is set again to empty it in the same 15 s.

Worked again by hand and right: Rothermel's sums with their ten fuel beds, Albini's green fuel and Anderson's ellipse; Alpert's jet under a ceiling and the soot that goes with its warmth; Van Wagner's crown and Schroeder's brands; Kinney and Graham's blast; the sealed room's hydrogen and its 6.8 bar; the dust's flame from its two figures, and its panels by EN 14491; Babrauskas's pools; the room's oxygen; the thick solid's warming; EN 1993-1-2's steel; the sparks' drag and cooling.

## kn-weather-synoptic

**1. Note — the spin-up is shorter than the slowest highs live.** `driver/state.rs` ran ten days before time 0, "longer than any system lives". A low takes six at most; a high of 1,400 km at 3 m/s takes 22, and some four in ten highs over ten. So the world's first days have a
few old highs too few. The words are put right and the number left: every world's weather hangs on it.

Checked and right: the seasons' and the soil's waves and the sea's slab (fifty days behind the air); the breeze; the births' chance and the three gradients they are held to; the fronts' two normals and where one runs up on the other; the meander's integral; the floor that stacked lows ease onto; Bourgouin's
areas in closed form; Stull's, Bolton's and Kunkel's fits; Marshall and Palmer's `π N₀ / Λ³`; Smith and Barstad's two delays, cell by cell, and the föhn; Queney's transform and its sign up the slope and down the lee; the valley's cold pool; the reports' groups, their steps and Beaufort's bounds.

## kn-couple-weather, its own laws

Read: every file of it but its scenes' help (`boards` to `wiper`), some 6,000 lines. Three small faults, all mended:

- **A new pole was as rotten after a load as the one it replaced.** `Taps::mend` sets up a sound pole; the save kept which poles lay down and not which had been renewed, so the rebuilt row gave it its number's rot again. The save now lists the sound ones.
- **A stroke could mend a failed arrester.** One that has failed short puts its line to earth until another is fitted. A second stroke on that line, its breaker out, laid an arc over that fault, and the arc's end cleared both. An arc now starts only on a line that is not to earth already.
- **Laying the weather on one more length of track** forgot the rail of every weather cell the new length ran through, and two days of the weather as it is stood in for what had really fallen on it.

Notes, left as they are:

1. Flakes hang in the air by a fall of 1.0 m/s in the engine's air filter and of 1.2 on glass, grilles and roofs. Both are middling flakes'.
2. A solar panel's light falls from all of it to 0.45 of it as its snow passes 10 mm: the design's own rule, which starts at its tenth millimetre and not at its first.
3. A salted patch of road goes its own way under the open sky, also where a roof stands over it.
4. The air that melts a filter's snow gives its warmth down to 0 °C, and dries the paper by its wet bulb besides: up to twice what it has, for the minutes a thaw takes.
5. A cab's own heater, as its owner last set it, is not in its save: whoever loads one sets it again, as the night scene does each step.
6. Drizzle and freezing rain wet a road, a roof and a windscreen, and do not wash a parked car's dirt.

Worked again by hand and right: the overhead span's equation of state and its one root; the tapered pole's moment, stiffness and lean; the crank-rocker of the wipers with its give, and the ice on them; the window's cable, implicit in the motor's step, its cut-out's 8 s and 20 s; the beads' and the grains' share of the view; the grille's balance; the heated screen's 75 A on its lead; the filter's drying; the bonnet's levers and its hand; the tarpaulin's threads and ropes as compliant distances, its hem's half cell; the snow on a roof, what the roof feels of it as it slides; hail's distribution, `Γ(4.5)`, its slope and its flux on a driven face; Best's and Marshall and Palmer's rain; the sea's duration, fetch and 17,050; the two tides' phases; the downhill map; drifting snow's lines, its mass to the millimetre; the snow a patch keeps when it no longer lies as the feed left it; the headlamps' veil; SolarCal; the mist by heat and mass; BS 5925's two airings; the crest and lee; the person's half sky and half ground.

## The second round: kn-math, kn-units, kn-limits, kn-camera, kn-rail-network, kn-couple-dust, kn-couple-sensors, kn-couple-tree and kn-couple-rigging

Read at c3bda01d by the same session, which wrote none of them. Four faults and seventeen calls of one kind, all mended.

- **A wheel's pickup could hang the world** (kn-couple-sensors, `pickup.rs`). The next tooth was found from the wheel's angle over the gap, `⌊θ / g⌋ + 1`. For the eleventh tooth of sixteen `11 g / g` rounds to just under 11, so the next was the eleventh again, no time off, for ever. Of rings to 2,000 teeth most have such a tooth; the one tested, of 48, has none. Teeth are counted now, and rings of 1 to 200 are gone round in a test.
- **Seventeen calls of the platform's own maths** outside the tests, five in the contact solver, whose last bit differs between a Mac and Linux: `docs/decisions.md` §1512, with a check in the build (kn-math's own promise, broken by its users).
- **The falling eye swung out on a long frame** (kn-camera, `camera.rs`). Its damped follow was summed by Euler's rule, which grows past a frame of 83 ms, and a fall is when a scene is heavy. It is solved exactly over the frame.
- **A camera whose first frame is a fall began at the world's origin** and flew to the head from there. It begins at the head.
- **A switch run through just before a buffer stop, in one roll, was not told of** (kn-rail-network, `roll.rs`), so its blades stayed whole. The switch is told of now, and the stop at the next roll, which meets it again.

Notes, left as they are:

1. `powi` is used outside the tests in some forty places. It is multiplication, but Rust does not promise its rounding across releases; the toolchain is pinned.
2. kn-math's `angle_about` is the twist about an axis with the swing taken off, not the rotation vector's part along it. Its words are put right; its callers want the twist.
3. kn-couple-dust gives alluvial silt 25 % of silt where its texture has some 65: the road formula's own roads had no more. Its words said the class's middle, and now say so.
4. A tree whose stump the world takes and whose log it refuses is left standing with a stump in it (kn-couple-tree, `fall.rs`). The world refuses only what is not finite.

Checked and right: the Jacobi rotation and its scale; the radix-2 passes and the grid's strides; the secant's nought and the proof that no look was spared wrongly; Smith's quotient; disjoint sets under their lowest member; every product of units; a frame's cant and grade; a diamond's Newton step and its flangeways; a frog's throat; a bed's least movement;
the joints' cusps; the roughness's spectra and their sum of waves; the grease that a flange and a rail share, metre for metre; a rotor's rings and their areas; a sensor's lag, wander and white noise; the laser's servo and its slopes' signs; a gyro's drift with the earth's turn; a split stem's inertia; a cone's and a capsule's frontal area;
the wire under a fallen stem; Feyrer's lives with their two factors; a whipping end's speed; the strap's slip, a quadratic with one root in range; the overrun brake's threshold and gain; the choke's table; a turn that sinks.

## The third round: kn-lod-core, kn-lod-net, kn-lod-manager, kn-lod-mech and kn-lod-systems

Read at c3bda01d by the same session, which wrote none of them. Two small faults, both mended.

- **A gauge's or a camera's pin did not wait for its build** (kn-lod-manager, `plan.rs`). The design has two kinds of pin (`lod.md` §3.1): one seen on the step promotes at once, one that the player puts there promotes from a prepared tier, its heavy data built off the simulation's threads in the quarter of a second
  it takes to put it on. The manager held only the unpinned to that, so a camera turned on a machine 250 m off promoted it in one step with nothing built, and asked for no build. It asks now, and holds it where it is until the build is taken up.
- **A near vehicle rolled back left its wheel at an angle under nought** (kn-lod-systems, `step.rs`), where its field promises 0 to a turn.

Notes, left as they are:

1. A `Reduction` finds which nodes are its own when it is attached. An element put on one of those later, or one that was parked elsewhere and comes back, is not seen by `renew`: whoever does that attaches it anew. Its one caller, the street, does neither.
2. A budget demotion that the frame's allowance puts off counts as made in that evaluation's total. The next evaluation counts it again, so the total is right a sixtieth of a second later.
3. A statistical vehicle behind one that has foundered or waits aloft takes nothing for its leader, not the next one on. Only one route in a lane has either, and nothing overtakes there.

Checked and right: the integer square root and priority, whose products stay under 2¹²⁷ at a thousand kilometres; the pins' axis test in whole numbers; the bands' edges and dwells; the queue's allowances; the preparation pool's order; Kron's reduction, its injections and what it restores; the Ward equivalent's band and its catching up;
the linkage's rows, its least motion and its virtual work; a slide's stiffness and strays; what a reduced frame carries of the parts taken out; the locker's waits; the truck's balance over a step with its wheels and flywheel in it; the car-following law and the signals' braking curve; Bekker's sinkage and what two ruts hold back; the screw's turns, a quadratic on
the interval that holds them; the heat's three stretches; the hull's cubics and its metacentre; a shown pose between steps.

## The fourth round: kn-save, kn-terrain-tool, kn-couple-lod and kn-couple-machines

Read at c3bda01d by the same session, which wrote none of them. Four small faults, all mended; none in the first two.

- **A crash mended what else had holed the radiator** (kn-couple-machines, `engine_room/wreck.rs`). A wreck is told each frame of all it has broken so far, and set the core's hole to that. A core that the fan's own blades had cut was whole again on the next frame. A crash only widens a
  hole now, in the core and in the fuel line.
- **A boat's engine had a fan's drag on its crank** (`cooling.rs`). With sea water in its core the fan is not turned, but the torque asked for it was still its clutch's at the whole slip. It has neither now.
- **Its block stood in the air it was built in.** The air at the block's skin was set with the radiator's, which a boat has not, so it kept the temperature of its first day.
- **A step's time was split wrongly for one network alone** (kn-couple-lod, `step.rs`): what keeping the world had taken before was taken out of the world's own share. Only the readout of where the time goes was wrong.

Notes, left as they are:

1. A windlass's cone runs out at `(pull − cone) / 2,000` m/s and no faster than 3, a drag of the module's own that it does not say is an estimate.
2. A heater that has stopped for low volts stays stopped until it is reset, though its supply comes back; makers do both.
3. A lip that turns about a point of its own width in one step sweeps two triangles, not a quad: each cell but the one it turns in gets its own share, and a step's turn is a fraction of a degree.

Checked and right: the save's form, its tags and its lengths, and that a bad length cannot make it reserve past its bytes; Reece's factors with Holz's heap and the slope ahead, term by term; the tip's quarter circle; the hip roof's volume; Meyerhof's lateral factors and their limit without friction; the
slice's lift and its rub over the board; the disc's segment and the share of its rub along its way; the roller's trapezoid rule and Lundberg's sinkage; the root's cable; the strut's virtual work; a stroke's sum over a cell; a retaken step's order; the engine's map through its monotone cubic; the hull's
second moments by a small heel about its waterplane's centre; a couple as two forces; the iron slab's elimination and its face over its mean; the booster's air, weighed; the coolant's flash and its cap; the pump's lock on gas; the machine's sensitivity from the network's factorisation; the jack's oil and
its catch; the shaft's planes and phases; the mirror's exact swing; a tank's breath and its water; the supply's phase after its mains.

## The fifth round: kn-couple, kn-net, kn-weather, kn-terrain, kn-flowview, kn-agent and kn-agent-host

Read at c3bda01d by the same session, which wrote none of them. Two small faults, both mended; none in kn-couple, kn-net, kn-flowview, kn-agent and kn-agent-host.

- **Ground away for a few seconds never caught up on its weather** (kn-terrain, `step/stream.rs`). A region that comes back near a machine owes its patches the time it was away, and the pace of paying it off was set by that debt alone. Patches that still waited fell
  further behind by each step's own time meanwhile, so a region away for less than about five seconds owed as much for ever, until a machine came within 256 m and it was settled at once. The pace counts the time that goes by now, and a test holds a region of 625 patches to five seconds.
- **The moon shone through storm towers** (kn-weather, `world/light.rs`). Its light was dimmed by the flat decks and not by the towers, as the sun's is. It passes through all of them now.

Note, left as it is: a place's sunlight is scaled so that its mean over the ground is the weather's own, and that mean takes the towers and the low deck as unconnected (`world/broken.rs`), though a tower stands only where the low deck is thickest. With the sun high the mean over many places is a few per
cent over the weather's, up to about a tenth under thick decks.

Checked and right: the root search's bracket and its Illinois step; a group of ports' rows, targets and what its lines give up, with the blocked inverse; Penman's evaporation with its wind at 2 m; a hailstone's speed of fall and the largest a storm holds up; the normal distribution's rank (Abramowitz and
Stegun 26.2.17); Price and Rind's flashes by the share of land; Green and Ampt's wetting front and Stefan's frost under a blanket of snow; Gatto's thaw exponents; WEPP's rills; Manning's sheet in ruts; compaction down the elastic line; a trace's fading; least-squares slopes; a tube's frames carried along it without a twist.

## The sixth round: kn-implicit

Read at c3bda01d by the same session, which wrote none of it: the solver that steps a whole machine as one system, in the world and in the stress fleet. Six faults, all mended, each with a test that failed before; the first is the only one the world could meet.

- **A hinge that closes a loop, with dry friction, gave no number** (`solver.rs`). Such a joint has no coordinate in the world's trees, so the solver is told to read it off its bodies, and it unwrapped the angle it read about the one it had not been given. Everything the friction's row
  touched then had no number either; a stop on such a hinge, or a spring, did nothing or the same. It is read off its bodies now, and a trapeze whose fourth pin rubs hangs and stops as one whose first does.
- **A push on cargo merged onto a machine was dropped** (`cargo.rs`, `solver.rs`). It goes to the machine now, and through the patch the cargo stands on, which lets go when it cannot hold it.
- **Merged cargo that was filled or emptied kept its old mass to the machine** until some other cargo merged or came off.
- **A body cut to another shape was still met by the old one's points** while the two bodies moved less than 2 mm (`pair/kept.rs`): a box on the end of a bed that was cut away stood on air.
- **A rope that slides over a bar read the wrong pull on both sides** (`step/check.rs`): one side its last before it slid, the other the two sides' mean.
- **The energy read out counted merged cargo's turning twice.**

Notes, left as they are:

1. A slide's rows take out the second-order drift of its bodies' turning but not that of its own travel while they turn (`h² q̇ ω` a step, `rows/joint.rs`): 9 µm a step for a boom that runs out at 0.5 m/s while it swings at 1 rad/s, which the next steps take back.
2. Static surfaces are the level tops of fixed boxes, a tilted box's being at its highest corner, and cargo merged onto one machine does not meet another machine's parts. The crate's head says so now; the world meets neither, since there the contacts are its own.
3. A push from a loose body on merged cargo goes to the machine and is not weighed at the cargo's patch.

Checked and right: SPOOK's `Σ` and right side, a held row's spring and damper at the step's end, and a stop's sign; the hinge's second-order terms; Catto's gyroscopic step; the spatial inertia of merged cargo and its centripetal and gravity terms; the patch's Newton-Euler load, its twist and its tip; the capstan's
ratio, its one row and the pushes that make it two tensions; the spool's layers; a rim's leaving and coming back; the ellipse's nearest point, Newton's step on `1 / size` and its tangent's stiffness; the hull and the four points a patch keeps; the box pair's fifteen axes, its clipping and its edges' closest points; the
limit surface's scaling and the relaxing pass; the kept manifold's bound on how far a point can have moved; the elimination's fill, its updates' order, the shares' order, the partial factorisation's reach and the kept forward half; the dense kernels and where they keep the pivots' reciprocals.

## The seventh round: kn-person, kn-person-motion, kn-person-interact, kn-person-crowd, kn-loadbench, kn-platform-mac and kn-terrain-world

Read at c3bda01d by the same session, which wrote none of them. Three small faults, all mended, each with a test that failed before; none in kn-person, kn-person-interact, kn-person-crowd, kn-loadbench and kn-platform-mac.

- **A sole on ground that slopes both ahead and to the side did not lie on it** (kn-person-motion, `foot.rs`). Its pitch and its roll were each taken as if the other were nought, and one after the other they left it a degree or two off a steep slope walked across. The roll is taken in the pitched
  foot now, and the sole's normal is the ground's. On a slope walked straight up, or straight along, nothing changes.
- **A load behind a block of ground weighed on it** (kn-terrain-world, `cave/bear.rs`). A wheel near a trench may bring down the ground from the trench's foot to a metre behind it, with whatever stands there. A load further back was put on the block's last cell instead of being left out, so that a truck's
  far axle, two metres and a half behind the near one, helped to break an edge it did not stand on.
- **Loose soil on a bank put its ground water deeper** (kn-terrain-world, `world/hold.rs`). How far down the water stands was measured from the top of whatever lay on the bank, and what the bank holds together with from the bank's own top: half a metre of spoil dried out half a metre of wet clay.

Notes, left as they are:

1. A climber looks for a sound rung at the next one and the one after it, and below two broken in a row waits there for good. Whether to come down is whoever sends them up's to say.
2. Walkers in a lane keep going when they will be clear in time, though to step back might be sooner; the words say whichever is sooner.
3. `PersonWorld::hash` holds the physiology's readouts and not the state under them, so that two worlds that will part in a minute can have one hash now.
4. The slips under a load on an edge know the ground as the weather has wetted it, and not what open water or the water table has soaked from beside or below, which the caving pass does know. The module says so now.
5. Ground that comes back under a sea has no water on it until the next second lays it again. A bank's own soaking is kept meanwhile, so it is weighed heavy and not held up for that second; only a change in that same second would look at it.

Checked and right: Bollo's quintic; the walk ratio and the Froude limit; Minetti's polynomial; the footfall's look ahead and its swing's apex; minimum jerk; Tolani's limb with its swivel, and mirrored; Buss's damped least squares; a wheel turned hand over hand; the ladder's statics; NIOSH's bands; the critical headway of the
Highway Capacity Manual; Helbing and Molnár's force and its ellipse; Tobler; the schedule's closed form; a level's hysteresis; what a person handed over keeps of their speed; macOS's classes and its clock. In the ground: the keys along the Z curve; Culmann's height, its quick test and the halvings; the look for steep crests a row at a
time; a plate's line; the slip's slices and widths; what each cut gives to the tick, through fill, strata and ground raised over its own height; Boussinesq's rectangle (Das 2010, §10.10) and the kneading's share; a rut's soil and its berm; the memory's log scale, its rounding, and thin cuts that add up to one deep one; the relaxing pass, its
shares by largest remainder, its nine blocks and who stays awake; a clod's rest; the table of places and the keys that move back (Knuth's Algorithm R); runs, regions and what is away; Bishop and Morgenstern's `r_u`; roofs, walls and crowns against the sun's slope; bilinear heights in whole numbers.

## The eighth round: kn-couple-person, and what others wrote of kn-couple-terrain and kn-couple-traction

Read at c3bda01d by the same session, which wrote the shoes and the soft wheel of kn-couple-terrain and the tyre's life, its rim and its ground of kn-couple-traction, and read none of those. Nine faults, all mended, each but the ladder's with a test of its own.

In kn-couple-person:

- **A seat belt's load limiter was a spring** (`belt.rs`). It let the webbing out at its force and then drew it in again with that same force, which threw whoever it held back into the seat; the point of a limiter is that it gives nothing back. What runs out at its force stays out now. And a slack belt damped its wearer; only
  a tight one does.
- **Whoever carried a load sank no deeper for it** (`ground.rs`). Their footprint, and with it what the mud and the snow hold their feet back by, was weighed without what is on their back.
- **A sleeve that had slipped off a shaft's end was still wound on it** (`snag.rs`). Brushing the shaft again some time later it went on from the turns it had, and caught at the first touch.
- **On a ladder the ball of the foot stood too far back** (`climb/body.rs`), by the way from the foot's middle to its ankle.

In kn-couple-terrain:

- **A tipper's sliding load had the wrong shape for whatever met it** (`load/bed.rs`). Its box was made half as long, as wide and as high as it is; and all of it would have stood out past the tail as it ran out, over the ground behind the truck. What others meet of it is a plate at its front now, which is on the bed to the last; its
  weight is where it was. And a load that slid was not drawn. What breaks off at the tail now takes just the momentum the load has less.
- **A hopper kept a blow for later** (`hopper.rs`). Struck while its soil ran by itself, or empty, it stored the blow, and the next arch that would have stood fell of it an hour after.
- **A slip lost soil as it went** (`slump.rs`). What each twentieth of a second cuts was rounded down to whole units of 40 µm and the rest forgotten: a millimetre a cell in the five seconds of a bank's slip.

In kn-couple-traction:

- **Backing over soft ground a tyre did not pull by its slip** (`tyre_rows/prepare.rs`). The ground's speed was worked out from the tyre's own, which has no sign, and its slip, which has: right ahead, and backing out by twice the slip. At a true slip of 0.2 it pulled as at 0.17, and braked as at more.
- **A knuckle that had sheared still said that it pulled**, by what it did the step before (`coupler_rows/hitch.rs`). The readings of a parted train went on showing it.

Notes, left as they are:

1. One number stands for how far both webbings of a belt have slipped through its buckle.
2. The swing of a loaded walker's arms is scaled by the load as their legs' is. No source was at hand for either.
3. A buffer stop met by one buffer alone slides at half its shoes' grip.
4. A detracked chain's drag is that of dry steel on all of its rollers, whatever the mud.
5. A lubricator counts an axle over its bar within half a step's roll either side, so one that brakes hard just there may be greased twice or not at all.

Checked and right: the belts' webbing and their anchors' lines; capture points and where the next foot lands; the fall and the roll; what a rung bears. The blade's shove, its pile and its cast; the bucket's mouth and its pour; the tine's slice and its slot; the vibrator, the plate, the pad's drum; Janssen and the arch over a mouth; the
circle's turn and its lies; wells, sumps and Darcy's line; the cutter and its picks; a till's stones and their sizes' share (Turcotte). Suspension rows' tangents and what a leaf has crept; a spring's rainflow and the turn that breaks next; the axle box's horn and faces; the levelling valve's row beside its network; the rack, the torsion bar and its stops; Karwatzki and the
lever's change-over; the magnet's curve and Shigley's shoes; a draft gear's four branches, what it takes up in the step it leaves its slack in, and the buffers; the rails' rows, their seats, crossings, joints, flats, wear, gauge, welds and points; the crawler's stations, Janosi's bristle as a series row, the chain on its wheels, its shoes' quarters and the
two tiers' change; the guides' climb, their stones and mud; a tyre's rows, its bore torque and its camber's; its cams over kerbs, the lanes it rests on, its rut and its climb out of it, its walls and the far tier.

## The ninth round: kn-libm, kn-physics, kn-constraint, kn-guard, kn-look-check and the twelve labs

Read at 242411d3 by the same session: of kn-physics and kn-constraint what others wrote, the rest whole. Twenty-nine faults, all mended: one in kn-libm, ten in kn-physics, three in kn-constraint, one in kn-look-check and fourteen, all small, in the labs. The engine's have tests but for the turn set
by hand; of kn-physics' twelve, ten were seen to fail on the code as it was, and kn-constraint's three.

In kn-libm: **steep powers were less exact than the rest** (`power.rs`, §1465): an exponent multiplies what the logarithm is out by.

In kn-physics:

- **A sleeper whose support was taken by hand hung in the air** (`world/let_go.rs`). A fixed slab moved away, or two bodies told not to touch, as a pair, by group or by layer, took the contact with them, and nothing awake was left to wake what had rested on it. Both wake now, and so does what a fixed body is put into.
- **`World::mass` told a thousandth of a body cut to another shape** (`world/edit.rs`): only the part that is kept at its origin.
- **A blow on one of several welded bodies met the wrong mass** (`world/impact.rs`). Its arm was taken from the struck body's middle and not from that of all of them: a bar of two cubes answered 1.9 times too heavy.
- **Cargo's hold was reckoned with the machine's mass** (`world/topology.rs`, `loaded.rs`): a tall crate stayed stuck to its bed a third of a second after it should have tipped.
- **What was put on a load that rides on a body did not count** where a hard-pressed step is split (`world/loaded.rs`).
- **A row on three shafts tied two of them** (`world/islands.rs`), so that a differential's third could sleep while the others turned.
- **A part put back had lost the water it moves and its drag** (`world/swap.rs`).
- **The machine solver kept a machine that it has no rows for** (`world/machine.rs`): water put on a part, a joint locked or made to yield, does not change how a world is joined, so it was not looked at; and it never came back afterwards. A ball in a bearing that rubs is refused too.
- **A rope with no mass, or with none that is a number, was let in** (`world/ropes.rs`), and **a body set down by hand with a turn not of unit length kept it** (`world/topology.rs`).

In kn-constraint:

- **A damped rope between two bodies' middles held up part of its load with its damper** (`lone/ropes.rs`). The way its ends go of themselves within the substep was in the general solver's row and not in the packed one: it stretched two thirds short of `m g L / (E A)`.
- **A body in flight turned otherwise when something else was in its world** (`lone/stages.rs`, `lone/substep.rs`). With a pendulum far off, or a weight on a rope, a thrown plank's spin was held fixed in space through each substep, as is right only for one that is held. It turns the same to the bit now.
- **A large block was judged by a set it no longer stood on** (`block/kept.rs`, §1513).

In kn-look-check: **a broken mesh made before anything wore it was never found** (`plugin.rs`). Meshes were looked at in the picture they were made in and by what was drawn then.

In the labs: panels one to three lines short of their own keys (damage's crane and worn yard, air and water's); a run told as clean over its first frames only (stress); smoke that stayed over the next bench while the clock was held, and a rag that gave the smoke's puffs another shape (damage); a lightning bolt drawn again after every skip, and benches not
drawn until the clock ran (weather); a table's leg bent by each corner's share of a load that stood square on it (physics); a camera's speed read at 60 pictures a second whatever they came at (levels of detail); a free camera that kept the eyes' view (person); the drawbar's keys waiting to wear the plough's shares, a kerb stone called an island, and a test of the articulated truck that
the flicker test took for another (traction); and a water main that ran four and a half times as fast as time (machines).

Notes, left as they are:

1. Damage's and weather's own keys are among those that fly the camera.
2. The plough's draft control, set on, stays set in the stony field and before the harrow, where its key does something else.
3. A saved state leaves out how a body was pressed at the last step, which the next step's split is chosen by.

Checked and right: exp, ln and pow against correctly rounded ones over a hundred million arguments; the articulated trees' passes, the general and the packed rows, the slip's Newton and the blocks' reductions, elimination orders and leaning answers; the held bodies' cache and what wakes it; the sensors, casts, forces and their frames; the guard's own rules on
themselves; every number the labs' panels read out against the readings they come from, their units, and what each key says it does.
