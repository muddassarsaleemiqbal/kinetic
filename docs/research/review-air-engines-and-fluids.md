# A fresh review of `kn-aero-surface`, `kn-aero-rotor`, `kn-engine` and `kn-net-fluid` (quality gate row W3)

Read whole at 5bdaa803 by a session that wrote none of the four (the main build), 2026-12-25, reading the code against the laws it cites. The laws were
derived again by hand; the books themselves were not to hand, so a constant marked "as recalled" was compared with memory and not with the printed page.

**`kn-engine`'s laws are right as they stand. The other three had a fault each, and one more had a slope wrong that no answer hangs on. All are mended with this review.**

## 1. Faults, mended

- **A section's wave drag started at drag divergence and not at the critical Mach number** (`kn-aero-surface/src/section.rs`, and the design it follows). At
  divergence it was nothing in place of 0.0027, a tenth past it an eighteenth of what it is. `docs/decisions.md` §1476; `wave_drag_has_its_slope_at_divergence`.
- **A broken blade shook its hub too little where its hinge stands out from the shaft** (`kn-aero-rotor/src/rotor/broken.rs`). The blade's mass was that of a rod from
  its hinge out, and its pull that of a rod from the shaft: a seventh too small with the hinge a twentieth of the radius out, and what a stub
  keeps of its inertia about the hinge was too much. Hinged at the shaft nothing changes. `a_hinge_out_from_the_shaft_moves_the_blades_weight_out`.
- **A parted water column kept no account of its hollow** (`kn-net-fluid/src/surge.rs`), so it came together at once and never slammed. `docs/decisions.md` §1477;
  `a_parted_column_comes_together_when_its_hollow_is_filled_and_slams_harder`.
- **An iced air hammer's flow had a wrong slope** (`kn-net-fluid/src/gas/hammer.rs`): the ice was counted twice in the part that goes with the air's own pressure. Newton's method takes a step more for it; the answer was right.

## 2. Notes

- **A hovering rotor and a propeller** (`Blade::axial`) read their section at the Reynolds number it was measured at; a rotor in flight reads it at its own.
- **Rime melts by glaze's density** in the ice of wings and blades, and is a good part lighter.
- **What is left of a broken flapping blade** flaps at a whole blade's frequency. Its hinge is a larger share of its length, so it should be somewhat quicker.
- **A vented tank that is overfilled** loses what does not fit without a word.
- **A hydrostatic drive's motor** has no dry friction at rest, so it does not hold its last fraction of a bar.
- **An air vessel's gas** is stepped with the pressure of the step before; good while the vessel is large beside what one step brings.
- **Comments put right:** which exponent an air vessel's gas has; how many hours at 850 and 600 °C age a catalyst as one at 950 does; that a rod's shortest length is counted in strokes.

## 3. What was checked by hand

**`kn-aero-surface`:** Prandtl and Glauert's slope; Viterna and Corrigan's four constants from the stall; Glauert's flap: `τ`, the pitching moment, and the hinge moment's slopes `b₂` and `b₃` against the integral of the
pressure, to a millionth; Wagner's lag in Jones's two terms; the bent and twisted wing's beam, its masses and its load; Langmuir and Blodgett's catch; the panels' fits; a hollow under a car as a channel; the lifting line's
sums; downwash; what stands in another's wake.

**`kn-aero-rotor`:** the blade element and momentum balance at each ring, with Buhl's or the vortex ring's branch; Prandtl's tip; Pitt and Peters's inflow and its masses; the flapping equation, its spring and offset
(`1 + 3 e / 2 (R − e)`), and the step that is exact for it; the lagging hinge and its damper; the ice's bond against `Ω² r`; the pitch links; the track's height of a blade in and out of step.

**`kn-engine`:**
- *The cylinder:* the slider crank, its volume's slope and its walls; Wiebe's burning; Woschni's and Hohenberg's heat; ignition's delay; the residual's heat; knock's integral; the first law over a cycle.
- *The turning parts:* reciprocating forces to the fourth order; firing orders and throws, with the 90° eight's and the 60° twelve's; radials; seized shells; Chen and Flynn's friction and its bore class; Walther's oil.
- *Air:* the manifold's filling; the throttle; the similarity map, its surge line and Greitzer's limit; turbines and wastegates; a Roots blower; recirculated exhaust; what a gas takes of the air's room and what a fuel's evaporation draws in.
- *The exhaust:* soot and NOx by the flame's own heat; the catalysts' heat and light-off; the filter's drop by Darcy and Forchheimer, its load read back from it, and half its soot gone in 5 minutes at 625 °C and in 50 at 375; the EPA's ageing law; a pipe's heat by
  `Nu = 0.07 Re^(3/4)`; a silencer's smoothing, `2 V Δp / (γ p Q)`; the rain cap's force; the jet's fall and that it carries what left the pipe; soot's drift down a slope of heat; steam along the mixing line; smoke by Beer and Lambert.
- *Governors:* the flyweights' droop and their implicit step; the turboshaft's control and its cycle.

**`kn-net-fluid`:**
- *Liquid:* an orifice with the pressure where it turns turbulent, from both its laws; Hagen and Poiseuille, Haaland and the blend, and Newton's method on it; a chamber's store with its hollow and its bubbles; the cylinder, the telescopic ram and the accumulator, whose oil
  is neither made nor lost; pumps and motors on either side of the switch, that they never give more than they get; a starved pump; swash units and the closed loop's heat; the tandem master cylinder's two pistons, free, together and on
  the bore's end; the counterbalance and its lag; the sensing pump, its limiter, and compensators before and after; spools with a fourth place, and their oil's force, `2 C_d C_v A Δp cos 69°`; the steering unit's meter; the breaker's rows.
- *Water hammer:* the wave's speed, Joukowsky, the characteristics with friction, the valve's and the reservoir's ends.
- *Gas:* ISO 6358 with its slopes; the isothermal pipe with its column; the first law for a tank and for a moving wall; one stage and two of a piston compressor, on the shaft by its angle; the screw's work at any pressure; the vane motor; the air spring, whose force is its volume's
  slope; the spring brake's pieces; relays, distributor, governor, protection valve; Skarstrom's dryer; a mouth's push, choked or not.

## 4. What was not

No experiment was repeated, and no engine's map was fitted again. The estimates that the files mark as such belong to row R9.
