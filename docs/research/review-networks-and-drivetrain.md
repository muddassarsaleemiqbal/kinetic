# A fresh review of `kn-net-ac`, `kn-net-dc` and `kn-drivetrain` (quality gate row W3)

Read whole at 5bdaa803 by a session that wrote none of the three (the main build), 2026-12-25, reading the code against the laws it cites. The laws were
derived again by hand; the books themselves were not to hand, so a constant marked "as recalled" was compared with memory and not with the printed page.

**The laws are right. Five faults, all in how a part passes from one state to another or in what it reports, and all mended with this review.** Notes
follow, then what was checked.

## 1. Faults, mended

- **A soft stop asked for during a soft start jumped to the whole voltage first** (`kn-net-ac/src/soft_starter.rs`). Its ramp down began from full voltage
  and not from what the motor had. It now goes down from where it stands, in the share of the time that is left:
  `a_start_broken_off_goes_down_from_where_it_stands`.
- **A cable drum paid out lost its heat** (`kn-net-dc/src/reel.rs`). It was built again, cold, with its cut-out shut: an overheated drum was cured by pulling
  a metre off it. Each metre now keeps its warmth as it goes over from one layer to the next, and the cut-out stays as it is. The workshop scene pays out
  the drum it has.
- **A partly wound drum's outer layer warmed the cable that lay on the floor** and not the air about the drum (same file). Both by `paid_out_it_keeps_its_heat`.
- **Four gearboxes did not report the heat of their meshes** (`kn-drivetrain`: `Automatic`, `Cvt`, `Planetary`, `PowerSplit`), nor a slipping belt its slip. The torque
  was taken from the shaft rightly; only `Driveline::heat` was short of it, so a book of energy would not have closed. Now it does within a
  thousandth: `what_a_box_loses_is_its_heat`.
- **A wet pack's `torque()` left out the drag** that its own words say it holds (`clutch/wet.rs`), so a powershift's meshes were loaded by a newton metre or two less than they carry.

## 2. Notes

- **A breaker opened by hand** (`Breaker::open`) never burns on a fault past its breaking capacity; one that trips does.
- **A planetary set with all three shafts turning has no mesh loss** (`Planetary::new` says so). A power split's set is such a one, and is a per cent or so too good.
- **A continuously variable box whose valve is jammed open** clamps with what is asked and not with all its pump has, as the part does not know the pump.
- **A shaft that passes its first bend** keeps its bow's stress as an elastic one until it tears, so it tears at a bow somewhat smaller than a real tube's.
- **A sleeve's clash** and a drive leg's chipped corners rest on one estimated share each, marked as such.
- **Currents a body bears** (IEC 60479-1's curves in `kn-net-ac`) are as recalled.

## 3. What was checked by hand

**`kn-net-ac`:** a motor's positive and negative sequence circuits and their torque; the third-order flux and its mean torque; the fit to a name plate; the
single-phase motor's two fields; a transformer's magnetising pulses and the decay of its inrush; a current transformer's saturation; vector groups; a
rectifier's harmonics; Stokes and Oppenlander's arc and Wilkins's in a box; the overload relay's 586, 233 and 7 s; a surge arrester's 15 × 20 kA; back-to-back capacitors' inrush.

**`kn-net-dc`:** the alternator's own limit; Shepherd's term; a cable's heat and drop; the chopper's ripple; diodes under SPICE's limits; a fast charger's
taper; a fuse's melting; star and triangle in a loom; a lamp's powers of its voltage; a lifting magnet by Fröhlich and Maxwell; the machines' exact step; the
panel after Duffie and Beckman; the capacitor's and the inductor's exact lags; relay, solenoid and tracker.

**`kn-drivetrain`:**
- *Gears:* the ratios of Lepelletier's six forward gears and reverse from the two rows of its Ravigneaux set, and what each of its packs holds, from the
  balance of the same rows; Willis's equation; a tooth's root, `σ = 2 T Y / (b m² z)`, and its life to the power −8.74; its face's, −6.61, and `Z` = 437 √MPa; a sleeve's
  clash `Δω √(k J)` through two shafts in series; a cone's torque; an orifice's share `1 / (1 + r²)`; a mesh's loss driven either way.
- *Clutches:* uniform wear; Stribeck's fall and its bound; Almen and László's spring moved to its two circles; Petroff's drag, and the flow a spinning
  plate draws, `π ρ ω² r² h³ / (20 μ)`, from the momentum of the film, with the ring it wets past there; the servo's port by ISO 6358.
- *Converter:* the capacity's five powers of the size; that its efficiency's peak is `TR₀² SR_c / (4 (TR₀ − 1))`; how its slopes are split between a
  row and two dampings, and that the three together give the law at the step's start.
- *Belts and chains:* `2 (T₀ − m v²) tanh(μ θ / 2)`; a variator's belt length and wraps, its rollers' push by virtual work, `F = θ T / (2 tan(β/2 + φ))` and
  the tension its cam feeds back; a chain's ripple, sag and spare length, its pressure angles (35° − 120°/N and 17° − 64°/N, as recalled) and where a worn one climbs.
- *Differentials:* that a bias row's cap is half of the difference it makes; uneven splits by teeth.
- *Shafts:* the hub's two slopes; Hooke's ratio and the angle it is held to; the tube's yield, its plastic torque, its critical speed and its bow; the retarders' laws and slopes.
- *The rest:* the screw's raising and lowering torques, and that it holds; a worm's two efficiencies and AGMA 6034's friction (as recalled); the leg's dogs falling into their gap, their
  blow and its hub's step at the middle; the oil bath (Changenet and Velex; Palmgren; Blok's flash and Hertz's width).

## 4. What was not

No experiment was repeated. The drivetrain's estimates that its files mark as such (a dry pin's wear, a belt's creep and glaze, what a knock chips, what an open pack is fed) belong to row R9.
