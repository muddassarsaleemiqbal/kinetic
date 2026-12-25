# A fresh review of kn-fault, kn-geom, kn-sparse, kn-wear and kn-rail

Gate row W3 asks that every crate be read by a session that did not write it. These five were read on
2026-12-25 by the session that owns the G-collapse scene, which has written nothing in any of them. Three faults
came out of it and are mended on main; what is left here is the notes, which are not faults and are not mended.

Line numbers are as of `455c3a63`. Each note says what is true of the code, not what ought to be done about it:
the crates' own sessions decide that.

## What was mended, with its commit

- **`kn-rail`, the welded track's worked example** (`ee44cc43`). The header worked `2 E A α ΔT` for a pair of
  60E1 rails warmed 40 K and wrote 2.6 MN, where the arithmetic gives 1.46 MN: 207 GPa, 76.7 cm² a rail,
  11.5 µm/m/K. The code was right and the example 78 per cent out, which is the worse way round, because the
  example is what a reader checks their understanding against. A test now pins 1.460675 MN to a part in 100,000.
- **`kn-rail`, the elliptic-integral series** (`c3bda01d`). The small-modulus series for the difference of the
  complete elliptic integrals had `45 e⁴/256` where Abramowitz and Stegun §17.3.11 and §17.3.12 give `15 e⁴/64`,
  in both of the two places it is written. A test now holds the series against the arithmetic-geometric means
  across the modulus where the one takes over from the other.
- **`kn-wear`, a slipping clutch** (`dbbce663`). Archard in energy form is `dh = k E / (μ A N)`, and the μ in it
  is the one the facing is rubbing at, because a slip of the same energy at half the friction slides twice as far.
  `Clutch::slip` divided by the clean cold coefficient, so a faded facing wore half what it should, a glazed or
  oiled one less again, and the rivets' own 0.18 counted as 0.30. Its sibling `Pad::absorb` has always used the
  friction at the temperature it was given, which is how the fault showed.

## Notes: a zero in a part's own specification leaves the crate as an infinity

None of these can happen from the physics. Each needs a part built with a zero where a positive number belongs,
and then the crate hands an infinity or a NaN to whatever called it rather than refusing the part. The crates
elsewhere guard exactly this way (`ageing.rs:12` floors its halving at 1e-9; `universal.rs:59` floors its arm at
1e-4; `oil_discs.rs:60` tests its determinant; `bush.rs:95` and `mount.rs:77` test their divisors), so the five
below read as oversights rather than as a decision taken.

1. **`kn-wear/src/brake.rs:179`**, `exp((T − fade) / self.rise)`. A pad whose charring scale is zero gives an
   infinite or a zero wear coefficient, depending on which side of its fade temperature it is.
2. **`kn-wear/src/brake.rs:191`**, `… / self.area.value()`. A pad of no area wears infinitely deep in one rub.
3. **`kn-wear/src/brake.rs:198`**, `energy / self.friction_at(temperature)`. A pad whose compound has no friction,
   or one soaked until its wet factor is zero, turns a finite braking energy into an infinite slide. This is the
   same division the clutch fault was in, and the clutch's is floored at 1e-12 since `dbbce663`.
4. **`kn-wear/src/bearing.rs:118`**, `1e6 · (C/P)^p`. A bearing asked for its life at no load gets an infinite
   life, which is defensible, and one with no dynamic rating asked at no load gets a NaN, which is not.
5. **`kn-wear/src/bearing.rs:139`**, `contamination · fatigue_limit / load`. The same zero load, in the term that
   ISO 281 reads as the load's share of the fatigue limit.

## Note: the sparse solver does not pivot, and does not say so

`kn-sparse/src/lu.rs:249`, `factor_with`, takes each row's diagonal entry as its pivot and never interchanges
rows. For the networks the crate serves that is the right choice and needs no apology: a resistive network's
modified nodal matrix is symmetric and diagonally dominant, so its diagonal is never the wrong pivot, and the
crate buys a great deal of speed by leaving the search out. What is missing is the sentence saying so. The error
it raises reads "a pivot was zero or not finite: the network has a node no conductance reaches, or a value blew
up" (`lu.rs:18`), which is true of the networks it is given but would mislead anyone who handed it a matrix that
merely wants a row swapped: that matrix is not singular, and the crate would call it singular. Three lines of
doc on `Lu` would close it.

## What could not be checked here, and is not claimed either way

- The **S1002 wheel profile's fourteen arcs** (`kn-rail/src/profile.rs`). EN 13715 is a paid standard and the
  owner has been advised not to buy it. The 60E1 rail head beside it was checked and is right: R300, R80 and R13
  from the crown out, a head 72 mm wide, the gauge measured 14 mm under the top.
- The **coupler's knuckle shear loads**, 2.2 MN Type E and 3.8 MN Type F. The AAR's own figures are paid.
- One **impact formula in the wheel flat's blow** (`kn-rail/src/flat/roll.rs`). The code uses the standard
  saturating form, `min(V, √(a r)) · L / r`, which is what the roller literature gives; the module's own prose
  derives a free fall that comes to about half of it above the critical speed. Vér, Ventres and Myles (1976) is
  paid, so which of the two the paper means is open. The formula is the one to keep either way.

Whoever signs off the gate rows that rest on those three should mark them as resting on sources we do not hold,
rather than as checked.

## What was checked by hand and found right

So that nobody reads them again: the ISO 281 life factors and every `a_ISO` constant; IEC 60085's Arrhenius
clock, `B = ln2 · T_c (T_c + ΔT½) / ΔT½`, and the three crates that share it; Archard in both its forms;
water's 2.59 MJ/kg; ASTM D341; ISO 16889 and ISO 4406:2021; the lip seal's Poiseuille leak and its 0.06 N·m and
19 W; the universal joint's `2β/π` and its cosine ratio to the ten-thirds; the clutch's uniform-pressure mean
radius `⅔(R³ − r³)/(R² − r²)`; the two-lump oil bath's implicit solve, term by term; Nadal's criterion;
Polach's creep with Kalker's coefficient derived to match; Johnson's `B/A` rewrite; Hetényi's Winkler pressure;
the energy-form bending stencil; the FRA's ballast conversions; Braghin and Lewis's three wear regimes; the
level-crossing times; EN 50318's pantograph; and the flat's `L³/12r`.
