# A fresh review of `kn-rope`, `kn-electric-machine` and `kn-storage` (quality gate row W3)

Read whole at 99c15875 and 5bdaa803 by a session that wrote none of the three (the main build), 2026-12-25, reading the code against the
laws it cites. The laws were derived again by hand; the books themselves were not to hand, so a constant marked "as recalled" below was
compared with memory and not with the printed page.

**The laws are right. Two small faults, both mended with this review.** Six notes follow, then what was checked.

## 1. Fault, mended: a drum of whole turns could hold one turn fewer

`kn-rope/src/spool.rs`, `Spool::radius`: the turns in a layer are the floor of width over rope diameter. In doubles `0.344 / 0.008` is
42.999…, so a drum made to hold 43 turns held 42; of 1,500 pairs of round sizes tried, 70 lost a turn so. The rope then climbed to its next
layer one turn too soon. The floor now forgives a billionth of a turn;
`a_drum_of_whole_turns_holds_them_all` holds it.

## 2. Fault, mended: the six-pulse rectifier's constant was wrong in its seventh figure

`kn-electric-machine/src/drive/dc_link.rs`, `SIX_PULSE`: it stood as 1.3504740780879, and `3√2/π` is 1.3504744742357. That is 0.2 mV on a 540 V
link, which no one would see, but its sixteen figures claimed more than they held. It is now written as the expression.

## 3. Notes

- **A spool's radius jumps** from one layer to the next. A real rope climbs over the last part of a turn. The step is the diameter times 0.87,
  so a hoist's speed jumps by a few per cent at a layer's end; the drum's torque with it.
- **`tangent::common` converges faster than its comment says** (quadratically where the rims lie in one plane). The comment errs on the safe side.
- **The field limiter's curve** (`synchronous/excitation.rs`), `33.75 s / (e² − 1)`, gives 10.1, 29.8, 60 and 133 s at 2.08, 1.46, 1.25 and 1.12 times the rated
  field. The standard's own table has 10, 30, 60 and 120, so at the mildest overload the limiter waits a tenth longer than the table.
- **The spinning magnet machine behind its diodes** (`pmsm/coasting/bridge.rs`) goes by a table worked out once outside the repository, in SciPy. A
  test runs the same circuit again in Rust, so the table can be made anew.
- **A lead-acid cell's sulphate** (`lead_acid/abuse.rs`) takes plate out of use and leaves the state of charge as it was, so the charge that lay on that
  plate goes with it, which is what happens; the book of energy (`pack/power.rs`) does not name that loss.
- **A supercapacitor's ageing** leaves its voltage and takes its capacitance, so its stored energy falls by as much, unnamed. The file says why.

## 4. What was checked by hand

**`kn-rope`:** the layer step `d √3 / 2`; the capstan's `T₂ = T₁ e^(μθ)` and which way it holds; the tangent points' sides; the soft row's `β` and
`γ` from stiffness and damping; `ζ = ω τ / 2` of a Kelvin-Voigt span; half a span's weight to each end and `T ± w Δh / 2`; the sag `w g⊥ L² / 8 T`; what splitting
a node in and merging it out does to momentum and energy; the elastic bound on a merge; the quadratic that gives a node its place back; `ω²` of a tight node.

**`kn-electric-machine`:**
- *Permanent-magnet machine:* torque, voltages, copper loss; most torque per ampere (the corrected sign of §200); most torque per volt, whose
  stationary points are `2C cos²φ − B cos φ − C = 0`; that the voltage falls along the current circle and crosses once; the shorted machine's
  current, from `0 = R i_d − X_q i_q`, `0 = R i_q + X_d i_d + E`; the diodes' two current parts; the braking torque's sign for a shaft turning
  either way; the iron's torque `k p √(p ω) λ²`, that is `k ω_e^1.5 λ²` over the shaft's speed; the magnet's knee.
- *Synchronous machine:* that the three flux equations settle to the classical steady state; the cascade's closed form; the 2 × 2 solve for the step's end's current,
  sign by sign; the centre of inertia; the damping torque per unit; the loss-of-field circle; the out-of-step lines, 120° apart at `X / 2 · tan 30°`; the synchroniser's three limits (as recalled, IEEE 1547-2018 Table 5).
- *Drives:* the overload's 60 s at 1.5 times from rated running, `201 ln(1.25 / 0.9275) = 60.0`; the link's residual, which rises with the voltage; the two-body
  heat sink's books, in which the chips' own heat is taken off what goes into the sink.
- *Heat:* the three-body network's rows, whose off-diagonals match; the permitted rises of IEC 60034-1 (as recalled); the cage motor's scaling by mass and surface.

**`kn-storage`:**
- *Cells:* the two exact lags and their line; hysteresis falling to −1 on discharge; Bernardi's heat with its reversible part; Fritsch and Carlson's slopes.
- *Lead-acid:* the two wells' closed form; the table's span `ln 600`; `SG + 0.84 V` at both ends; 0.336 g of water and 0.42 L of hydrogen an ampere-hour from Faraday's
  constant; that Newton's steps come down to the root from one side only; the ice left when water freezes out.
- *Lithium:* Schmalstieg's α and β (as recalled); that equivalent time gives the closed form however it is cut; the three reactions' `E / R` from their joules a
  mole; the hot spot's `4 π k r` and its front's length.
- *Pack:* the string's line with its bleeds; the row's tridiagonal solve; the fuse, 17,900 A²s and 19 s at twice its rating for 350 A as its comment has it; the books' signs; SplitMix64's constants.
- *Tanks:* `ω²`, `m₁` and `h₁` from the potential flow; the `96 / π⁴` between the first mode and the liquid at rest on a slope; a barrel's segment, its integral and its centre; the
  half-full barrel's 1.3557 (the fit gives 1.3561); the exact oscillator; the wedge and the trapezoid of `reach.rs`, their slopes, places and lifts; Simpson's rule being exact between kinks.
- *Supercapacitors:* the charge's quadratic, the leakage at the step's end, the energy; six times the ageing at 2.95 V.

## 5. What was not

No scene was run for this and no experiment repeated: the crates' own tests carry those. The estimates each file marks as such (hysteresis, open-circuit curves of the three lithium kinds, sulphate's
rate, the arc's roots) are still estimates and belong to row R9.
