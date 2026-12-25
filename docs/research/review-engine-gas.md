# A fresh review of `kn-engine`'s gas and closed cycle (quality gate row W3, in part)

Static review at a9f5035b by a session that did not write the crate (session 6), reading the code against the
sources it cites. No builds and no runs: a four-hour soak held the machine. Locations are under
`crates/kn-engine/src/`. This covers `gas.rs`, `combustion/closed.rs` and `combustion/ignition.rs`; the rest of
the crate is named at the end for the next reader.

**Nothing here is wrong against its sources, and the flow function another session rewrote on 2026-12-24 is
exactly the printed one.** Two notes follow, then what was checked.

## 1. Confirmed by hand — the one-power flow function and its choking test are the printed ones

`gas.rs` was changed to take one power where Heywood's printed form has three, and it is worth saying plainly that
the new form is the old one.

With `q = Π^(1/γ)`: `Π^(2/γ) = q²` and `Π^((γ+1)/γ) = Π^(1/γ) Π = q Π`, so Heywood's
`Π^(2/γ) − Π^((γ+1)/γ)` is `q (q − Π)`, which is what the code computes.

The choking test is the same rewriting. The code asks `Π ≤ (2/(γ+1)) q`, and since
`Π ≤ L Π^(1/γ) ⟺ Π^((γ−1)/γ) ≤ L ⟺ Π ≤ L^(γ/(γ−1))` for `γ > 1`, that is exactly Heywood's
`Π ≤ (2/(γ+1))^(γ/(γ−1))`, without the fourth power the old test paid for. The crate's own test checks the two
forms against each other at 1,001 ratios for five values of `γ`, which is the right check to have left behind.

## 2. Note — the crate marks about 115 constants as an estimate or a fit, and nobody has collected them

A search for "estimate", "fitted" or "not measured" in this crate's doc comments finds about 115 places. They are
honest about themselves: the `c_v` slope of 0.20 J/(kg·K²) is called an estimate between air's 0.14 and the
products' 0.25; the exhaust's `c_p` of 1,120 is air's raised for water and CO₂; the cranked cylinder's heat-loss
velocity says it is fitted and not measured, and defends itself against Laget, Pacaud and Perrin's cranked engine
(586 and 555 K against their 587 and 555); the 1.65 on Douaud and Eyzat's delay is fitted to one thesis's knock
limit.

That honesty is what gate row R9 asks to be gathered: *every constant without a source on one list, with what it
moves*. This crate is a large part of that list and has never been read for it. The wall-heat constant is the
sharpest: the code records that Woschni's 3.26 goes with a temperature exponent of −0.53 in his own units, where
another printing gives a different pair, and the two differ by about 12 % in the heat; it picks the pair a real
engine's heats bear out and says so. R9 should carry that as a known gap rather than a settled number.

## What was checked and found right

- **The gas's thermodynamics**: `c_v(T) = 658 + 0.20 T` is 718 J/(kg·K) at 300 K, the value Incropera and
  DeWitt's table A.4 gives, so the stated anchor holds. `u(T) = aT + ½kT²` is its exact integral, and the
  temperature of an energy is found as `2u / (a + √(a² + 2ku))`, which is the root of `½kT² + aT − u = 0` written
  so that the cancellation for small `u` does not happen. `γ(T) = 1 + R/c_v(T)` follows from `c_p − c_v = R`, and
  the exhaust's `γ = c_p/(c_p − R) = 1120/833 = 1.345`.
- **Orifice flow** against Heywood appendix C: `ṁ = C_d A p_u Ψ / √(R T_u)`, the upstream side's temperature, the
  sign from which way the pressure falls, and below a 100 Pa difference a straight line in the difference that
  meets the curve at the knee, so the derivative at zero flow is bounded instead of infinite. That is what lets a
  solver take the flow implicitly.
- **Woschni's wall heat**: `h = 3.26 B^−0.2 p^0.8 T^−0.53 w^0.8` with
  `w = 2.28 S̄_p + C_2 V_d T_r (p − p_mot) / (p_r V_r)` and `C_2 = 3.24 × 10⁻³` after ignition and zero before,
  which is Heywood eqs. 12.19 and 12.20 as printed.
- **Wiebe's burn**: `x_b = 1 − exp(−a ((θ − θ₀)/Δθ)^(m+1))` with `a = 5`, so 99.3 % is burned at the end of the
  duration, which is what the doc says.
- **The two ignition delays**: the diesel's `0.44 ms (p/atm)^−1.19 exp(4650/T)` with the three constants the cited
  dissertation's table 1 gives, and the end gas's `17.68 ms (ON/100)^3.402 p^−1.7 exp(3800/T)`, which is Douaud
  and Eyzat's correlation with its published constant, times the fitted 1.65 above.
- **The closed cycle's bookkeeping**: the step is a quadratic in the new temperature because the internal energy
  is quadratic, the work is the trapezoid `½(p + p')ΔV`, and the doc states the trapezoid's own error against the
  exact isentrope (within 1 K over 28 compression points) rather than leaving it unsaid.

## What this review did not cover

`air/`, `engine/` (friction, condition, boost, cam drive), `combustion/exchange.rs` and `combustion/table.rs` were
read only far enough to see what they cite, and the crate's tests were not run. The next reader should start with
`engine/friction.rs` and `combustion/exchange.rs`.
