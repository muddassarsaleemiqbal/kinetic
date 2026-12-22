//! How air leaves (`tyres.md` §3.2): permeation through the liner, and holes (punctures, cuts, an unseated bead) as
//! sharp-edged orifices.
//!
//! **Permeation** (NHTSA, FMVSS 138, Docket 2005-20586): `dm/dt = −(m − m_atm) / τ_perm`, `τ_perm = 8.755 × 10⁷ s`,
//! about 3 % of the gauge pressure a month.
//!
//! **Orifice** (ISO 6358-1:2013): a hole of area `A` with discharge coefficient `C_d = 0.60` passes, choked,
//!
//! ```text
//! ṁ* = C_d A p_abs √(γ / (R T)) (2 / (γ + 1))^((γ+1) / (2(γ−1)))       while r = p_atm / p_abs ≤ b = 0.5283
//! ṁ  = ṁ* √(1 − ((r − b) / (1 − b))²)                                   subsonic, ISO 6358-1's elliptic law
//! ```
//!
//! `b` is the isentropic critical ratio of air (`γ = 1.4`). In the choked phase `ṁ ∝ m` at a fixed volume and
//! temperature, so a tyre blows down exponentially with `τ = V / (C_d A K √(R T))`, `K` the factor above.
//!
//! The step decays the air above the atmosphere's share with its rate frozen at the step's start,
//! `m₁ = m_atm + (m₀ − m_atm) e^{−k h}`, `k = ṁ(m₀) / (m₀ − m_atm)`: it never overshoots the atmosphere, is stable at
//! any step, and is exact for permeation.

use kn_units::{CubicMeters, Kelvin, Kilograms, KilogramsPerSecond, Pascals, Seconds, SquareMeters};

use super::cavity::{ATMOSPHERE, Cavity, R_AIR};

/// The ratio of specific heats of air.
pub const GAMMA: f64 = 1.4;

/// The critical pressure ratio `b = (2 / (γ + 1))^(γ / (γ − 1))` of air, to four places as ISO 6358-1 states it.
pub const CRITICAL_RATIO: f64 = 0.5283;

/// The discharge coefficient of a sharp-edged hole.
pub const DISCHARGE: f64 = 0.60;

/// The permeation time constant of a car tyre's liner (FMVSS 138).
pub const PERMEATION: Seconds = Seconds::new(8.755e7);

/// The choked flow factor `√γ (2 / (γ + 1))^((γ+1) / (2(γ−1)))`.
fn choked_factor() -> f64 {
    libm::sqrt(GAMMA) * libm::pow(2.0 / (GAMMA + 1.0), (GAMMA + 1.0) / (2.0 * (GAMMA - 1.0)))
}

/// The mass flow out of a hole of area `hole` from air at `absolute` pressure and `temperature` into the atmosphere.
#[must_use]
pub fn mass_flow(hole: SquareMeters, absolute: Pascals, temperature: Kelvin) -> KilogramsPerSecond {
    flow(hole, (absolute, ATMOSPHERE), temperature)
}

/// The mass flow through a hole of area `hole` from air at `from` to where it stands at `to`, both absolute, at `temperature`.
fn flow(hole: SquareMeters, (from, to): (Pascals, Pascals), temperature: Kelvin) -> KilogramsPerSecond {
    let (p, t, a) = (from.value(), temperature.value(), hole.value());
    if p.is_nan() || p <= to.value() || t.is_nan() || t <= 0.0 || a.is_nan() || a <= 0.0 {
        return KilogramsPerSecond::new(0.0);
    }
    let choked = DISCHARGE * a * p * choked_factor() / libm::sqrt(R_AIR * t);
    let r = to.value() / p;
    if r <= CRITICAL_RATIO {
        return KilogramsPerSecond::new(choked);
    }
    let x = (r - CRITICAL_RATIO) / (1.0 - CRITICAL_RATIO);
    KilogramsPerSecond::new(choked * libm::sqrt((1.0 - x * x).max(0.0)))
}

/// The air left after a step of `step` through a hole of area `hole` and the liner, in `volume` at `temperature`.
#[must_use]
pub fn bleed(
    air: Kilograms,
    hole: SquareMeters,
    (volume, temperature): (CubicMeters, Kelvin),
    step: Seconds,
) -> Kilograms {
    let ambient = Cavity::fill(Pascals::new(0.0), temperature, volume).value();
    let excess = air.value() - ambient;
    if excess.is_nan() || excess <= 0.0 {
        return air;
    }
    let absolute = Cavity::pressure(air, temperature, volume);
    let rate = mass_flow(hole, absolute, temperature).value() / excess + 1.0 / PERMEATION.value();
    Kilograms::new(ambient + excess * libm::exp(-rate * step.value().max(0.0)))
}

/// An air line on a tyre's valve, or a blast tank's nozzle at its bead.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct AirLine {
    /// The gauge pressure it holds.
    pub supply: Pascals,
    /// The narrowest it is.
    pub bore: SquareMeters,
}

impl AirLine {
    /// The air it gives in a step of `step` to `air` in `volume` at `temperature`: its orifice's flow, and no more than evens the two
    /// pressures out.
    #[must_use]
    pub fn gives(&self, air: Kilograms, (volume, temperature): (CubicMeters, Kelvin), step: Seconds) -> Kilograms {
        let from = Pascals::new(self.supply.value() + ATMOSPHERE.value());
        let rate = flow(self.bore, (from, Cavity::pressure(air, temperature, volume)), temperature).value();
        let even = Cavity::fill(self.supply, temperature, volume).value() - air.value();
        Kilograms::new((rate * step.value().max(0.0)).min(even.max(0.0)))
    }
}
