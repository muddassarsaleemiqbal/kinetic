//! What a lead-acid cell takes on charge and what ill use does to it: gas and the water it takes, sulphate left to harden, and a
//! case cracked by ice (`machines-storage.md` §2.1).
//!
//! - **Charge acceptance.** On charge a cell's voltage climbs as its plates fill: Shepherd's law as Schiffer, Sauer, Bindner,
//!   Cronin, Lundsager & Kaiser use it ("Model prediction for ranking lead-acid batteries according to expected lifetime in
//!   renewable energy systems and autonomous power-supply systems", *J. Power Sources* 168, 2007):
//!   `U − U₀ = ρ_c (I / C) (1 + M_c z / (C_c − z))`. So a full battery on an alternator takes next to nothing.
//! - **Gassing.** Beside it the cell splits water: `I_gas = I₀ (C / 100 Ah) exp(c_u (U − 2.23 V) + c_T (T − 25 °C))` (the same paper;
//!   `c_u`, `c_T` and the voltage read in the Risø report before it, Risø-R-1515, 2005). By Faraday's law an ampere-hour of it takes
//!   0.336 g of water. The energy the gases carry off is the current at water's thermoneutral 1.48 V; the rest warms the cell.
//! - **Water.** A flooded cell carries some acid over its plates; once that is gone the plates stand dry from the top down and
//!   what is dry does not work. Topping up brings them back.
//! - **Sulphate.** Below 70 % of charge the sulphate on the plates grows into crystals no charge turns back, taking plate out of use:
//!   the faster the flatter and the warmer. The rate is an estimate: no measured one was found.
//! - **Ice.** Water freezes out of the acid and leaves the rest stronger, so the ice grows as the cold deepens
//!   (`freeze::ice`), and past three tenths of it, which swells by a ninth, the case cracks. Thawed, the acid runs out.
//!
//! `ρ_c`, `M_c`, `C_c` and `I₀` are as recalled from the paper, not checked against its text.

use super::freeze::ice;
use crate::cell::T_REF;

/// The charge law's resistance, Ω·Ah, its rise as the cell fills, and the charge that rise tends to.
const RHO: f64 = 0.42;
const RISE: f64 = 0.888;
const FULL: f64 = 1.001;
/// Gassing: A a 100 Ah at 2.23 V and 25 °C, and its exponents, 1/V and 1/K.
const GAS: f64 = 0.02;
const GAS_VOLTS: f64 = 2.23;
const PER_VOLT: f64 = 11.0;
const PER_KELVIN: f64 = 0.06;
/// Newton steps to a charged cell's voltage.
const STEPS: u32 = 6;
/// The voltage at which splitting water neither heats nor cools, V.
pub(crate) const THERMONEUTRAL: f64 = 1.48;
/// Water split by an ampere-hour, g (`M / 2F`), and what a flooded cell holds, g an ampere-hour of its rating (an estimate from 10 mL of
/// acid of specific gravity 1.28, 37 % by weight).
const SPLIT: f64 = 0.336;
const HELD: f64 = 8.0;
/// The share of its water at which its plates begin to stand dry (an estimate).
const COVERS: f64 = 0.75;
/// The charge below which sulphate hardens, and the rate a flat cell at 25 °C loses its plates at, 1/s: half of what is left in 90
/// days (an estimate), twice as fast each 10 K warmer.
const HARDENS: f64 = 0.70;
const HARDENING: f64 = core::f64::consts::LN_2 / (90.0 * 86_400.0);
/// The share of ice that cracks a case (an estimate), and the time its acid takes to run out, s.
const CRACKS: f64 = 0.3;
const LEAK: f64 = 600.0;

/// What ill use has done to a cell.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Condition {
    /// The share of its plates lost to hard sulphate.
    pub sulphate: f64,
    /// The share of its water it still has.
    pub water: f64,
    /// Whether its case is cracked.
    pub cracked: bool,
}

impl Condition {
    /// A new cell's.
    pub(crate) const NEW: Self = Self { sulphate: 0.0, water: 1.0, cracked: false };

    /// The share of its plates that work.
    #[must_use]
    pub fn active(&self) -> f64 {
        (1.0 - self.sulphate) * kn_math::det::min(self.water / COVERS, 1.0)
    }

    /// Moves it on by `dt` seconds at charge `z`, `warm` times as fast as at 25 °C, its gassing having split water with `split` of its
    /// capacity in charge.
    pub(crate) fn step(&mut self, z: f64, warm: f64, split: f64, dt: f64) {
        self.water = kn_math::det::max(self.water - split * SPLIT / HELD, 0.0);
        if self.cracked {
            self.water *= kn_math::det::exp(-dt / LEAK);
        }
        let short = (HARDENS - z) / HARDENS;
        if short > 0.0 {
            self.sulphate = 1.0 - (1.0 - self.sulphate) * kn_math::det::exp(-HARDENING * warm * short * dt);
        }
    }

    /// Whether its ice cracks its case at charge `z` and temperature `t` (K).
    pub(crate) fn chill(&mut self, z: f64, t: f64) {
        self.cracked |= ice(z, t) > CRACKS;
    }
}

/// The resistance of a cell of `amp_hours` to charge with its plates at charge `z`, Ω.
pub(crate) fn acceptance(amp_hours: f64, z: f64) -> f64 {
    let z = kn_math::det::clamp(z, 0.0, 1.0);
    RHO / amp_hours * (1.0 + RISE * z / (FULL - z))
}

/// The gassing current of a cell of `amp_hours` at `volts` and temperature `t` (K), A.
fn gassing(amp_hours: f64, volts: f64, t: f64) -> f64 {
    let exponent = PER_VOLT * (volts - GAS_VOLTS) + PER_KELVIN * (t - T_REF);
    GAS * amp_hours / 100.0 * kn_math::det::exp(kn_math::det::min(exponent, 50.0))
}

/// The voltage at which a cell of `amp_hours` at `t` (K), taking its charge through `resistance` over `rest`, is given `amps`, and its
/// gassing there, A. Either way out alone would stand it higher, so Newton's method comes down from the lower of the two, on a
/// curve that only steepens, and is there in a few steps.
pub(crate) fn given(amp_hours: f64, t: f64, (rest, resistance): (f64, f64), amps: f64) -> (f64, f64) {
    let still = GAS * amp_hours / 100.0 * kn_math::det::exp(PER_KELVIN * (t - T_REF));
    let all_gas = GAS_VOLTS + kn_math::det::ln(kn_math::det::max(amps / still, 1e-12)) / PER_VOLT;
    let mut v = kn_math::det::min(rest + resistance * amps, kn_math::det::max(all_gas, rest));
    for _ in 0..STEPS {
        let gas = gassing(amp_hours, v, t);
        v -= ((v - rest) / resistance + gas - amps) / (1.0 / resistance + PER_VOLT * gas);
    }
    (v, amps - (v - rest) / resistance)
}

#[cfg(test)]
mod tests;
