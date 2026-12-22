//! Flammable gas gathering in a closed space, and what happens when it is lit (`damage-wear-impacts.md` §7;
//! `machines-storage.md` §2.1's battery that gives off hydrogen).
//!
//! - **Gathering.** The space is well mixed: gas comes in, air blows through, and its share goes to what the two make
//!   of it, `x → s / (s + q)`, by `V / (s + q)`.
//! - **What lights.** Between the gas's limits in air. A thin mixture burns only in part: hydrogen's flame climbs from
//!   4 % but goes down, and so through the whole space, only from 9 % (Coward and Jones, *Limits of Flammability of Gases
//!   and Vapors*, US Bureau of Mines Bulletin 503, 1952). Between, the share that burns goes evenly from none to all.
//! - **How hard.** Shut in, the burnt gas keeps all its heat and its pressure goes up as its temperature does, less
//!   the molecules the burning joined: `P = P₀ (n₁/n₀) T₁/T₀`. The heat capacity rises with temperature so that the best
//!   hydrogen mixture gives NFPA 68's 6.8 bar over the air (2013, Table C.1(a)).
//! - **What breaks.** A box that holds less than that bursts, letting go of what the gas holds at the pressure it burst at
//!   and all it burns after: `E = P V / (γ − 1)`, with the pressure it would have reached.

use kn_units::{CubicMeters, CubicMetersPerSecond, Joules, Kelvin, Pascals, Seconds, SquareMeters};

/// A flammable gas.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gas {
    /// The least and the most of it in air that burns, by volume.
    pub limits: [f64; 2],
    /// The share from which its flame reaches the whole space.
    pub whole: f64,
    /// The heat a mole of it gives, J (the water left as steam).
    pub heat: f64,
    /// The moles of oxygen a mole of it takes.
    pub oxygen: f64,
    /// The moles it and its oxygen lose in burning, for each mole of it.
    pub joined: f64,
}

/// Hydrogen.
pub const HYDROGEN: Gas = Gas { limits: [0.04, 0.75], whole: 0.09, heat: 241.8e3, oxygen: 0.5, joined: 0.5 };

/// Air's share of oxygen, its pressure at sea level, Pa, and its ratio of specific heats.
const OXYGEN: f64 = 0.2095;
const AIR: f64 = 101_325.0;
const GAMMA: f64 = 1.4;
/// A mole's heat capacity at constant volume, J/K, cold, and its rise for each kelvin over the start (set by hydrogen's
/// 6.8 bar at 29.6 %).
const COLD: f64 = 21.0;
const RISE: f64 = 3.68e-3;
/// Air through a pair of openings by itself: 1 m³/h for each 28 cm² of each (EN 62485-2:2018, §7.3).
const DRAUGHT: f64 = 1.0 / 3_600.0 / 28e-4;

/// The air that goes through a space by itself, with an opening of `area` low down and another high up.
#[must_use]
pub fn draught(area: SquareMeters) -> CubicMetersPerSecond {
    CubicMetersPerSecond::new(DRAUGHT * area.value())
}

/// What lighting it did.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Blast {
    /// The most the pressure in the space rose over the air outside.
    pub pressure: Pascals,
    /// Whether the space burst.
    pub burst: bool,
    /// What it let go of, bursting.
    pub energy: Joules,
}

/// A closed space with gas in its air.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Headspace {
    volume: CubicMeters,
    share: f64,
}

impl Headspace {
    /// A space of `volume`, full of air. `None` if it holds nothing.
    #[must_use]
    pub fn new(volume: CubicMeters) -> Option<Self> {
        (volume.value() > 0.0).then_some(Self { volume, share: 0.0 })
    }

    /// The share of gas in its air, by volume.
    #[must_use]
    pub const fn share(&self) -> f64 {
        self.share
    }

    /// Lets it out, all of it: the lid is off.
    pub const fn clear(&mut self) {
        self.share = 0.0;
    }

    /// One step of `dt` with `gas` coming in and `air` blowing through.
    pub fn breathe(&mut self, gas: CubicMetersPerSecond, air: CubicMetersPerSecond, dt: Seconds) {
        let gas = kn_math::det::max(gas.value(), 0.0);
        let through = gas + kn_math::det::max(air.value(), 0.0);
        if through > 0.0 {
            let end = gas / through;
            self.share = end + (self.share - end) * kn_math::det::exp(-through * dt.value() / self.volume.value());
        }
    }

    /// Whether a flame or spark lights it, as `gas`.
    #[must_use]
    pub fn lights(&self, gas: &Gas) -> bool {
        let [least, most] = gas.limits;
        (least..=most).contains(&self.share)
    }

    /// A spark in it at `t`, its walls holding `strength` over the air outside: what that did, or `None` if nothing lit.
    pub fn spark(&mut self, gas: &Gas, t: Kelvin, strength: Pascals) -> Option<Blast> {
        if !self.lights(gas) {
            return None;
        }
        let [least, _] = gas.limits;
        let reach = kn_math::det::clamp((self.share - least) / (gas.whole - least), 0.0, 1.0);
        let burnt = kn_math::det::min(self.share, (1.0 - self.share) * OXYGEN / gas.oxygen) * reach;
        let rise = pressure(gas, burnt, t);
        let burst = rise > strength.value();
        self.share = if burst { 0.0 } else { (self.share - burnt) / (1.0 - gas.joined * burnt) };
        let energy = if burst { rise * self.volume.value() / (GAMMA - 1.0) } else { 0.0 };
        let held = kn_math::det::min(rise, strength.value());
        Some(Blast { pressure: Pascals::new(held), burst, energy: Joules::new(energy) })
    }
}

/// The pressure over the air outside that a sealed space at `t` reaches with a share `burnt` of its gas burnt, Pa.
fn pressure(gas: &Gas, burnt: f64, t: Kelvin) -> f64 {
    // The burnt gas's temperature rise: `COLD ΔT + RISE ΔT² = burnt × heat`.
    let rise = (kn_math::det::sqrt(COLD * COLD + 4.0 * RISE * burnt * gas.heat) - COLD) / (2.0 * RISE);
    AIR * ((1.0 - gas.joined * burnt) * (1.0 + rise / t.value()) - 1.0)
}

#[cfg(test)]
mod tests;
