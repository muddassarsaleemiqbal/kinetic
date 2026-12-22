//! What a flash does to metal and to people (`weather-precip.md` §3.3).
//!
//! **Metal.** At the arc's root the flash's charge falls through the electrode's own voltage drop, and that heat melts the
//! metal under it: a hemisphere of V = η U Q / (ρ (c ΔT + L)), with U = 10 V and η = 0.875 (Chew & Lee, *Journal of the
//! Institution of Engineers, Malaysia* 82(2), 2021, who set the hemisphere's radius to the sheet's thickness where it
//! just burns through). For steel that gives 4 mm at 109 C, where IEC 62305-3 asks for 4 mm of steel to keep a flash of 100 to
//! 200 C out of a tank.
//!
//! **People.** A stroke into the ground spreads as from a hemisphere, so the ground stands at ρ I / (2 π r) a distance r
//! off, and no nearer than the field ρ I / (2 π r²) stays under the 400 kV/m that breaks soil down (as an earth rod's does,
//! [`crate::earth`]). A person's feet a pace apart touch two of those potentials, and the difference drives a current up one
//! leg and down the other through 1,000 Ω of body and 3 ρ Ω under each foot (IEEE Std 80-2013, §7 and §8). Little of it passes
//! the heart: 0.04 of what the same current from hand to feet would send there (IEC 60479-1:2018, table 12). An impulse of
//! 10 to 50 J through the body puts a heart into fibrillation (Dalziel's experiments, as Hanaffi et al. 2015 review them).
//! The legs give way far under that; 100 µC, the charge of one pulse of a police stun gun, is taken as enough: an estimate.

use kn_math::det;
use kn_units::{
    Amps, Coulombs, Joules, JoulesPerKilogram, JoulesPerKilogramKelvin, Kelvin, KilogramsPerCubicMeter, Meters,
    SquareMeters, Volts,
};

use crate::earth::{BREAKDOWN, Earth};
use crate::storm::Stroke;

/// The voltage drop at an arc's root, V, and the share of its heat that melts what is under it (Chew & Lee 2021).
const ROOT: f64 = 10.0;
const MELTS: f64 = 0.875;
/// The air's temperature a sheet is taken to start at, K.
const START: f64 = 293.15;
/// A body's resistance, Ω, and a pair of feet's in series on ground, Ω per Ω·m (IEEE Std 80-2013).
const BODY: f64 = 1_000.0;
const FEET: f64 = 6.0;
/// A pace: what a step voltage is read across, m (IEEE Std 80-2013).
const PACE: f64 = 1.0;
/// The heart's share of a foot-to-foot current against a hand-to-feet one (IEC 60479-1).
const HEART: f64 = 0.04;
/// The least energy through the body that may stop a heart, J, and the least charge that drops the legs, C.
const FIBRILLATES: f64 = 10.0;
const DROPS: f64 = 100.0e-6;

/// A metal a flash may burn through.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Metal {
    /// Its density.
    pub density: KilogramsPerCubicMeter,
    /// Its heat capacity per mass.
    pub capacity: JoulesPerKilogramKelvin,
    /// Where it melts.
    pub melts: Kelvin,
    /// Its latent heat of melting.
    pub fusion: JoulesPerKilogram,
}

/// A temperature of `t` kelvin, for the constants.
const fn kelvin(t: f64) -> Kelvin {
    match Kelvin::new(t) {
        Some(k) => k,
        None => Kelvin::ABSOLUTE_ZERO,
    }
}

impl Metal {
    /// Plain carbon steel, its melting taken as iron's (Incropera & DeWitt 2011, Table A.1; CRC Handbook: 1,811 K,
    /// 247 kJ/kg).
    pub const STEEL: Self = Self {
        density: KilogramsPerCubicMeter::new(7_854.0),
        capacity: JoulesPerKilogramKelvin::new(434.0),
        melts: kelvin(1_811.0),
        fusion: JoulesPerKilogram::new(247.0e3),
    };

    /// Aluminium (the same tables: 2,702 kg/m³, 903 J/(kg·K), 933 K, 397 kJ/kg).
    pub const ALUMINIUM: Self = Self {
        density: KilogramsPerCubicMeter::new(2_702.0),
        capacity: JoulesPerKilogramKelvin::new(903.0),
        melts: kelvin(933.0),
        fusion: JoulesPerKilogram::new(397.0e3),
    };

    /// How deep a flash of `charge` melts it: the hemisphere's radius.
    #[must_use]
    pub fn melted(&self, charge: Coulombs) -> Meters {
        let warmed = self.capacity.value() * (self.melts.value() - START) + self.fusion.value();
        let volume = MELTS * ROOT * charge.value().abs() / (self.density.value() * warmed);
        Meters::new(det::pow(3.0 * volume / core::f64::consts::TAU, 1.0 / 3.0))
    }

    /// The hole a flash of `charge` burns through a sheet `thick`, if it burns through: the melted hemisphere's circle at
    /// the sheet's far face.
    #[must_use]
    pub fn hole(&self, charge: Coulombs, thick: Meters) -> Option<SquareMeters> {
        let (r, t) = (self.melted(charge).value(), thick.value());
        (r > t).then(|| SquareMeters::new(core::f64::consts::PI * (r * r - t * t)))
    }
}

/// What a stroke into the ground does to a person standing on it.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Shock {
    /// The voltage between their feet, a pace apart along the ground's fall.
    pub across: Volts,
    /// The current's peak through them.
    pub current: Amps,
    /// The energy it leaves in their body.
    pub energy: Joules,
    /// The charge it carries.
    pub charge: Coulombs,
}

/// What a shock does to whoever takes it.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Harm {
    /// Felt, if that.
    Felt,
    /// The legs give way.
    Falls,
    /// The heart may stop.
    Heart,
}

impl Shock {
    /// The shock `stroke` gives a person standing `away` from where it entered ground of `earth`, their nearer foot there.
    #[must_use]
    pub fn step(stroke: &Stroke, earth: Earth, away: Meters) -> Self {
        let (rho, peak) = (earth.resistivity(), stroke.peak.value().abs());
        let spread = rho * peak / core::f64::consts::TAU;
        let broken = det::sqrt(spread / BREAKDOWN);
        let at = |r: f64| spread / r.max(broken).max(f64::MIN_POSITIVE);
        let near = away.value().abs();
        let across = at(near) - at(near + PACE);
        let current = across / (BODY + FEET * rho);
        let tail = stroke.tail().value() / core::f64::consts::LN_2;
        Self {
            across: Volts::new(across),
            current: Amps::new(current),
            energy: Joules::new(BODY * current * current * 0.5 * tail),
            charge: Coulombs::new(current * tail),
        }
    }

    /// What it does: up one leg and down the other.
    #[must_use]
    pub fn harm(&self) -> Harm {
        if self.energy.value() * HEART * HEART > FIBRILLATES {
            Harm::Heart
        } else if self.charge.value() > DROPS {
            Harm::Falls
        } else {
            Harm::Felt
        }
    }
}

#[cfg(test)]
mod tests;
