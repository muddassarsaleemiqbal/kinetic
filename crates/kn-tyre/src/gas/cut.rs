//! A sidewall cut on a sharp edge (`wheels-brakes.md` `tyre`): how deep the edge goes in, how a slit gapes, and when it runs.
//!
//! - **In.** An edge scores rubber as a scratching point does: it sinks until its own face carries the push at the rubber's hardness,
//!   `N = π H (ρ + d tan α)²`, `ρ` its own rounding and `α` half its angle. A cast kerb's rounded edge stays out under any car; a split rock's
//!   goes through a car's 6 mm at a few kilonewtons, and an earthmover's is as thick as it is for that reason.
//! - **Out.** Once through, the slit gapes under the wall's own pull, `π ε L² / 2` for a slit `L` long in a sheet stretched by `ε`
//!   (Tada, Paris and Irwin, *The Stress Analysis of Cracks Handbook*), so the air goes the faster the longer it is, and slower as the tyre
//!   goes down.
//! - **Running.** The stretched wall lets go `π σ ε L / 2` for each square metre it tears (Griffith). Past the rubber's tear energy the slit
//!   runs by itself: the tyre bursts.
//!
//! - **Part of the way.** The outer half of the wall is rubber alone, whose loss costs the tyre nothing. Scored past it into the cords it runs as a slit
//!   does that is shorter by the share of the cords left.
//!
//! Only `N`, `σ` and the geometry are measured things; the rest are marked estimates.

use kn_units::{Meters, Newtons, Pascals, SquareMeters};

use crate::size::{Class, Generated};

/// What cut rubber on its cords bears before an edge, Pa: three times the 20 MPa that filled natural rubber tears at, as a hardness is to
/// a strength (an estimate).
const HARD: f64 = 60e6;
/// How far a sidewall is stretched at its placard pressure (an estimate: its cords give little, the rubber between them the most of it).
const STRETCHED: f64 = 0.12;
/// Filled rubber's tear energy, J/m² (10 to 100 kJ/m² for carbon-black natural rubber: Lake, "Fatigue and fracture of elastomers", 1995).
const TEARS: f64 = 30e3;

/// An edge: how round it is, and the tangent of half its angle.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Edge {
    /// Its rounding's radius.
    pub round: Meters,
    /// The tangent of half its angle.
    pub half: f64,
}

impl Edge {
    /// A precast kerb's: a right angle rounded to 16 mm (BS EN 1340's bullnose and chamfered units are of that order).
    pub const KERB: Self = Self { round: Meters::new(0.016), half: 1.0 };
    /// A freshly split rock's or a broken slab's: some 70°, rounded to half a millimetre (an estimate).
    pub const SPLIT: Self = Self { round: Meters::new(0.0005), half: 0.7 };

    /// How deep it goes into a sidewall pushed onto it by `push`.
    #[must_use]
    pub fn bites(&self, push: Newtons) -> Meters {
        let face = libm::sqrt(push.value().max(0.0) / (core::f64::consts::PI * HARD));
        Meters::new(((face - self.round.value()) / self.half).max(0.0))
    }
}

impl Default for Edge {
    fn default() -> Self {
        Self::KERB
    }
}

/// A sidewall.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Sidewall {
    /// How thick it is.
    pub thick: Meters,
    /// Its bulge's radius.
    pub bulge: Meters,
    /// The placard pressure it is stretched [`STRETCHED`] at.
    placard: f64,
}

impl Sidewall {
    /// A tyre of `size`'s. Its thickness is its class's (estimates from sectioned tyres), its bulge a half circle over its height.
    #[must_use]
    pub fn of(size: &Generated) -> Self {
        let thick = match size.class {
            Class::Passenger => 0.006,
            Class::LightTruck => 0.009,
            Class::Agricultural => 0.012,
            Class::Truck => 0.014,
            Class::Aircraft => 0.015,
            Class::EarthMover => 0.035,
        };
        let height = size.free.value() - 0.5 * size.rim.value();
        Self { thick: Meters::new(thick), bulge: Meters::new(0.5 * height), placard: size.placard.value() }
    }

    /// The share of its cords' depth that a score `deep` has cut: none in its outer half, which is rubber.
    #[must_use]
    pub fn cords(&self, deep: Meters) -> f64 {
        (2.0 * deep.value() / self.thick.value() - 1.0).clamp(0.0, 1.0)
    }

    /// How far it is stretched at gauge pressure `gauge`.
    fn stretch(&self, gauge: Pascals) -> f64 {
        if self.placard > 0.0 { STRETCHED * gauge.value().max(0.0) / self.placard } else { 0.0 }
    }

    /// What a slit `long` through it lets the air out by at `gauge`.
    #[must_use]
    pub fn gapes(&self, long: Meters, gauge: Pascals) -> SquareMeters {
        SquareMeters::new(0.5 * core::f64::consts::PI * self.stretch(gauge) * long.value() * long.value())
    }

    /// Whether a slit `long` through it runs by itself at `gauge`.
    #[must_use]
    pub fn runs(&self, long: Meters, gauge: Pascals) -> bool {
        let pull = gauge.value().max(0.0) * self.bulge.value() / self.thick.value();
        0.5 * core::f64::consts::PI * pull * self.stretch(gauge) * long.value() > TEARS
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::size::Designation;

    fn size(of: &str) -> Generated {
        Generated::from(&Designation::parse(of).unwrap(), None).unwrap()
    }

    /// A car's 3 kN shove leaves no mark on a cast kerb and most of its wall's depth on a split rock, and 5 kN goes through; the same rock takes a
    /// loaded earthmover's 100 kN to get as far through its wall as a car's 3 kN does.
    #[test]
    fn a_split_rock_cuts_what_a_kerb_only_scuffs() {
        let car = Sidewall::of(&size("205/55R16 91V"));
        for push in [1e3, 3e3, 5e3, 10e3] {
            println!("{push} N: {:?} in, of {:?}", Edge::SPLIT.bites(Newtons::new(push)), car.thick);
            assert_eq!(Edge::KERB.bites(Newtons::new(push)).value(), 0.0);
        }
        let share = |push: f64, thick: f64| Edge::SPLIT.bites(Newtons::new(push)).value() / thick;
        assert!((0.6..1.0).contains(&share(3e3, 0.006)) && share(5e3, 0.006) > 1.0);
        assert!((0.7..1.2).contains(&(share(100e3, 0.035) / share(3e3, 0.006))));
    }

    /// A slit's gape by hand, four times as wide for twice the length; and it runs from some 65 mm on at a car's pressure (`L = 2 G / π σ ε`), and
    /// four times that at half the pressure.
    #[test]
    fn a_long_slit_runs() {
        let of = size("205/55R16 91V");
        let (wall, p) = (Sidewall::of(&of), of.placard);
        let area = |long: f64| wall.gapes(Meters::new(long), p).value();
        assert!((area(0.02) - 0.5 * core::f64::consts::PI * 0.12 * 4e-4).abs() < 1e-12);
        assert!((area(0.04) / area(0.02) - 4.0).abs() < 1e-9);
        let least = |gauge: f64| {
            (1..2_000).map(|n| f64::from(n) * 1e-3).find(|l| wall.runs(Meters::new(*l), Pascals::new(gauge))).unwrap()
        };
        let (full, half) = (least(p.value()), least(0.5 * p.value()));
        println!("runs from {full} m at {p:?}, {half} m at half of it");
        assert!((0.04..0.10).contains(&full) && (half / full - 4.0).abs() < 0.1);
    }
}
