//! What a stroke does to what carries it: a strap, a boat, a blade, a bearing (`weather-precip.md` §3.3).
//!
//! **A strap** heats under the current's square before any heat leaves it, by IEC 60949's adiabatic law:
//! W/R = S² K² ln((θ + β) / (20 + β)), the metal's resistance rising with its heat. Copper melts at 1,083 °C: 8.4 mm² (No. 8 AWG)
//! takes 5.9 MA²s and 21 mm² (No. 4) 37, so the first carries most flashes and the second every one, as NOAA's boat
//! guide has it (its §2602: No. 8 for most uses, No. 4 to be sure).
//!
//! **A boat** passes the stroke to the water by a plate on its bottom, a disc of ρ / (4 a) on the water, less what the
//! field breaks down as round an earth rod ([`crate::earth`]; fresh water breaks down at about soil's 400 kV/m). What
//! the plate then rises stands across the hull: past what the laminate holds, the stroke goes out through it instead. In the
//! sea a square foot is enough. In a lake it is not. The hole is the laminate the arc's heat takes to gas.
//!
//! **A composite blade** carries it on a metal strip along its edge. The strips of two of a Super Puma's blades boiled away
//! whole at about 2 MA²s, and an earlier one's at 1 to 1.2 (AAIB Bulletin 11/99, G-BWZX); then the carbon
//! under it takes the current and the tip goes.
//!
//! **A bearing** passes it across its loaded rollers, each contact an arc's root that melts a crater
//! ([`Metal::melted`]). Contacts mark from about 4 kA/mm² up (aircraft bearings under 1 to 100 kA, NASA NTRS 19910023318).

use kn_math::det;
use kn_units::{Amps, AmpsSquaredSeconds, Coulombs, Kelvin, Meters, Ohms, SquareMeters, Volts};

use crate::earth::broken_down;
use crate::harm::Metal;
use crate::storm::Stroke;

/// Copper's K, A √s / m², and its β, K (IEC 60949, table 1), and what it melts at, K.
const COPPER: (f64, f64, f64) = (226.0e6, 234.5, 1_356.0);
/// Zero Celsius, and the 20 °C a strap starts at, K.
const ICE: f64 = 273.15;
const COOL: f64 = 293.15;
/// An arc's drop at its two roots, V, and along its column, V/m (free arcs of kiloamps: 10 to 20 V/cm).
const ROOTS: f64 = 20.0;
const COLUMN: f64 = 1.5e3;

/// A copper strap or cable that leads a stroke down.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Strap {
    /// Its section.
    pub section: SquareMeters,
}

impl Strap {
    /// No. 8 AWG and No. 4.
    pub const NO_8: Self = Self { section: SquareMeters::new(8.366e-6) };
    /// See [`Strap::NO_8`].
    pub const NO_4: Self = Self { section: SquareMeters::new(21.15e-6) };

    /// The specific energy that melts it.
    #[must_use]
    pub fn melts(&self) -> AmpsSquaredSeconds {
        let (k, beta, melts) = COPPER;
        let within = self.section.value() * k;
        AmpsSquaredSeconds::new(within * within * det::ln((melts - ICE + beta) / (COOL - ICE + beta)))
    }

    /// What it is at after `energy`, or `None` if it has melted.
    #[must_use]
    pub fn heated(&self, energy: AmpsSquaredSeconds) -> Option<Kelvin> {
        let (k, beta, melts) = COPPER;
        let within = self.section.value() * k;
        let hot = (COOL - ICE + beta) * det::exp(energy.value() / (within * within)) - beta + ICE;
        if hot < melts { Kelvin::new(hot) } else { None }
    }
}

/// The water a boat lies in.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Water {
    /// The sea, 0.25 Ω·m.
    Sea,
    /// A lake or a river, 50 Ω·m (they run from 10 to a few hundred).
    Fresh,
}

impl Water {
    /// Its resistivity, Ω·m.
    const fn resistivity(self) -> f64 {
        match self {
            Self::Sea => 0.25,
            Self::Fresh => 50.0,
        }
    }
}

/// A hull of glass-reinforced plastic.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Laminate {
    /// How thick it is.
    pub thick: Meters,
    /// The field it stands, V/m.
    pub strength: f64,
    /// The heat that takes a cubic metre of it to gas and loose glass, J/m³.
    pub gone: f64,
}

impl Laminate {
    /// A small boat's 8 mm. 12 kV/mm is the low end for such sheet dry; 3 GJ/m³ is an estimate from polyester's few
    /// MJ/kg, at a third of 1,600 kg/m³ resin, with the glass heated beside it.
    pub const HULL: Self = Self { thick: Meters::new(8.0e-3), strength: 12.0e6, gone: 3.0e9 };

    /// The voltage it stands.
    #[must_use]
    pub fn stands(&self) -> Volts {
        Volts::new(self.thick.value() * self.strength)
    }

    /// The hole an arc that carries `charge` through it leaves.
    #[must_use]
    pub fn hole(&self, charge: Coulombs) -> SquareMeters {
        let heat = (ROOTS + COLUMN * self.thick.value()) * charge.value().abs();
        SquareMeters::new(heat / (self.gone * self.thick.value()))
    }
}

/// A boat's earthing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Earthed {
    /// The strap from its mast to its plate.
    pub strap: Strap,
    /// The plate on its bottom, one face to the water.
    pub plate: SquareMeters,
    /// The hull.
    pub hull: Laminate,
}

/// What a stroke down its mast did to a boat.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Boat {
    /// What its plate rose to.
    pub rise: Volts,
    /// Whether its strap melted through.
    pub parted: bool,
    /// The hole the stroke made in its bottom, if it went out through that.
    pub hole: Option<SquareMeters>,
}

impl Earthed {
    /// A small sailing boat with a square foot of plate on No. 8 copper.
    pub const SMALL: Self = Self { strap: Strap::NO_8, plate: SquareMeters::new(0.092_9), hull: Laminate::HULL };

    /// Its plate's resistance in `water` to a stroke of `peak`.
    #[must_use]
    pub fn resistance(&self, water: Water, peak: Amps) -> Ohms {
        let across = det::sqrt(self.plate.value() / core::f64::consts::PI);
        broken_down(Ohms::new(water.resistivity() / (4.0 * across)), water.resistivity(), peak)
    }

    /// `stroke`, the first of a flash of `charge`, down its mast on `water`. With its strap gone too the rest of the flash finds
    /// its own way out through the hull.
    #[must_use]
    pub fn struck(&self, stroke: &Stroke, charge: Coulombs, water: Water) -> Boat {
        let rise = Volts::new(stroke.peak.value().abs() * self.resistance(water, stroke.peak).value());
        let parted = self.strap.heated(stroke.specific_energy()).is_none();
        let through = parted || rise.value() > self.hull.stands().value();
        Boat { rise, parted, hole: through.then(|| self.hull.hole(charge)) }
    }
}

/// The metal strip that earths a composite blade.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Strip {
    /// The specific energy that boils it away.
    pub gone: AmpsSquaredSeconds,
}

impl Strip {
    /// A Super Puma's brass strip, as its accidents measured it: the middle of 1 to 1.2 MA²s.
    pub const BRASS: Self = Self { gone: AmpsSquaredSeconds::new(1.1e6) };

    /// Whether it carries `stroke`.
    #[must_use]
    pub fn carries(&self, stroke: &Stroke) -> bool {
        stroke.specific_energy().value() < self.gone.value()
    }
}

/// How deep a flash of `charge` craters the track of a bearing under each of the `loaded` rollers it crosses by.
#[must_use]
pub fn cratered(metal: &Metal, charge: Coulombs, loaded: u32) -> Meters {
    metal.melted(charge / f64::from(loaded.max(1)))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn near(a: f64, b: f64, off: f64) -> bool {
        (a / b - 1.0).abs() < off
    }

    /// By hand: 8.366 mm² × 226 A√s/mm² = 1,890.7, its square 3.575 MA²s by ln(1,317.4 / 254.5) = 1.644: 5.877 MA²s, and
    /// No. 4's (21.15 / 8.366)² = 6.391 times that, 37.6. A positive 100 kA stroke's 1.659 MA²s
    /// leave No. 8 at 254.5 e^0.4641 − 234.5 = 170 °C; IEC
    /// 62305's worst, 10 MA²s, melts it and not No. 4.
    #[test]
    fn no_8_copper_carries_most_strokes_and_no_4_every_one() {
        assert!(near(Strap::NO_8.melts().value(), 5.877e6, 2e-3) && near(Strap::NO_4.melts().value(), 37.56e6, 2e-3));
        let stroke = Stroke { peak: Amps::new(100.0e3), positive: true };
        let hot = Strap::NO_8.heated(stroke.specific_energy()).unwrap();
        assert!((hot.value() - 443.3).abs() < 1.0, "{hot:?}");
        let worst = AmpsSquaredSeconds::new(10.0e6);
        assert!(Strap::NO_8.heated(worst).is_none() && Strap::NO_4.heated(worst).is_some());
    }

    /// A square foot is a disc of 0.1720 m: 0.25 / 0.6879 = 0.3634 Ω in the sea, 72.69 in a lake, where 400 kV/m × 50 / (2 π
    /// 72.69²) = 602 A is where the water breaks down, so 31 kA has 72.69 / √(1 + 51.5) = 10.03 Ω and 311 kV: through the hull's
    /// 96 kV. In the sea the same stroke rises 0.3634 / √(1 + 0.257) × 31 kA = 10.0 kV. 7.5 C then burn (20 + 12) V × 7.5 / (3e9 ×
    /// 8 mm) = 10 mm² through it.
    #[test]
    fn a_square_foot_earths_a_boat_at_sea_and_not_on_a_lake() {
        let (stroke, charge) = (Stroke { peak: Amps::new(31.0e3), positive: false }, Coulombs::new(7.5));
        let of = |water| Earthed::SMALL.struck(&stroke, charge, water);
        let (sea, lake) = (of(Water::Sea), of(Water::Fresh));
        assert!(near(sea.rise.value(), 10.05e3, 5e-3) && sea.hole.is_none() && !sea.parted, "{sea:?}");
        assert!(near(lake.rise.value(), 311.0e3, 5e-3) && near(lake.hole.unwrap().value(), 10.0e-6, 1e-3), "{lake:?}");
    }

    /// 0.72 I² T₂ is 52 kA²s for a common 31 kA stroke and 1.7 MA²s for a positive 100 kA one.
    #[test]
    fn a_blade_s_strip_boils_away_under_a_strong_positive_stroke() {
        assert!(Strip::BRASS.carries(&Stroke { peak: Amps::new(31.0e3), positive: false }));
        assert!(!Strip::BRASS.carries(&Stroke { peak: Amps::new(100.0e3), positive: true }));
    }

    /// 109 C melt 4 mm deep, so a hundredth of 7.5 C melts 4 × (0.075 / 109)^⅓ = 0.353 mm under each of a hundred balls.
    #[test]
    fn a_flash_across_a_slewing_ring_craters_it_under_every_ball() {
        assert!(near(cratered(&Metal::STEEL, Coulombs::new(7.5), 100).value(), 0.353e-3, 0.01));
    }
}
