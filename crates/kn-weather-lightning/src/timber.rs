//! What a flash does to a tree or a wooden pole (`weather-precip.md` §3.3).
//!
//! The current that gets inside the wood runs in a narrow channel through the moist sapwood, where its heat boils the water
//! out. The steam, shut in by the wood around it, lifts the bark and splits the trunk up its grain; where the channel's wood
//! is dried and charred, a flash whose current goes on flowing leaves it burning.
//!
//! **How much gets inside.** A trunk wet with rain carries most of the flash down its outside, as a surface arc, and a dry
//! one pushes it into the sapwood. The shares here, a tenth of the current inside a wet trunk and nearly half inside a dry
//! one, are estimates: the mechanism is the one the arborists and the lightning literature give, but nobody has measured the
//! division on a standing tree. The dry share is set where it puts the threshold at the field's own mark, a dry-barked
//! trunk split by the median flash of 31 kA and scarred by 20 kA.
//!
//! **The channel.** Li & Li (*Examination of Lightning-Induced Damage in Timber*, IntechOpen, 2021) drove 10 to 20 kA
//! impulses of 10/350 µs into boards of 10 to 40 mm and measured what the wood lost and what broke. Their energy per unit
//! length works out at a channel resistance near 0.1 Ω/mm through a board some 20 mm square, so 0.04 Ω·m for a channel of
//! that section; the channel is taken to be 30 mm wide in the sapwood, an estimate.
//!
//! **What breaks.** The energy boils water, at most all that the channel's wood holds, and the steam's own expansion work,
//! `m R_v T`, pushes on the wood: a tenth of it is taken to stay shut in rather than vent out through the grain and the
//! hole. Over green wood's tensile strength across the grain, 1.5 MPa for a softwood and 3 for oak, it splits; the split
//! runs the whole channel, which is what the field shows, from the strike down to the ground. The share held in, a
//! twentieth, is a calibration and not a measurement: it is what makes Li & Li's own rows come out, a pit in a board at a
//! third water by weight and a split along its whole length at half, at the same 20 kA. Their boards' water also changed
//! how well the wood carried the current, which this leaves out.
//!
//! **Burning.** Laboratory arcs lit wood at 100 to 220 A held for 40 to 480 ms (Zhang et al., as the review of
//! lightning-induced wildfires in *Fire* 7(3), 2024, gathers them), which is 4 to 100 C through one point, and Fuquay's
//! fires all came of flashes whose current went on for at least 40 ms. A charge of 20 C is taken as enough here, where the
//! channel's wood has been dried: an estimate inside that band. Li & Li's own board caught fire at 20 kA.

use kn_math::det;
use kn_units::{Coulombs, Joules, Kilograms, KilogramsPerCubicMeter, Meters, Pascals, SquareMeters};

use crate::storm::Stroke;

/// The resistivity of a channel burnt through wet wood, Ω·m: Li & Li's 0.1 Ω/mm through a board some 20 mm square (2021).
const CHANNEL: f64 = 0.04;
/// How wide the channel is taken to be through the sapwood, m: an estimate.
pub const WIDE: f64 = 0.03;
/// The share of the current that gets inside a trunk wet with rain: an estimate.
pub const WET: f64 = 0.1;
/// The share that gets inside a dry one: an estimate, set at the field's own threshold.
pub const DRY: f64 = 0.45;
/// Water's heat capacity, J/(kg·K), the rise to boiling from a sappy 20 °C, K, and its latent heat, J/kg.
const WATER: f64 = 4_186.0;
const RISE: f64 = 80.0;
const STEAM: f64 = 2.26e6;
/// Steam's gas constant, J/(kg·K), and its temperature at a boil, K.
const VAPOUR: f64 = 461.5;
const BOILS: f64 = 373.15;
/// The share of the steam's work that stays shut in the wood: calibrated to Li & Li's rows, an estimate.
const VENTS: f64 = 0.045;
/// The charge that leaves dried wood burning, C: an estimate inside the laboratory band.
const IGNITES: f64 = 20.0;

/// A wood a flash may split, as it grows.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Timber {
    /// Its green density, water with it.
    pub density: KilogramsPerCubicMeter,
    /// The share of that green mass which is water.
    pub water: f64,
    /// Its tensile strength across the grain, green.
    pub across: Pascals,
    /// What a square metre of a split up its grain takes, J.
    pub splits: f64,
}

/// What a flash left of a piece of it.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Struck {
    /// The energy the channel left in the wood.
    pub energy: Joules,
    /// The water it boiled out of the channel.
    pub boiled: Kilograms,
    /// What the steam shut in the wood pressed with.
    pub pressure: Pascals,
    /// How far the trunk split up its grain, 0 where it only scarred.
    pub split: Meters,
    /// The bark the steam lifted off.
    pub bark: SquareMeters,
    /// Whether the wood was left burning.
    pub burning: bool,
}

impl Timber {
    /// Green Norway spruce: 700 kg/m³ at 45 % water, 1.5 MPa across the grain (Kollmann & Côté's green softwoods), and the
    /// 410 J/m² a split up green pine's grain takes (Özden, Ennos & Cattaneo, *Forestry* 90, 2017).
    pub const SPRUCE: Self =
        Self { density: KilogramsPerCubicMeter::new(700.0), water: 0.45, across: Pascals::new(1.5e6), splits: 410.0 };

    /// Green oak: 1,000 kg/m³ at 45 % water and 3 MPa across the grain, which splits at 1,100 J/m² (the same sources).
    pub const OAK: Self = Self {
        density: KilogramsPerCubicMeter::new(1_000.0),
        water: 0.45,
        across: Pascals::new(3.0e6),
        splits: 1_100.0,
    };

    /// What `stroke` does over `path` metres of a channel of `section` square metres through it, with `inside` of the
    /// current in the wood and the trunk `wide` metres round where the bark may lift.
    #[must_use]
    pub fn struck(&self, stroke: &Stroke, path: Meters, section: SquareMeters, inside: f64, wide: Meters) -> Struck {
        let run = det::max(path.value(), 0.0);
        let area = det::max(section.value(), 1e-9);
        let share = det::clamp(inside, 0.0, 1.0);
        let energy = share * share * stroke.specific_energy().value() * CHANNEL / area * run;
        let held = self.density.value() * self.water * area * run;
        let boiled = det::min(energy / (WATER * RISE + STEAM), held);
        let pressure = VENTS * boiled * VAPOUR * BOILS / det::max(area * run, 1e-9);
        let splits = pressure > self.across.value();
        let dried = boiled >= 0.5 * held;
        let bark = if splits { run * det::max(wide.value(), 0.0) } else { 0.0 };
        Struck {
            energy: Joules::new(energy),
            boiled: Kilograms::new(boiled),
            pressure: Pascals::new(pressure),
            split: Meters::new(if splits { run } else { 0.0 }),
            bark: SquareMeters::new(bark),
            burning: dried && stroke.flash_charge(0.0).value() >= IGNITES,
        }
    }

    /// The same for a standing tree: a channel [`WIDE`] metres round the trunk through sapwood `ring` metres thick, from
    /// where the flash struck, `up` metres over the ground, down to it, with the trunk `wide` metres round.
    #[must_use]
    pub fn tree(&self, stroke: &Stroke, up: Meters, ring: Meters, wide: Meters, wet: bool) -> Struck {
        let section = SquareMeters::new(WIDE * det::max(ring.value(), 0.0));
        let inside = if wet { WET } else { DRY };
        self.struck(stroke, up, section, inside, wide)
    }

    /// The work a split of `area` up its grain takes.
    #[must_use]
    pub fn work(&self, area: SquareMeters) -> Joules {
        Joules::new(self.splits * det::max(area.value(), 0.0))
    }

    /// Whether a charge of `charge` on its own would leave dried wood burning.
    #[must_use]
    pub fn lights(charge: Coulombs) -> bool {
        charge.value().abs() >= IGNITES
    }
}

#[cfg(test)]
mod tests;
