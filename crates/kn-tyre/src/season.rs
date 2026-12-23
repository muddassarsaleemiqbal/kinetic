//! What a car's tyre is made for: summer, winter or both (`tyres.md` §4.1).
//!
//! A winter tyre's softer rubber still grips in the frost and its sipes and open tread bite into snow. It pays for it on a warm road. What the three keep:
//!
//! - **On packed snow** a winter tyre's peak friction is 0.40 and a summer tyre's 0.27 (Svendenius 2007 for the one; Pokorski, Sar and Reński 2019, *Transport* 34(4), tables 9 and 10, for both: 0.37 and
//!   0.48 against 0.29 and 0.26 at −2 °C). Two sets of whole cars' tyres braked at −1.5 °C differ by more: 3.3 m/s² against 1.3 (Janoško, Polonec and Chrastina 2013, *Acta Technologica Agriculturae* 1). An
//!   all-season tyre approved for winter needs 15 % more road than a Nordic one there (VTI's test, *Nordic Road and Transport Research*).
//! - **On a dry road at 13 °C** a winter tyre holds 0.84 of what a summer tyre does: 0.80 in Janoško's test, 0.88 in VTI's (Hjort, *Tyres and traffic safety*, NVF 2022). An all-season one 0.87: its road is 5 to
//!   30 % longer in VTI's.
//! - **Cold**, the summer tyre's grip falls out of its compound's window, the winter tyre's does not ([`crate::thermal::GripWindow`]). At −15 °C that leaves the winter tyre 1.17 of the summer tyre's grip on a
//!   dry road; Pokorski measured 1.19 and 1.07.
//! - **On ice** without studs all three hold about the same (Svendenius 2007).

use crate::thermal::GripWindow;

/// What a tyre is made for.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, serde::Serialize, serde::Deserialize)]
pub enum Season {
    /// Warm roads.
    Summer,
    /// Either, neither as well: what most trucks' and vans' tyres are.
    #[default]
    AllSeason,
    /// Snow and frost: siped, of soft rubber.
    Winter,
}

impl Season {
    /// Its peak friction on packed snow.
    #[must_use]
    pub const fn on_snow(self) -> f64 {
        match self {
            Self::Summer => 0.27,
            Self::AllSeason => 0.35,
            Self::Winter => 0.40,
        }
    }

    /// The share of a summer tyre's friction it has on a warm dry road.
    #[must_use]
    pub const fn on_road(self) -> f64 {
        match self {
            Self::Summer => 1.0,
            Self::AllSeason => 0.87,
            Self::Winter => 0.84,
        }
    }

    /// Its compound's grip window, and how much faster than a summer tyre it wears.
    #[must_use]
    pub const fn compound(self) -> (GripWindow, f64) {
        match self {
            Self::Summer => (GripWindow::SUMMER, 1.0),
            Self::AllSeason => (GripWindow::ALL_SEASON, 1.0),
            Self::Winter => (GripWindow::WINTER, 1.3),
        }
    }

    /// The next one round.
    #[must_use]
    pub const fn next(self) -> Self {
        match self {
            Self::Summer => Self::AllSeason,
            Self::AllSeason => Self::Winter,
            Self::Winter => Self::Summer,
        }
    }
}

/// How a tyre is shod for its season: its peak friction on packed snow, and its share of the dry grip its size is reckoned with, which is that of the tyres its class commonly has.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Shod {
    /// Its peak friction on packed snow.
    pub snow: f64,
    /// Its share of its size's dry grip.
    pub road: f64,
}

impl Shod {
    /// A tyre for `season` of a class whose tyres are commonly for `common`.
    #[must_use]
    pub const fn new(season: Season, common: Season) -> Self {
        Self { snow: season.on_snow(), road: season.on_road() / common.on_road() }
    }

    /// One as its class commonly has it.
    #[must_use]
    pub const fn common(season: Season) -> Self {
        Self::new(season, season)
    }
}

impl Default for Shod {
    fn default() -> Self {
        Self::common(Season::AllSeason)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use kn_units::Kelvin;

    /// What each holds of a summer tyre's grip on a warm dry road, on one at `celsius`.
    fn dry(season: Season, celsius: f64) -> f64 {
        season.on_road() * season.compound().0.grip(Kelvin::from_celsius(celsius).unwrap())
    }

    /// Janoško's roads at 13 °C and Pokorski's at −15 °C, and on both sides of 7 °C or so the one overtakes the other.
    #[test]
    fn a_winter_tyre_wins_in_the_frost_and_loses_in_the_warm() {
        let ratio = |c: f64| dry(Season::Winter, c) / dry(Season::Summer, c);
        assert!((0.80..0.88).contains(&ratio(20.0)), "{}", ratio(20.0));
        assert!((1.07..1.19).contains(&ratio(-15.0)), "{}", ratio(-15.0));
        let even = (-150..200).map(|t| 0.1 * f64::from(t)).find(|&t| ratio(t) < 1.0).unwrap();
        println!("even at {even:.1} °C");
        assert!((-5.0..7.0).contains(&even), "{even}");
        let snow = Season::Summer.on_snow() / Season::Winter.on_snow();
        assert!((0.55..0.78).contains(&snow), "{snow}");
    }
}
