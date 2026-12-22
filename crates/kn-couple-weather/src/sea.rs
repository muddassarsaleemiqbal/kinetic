//! The sea the weather's wind raises (`air-water-hydro.md` §1.1: the fetch from the coast and the wind's heading, `U₁₀`
//! the weather's own): a [`WindSea`] grows under the wind for as long as it blows and as far as the water it has blown
//! over allows, and is handed to the ocean as the JONSWAP sea of that wind and fetch
//! ([`kn_water_surface::SeaState`]).
//!
//! - **Growth.** A wind that has blown for a time `t` has raised the sea of the fetch
//!   `g X / u*² = 5.23·10⁻³ (g t / u*)^(3/2)`, `u*² = C_D U₁₀²`, `C_D = 0.001 (1.1 + 0.035 U₁₀)` (US Army Corps of
//!   Engineers, *Coastal Engineering Manual*, EM 1110-2-1100, 2002, part II, ch. 2, "wave growth"), no longer than the
//!   water upwind and no longer than makes the sea fully developed, its peak at Pierson and Moskowitz's
//!   `ω_p = 0.877 g / U₁₉.₅` (*J. Geophys. Res.* 69, 1964).
//! - **A wind that changes** goes on from the sea that is there: JONSWAP's energy, `m₀ ∝ α g² / ω_p⁴`, grows as
//!   `U₁₀^1.773 X^1.113` by its `α` and its `ω_p` (Hasselmann et al. 1973), so the sea counts as the new wind's at the
//!   fetch of the same energy, and its waves' height does not jump.
//! - **A wind that falls** leaves waves it could not have raised. They run on out of the fetch at their group speed,
//!   `c_g = g / 2ω_p` (Airy's deep water), so what is over falls off in the time that takes, `X / c_g`. The heading turns
//!   to the wind's as the sea is made new, in the same time or by what the wind adds, whichever is the sooner.

use kn_math::{DVec3, det};
use kn_units::{Meters, MetersPerSecond, Radians, Seconds};
use kn_water_surface::SeaState;
use kn_weather_synoptic::Grid;

/// Standard gravity, m/s².
const G: f64 = 9.806_65;
/// The mean JONSWAP sea's peakedness (Hasselmann et al. 1973), and its waves' spread, `cos²ˢ(θ/2)` at the peak
/// (Hasselmann et al. 1980).
const PEAKEDNESS: f64 = 3.3;
const SPREADING: f64 = 10.0;
/// The coastal manual's duration law, `g X / u*² = GROWTH (g t / u*)^(3/2)`.
const GROWTH: f64 = 5.23e-3;
/// The fetch a sea is fully developed at, in `U₁₀² / g`: JONSWAP's peak `22 (g² / U₁₀ X)^(1/3)` at Pierson and Moskowitz's
/// `0.877 g / U₁₉.₅`, `U₁₉.₅ = 1.026 U₁₀`.
const DEVELOPED: f64 = 17_050.0;
/// What a wind's share of JONSWAP's energy counts for as fetch: `(4/3 + 0.44) / (4/3 − 0.22)`, from `α ∝ (X / U₁₀²)^(−0.22)`
/// and `ω_p ∝ (U₁₀ X)^(−1/3)`.
const AS_FETCH: f64 = 1.592_814_371_257_485;
/// The least wind and fetch a sea is reckoned by, m/s and m.
const CALM: f64 = 0.5;
const LEAST: f64 = 1.0;

/// The sea a wind has raised at a place.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct WindSea {
    /// The wind it was raised by, m/s, and the fetch it is the sea of, m.
    wind: f64,
    fetch: f64,
    /// The way the waves run, a level unit vector.
    along: DVec3,
}

/// The friction velocity under a 10 m wind `u`, m/s.
fn friction(u: f64) -> f64 {
    u * det::sqrt(1e-3 * (1.1 + 0.035 * u))
}

/// The longest fetch the wind `u` raises a sea over, with `upwind` metres of water.
fn limit(u: f64, upwind: f64) -> f64 {
    (DEVELOPED * u * u / G).min(upwind).max(LEAST)
}

/// The level part of `wind`: its speed, held off calm, and its heading.
fn level(wind: DVec3) -> (f64, DVec3) {
    let flat = DVec3::new(wind.x, 0.0, wind.z);
    (flat.length().max(CALM), flat.normalize_or(DVec3::X))
}

impl WindSea {
    /// A calm sea.
    #[must_use]
    pub const fn calm() -> Self {
        Self { wind: CALM, fetch: LEAST, along: DVec3::X }
    }

    /// The sea a steady `wind` (10 m, world axes) has raised over `upwind` of water, as large as it gets.
    #[must_use]
    pub fn grown(wind: DVec3, upwind: Meters) -> Self {
        let (u, along) = level(wind);
        Self { wind: u, fetch: limit(u, upwind.value()), along }
    }

    /// The `wind` (10 m, world axes) blows on it over `upwind` of water `for_` a time.
    pub fn blow(&mut self, wind: DVec3, upwind: Meters, for_: Seconds) {
        let dt = for_.value().max(0.0);
        let (u, along) = level(wind);
        let most = limit(u, upwind.value());
        let leaving = det::clamp(dt / self.crossing(), 0.0, 1.0);
        // The fetch at which this wind's sea has the energy that is there.
        let there = self.fetch * det::pow(self.wind / u, AS_FETCH);
        let turned = if there < most {
            let grip = friction(u);
            let blown = det::pow(there * G / (grip * grip) / GROWTH, 2.0 / 3.0) * grip / G + dt;
            let fetch = (GROWTH * det::pow(blown * G / grip, 1.5) * grip * grip / G).min(most);
            (self.wind, self.fetch) = (u, fetch);
            (1.0 - there / fetch).max(leaving)
        } else {
            let left = most * det::pow(u / self.wind, AS_FETCH);
            self.fetch += (left - self.fetch) * leaving;
            leaving
        };
        self.along = (self.along * (1.0 - turned) + along * turned).normalize_or(along);
    }

    /// How long its waves take to run its fetch at their group speed, s.
    fn crossing(&self) -> f64 {
        self.fetch * 2.0 * self.state().peak().value() / G
    }

    /// The sea as the ocean takes it.
    #[must_use]
    pub fn state(&self) -> SeaState {
        SeaState {
            wind: MetersPerSecond::new(self.wind),
            fetch: Meters::new(self.fetch),
            peakedness: PEAKEDNESS,
            spreading: SPREADING,
            heading: Radians::new(det::atan2(self.along.z, self.along.x)),
        }
    }

    /// Its significant height, `4 √m₀`, `m₀ = 0.2 α g² / (A_γ ω_p⁴)`, `A_γ = 1 − 0.287 ln γ` (DNV-RP-C205, 2019, §3.5.5).
    #[must_use]
    pub fn height(&self) -> Meters {
        let sea = self.state();
        let peak = sea.peak().value();
        let held = 1.0 - 0.287 * det::ln(PEAKEDNESS);
        Meters::new(4.0 * det::sqrt(0.2 * sea.alpha() / held) * G / (peak * peak))
    }
}

/// How far the water reaches upwind of `at` (east and north on the map of `grid`) under `wind` (world axes): to the first
/// land, or without end where the map runs out first, open sea all round it.
#[must_use]
pub fn fetch(grid: &Grid, at: (Meters, Meters), wind: DVec3) -> Meters {
    let (_, along) = level(wind);
    let step = 0.5 * grid.spacing().value().max(LEAST);
    let mut run = 0.0;
    loop {
        // North is −z.
        let (east, north) = (at.0.value() - along.x * run, at.1.value() + along.z * run);
        let Some(ground) = grid.ground(Meters::new(east), Meters::new(north)) else {
            return Meters::new(f64::INFINITY);
        };
        if ground.coast.value() > 0.0 {
            return Meters::new(run);
        }
        run += step;
    }
}

#[cfg(test)]
mod tests;
