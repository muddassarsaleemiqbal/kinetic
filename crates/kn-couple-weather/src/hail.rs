//! Hail on what stands under it (`weather-synoptic.md` §3.4; `damage-wear-impacts.md` §4 and §5): the stones that land on an
//! area while hail falls, and what they do to a vehicle's sheet and glass.
//!
//! - **The stones** follow an exponential size distribution, `N(D) = N₀ e^(−Λ D)`, with the `N₀ = 7.9e9 Λ^−2.58` m⁻⁴ that Field and
//!   others fitted to stones of 5 to 50 mm caught in flight (*Hail size distributions*, J. Appl. Meteor. Climatol. 58, 2019);
//!   `Λ` follows from the rate, each size falling at its own speed ([`falling`]), and none is larger than the storm could
//!   carry. How many of each size land and where is drawn from counter noise, so a hail shower repeats bit for bit.
//! - **A dent** takes [`DENTS`] of a stone's energy by `kn-impact`'s panel law; the rest shatters the ice, throws it back and
//!   rings the sheet. That share puts the law on the one test read for it: a 50.2 mm stone of 25 J at 35.6 m/s left 4.84 mm in
//!   0.55 mm sheet of 320 MPa (*Scientific Reports* 12, 24375, 2022). The first [`SPRINGS`] of it springs back, as in the
//!   damage scenes' door skin, so a stone under 23 mm marks nothing, which is about where cars begin to be marked.
//! - **Glass** takes the whole energy of each stone by itself: panes do not tire.
//! - **Driven into**, a face tilted `θ` from level closes with a stone at `v cos θ + u sin θ`, so a windscreen at 28 m/s meets more
//!   stones than a parked one, and each harder ([`Face`]).

use kn_impact::Panel;
use kn_impact::glazing::Glazing;
use kn_math::{det, noise};
use kn_units::{Joules, KilogramsPerSquareMeterSecond, Meters, MetersPerSecond, Radians, Seconds, SquareMeters};
use kn_weather::Hailfall;
use kn_weather::world::bursts::falling;

/// The distribution's intercept law, `N₀ = a Λ^b` in SI units.
const INTERCEPT: (f64, f64) = (7.9e9, -2.58);
/// Γ(4.5), of the mass that stones falling as √D bring down.
const GAMMA: f64 = 11.631_728_396_567_448;
/// A stone's density, kg/m³.
const ICE: f64 = 900.0;
/// The share of a stone's energy that goes into the sheet for good.
const DENTS: f64 = 0.2;
/// The work a sheet springs back from, J.
const SPRINGS: f64 = 0.2;
/// The smallest stones that are drawn, m, and the width of the classes of size they are drawn in.
const LEAST: f64 = 0.010;
const CLASS: f64 = 0.0025;
/// The most classes, and the most stones of one class in one draw.
const CLASSES: u32 = 40;
const MOST: u32 = 64;
/// Noise channels a class takes: its count and each stone's size and place.
const CHANNELS: u64 = 1 + 3 * 64;

/// A flat face that hail lands on.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Face {
    /// Its own area.
    pub area: SquareMeters,
    /// Its tilt from level, towards where it is driven.
    pub tilt: Radians,
    /// The speed it is driven at.
    pub speed: MetersPerSecond,
}

impl Face {
    /// A level one, standing.
    #[must_use]
    pub const fn level(area: SquareMeters) -> Self {
        Self { area, tilt: Radians::new(0.0), speed: MetersPerSecond::new(0.0) }
    }

    /// How fast a stone that falls at `falls` comes at it square on; nothing where it is outrun.
    #[must_use]
    pub fn closes(&self, falls: MetersPerSecond) -> MetersPerSecond {
        let (s, c) = det::sin_cos(self.tilt.value());
        MetersPerSecond::new((falls.value() * c + self.speed.value() * s).max(0.0))
    }
}

/// One stone landing.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Stone {
    /// Its diameter.
    pub diameter: Meters,
    /// Its energy as it lands.
    pub energy: Joules,
    /// Where on the area, each way from 0 to 1.
    pub at: [f64; 2],
}

/// The slope `Λ`, 1/m, of the sizes that bring down `rate`: `∫ N₀ e^(−Λ D) (π/6) ρ D³ v₁ √D dD = R`, solved for `Λ`.
fn slope(rate: KilogramsPerSquareMeterSecond) -> f64 {
    let (a, b) = INTERCEPT;
    let unit = falling(Meters::new(1.0)).value();
    let mass = a * core::f64::consts::FRAC_PI_6 * ICE * unit * GAMMA;
    det::pow(mass / rate.value().max(1.0e-12), 1.0 / (4.5 - b))
}

/// The stones of a centimetre and over that land on `face` in `dt` of `fall`, drawn for thing `body` of `seed` in step `step`.
#[must_use]
pub fn stones(fall: &Hailfall, face: &Face, dt: Seconds, (seed, body, step): (u64, u64, u64)) -> Vec<Stone> {
    let slope = slope(fall.rate);
    let intercept = INTERCEPT.0 * det::pow(slope, INTERCEPT.1);
    let swept = face.area.value() * dt.value();
    let mut out = Vec::new();
    for class in 0..CLASSES {
        let low = LEAST + CLASS * f64::from(class);
        if low >= fall.largest.value() {
            break;
        }
        let wide = det::min(CLASS, fall.largest.value() - low);
        let middle = Meters::new(low + 0.5 * wide);
        let closes = face.closes(falling(middle)).value();
        let expected = intercept * det::exp(-slope * middle.value()) * closes * wide * swept;
        let channel = u64::from(class) * CHANNELS;
        let count = poisson(expected, noise::uniform(seed, body, step, channel));
        for k in 0..count {
            let draw = |n: u64| noise::uniform(seed, body, step, channel + 1 + 3 * u64::from(k) + n);
            let diameter = Meters::new(low + wide * draw(0));
            out.push(Stone { diameter, energy: energy(diameter, face), at: [draw(1), draw(2)] });
        }
    }
    out
}

/// The count of a Poisson draw of mean `expected` at `uniform` in its distribution, at most [`MOST`].
fn poisson(expected: f64, uniform: f64) -> u32 {
    let mut chance = det::exp(-expected);
    let mut below = chance;
    let mut count = 0;
    while uniform >= below && count < MOST {
        count += 1;
        chance *= expected / f64::from(count);
        below += chance;
    }
    count
}

/// The energy a stone of `diameter` lands on `face` with, `½ m v²` of its speed square on to it.
#[must_use]
pub fn energy(diameter: Meters, face: &Face) -> Joules {
    let (d, v) = (diameter.value(), face.closes(falling(diameter)).value());
    Joules::new(0.5 * ICE * core::f64::consts::FRAC_PI_6 * d * d * d * v * v)
}

/// A vehicle's top under hail: its sheet, its glass and what the stones have done to them.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Battered {
    /// The sheet's dent law, and how much of it lies open to the sky.
    pub sheet: Panel,
    /// Its area.
    pub area: SquareMeters,
    /// The glass, and its area seen from above.
    pub glass: Glazing,
    /// Its area.
    pub pane: SquareMeters,
    /// The glass's tilt from level: none for a roof's, a windscreen's rake.
    pub rake: Radians,
    /// Its dents.
    pub dents: u32,
    /// The deepest.
    pub deepest: Meters,
}

impl Battered {
    /// A whole one.
    #[must_use]
    pub const fn new((sheet, area): (Panel, SquareMeters), (glass, pane): (Glazing, SquareMeters)) -> Self {
        Self { sheet, area, glass, pane, rake: Radians::new(0.0), dents: 0, deepest: Meters::ZERO }
    }

    /// Whether its glass is cracked or worse.
    #[must_use]
    pub fn broken(&self) -> bool {
        self.glass.pane != kn_impact::glazing::Pane::Intact
    }

    /// `dt` of `fall` on it as it stands, drawn for thing `body` of `seed` in step `step`.
    pub fn stand(&mut self, fall: &Hailfall, dt: Seconds, key: (u64, u64, u64)) {
        self.drive(fall, MetersPerSecond::new(0.0), dt, key);
    }

    /// The same, driven at `speed` with its raked glass to the front.
    pub fn drive(&mut self, fall: &Hailfall, speed: MetersPerSecond, dt: Seconds, (seed, body, step): (u64, u64, u64)) {
        let glass = Face { area: self.pane / det::cos(self.rake.value()).max(0.05), tilt: self.rake, speed };
        for stone in stones(fall, &Face::level(self.area), dt, (seed, 2 * body, step)) {
            let work = stone.energy.value() * DENTS - SPRINGS;
            if work > 0.0 {
                let dent = self.sheet.strike(Meters::ZERO, Joules::new(work));
                self.deepest = Meters::new(det::max(self.deepest.value(), dent.depth.value()));
                self.dents = self.dents.saturating_add(1);
            }
        }
        for stone in stones(fall, &glass, dt, (seed, 2 * body + 1, step)) {
            self.glass.strike(stone.energy.value());
        }
    }
}

#[cfg(test)]
mod tests;
