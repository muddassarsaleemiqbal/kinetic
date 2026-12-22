//! A downburst: a thunderstorm's cold air falling out of its cloud and spreading over the ground, by Oseguera and Bowles's
//! model (1988, NASA TM-100632), a stagnation flow that conserves mass, with the ground's boundary layer in it:
//!
//! ```text
//! u = λ R² / (2 r) · (1 − e^−(r/R)²) · (e^−z/z* − e^−z/ε)
//! w = −λ e^−(r/R)² · (z* (1 − e^−z/z*) − ε (1 − e^−z/ε))
//! ```
//!
//! The strongest wind, 0.2357 λ R, blows outward 1.1212 R from the middle and `z_m = 0.22 z*` up, `ε = z* / 12.5`. In the 1982
//! JAWS storms by Denver that height was 75 m, the strongest winds stood 3.1 km apart on average, and a burst was at its
//! worst a median five minutes after it first spread, from a shaft about 1 km wide (Wilson et al. 1984). A burst here grows so,
//! goes on spreading at the same pace, and has died out 15 minutes after it began, as one Wolfson (1988) follows did. It moves
//! with its storm.

use kn_math::{DVec3, det};
use kn_units::{Meters, MetersPerSecond, Seconds};

/// The height the wind out of a burst is strongest at, m (Wilson et al. 1984), and the model's two depths by it, m.
const STRONGEST: f64 = 75.0;
const DEPTH: f64 = STRONGEST / 0.22;
const LAYER: f64 = DEPTH / 12.5;
/// The model's constants: the strongest wind over λ R, and its distance from the middle over R.
const WIND: f64 = 0.2357;
const RING: f64 = 1.1212;
/// The falling shaft's radius, m, half the strongest winds' distance apart when they are worst, m, when that is, s, and the
/// burst's whole life, s.
const SHAFT: f64 = 500.0;
const HALF_APART: f64 = 1_550.0;
const WORST: f64 = 300.0;
const LIFE: f64 = 900.0;

/// One downburst.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Downburst {
    /// Where its middle stood over the ground when it began, world.
    pub middle: DVec3,
    /// When it began.
    pub born: Seconds,
    /// The strongest wind it ever blows outward.
    pub peak: MetersPerSecond,
    /// The storm's own way over the ground, m/s.
    pub moves: DVec3,
}

/// The model's radius R `age` seconds on, m.
fn spread(age: f64) -> f64 {
    SHAFT + (HALF_APART / RING - SHAFT) * age / WORST
}

impl Downburst {
    /// How long one lasts.
    pub const LIFE: Seconds = Seconds::new(LIFE);

    /// How far from the middle the strongest wind of a burst `age` old blows.
    #[must_use]
    pub fn ring(age: Seconds) -> Meters {
        Meters::new(RING * spread(age.value()))
    }

    /// The model's radius R and its strongest wind outward `age` seconds after it began.
    fn shape(&self, age: f64) -> (f64, f64) {
        let strength = if age < WORST { age / WORST } else { (LIFE - age) / (LIFE - WORST) };
        (spread(age), self.peak.value() * strength)
    }

    /// Its air's velocity at `point`, `up` over the ground, at `now`: none before it begins or once it has died out.
    #[must_use]
    pub fn at(&self, point: DVec3, up: Meters, now: Seconds) -> DVec3 {
        let age = now.value() - self.born.value();
        if !(0.0..LIFE).contains(&age) {
            return DVec3::ZERO;
        }
        let (radius, wind) = self.shape(age);
        let lambda = wind / (WIND * radius);
        let from = point - (self.middle + self.moves * age);
        let (r, z) = (det::hypot(from.x, from.z), up.value().max(0.0));
        let shaft = det::exp(-(r / radius) * (r / radius));
        let [deep, thin] = [DEPTH, LAYER].map(|depth| det::exp(-z / depth));
        // Out from the middle over r², so the middle itself is no singular point: (1 − e^−x) / x goes to 1.
        let x = (r / radius) * (r / radius);
        let out = 0.5 * lambda * if x > 1e-9 { (1.0 - shaft) / x } else { 1.0 } * (deep - thin);
        let down = lambda * shaft * (DEPTH * (1.0 - deep) - LAYER * (1.0 - thin));
        DVec3::new(from.x * out, -down, from.z * out)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// At its worst, five minutes on, a 15 m/s burst blows 15 m/s outward 75 m up and 1,550 m from its middle, wherever its
    /// storm has carried that; and its air is neither made nor lost: the divergence is nought.
    #[test]
    fn a_burst_is_worst_where_the_model_says_and_keeps_its_air() {
        let moves = DVec3::new(6.0, 0.0, -8.0);
        let burst =
            Downburst { middle: DVec3::X * 100.0, born: Seconds::new(50.0), peak: MetersPerSecond::new(15.0), moves };
        let now = Seconds::new(350.0);
        let middle = DVec3::X * 100.0 + moves * 300.0;
        let at = |from: DVec3| burst.at(middle + from, Meters::new(from.y), now);
        let ring = at(DVec3::new(0.0, 75.0, 1_550.0));
        assert!((ring.z / 15.0 - 1.0).abs() < 1e-3 && ring.x.abs() < 1e-12, "{ring:?}");
        let (p, h) = (DVec3::new(700.0, 60.0, -400.0), 0.01);
        let along = |axis: DVec3| (at(p + axis * h) - at(p - axis * h)).dot(axis) / (2.0 * h);
        let spread = along(DVec3::X) + along(DVec3::Z);
        assert!((spread + along(DVec3::Y)).abs() < 1e-8 && spread > 1e-3, "{spread}");
        assert_eq!(burst.at(p, Meters::new(60.0), Seconds::new(951.0)), DVec3::ZERO);
    }
}
