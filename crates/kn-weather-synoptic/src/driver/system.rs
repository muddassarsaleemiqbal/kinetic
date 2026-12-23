//! One moving pressure system (`weather-synoptic.md` §2.2): a Gaussian dip or rise of sea-level pressure,
//! Δp(t) exp(−r² / 2R²), carried at a steady steering velocity while its depth grows, peaks and fills along sin² of
//! its age over its life (Bjerknes & Solberg 1922), so it is born and dies at zero depth and the field never jumps.
//!
//! The jet that steers it meanders: a wave of it goes by in some four days (Wallace & Hobbs 2006, §8.1), and carries the system north and
//! south of its line as it does ([`PressureSystem::sways`]), but at half its life, when it is on it.
//!
//! From half its life on a low's cold front, which moves with the cold air behind it, gains on its warm front, which moves at two thirds of its
//! air's (Bjerknes & Solberg's occlusion): what of the warm front it has run up on is [`Placed::occluded`].

use kn_math::det;
use kn_units::{Meters, MetersPerSecond, Pascals, PascalsPerMeter, Radians, Seconds};

use crate::wind::Gradient;

/// How long a wave of the jet takes to go by, s.
const WAVE: f64 = 4.0 * 86_400.0;
/// What a cold front gains on a warm one, over the speed the low is steered at.
const GAINS: f64 = 1.0 / 3.0;
/// The sine of the angle between the two fronts, 80°.
const BETWEEN: f64 = 0.984_807_753;

/// A low or a high.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct PressureSystem {
    /// Where it was born, east of the playable map's south-west corner.
    pub east: Meters,
    /// Where it was born, north of the playable map's south-west corner.
    pub north: Meters,
    /// When it was born.
    pub born: Seconds,
    /// How long it lives.
    pub life: Seconds,
    /// Its depth at maturity: negative for a low, positive for a high.
    pub peak: Pascals,
    /// Its scale radius R.
    pub radius: Meters,
    /// Its steering velocity toward the east.
    pub speed_east: MetersPerSecond,
    /// Its steering velocity toward the north.
    pub speed_north: MetersPerSecond,
    /// How fast the jet's meander carries it north at most, and where in the wave it was born.
    #[serde(default)]
    pub sways: (MetersPerSecond, Radians),
}

/// Where a system is and how deep at one moment.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Placed {
    /// Its centre, east.
    pub east: f64,
    /// Its centre, north.
    pub north: f64,
    /// Its depth now, Pa.
    pub depth: f64,
    /// Its depth's share of its peak, 0 to 1.
    pub growth: f64,
    /// Its velocity, east and north, m/s.
    pub moves: [f64; 2],
    /// How far out along its warm front the cold one has run up on it, m.
    pub occluded: f64,
}

impl PressureSystem {
    /// Whether it is a low.
    #[must_use]
    pub fn is_low(&self) -> bool {
        self.peak.value() < 0.0
    }

    /// Whether it has lived its life by `time`.
    #[must_use]
    pub fn is_over(&self, time: Seconds) -> bool {
        time.value() >= self.born.value() + self.life.value()
    }

    /// Where it is and how deep at `time`.
    #[must_use]
    pub fn at(&self, time: Seconds) -> Placed {
        let age = time.value() - self.born.value();
        let phase = (age / self.life.value().max(1.0)).clamp(0.0, 1.0);
        let growth = det::sin(core::f64::consts::PI * phase);
        let growth = growth * growth;
        let number = core::f64::consts::TAU / WAVE;
        let (sway, born) = (self.sways.0.value(), self.sways.1.value());
        // It is on its line at half its life, when it is deepest.
        let middle = 0.5 * number * self.life.value() + born;
        let swayed = sway / number * (det::cos(middle) - det::cos(number * age + born));
        let moves = [self.speed_east.value(), self.speed_north.value() + sway * det::sin(number * age + born)];
        let late = det::max(age - 0.5 * self.life.value(), 0.0);
        let occluded = if self.is_low() { GAINS * det::hypot(moves[0], moves[1]) * late / BETWEEN } else { 0.0 };
        Placed {
            east: self.east.value() + self.speed_east.value() * age,
            north: self.north.value() + self.speed_north.value() * age + swayed,
            depth: self.peak.value() * growth,
            growth,
            moves,
            occluded,
        }
    }

    /// Its share of the pressure at (`east`, `north`) at `time`, with the gradient of that share.
    #[must_use]
    pub fn pressure(&self, time: Seconds, east: f64, north: f64) -> (Pascals, Gradient) {
        let placed = self.at(time);
        let (dx, dy) = (east - placed.east, north - placed.north);
        let r2 = self.radius.value().max(1.0) * self.radius.value().max(1.0);
        let share = placed.depth * det::exp(-(dx * dx + dy * dy) / (2.0 * r2));
        let gradient =
            Gradient { east: PascalsPerMeter::new(-share * dx / r2), north: PascalsPerMeter::new(-share * dy / r2) };
        (Pascals::new(share), gradient)
    }
}
