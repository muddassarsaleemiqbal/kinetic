//! One moving pressure system (`weather-synoptic.md` §2.2): a Gaussian dip or rise of sea-level pressure,
//! Δp(t) exp(−r² / 2R²), carried at a steady steering velocity while its depth grows, peaks and fills along sin² of
//! its age over its life (Bjerknes & Solberg 1922), so it is born and dies at zero depth and the field never jumps.

use kn_math::det;
use kn_units::{Meters, MetersPerSecond, Pascals, PascalsPerMeter, Seconds};

use crate::wind::Gradient;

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
        Placed {
            east: self.east.value() + self.speed_east.value() * age,
            north: self.north.value() + self.speed_north.value() * age,
            depth: self.peak.value() * growth,
            growth,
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
