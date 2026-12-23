//! Swell: what a storm's sea has become when it reaches a place far off, or long after (`air-water-hydro.md` §1.1).
//!
//! Waves outrun the storm that raised them, the long ones first, each at its group speed `c_g = g / 2ω` in deep water. So at a distance `R` a
//! time `t` after the storm began, and `t − T` after it ended, only the frequencies `g (t − T) / 2R < ω < g t / 2R` are there: long low swell first, its
//! period falling day by day (N. F. Barber and F. Ursell, "The generation and propagation of ocean waves and swell", *Phil. Trans. R. Soc. A* 240, 1948,
//! who read storms' distances off that). They lose next to nothing on the way (F. E. Snodgrass et al., "Propagation of ocean swell across the Pacific",
//! *Phil. Trans. R. Soc. A* 259, 1966), but they fan out: what comes here is what set out within the angle the storm is seen under, `B / R`, out of its spread.

use kn_math::det::{atan, clamp, max, min, sqrt};
use kn_units::{Meters, Radians, RadiansPerSecond, Seconds};

use crate::dispersion::GRAVITY;
use crate::spectrum::{SeaState, spreading};

/// The narrowest swell's spreading exponent: a patch of 256 m has no finer ways than that for a long wave to run.
const NARROWEST: f64 = 60.0;
/// The steps its energy is added up in, over its frequencies.
const STEPS: u32 = 400;
/// The frequencies a storm's energy lies under, in its peak's.
const TAIL: f64 = 8.0;

/// The swell of one storm.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Swell {
    /// The sea the storm raised, running this way.
    pub storm: SeaState,
    /// How far off it was, and how broad across the way to here.
    pub away: Meters,
    /// See `away`.
    pub breadth: Meters,
    /// How long ago it began, and how long it lasted.
    pub since: Seconds,
    /// See `since`.
    pub lasted: Seconds,
}

impl Swell {
    /// The lowest and the highest frequency that have come and not yet gone by, rad/s.
    #[must_use]
    pub fn here(&self) -> [RadiansPerSecond; 2] {
        let far = max(self.away.value(), 1.0);
        let ends = [self.since.value() - self.lasted.value(), self.since.value()];
        ends.map(|t| RadiansPerSecond::new(GRAVITY * max(t, 0.0) / (2.0 * far)))
    }

    /// The angle the storm is seen under, rad.
    #[must_use]
    pub fn width(&self) -> Radians {
        Radians::new(2.0 * atan(0.5 * self.breadth.value() / max(self.away.value(), 1.0)))
    }

    /// Its spreading exponent, `σ² = 2 / s` of `cos²ˢ(θ/2)` against an even fan's `w² / 12`.
    #[must_use]
    pub fn spreading(&self) -> f64 {
        let w = max(self.width().value(), 1e-6);
        clamp(24.0 / (w * w), 0.0, NARROWEST)
    }

    /// Its spectral density at `omega`, m²·s, over all ways.
    #[must_use]
    pub fn density(&self, omega: RadiansPerSecond) -> f64 {
        let [low, high] = self.here();
        if omega <= low || omega > high {
            return 0.0;
        }
        let share = min(spreading(0.0, self.storm.spreading) * self.width().value(), 1.0);
        share * self.storm.density(omega)
    }

    /// Its frequency with the most energy, and its variance, m².
    fn most(&self) -> (f64, f64) {
        let [low, high] = self.here().map(RadiansPerSecond::value);
        let (from, to) = (low, min(high, TAIL * self.storm.peak().value()));
        let step = max(to - from, 0.0) / f64::from(STEPS);
        let (mut best, mut sum) = ((from, 0.0), 0.0);
        for n in 0..STEPS {
            let w = from + step * (f64::from(n) + 0.5);
            let s = self.density(RadiansPerSecond::new(w));
            sum += s * step;
            if s > best.1 {
                best = (w, s);
            }
        }
        (best.0, sum)
    }

    /// Its peak frequency.
    #[must_use]
    pub fn peak(&self) -> RadiansPerSecond {
        RadiansPerSecond::new(self.most().0)
    }

    /// Its variance, `m₀`, m².
    #[must_use]
    pub fn variance(&self) -> f64 {
        self.most().1
    }

    /// Its significant height, `4 √m₀`.
    #[must_use]
    pub fn height(&self) -> Meters {
        Meters::new(4.0 * sqrt(self.variance()))
    }
}

#[cfg(test)]
mod tests;
