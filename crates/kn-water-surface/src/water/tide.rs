//! The astronomical tide (§1.2): the two largest semi-diurnal constituents, the principal lunar `M2` (period
//! 12.420 601 2 h) and the principal solar `S2` (12 h exactly), as harmonic constants (Doodson 1921; NOAA CO-OPS,
//! "Harmonic constituents"). Time is the simulation's, from its epoch.

use kn_units::{Meters, MetersPerSecond, Seconds};

/// `M2`'s period, s.
pub const M2_PERIOD: f64 = 12.420_601_2 * 3600.0;
/// `S2`'s period, s.
pub const S2_PERIOD: f64 = 12.0 * 3600.0;

/// A place's tide: each constituent's amplitude and phase (radians) at the simulation's epoch.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Tide {
    /// `M2`'s amplitude and phase.
    pub m2: (Meters, f64),
    /// `S2`'s amplitude and phase.
    pub s2: (Meters, f64),
}

impl Tide {
    /// The tide's height above mean sea level at `t`, `Σ A cos(2π t / T + φ)`.
    #[must_use]
    pub fn level(&self, t: Seconds) -> Meters {
        let wave = |(a, phase): (Meters, f64), period: f64| {
            a.value() * kn_math::det::cos(2.0 * core::f64::consts::PI * t.value() / period + phase)
        };
        Meters::new(wave(self.m2, M2_PERIOD) + wave(self.s2, S2_PERIOD))
    }

    /// How fast it is rising at `t`: strongest at half tide.
    #[must_use]
    pub fn rate(&self, t: Seconds) -> MetersPerSecond {
        let wave = |(a, phase): (Meters, f64), period: f64| {
            let turns = 2.0 * core::f64::consts::PI / period;
            -a.value() * turns * kn_math::det::sin(turns * t.value() + phase)
        };
        MetersPerSecond::new(wave(self.m2, M2_PERIOD) + wave(self.s2, S2_PERIOD))
    }
}
