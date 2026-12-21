//! A synchroscope and a sync-check relay (ANSI device 25; `synchroniser`, `machines-electric.md` §4.3; IEEE Std
//! 1547-2018 Table 5's synchronisation limits for the largest class of resource).
//!
//! The synchroscope compares an incoming set's terminal voltage with the bus's, each as a phasor in its own island's
//! reference frame together with that frame's angle and frequency, so the two may be on different islands: the phase
//! difference is `Δθ = (arg V_gen + θ_ref,gen) − (arg V_bus + θ_ref,bus)`, wrapped to (−180°, 180°], and it turns at
//! the slip frequency `Δf = (ω_gen − ω_bus) / 2π`. The relay permits a breaker to close only while the voltage, the
//! slip and the angle are all inside its limits (defaults: 3 %, 0.1 Hz, 10°, IEEE 1547's limits for an aggregate
//! rating over 1.5 MVA; the design's 5 %, 0.2 Hz, 15° are its smaller sets').

use kn_math::Complex;
use kn_units::{Hertz, Radians, RadiansPerSecond};

/// One side of a breaker: its phase A voltage phasor, its frame's angle and its frame's frequency.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Side {
    /// Phase A's voltage phasor (RMS).
    pub voltage: Complex,
    /// Its island's reference angle.
    pub frame: Radians,
    /// Its island's reference frequency.
    pub frequency: RadiansPerSecond,
}

/// What a synchroscope reads.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Reading {
    /// The incoming side's phase over the bus's, wrapped to (−π, π].
    pub angle: Radians,
    /// The incoming side's frequency over the bus's.
    pub slip: Hertz,
    /// The difference in voltage magnitudes over the bus's.
    pub voltage: f64,
}

/// Reads the incoming side `generator` against `bus`.
#[must_use]
pub fn read(generator: Side, bus: Side) -> Reading {
    let raw = generator.voltage.arg() + generator.frame.value() - bus.voltage.arg() - bus.frame.value();
    let tau = 2.0 * core::f64::consts::PI;
    let mut angle = raw - tau * libm::floor(raw / tau);
    if angle > core::f64::consts::PI {
        angle -= tau;
    }
    let bus_v = kn_math::det::max(bus.voltage.abs(), 1e-12);
    Reading {
        angle: Radians::new(angle),
        slip: Hertz::new((generator.frequency.value() - bus.frequency.value()) / tau),
        voltage: (generator.voltage.abs() - bus.voltage.abs()) / bus_v,
    }
}

/// A sync-check relay's limits.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct SyncCheck {
    /// The largest voltage difference, a fraction of the bus's.
    pub voltage: f64,
    /// The largest slip.
    pub slip: Hertz,
    /// The largest phase difference.
    pub angle: Radians,
}

impl SyncCheck {
    /// IEEE 1547-2018's limits for an aggregate rating over 1.5 MVA: 3 %, 0.1 Hz, 10°.
    pub const IEEE_1547: Self =
        Self { voltage: 0.03, slip: Hertz::new(0.1), angle: Radians::new(10.0 * core::f64::consts::PI / 180.0) };

    /// Whether it permits closing on `reading`.
    #[must_use]
    pub fn permits(&self, reading: &Reading) -> bool {
        reading.voltage.abs() <= self.voltage
            && reading.slip.value().abs() <= self.slip.value()
            && reading.angle.value().abs() <= self.angle.value()
    }
}
