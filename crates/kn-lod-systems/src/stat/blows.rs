//! The wind along a route and the current in it (`lod-systems.md` §3.1): what the weather's own maps say there every so often, stretch by stretch, so that a truck climbs a gale's drag, a tail wind
//! brings an aircraft home early, and a ship makes less over the ground against the stream.

use kn_units::MetersPerSecond;

/// What moves past one stretch of a route.
#[derive(Clone, Debug, PartialEq)]
pub struct Blows {
    /// The stretch, m along the route.
    pub along: core::ops::Range<f64>,
    /// The wind at the height its vehicles go: along their way with them, and across it to their right.
    pub wind: [MetersPerSecond; 2],
    /// A shipping lane's current, the same way.
    pub current: [MetersPerSecond; 2],
}

/// What moves past a vehicle, m/s, as in [`Blows`].
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Past {
    pub(crate) wind: [f64; 2],
    pub(crate) current: [f64; 2],
}

impl Blows {
    /// What moves past a vehicle `at` m along a route of these stretches: nothing outside them.
    pub(crate) fn at(all: &[Self], at: f64) -> Past {
        let of = |pair: [MetersPerSecond; 2]| pair.map(|v| v.value());
        let here = all.iter().find(|b| b.along.contains(&at));
        here.map_or(Past::default(), |b| Past { wind: of(b.wind), current: of(b.current) })
    }
}

/// The speed through a medium that moves `[with, across]` of a vehicle that holds its way over the ground at `v`, its nose turned into what comes across: `√((v − with)² + across²)`, negative where
/// the medium overtakes it.
pub(crate) fn through(v: f64, [with, across]: [f64; 2]) -> f64 {
    kn_math::det::hypot(v - with, across) * if v < with { -1.0 } else { 1.0 }
}

/// The speed over the ground of one that goes at `speed` through that medium: [`through`] the other way about.
pub(crate) fn over_ground(speed: f64, [with, across]: [f64; 2]) -> f64 {
    libm::sqrt((speed * speed - across * across).max(0.0)) + with
}
