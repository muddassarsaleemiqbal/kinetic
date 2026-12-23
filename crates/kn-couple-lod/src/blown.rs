//! The weather's wind and the sea's current laid along the far tier's routes (`lod-systems.md` §3.1): sampled where each stretch lies on the map, every so often, and turned into what goes with the
//! route's vehicles and across it.

use kn_lod_systems::Blows;
use kn_math::{DVec3, det};
use kn_units::{Meters, MetersPerSecond};

/// What blows and flows along a route `length` long that goes once round a circle from its easternmost point toward `+z`, in `stretches` of it: `at` gives the wind and the current, m/s, at a
/// place from the circle's middle, m, all level. A stretch has what its own middle has.
#[must_use]
pub fn ringed(length: Meters, stretches: u32, at: impl Fn(DVec3) -> (DVec3, DVec3)) -> Vec<Blows> {
    let radius = length.value() / core::f64::consts::TAU;
    let share = 1.0 / f64::from(stretches.max(1));
    (0..stretches)
        .map(|k| {
            let from = f64::from(k) * share;
            let (s, c) = det::sin_cos(core::f64::consts::TAU * (from + 0.5 * share));
            let way = DVec3::new(-s, 0.0, c);
            // `+z` is to the right of `+x`.
            let right = DVec3::new(-way.z, 0.0, way.x);
            let along = |v: DVec3| [v.dot(way), v.dot(right)].map(MetersPerSecond::new);
            let (wind, current) = at(DVec3::new(c, 0.0, s) * radius);
            let to = if k + 1 == stretches { 1.0 } else { from + share };
            Blows { along: from * length.value()..to * length.value(), wind: along(wind), current: along(current) }
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::ringed;
    use kn_math::DVec3;
    use kn_units::Meters;

    /// A quarter of the way round, in the second of four stretches' middle at 135°, a ring goes back and to the left, `(−√½, −√½)`: a wind along `+x` of 10 m/s is 7.07 against it, and 7.07 across it to its left's
    /// other side; a current that goes round with it is all along it everywhere, and there is no gap between the stretches.
    #[test]
    fn a_wind_goes_with_and_across_a_ring() {
        let round = |p: DVec3| DVec3::new(-p.z, 0.0, p.x).normalize() * 2.0;
        let all = ringed(Meters::new(4_000.0), 4, |p| (DVec3::X * 10.0, round(p)));
        let half = 10.0 * core::f64::consts::FRAC_1_SQRT_2;
        let [with, across] = all[1].wind.map(|v| v.value());
        println!("{:?}", all[1]);
        assert!((with + half).abs() < 1e-9 && (across - half).abs() < 1e-9, "{with} {across}");
        for (k, b) in all.iter().enumerate() {
            let [with, across] = b.current.map(|v| v.value());
            assert!((with - 2.0).abs() < 1e-9 && across.abs() < 1e-9, "{k}: {with} {across}");
            assert!((b.along.end - all.get(k + 1).map_or(4_000.0, |n| n.along.start)).abs() < 1e-9);
        }
    }
}
