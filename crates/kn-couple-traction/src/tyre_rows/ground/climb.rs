//! A tyre in a rut deeper than its load needs rides up out of it as it rolls.

/// How near the depth that carries the load is found, metres: a quarter of the ground's 40 µm unit.
const NEAR: f64 = 1e-5;

/// How deep a tyre that stood `stood` deep under the virgin ground stands now that it has rolled `travel` further
/// onto ground whose surface lies `ahead` deep, metres; `radius` is its free radius and `mean` the mean pressure over
/// its arc for each unit of the pressure at its lowest point, `(3 − n) / 3` (Wong, *Theory of Ground Vehicles*, 4th
/// ed., 2008, eq. 2.54).
///
/// A rolling wheel's sinkage is set by its load on the ground it meets (Bekker 1969; Wong 2008, §2.5.2), not by how
/// deep it once stood: a wheel deeper than its load presses the ground ahead rides up its front arc onto it. Rolling
/// up a path of slope `s` out of the ground, the rim leaves the soil where it moves along that path, `x₂ = r s` ahead
/// of its lowest point, and only the arc from there to where it enters, `x₁ = √(2 r z)`, is pressed: it bears `W(z) −
/// b p r s`, so under the load `W` it last bore, on ground that `carries(z)` it level, it climbs at `s = (1 − W /
/// W(z)) mean x₁ / r`: fast where it is much too deep, not at all where its load holds it. It climbs no higher than
/// the ground ahead and no further than the depth that carries its load, and standing still it climbs nothing: the
/// soil unloads rigidly (decisions §778).
///
/// Left in the deepest rut it ever pressed, a wheel dragged that rut's whole compaction from then on; climbing at its
/// front arc's own slope whatever it bore, it got back on the way up all it had put into the soil on the way down,
/// and bounced ever higher over 15 cm of snow (`docs/decisions.md` §518).
pub(super) fn climbed(
    (stood, ahead): (f64, f64),
    (radius, travel, mean): (f64, f64, f64),
    (carries, load): (impl Fn(f64) -> f64, f64),
) -> f64 {
    let over = (stood - ahead.max(0.0)).max(0.0);
    let level = carries(stood);
    if over <= 0.0 || travel <= 0.0 || level <= load {
        return stood;
    }
    let arc = libm::sqrt(2.0 * radius * stood);
    let slope = (1.0 - load.max(0.0) / level) * mean * arc / radius;
    let highest = stood - (slope * travel).min(over);
    if carries(highest) >= load {
        return highest;
    }
    let (mut lo, mut hi) = (highest, stood);
    while hi - lo > NEAR {
        let mid = 0.5 * (lo + hi);
        if carries(mid) < load { lo = mid } else { hi = mid }
    }
    hi
}
