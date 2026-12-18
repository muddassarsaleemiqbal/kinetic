//! What the soil under a contact carries and resists, from the ground's own cells (`docs/decisions.md` §142, §144).

use kn_math::DVec3;
use kn_terrain::bank_law;
use kn_terrain_contact::{MAX_SAMPLES, PatchSample};
use kn_terrain_soil::Bekker;
use kn_terrain_world::{CellPos, UNIT, World as Ground};
use kn_units::Meters;

/// The ground patch a contact asks about for one step: its centre on the ground and its length along the contact.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Patch {
    pub centre: DVec3,
    pub length: f64,
}

/// The height of the ground's virgin datum under the patch: the mean over its sample points of the bank's height
/// (the surface less its loose soil) plus the depth Bekker's virgin curve reaches at the pressure that cell remembers
/// carrying, at the contact's `width`, through the law of the soil that carried it ([`bank_law`]). On ground nothing has pressed it is the bank; in a rut it is where the bank stood
/// before the rut was pressed. Averaged point by point, not from the patch's mean memory, which a patch half on its own
/// rut and half on fresh ground would read too shallow (the depth grows faster than the pressure).
pub(super) fn datum_of(ground: &Ground, found: &PatchSample, cells: &[CellPos; MAX_SAMPLES], width: f64) -> f64 {
    let points = found.point_heights.iter().zip(&found.point_loose).zip(cells);
    let sum: f64 = points.map(|((h, l), &cell)| h.value() - l.value() + pressed(ground, cell, width)).sum();
    sum / f64::from(u32::try_from(MAX_SAMPLES).unwrap_or(1))
}

/// The load the soil carries at depth `z` under the datum, and the area it bears on. On a flat patch `length × width`,
/// `A · min(p_virgin(z), q_u)` (Bekker 1969; Wong 2008, §2.2). Under a rigid wheel of radius `r` and width `b`, rolling,
/// Bekker's `W = b √(2 r z) (3 − n) p_virgin(z) / 3` over the chord `√(2 r z)`, its pressure integrated round the front
/// arc (Bekker, *Theory of Land Locomotion*, 1956; Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §4.1, eq. 4.4),
/// its mean pressure no more than `q_u`.
pub(super) fn carried_load(found: &PatchSample, radius: Option<f64>, length: f64, width: f64, z: f64) -> (f64, f64) {
    let law = &found.bekker.law;
    let most = found.bearing.ultimate.value();
    let (area, mean) = match radius {
        Some(r) => {
            let chord = libm::sqrt(2.0 * r * z.max(0.0));
            let p = law.pressure(Meters::new(width), Meters::new(z)).value();
            (width * chord, (3.0 - law.n) / 3.0 * p)
        }
        None => (length * width, law.pressure(Meters::new(length.min(width)), Meters::new(z)).value()),
    };
    ((area * mean.min(most)).max(0.0), area)
}

/// The ground a rolling wheel rolls onto: the cells at four points across the contact's `width` at `ahead`, and each
/// point's virgin datum, the bank's height plus the depth Bekker's virgin curve reaches at the pressure that cell
/// remembers, through the law of the soil that carried it ([`bank_law`]). Bekker's sinkage `z` and compaction resistance are measured from this ground, the surface the wheel's
/// front arc first meets (Bekker 1956; Wong 2008, §4.1, fig. 4.1); the wheel's own rut lies behind it.
pub(super) fn entry(ground: &Ground, (ahead, right): (DVec3, DVec3), width: f64) -> [(CellPos, f64); 4] {
    [-0.375, -0.125, 0.125, 0.375].map(|r| {
        let p = ahead + right * (r * width);
        let cell = CellPos::under(Meters::new(p.x), Meters::new(p.z));
        (cell, units_m(ground.solid_units(cell)) + pressed(ground, cell, width))
    })
}

/// How far a rigid wheel of `radius` rolling `travel` onto the ground `entry` ([`entry`]) climbs onto it, its lowest
/// point at `low`. The ground ahead stands `h` over the wheel's lowest point, and yields only as far as the load presses
/// it, so a wheel deeper than its load needs rides up its front arc onto it: by at most the arc's slope where it meets
/// that ground, `x / (r − h)` with `x = √(2 r h − h²)`, for each metre rolled, and no higher than the ground itself
/// (Bekker 1969; Wong 2008, §4.1: a rolling wheel's sinkage is set by its load on the ground it meets). How far it
/// truly climbs is the support row's to say, at the load the soil carries; over its own rut (`h` nothing) it climbs
/// nothing, and standing still it climbs nothing: rigid unloading.
pub(super) fn climb(ground: &Ground, entry: &[(CellPos, f64); 4], radius: f64, travel: f64, low: f64) -> f64 {
    let surface = entry.iter().map(|&(cell, _)| units_m(ground.solid_units(cell))).sum::<f64>() / 4.0;
    let h = (surface - low).clamp(0.0, radius);
    let rest = radius - h;
    if h <= 0.0 || rest <= 0.0 {
        return h;
    }
    let x = libm::sqrt(2.0 * radius * h - h * h);
    (travel.abs() * x / rest).min(h)
}

/// The depth in `0..=deepest` at which `carries`, rising with depth, carries `load`: bisected to a nanometre, far under
/// the ground's 40 µm unit.
pub(super) fn settled(carries: impl Fn(f64) -> f64, load: f64, deepest: f64) -> f64 {
    let (mut lo, mut hi) = (0.0, deepest.max(0.0));
    while hi - lo > 1e-9 {
        let mid = 0.5 * (lo + hi);
        if carries(mid) < load { lo = mid } else { hi = mid }
    }
    hi
}

/// The depth `cell`'s bank was pressed by: Bekker's sinkage, at `width`, under the pressure it remembers, through the
/// law of its bank soil ([`bank_law`]).
fn pressed(ground: &Ground, cell: CellPos, width: f64) -> f64 {
    let law = bank_law(ground, cell, ground.solid_units(cell));
    law.sinkage(Meters::new(width), ground.preconsolidation(cell)).value()
}

/// The compaction resistance of the ground ahead, its points' datums `entry` ([`entry`]): the mean over them of
/// `b k (z^(n+1) − s^(n+1)) / (n + 1)` (Bekker 1956; Wong 2008, eq. 2.49) in the soil under the patch, `law`, `z` the
/// contact's lowest point `low` under that point's virgin datum and `s` the depth that point's ground has already
/// yielded ([`entry`]'s depth, read through the law of the soil that yielded). With rigid unloading (issue
/// #109), the ground above `s` reloads without work and only what passes it yields along the virgin curve, so a wheel
/// in its leader's rut pays for nothing it does not press deeper.
pub(super) fn resistance(ground: &Ground, law: &Bekker, entry: &[(CellPos, f64); 4], width: f64, low: f64) -> f64 {
    let b = Meters::new(width);
    let (k, n1) = (law.modulus(b), law.n + 1.0);
    let sum: f64 = entry
        .iter()
        .map(|&(cell, datum)| {
            let s = pressed(ground, cell, width);
            let z = (datum - low).max(0.0);
            k * (libm::pow(z, n1) - libm::pow(s.min(z), n1)) / n1
        })
        .sum();
    width * sum / 4.0
}

/// The height of the highest bedrock under `cells`: each cell's first surface less its soil's depth (the strata's
/// soil over bedrock); minus infinity under ground with no strata.
pub(super) fn bedrock(ground: &Ground, cells: &[CellPos; MAX_SAMPLES]) -> f64 {
    cells
        .iter()
        .filter_map(|&cell| ground.strata(cell).map(|s| units_m(ground.original_units(cell) - s.soil_depth())))
        .fold(f64::NEG_INFINITY, f64::max)
}

/// A direction along the ground, level and of unit length.
pub(super) fn level(v: DVec3) -> DVec3 {
    DVec3::new(v.x, 0.0, v.z).normalize_or_zero()
}

/// `n` units as metres.
fn units_m(n: i64) -> f64 {
    i32::try_from(n).map_or(0.0, f64::from) * UNIT.value()
}
