//! What the soil under a contact carries and resists, from the ground's own cells (`docs/decisions.md` §142, §144).

use kn_math::{DVec3, halved_by};
use kn_terrain::{carries, pressed_depth};
use kn_terrain_contact::{MAX_SAMPLES, PatchSample};
use kn_terrain_soil::Founded;
use kn_terrain_world::{CellPos, World as Ground};
use kn_units::Meters;

use super::lie::{Lie, middle, units_m};

/// The ground patch a contact asks about for one step: its centre on the ground and its length along the contact.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub(super) struct Patch {
    pub centre: DVec3,
    pub length: f64,
}

/// The height of the ground's virgin datum at `at` under the patch, on the hill `lie`: the mean over its sample points of the bank's height
/// (the surface less its loose soil) plus the depth Bekker's virgin curve reaches at the pressure that cell remembers
/// carrying, at the contact's `width`, through the law of the soil that carried it ([`kn_terrain::bank_law`]). On
/// ground nothing has pressed it is the bank; in a rut it is where the bank stood
/// before the rut was pressed. Averaged point by point, not from the patch's mean memory, which a patch half on its own
/// rut and half on fresh ground would read too shallow (the depth grows faster than the pressure). Each point is
/// brought to `at` along the hill from its cell's centre, whose height a cell's is.
pub(super) fn datum_of(
    ground: &Ground,
    found: &PatchSample,
    cells: &[CellPos; MAX_SAMPLES],
    width: f64,
    (at, lie): (DVec3, &Lie),
) -> f64 {
    let points = found.point_heights.iter().zip(&found.point_loose).zip(cells);
    let sum: f64 = points
        .map(|((h, l), &cell)| {
            let stood = h.value() - l.value() + pressed_depth(ground, cell, Meters::new(width)).value();
            stood - lie.rise(middle(cell) - at)
        })
        .sum();
    sum / f64::from(u32::try_from(MAX_SAMPLES).unwrap_or(1))
}

/// A contact's face on the ground for one step.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Face {
    /// A wheel's radius; none on a flat shoe.
    pub radius: Option<f64>,
    /// The patch's length along the contact.
    pub length: f64,
    pub width: f64,
    /// How high the firm ground beside the patch stands over the virgin datum its depth is measured from.
    pub beside: f64,
    /// What it stands on.
    pub on: Founded,
}

impl Face {
    /// The mean pressure the soil under it bears at most with the face `z` under the datum: Terzaghi's `q_u` at the depth
    /// `D` its base stands under the firm ground beside it ([`kn_terrain::carries`]), on a flat patch its whole
    /// depth. Under a wheel's front arc the base rises by `x² / 2r` from its lowest point to the ground it meets, so its
    /// mean depth over the chord is a third of `z` less, and `q_u`, linear in `D`, averaged round the arc as Bekker
    /// averages his plate pressure, is `q_u` at that mean depth.
    pub(super) fn bears(&self, z: f64) -> f64 {
        self.capacity(self.beside + if self.radius.is_some() { z - z / 3.0 } else { z })
    }

    /// What that soil carries with the face's base `depth` under the firm ground beside it.
    pub(super) fn capacity(&self, depth: f64) -> f64 {
        carries(&self.on, Meters::new(depth)).value()
    }
}

/// The load the soil carries at depth `z` under the datum, and the area it bears on. On a flat patch `length × width`,
/// `A · min(p_virgin(z), q_u)` (Bekker 1969; Wong 2008, §2.2). Under a rigid wheel of radius `r` and width `b`,
/// rolling, Bekker's `W = b √(2 r z) (3 − n) p_virgin(z) / 3` over the chord `√(2 r z)`, its pressure integrated round
/// the front arc (Bekker, *Theory of Land Locomotion*, 1956; Wong, *Theory of Ground Vehicles*, 4th ed., 2008, §4.1,
/// eq. 4.4), its mean pressure no more than `q_u` ([`Face::bears`]).
pub(super) fn carried_load(found: &PatchSample, face: &Face, z: f64) -> (f64, f64) {
    let law = &found.bekker.law;
    let Face { radius, length, width, .. } = *face;
    let most = face.bears(z);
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

/// How far a rigid wheel of `radius` rolling `travel` onto the ground ahead climbs onto it. That ground stands `over`
/// (`h`) over the wheel's lowest point, as that point's height runs on along the hill, and yields only as
/// far as the load presses it, so a wheel deeper than its load needs rides up its front arc onto it: by at most the
/// arc's slope where it meets that ground, `x / (r − h)` with `x = √(2 r h − h²)`, for each metre rolled, and no higher
/// than the ground itself (Bekker 1969; Wong 2008, §4.1: a rolling wheel's sinkage is set by its load on the ground it
/// meets). How far it truly climbs is the support row's to say, at the load the soil carries; over its own rut (`h`
/// nothing) it climbs nothing, and standing still it climbs nothing: rigid unloading.
pub(super) fn climb(over: f64, radius: f64, travel: f64) -> f64 {
    let h = over.clamp(0.0, radius);
    let rest = radius - h;
    if h <= 0.0 || rest <= 0.0 {
        return h;
    }
    let x = libm::sqrt(2.0 * radius * h - h * h);
    (travel.abs() * x / rest).min(h)
}

/// The depth in `0..=deepest` at which `carries`, rising with depth, carries `load`: bisected to a nanometre, far under
/// the ground's 40 µm unit, looking only where the answer is not plain (`docs/decisions.md` §1274).
pub(super) fn settled(carries: impl Fn(f64) -> f64, load: f64, deepest: f64) -> f64 {
    let (deepest, mut steps) = (deepest.max(0.0), 0);
    let mut left = deepest;
    while left > 1e-9 {
        (left, steps) = (0.5 * left, steps + 1);
    }
    let [_, hi] = halved_by([0.0, deepest], steps, 1e-12, (|z: f64| carries(z) - load, |over: f64| over < 0.0));
    hi
}

/// The height of the highest bedrock under `cells`, each brought to `at` along the hill `lie`: each cell's first surface less its soil's depth (the strata's
/// soil over bedrock); minus infinity under ground with no strata.
pub(super) fn bedrock(ground: &Ground, cells: &[CellPos; MAX_SAMPLES], (at, lie): (DVec3, &Lie)) -> f64 {
    let new = |i: usize, cell: &CellPos| !cells.iter().take(i).rev().any(|c| c == cell);
    let each = cells.iter().enumerate().filter(|&(i, cell)| new(i, cell));
    let mut walk = ground.walk();
    each.map(|(_, &cell)| cell)
        .filter_map(|cell| {
            let spot = walk.spot(cell);
            let rock = spot.strata().map(|s| units_m(spot.original_units() - s.soil_depth()))?;
            Some(rock - lie.rise(middle(cell) - at))
        })
        .fold(f64::NEG_INFINITY, f64::max)
}

/// A direction along the ground, level and of unit length.
pub(super) fn level(v: DVec3) -> DVec3 {
    DVec3::new(v.x, 0.0, v.z).normalize_or_zero()
}
