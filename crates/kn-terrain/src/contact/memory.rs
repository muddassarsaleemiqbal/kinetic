//! What the ground remembers under a rolling contact: how deep each cell's bank was pressed, the virgin datum of the
//! ground a contact rolls onto, and the compaction resistance of pressing it deeper (`docs/decisions.md` §142, §144,
//! §348). Shared by every contact that rolls on soil: a rigid wheel or a track's shoe (`kn-couple-terrain`) and a
//! pneumatic tyre (`kn-couple-traction`).

use kn_math::DVec3;
use kn_terrain_contact::{MAX_SAMPLES, PatchQuery, PatchSample};
use kn_terrain_soil::Bekker;
use kn_terrain_world::{CellPos, UNIT, World};
use kn_units::{Meters, Newtons, Pascals};

use super::law::bank_law;
use super::rut::rut_height;
use super::sample::slopes;
use crate::Edit;

/// The depth `cell`'s bank was pressed by: Bekker's sinkage, at `width`, under the pressure it remembers, through the
/// law of its bank soil ([`bank_law`]).
#[must_use]
pub fn pressed_depth(world: &World, cell: CellPos, width: Meters) -> Meters {
    let law = bank_law(world, cell, world.solid_units(cell));
    law.sinkage(width, world.preconsolidation(cell))
}

/// The ground a rolling contact rolls onto: the cells at four points across the contact's `width` at `ahead`, and each
/// point's virgin datum, the bank's height plus the depth Bekker's virgin curve reaches at the pressure that cell
/// remembers, through the law of the soil that carried it ([`pressed_depth`]). Bekker's sinkage `z` and compaction
/// resistance are measured from this ground, the surface the contact's front first meets (Bekker 1956; Wong, *Theory of
/// Ground Vehicles*, 4th ed., 2008, §4.1, fig. 4.1); the contact's own rut lies behind it.
#[must_use]
pub fn ground_ahead(world: &World, (ahead, right): (DVec3, DVec3), width: Meters) -> [(CellPos, Meters); 4] {
    [-0.375, -0.125, 0.125, 0.375].map(|r| {
        let p = ahead + right * (r * width.value());
        let cell = CellPos::under(Meters::new(p.x), Meters::new(p.z));
        let datum = units_m(world.solid_units(cell)) + pressed_depth(world, cell, width).value();
        (cell, Meters::new(datum))
    })
}

/// The compaction resistance of the ground ahead, its points' datums `ahead` ([`ground_ahead`]): the mean over them of
/// `b k (z^(n+1) − s^(n+1)) / (n + 1)` (Bekker 1956; Wong 2008, eq. 2.49) in the soil under the contact, `law`, `z` the
/// contact's lowest point `low` under that point's virgin datum and `s` the depth that point's ground has already
/// yielded ([`pressed_depth`], read through the law of the soil that yielded). With rigid unloading (issue #109), the
/// ground above `s` reloads without work and only what passes it yields along the virgin curve, so a contact in its
/// leader's rut pays for nothing it does not press deeper.
#[must_use]
pub fn compaction_ahead(
    world: &World,
    law: &Bekker,
    ahead: &[(CellPos, Meters); 4],
    width: Meters,
    low: Meters,
) -> Newtons {
    let (k, n1) = (law.modulus(width), law.n + 1.0);
    let sum: f64 = ahead
        .iter()
        .map(|&(cell, datum)| {
            let s = pressed_depth(world, cell, width).value();
            let z = (datum.value() - low.value()).max(0.0);
            k * (libm::pow(z, n1) - libm::pow(s.min(z), n1)) / n1
        })
        .sum();
    Newtons::new(width.value() * sum / 4.0)
}

/// The virgin ground under a patch, its ruts taken out.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Virgin {
    /// The virgin datum's height under the patch's centre.
    pub datum: Meters,
    /// The virgin datum's normal, a unit vector, world: the ground's own slope, which its ruts and berms do not tilt.
    pub normal: [f64; 3],
    /// The floor the patch stands on: the virgin datum under its centre, lowered by the most the ground under the
    /// patch stands below it.
    pub floor: Meters,
}

/// The virgin ground under the patch `q` that `found` answered: at each sample point the bank's height (the surface
/// less its loose soil) plus the depth Bekker's virgin curve reaches at `width` under the pressure that cell remembers
/// ([`pressed_depth`]), and the least-squares plane through those points. Where a rut has been pressed it is the
/// ground as it stood before (Bekker 1969; Holm 1969), so a contact half on its own rut and half on fresh ground reads
/// the ground's own slope, not a step up the length of its patch, and measures its sinkage from the ground it pressed.
#[must_use]
pub fn virgin(world: &World, q: &PatchQuery, found: &PatchSample, width: Meters) -> Virgin {
    let centre = DVec3::new(q.centre[0].value(), 0.0, q.centre[2].value());
    let level = |v: [f64; 3]| DVec3::new(v[0], 0.0, v[2]).normalize_or_zero();
    let (forward, right) = (level(q.forward), level(q.right));
    let count = usize::from(q.sample_count).min(MAX_SAMPLES);
    let points: Vec<(f64, f64, f64, f64)> = q
        .sample_offsets
        .iter()
        .zip(found.point_heights.iter().zip(&found.point_loose))
        .take(count)
        .map(|(&(f, r), (h, l))| {
            let p = centre + forward * f.value() + right * r.value();
            let cell = CellPos::under(Meters::new(p.x), Meters::new(p.z));
            let datum = h.value() - l.value() + pressed_depth(world, cell, width).value();
            (f.value(), r.value(), datum, h.value())
        })
        .collect();
    let n = f64::from(u32::try_from(points.len()).unwrap_or(0));
    if n < 1.0 {
        let h = found.surface_height;
        return Virgin { datum: h, normal: found.surface_normal, floor: h };
    }
    let fitted: Vec<(f64, f64, f64)> = points.iter().map(|&(f, r, d, _)| (f, r, d)).collect();
    let (b, c) = slopes(&fitted);
    let sum = fitted.iter().fold((0.0, 0.0, 0.0), |s, p| (s.0 + p.0, s.1 + p.1, s.2 + p.2));
    let (mf, mr, md) = (sum.0 / n, sum.1 / n, sum.2 / n);
    let plane = |f: f64, r: f64| md + b * (f - mf) + c * (r - mr);
    let datum = plane(0.0, 0.0);
    let below = points.iter().map(|&(f, r, _, h)| h - plane(f, r)).fold(f64::INFINITY, f64::min);
    let normal = (DVec3::Y - forward * b - right * c).normalize_or(DVec3::Y);
    Virgin { datum: Meters::new(datum), normal: normal.to_array(), floor: Meters::new(datum + below) }
}

/// `edits` of a rut pressed from the virgin datum `datum`, each cell's press remembering the pressure the soil carried
/// where it yielded to: Bekker's virgin pressure at `width` at the depth of the cell's own floor under the datum, read
/// through the law of the soil left at that floor ([`bank_law`], the law it is read back through), no more than the
/// soil's bearing capacity `most` (Bekker 1969; Wong 2008, §2.2; Holm 1969, multi-pass). The soil carried that pressure
/// where the contact stopped, not the step's mean force, which met the soil at the step's start and would leave the
/// memory a step's travel behind the rut. Other edits pass through.
#[must_use]
pub fn remembered(world: &World, edits: Vec<Edit>, datum: Meters, width: Meters, most: Pascals) -> Vec<Edit> {
    edits
        .into_iter()
        .map(|edit| match edit {
            Edit::Press { cell, floor, berms, right, .. } => {
                let law = bank_law(world, cell, floor);
                let reached = Meters::new((datum.value() - rut_height(floor).value()).max(0.0));
                let pressure = Pascals::new(law.pressure(width, reached).value().min(most.value()).max(0.0));
                Edit::Press { cell, floor, pressure, berms, right }
            }
            other => other,
        })
        .collect()
}

/// Whole 40 µm units as metres.
fn units_m(n: i64) -> f64 {
    i32::try_from(n).map_or(0.0, f64::from) * UNIT.value()
}
