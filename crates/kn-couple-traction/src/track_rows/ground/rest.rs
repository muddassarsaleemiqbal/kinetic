//! Where a station's shoes rest on the ground under them, and what the soil they press carries.
//!
//! A track's shoes under a road wheel are a rigid flat plate (Wong, *Theory of Ground Vehicles*, 4th ed., 2008, ch.
//! 4), and the ground pushes a flat face back along the face's own normal (Johnson, *Contact Mechanics*, 1985, §5.2,
//! the flat punch). The face rests on the highest ground under it and presses the ground it stands in: on a pit's
//! edge the ground beside the pit, not the pit's bottom (decisions §374).

use kn_math::DVec3;
use kn_terrain::GroundPoint;
use kn_terrain_world::{CellPos, UNIT};

/// How far the highest ground under a station stands over its shoes' face, along the face's unit normal `n`, the face
/// through the station's `point`: positive where the ground stands over it. None with no ground under it.
pub(super) fn resting(points: &[GroundPoint], (point, n): (DVec3, DVec3)) -> Option<f64> {
    points.iter().map(|g| g.at.x * n.x + g.at.z * n.z + (g.surface.value() - point.y) * n.y).reduce(f64::max)
}

/// The ground under a face `half` long and wide each way along the level `forward` and `right` that it presses down with
/// it: the points whose cells' centres it covers, as the rut it leaves has it (`kn_terrain::plane_rut_edits`). All of
/// them where it covers none.
pub(super) fn covered(points: &[GroundPoint], (forward, right): (DVec3, DVec3), half: [f64; 2]) -> Vec<GroundPoint> {
    let under = |g: &&GroundPoint| g.at.dot(forward).abs() <= half[0] && g.at.dot(right).abs() <= half[1];
    let some: Vec<GroundPoint> = points.iter().filter(under).copied().collect();
    if some.is_empty() { points.to_vec() } else { some }
}

/// What the soil under a station's face carries ([`bear`]).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct Bearing {
    /// The mean pressure the soil yields at over the whole face, Pa: the pressure each point the face presses yields
    /// at, over all the face's points.
    pub pressure: f64,
    /// The share of the face's points whose ground it presses.
    pub share: f64,
    /// How deep the face stands under the virgin ground where it presses it, at most.
    pub sunk: f64,
    /// How deep the face stands under the virgin ground where it presses it, on the mean: negative where it stands
    /// over it.
    pub depth: f64,
}

/// What the soil under a station's face carries: at each of the face's ground `points` that the face presses, the
/// pressure the soil yields at, `pressure(cell, datum, low)` where the face has reached `low` under that point's virgin
/// `datum` (Bekker's `p = k zⁿ`, Bekker 1969; Wong 2008, §2.2, read point by point over the plate). The face lies through the
/// station's `point` square to `n`, its floor `highest` over it along `n` ([`resting`]); where the face stands under
/// its floor, by its elastic press on soil that gives `give` metres a pascal or beside higher ground it has just come
/// under, the depth is read at the face. A point is pressed where its ground reaches the face. Points
/// the face clears, over a pit, carry nothing. Between the two, elastic soil carries a share that falls to nothing as the
/// face clears it by its own press at its yield: a rut's height is known no nearer than that, since each cell came back by
/// its own press and the rut records the station's. Counted whole or not at all, half a station's points came and went by
/// 40 µm as a parked crawler rocked, its yield with them, and that kept it rocking and walked it down a 30° slope.
pub(super) fn bear(
    points: &[GroundPoint],
    (point, n, highest): (DVec3, DVec3, f64),
    give: Option<f64>,
    pressure: impl Fn(CellPos, f64, f64) -> f64,
) -> Bearing {
    let up = n.y.max(1e-6);
    let (mut sum, mut pressed, mut sunk, mut depth) = (0.0, 0.0, 0.0_f64, 0.0);
    let mut asked: Vec<(CellPos, f64)> = Vec::with_capacity(points.len());
    for g in points {
        let face = point.y - (n.x * g.at.x + n.z * g.at.z) / up;
        let floor = face + highest / up;
        let low = face.min(floor);
        let clear = low - g.surface.value();
        // The points of one cell are one ([`kn_terrain::ground_points`]).
        let known = asked.iter().rev().find(|(c, _)| *c == g.cell).map(|c| c.1);
        let bearing = known.unwrap_or_else(|| {
            let bearing = pressure(g.cell, g.datum.value(), low).max(0.0);
            asked.push((g.cell, bearing));
            bearing
        });
        let reach = give.map_or(0.0, |c| c * bearing);
        let part = if clear <= UNIT.value() { 1.0 } else { 1.0 - ((clear - UNIT.value()) / reach).min(1.0) };
        if part <= 0.0 {
            continue;
        }
        sum += part * bearing;
        pressed += part;
        sunk = sunk.max(g.datum.value() - face);
        depth += part * (g.datum.value() - face);
    }
    let all = f64::from(u32::try_from(points.len()).unwrap_or(u32::MAX)).max(1.0);
    Bearing { pressure: sum / all, share: pressed / all, sunk: sunk.max(0.0), depth: depth / pressed.max(1e-3) }
}
