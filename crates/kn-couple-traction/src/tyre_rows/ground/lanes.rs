//! The lanes of ground a tread rests on across its width.

use kn_math::DVec3;
use kn_terrain::{GroundPoint, Virgin};
use kn_terrain_world::CELL;
use kn_units::Meters;

/// The lanes across the tread: the query's four columns (`GroundTyre`'s 4 × 4 grid, along its length then across).
const LANES: usize = 4;

/// The ground a tread rests on where it does not rest on all of it, as [`kn_terrain::virgin`] reads the ground under
/// the whole patch: `points` in the query's order, the patch's level `forward` and `right`, the slope `across` of the
/// tread's own line along `right` (its axle's), and `whole`, the virgin ground under the whole patch. Along each of the
/// four lanes across the tread its floor is the lowest ground, the lane's own rut, which its front presses on down to;
/// across them the belted tread is stiff, a beam across its ribs on its axle's line, and rests on the lanes whose
/// floors stand within `reach` (its lugs' height or its carcass's deflection) of the highest, over a lower lane beside
/// them (the multi-rib tyre on an uneven road: Schmeitz, "A semi-empirical three-dimensional model of the pneumatic
/// tyre rolling over arbitrarily uneven road surfaces", Delft 2004, ch. 4). Their virgin ground runs along through
/// their own points' virgin datums, in least squares, and across on the tread's line. None where every lane bears: the
/// whole patch's ground is the ground it rests on.
///
/// The soil under them is still read as carrying the whole tread's load at their sinkage, up to twice what their own
/// width carries (Bekker's rigid wheel's load grows with its width, Wong 2008, eq. 2.54): carried on their share alone,
/// a tread half over a furrow sank past the loam's bearing capacity, whose remembered pressure no longer gives back the
/// virgin datum, and on a patch two cells long the datum's slope ran away (`docs/decisions.md` §410).
///
/// Read across the whole tread, a tyre half over a furrow found the furrow's floor and fell to it, and pressed the
/// ground beside the furrow down with it; and the plane fitted through the furrow's step leaned 40° across the tread.
pub(super) fn rested(
    points: &[GroundPoint],
    (forward, right): (DVec3, DVec3),
    (across, reach): (f64, f64),
    whole: Virgin,
) -> Option<Virgin> {
    let n = DVec3::from_array(whole.normal);
    let rise = |g: &GroundPoint, along: f64| along * g.at.dot(forward) + across * g.at.dot(right);
    let along = -n.dot(forward) / n.y.max(1e-6);
    let mut floors = [f64::INFINITY; LANES];
    for (i, g) in points.iter().enumerate() {
        if let Some(lane) = floors.get_mut(i % LANES) {
            *lane = lane.min(g.surface.value() - rise(g, along));
        }
    }
    let highest = floors.iter().copied().filter(|h| h.is_finite()).fold(f64::NEG_INFINITY, f64::max);
    let bears = |i: usize| floors.get(i % LANES).is_some_and(|h| *h >= highest - reach);
    if !highest.is_finite() || (0..LANES).all(bears) {
        return None;
    }
    let bearing: Vec<&GroundPoint> = points.iter().enumerate().filter(|(i, _)| bears(*i)).map(|(_, g)| g).collect();
    let along = slope(&bearing, (forward, right), across)?;
    let count = f64::from(u32::try_from(bearing.len()).ok()?);
    let datum = bearing.iter().map(|g| g.datum.value() - rise(g, along)).sum::<f64>() / count;
    let below = bearing.iter().map(|g| g.surface.value() - rise(g, along) - datum).fold(f64::INFINITY, f64::min);
    let normal = (DVec3::Y - forward * along - right * across).normalize_or(DVec3::Y);
    Some(Virgin { datum: Meters::new(datum), normal: normal.to_array(), floor: Meters::new(datum + below) })
}

/// The least-squares slope along `forward` through the virgin datums of `points`, each lowered by its rise `across`
/// along `right`: level where they do not spread along.
fn slope(points: &[&GroundPoint], (forward, right): (DVec3, DVec3), across: f64) -> Option<f64> {
    let n = f64::from(u32::try_from(points.len()).ok()?);
    if n < 1.0 {
        return None;
    }
    let read = |g: &GroundPoint| (g.at.dot(forward), g.datum.value() - across * g.at.dot(right));
    let (sf, sd) = points.iter().map(|g| read(g)).fold((0.0, 0.0), |s, (f, d)| (s.0 + f, s.1 + d));
    let (mf, md) = (sf / n, sd / n);
    let spread = |s: (f64, f64), (f, d): (f64, f64)| (s.0 + (f - mf) * (f - mf), s.1 + (f - mf) * (d - md));
    let (ff, fd) = points.iter().map(|g| read(g)).fold((0.0, 0.0), spread);
    // Resolved only where they spread along by a quarter of a cell, root mean square, as two rows of cells do
    // (`kn_terrain`'s own fit).
    let least = n * (0.25 * CELL.value()) * (0.25 * CELL.value());
    Some(if ff >= least { fd / ff } else { 0.0 })
}
