//! The lanes of ground a tread rests on across its width.

use kn_math::DVec3;
use kn_terrain::{GroundPoint, Virgin};
use kn_terrain_world::{CELL, UNIT};
use kn_units::Meters;

use super::ledge::FACE;

/// The lanes across the tread: the query's four columns (`GroundTyre`'s 4 × 4 grid, along its length then across).
const LANES: usize = 4;

/// The ground a tread rests on: `points` in the query's order (its 4 × 4 grid, along its length then across) with the
/// `loose` soil lying on each, the patch's level `forward` and `right`, the `way` it rolls along `forward` (±1), the
/// field's own slopes `along` and `across` it (the ground as it lay before any tool or wheel cut or pressed it), and
/// how low the tyre's undeformed outline reaches (`lowest`) and its carcass's deflection under its rated load (`wrap`).
/// Heights are compared on the field's own slopes, so neither a furrow beside the tread nor one ahead of it tilts the
/// ground they are read on, and its bank, under the loose soil a tool left on it, which carries nothing (Bekker's
/// sinkage is the firm ground's, Wong 2008, §2.4). None where it reads no ground.
///
/// Along each of the four lanes across the tread its floor is the lowest bank under the patch's trailing half, the
/// lane's own rut, on which the tyre stands while its leading half presses the ground ahead down to it: ground ahead
/// lower than that, a hole or a furrow's start, carries nothing until the tyre rolls over its edge (a wheel stays on
/// its step until its centre passes the edge). Across the lanes the belted tread is stiff, a beam across its ribs: it
/// rests on the lanes its undeformed outline reaches down to, and on none further below the highest than its carcass
/// deflects under its rated load, bridging a lower lane beside them (the multi-rib tyre on an uneven road: Schmeitz, "A
/// semi-empirical three-dimensional model of the pneumatic tyre rolling over arbitrarily uneven road surfaces", Delft
/// 2004, ch. 4). The ground it rests on runs along as the points that bear lay before they were pressed, in least squares
/// where they spread along, else on the field's slope, and across on the field's slope; its floor is the lowest bank of
/// their trailing points under that plane.
///
/// Read across the whole tread, a tyre half over a furrow found the furrow's floor and fell to it, and pressed the
/// ground beside the furrow down with it; and the plane fitted through the furrow's step leaned 40° across the tread.
/// Read along its whole length, a tyre rolling toward a furrow's start fell into it from a quarter of a patch away, and
/// pressed itself 1.4 m down under 3.3 MN (#141). Laid across on its axle's line, a tractor leaning on its plough's
/// side draft pressed its low side's ruts deeper and leaned further, until it lifted a front wheel in its first pass
/// (`docs/decisions.md` §410 and §426). Bearing within the carcass's deflection of the highest lane, a tyre whose
/// tread was a quarter over ploughed land 8 cm lower took the lower lane in when a jolt deflected it, its floor dropped
/// and its load with it, and it let the lane go again: 17 and 57 kN on alternate steps (§446).
///
/// The soil under them is still read as carrying the whole tread's load at their sinkage, up to twice what their own
/// width carries (Bekker's rigid wheel's load grows with its width, Wong 2008, eq. 2.54): carried on their share alone,
/// a tread half over a furrow sank past the loam's bearing capacity, whose remembered pressure no longer gives back the
/// virgin datum, and on a patch two cells long the datum's slope ran away (`docs/decisions.md` §410).
///
/// Packed soil that stands a face over a floor beside it, as `lips` tells of a point and that floor, is a lip the tyre
/// climbs, no part of the ground it rests on (`super::ledge`).
pub(super) fn rested(
    (points, loose, lips): (&[GroundPoint], &[Meters], impl Fn(&GroundPoint, f64) -> bool),
    (forward, right, way): (DVec3, DVec3, f64),
    (along, across, (lowest, wrap)): (f64, f64, (f64, f64)),
) -> Option<Virgin> {
    let rise = |g: &GroundPoint, (along, across): (f64, f64)| along * g.at.dot(forward) + across * g.at.dot(right);
    let bank = |(i, g): (usize, &GroundPoint)| {
        g.surface.value() - loose.get(i).map_or(0.0, |l| l.value()) - rise(g, (along, across))
    };
    let trailing = |i: usize| (i / LANES < LANES / 2) == (way > 0.0);
    let mut floors = [f64::INFINITY; LANES];
    for (i, g) in points.iter().enumerate().filter(|(i, _)| trailing(*i)) {
        if let Some(lane) = floors.get_mut(i % LANES) {
            *lane = lane.min(bank((i, g)));
        }
    }
    let highest = floors.iter().copied().filter(|h| h.is_finite()).fold(f64::NEG_INFINITY, f64::max);
    if !highest.is_finite() {
        return None;
    }
    let reach = lowest.min(highest).max(highest - wrap);
    let lane = |i: usize| floors.get(i % LANES).is_some_and(|h| *h >= reach);
    let floor = floors.iter().copied().filter(|h| *h >= reach).fold(f64::INFINITY, f64::min);
    let bears = |(i, g): (usize, &GroundPoint)| {
        let h = bank((i, g));
        // A lip stands a face over the floor: far from as much, it need not be asked for.
        let lip = || h > floor + 0.5 * FACE && lips(g, floor + rise(g, (along, across)));
        lane(i) && h >= floor - UNIT.value() && !lip()
    };
    let bearing: Vec<(usize, &GroundPoint)> = points.iter().enumerate().filter(|&p| bears(p)).collect();
    let slopes = (slope(&bearing, (forward, right), across).unwrap_or(along), across);
    let grounds: Vec<&GroundPoint> = bearing.iter().map(|&(_, g)| g).collect();
    let count = f64::from(u32::try_from(grounds.len()).ok()?);
    let datum = grounds.iter().map(|g| g.datum.value() - rise(g, slopes)).sum::<f64>() / count;
    let below = bearing
        .iter()
        .filter(|&&(i, _)| trailing(i))
        .map(|&(i, g)| g.surface.value() - loose.get(i).map_or(0.0, |l| l.value()) - rise(g, slopes) - datum)
        .fold(f64::INFINITY, f64::min);
    let normal = (DVec3::Y - forward * slopes.0 - right * slopes.1).normalize_or(DVec3::Y);
    Some(Virgin { datum: Meters::new(datum), normal: normal.to_array(), floor: Meters::new(datum + below) })
}

/// The least-squares slope along `forward` of the ground under `points` as it lay before it was pressed, each with its index in the query and
/// lowered by its rise `across` along `right`, pooled within each lane about the lane's own mean: none where they do
/// not spread along. Fitted through all the lanes about one mean, a lane standing lower than the rest (a furrow's edge
/// under the tread), whose points bore in some rows and not others, tipped the plane 0.2 to 0.4 along on every other
/// step (`docs/decisions.md` §446).
fn slope(points: &[(usize, &GroundPoint)], (forward, right): (DVec3, DVec3), across: f64) -> Option<f64> {
    let read = |g: &GroundPoint| (g.at.dot(forward), g.lay.value() - across * g.at.dot(right));
    let mut sums = [(0.0, 0.0, 0.0); LANES];
    for &(i, g) in points {
        let (f, d) = read(g);
        if let Some(s) = sums.get_mut(i % LANES) {
            *s = (s.0 + 1.0, s.1 + f, s.2 + d);
        }
    }
    let mean = |i: usize| {
        sums.get(i % LANES).map_or((0.0, 0.0), |&(n, f, d)| if n > 0.0 { (f / n, d / n) } else { (0.0, 0.0) })
    };
    let (ff, fd) = points.iter().fold((0.0, 0.0), |s, &(i, g)| {
        let ((f, d), (mf, md)) = (read(g), mean(i));
        (s.0 + (f - mf) * (f - mf), s.1 + (f - mf) * (d - md))
    });
    let n = f64::from(u32::try_from(points.len()).ok()?);
    // Resolved only where they spread along by a quarter of a cell, root mean square, as two rows of cells do
    // (`kn_terrain`'s own fit).
    let least = n * (0.25 * CELL.value()) * (0.25 * CELL.value());
    (n >= 1.0 && ff >= least).then(|| fd / ff)
}
