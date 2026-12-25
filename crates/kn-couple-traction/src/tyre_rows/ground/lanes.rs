//! The lanes of ground a tread rests on across its width.

use kn_math::DVec3;
use kn_terrain::{GroundPoint, Virgin};
use kn_terrain_contact::MAX_SAMPLES;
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
    // Each point's bank over the field's slopes, how far that rises to it, and how far along and across the patch it lies.
    let mut read = [Read::default(); MAX_SAMPLES];
    for ((r, g), i) in read.iter_mut().zip(points).zip(0..) {
        let (f, s) = (g.at.dot(forward), g.at.dot(right));
        let firm = g.surface.value() - loose.get(i).map_or(0.0, |l: &Meters| l.value());
        let rise = along * f + across * s;
        *r = Read { bank: firm - rise, firm, rise, at: (f, s) };
    }
    let read = || read.iter().zip(points).enumerate();
    let trailing = |i: usize| (i / LANES < LANES / 2) == (way > 0.0);
    let mut floors = [f64::INFINITY; LANES];
    for (i, (r, _)) in read().filter(|(i, _)| trailing(*i)) {
        if let Some(lane) = floors.get_mut(i % LANES) {
            *lane = lane.min(r.bank);
        }
    }
    let highest = floors.iter().copied().filter(|h| h.is_finite()).fold(f64::NEG_INFINITY, f64::max);
    if !highest.is_finite() {
        return None;
    }
    let reach = lowest.min(highest).max(highest - wrap);
    let lane = |i: usize| floors.get(i % LANES).is_some_and(|h| *h >= reach);
    let floor = floors.iter().copied().filter(|h| *h >= reach).fold(f64::INFINITY, f64::min);
    let bears = |i: usize, r: &Read, g: &GroundPoint| {
        // A lip stands a face over the floor: far from as much, it need not be asked for.
        let lip = || r.bank > floor + 0.5 * FACE && lips(g, floor + r.rise);
        lane(i) && r.bank >= floor - UNIT.value() && !lip()
    };
    let mut on = [false; MAX_SAMPLES];
    for (on, (i, (r, g))) in on.iter_mut().zip(read()) {
        *on = bears(i, r, g);
    }
    let bearing = || read().zip(&on).filter(|(_, on)| **on).map(|((i, (r, g)), _)| (i, r, g));
    let slopes = (slope(bearing().map(|(i, r, g)| (i, r.at, g.lay.value())), across).unwrap_or(along), across);
    let rise = |r: &Read| slopes.0 * r.at.0 + slopes.1 * r.at.1;
    let count = f64::from(u32::try_from(bearing().count()).ok()?);
    let datum = bearing().map(|(_, r, g)| g.datum.value() - rise(r)).sum::<f64>() / count;
    let below = bearing()
        .filter(|&(i, ..)| trailing(i))
        .map(|(_, r, _)| r.firm - rise(r) - datum)
        .fold(f64::INFINITY, f64::min);
    let normal = (DVec3::Y - forward * slopes.0 - right * slopes.1).normalize_or(DVec3::Y);
    Some(Virgin { datum: Meters::new(datum), normal: normal.to_array(), floor: Meters::new(datum + below) })
}

/// What [`rested`] reads of a point.
#[derive(Clone, Copy, Default)]
struct Read {
    bank: f64,
    firm: f64,
    rise: f64,
    at: (f64, f64),
}

/// The least-squares slope along of the ground under `points` as it lay before it was pressed, each with its index in the query, how far along and across
/// the patch it lies and how high that ground lay, lowered by its rise `across`, pooled within each lane about the lane's own mean: none where they do
/// not spread along. Fitted through all the lanes about one mean, a lane standing lower than the rest (a furrow's edge
/// under the tread), whose points bore in some rows and not others, tipped the plane 0.2 to 0.4 along on every other
/// step (`docs/decisions.md` §446).
fn slope(points: impl Iterator<Item = (usize, (f64, f64), f64)> + Clone, across: f64) -> Option<f64> {
    let points = points.map(|(i, (f, r), lay)| (i, (f, lay - across * r)));
    let mut sums = [(0.0, 0.0, 0.0); LANES];
    for (i, (f, d)) in points.clone() {
        if let Some(s) = sums.get_mut(i % LANES) {
            *s = (s.0 + 1.0, s.1 + f, s.2 + d);
        }
    }
    let n = sums.iter().map(|s| s.0).sum::<f64>();
    let means = sums.map(|(n, f, d)| if n > 0.0 { (f / n, d / n) } else { (0.0, 0.0) });
    let (ff, fd) = points.fold((0.0, 0.0), |s, (i, (f, d))| {
        let (mf, md) = means.get(i % LANES).copied().unwrap_or_default();
        (s.0 + (f - mf) * (f - mf), s.1 + (f - mf) * (d - md))
    });
    // Resolved only where they spread along by a quarter of a cell, root mean square, as two rows of cells do
    // (`kn_terrain`'s own fit).
    let least = n * (0.25 * CELL.value()) * (0.25 * CELL.value());
    (n >= 1.0 && ff >= least).then(|| fd / ff)
}
