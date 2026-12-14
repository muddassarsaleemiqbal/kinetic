use kn_math::{DMat3, DVec3};

use super::super::Ends;
use super::{friction, point_rows};
use crate::lone::bundle::{MAX_POINTS, Point};
use crate::lone::wide::{LANES, Mask, WSym, WVec, Wide};

/// A body of unit mass and unit inertia pressed on a fixed one at two points with no slip at either, their anchors
/// standing 1/64 m apart along the normal (the round 15 review, finding 2): `(−1/4 ± 1/64, ±1/8, 0)` in the contact
/// frame (normal first), 8 N s on each, μ 0.6, the body at `v = (0, 0, −2)`, `ω = (1, 8, 0)`. Each point's velocity
/// is zero, so friction has nothing to do; a twist row about the normal alone read 1 rad/s there and the spread
/// pushed the points ∓4 N s, adding 0.51 J.
#[test]
fn a_sticking_patch_with_no_slip_is_left_alone() {
    let anchors = [DVec3::new(-0.25 + 1.0 / 64.0, 0.125, 0.0), DVec3::new(-0.25 - 1.0 / 64.0, -0.125, 0.0)];
    let mut points = [Point::default(); MAX_POINTS];
    for (q, &r) in points.iter_mut().zip(&anchors) {
        q.rb = WVec::new([r; LANES]);
        q.ra = WVec::new([DVec3::new(0.0, r.y, r.z); LANES]);
        q.lambda[0] = Wide::splat(8.0);
    }
    let inv_inertia = [WSym::ZERO, WSym::new([DMat3::IDENTITY; LANES])];
    let (v, w) = (DVec3::new(0.0, 0.0, -2.0), DVec3::new(1.0, 8.0, 0.0));
    for r in anchors {
        assert!((v + w.cross(r)).length() < 1e-15, "the fixture's point at {r} slips");
    }
    let mut e = Ends { u: WVec::new([v; LANES]), wa: WVec::ZERO, wb: WVec::new([w; LANES]), ims: Wide::splat(1.0) };
    let mut rows = Some(point_rows(&e, &points, &inv_inertia, 2));
    let on = Mask::from_flags([true; LANES]);
    let has: [Mask; MAX_POINTS] = core::array::from_fn(|i| if i < 2 { on } else { Mask::default() });
    let energy = |e: &Ends| {
        let (v, w) = (e.u.lanes()[0], e.wb.lanes()[0]);
        0.5 * v.length_squared() + 0.5 * w.length_squared()
    };
    let before = energy(&e);
    friction(&mut e, (&mut points, &mut rows), &has, anchors.len(), Wide::splat(0.6), Wide::ZERO, &inv_inertia);
    let pushed: Vec<[f64; 2]> =
        points.iter().take(anchors.len()).map(|q| [q.lambda[1].lane(0), q.lambda[2].lane(0)]).collect();
    let after = energy(&e);
    assert!(pushed.iter().flatten().all(|x| x.abs() < 1e-12), "pushed {pushed:?} N s");
    assert!(after <= before * (1.0 + 1e-15), "energy {before} J became {after} J");
}

/// The round 16 review's finding 7: old friction the spread cannot hold is not taken back as a push. The same body and
/// points as above, at rest, with old impulses +4 and −4 N s along the first friction direction, each within its own
/// disk (μ λ_n = 4.8 N s): their sum and their twist about the normal are zero, but standing 1/32 m apart along the
/// normal, they carry 1/8 N m s about the second friction direction. The sticking solve read only the force and the
/// twist, found nothing to do, and replaced both impulses by the spread's zero: the body left turning at −1/8 rad/s
/// with 1/128 J from rest. At rest it stays at rest, its energy zero.
#[test]
fn a_sticking_patch_keeps_old_friction_it_cannot_spread() {
    let anchors = [DVec3::new(-0.25 + 1.0 / 64.0, 0.125, 0.0), DVec3::new(-0.25 - 1.0 / 64.0, -0.125, 0.0)];
    let mut points = [Point::default(); MAX_POINTS];
    for ((q, &r), old) in points.iter_mut().zip(&anchors).zip([4.0, -4.0]) {
        q.rb = WVec::new([r; LANES]);
        q.ra = WVec::new([DVec3::new(0.0, r.y, r.z); LANES]);
        q.lambda = [Wide::splat(8.0), Wide::splat(old), Wide::ZERO];
    }
    let inv_inertia = [WSym::ZERO, WSym::new([DMat3::IDENTITY; LANES])];
    let mut e = Ends { u: WVec::ZERO, wa: WVec::ZERO, wb: WVec::ZERO, ims: Wide::splat(1.0) };
    let mut rows = Some(point_rows(&e, &points, &inv_inertia, 2));
    let on = Mask::from_flags([true; LANES]);
    let has: [Mask; MAX_POINTS] = core::array::from_fn(|i| if i < 2 { on } else { Mask::default() });
    friction(&mut e, (&mut points, &mut rows), &has, anchors.len(), Wide::splat(0.6), Wide::ZERO, &inv_inertia);
    let (v, w) = (e.u.lanes()[0], e.wb.lanes()[0]);
    let energy = 0.5 * v.length_squared() + 0.5 * w.length_squared();
    assert!(energy < 1e-24, "the body left at v = {v}, w = {w}, {energy} J");
}
