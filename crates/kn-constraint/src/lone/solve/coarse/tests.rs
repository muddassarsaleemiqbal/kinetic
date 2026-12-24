use kn_math::DVec3;

use super::super::{AXES, Ends, Row};
use super::{Coarse, Yield};
use crate::lone::bundle::{MAX_POINTS, Point};
use crate::lone::wide::{LANES, Mask, WSym, WVec, Wide};
use crate::solve::Soft;

/// The kinetic energy of a free body of mass `m` and principal inertia `inertia` (along the contact frame's axes)
/// moving at `v` and `w` in that frame, J.
fn energy(m: f64, inertia: DVec3, v: DVec3, w: DVec3) -> f64 {
    0.5 * m * v.length_squared() + 0.5 * (inertia * w).dot(w)
}

/// A 0.14 kg box (5.2 × 4.2 × 5.2 cm) pressed into a still body at three corner points, two of them 6 µm apart, as a
/// fuzzed pile met them (#85, seed 301553): the box spinning at 50 rad/s and closing at 4 m/s. The coarse step in the
/// relaxing pass takes out approach and nothing else, so the box's kinetic energy may only fall. Two coincident points'
/// tilt is a mode that costs nearly nothing; solved exact and clamped at zero point by point, it put +37 N s on one
/// point and −37 on its twin, and the clamp kept the 37: the box left at 1 km/s.
#[test]
fn the_coarse_step_never_adds_energy_on_coincident_points() {
    let (m, half) = (0.139, DVec3::new(0.021, 0.026, 0.026));
    // Principal inertia about the frame's axes (the normal first): a box's `m (b² + c²) / 3` about each half-extent.
    let inertia = DVec3::new(
        m * (half.y * half.y + half.z * half.z) / 3.0,
        m * (half.x * half.x + half.z * half.z) / 3.0,
        m * (half.x * half.x + half.y * half.y) / 3.0,
    );
    let inv = kn_math::DMat3::from_diagonal(DVec3::ONE / inertia);
    let inv_inertia = [WSym::ZERO, WSym::new([inv; LANES])];
    let anchors = [
        DVec3::new(-0.021, -0.026_343, 0.022_621),
        DVec3::new(-0.021, -0.026_349, 0.022_621),
        DVec3::new(-0.021, -0.026_235, 0.015_721),
    ];
    let lambdas = [0.219, 0.219, 0.336];
    let mut points = [Point::default(); MAX_POINTS];
    for ((q, &r), &l) in points.iter_mut().zip(&anchors).zip(&lambdas) {
        q.rb = WVec::new([r; LANES]);
        q.ra = WVec::new([r + DVec3::X * 0.05; LANES]);
        q.s0 = Wide::splat(-0.004);
        q.lambda[0] = Wide::splat(l);
    }
    let (v, w) = (DVec3::new(-4.0, 0.5, 0.3), DVec3::new(5.0, 40.0, -30.0));
    let ims = Wide::splat(1.0 / m);
    let mut e = Ends { u: WVec::new([v; LANES]), wa: WVec::ZERO, wb: WVec::new([w; LANES]), ims };
    let normals: [Row; MAX_POINTS] = core::array::from_fn(|i| Row::new(&points[i], AXES[0], &inv_inertia));
    for (q, r) in points.iter_mut().zip(&normals).take(anchors.len()) {
        let k = ims + r.b.dot(&r.ib);
        q.mass = Wide::splat(1.0).over(k);
    }
    let on = Mask::from_flags([true; LANES]);
    let has: [Mask; MAX_POINTS] = core::array::from_fn(|i| if i < 3 { on } else { Mask::default() });
    let separations = points.map(|q| q.s0);
    let (one, zero) = (Wide::splat(1.0), Wide::ZERO);
    let yields = Yield::new(ims, &inv_inertia);
    let coarse = Coarse::new::<false>((&points, &normals), &has, anchors.len(), (yields, one, zero));
    let soft = Soft::new(30.0, 10.0, 1.0 / 240.0);
    let before = energy(m, inertia, v, w);
    coarse.apply(
        &mut e,
        (&mut points, &normals),
        (&has, &separations),
        anchors.len(),
        (1.0 / 240.0, false, zero, soft, zero),
    );
    let (v1, w1) = (e.u.lanes()[0], e.wb.lanes()[0]);
    let after = energy(m, inertia, v1, w1);
    let pushes: Vec<f64> = points.iter().take(anchors.len()).map(|q| q.lambda[0].lane(0)).collect();
    assert!(
        after <= before * (1.0 + 1e-12),
        "energy {before} J became {after} J (v {v1}, w {w1}; impulses {pushes:?})"
    );
}

/// The round 15 review's frictionless lane (finding 1): three points on a fixed plane at in-plane offsets (−1, 0),
/// (1, 0) and (0, 1), unit inverse mass, inverse inertias giving `K_ij = 1 + 2 y_i y_j + z_i z_j`, no impulse yet and
/// free normal speeds (0, 0, 6) m/s: every point already parts or rests, so the relaxing pass has nothing to push. The
/// coarse step's equality answer is (3, 3, −6); clipped at zero point by point it pushed (3, 3, 0), and the sweep after
/// left 4/3 J that a next coarse step put back each sweep, its change zero, reported settled.
#[test]
fn the_coarse_step_never_pushes_points_that_part() {
    let offsets = [(-1.0, 0.0), (1.0, 0.0), (0.0, 1.0)];
    let inv = kn_math::DMat3::from_diagonal(DVec3::new(1.0, 1.0, 2.0));
    let inv_inertia = [WSym::ZERO, WSym::new([inv; LANES])];
    let mut points = [Point::default(); MAX_POINTS];
    for (q, &(y, z)) in points.iter_mut().zip(&offsets) {
        q.rb = WVec::new([DVec3::new(0.0, y, z); LANES]);
        q.ra = q.rb;
    }
    let ims = Wide::splat(1.0);
    let normals: [Row; MAX_POINTS] = core::array::from_fn(|i| Row::new(&points[i], AXES[0], &inv_inertia));
    for (q, r) in points.iter_mut().zip(&normals).take(offsets.len()) {
        q.mass = Wide::splat(1.0).over(ims + r.b.dot(&r.ib));
    }
    let w = DVec3::new(0.0, 6.0, 0.0);
    let mut e = Ends { u: WVec::ZERO, wa: WVec::ZERO, wb: WVec::new([w; LANES]), ims };
    let speeds: Vec<f64> = normals.iter().take(3).map(|r| e.row_velocity(r).lane(0)).collect();
    assert_eq!(speeds, [0.0, 0.0, 6.0], "the fixture's normal speeds");
    let on = Mask::from_flags([true; LANES]);
    let has: [Mask; MAX_POINTS] = core::array::from_fn(|i| if i < 3 { on } else { Mask::default() });
    let separations = [Wide::ZERO; MAX_POINTS];
    let (one, zero) = (Wide::splat(1.0), Wide::ZERO);
    let yields = Yield::new(ims, &inv_inertia);
    let coarse = Coarse::new::<false>((&points, &normals), &has, offsets.len(), (yields, one, zero));
    let soft = Soft::new(30.0, 10.0, 1.0 / 240.0);
    coarse.apply(
        &mut e,
        (&mut points, &normals),
        (&has, &separations),
        offsets.len(),
        (1.0 / 240.0, false, zero, soft, zero),
    );
    let pushes: Vec<f64> = points.iter().take(3).map(|q| q.lambda[0].lane(0)).collect();
    assert!(pushes.iter().all(|&l| l == 0.0), "pushed {pushes:?} N s");
    assert_eq!(e.wb.lanes()[0], w, "the body's turn changed");
}

/// The round 16 review's finding 10: a nearly singular direction's curvature is read from the impulse it sums to, not
/// from `xᵀ (Cᵀ K C) x`, whose entries of about 1 cancel to 1e-16. A free body of unit mass and inertia on a fixed plane
/// at two points 21 nm apart along y (arms 1 and 1.000000021 m), loaded 10 N s each, no gaps, moving at 1e-8 m/s
/// along the normal and turning at 1e-8 rad/s about z. The computed curvature carried the slope's size and the step
/// moved ∓2.2 N s between the points, raising the energy from 1e-16 to 1.77e-16 J. The coarse step never raises it.
#[test]
fn the_coarse_step_reads_a_nearly_singular_curvature_from_its_impulse() {
    let inv_inertia = [WSym::ZERO, WSym::new([kn_math::DMat3::IDENTITY; LANES])];
    let anchors = [DVec3::new(0.0, 1.0, 0.0), DVec3::new(0.0, 1.000_000_021, 0.0)];
    let mut points = [Point::default(); MAX_POINTS];
    for (q, &r) in points.iter_mut().zip(&anchors) {
        q.rb = WVec::new([r; LANES]);
        q.ra = q.rb;
        q.lambda[0] = Wide::splat(10.0);
    }
    let (v, w) = (DVec3::new(1e-8, 0.0, 0.0), DVec3::new(0.0, 0.0, 1e-8));
    let ims = Wide::splat(1.0);
    let mut e = Ends { u: WVec::new([v; LANES]), wa: WVec::ZERO, wb: WVec::new([w; LANES]), ims };
    let normals: [Row; MAX_POINTS] = core::array::from_fn(|i| Row::new(&points[i], AXES[0], &inv_inertia));
    for (q, r) in points.iter_mut().zip(&normals).take(anchors.len()) {
        q.mass = Wide::splat(1.0).over(ims + r.b.dot(&r.ib));
    }
    let on = Mask::from_flags([true; LANES]);
    let has: [Mask; MAX_POINTS] = core::array::from_fn(|i| if i < 2 { on } else { Mask::default() });
    let separations = [Wide::ZERO; MAX_POINTS];
    let (one, zero) = (Wide::splat(1.0), Wide::ZERO);
    let yields = Yield::new(ims, &inv_inertia);
    let coarse = Coarse::new::<false>((&points, &normals), &has, anchors.len(), (yields, one, zero));
    let soft = Soft::new(30.0, 10.0, 1.0 / 240.0);
    let before = energy(1.0, DVec3::ONE, v, w);
    let args = (1.0 / 240.0, false, zero, soft, zero);
    coarse.apply(&mut e, (&mut points, &normals), (&has, &separations), anchors.len(), args);
    let (v1, w1) = (e.u.lanes()[0], e.wb.lanes()[0]);
    let after = energy(1.0, DVec3::ONE, v1, w1);
    let pushes: Vec<f64> = points.iter().take(2).map(|q| q.lambda[0].lane(0)).collect();
    assert!(after <= before * (1.0 + 1e-9), "energy {before} J became {after} J (impulses {pushes:?})");
}

/// The round 17 review, risk 6: the warp step's curvature is read from the impulse its direction sums to, as the coarse
/// step's is, not from `dᵀ K d` over `K`'s entries. A free body of unit mass and inertia on a fixed plane at four
/// points, two pairs 21 nm apart, its side's arms turned 1e-3 rad about the normal from the plane's (a kept manifold
/// after a twist), so the warp's direction, orthogonal to the plane side's modes, is not free on the body's: its true
/// curvature is small and not zero. Loaded 10 N s each, moving at 1e-8 m/s, one of each pair a micron off the plane
/// and its twin on it (targets no mode can fit). The warp does no positive work on the body: `½ ΔPᵀ M⁻¹ ΔP + Δλ · r
/// ≤ 0`, `r` the rows' velocities before it. It holds: the warp moves each gap point's 10 N s to its twin and stops
/// there, its line bounded by the first load to reach zero, whatever the curvature reads (−4.8e-3 J).
#[test]
fn the_warp_step_never_raises_the_energy_on_nearly_coincident_points() {
    let inv_inertia = [WSym::ZERO, WSym::new([kn_math::DMat3::IDENTITY; LANES])];
    let plane = [
        DVec3::new(0.0, 1.0, 0.0),
        DVec3::new(0.0, 1.000_000_021, 0.0),
        DVec3::new(0.0, -1.0, 0.7),
        DVec3::new(0.0, -1.000_000_021, 0.7),
    ];
    let twist = kn_math::DQuat::from_rotation_x(1e-3);
    let mut points = [Point::default(); MAX_POINTS];
    for (q, &r) in points.iter_mut().zip(&plane) {
        q.ra = WVec::new([r; LANES]);
        q.rb = WVec::new([twist * r; LANES]);
        q.lambda[0] = Wide::splat(10.0);
    }
    let (v, w) = (DVec3::new(1e-8, 0.0, 0.0), DVec3::new(0.0, 3e-9, 1e-8));
    let ims = Wide::splat(1.0);
    let mut e = Ends { u: WVec::new([v; LANES]), wa: WVec::ZERO, wb: WVec::new([w; LANES]), ims };
    let normals: [Row; MAX_POINTS] = core::array::from_fn(|i| Row::new(&points[i], AXES[0], &inv_inertia));
    for (q, r) in points.iter_mut().zip(&normals).take(plane.len()) {
        q.mass = Wide::splat(1.0).over(ims + r.b.dot(&r.ib));
    }
    let on = Mask::from_flags([true; LANES]);
    let has: [Mask; MAX_POINTS] = core::array::from_fn(|i| if i < 4 { on } else { Mask::default() });
    // The twins' targets differ: one of each pair a micron off the plane, the other on it, which no mode can fit.
    let mut separations = [Wide::ZERO; MAX_POINTS];
    separations[0] = Wide::splat(1e-6);
    separations[3] = Wide::splat(1e-6);
    let (one, zero) = (Wide::splat(1.0), Wide::ZERO);
    let yields = Yield::new(ims, &inv_inertia);
    let coarse = Coarse::new::<false>((&points, &normals), &has, plane.len(), (yields, one, zero));
    let soft = Soft::new(30.0, 10.0, 1.0 / 240.0);
    let r: Vec<f64> = normals
        .iter()
        .zip(&separations)
        .take(4)
        .map(|(n, &s)| (e.row_velocity(n) + super::super::speculative(s, 1.0 / 240.0, false, soft).0).lane(0))
        .collect();
    let before: Vec<f64> = points.iter().take(4).map(|q| q.lambda[0].lane(0)).collect();
    coarse.warp(&mut e, (&mut points, &normals), &separations, plane.len(), (1.0 / 240.0, soft));
    let after: Vec<f64> = points.iter().take(4).map(|q| q.lambda[0].lane(0)).collect();
    let (dv, dw) = (e.u.lanes()[0] - v, e.wb.lanes()[0] - w);
    let work = 0.5 * (dv.length_squared() + dw.length_squared())
        + after.iter().zip(&before).zip(&r).map(|((a, b), r)| (a - b) * r).sum::<f64>();
    assert!(work <= 1e-30, "the warp did {work:e} J of work (impulses {before:?} -> {after:?})");
}
