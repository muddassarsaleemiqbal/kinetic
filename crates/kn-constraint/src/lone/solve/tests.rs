use kn_math::DVec3;

use super::super::STILL;
use super::super::bundle::Bundle;
use super::super::state::BodyState;
use super::super::wide::{LANES, WSym, WVec, Wide};
use crate::solve::Soft;

/// The round 15 review's two-row lane (finding 4): a free body of unit inverse mass and inertia closing on a fixed
/// plane at two points with lever arms 4 and −1 along the first friction direction and −0.1 along the normal, each a
/// micron apart (so each closes its gap, rigid), frictionless, their closing speeds past their gaps' (−3/2, −25/34)
/// m/s. `K` is ((17, −3), (−3, 2)), so both push: `λ = K⁻¹ (3/2, 25/34) = (0.2082, 0.68)` N s. Each sweep cuts the
/// error by 9/34, though the second's update is larger than the first's; a guard that undid a sweep whose update grew
/// stopped the lane there with 1.5 m/s of closing left, and counted it. The relaxing pass must reach the direct
/// solve within its default 32 sweeps.
#[test]
fn the_relaxing_pass_reaches_a_two_point_lanes_answer() {
    let h = 1.0 / 240.0;
    let gap = 1e-6;
    let w2 = 26.0 / 170.0;
    let u0 = -25.0 / 34.0 - w2 - gap / h;
    let mut c = Bundle::EMPTY;
    c.a = [STILL; LANES];
    c.b = [0, STILL, STILL, STILL];
    c.count = [2, 0, 0, 0];
    c.friction = Wide::ZERO;
    c.inv_mass = [Wide::ZERO, Wide::splat(1.0)];
    c.inv_inertia = [WSym::ZERO, WSym::new([kn_math::DMat3::IDENTITY; LANES])];
    c.n = WVec::new([DVec3::X; LANES]);
    c.t = [WVec::new([DVec3::Y; LANES]), WVec::new([DVec3::Z; LANES])];
    let arms = [DVec3::new(-0.1, 4.0, 0.0), DVec3::new(-0.1, -1.0, 0.0)];
    for (q, r) in c.points.iter_mut().zip(arms) {
        q.rb = WVec::new([r; LANES]);
        q.ra = q.rb;
        q.s0 = Wide::splat(gap);
        // `1 / (m⁻¹ + |r × e|²)` for each row's axis `e` (unit inertia).
        let k = |e: DVec3| 1.0 / (1.0 + r.cross(e).length_squared());
        q.mass = [Wide::splat(k(DVec3::X)), Wide::splat(k(DVec3::Y)), Wide::splat(k(DVec3::Z))];
    }
    let body = BodyState::default();
    body.v.set(DVec3::new(u0, 0.0, 0.0));
    body.w.set(DVec3::new(0.0, 0.0, w2));
    let state = [body];
    let speeds = |s: &BodyState| arms.map(|r| (s.v.get() + s.w.get().cross(r)).x + gap / h);
    let start = speeds(&state[0]);
    assert!((start[0] + 1.5).abs() < 1e-12 && (start[1] + 25.0 / 34.0).abs() < 1e-12, "the fixture: {start:?}");
    let soft = Soft::new(30.0, 10.0, h);
    let open = c.solve(&state, (h, 32), false, soft);
    let end = speeds(&state[0]);
    let pushes = [0, 1].map(|k| c.points[k].lambda[0].lane(0));
    let exact = [(2.0 * 1.5 + 3.0 * 25.0 / 34.0) / 25.0, (3.0 * 1.5 + 17.0 * 25.0 / 34.0) / 25.0];
    assert_eq!(open, 0, "left unsettled; closing at {end:?} m/s");
    for k in 0..2 {
        assert!(end[k].abs() < 1e-3, "point {k} still closing at {} m/s", end[k]);
        assert!((pushes[k] - exact[k]).abs() < 1e-3, "point {k} took {} N s, the direct solve {}", pushes[k], exact[k]);
    }
}

/// The round 16 review's finding 6: a lane that reports itself settled has every row settled. A free body of unit
/// inverse mass and inertia on a fixed plane at two points, frictionless, arms `(−0.01, ±0.01, 0)` (normal first), a
/// micron apart (rigid), its impulses (0, 0.2) N s, moving at −0.05024 m/s along the normal and turning at 5 rad/s
/// about z: its points close at (0.1, 0) m/s past their gaps'. `K` is ((1.0001, 0.9999), (0.9999, 1.0001)): a sweep
/// updates the rows by +0.099990 and −0.099970 N s, which together move each point by at most 4e-5 m/s, under the
/// 1e-4 the pass settles to, and the pass stopped there with the first point still closing at 0.09996 m/s. Either
/// every point is within the settling speed or the lane is counted open.
#[test]
fn a_lane_reported_settled_has_every_row_settled() {
    let h = 1.0 / 240.0;
    let gap = 1e-6;
    let mut c = Bundle::EMPTY;
    c.b = [0, STILL, STILL, STILL];
    c.count = [2, 0, 0, 0];
    c.friction = Wide::ZERO;
    c.inv_mass = [Wide::ZERO, Wide::splat(1.0)];
    c.inv_inertia = [WSym::ZERO, WSym::new([kn_math::DMat3::IDENTITY; LANES])];
    c.n = WVec::new([DVec3::X; LANES]);
    c.t = [WVec::new([DVec3::Y; LANES]), WVec::new([DVec3::Z; LANES])];
    let arms = [DVec3::new(-0.01, 0.01, 0.0), DVec3::new(-0.01, -0.01, 0.0)];
    for ((q, r), lambda) in c.points.iter_mut().zip(arms).zip([0.0, 0.2]) {
        q.rb = WVec::new([r; LANES]);
        q.ra = q.rb;
        q.s0 = Wide::splat(gap);
        let k = |e: DVec3| 1.0 / (1.0 + r.cross(e).length_squared());
        q.mass = [Wide::splat(k(DVec3::X)), Wide::splat(k(DVec3::Y)), Wide::splat(k(DVec3::Z))];
        q.lambda[0] = Wide::new([lambda, 0.0, 0.0, 0.0]);
    }
    let body = BodyState::default();
    body.v.set(DVec3::new(-0.05024, 0.0, 0.0));
    body.w.set(DVec3::new(0.0, 0.0, 5.0));
    let state = [body];
    let speeds = |s: &BodyState| arms.map(|r| (s.v.get() + s.w.get().cross(r)).x + gap / h);
    let start = speeds(&state[0]);
    assert!((start[0] + 0.1).abs() < 1e-12 && start[1].abs() < 1e-12, "the fixture: {start:?}");
    let open = c.solve(&state, (h, 32), false, Soft::new(30.0, 10.0, h));
    let end = speeds(&state[0]);
    let worst = end.iter().fold(0.0_f64, |w, &v| w.max(-v));
    assert!(open == 1 || worst <= 1e-4 + 1e-12, "reported settled with a point closing at {worst} m/s ({end:?})");
}
