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
        q.mass = Wide::splat(k(DVec3::X));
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

/// A 1 kg cube of 0.1 m closing at 0.1 m/s on a still plane, its four corners a little into it, the kept impulses on one
/// diagonal's corners twice the other's, their sum and its moments none the matter. Four soft rows under one rigid face:
/// each corner's load settles where `v + b + (i_s / m_s) k λ = 0`, all four the same by symmetry. The shift from the one
/// diagonal to the other moves no velocity, and only the rows' own compliance, a sixteenth, brings it back: the sweeps came
/// nearer by a tenth each, and after all 32 a twentieth of it was left (decisions §1358). The biased pass finds the answer
/// at once, and so with a corner across a gap, which is rigid: it closes no further than its gap.
#[test]
fn a_faces_corners_share_a_soft_load_at_once() {
    let h = 1.0 / 240.0;
    let inertia = 1.0 * 0.1 * 0.1 / 6.0;
    let mut c = Bundle::EMPTY;
    c.b = [0, STILL, STILL, STILL];
    c.count = [4, 0, 0, 0];
    c.friction = Wide::splat(0.6);
    c.inv_mass = [Wide::ZERO, Wide::splat(1.0)];
    c.inv_inertia = [WSym::ZERO, WSym::new([kn_math::DMat3::IDENTITY * (1.0 / inertia); LANES])];
    c.n = WVec::new([DVec3::X; LANES]);
    c.t = [WVec::new([DVec3::Y; LANES]), WVec::new([DVec3::Z; LANES])];
    let arms = [(1.0, 1.0), (1.0, -1.0), (-1.0, -1.0), (-1.0, 1.0)].map(|(y, z)| DVec3::new(-0.05, 0.05 * y, 0.05 * z));
    let k = 1.0 + 0.005 / inertia;
    let start = |c: &mut Bundle, loads: [f64; 4]| {
        for ((q, r), load) in c.points.iter_mut().zip(arms).zip(loads) {
            q.rb = WVec::new([r; LANES]);
            q.ra = q.rb;
            q.s0 = Wide::splat(-1e-5);
            q.mass = Wide::splat(1.0 / k);
            q.lambda[0] = Wide::new([load, 0.0, 0.0, 0.0]);
        }
        let body = BodyState::default();
        body.v.set(DVec3::new(-0.1, 0.0, 0.0));
        [body]
    };
    let soft = Soft::new(30.0, 10.0, h);
    let loads = |c: &Bundle| [0, 1, 2, 3].map(|p| c.points[p].lambda[0].lane(0));
    let state = start(&mut c, [0.02, 0.01, 0.02, 0.01]);
    c.solve(&state, (h, 1), true, soft);
    let got = loads(&c);
    // One row's condition, the four alike: the loads were 0.06 N s and are `4 λ`, the speed `−0.1 + 4 λ − 0.06`.
    let (give, push) = (soft.impulse_scale / soft.mass_scale, soft.bias_rate * -1e-5);
    let each = (0.16 - push) / (4.0 + give * k);
    assert!(got.iter().all(|l| (l - each).abs() < 1e-12), "{got:?} N s, by hand {each} each");
    let state = start(&mut c, [0.02, 0.01, 0.02, 0.01]);
    let gap = 1e-6;
    c.points[0].s0 = Wide::splat(gap);
    c.solve(&state, (h, 1), true, soft);
    let got = loads(&c);
    for ((r, load), p) in arms.into_iter().zip(got).zip(0..) {
        let v = (state[0].v.get() + state[0].w.get().cross(r)).x;
        let off = if p == 0 { v + gap / h } else { v + push + give * k * load };
        assert!(off.abs() < 1e-12 && load > 0.0, "corner {p}: {off} m/s off, {load} N s");
    }
}

/// The round 16 review's finding 6: a lane that reports itself settled has every row settled. A free body of unit
/// inverse mass and inertia on a fixed plane at two points, frictionless, arms `(−0.01, ±0.01, 0)` (normal first), a
/// micron apart (rigid), its impulses (0, 0.2) N s, moving at −0.05024 m/s along the normal and turning at 5 rad/s
/// about z: its points close at (0.1, 0) m/s past their gaps'. `K` is ((1.0001, 0.9999), (0.9999, 1.0001)): a sweep
/// updates the rows by +0.099990 and −0.099970 N s, which together move each point by at most 4e-5 m/s, under the
/// 1e-4 the pass settles to, and the pass stopped there with the first point still closing at 0.09996 m/s. Within
/// eight sweeps the lane settles, every point within the settling speed, and is not counted open (the round 17 review,
/// finding 9: "open or settled" also held for a pass that never settled).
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
        q.mass = Wide::splat(k(DVec3::X));
        q.lambda[0] = Wide::new([lambda, 0.0, 0.0, 0.0]);
    }
    let body = BodyState::default();
    body.v.set(DVec3::new(-0.05024, 0.0, 0.0));
    body.w.set(DVec3::new(0.0, 0.0, 5.0));
    let state = [body];
    let speeds = |s: &BodyState| arms.map(|r| (s.v.get() + s.w.get().cross(r)).x + gap / h);
    let start = speeds(&state[0]);
    assert!((start[0] + 0.1).abs() < 1e-12 && start[1].abs() < 1e-12, "the fixture: {start:?}");
    let open = c.solve(&state, (h, 8), false, Soft::new(30.0, 10.0, h));
    let end = speeds(&state[0]);
    let worst = end.iter().fold(0.0_f64, |w, &v| w.max(-v));
    assert!(open == 0 && worst <= 1e-4 + 1e-12, "{open} open, a point closing at {worst} m/s ({end:?})");
}

/// The round 16 review's finding 9: a point's effective mass is found from the row the pass applies. A free body of unit
/// mass, inverse inertia (1, 1, 200), touching a fixed plane (normal x) at an anchor 0.5 m behind its centre,
/// prepared at the step's first substep, then turned 0.20136 rad about z for the next and refreshed: the anchor now
/// stands 0.1 m off the normal's line, so the row's diagonal is `1 + 200 × 0.1² = 3`, where the first substep's
/// was 1. Kept at 1, the sweep's first update took 1 N s, the point parted at 2 m/s, the next took it all back, and
/// the pass ended at 1 N s or at none by whether its sweep cap was odd or even. Closing at 1 m/s past its gap, the
/// point takes `1/3` N s whatever the cap.
#[test]
fn a_refreshed_anchor_has_its_own_effective_mass() {
    use super::super::bundle::{Head, Lanes};
    use super::super::state::BodyMass;
    let h = 1.0 / 240.0;
    let turn = 0.2_f64.asin();
    let gap = 1e-9;
    let point = kn_contact::ContactPoint {
        normal: DVec3::X,
        local_b: DVec3::new(-0.5, 0.0, 0.0),
        local_a: DVec3::new(-0.5 * turn.cos() - gap, -0.1, 0.0),
        ..Default::default()
    };
    let points = [point];
    let run = |cap: usize| {
        let inertia = DVec3::new(1.0, 1.0, 1.0 / 200.0);
        let tree = kn_articulation::Tree::single(0, kn_body::Pose::IDENTITY, 1.0, inertia, DVec3::ZERO, DVec3::ZERO);
        let m = BodyMass::of(&tree);
        let state = BodyState::default();
        m.integrate(&state, DVec3::ZERO, h, true);
        let mut c = Bundle::EMPTY;
        let mut lanes = Lanes::default();
        let head = Head { a: STILL, b: 0, bodies: [STILL; 2], count: 1, n: DVec3::X, ..Head::default() };
        c.set_heads(&mut lanes, [Some(&head), None, None, None]);
        let mass = [m];
        c.prepare(&lanes, (&mass, &[]), &points, (h, Soft::new(30.0, 10.0, h)));
        // The next substep: the body turned, its start there.
        let [m] = &mass;
        state.dth.set(DVec3::Z * turn);
        m.integrate(&state, DVec3::ZERO, h, true);
        state.dth.set(DVec3::ZERO);
        c.refresh(&lanes, (&mass, &[]), &points, (h, Soft::new(30.0, 10.0, h)));
        let k = c.points[0].mass.lane(0);
        let s = c.points[0].s0.lane(0);
        state.v.set(DVec3::new(-1.0 - s / h, 0.0, 0.0));
        c.solve(&[state], (h, cap), false, Soft::new(30.0, 10.0, h));
        (k, c.points[0].lambda[0].lane(0))
    };
    for cap in [31, 32] {
        let (k, lambda) = run(cap);
        assert!((k - 1.0 / 3.0).abs() < 1e-9, "cap {cap}: the refreshed row's mass {k} kg, not 1/3");
        assert!((lambda - 1.0 / 3.0).abs() < 1e-6, "cap {cap}: the point took {lambda} N s, not 1/3");
    }
}

/// The biased pass on a cube resting by a face on a fixed plane, pushed down, tilted and dragged within its friction, comes
/// out at the pass's own answer (decisions §1351): every corner's soft row holds, `m_s (v + b) + i_s k λ = 0`, no corner
/// slips, and the pass run again changes nothing.
#[test]
fn the_biased_pass_answers_a_sticking_face_at_once() {
    let h = 1.0 / 240.0;
    let soft = Soft::new(30.0, 10.0, h);
    let overlap = -1e-5;
    let mut c = Bundle::EMPTY;
    c.b = [0, STILL, STILL, STILL];
    c.count = [4, 0, 0, 0];
    c.friction = Wide::splat(0.8);
    c.inv_mass = [Wide::ZERO, Wide::splat(1.0)];
    let inertia = kn_math::DMat3::from_diagonal(DVec3::splat(6.0));
    c.inv_inertia = [WSym::ZERO, WSym::new([inertia; LANES])];
    c.n = WVec::new([DVec3::X; LANES]);
    c.t = [WVec::new([DVec3::Y; LANES]), WVec::new([DVec3::Z; LANES])];
    let arms = [(0.5, 0.5), (0.5, -0.5), (-0.5, 0.5), (-0.5, -0.5)].map(|(y, z)| DVec3::new(-0.5, y, z));
    // `1 / (m⁻¹ + 6 |r × n|²)`.
    let mass = 1.0 / (1.0 + 6.0 * 0.5);
    let drift = DVec3::new(-1e-6, 2e-6, 1e-6);
    for (q, r) in c.points.iter_mut().zip(arms) {
        q.rb = WVec::new([r; LANES]);
        q.ra = q.rb;
        q.s0 = Wide::splat(overlap);
        q.mass = Wide::splat(mass);
        q.drift = [drift.x, drift.y, drift.z].map(Wide::splat);
        q.lambda = [0.05, 0.001, -0.002].map(|l| Wide::new([l, 0.0, 0.0, 0.0]));
    }
    let body = BodyState::default();
    body.v.set(DVec3::new(-0.06, 0.02, -0.01));
    body.w.set(DVec3::new(0.01, 0.03, -0.02));
    let state = [body];
    assert_eq!(c.solve(&state, (h, 32), true, soft), 0);
    let (v, w) = (state[0].v.get(), state[0].w.get());
    for (k, r) in arms.into_iter().enumerate() {
        let moves = v + w.cross(r) + drift / h;
        let push = c.points[k].lambda[0].lane(0);
        let row = soft.mass_scale * (moves.x + soft.bias_rate * overlap) + soft.impulse_scale * push / mass;
        assert!(push > 0.0 && row.abs() < 1e-9, "corner {k}: {push} N s leaves its row at {row:e} m/s");
        assert!(moves.y.abs() < 1e-9 && moves.z.abs() < 1e-9, "corner {k} slips at {moves:?}");
    }
    c.solve(&state, (h, 32), true, soft);
    let more = (state[0].v.get() - v).length().max((state[0].w.get() - w).length());
    assert!(more < 1e-9, "the pass again changed {more:e} m/s");
}
