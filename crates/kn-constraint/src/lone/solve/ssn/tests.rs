use kn_math::{DMat3, DVec3};

use super::*;
use crate::lone::STILL;
use crate::lone::bundle::Bundle;
use crate::lone::state::BodyState;
use crate::solve::Soft;

/// Builds a slender bar (`0.08 × 0.08 × 4.0 m`, mass 200 kg) hitting a static floor at `45°` with `mu = 0.6`:
/// strong off-diagonal normal–tangent coupling `K_{nt}`. Verifies SSN solves 1-point sliding in a single call to
/// `< 1e-4` complementarity error.
#[test]
fn solves_slender_bar_one_point_sliding_exactly() {
    let h = 1.0 / 240.0;
    let mut c = Bundle::EMPTY;
    c.a = [STILL; LANES];
    c.b = [0, STILL, STILL, STILL];
    c.count = [1, 0, 0, 0];
    c.friction = Wide::splat(0.6);
    let mass = 200.0_f64;
    let i_long = mass * (0.08 * 0.08 + 0.08 * 0.08) / 12.0;
    let i_trans = mass * (4.0 * 4.0 + 0.08 * 0.08) / 12.0;
    let inv_local = DMat3::from_diagonal(DVec3::new(1.0 / i_long, 1.0 / i_trans, 1.0 / i_trans));
    let rot = kn_math::DQuat::from_rotation_z(core::f64::consts::FRAC_PI_4);
    let r_mat = DMat3::from_quat(rot);
    let inv_world = r_mat * inv_local * r_mat.transpose();
    c.inv_mass = [Wide::ZERO, Wide::splat(1.0 / mass)];
    c.inv_inertia = [WSym::ZERO, WSym::new([inv_world; LANES])];
    c.n = WVec::new([DVec3::X; LANES]);
    c.t = [WVec::new([DVec3::Y; LANES]), WVec::new([DVec3::Z; LANES])];
    let arm = DVec3::new(-2.0 * core::f64::consts::FRAC_1_SQRT_2, 2.0 * core::f64::consts::FRAC_1_SQRT_2, 0.0);
    c.points[0].rb = WVec::new([arm; LANES]);
    c.points[0].ra = c.points[0].rb;
    let rn = arm.cross(DVec3::X);
    c.points[0].mass = Wide::splat(1.0 / (1.0 / mass + rn.dot(inv_world * rn)));

    let body = BodyState::default();
    body.v.set(DVec3::new(-3.0, 4.0, -1.5));
    body.w.set(DVec3::new(0.2, -0.5, 1.0));
    let state = [body];
    let open = c.solve(&state, (h, 12), false, Soft::new(30.0, 10.0, h));
    assert_eq!(open, 0, "slender 1-point sliding bar failed to settle in 12 sweeps");
    let n = c.points[0].lambda[0].lane(0);
    let t1 = c.points[0].lambda[1].lane(0);
    let t2 = c.points[0].lambda[2].lane(0);
    let vp = state[0].v.get() + state[0].w.get().cross(arm);
    assert!(n > 0.0 && vp.x.abs() < 1e-4, "normal unsatisfied: n={n}, vn={}", vp.x);
    let t_mag = t1.hypot(t2);
    let v_t = DVec3::new(0.0, vp.y, vp.z);
    assert!((t_mag - 0.6 * n).abs() < 1e-3 * n, "should be sliding on cone: |t|={t_mag}, mu*n={}", 0.6 * n);
    let dot = t1 * v_t.y + t2 * v_t.z;
    assert!(dot < -0.999 * t_mag * v_t.length(), "friction not anti-parallel to slip: dot={dot}");
}

/// Four-point rigid box face with mixed lifting, sticking, and sliding points: SSN resolves all 4 points cleanly.
#[test]
fn solves_four_point_mixed_sliding_patch() {
    let h = 1.0 / 240.0;
    let mut c = Bundle::EMPTY;
    c.a = [STILL; LANES];
    c.b = [0, STILL, STILL, STILL];
    c.count = [4, 0, 0, 0];
    c.friction = Wide::splat(0.5);
    c.inv_mass = [Wide::ZERO, Wide::splat(0.1)];
    c.inv_inertia = [WSym::ZERO, WSym::new([DMat3::from_diagonal(DVec3::new(0.5, 1.2, 0.8)); LANES])];
    c.n = WVec::new([DVec3::X; LANES]);
    c.t = [WVec::new([DVec3::Y; LANES]), WVec::new([DVec3::Z; LANES])];
    let arms = [
        DVec3::new(-0.5, 0.4, 0.3),
        DVec3::new(-0.5, -0.4, 0.3),
        DVec3::new(-0.5, -0.4, -0.3),
        DVec3::new(-0.5, 0.4, -0.3),
    ];
    let inv_i = DMat3::from_diagonal(DVec3::new(0.5, 1.2, 0.8));
    for (q, r) in c.points.iter_mut().zip(arms) {
        q.rb = WVec::new([r; LANES]);
        q.ra = q.rb;
        let rn = r.cross(DVec3::X);
        q.mass = Wide::splat(1.0 / (0.1 + rn.dot(inv_i * rn)));
    }
    let body = BodyState::default();
    body.v.set(DVec3::new(-1.0, 2.5, 0.8));
    body.w.set(DVec3::new(3.0, 1.5, -0.7));
    let state = [body];
    let open = c.solve(&state, (h, 12), false, Soft::new(30.0, 10.0, h));
    assert_eq!(open, 0, "4-point mixed sliding patch failed to settle in 12 sweeps");
    for (k, r) in arms.iter().enumerate() {
        let n = c.points[k].lambda[0].lane(0);
        let t1 = c.points[k].lambda[1].lane(0);
        let t2 = c.points[k].lambda[2].lane(0);
        let vp = state[0].v.get() + state[0].w.get().cross(*r);
        assert!(n >= 0.0, "negative normal at point {k}: {n}");
        assert!(vp.x >= -1e-4, "penetrating at point {k}: vn={}", vp.x);
        if n > 1e-9 {
            assert!(vp.x.abs() < 1e-4, "active normal residual at point {k}: vn={}", vp.x);
            assert!(t1.hypot(t2) <= 0.5 * n * (1.0 + 1e-9), "cone violated at point {k}");
        }
    }
}

/// The biased pass on the same face, pressed 1 mm in at two corners and over gaps at the others, with a drift that is no
/// rigid motion of it: one call, Newton in it, comes to what forty calls of four sweeps each come to, which stop short
/// of Newton, soft rows, gaps and drift and all.
#[test]
fn newton_in_the_biased_pass_is_where_its_sweeps_were_going() {
    let h = 1.0 / 240.0;
    let inv_i = DMat3::from_diagonal(DVec3::new(0.5, 1.2, 0.8));
    let mut c = Bundle::EMPTY;
    c.a = [STILL; LANES];
    c.b = [0, STILL, STILL, STILL];
    c.count = [4, 0, 0, 0];
    c.friction = Wide::splat(0.5);
    c.inv_mass = [Wide::ZERO, Wide::splat(0.1)];
    c.inv_inertia = [WSym::ZERO, WSym::new([inv_i; LANES])];
    c.n = WVec::new([DVec3::X; LANES]);
    c.t = [WVec::new([DVec3::Y; LANES]), WVec::new([DVec3::Z; LANES])];
    let corners = [(0.4, 0.3, -1e-3), (-0.4, 0.3, -1e-3), (-0.4, -0.3, 2e-3), (0.4, -0.3, 1e-3)];
    for (k, (q, (y, z, gap))) in (0_u8..).zip(c.points.iter_mut().zip(corners)) {
        let r = DVec3::new(-0.5, y, z);
        (q.ra, q.rb, q.s0) = (WVec::new([r; LANES]), WVec::new([r; LANES]), Wide::splat(gap));
        let rn = r.cross(DVec3::X);
        q.mass = Wide::splat(1.0 / (0.1 + rn.dot(inv_i * rn)));
        q.drift = [1e-5, 2e-5, -1e-5].map(|d| Wide::splat(d * f64::from(k)));
    }
    let run = |calls: usize, sweeps: usize| {
        let mut c = c;
        let body = BodyState::default();
        body.v.set(DVec3::new(-1.0, 2.5, 0.8));
        body.w.set(DVec3::new(3.0, 1.5, -0.7));
        let state = [body];
        for _ in 0..calls {
            let _ = c.solve(&state, (h, sweeps), true, Soft::new(30.0, 10.0, h));
        }
        (state[0].v.get(), state[0].w.get(), c.points.map(|q| q.lambda.map(|l| l.lane(0))))
    };
    let ((v, w, loads), (v4, w4, swept)) = (run(1, 5), run(400, 4));
    println!("{v} {w} {loads:?}\n{v4} {w4} {swept:?}");
    assert!((v - v4).length() < 1e-7 && (w - w4).length() < 1e-7, "{v} {w} against {v4} {w4}");
    assert!(loads.iter().any(|[n, ..]| *n > 0.0) && loads.iter().any(|[n, ..]| *n == 0.0), "{loads:?}");
}
