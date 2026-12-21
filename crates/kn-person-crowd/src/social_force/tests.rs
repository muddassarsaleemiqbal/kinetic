//! The social force's push against its closed form, and two walkers passing.

use kn_math::{DVec3, det};

use super::{Params, drive, repulsion};

const P: Params = Params::HELBING_MOLNAR;

/// A standing walker 0.5 m away pushes with `V⁰/σ e^(−0.5/σ)` straight away (the ellipse is a circle); behind
/// the one pushed the push is halved; past 1.5 m there is none.
#[test]
fn standing_push() {
    let f = repulsion(DVec3::new(0.5, 0.0, 0.0), DVec3::ZERO, DVec3::NEG_X, &P);
    let expect = 2.1 / 0.3 * det::exp(-0.5 / 0.3);
    assert!((f - DVec3::new(expect, 0.0, 0.0)).length() < 1e-12, "{f}");
    let behind = repulsion(DVec3::new(0.5, 0.0, 0.0), DVec3::ZERO, DVec3::X, &P);
    assert!((behind.x - 0.5 * expect).abs() < 1e-12);
    assert_eq!(repulsion(DVec3::new(1.6, 0.0, 0.0), DVec3::ZERO, DVec3::X, &P), DVec3::ZERO);
    assert_eq!(drive(DVec3::X, DVec3::ZERO, &P), DVec3::new(2.0, 0.0, 0.0));
}

/// Two walkers head-on at 1.3 m/s, 0.1 m off each other's line, step around each other at 30 Hz: they never come
/// closer than 0.45 m and both end up walking on at nearly their speed.
#[test]
fn head_on_pass() {
    let mut p = [DVec3::new(-10.0, 0.0, 0.05), DVec3::new(10.0, 0.0, -0.05)];
    let mut v = [DVec3::new(1.3, 0.0, 0.0), DVec3::new(-1.3, 0.0, 0.0)];
    let goal = [DVec3::new(1.3, 0.0, 0.0), DVec3::new(-1.3, 0.0, 0.0)];
    let h = 1.0 / 30.0;
    let mut closest = f64::INFINITY;
    for _ in 0..600 {
        let a: Vec<DVec3> = (0..2)
            .map(|i| {
                let j = 1 - i;
                let facing = goal[i].normalize();
                drive(goal[i], v[i], &P) + repulsion(p[i] - p[j], v[j], facing, &P)
            })
            .collect();
        for i in 0..2 {
            v[i] += a[i] * h;
            p[i] += v[i] * h;
        }
        closest = closest.min((p[0] - p[1]).length());
    }
    eprintln!("closest {closest:.3} m");
    assert!(closest > 0.45, "{closest}");
    assert!((v[0].length() - 1.3).abs() < 0.05 && p[0].x > 5.0 && p[1].x < -5.0);
}
