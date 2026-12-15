//! A face's sweeps by hand: a cube resting flat (its weight shared by its four corners) and a cube on a slope (held
//! below `tan θ = μ`, sliding with `μ N` past it).

use kn_math::{DMat3, DQuat, DVec3};

use super::{Grip, Points, Setup};
use crate::body::Body;
use crate::pair::{PairContact, tangents};

const H: f64 = 1.0 / 240.0;
const G: f64 = 9.81;
const M: f64 = 12.0;
const SIDE: f64 = 0.3;

/// A free cube of side [`SIDE`] and mass [`M`] at `x`.
fn cube(x: DVec3) -> Body {
    Body {
        mass: M,
        inertia: DMat3::from_diagonal(DVec3::splat(M * SIDE * SIDE / 6.0)),
        x,
        q: DQuat::IDENTITY,
        v: DVec3::ZERO,
        w: DVec3::ZERO,
        prev_v: DVec3::ZERO,
        prev_w: DVec3::ZERO,
        fixed: false,
        group: 0,
        pieces: Vec::new(),
        bound_radius: SIDE,
        local_center: DVec3::ZERO,
        local_half: DVec3::splat(SIDE / 2.0),
        asleep: false,
        still: 0.0,
        merged_into: None,
        extra_mass: 0.0,
        extra_moment: DVec3::ZERO,
        extra_inertia: DMat3::ZERO,
        ext_force: DVec3::ZERO,
        ext_torque: DVec3::ZERO,
    }
}

/// The cube's face on a static surface with unit normal `n` (surface to cube) and friction `mu`, its four corners
/// touching; the cube moving at gravity's step `g h` from rest. Sweeps it `sweeps` times and returns the corners'
/// impulses (normal, `t1`, `t2`), the cube's velocity afterwards and the face's tangents.
fn rest(n: DVec3, mu: f64, sweeps: usize) -> (Vec<[f64; 3]>, DVec3, (DVec3, DVec3)) {
    let b = cube(n * (SIDE / 2.0));
    let (t1, t2) = tangents(n);
    let face: Vec<PairContact> = [(-1.0, -1.0), (1.0, -1.0), (1.0, 1.0), (-1.0, 1.0)]
        .iter()
        .map(|&(u, v)| {
            let p = t1 * (u * SIDE / 2.0) + t2 * (v * SIDE / 2.0);
            PairContact {
                body_a: usize::MAX,
                body_b: 0,
                point_a: p,
                point_b: p,
                normal: n,
                t1,
                t2,
                dist: 0.0,
                friction: mu,
                impulse: [0.0; 3],
            }
        })
        .collect();
    let inv_m = vec![(1.0 / M, b.world_inertia().inverse())];
    let bodies = [b];
    let setup = Setup { bodies: &bodies, inv_m: &inv_m, inv_h: 1.0 / H, fixed_slot: 1 };
    let (mut rows, mut shares, mut imp) = (Vec::new(), Vec::new(), Vec::new());
    let mut vel = vec![(DVec3::new(0.0, -G * H, 0.0), DVec3::ZERO), (DVec3::ZERO, DVec3::ZERO)];
    let mut points = Points { rows: &mut rows, shares: &mut shares, imp: &mut imp };
    let (grip, mut g) = Grip::new(&face, &setup, &mut points, &mut vel).expect("a face");
    for _ in 0..sweeps {
        grip.sweep(&rows, &shares, &mut imp, &mut g, &mut vel);
    }
    grip.spread_to(g, &mut imp, &shares);
    (imp, vel[0].0, (t1, t2))
}

/// A 12 kg cube resting flat, moving down at `g h` after gravity's step: the sweeps stop it, its four corners each
/// taking a quarter of its weight over the step (`m g h / 4` = 0.1226 N·s) and no friction.
#[test]
fn a_box_resting_on_a_box_takes_its_weight_on_four_equal_corners() {
    let (imp, v, _) = rest(DVec3::Y, 0.5, 50);
    let quarter = M * G * H / 4.0;
    for i in &imp {
        assert!((i[0] - quarter).abs() < 1e-9 * quarter, "{imp:?} against {quarter}");
        assert!(i[1].abs() < 1e-12 && i[2].abs() < 1e-12, "{imp:?}");
    }
    assert!(v.length() < 1e-12, "{v}");
}

/// On a slope of 20° with `μ = 0.5` (`tan 20° = 0.364 < μ`) the cube sticks: it stops, the face carries its weight's
/// step along the normal (`m g h cos θ`) and along the slope (`m g h sin θ`). At 30° with `μ = 0.5` (`tan 30° =
/// 0.577 > μ`) it slides: the friction is `μ N` and it keeps `g h (sin θ − μ cos θ)` = 0.00434 m/s down the slope.
#[test]
fn a_box_on_a_slope_sticks_below_mu_and_slides_above_it() {
    for (deg, sticks) in [(20.0_f64, true), (30.0, false)] {
        let th = deg.to_radians();
        let n = DVec3::new(-th.sin(), th.cos(), 0.0);
        let down = DVec3::new(-th.cos(), -th.sin(), 0.0);
        let (imp, v, (t1, t2)) = rest(n, 0.5, 200);
        let normal: f64 = imp.iter().map(|i| i[0]).sum();
        let friction = imp.iter().fold(DVec3::ZERO, |s, i| s + t1 * i[1] + t2 * i[2]);
        assert!((normal - M * G * H * th.cos()).abs() < 1e-9, "{deg}°: N {normal}");
        if sticks {
            assert!(v.length() < 1e-12, "{deg}°: {v}");
            assert!((friction.length() - M * G * H * th.sin()).abs() < 1e-9, "{deg}°: F {friction}");
        } else {
            assert!((friction.length() - 0.5 * normal).abs() < 1e-9 * normal, "{deg}°: F {friction}, N {normal}");
            let slide = G * H * (th.sin() - 0.5 * th.cos());
            assert!((v.dot(down) - slide).abs() < 1e-9 && v.dot(n).abs() < 1e-12, "{deg}°: {v} against {slide}");
        }
    }
}
