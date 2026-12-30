use kn_body::Pose;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};

use super::{FACE_FIRST, meet};

/// How far apart boxes of half extents `a` and `b`, `relative` to it, are along `n`.
fn gap((a, b): (DVec3, DVec3), relative: Pose, n: DVec3) -> f64 {
    let n_b = relative.rotation.conjugate() * n;
    relative.position.dot(n) - a.dot(n.abs()) - b.dot(n_b.abs())
}

/// Whether `p` is on the surface of a box of half extents `h`, to a nanometre.
fn on(h: DVec3, p: DVec3) -> bool {
    let over = p.abs() - h;
    over.max_element().abs() < 1e-9
}

/// Boxes thrown at one another every way: each point is on the surface of both, as far apart along the normal as it says and no farther than the reach, no direction parts the
/// two better than the normal by more than an edge has to, and what is left to the general search is one in ten at most.
#[test]
fn boxes_meet_on_their_surfaces_along_the_way_that_parts_them() {
    let mut seed = 5_u64;
    let mut draw = || {
        seed = seed.wrapping_mul(0x5851_F42D_4C95_7F2D).wrapping_add(0x1405_7B7E_F767_814F);
        f64::from(u32::try_from(seed >> 32).unwrap()) / f64::from(1_u32 << 31) - 1.0
    };
    let (mut met, mut left, mut points) = (0, 0, 0);
    for _ in 0..20_000 {
        let mut v3 = |by: f64| DVec3::new(draw(), draw(), draw()) * by;
        let (a, b) = (DVec3::splat(0.6) + v3(0.4), DVec3::splat(0.6) + v3(0.4));
        let relative = Pose::new(v3(2.0), DQuat::from_scaled_axis(v3(3.0)));
        let reach = 0.05;
        let sides = [DVec3::X, DVec3::Y, DVec3::Z];
        let crossed = sides.iter().flat_map(|&u| sides.map(|v| u.cross(relative.rotation * v).normalize()));
        let ways = sides.into_iter().chain(sides.map(|v| relative.rotation * v)).chain(crossed);
        let best = ways.map(|n| gap((a, b), relative, n).max(gap((a, b), relative, -n))).fold(f64::MIN, f64::max);
        if best > reach || best < -0.1 {
            continue;
        }
        let Some(m) = meet((&Shape::cuboid(a * 2.0), &Shape::cuboid(b * 2.0)), relative, reach) else {
            left += 1;
            continue;
        };
        met += 1;
        let along = gap((a, b), relative, m.normal);
        assert!((m.normal.length() - 1.0).abs() < 1e-12);
        assert!(along > best - FACE_FIRST * 1.001, "{along} apart along {}, {best} another way", m.normal);
        for p in m.points() {
            points += 1;
            let ((on_a, on_b), at) = (p.at, relative.transform_point(p.at.1));
            assert!(on(a, on_a) || on(b, on_b), "{on_a} {on_b}");
            assert!(((at - on_a) - m.normal * p.dist).length() < 1e-9, "{at} is not {} from {on_a}", p.dist);
            assert!(p.dist <= reach && p.dist > along - 1e-9);
        }
    }
    assert!(met > 1500 && left * 10 < met && points > met, "{met} met by {points} points, {left} left");
}

/// Equal boxes square on one another, turned any quarter, meet by their four corners, the far one second; and one turned over the other's corner by its eight.
#[test]
fn a_box_on_a_box_stands_on_all_its_corners() {
    let shape = Shape::cuboid(DVec3::new(1.0, 0.5, 1.0));
    for quarter in 0..4 {
        let turn = DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2 * f64::from(quarter));
        let m = meet((&shape, &shape), Pose::new(DVec3::Y * 0.4999, turn), 0.02).unwrap();
        let at: Vec<DVec3> = m.points().map(|p| p.at.0).collect();
        assert_eq!((m.normal, at.len()), (DVec3::Y, 4));
        assert!(at.iter().all(|p| (p.abs() - DVec3::new(0.5, 0.25, 0.5)).length() < 1e-9), "{at:?}");
        assert!((at[0] + at[1] - DVec3::Y * 0.5).length() < 1e-9);
    }
    let turn = DQuat::from_rotation_y(core::f64::consts::FRAC_PI_4);
    let m = meet((&shape, &shape), Pose::new(DVec3::Y * 0.4999, turn), 0.02).unwrap();
    assert_eq!(m.points().count(), 8);
}
