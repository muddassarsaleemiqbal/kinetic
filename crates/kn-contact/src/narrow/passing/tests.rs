use kn_body::Pose;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_units::Meters;
use parry3d_f64::math::Pose as PPose;
use parry3d_f64::query::{DefaultQueryDispatcher, QueryDispatcher};

use super::super::MARGIN;
use super::{Need, passes};
use crate::Now;

/// Numbers in [−1, 1) from a multiplicative congruential generator.
struct Draw(u64);

impl Draw {
    fn next(&mut self) -> f64 {
        self.0 = self.0.wrapping_mul(0x5851_F42D_4C95_7F2D).wrapping_add(0x1405_7B7E_F767_814F);
        f64::from(u32::try_from(self.0 >> 32).unwrap()) / f64::from(1_u32 << 31) - 1.0
    }

    fn vector(&mut self) -> DVec3 {
        DVec3::new(self.next(), self.next(), self.next())
    }

    fn turn(&mut self) -> DQuat {
        DQuat::from_xyzw(self.next(), self.next(), self.next(), self.next() + 1e-3).normalize()
    }
}

fn shape(draw: &mut Draw) -> Shape {
    let size = |draw: &mut Draw| Meters::new(0.55 + 0.45 * draw.next());
    match (draw.next() * 2.0 + 2.0).floor() {
        0.0 => Shape::Capsule { half_length: size(draw), radius: size(draw) },
        1.0 => Shape::Cylinder { half_length: size(draw), radius: size(draw) },
        _ => Shape::cuboid(DVec3::splat(0.55) + draw.vector() * 0.45),
    }
}

fn distance((sa, sb): (&Shape, &Shape), (pa, pb): (Pose, Pose)) -> f64 {
    let relative = pa.inverse().compose(&pb);
    let pos12 = PPose::from_parts(relative.position, relative.rotation);
    let (a, b) = (kn_geom::collider(sa), kn_geom::collider(sb));
    DefaultQueryDispatcher.distance(&pos12, a.as_ref(), b.as_ref()).unwrap().distance
}

/// Two bodies that pass by the test stay farther apart than the margin all through the search's time, whether they go straight on as they spin or round the axes of their
/// screws; and it tells most of those that do.
#[test]
fn a_pair_that_passes_never_comes_within_the_margin() {
    let dt = 1.0 / 60.0;
    let mut draw = Draw(7);
    let (mut told, mut stay) = (0, 0);
    for _ in 0..4000 {
        let shapes = (shape(&mut draw), shape(&mut draw));
        let body = |draw: &mut Draw, shape: &Shape, at: DVec3| Now {
            pose: Some(Pose::new(at, draw.turn())),
            v: draw.vector() * 40.0,
            w: draw.vector() * 12.0,
            reach: shape.local_half_extents().length(),
            ..Now::default()
        };
        let a = body(&mut draw, &shapes.0, DVec3::ZERO);
        let at = draw.vector() * 3.0;
        let b = body(&mut draw, &shapes.1, at);
        let (pa, pb) = (a.pose.unwrap(), b.pose.unwrap());
        let halves = (shapes.0.local_half_extents(), shapes.1.local_half_extents());
        let passed = passes(halves, pa.inverse().compose(&pb), &Need::nearing((&a, pa), &b, dt));
        // Along both paths, each its own way.
        let screw = |n: &Now, p: Pose, t: f64| {
            let turn = DQuat::from_scaled_axis(n.w * t);
            let axis = p.position + n.w.cross(n.v) / n.w.length_squared();
            let along = n.w * (n.w.dot(n.v) / n.w.length_squared());
            Pose::new(axis + turn * (p.position - axis) + along * t, turn * p.rotation)
        };
        let free =
            |n: &Now, p: Pose, t: f64| Pose::new(p.position + n.v * t, DQuat::from_scaled_axis(n.w * t) * p.rotation);
        let mut nearest = f64::INFINITY;
        for k in 0..=20 {
            let t = dt * f64::from(k) / 20.0;
            nearest = nearest.min(distance((&shapes.0, &shapes.1), (screw(&a, pa, t), screw(&b, pb, t))));
            nearest = nearest.min(distance((&shapes.0, &shapes.1), (free(&a, pa, t), free(&b, pb, t))));
        }
        assert!(!passed || nearest > MARGIN - 1e-9, "{shapes:?} pass, and come {nearest} near");
        stay += u32::from(nearest > MARGIN);
        told += u32::from(passed);
    }
    assert!(stay > 1500 && f64::from(told) > 0.5 * f64::from(stay), "{told} told of the {stay} that never come near");
}

/// Of two at rest it says so only where they are apart by the reach, and of two boxes face to face or edge across edge, wherever they are.
#[test]
fn two_boxes_pass_by_just_the_reach() {
    let half = DVec3::new(0.5, 0.3, 0.2);
    let face = |gap: f64| Pose::new(DVec3::new(0.0, 0.6 + gap, 0.1), DQuat::IDENTITY);
    // One stood on its long edge across the other's, each 45° over.
    let edge = |gap: f64| {
        let over = core::f64::consts::FRAC_1_SQRT_2;
        let lean = DQuat::from_rotation_x(core::f64::consts::FRAC_PI_4);
        let up = lean.conjugate() * DVec3::Y;
        let turn = lean.conjugate() * DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2) * lean;
        Pose::new(up * (2.0 * (0.3 + 0.2) * over + gap), turn)
    };
    for at in [face, edge] {
        assert!(passes((half, half), at(0.0301), &Need::Any(0.03)));
        assert!(!passes((half, half), at(0.0299), &Need::Any(0.03)));
        assert!(!passes((half, half), at(-0.01), &Need::Any(0.03)));
    }
}
