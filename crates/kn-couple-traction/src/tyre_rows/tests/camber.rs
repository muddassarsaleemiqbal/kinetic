//! Camber thrust (`tyres-tracks-rail.md` §4.2, "camber as slip"): a wheel leaning by `γ` and rolling straight pushes
//! toward the side its top leans to as if it slipped at `tan α_γ = k_γ sin γ` (Gillespie, *Fundamentals of Vehicle
//! Dynamics*, SAE, 1992, ch. 10; `kn_tyre::load::Camber`). The test sedan with every wheel's top leaning out by 2°
//! rolls straight, each pair's thrusts meeting across its rigid axle, and each carries the brush's force at the
//! camber's equivalent slip added to its own slip angle (the body's static pitch turns a leaning axle a little), at its
//! own load.

use kn_math::DVec3;
use kn_tyre::brush::Slip;
use kn_tyre::load::Camber;
use kn_units::{Meters, Pascals, Radians};

use super::car::{Layout, build};
use crate::Plane;

const STEP: f64 = 1.0 / 240.0;
const CAMBER: f64 = 2.0 * core::f64::consts::PI / 180.0;

#[expect(clippy::as_conversions, reason = "test arithmetic: a whole count of steps from seconds")]
fn steps(seconds: f64) -> u32 {
    libm::round(seconds / STEP) as u32
}

#[test]
fn a_wheel_leaning_out_by_two_degrees_rolls_straight_pushing_out_by_the_brush_at_its_camber_slip() {
    let road = Plane::slope(Radians::new(0.0));
    let mut car = build(Radians::new(0.0), 20.0, Layout { front: 0.6, steer: 0.0, camber: CAMBER });
    for _ in 0..steps(6.0) {
        car.step(&road);
    }
    let mut found = Vec::new();
    for t in &car.tyres {
        let pose = car.world.pose(t.wheel).unwrap();
        let axle = pose.rotation * DVec3::Z;
        // The top leans toward `+across` (the axle's line) by `−n · a` (`prepare::contact`).
        let lean = libm::asin(-axle.dot(DVec3::Y));
        let size = t.size();
        let fz = t.load();
        let brush = size.load.brush(fz, Pascals::new(size.placard.value()), Meters::new(0.05), 1.0);
        // The wheel's own slip angle: the body stands pitched 0.26° nose down (the front tyres and springs carry more),
        // which turns an axle leaning 2° about the heading by `θ sin γ`, 0.009°.
        let (velocity, _) = car.world.velocity(t.wheel).unwrap();
        let heading = DVec3::Y.cross(axle).normalize();
        let across = heading.cross(DVec3::Y);
        let slip =
            Camber::of(size.construction).slip(Radians::new(lean)) - velocity.dot(across) / velocity.dot(heading);
        let hand = brush.force(Slip { x: 0.0, y: slip }, fz, 1.0).force[1].value();
        let got = t.force()[1].value();
        println!("camber {:.3}°, load {:.0} N: thrust {got:.2} N, by hand {hand:.2} N", lean.to_degrees(), fz.value());
        found.push((lean, got, hand));
    }
    for (lean, got, hand) in found {
        assert!(lean.abs() > 0.0 && (lean.abs() - CAMBER).abs() < 0.1_f64.to_radians(), "lean {lean}");
        // Outward, as the top leans; to 0.2 %, which the hand's leaving out the rolling resistance's longitudinal slip
        // (0.06 %, combined in the brush) is well inside.
        assert!(got * lean > 0.0, "{got} pushes against the lean {lean}");
        assert!(hand.abs() > 50.0 && (got - hand).abs() <= 0.002 * hand.abs(), "{got} against {hand}");
    }
}
