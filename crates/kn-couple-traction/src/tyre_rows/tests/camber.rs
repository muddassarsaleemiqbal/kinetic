//! Camber thrust (`tyres-tracks-rail.md` §4.2, "camber as slip"): a wheel leaning by `γ` and rolling straight pushes
//! toward the side its top leans to as if it slipped at `tan α_γ = k_γ sin γ` (Gillespie, *Fundamentals of Vehicle
//! Dynamics*, SAE, 1992, ch. 10; `kn_tyre::load::Camber`). The test sedan with every wheel's top leaning out by 2°
//! rolls straight, each pair's thrusts meeting across its rigid axle, and each carries the brush's force at the
//! camber's equivalent slip added to its own slip angle (the body's static pitch turns a leaning axle a little), at its
//! own load. A tyre with a pull of its own steers its car as its wheel's steer does.

use kn_math::DVec3;
use kn_tyre::brush::Slip;
use kn_tyre::load::{Alignment, Camber};
use kn_units::{Meters, Newtons, Pascals, Radians};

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

/// Front tyres with 0.15° of ply-steer, or of conicity, turn the sedan at 20 m/s as fast as front wheels steered by 0.15°
/// the same way do. Rolling backward the ply-steer pulls the other way and the conicity the same (`tyres.md` §2.5; Gillespie 1992,
/// ch. 10).
#[test]
fn a_tyres_own_pull_steers_the_car() {
    let road = Plane::slope(Radians::new(0.0));
    let pull = 0.15_f64.to_radians();
    let turns = |speed: f64, steer: f64, alignment: Alignment| {
        let mut car = build(Radians::new(0.0), speed, Layout { front: 0.6, steer, camber: 0.0 });
        for t in car.tyres.iter_mut().take(2) {
            t.set_alignment(alignment);
        }
        for _ in 0..steps(5.0) {
            car.step(&road);
        }
        car.world.velocity(car.body).unwrap().1.y
    };
    let none = Alignment::default();
    let ply = Alignment { ply_steer: Radians::new(pull), ..none };
    let cone = Alignment { conicity: Radians::new(pull), ..none };
    let (steered, by_ply, by_cone) = (turns(20.0, -pull, none), turns(20.0, 0.0, ply), turns(20.0, 0.0, cone));
    let (back_ply, back_cone) = (turns(-5.0, 0.0, ply), turns(-5.0, 0.0, cone));
    println!("turns at {steered:.5} steered, {by_ply:.5}, {by_cone:.5}; back {back_ply:.5}, {back_cone:.5} rad/s");
    assert!(steered < -0.005 && turns(20.0, 0.0, none).abs() < 1e-6);
    assert!((by_ply / steered - 1.0).abs() < 0.02 && by_ply == by_cone);
    assert!(back_ply * back_cone < 0.0 && (back_ply + back_cone).abs() < 0.02 * back_cone.abs());
}

/// A tyre that runs straight keeps a moment about its road's normal: 0.0011 of its load times its free radius, 1.4 N m on
/// the car tyre of US patent 5,944,082. Rolling backward it keeps its side, as the same tyre turned end for end would, and
/// pushing sideways with half its grip it keeps `1 / √(1 + 9 (1 − ∛½)²)` of it (`tyres.md` §2.5).
#[test]
fn a_tyre_keeps_a_moment_when_it_runs_straight() {
    let road = Plane::slope(Radians::new(0.0));
    let residual = 0.0011;
    let kept = |speed: f64| {
        let mut car = build(Radians::new(0.0), speed, Layout { front: 0.6, steer: 0.0, camber: 0.0 });
        for t in &mut car.tyres {
            t.set_alignment(Alignment { residual, ..Alignment::default() });
        }
        for _ in 0..steps(3.0) {
            car.step(&road);
        }
        let t = &car.tyres[0];
        assert!(t.force()[1].value().abs() < 0.01 * t.load().value(), "pushes {} N", t.force()[1].value());
        (t.turn_torque().value(), residual * t.load().value() * t.size().free.value())
    };
    for (got, hand) in [kept(20.0), kept(-5.0)] {
        eprintln!("keeps {got:.3} N m against {hand:.3}");
        assert!(hand > 1.0 && (got - hand).abs() < 0.02 * hand, "{got} against {hand}");
    }
    let of = |used| Alignment { residual, ..Alignment::default() }.moment(Newtons::new(4000.0), Meters::new(0.3), used);
    let half = 1.0 / libm::sqrt(1.0 + 9.0 * libm::pow(1.0 - libm::cbrt(0.5), 2.0));
    assert!((of(0.5).value() / of(0.0).value() - half).abs() < 1e-9);
}
