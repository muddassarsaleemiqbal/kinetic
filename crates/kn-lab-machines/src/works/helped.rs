//! The power steering's works, seen from the front: the two wheels on their knuckles, the rack with its tie rods, the column with the driver's wheel, and the belt from the engine to the pump.

use core::f64::consts::FRAC_PI_2;

use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::Placed;
use kn_shell::works::{IRON, Pulley, RUBBER, STEEL, Spin, Works};
use kn_stress::machines::helped::Helped;

use super::{BEHIND, Turns};

/// The wheels: how far apart, m, their radius and their width.
const WHEELS: (f64, f64, f64) = (1.6, 0.37, 0.24);
/// The rack's height and how far before the row it lies, m, and its half length.
const RACK: (f64, f64, f64) = (0.45, 1.0, 0.36);
/// The driver's wheel: its middle and its radius, m.
const HANDS: (DVec3, f64) = (DVec3::new(-0.35, 1.35, 0.5), 0.2);
/// The engine's pulley and the pump's: their middles, m, and their radii.
const BELT: [((f64, f64), f64); 2] = [((0.45, 0.75), 0.092), ((0.85, 1.15), 0.08)];

/// Draws them.
pub(super) fn show(out: &mut Works, h: &Helped, turns: &Turns) {
    let r = h.reading();
    let (apart, radius, wide) = WHEELS;
    let (high, ahead, half) = RACK;
    let lies = BEHIND + ahead;
    // Its arms are 0.15 m behind the knuckles.
    let slides = 0.15 * r.wheels.0;
    let steer = DQuat::from_rotation_y(-r.wheels.0);
    for side in [-1.0, 1.0] {
        let hub = DVec3::new(0.5 * apart * side, radius, lies + 0.15);
        let axle = Placed::at(hub).turned(steer);
        out.shaft((wide, radius), RUBBER, &axle, turns.of(1));
        out.shaft((wide + 0.02, 0.6 * radius), STEEL, &axle, turns.of(1));
        let arm = hub + steer * DVec3::new(-0.18 * side, high - radius, -0.15);
        out.rope(&[DVec3::new(slides + half * side, high, lies), arm], 0.03);
        out.rope(&[arm, hub], 0.05);
    }
    // The rack slides through its housing, over the pinion.
    out.put(Shape::cuboid(DVec3::new(2.0 * half, 0.035, 0.035)), STEEL, Placed::at(DVec3::new(slides, high, lies)));
    out.put(Shape::cuboid(DVec3::new(0.4, 0.07, 0.03)), IRON, Placed::at(DVec3::new(0.1, high, lies - 0.05)));
    let pinion = DVec3::new(-0.2, high + 0.03, lies + 0.03);
    let (wheel, rim) = HANDS;
    let wheel = wheel + DVec3::Z * BEHIND;
    let along = wheel - pinion;
    // Its axis points at the driver: to the right, as the rack then slides, is the clock's way for them.
    let turned = Spin { angle: -r.hands.0, rate: -r.hands.1 };
    let column = DQuat::from_rotation_arc(DVec3::X, along.normalize_or(DVec3::Y));
    out.shaft((along.length(), 0.02), STEEL, &Placed::at(pinion + 0.5 * along).turned(column), turned);
    let hands = Placed::at(wheel).turned(column);
    for k in [0.0, 1.0, 2.0] {
        // Its three spokes, and its rim between them.
        let spin = Spin { angle: turned.angle + k * 2.094_4, rate: turned.rate };
        out.blade((0.0, rim, 0.03), RUBBER, &hands, spin);
    }
    let point = |k: u32| {
        let round = turned.angle + f64::from(k) / 24.0 * 4.0 * FRAC_PI_2;
        wheel + column * (DVec3::new(0.0, kn_math::det::cos(round), kn_math::det::sin(round)) * rim)
    };
    out.rope(&(0..=24).map(point).collect::<Vec<_>>(), 0.025);
    let pump = turns.of(0);
    let [(engine, big), (driven, small)] = BELT;
    let frame = Placed::at(DVec3::Z * BEHIND);
    let gone = |angle: f64| angle * small;
    out.belt(
        &[Pulley::new(engine, big), Pulley::new(driven, small)],
        &frame,
        (gone(pump.angle), gone(pump.rate)),
        0.03,
    );
    // The pump's body behind its pulley.
    let body = Placed::at(DVec3::new(driven.0, driven.1, BEHIND - 0.09)).turned(DQuat::from_rotation_y(FRAC_PI_2));
    out.shaft((0.12, 0.055), IRON, &body, Spin::default());
}
