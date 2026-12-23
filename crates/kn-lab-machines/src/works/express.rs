//! Bench 2's express, drawn: the contact wire between its masts, lifted where the pantograph presses it, the
//! pantograph's two arms and its pan head, the arc when the head leaves the wire, and the carriage's wheels turning
//! under it. The masts run past at the train's own speed, so the scene shows what the solver is doing.

use core::f64::consts::FRAC_PI_2;

use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::works::{IRON, MARK, RUBBER, STEEL, Works};
use kn_shell::{Paint, Placed};
use kn_stress::machines::express::Express;

use super::{BEHIND, Turns};

/// How high the contact wire hangs over the rail, m, and how long a span of it is drawn.
const WIRE: f64 = 2.15;
const SPAN: f64 = 3.0;
/// How many times the wire's lift and the strips' wear are drawn: 22 mm of lift is not seen at this size.
const MAGNIFIED: f64 = 12.0;
/// The carriage: its length, its height and how high its roof lies, m.
const CAR: (f64, f64, f64) = (2.6, 0.62, 0.95);
/// The pantograph's arms: the lower one's length and the upper one's, m, and how thick they are drawn.
const ARMS: (f64, f64, f64) = (0.52, 0.58, 0.07);
/// The pan head: how wide it lies across the wire, m, and how thick.
const HEAD: (f64, f64) = (0.62, 0.09);
/// A wheel's radius, m, and where the pair stands along the carriage.
const WHEEL: f64 = 0.24;
const AXLES: f64 = 1.1;
/// The arc's colour, where the head leaves the wire.
const ARC: Paint = Paint { rgb: [255, 228, 150], metal: false };

/// Draws them.
pub(super) fn show(out: &mut Works, e: &Express, turns: &Turns) {
    let r = e.reading();
    let lift = MAGNIFIED * 1e-3 * r.lift.0;
    let down = MAGNIFIED * 1e-3 * (22.0 - r.strips.0).max(0.0);
    // The wire, in spans, each lifted where the pantograph stands under its middle.
    for k in -1..=1 {
        let x = f64::from(k) * SPAN;
        let high = WIRE + lift * (1.0 - (x.abs() / SPAN).min(1.0));
        out.put(Shape::cuboid(DVec3::new(SPAN, 0.035, 0.035)), STEEL, Placed::at(DVec3::new(x, high, BEHIND)));
    }
    // The masts, which run past at the train's speed so that the scene shows it moving.
    let gone = 1e3 * r.road.2;
    for k in 0..3 {
        let x = (gone + f64::from(k) * SPAN).rem_euclid(3.0 * SPAN) - 1.5 * SPAN;
        let mast = DVec3::new(-x, 0.5 * (WIRE + 0.4), BEHIND - 1.1);
        out.put(Shape::cuboid(DVec3::new(0.12, WIRE + 0.4, 0.12)), IRON, Placed::at(mast));
        let arm = DVec3::new(-x, WIRE + 0.3, BEHIND - 0.55);
        out.put(Shape::cuboid(DVec3::new(0.08, 0.07, 0.9)), IRON, Placed::at(arm));
        out.put(Shape::cuboid(DVec3::new(0.05, 0.3, 0.05)), IRON, Placed::at(DVec3::new(-x, WIRE + 0.15, BEHIND)));
    }
    // The carriage and its wheels.
    let roof = CAR.2 + 0.5 * CAR.1;
    out.put(Shape::cuboid(DVec3::new(CAR.0, CAR.1, 1.0)), RUBBER, Placed::at(DVec3::new(0.0, roof, BEHIND)));
    for side in [-AXLES, AXLES] {
        let at = DVec3::new(side, WHEEL, BEHIND);
        let faces = Placed::at(at).turned(DQuat::from_rotation_y(FRAC_PI_2));
        out.shaft((0.14, WHEEL), RUBBER, &faces, turns.of(0).geared(-1.0));
        out.shaft((0.16, 0.45 * WHEEL), MARK, &Placed { position: at + DVec3::Z * 0.02, ..faces }, turns.of(0));
    }
    pantograph(out, (roof + 0.5 * CAR.1, WIRE + lift - down), r.closed.1, r.power.1);
}

/// The pantograph standing on the carriage's roof at `roof`, reaching for the wire at `wire`: its two arms, which
/// scissor so the head rises straight, the pan head under the wire, and the arc where one burns. Its pieces keep
/// their own sizes whatever it does, so only their places move.
fn pantograph(out: &mut Works, (roof, wire): (f64, f64), on: bool, arc: f64) {
    let (lower, upper, thick) = ARMS;
    let reach = if on { (wire - roof).clamp(0.1, lower + upper - 0.02) } else { 0.3 };
    let lean = libm::acos((reach / (lower + upper)).clamp(-1.0, 1.0));
    let (sin, cos) = (libm::sin(lean), libm::cos(lean));
    let foot = DVec3::new(-0.2, roof, BEHIND);
    let knuckle = foot + DVec3::new(lower * sin, lower * cos, 0.0);
    let head = knuckle + DVec3::new(-upper * sin, upper * cos, 0.0);
    for (a, b, long) in [(foot, knuckle, lower), (knuckle, head, upper)] {
        let turn = DQuat::from_rotation_arc(DVec3::X, (b - a).normalize_or(DVec3::X));
        out.put(Shape::cuboid(DVec3::new(long, thick, thick)), STEEL, Placed::at(0.5 * (a + b)).turned(turn));
    }
    out.put(Shape::cuboid(DVec3::new(0.1, HEAD.1, HEAD.0)), IRON, Placed::at(head));
    // The arc stands between the head and the wire while one burns, and hides in the head while none does.
    let burns = on && arc > 0.1;
    let at = head + DVec3::Y * if burns { 0.07 } else { 0.0 };
    out.put(Shape::cuboid(DVec3::new(0.05, 0.05, 0.05)), ARC, Placed::at(at));
}
