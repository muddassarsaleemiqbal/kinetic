//! The workshop motor's works: its rotor in its stator, the fan and the crank of the compressor on the same shaft, the two pistons in their
//! bores, and the tank under them with its gauge. All of it at the shaft's own angle, so that a piston is at its top when its torque ends.

use core::f64::consts::PI;

use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::works::{Crank, IRON, STEEL, Spin, Throw, VEIL, Works};
use kn_shell::{Paint, Placed};
use kn_stress::machines::workshop::Workshop;
use kn_units::Meters;

use super::BEHIND;

/// How much larger than life it is drawn.
const BIG: f64 = 3.4;
/// The pump's bore, stroke, rods and the way between its cylinders, m: two of 80 cm³.
const BORE: f64 = 0.047;
const STROKE: f64 = 0.046;
const ROD: f64 = 0.085;
const APART: f64 = 0.066;
/// The tank's length and radius, m: 24 L.
const TANK: (f64, f64) = (0.48, 0.126);
const PAINT: Paint = Paint { rgb: [164, 44, 38], metal: false };
const FACE: Paint = Paint { rgb: [232, 230, 220], metal: false };
/// The gauge's full scale, bar.
const FULL: f64 = 12.0;

/// Draws them.
pub(super) fn show(out: &mut Works, w: &Workshop) {
    let r = w.reading();
    let spin = Spin { angle: w.angle(), rate: r.rpm * PI / 30.0 };
    let (long, radius) = (BIG * TANK.0, BIG * TANK.1);
    let tank = DVec3::new(0.0, radius + 0.08, BEHIND);
    let shape = Shape::Cylinder { half_length: Meters::new(0.5 * long), radius: Meters::new(radius) };
    out.put(shape, PAINT, Placed::at(tank));
    for side in [-1.0, 1.0] {
        let foot = Shape::cuboid(DVec3::new(0.09, 0.2, 0.7 * radius));
        out.put(foot, IRON, Placed::at(DVec3::new(0.34 * long * side, 0.1, BEHIND)));
    }
    // The shaft over it, the motor at its left end and the pump at its right.
    let shaft = tank.y + radius + 0.34;
    let at = |x: f64| Placed::at(DVec3::new(x, shaft, BEHIND));
    out.electric(&at(-0.55), 1.0, spin);
    let pump = 0.42;
    let throw = |k: f64| Throw { along: BIG * APART * (k - 0.5), bank: 0.0, turn: PI * k, fires: 0.0 };
    let crank = Crank { bore: BIG * BORE, stroke: BIG * STROKE, rod: BIG * ROD, throws: vec![throw(0.0), throw(1.0)] };
    out.pistons(&crank, &at(pump), spin);
    // Its fan, which cools the head only while it turns.
    for k in 0..4 {
        let blade = Spin { angle: spin.angle + 0.5 * PI * f64::from(k), rate: spin.rate };
        out.blade((0.05, 0.3, 0.09), STEEL, &at(-0.02 + 0.008 * f64::from(k)), blade);
    }
    // The bed it all stands on, and the pipe from its head down to the tank.
    let bed = Shape::cuboid(DVec3::new(0.94 * long, 0.03, 0.5));
    out.put(bed, IRON, Placed::at(DVec3::new(0.0, tank.y + radius + 0.02, BEHIND)));
    let head = shaft + BIG * (ROD + 0.5 * STROKE + 0.9 * BORE);
    let pipe = |x: f64, y: f64| DVec3::new(x, y, BEHIND + 0.02);
    let end = 0.5 * long - 0.04;
    out.rope(&[pipe(pump + 0.2, head), pipe(end + 0.14, head), pipe(end + 0.14, tank.y), pipe(end, tank.y)], 0.02);
    // Its gauge on the tank's front, from seven o'clock to five.
    let front = DVec3::new(-0.3 * long, tank.y, BEHIND + radius + 0.02);
    let facing = DQuat::from_rotation_y(0.5 * PI);
    let dial = Shape::Cylinder { half_length: Meters::new(0.02), radius: Meters::new(0.16) };
    out.put(dial, FACE, Placed::at(front).turned(facing));
    let turn = DQuat::from_rotation_z(1.25 * PI - 1.5 * PI * (r.air.bar[0] / FULL).clamp(0.0, 1.0) - 0.5 * PI);
    let needle = Shape::cuboid(DVec3::new(0.014, 0.13, 0.008));
    out.put(needle, IRON, Placed::at(front + turn * DVec3::Y * 0.055 + DVec3::Z * 0.028).turned(turn));
    // The air that leaves its tap, and its pipe's when it unloads.
    let blows = r.air.tap && r.air.bar[0] > 0.05;
    let jet = Shape::cuboid(DVec3::new(if blows { 0.3 } else { 0.01 }, 0.03, 0.03));
    let from = -0.5 * long - if blows { 0.17 } else { 0.02 };
    out.put(jet, VEIL, Placed::at(DVec3::new(from, tank.y - 0.1, BEHIND)));
}
