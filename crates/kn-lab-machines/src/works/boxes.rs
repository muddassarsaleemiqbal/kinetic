//! The gearboxes and the axles of bench 4 with their cases off ([`kn_shell::works::gears`]): the 7.5 t truck's five-speed, the 40 t truck's twelve, whose splitter
//! and whose range stand before and behind its main gears, the stalled axle, and the four-wheel drive's two with its transfer case between.

use kn_drivetrain::gearbox::Synchro;
use kn_geom::Shape;
use kn_math::{DQuat, DVec3};
use kn_shell::Placed;
use kn_shell::works::gears::GearTrain;
use kn_shell::works::{IRON, RUBBER, STEEL, Spin, Works};
use kn_stress::machines::artic::Artic;
use kn_stress::machines::offroad::Offroad;
use kn_stress::machines::truck::{GEARS, TruckRig};

use super::{BEHIND, LIES, Turns, drives, leg, motor};

/// The distance between a box's shafts, m, the truck's and the artic's.
const APART: [f64; 2] = [0.36, 0.33];
/// The truck's head pair, and the artic's splitter's two for a layshaft 1.3 times slower than its input at its high split.
const HEAD: [f64; 1] = [1.9];
const HIGH: f64 = 1.3;
/// How long each is behind its engine, with its shaft out, m.
const LONG: [f64; 2] = [1.85, 2.75];
/// An axle's ring gear, its pinion's shaft, m, and how many times the pinion turns for each of the ring's.
const RING: [f64; 2] = [0.38, 0.55];
const RATIO: f64 = 4.1;
/// The off-roader's wheels: their radius and width, how far ahead and behind its middle its axles are, and how far out they stand, m.
const WHEEL: [f64; 2] = [0.37, 0.2];
const BASE: f64 = 1.35;
const TRACK: f64 = 0.72;

fn at(x: f64) -> Placed {
    Placed::at(DVec3::new(x, LIES, BEHIND))
}

/// The mean of two shafts: what a differential's cage does.
fn mean(a: Spin, b: Spin) -> Spin {
    Spin { angle: 0.5 * (a.angle + b.angle), rate: 0.5 * (a.rate + b.rate) }
}

/// A shaft from `x` on that ends in a flange, on its leg.
fn out_of(out: &mut Works, x: f64, spin: Spin) {
    out.shaft((0.3, 0.035), STEEL, &at(x + 0.15), spin);
    out.shaft((0.04, 0.11), STEEL, &at(x + 0.31), spin);
    leg(out, x + 0.2);
}

/// The truck's engine, its clutch and its box.
pub(super) fn truck(out: &mut Works, t: &TruckRig, turns: &Turns) {
    let [apart, _] = APART;
    let x = drives(out, t.engine(), turns, (&[1], LONG[0]));
    let chosen = match t.reading().gear {
        Synchro::Engaged(gear) => Some(gear),
        Synchro::Neutral | Synchro::Syncing(_) => None,
    };
    let train = GearTrain { ratios: &GEARS, heads: &HEAD, head: 0, apart, chosen, turns: [turns.of(1), turns.of(2)] };
    let long = out.gearbox(&at(x - 0.02), &train);
    out_of(out, x + long, turns.of(2));
}

/// The artic's engine, its clutch and its box: splitter, main gears and range.
pub(super) fn artic(out: &mut Works, a: &Artic, turns: &Turns) {
    let [_, apart] = APART;
    let x = drives(out, a.engine(), turns, (&[1], LONG[1]));
    let (spec, [split, range], chosen) = a.gearbox();
    let low = spec.range.get(range).copied().unwrap_or(1.0);
    let (output, main) = (turns.of(2), turns.of(2).geared(low));
    let heads = spec.split.map(|s| s * HIGH);
    let [first, _] = spec.split;
    let ratios: Vec<f64> = spec.main.iter().map(|m| m * first).collect();
    let train = GearTrain { ratios: &ratios, heads: &heads, head: split, apart, chosen, turns: [turns.of(1), main] };
    let long = out.gearbox(&at(x - 0.02), &train);
    // The range's ring stands in low and goes round with the rest in high.
    let [_, slow] = spec.range;
    let (ring, wide) = (0.28, 0.1);
    let x = x + long + 0.02;
    out.shaft((0.16, 0.03), STEEL, &at(x + 0.02), main);
    let turned = at(x + 0.14).turned(DQuat::from_rotation_y(core::f64::consts::PI));
    let back = |s: Spin| s.geared(-1.0);
    out.planetary(&turned, [ring, wide], [back(main), back(output)], slow);
    out_of(out, x + 0.22, output);
}

/// The stalled axle: its two wheels on their half-shafts and its differential between them, its pinion's shaft out behind.
pub(super) fn split(out: &mut Works, turns: &Turns) {
    let (left, right) = (turns.of(0), turns.of(1));
    let middle = DVec3::new(0.0, 0.62, BEHIND + 0.5);
    // Rolling forward is away from the eye: their tops go back into the picture.
    let back = |s: Spin| s.geared(-1.0);
    let sides = [back(left), back(right)];
    out.differential(&Placed::at(middle), back(mean(left, right)), sides, (RING, RATIO));
    for (spin, side) in sides.into_iter().zip([-1.0, 1.0]) {
        out.shaft((0.95, 0.035), STEEL, &Placed::at(middle + DVec3::X * (side * 0.56)), spin);
        let hub = Placed::at(middle + DVec3::X * (side * 1.12));
        out.shaft((0.24, 0.5), RUBBER, &hub, spin);
        out.shaft((0.27, 0.28), IRON, &hub, spin);
    }
}

/// The four-wheel drive from its side: its engine over its two axles, each with its differential, and a shaft to each from the transfer case.
pub(super) fn offroad(out: &mut Works, o: &Offroad, turns: &Turns) {
    motor(out, o.engine(), turns, &[]);
    let [radius, wide] = WHEEL;
    let middle = DVec3::new(0.0, radius, BEHIND + 1.45);
    let across = DQuat::from_rotation_y(core::f64::consts::FRAC_PI_2);
    let ends = [(-BASE, [1, 2]), (BASE, [3, 4])];
    for (x, wheels) in ends {
        let sides = wheels.map(|k| turns.of(k));
        let hub = middle + DVec3::X * x;
        // The pinion's shaft runs along the axle's own `−z`: towards the middle of the car from either end, which is headed to the left.
        let ahead = x < 0.0;
        let turn = if ahead { across * DQuat::from_rotation_y(core::f64::consts::PI) } else { across };
        let way = if ahead { 1.0 } else { -1.0 };
        let on = Placed::at(hub).turned(turn);
        let sides = sides.map(|s| s.geared(way));
        let sides = if ahead { [sides[1], sides[0]] } else { sides };
        let cage = mean(sides[0], sides[1]);
        out.differential(&on, cage, sides, ([0.17, BASE - 0.45], RATIO));
        for (spin, side) in sides.into_iter().zip([-1.0, 1.0]) {
            let place = |by: f64| Placed::at(on.position + on.rotation * DVec3::X * (side * by)).turned(on.rotation);
            out.shaft((TRACK - 0.05, 0.025), STEEL, &place(0.5 * TRACK + 0.03), spin);
            out.shaft((wide, radius), RUBBER, &place(TRACK), spin);
            out.shaft((1.1 * wide, 0.55 * radius), STEEL, &place(TRACK), spin);
        }
    }
    // The case's own.
    out.put(Shape::cuboid(DVec3::new(0.6, 0.26, 0.3)), IRON, Placed::at(middle));
}
