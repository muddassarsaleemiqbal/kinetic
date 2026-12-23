//! Bench 2's horizon, drawn large over its aeroplane and turned to the eye: its wheel in its two gimbals, as the solver has its axis,
//! and beside it the face that the pilot sees. And its climb's speed dial, with its tube.

use core::f64::consts::{FRAC_PI_2, TAU};

use kn_math::{DQuat, DVec3, det};
use kn_physics::{Pose, Shape};
use kn_shell::works::{Bit, MARK, STEEL, Spin, Works};
use kn_shell::{Paint, Placed};
use kn_stress::air_water::{BlindFlight, Climb};
use kn_units::Radians;

/// How high over the aeroplane they stand, and how far to either side of its middle, m.
const STANDS: (f64, f64) = (3.4, 2.3);
/// The gimbals' and the wheel's radii, and the face's, m.
const RINGS: [f64; 2] = [1.35, 1.1];
const WHEEL: (f64, f64) = (0.8, 0.3);
const FACE: f64 = 1.45;
/// The face's sky and ground, and its little aeroplane's paint.
const SKY: Paint = Paint { rgb: [70, 140, 214], metal: false };
const GROUND: Paint = Paint { rgb: [120, 82, 46], metal: false };

/// A ring of radius `r` round `middle` through `a` and `b`, square to each other.
fn ring(works: &mut Works, middle: DVec3, (a, b): (DVec3, DVec3), r: f64) {
    let points: Vec<DVec3> = (0..=24_u32)
        .map(|k| {
            let round = TAU * f64::from(k) / 24.0;
            middle + (a * det::cos(round) + b * det::sin(round)) * r
        })
        .collect();
    works.rope(&points, 0.07);
}

/// The instrument's pieces, the lab's clock at `speed` of real time.
pub(crate) fn horizon(rig: &BlindFlight, speed: f64) -> Vec<Bit> {
    let mut works = Works::new(speed);
    let Some(pose) = rig.pose() else { return Vec::new() };
    let gyro = rig.horizon();
    // The way the aeroplane heads taken off, and its back turned to the eye.
    let to_eye = DQuat::from_rotation_y(FRAC_PI_2 + rig.reading().heading[0]);
    let (stands, axis) = (to_eye * pose.rotation, to_eye * gyro.axis());
    let middle = pose.position + DVec3::Y * STANDS.0;
    let at = middle + DVec3::X * STANDS.1;
    let ahead = stands * DVec3::X;
    let across = ahead.cross(axis).normalize_or(stands * DVec3::Z);
    ring(&mut works, at, (ahead, across), RINGS[0]);
    ring(&mut works, at, (axis, across), RINGS[1]);
    let pin = |works: &mut Works, from: DVec3, to: DVec3| works.rope(&[from, to], 0.05);
    pin(&mut works, at + ahead * RINGS[0], at + ahead * (RINGS[0] + 0.25));
    pin(&mut works, at - ahead * RINGS[0], at - ahead * (RINGS[0] + 0.25));
    pin(&mut works, at + across * RINGS[1], at + across * RINGS[0]);
    pin(&mut works, at - across * RINGS[1], at - across * RINGS[0]);
    let spin = Spin { angle: gyro.wheel.turned().value(), rate: gyro.wheel.speed().value() };
    let frame = Placed::of(&Pose::new(at, DQuat::from_rotation_arc(DVec3::X, axis)));
    works.shaft((2.0 * RINGS[1], 0.05), STEEL, &frame, spin);
    works.shaft((WHEEL.1, WHEEL.0), Paint { rgb: [196, 158, 74], metal: true }, &frame, spin);
    face(&mut works, middle - DVec3::X * STANDS.1, gyro.shows(pose.rotation));
    works.bits
}

/// What the pilot sees: the sky and the ground turned and slid behind an aeroplane that stands.
fn face(works: &mut Works, at: DVec3, [pitch, roll]: [Radians; 2]) {
    let lean = DQuat::from_rotation_z(roll.value());
    let slides = det::clamp(pitch.value() * 2.0, -0.8, 0.8);
    for (paint, side) in [(SKY, 1.0), (GROUND, -1.0)] {
        // From the horizon's line to the face's edge.
        let tall = FACE + side * slides;
        let half = Shape::cuboid(DVec3::new(2.0 * FACE, 1.0, 0.05));
        let mut placed = Placed::of(&Pose::new(at + lean * (DVec3::Y * (side * 0.5 * tall - slides)), lean));
        placed.scale.y = kn_shell::draw::f32_of(tall);
        works.put(half, paint, placed);
    }
    let wing = Shape::cuboid(DVec3::new(0.55, 0.06, 0.05));
    for x in [-0.6, 0.6] {
        works.put(wing, MARK, Placed::at(at + DVec3::new(x, 0.0, 0.08)));
    }
    works.put(Shape::cuboid(DVec3::new(0.1, 0.1, 0.05)), MARK, Placed::at(at + DVec3::Z * 0.08));
}

/// The most the speed dial shows, m/s, and the turn it shows it over, rad.
const DIAL: (f64, f64) = (80.0, 5.2);
/// Its back, the needle a sound tube would give, and ice.
const BACK: Paint = Paint { rgb: [24, 26, 30], metal: false };
const SOUND: Paint = Paint { rgb: [70, 190, 90], metal: false };
const ICE: Paint = Paint { rgb: [226, 240, 250], metal: false };

/// The climbing aeroplane's speed dial, its needle white and where a sound one would stand green, and beside it its tube with the ice it wears, large.
pub(crate) fn needle(rig: &Climb, speed: f64) -> Vec<Bit> {
    let mut works = Works::new(speed);
    let Some(pose) = rig.pose() else { return Vec::new() };
    let r = rig.reading();
    let middle = pose.position + DVec3::Y * STANDS.0;
    let at = middle - DVec3::X * STANDS.1;
    let disc = |r: f64| Shape::Cylinder { radius: kn_units::Meters::new(r), half_length: kn_units::Meters::new(0.02) };
    let square = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    works.put(disc(FACE), BACK, Placed::of(&Pose::new(at, square)));
    // Nothing stands at the top, and it goes round with the clock.
    let way = |v: f64| {
        let round = det::clamp(v / DIAL.0, 0.0, 1.0) * DIAL.1;
        DQuat::from_rotation_z(-round)
    };
    for n in 0..=8_u32 {
        let turn = way(10.0 * f64::from(n));
        works.put(
            Shape::cuboid(DVec3::new(0.05, 0.2, 0.03)),
            MARK,
            Placed::of(&Pose::new(at + turn * (DVec3::Y * 1.05) + DVec3::Z * 0.04, turn)),
        );
    }
    let [_, sound, shown] = r.speed;
    for (v, long, paint, out) in [(sound, 0.8, SOUND, 0.07), (shown, 0.95, STEEL, 0.11)] {
        let turn = way(v);
        works.put(
            Shape::cuboid(DVec3::new(0.07, long, 0.03)),
            paint,
            Placed::of(&Pose::new(at + turn * (DVec3::Y * (0.5 * long)) + DVec3::Z * out, turn)),
        );
    }
    let tube = middle + DVec3::X * STANDS.1;
    works.put(Shape::cuboid(DVec3::new(1.6, 0.22, 0.22)), STEEL, Placed::at(tube));
    works.put(Shape::cuboid(DVec3::new(0.12, 0.9, 0.12)), STEEL, Placed::at(tube + DVec3::new(-0.6, 0.45, 0.0)));
    // A tube 12 mm across drawn 0.22 m has its ice drawn 18 times as thick.
    let thick = 18.0 * r.ice.0;
    if thick > 0.01 {
        let mut placed = Placed::at(tube + DVec3::X * (0.8 + 0.5 * thick));
        placed.scale = DVec3::new(thick, 0.24 + thick, 0.24 + thick).as_vec3();
        works.put(Shape::cuboid(DVec3::ONE), ICE, placed);
    }
    works.bits
}
