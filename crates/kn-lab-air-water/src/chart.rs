//! Water in the air, and bench 3's chart of a coast: its land, the streams as arrows, the floats that go with them, and the moon and the sun going round it, the moon with as much of it lit as there is.

use kn_math::{DQuat, DVec3, det};
use kn_physics::{Pose, Shape};
use kn_shell::works::{Bit, MARK, Works};
use kn_shell::{Paint, Placed};
use kn_stress::air_water::Firth;
use kn_units::Meters;

const LAND: Paint = Paint { rgb: [104, 128, 74], metal: false };
const FLOAT: Paint = Paint { rgb: [240, 120, 30], metal: false };
const LIT: Paint = Paint { rgb: [236, 232, 216], metal: false };
const DARK: Paint = Paint { rgb: [58, 60, 68], metal: false };
/// Water torn into drops, white as foam is.
const DROPS: Paint = Paint { rgb: [228, 238, 244], metal: false };
const SUN: Paint = Paint { rgb: [255, 206, 70], metal: false };
/// The moon's radius and the sun's, as drawn, m, and the share of a turn between the moon's lit side and its dark one.
const ROUND: [f64; 2] = [0.7, 1.0];

/// Its pieces.
pub(crate) fn pieces(rig: &Firth, speed: f64) -> Vec<Bit> {
    let mut works = Works::new(speed);
    let cube = Shape::cuboid(DVec3::ONE);
    let boxes = |works: &mut Works, list: Vec<(DVec3, Pose)>, paint: Paint| {
        for (size, pose) in list {
            works.put(cube, paint, Placed::of(&pose).scaled(size.as_vec3()));
        }
    };
    boxes(&mut works, Firth::land(), LAND);
    boxes(&mut works, rig.arrows(), MARK);
    boxes(&mut works, rig.buoys(), FLOAT);
    let [moon, sun] = rig.sky();
    let [small, large] = ROUND;
    let ball = |r: f64| Shape::Sphere { radius: Meters::new(r) };
    works.put(ball(large), SUN, Placed::at(sun));
    // A dark ball with a bright cap towards the sun, as deep as the share that is lit, seen from the coast: turned to the eye at full moon and from it at new.
    works.put(ball(small), DARK, Placed::at(moon));
    let lit = rig.reading().lit;
    let to_sun = (sun - moon).normalize_or(DVec3::X);
    let turned = det::acos(det::clamp(2.0 * lit - 1.0, -1.0, 1.0));
    let way = DVec3::Z * det::cos(turned) + DVec3::X * (to_sun.x.signum() * det::sin(turned));
    let cap = Pose::new(moon + way * (0.12 * small), DQuat::from_rotation_arc(DVec3::X, way));
    works.put(ball(0.93 * small), LIT, Placed::of(&cap));
    works.bits
}

/// Water in the air, as streaks: a planing boat's spray, a fire boat's jet.
pub(crate) fn streaks(water: Vec<(DVec3, Pose)>, speed: f64) -> Vec<Bit> {
    let mut works = Works::new(speed);
    let cube = Shape::cuboid(DVec3::ONE);
    for (size, pose) in water {
        works.put(cube, DROPS, Placed::of(&pose).scaled(size.as_vec3()));
    }
    works.bits
}
