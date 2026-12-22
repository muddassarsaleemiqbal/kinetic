//! Standing on uneven ground in the world: the foot IK.

use kn_math::DVec3;
use kn_person_body::{Build, Layout, Segment};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};

use crate::Person;

/// What came of standing.
struct Stood {
    /// Whether both feet touch the ground at the end.
    both: bool,
    /// The pelvis's tilt from upright at the end, rad.
    tilt: f64,
    /// Its turn about the vertical from the spawn's heading, rad.
    turn: f64,
    /// The steps taken.
    steps: u32,
    /// The centre of mass's speed at the end, m/s.
    speed: f64,
    /// The pelvis's height over the higher ground, m.
    pelvis: f64,
}

/// The reference person spawned standing on level ground at height 0 under the left foot, the ground under the
/// right foot `low` m lower; held for 3 s with the foot IK on or off.
fn stand_uneven(low: f64, ik: bool) -> Stood {
    let mut world = World::new(Settings::default());
    let layout = Layout::standing(Build::REFERENCE);
    let mut person = Person::spawn(&mut world, layout, Pose::at(DVec3::ZERO), DVec3::Y, 1).expect("spawn");
    let material = Material { friction: 0.7, ..Material::CONCRETE };
    for (z, top) in [(-1.0, 0.0), (1.0, -low)] {
        let at = DVec3::new(0.0, top - 0.5, z);
        world
            .add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::new(4.0, 1.0, 2.0)), material, Pose::at(at)))
            .expect("floor");
    }
    let ground = move |_x: f64, z: f64| if z < 0.0 { 0.0 } else { -low };
    let pelvis = person.body(Segment::Pelvis).expect("pelvis");
    let upright = world.pose(pelvis).expect("pose").rotation;
    for _ in 0..720 {
        let posture = if ik {
            person.standing_posture_on(&world, DVec3::X, &ground)
        } else {
            person.standing_posture(&world, DVec3::X)
        };
        person.hold(&mut world, &posture);
        world.step();
    }
    let both = [Segment::FootLeft, Segment::FootRight].iter().all(|f| person.ground_under(&world, *f).is_some());
    let pose = world.pose(pelvis).expect("pose");
    let up = pose.rotation * (upright.inverse() * DVec3::Y);
    let forward = pose.rotation * (upright.inverse() * DVec3::X);
    Stood {
        both,
        tilt: up.angle_between(DVec3::Y),
        turn: kn_math::det::atan2(-forward.z, forward.x).abs(),
        steps: person.steps_taken(),
        speed: person.centre_of_mass(&world).1.length(),
        pelvis: pose.position.y,
    }
}

/// With the right foot over ground 6 cm, and 12 cm, lower than the left's, the foot IK sets each leg to its own ground
/// and lowers the pelvis: both feet bear on the ground, no step, the pelvis within 3° of upright and turned less than
/// 5°, and the body still. Without it the right foot hangs at 6 cm, or the
/// person steps to stand. Measured with the hips turning the pelvis back
/// toward the heading (`docs/decisions.md` §469): turned 0.7° at 6 cm and 2.4° at 12 cm (§418: 3.4° at 6 cm; 6.2° at
/// 12 cm without the turn back).
#[test]
fn stands_on_uneven_ground() {
    let off = stand_uneven(0.06, false);
    assert!(!off.both || off.steps > 0, "{} {}", off.both, off.steps);
    for low in [0.06, 0.12] {
        let on = stand_uneven(low, true);
        eprintln!(
            "{low} m: IK off: both feet {}, tilt {:.3} rad, steps {}; on: both feet {}, tilt {:.4} rad, turn {:.3} rad, \
             steps {}, speed {:.3}, pelvis {:.3}",
            off.both, off.tilt, off.steps, on.both, on.tilt, on.turn, on.steps, on.speed, on.pelvis
        );
        assert!(on.both && on.steps == 0, "{} {}", on.both, on.steps);
        assert!(on.tilt < 3_f64.to_radians(), "{}", on.tilt);
        assert!(on.turn < 5_f64.to_radians(), "{}", on.turn);
        assert!(on.speed < 0.02, "{}", on.speed);
    }
}
