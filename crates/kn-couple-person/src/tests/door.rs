//! PER-11 (a) and (b)'s door in the world: the hand pulls a cab door open by its handle, or pulls a locked one at the
//! hand's limit (`docs/decisions.md` §450).

use kn_math::{DQuat, DVec3};
use kn_person_body::skeleton::Side;
use kn_person_interact::reach::Grip;
use kn_physics::{BodyDesc, BodyId, ExternalKind, JointDesc, JointKind, Material, Pose, RowSide, Shape, World};
use kn_units::Radians;

use super::{stand, standing_on};
use crate::Person;

/// The door's hinge line (its top over it), world, the axis +y.
const HINGE: DVec3 = DVec3::new(0.5, 1.0, 0.6);
/// The handle from the hinge across the closed door, m.
const HANDLE: f64 = 0.6;
/// How far the hand opens the door, rad (30°).
const OPEN: f64 = core::f64::consts::FRAC_PI_6;
/// The hand's pull on a door handle, N: one hand's lever pull standing (§2.2's 120–180 N seated band's middle, as for
/// PER-10's lever).
const PULL: f64 = 150.0;
/// The steps the hand takes to close on the handle after grasping it, 0.1 s.
const CLOSING: u32 = 24;

/// The handle with the door open by `a`, toward the person.
fn handle(a: f64) -> DVec3 {
    HINGE + DQuat::from_rotation_y(a) * DVec3::new(0.0, 0.0, -HANDLE)
}

/// The hand on the handle: its rest turned so the fingers point forward, as on PER-10's lever.
fn hand() -> DQuat {
    DQuat::from_rotation_z(core::f64::consts::FRAC_PI_2)
}

/// A stand-in cab door (no catalogue `closure_panel` and `closure_hinge` yet): a 25 kg, 0.8 m wide, 1.0 m tall panel on
/// a hinge about +y from a fixed post, opening toward the person up to 70°, its handle [`HANDLE`] from the hinge;
/// latched shut (a stiff spring on the hinge) when `locked`.
fn door(world: &mut World, locked: bool) -> BodyId {
    let material = Material { friction: 0.6, ..Material::STEEL };
    let post =
        world.add_body(&BodyDesc::fixed(Shape::cuboid(DVec3::splat(0.05)), material, Pose::at(HINGE))).expect("post");
    let centre = HINGE + DVec3::new(0.0, 0.0, -0.4);
    // 25 kg over the panel's 0.032 m³.
    let light = Material { density: kn_units::KilogramsPerCubicMeter::new(25.0 / 0.032), ..material };
    let panel = world
        .add_body(&BodyDesc::dynamic(Shape::cuboid(DVec3::new(0.04, 1.0, 0.8)), light, Pose::at(centre)))
        .expect("panel");
    world.set_group(panel, 1);
    world.set_group(post, 1);
    let limits = Some([Radians::new(0.0), Radians::new(70_f64.to_radians())]);
    let desc = JointDesc::new(JointKind::Hinge { limits }, DVec3::ZERO, DVec3::new(0.0, 0.0, 0.4), DVec3::Y);
    let joint = world.add_joint(post, panel, &desc).expect("hinge");
    if locked {
        let latch = ExternalKind::Compliant { stiffness: 1e6, damping: 1e3, position: 0.0, least: -1e5, most: 1e5 };
        world.add_external_row(&[RowSide::Joint { joint, j: DVec3::X }], latch).expect("latch");
    }
    panel
}

/// What came of pulling the door.
struct Pulled {
    /// The grip's largest slip on the handle once closed, m.
    slip: f64,
    /// The door's opening at the end, rad.
    open: f64,
    /// The largest force along one of the hand's rows once closed, N.
    pull: f64,
    /// The capture steps taken.
    steps: u32,
    /// Whether everything stayed finite.
    finite: bool,
}

/// Reaches the handle for 1 s, grasps it (each row capped at [`PULL`]), pulls it along the door's arc [`OPEN`] over
/// 2 s and holds 0.5 s.
fn pull(locked: bool) -> Pulled {
    let (mut world, mut person) = standing_on(DVec3::Y);
    stand(&mut world, &mut person, 240);
    let panel = door(&mut world, locked);
    let step = |world: &mut World, person: &mut Person, a: f64| {
        let mut posture = person.standing_posture(world, DVec3::X);
        let grip = Grip { point: handle(a), hand: hand() };
        let _ = person.reach_posture(world, Side::Right, &grip, Radians::new(0.3), &mut posture);
        person.hold(world, &posture);
        world.step();
    };
    for _ in 0..240 {
        step(&mut world, &mut person, 0.0);
    }
    let grasp = person.grasp(&mut world, Side::Right, panel, handle(0.0), [PULL; 3]).expect("grasp");
    let (mut slip, mut most, mut finite) = (0.0_f64, 0.0_f64, true);
    for k in 0..600 {
        let s = (f64::from(k) / 480.0).min(1.0);
        let a = OPEN * s * s * s * (10.0 - 15.0 * s + 6.0 * s * s);
        step(&mut world, &mut person, a);
        let f = grasp.force(&world);
        if k >= CLOSING {
            slip = slip.max(grasp.slip(&world));
            most = most.max(f.abs().max_element());
        }
        finite &= f.is_finite() && person.centre_of_mass(&world).0.is_finite();
    }
    let across = world.pose(panel).expect("panel").rotation * DVec3::Z;
    Pulled { slip, open: across.x.atan2(across.z), pull: most, steps: person.steps_taken(), finite }
}

/// PER-11 (a)'s door: the right hand pulls the handle and the unlatched door swings 30° open with it, the grip within
/// 3 mm of the handle once closed, no step. (b) A locked door pulled the same way: the hand pulls at its 150 N and no
/// harder, the door stays shut, everything finite.
#[test]
fn per11_door_by_its_handle() {
    let open = pull(false);
    let locked = pull(true);
    eprintln!(
        "unlatched: open {:.1}°, slip {:.2} mm, pull {:.1} N, steps {}; locked: open {:.2}°, pull {:.1} N, steps {}, \
         finite {}",
        open.open.to_degrees(),
        open.slip * 1e3,
        open.pull,
        open.steps,
        locked.open.to_degrees(),
        locked.pull,
        locked.steps,
        locked.finite
    );
    assert!((open.open - OPEN).abs() < 3_f64.to_radians() && open.slip < 3e-3 && open.steps == 0 && open.finite);
    assert!(locked.open.abs() < 0.5_f64.to_radians() && locked.pull <= PULL + 1e-6 && locked.finite);
}
