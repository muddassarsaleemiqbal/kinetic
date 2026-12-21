//! PER-08's full-body part: the seam between the reduced body (LOD1) and the full body (LOD0), and from the crowd's
//! kinematic tier (LOD2) into the reduced body and back.

use kn_math::DVec3;
use kn_person_body::Segment;
use kn_person_crowd::{AgentId, Handoff, Lod, Transition};
use kn_physics::{BodyDesc, Material, Pose, Settings, Shape, World};

use super::{Body, Near};

/// A level floor of dry concrete, its top at height 0.
fn floor(world: &mut World) {
    let material = Material { friction: 0.7, ..Material::CONCRETE };
    let ground = BodyDesc::fixed(Shape::cuboid(DVec3::new(60.0, 1.0, 60.0)), material, Pose::at(DVec3::NEG_Y * 0.5));
    world.add_body(&ground).expect("floor");
}

fn level(_: f64, _: f64) -> f64 {
    0.0
}

/// A crossing of person 0 from `from` to `to`, the state the same either side (as the crowd hands it).
fn crossing(from: Lod, to: Lod, state: Handoff) -> Transition {
    Transition { id: AgentId(0), from, to, before: state, after: state }
}

/// Steps `world` with the near people walking for `seconds`.
fn walk(world: &mut World, near: &mut Near, seconds: f64) {
    let n = (1_u32..).find(|k| f64::from(*k) / 240.0 >= seconds).unwrap_or(1);
    for _ in 0..n {
        near.control(world, &level);
        world.step();
    }
}

/// PER-08 (full body): a walker handed from the kinematic tier into the reduced body at 1.2 m/s, walked 1 s, handed to
/// the full body, walked 3 s, handed back to the reduced body and on to the kinematic tier. Every crossing is within
/// 5 mm of the state either side and its velocity and phase carry over exactly (to rounding); the reduced body
/// stays upright at its speed, and the full body walks on and stays up.
#[test]
fn per08_reduced_and_full_seamless() {
    let mut world = World::new(Settings::default());
    floor(&mut world);
    let mut near = Near::new();
    let heading = 0.3_f64;
    let v = DVec3::new(heading.cos(), 0.0, heading.sin()) * 1.2;
    let start = Handoff { position: DVec3::ZERO, velocity: v, heading, phase: 0.25 };
    near.apply(&mut world, &[crossing(Lod::Kinematic, Lod::Reduced, start)], &level, |_| 1).expect("reduced");
    walk(&mut world, &mut near, 1.0);
    let reduced = near.people().next().and_then(|e| e.report(&world, &level)).expect("report");
    let tilt = match &near.people().next().expect("near").body {
        Body::Reduced(r) => r.tilt(&world),
        Body::Full(_) => f64::NAN,
    };
    eprintln!("reduced after 1 s: {reduced:?}, tilt {:.3}°", tilt.to_degrees());
    assert!((reduced.velocity.length() - 1.2).abs() < 0.03 && tilt < 2f64.to_radians(), "{reduced:?} {tilt}");
    near.apply(&mut world, &[crossing(Lod::Reduced, Lod::Full, reduced)], &level, |_| 2).expect("full");
    let pelvis = match &near.people().next().expect("near").body {
        Body::Full(p) => p.body(Segment::Pelvis).expect("pelvis"),
        Body::Reduced(_) => panic!("the full body"),
    };
    let standing = world.pose(pelvis).expect("pose").position.y;
    let mut lowest = f64::INFINITY;
    for _ in 0..(3 * 240) {
        near.control(&mut world, &level);
        world.step();
        lowest = lowest.min(world.pose(pelvis).expect("pose").position.y / standing);
    }
    let full = near.people().next().and_then(|e| e.report(&world, &level)).expect("report");
    let walked = (full.position - reduced.position).length();
    eprintln!("full after 3 s: {full:?}, walked {walked:.2} m, pelvis down to {lowest:.2}");
    near.apply(&mut world, &[crossing(Lod::Full, Lod::Reduced, full)], &level, |_| 3).expect("reduced");
    walk(&mut world, &mut near, 0.5);
    let last = near.people().next().and_then(|e| e.report(&world, &level)).expect("report");
    near.apply(&mut world, &[crossing(Lod::Reduced, Lod::Kinematic, last)], &level, |_| 4).expect("out");
    let seam = near.seam();
    eprintln!("seam: {seam:?}");
    assert_eq!((seam.crossings, seam.between, near.people().count()), (4, 2, 0));
    assert!(seam.position < 0.005 && seam.velocity < 1e-6 && seam.phase < 1e-12, "{seam:?}");
    assert!(walked > 2.0 && lowest > 0.8, "{walked} {lowest}");
}
