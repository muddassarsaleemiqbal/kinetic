//! The static check's member loads (round 21 review, finding 3).

use kn_math::DVec3;
use kn_units::Meters;

use crate::{BodyDesc, JointDesc, JointKind, Material, Member, Pose, Section, Shape, World};

/// A free 0.6 m steel beam resting on two fixed trestles, and a 0.4 m hanger welded under its middle (frame x up,
/// so the weld's axial force is the hanger's tension), asleep after 2 s. Returns the world, the weld and the hanger.
pub(super) fn hanger() -> (World, usize, usize) {
    let mut w = World::default();
    for x in [-0.25, 0.25] {
        let trestle = Shape::cuboid(DVec3::new(0.1, 1.0, 0.3));
        w.add_body(&BodyDesc::fixed(trestle, Material::CONCRETE, Pose::at(DVec3::new(x, 0.5, 0.0)))).unwrap();
    }
    let beam = Shape::cuboid(DVec3::new(0.6, 0.1, 0.1));
    let beam = w.add_body(&BodyDesc::dynamic(beam, Material::STEEL, Pose::at(DVec3::new(0.0, 1.05, 0.0)))).unwrap();
    let hang = Shape::cuboid(DVec3::new(0.1, 0.4, 0.1));
    let hang = w.add_body(&BodyDesc::dynamic(hang, Material::STEEL, Pose::at(DVec3::new(0.0, 0.8, 0.0)))).unwrap();
    let member = Member {
        section: Section::Rectangle { y: Meters::new(0.02), z: Meters::new(0.02) },
        material: Material::STEEL,
    };
    let weld = JointDesc::new(JointKind::Fixed, DVec3::new(0.0, -0.05, 0.0), DVec3::new(0.0, 0.2, 0.0), DVec3::Y)
        .with_member(member);
    let weld = w.add_joint(beam, hang, &weld).unwrap();
    for _ in 0..480 {
        w.step();
    }
    assert!(w.is_asleep(beam) && w.is_asleep(hang), "the beam and its hanger did not fall asleep");
    (w, weld.0, hang.0)
}

/// A 100 N load added on the hanger: the weld's tension grows by 100 N. The bound once took the change into the
/// child as `−E up` whatever side the support is on, and read 308 N of a tension of 408 (`max(|T|, |T − E|)`).
#[test]
fn a_hangers_weld_carries_the_load_added_below_it() {
    let (w, weld, hang) = hanger();
    let j = w.joints.get(weld).unwrap();
    let tension = j.load.force.x;
    let hanger_weight = 0.004 * 7850.0 * w.settings().g().value();
    assert!(
        (tension - hanger_weight).abs() < 0.01 * hanger_weight,
        "tension {tension} N at rest, {hanger_weight} N by hand"
    );
    let at = w.pose(crate::BodyId(hang, 0)).unwrap().position;
    let push = super::statics::Push { body: hang, at, force: DVec3::Y * -100.0 };
    let tree = w.tree_of(hang).unwrap();
    let load = w.changed_load(weld, &w.tree_joints(tree), &[push]).unwrap();
    // The weld's axis as the beam settled, a little off the vertical.
    let axis = w.joint_frame(crate::JointId(weld, 0)).unwrap().rotation * DVec3::X;
    let true_tension = tension + 100.0 * axis.dot(DVec3::Y);
    assert!((load.force.x - true_tension).abs() < 1e-9, "read {} N of tension, {true_tension} N true", load.force.x);
    // Its moment grows only by the load's lever off that axis: 0.2 m below the weld times the axis's tilt.
    let bent = (load.moment - j.load.moment).length();
    assert!(
        bent <= 100.0 * 0.2 * axis.cross(DVec3::Y).length() + 1e-9,
        "a load on the weld's axis bent it by {bent} N·m"
    );
}
