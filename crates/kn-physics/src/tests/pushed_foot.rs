//! A foot standing at the end of a tree whose joints compliant rows hold, the tree pushed from above (issue #132).

use kn_math::DVec3;

use super::joint_here;
use crate::{BodyDesc, BodyId, ExternalKind, JointKind, Material, Pose, RowSide, Shape, Touch, World};

/// A standing leg, as `kn-couple-person` stands a person (decisions §345): a 1.5 kg box foot on concrete, both of
/// friction 0.7, a 7.8 kg shank on a free hinge about z at the ankle, and a 13.5 kg body on a hinge about z at the knee.
/// The knee is held by a compliant row on its angle, and the shank by one on its own angle against the ground (the
/// ankle's torque through the ground, not through the light foot). Returns the world, the foot and the body.
fn leg() -> (World, BodyId, BodyId) {
    let mut w = World::default();
    let floor = Material { friction: 0.7, ..Material::CONCRETE };
    let ground = Shape::cuboid(DVec3::new(20.0, 1.0, 20.0));
    w.add_body(&BodyDesc::fixed(ground, floor, Pose::at(DVec3::new(0.0, -0.5, 0.0)))).unwrap();
    let boot = Material { friction: 0.7, density: Material::STEEL.density / 8.0, ..Material::STEEL };
    let box_at = |w: &mut World, size: DVec3, material: Material, y: f64| {
        w.add_body(&BodyDesc::dynamic(Shape::cuboid(size), material, Pose::at(DVec3::new(0.0, y, 0.0)))).unwrap()
    };
    let foot = box_at(&mut w, DVec3::new(0.25, 0.06, 0.1), boot, 0.03);
    let shank = box_at(&mut w, DVec3::new(0.08, 0.45, 0.08), Material::ALUMINIUM, 0.285);
    let body = box_at(&mut w, DVec3::new(0.3, 0.5, 0.2), Material::WOOD, 0.76);
    let hold = ExternalKind::Compliant { stiffness: 2000.0, damping: 200.0, position: 0.0, least: -1e5, most: 1e5 };
    let mut knee = None;
    for (a, b, y) in [(foot, shank, 0.06), (shank, body, 0.51)] {
        let d = joint_here(&w, JointKind::Hinge { limits: None }, a, b, DVec3::new(0.0, y, 0.0), DVec3::Z);
        knee = Some(w.add_joint(a, b, &d).unwrap());
    }
    w.add_external_row(&[RowSide::Joint { joint: knee.unwrap(), j: DVec3::X }], hold).unwrap();
    let point = w.pose(shank).unwrap().position;
    w.add_external_row(&[RowSide::Body { body: shank, force: DVec3::ZERO, point, moment: DVec3::Z }], hold).unwrap();
    (w, foot, body)
}

/// The leg, standing a second, takes 5 N·s at its body in one step. Coulomb's law: a contact whose friction stays
/// inside its cone sticks. The friction on the foot stays under 0.6 of the load on it (μ 0.7) at every step of the
/// next second, so its sole stays where it stood along the ground, within 20 µm. It moved 0.35 mm, the friction under it pointing the
/// way it went, while the contacts were solved against the knee's and the shank's kept impulses and those rows' blocks
/// then moved the foot after them (`kn-constraint`, `Part::sweep`): measured since, 3 µm, and 12 with the knee's
/// spring held through the free motion (decisions §865).
#[test]
fn a_foot_under_a_pushed_tree_stays_while_its_friction_holds() {
    let (mut w, foot, body) = leg();
    for _ in 0..240 {
        w.step();
    }
    let sole = |w: &World| w.pose(foot).unwrap().transform_point(DVec3::new(0.0, -0.03, 0.0));
    let start = sole(&w);
    let at = w.pose(body).unwrap().position;
    w.apply_force(body, DVec3::X * 5.0 / w.settings().step.value(), at);
    let (mut touches, mut slid, mut ratio): (Vec<Touch>, f64, f64) = (Vec::new(), 0.0, 0.0);
    for _ in 0..240 {
        w.step();
        let moved = sole(&w) - start;
        slid = slid.max(DVec3::new(moved.x, 0.0, moved.z).length());
        w.touches(foot, &mut touches);
        let f: DVec3 = touches.iter().map(|t| t.force).sum();
        ratio = ratio.max(DVec3::new(f.x, 0.0, f.z).length() / f.y);
    }
    assert_eq!(w.faults(), 0);
    assert!(slid < 2e-5, "the sole slid {slid} m");
    assert!(ratio < 0.6, "friction over load {ratio}");
}
