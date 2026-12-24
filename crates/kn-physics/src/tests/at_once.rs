//! An island's passes of a substep taken all at once (`kn-constraint`, `part/passes.rs`) give what they give taken in turn with
//! every other island's.

use kn_math::DVec3;
use kn_units::Seconds;

use crate::{BodyDesc, BodyId, ExternalKind, JointDesc, JointKind, Material, Pose, RowSide, Settings, Shape, World};

fn block(w: &mut World, size: DVec3, at: DVec3) -> BodyId {
    w.add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::WOOD, Pose::at(at))).unwrap()
}

fn spring(stiffness: f64, position: f64) -> ExternalKind {
    let (least, most) = (f64::NEG_INFINITY, f64::INFINITY);
    ExternalKind::Compliant { stiffness, damping: 0.02 * stiffness, position, least, most }
}

/// Three arms of three hinged links, sprung at each joint, that fall on a floor and on a crate each, a crate hanging from a link by a
/// row on both, and a loop: every place and velocity after `steps`, to the bit. Far away two blocks hang together by a row, which
/// `follows` the line between them or not: where one does, every island takes its passes in turn with the others.
fn run(follows: bool, substeps: usize, steps: usize) -> Vec<u64> {
    let mut w = World::new(Settings { step: Seconds::new(1.0 / 240.0), substeps, ..Settings::default() });
    let floor = Shape::cuboid(DVec3::new(200.0, 1.0, 200.0));
    w.add_body(&BodyDesc::fixed(floor, Material::CONCRETE, Pose::at(DVec3::NEG_Y * 0.5))).unwrap();
    let mut seen = Vec::new();
    for arm in 0..3_u32 {
        let at = DVec3::new(0.0, 0.6 + 0.1 * f64::from(arm), 4.0 * f64::from(arm));
        let links = [0.0, 1.0, 2.0].map(|x| block(&mut w, DVec3::new(0.9, 0.1, 0.1), at + DVec3::X * x));
        for pair in links.windows(2) {
            let [a, b] = *pair else { continue };
            let (from, to) = (DVec3::X * 0.5, DVec3::NEG_X * 0.5);
            let hinge = JointDesc::new(JointKind::Hinge { limits: None }, from, to, DVec3::Z);
            let joint = w.add_joint(a, b, &hinge).unwrap();
            w.add_external_row(&[RowSide::Joint { joint, j: DVec3::X }], spring(40.0, 0.1)).unwrap();
        }
        let crate_ = block(&mut w, DVec3::splat(0.4), DVec3::new(1.0, 0.2, at.z));
        let hung = block(&mut w, DVec3::splat(0.2), at + DVec3::new(2.0, 0.6, 0.0));
        let side = |body: BodyId, force: DVec3| {
            let point = w.pose(body).unwrap().position;
            RowSide::Body { body, force, point, moment: DVec3::ZERO }
        };
        let sides = [side(links[2], DVec3::NEG_Y), side(hung, DVec3::Y)];
        w.add_external_row(&sides, spring(4e3, 0.0)).unwrap();
        seen.extend(links.into_iter().chain([crate_, hung]));
    }
    let far = [0.0, 1.0].map(|x| block(&mut w, DVec3::splat(0.2), DVec3::new(50.0 + x, 0.1, 50.0)));
    let side = |k: usize, force: DVec3| {
        let point = w.pose(far[k]).unwrap().position;
        RowSide::Body { body: far[k], force, point, moment: DVec3::ZERO }
    };
    let sides = [side(0, DVec3::NEG_X), side(1, DVec3::X)];
    let row = w.add_external_row(&sides, spring(100.0, 0.01)).unwrap();
    assert!(w.follow_external_row(row, follows));
    for _ in 0..steps {
        w.step();
    }
    assert_eq!(w.faults(), 0);
    let of = |b: BodyId| {
        let (v, spin) = w.velocity(b).unwrap();
        [w.pose(b).unwrap().position, v, spin].map(|x| x.to_array().map(f64::to_bits)).concat()
    };
    seen.into_iter().flat_map(of).collect()
}

/// To the bit, at one substep a step and at three.
#[test]
fn an_islands_passes_at_once_are_its_passes_in_turn() {
    for substeps in [1, 3] {
        assert_eq!(run(true, substeps, 240), run(false, substeps, 240), "at {substeps} substeps");
    }
}
