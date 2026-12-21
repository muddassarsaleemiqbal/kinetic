//! A welded frame's loop welds carry their share of its load (issue #144).

use kn_math::DVec3;
use kn_units::Meters;

use crate::{BodyDesc, BodyId, JointDesc, JointId, JointKind, Material, Member, Pose, Section, Settings, Shape, World};

/// A 50 mm square steel weld.
fn weld() -> Member {
    Member { section: Section::Rectangle { y: Meters::new(0.05), z: Meters::new(0.05) }, material: Material::STEEL }
}

/// A portal: two steel columns (0.2 m square, 2 m high) welded to the ground 2 m apart, a steel beam (2.2 × 0.2 ×
/// 0.2 m) welded across their tops, every weld 50 mm square. Returns the world, the beam and the welds: the feet
/// (left, right) and the caps (left, right).
fn portal(composites: bool) -> (World, BodyId, [JointId; 4]) {
    let mut w = World::new(Settings::default());
    w.set_composites(composites);
    let ground = w
        .add_body(&BodyDesc::fixed(
            Shape::cuboid(DVec3::new(6.0, 0.2, 2.0)),
            Material::CONCRETE,
            Pose::at(DVec3::new(1.0, -0.1, 0.0)),
        ))
        .unwrap();
    let column = |w: &mut World, x: f64| {
        let shape = Shape::cuboid(DVec3::new(0.2, 2.0, 0.2));
        w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(x, 1.0, 0.0)))).unwrap()
    };
    let (left, right) = (column(&mut w, 0.0), column(&mut w, 2.0));
    let beam_shape = Shape::cuboid(DVec3::new(2.2, 0.2, 0.2));
    let beam =
        w.add_body(&BodyDesc::dynamic(beam_shape, Material::STEEL, Pose::at(DVec3::new(1.0, 2.1, 0.0)))).unwrap();
    let foot = |w: &mut World, c: BodyId, x: f64| {
        let d = JointDesc::new(JointKind::Fixed, DVec3::new(x - 1.0, 0.1, 0.0), DVec3::new(0.0, -1.0, 0.0), DVec3::Y);
        w.add_joint(ground, c, &d.with_member(weld())).unwrap()
    };
    let cap = |w: &mut World, c: BodyId, x: f64| {
        let d = JointDesc::new(JointKind::Fixed, DVec3::new(0.0, 1.0, 0.0), DVec3::new(x - 1.0, -0.1, 0.0), DVec3::Y);
        w.add_joint(c, beam, &d.with_member(weld())).unwrap()
    };
    let feet = [foot(&mut w, left, 0.0), foot(&mut w, right, 2.0)];
    let caps = [cap(&mut w, left, 0.0), cap(&mut w, right, 2.0)];
    (w, beam, [feet[0], feet[1], caps[0], caps[1]])
}

/// The upward force a weld puts on its child, N.
fn lift(w: &World, j: JointId) -> f64 {
    let (frame, load) = (w.joint_frame(j).unwrap(), w.joint_load(j).unwrap());
    (frame.rotation * load.force).y
}

/// The portal at rest, with and without composites: by symmetry each cap carries half the beam's weight (7,850 kg/m³
/// × 0.088 m³ × 9.80665 m/s² = 6,774 N, so 3,387 N) and each foot half the whole (its own column, 6,158 N, and
/// 3,387 N), whichever foot closes the loop. The rigid solve put the whole beam on one cap and the frame on one foot,
/// its loop weld idle at utilisation 0. Tolerance 1 %.
#[test]
fn a_portal_shares_its_weight_between_its_columns() {
    for composites in [true, false] {
        let (mut w, beam, [fl, fr, cl, cr]) = portal(composites);
        for _ in 0..30 {
            w.step();
        }
        let g = 9.806_65;
        let beam_weight = 7850.0 * 2.2 * 0.04 * g;
        let column_weight = 7850.0 * 2.0 * 0.04 * g;
        let near = |got: f64, want: f64| (got - want).abs() <= 0.01 * want;
        let (cl, cr, fl, fr) = (lift(&w, cl), lift(&w, cr), lift(&w, fl), lift(&w, fr));
        assert!(near(cl, beam_weight / 2.0) && near(cr, beam_weight / 2.0), "caps {cl} {cr} ({composites})");
        let foot = beam_weight / 2.0 + column_weight;
        assert!(near(fl, foot) && near(fr, foot), "feet {fl} {fr} ({composites})");
        assert!(w.pose(beam).unwrap().position.y > 2.09, "the portal sagged");
    }
}

/// The loop weld is judged like the rest: the portal's two feet read the same utilisation within 1 %, and so do its
/// two caps, all well above zero (the loop's weld read 0 and could never break).
#[test]
fn a_portals_loop_weld_reads_its_utilisation() {
    let (mut w, _, [fl, fr, cl, cr]) = portal(true);
    for _ in 0..30 {
        w.step();
    }
    let all = [fl, fr, cl, cr];
    assert!(all.iter().any(|&j| w.is_loop(j)), "no weld closes the loop");
    let u = all.map(|j| w.joint_stress(j).unwrap().utilisation);
    let [ul, ur, ucl, ucr] = u;
    assert!(ul > 1e-3 && (ul - ur).abs() <= 0.01 * ul, "feet {ul} {ur}");
    assert!(ucl > 1e-3 && (ucl - ucr).abs() <= 0.01 * ucl, "caps {ucl} {ucr}");
}
