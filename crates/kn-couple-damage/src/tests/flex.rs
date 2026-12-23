//! Frames and booms drawn as they give.

use kn_math::{DQuat, DVec3};
use kn_physics::{
    BodyDesc, BodyId, JointDesc, JointId, JointKind, Material, Member, Pose, Section, Settings, Shape, World,
};
use kn_units::{Meters, Seconds};

use crate::flex::{Boom, Flex};

const G: f64 = 9.806_65;

fn boxed(side: f64, wall: f64) -> Member {
    let m = Meters::new;
    Member { section: Section::Box { height: m(side), width: m(side), wall: m(wall) }, material: Material::STEEL }
}

/// A weld or a hinge between `a` and `b` at `at`, its `x` along `along`.
fn join(
    w: &mut World,
    kind: JointKind,
    (a, b): (BodyId, BodyId),
    at: DVec3,
    along: DVec3,
    m: Option<Member>,
) -> JointId {
    let turn = DQuat::from_rotation_arc(DVec3::X, along);
    let own = |w: &World, id: BodyId| {
        let p = w.pose(id).unwrap();
        (p.inverse().transform_point(at), p.rotation.inverse() * turn)
    };
    let ((pa, fa), (pb, fb)) = (own(w, a), own(w, b));
    let mut desc = JointDesc::new(kind, pa, pb, DVec3::X);
    (desc.frame_parent, desc.frame_child) = (fa, fb);
    desc.member = m;
    w.add_joint(a, b, &desc).unwrap()
}

fn looked(flex: &mut Flex, w: &mut World) {
    for _ in 0..240 {
        w.step();
        flex.look(w, Seconds::new(w.settings().step.value()));
    }
}

/// Four pieces of a bar welded end to end out from a wall, a lump at the end: it is drawn down by `P L³ / 3 E I` and what its own weight adds, and not moved.
#[test]
fn a_welded_bar_is_drawn_down_by_its_load() {
    let mut w = World::new(Settings::default());
    let wall = Shape::cuboid(DVec3::splat(0.4));
    let wall = w.add_body(&BodyDesc::fixed(wall, Material::CONCRETE, Pose::at(DVec3::new(-0.2, 3.0, 0.0)))).unwrap();
    let member = boxed(0.05, 0.004);
    let (piece, count) = (0.5, 4);
    let mut from = wall;
    let mut welds = Vec::new();
    let mut last = wall;
    for k in 0..count {
        let x = piece * f64::from(k);
        let size = DVec3::new(piece - 0.002, 0.028, 0.028);
        let at = Pose::at(DVec3::new(x + 0.5 * piece, 3.0, 0.0));
        last = w.add_body(&BodyDesc::dynamic(Shape::cuboid(size), Material::STEEL, at)).unwrap();
        let at = DVec3::new(x, 3.0, 0.0);
        welds.push((join(&mut w, JointKind::Fixed, (from, last), at, DVec3::X, Some(member)), member));
        from = last;
    }
    let l = piece * f64::from(count);
    let side = 0.2;
    let lump = Shape::cuboid(DVec3::splat(side));
    let lump = w.add_body(&BodyDesc::dynamic(lump, Material::STEEL, Pose::at(DVec3::new(l, 3.0, 0.0)))).unwrap();
    welds.push((join(&mut w, JointKind::Fixed, (last, lump), DVec3::new(l, 3.0, 0.0), DVec3::X, Some(member)), member));
    let mut flex = Flex::new(lump, welds, Vec::new(), Vec::new());
    looked(&mut flex, &mut w);
    // Seen from the lump, the first piece's middle stands up by what the lump stands down from it.
    let first = w.joint_bodies(w.joints().next().unwrap()).unwrap().1;
    let off = |b: BodyId| flex.pose(b).unwrap().position - w.pose(b).unwrap().position;
    assert!(off(lump).length() < 1e-12);
    let ei = 210e9 * member.section.second_moments()[1].value();
    let p = side.powi(3) * 7850.0 * G;
    let own = 0.028 * 0.028 * 7850.0 * G;
    // From where the first piece's middle stands, a cantilever `a` long on a slope of its own: here the lump's own turn is taken out, so it is the slope at the far end that counts.
    let a = l - 0.5 * piece;
    let bent = p * a.powi(3) / (3.0 * ei) + own * a.powi(4) / (8.0 * ei);
    let round = p * a * a / (2.0 * ei) + own * a.powi(3) / (6.0 * ei);
    let hand = round * a - bent;
    let seen = off(first);
    assert!((seen.y / -hand - 1.0).abs() < 0.03, "{seen} against {hand}");
}

/// A boom pinned at its foot, held by a strut a third of the way out and carrying a lump hung from its tip: its tip and the lump are drawn down by `P a² (l + a) / 3 E I`, the lump upright, and its two pins where they are.
#[test]
fn a_boom_is_drawn_bent_over_its_ram() {
    let mut w = World::new(Settings::default());
    let ground = Shape::cuboid(DVec3::new(8.0, 0.2, 2.0));
    let ground = w.add_body(&BodyDesc::fixed(ground, Material::CONCRETE, Pose::at(DVec3::Y * -0.1))).unwrap();
    let member = boxed(0.12, 0.006);
    let (length, ram) = (4.5, 1.5);
    // Its body light, so that the lump's load is nearly all.
    let boom = Shape::cuboid(DVec3::new(length, 0.03, 0.03));
    let at = Pose::at(DVec3::new(0.5 * length, 2.0, 0.0));
    let boom = w.add_body(&BodyDesc::dynamic(boom, Material::STEEL, at)).unwrap();
    let strut = Shape::cuboid(DVec3::new(0.05, 1.98, 0.05));
    let strut = w.add_body(&BodyDesc::dynamic(strut, Material::STEEL, Pose::at(DVec3::new(ram, 1.0, 0.0)))).unwrap();
    let side = 0.3;
    let lump = Shape::cuboid(DVec3::splat(side));
    let hangs = DVec3::new(length, 1.5, 0.0);
    let lump = w.add_body(&BodyDesc::dynamic(lump, Material::STEEL, Pose::at(hangs))).unwrap();
    let hinge = JointKind::Hinge { limits: None };
    join(&mut w, hinge, (ground, boom), DVec3::new(0.0, 2.0, 0.0), DVec3::Z, None);
    join(&mut w, hinge, (ground, strut), DVec3::new(ram, 0.0, 0.0), DVec3::Z, None);
    join(&mut w, hinge, (strut, boom), DVec3::new(ram, 2.0, 0.0), DVec3::Z, None);
    let hook = join(&mut w, hinge, (boom, lump), DVec3::new(length, 2.0, 0.0), DVec3::Z, None);
    let made = Boom {
        body: boom,
        near: Pose::at(DVec3::X * (-0.5 * length)),
        length: Meters::new(length),
        member,
        held: [Meters::new(0.0), Meters::new(ram)],
    };
    let mut flex = Flex::new(boom, Vec::new(), vec![made], vec![boom]).with_hung(vec![hook]);
    looked(&mut flex, &mut w);
    let ei = 210e9 * member.section.second_moments()[1].value();
    let (p, a) = (side.powi(3) * 7850.0 * G, length - ram);
    let hand = p * a * a * (ram + a) / (3.0 * ei);
    let own = 0.03 * 0.03 * 7850.0 * G;
    let more = own * a.powi(4) / (8.0 * ei) + own * a * a / 2.0 * ram * a / (3.0 * ei);
    let off = flex.pose(lump).unwrap().position - w.pose(lump).unwrap().position;
    assert!((-off.y / (hand + more) - 1.0).abs() < 0.03, "{off} against {}", hand + more);
    let turned = flex.pose(lump).unwrap().rotation.angle_between(w.pose(lump).unwrap().rotation);
    let (_, bow) = flex.bows().next().unwrap();
    assert!(turned < 1e-9 && bow.at(Meters::new(ram)).shift.length() < 1e-9 && hand > 5e-3, "{turned} {hand}");
}
