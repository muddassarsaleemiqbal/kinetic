//! Cargo merging (plan P5): a box at rest on a machine merges into it, its weld carries its weight, and on a bed
//! pushed ever harder it starts to slide when full detail's does.

use kn_math::DVec3;

use super::{ground, joint_here, sixtieth};
use crate::{BodyDesc, BodyId, Cargo, JointDesc, JointKind, Material, Pose, Shape, World};

/// A plate on the ground with a block hinged to its end (a machine: a tree of two links), and a 0.3 m box on it.
fn bed(w: &mut World) -> BodyId {
    let plate = Shape::cuboid(DVec3::new(2.0, 0.1, 1.0));
    let p = w.add_body(&BodyDesc::dynamic(plate, Material::WOOD, Pose::at(DVec3::new(0.0, 0.05, 0.0)))).unwrap();
    let block = Shape::cuboid(DVec3::splat(0.2));
    let b = w.add_body(&BodyDesc::dynamic(block, Material::WOOD, Pose::at(DVec3::new(1.15, 0.1, 0.0)))).unwrap();
    let hinge = JointDesc::new(
        JointKind::Hinge { limits: None },
        DVec3::new(1.0, 0.0, 0.0),
        DVec3::new(-0.15, -0.05, 0.0),
        DVec3::Z,
    );
    w.add_joint(p, b, &hinge).unwrap();
    let box_ = Shape::cuboid(DVec3::splat(0.3));
    w.add_body(&BodyDesc::dynamic(box_, Material::WOOD, Pose::at(DVec3::new(0.0, 0.251, 0.0)))).unwrap()
}

/// The box merges within 1.5 s, and its weld pushes up with its weight, `ρ V g` = 450 × 0.027 × 9.81 = 119.2 N,
/// to 1 %, with no more than 1 % of it as shear: the load of a box at rest.
#[test]
fn a_box_at_rest_on_a_machine_merges_and_its_weld_carries_its_weight() {
    let mut w = World::default();
    ground(&mut w);
    let id = bed(&mut w);
    w.set_cargo(Some(Cargo::default()));
    for _ in 0..90 {
        sixtieth(&mut w);
    }
    assert_eq!(w.cargo_counts().merged, 1);
    let mut loads = Vec::new();
    w.body_loads(id, &mut loads);
    let weight = 450.0 * 0.027 * w.settings().gravity.length();
    let f = loads.iter().map(|l| l.force).sum::<DVec3>();
    assert!((f.y - weight).abs() < 0.01 * weight, "{f} against {weight}");
    assert!(kn_math::det::hypot(f.x, f.z) < 0.01 * weight, "{f}");
}

/// A 0.3 m box on a 2 m plate (a machine: a pendulum hangs from its side on a hinge along the push) that slides on
/// a frictionless slider; from 1 s, a push on the plate rising 400 N a second. Wood on wood, μ = 0.4: the box
/// starts to slide when the pair's acceleration `F / (M + m)` reaches `μ g` (Meriam and Kraige, *Engineering
/// Mechanics: Dynamics*, section 3/4). Returns the step the box first moves 1 cm/s against the plate, merged or not.
fn first_slip(merged: bool) -> (u32, f64, World) {
    let mut w = World::default();
    let g_body = ground(&mut w);
    let plate = Shape::cuboid(DVec3::new(2.0, 0.1, 1.0));
    let p = w.add_body(&BodyDesc::dynamic(plate, Material::WOOD, Pose::at(DVec3::new(0.0, 1.0, 0.0)))).unwrap();
    let slide = joint_here(&w, JointKind::Slider { limits: None }, g_body, p, DVec3::new(0.0, 1.0, 0.0), DVec3::X);
    w.add_joint(g_body, p, &slide).unwrap();
    let bob = Shape::cuboid(DVec3::splat(0.1));
    let b = w.add_body(&BodyDesc::dynamic(bob, Material::WOOD, Pose::at(DVec3::new(0.0, 0.6, -0.55)))).unwrap();
    let pin = joint_here(&w, JointKind::Hinge { limits: None }, p, b, DVec3::new(0.0, 0.95, -0.55), DVec3::X);
    w.add_joint(p, b, &pin).unwrap();
    let box_ = Shape::cuboid(DVec3::splat(0.3));
    let id = w.add_body(&BodyDesc::dynamic(box_, Material::WOOD, Pose::at(DVec3::new(0.0, 1.201, 0.0)))).unwrap();
    w.set_cargo(merged.then(Cargo::default));
    let total = 450.0 * (0.2 + 0.027 + 0.001);
    let step = w.settings().step.value();
    for n in 0..2400_u32 {
        let t = f64::from(n) * step;
        let push = 400.0 * (t - 1.0).max(0.0);
        w.apply_force(p, DVec3::new(push, 0.0, 0.0), w.pose(p).unwrap().position);
        w.step();
        if t > 1.0 && (w.velocity(id).unwrap().0.x - w.velocity(p).unwrap().0.x).abs() > 0.01 {
            return (n, push / total, w);
        }
    }
    (u32::MAX, 0.0, w)
}

/// Merged, the box starts to slide within 3 steps of full detail's (1 step apart when written), and both at `μ g` =
/// 3.92 m/s² within 10 % (full detail's own onset reads 3.66, 7 % early); the box was merged before the push
/// began, and its weld was cut.
#[test]
fn a_merged_box_on_a_bed_pushed_ever_harder_slides_when_full_detail_does() {
    let (full, a_full, _) = first_slip(false);
    let (merged, a_merged, w) = first_slip(true);
    let mu_g = 0.4 * w.settings().gravity.length();
    assert!(full.abs_diff(merged) <= 3, "full detail at step {full}, merged at {merged}");
    assert!((a_full - mu_g).abs() < 0.1 * mu_g && (a_merged - mu_g).abs() < 0.1 * mu_g);
    let c = w.cargo_counts();
    assert_eq!((c.merges, c.splits), (1, 1));
}

/// A box across the two rails of a machine stands on neither alone, its middle 0.3 m from either rail's: it is not welded to one, whose 0.1 m patch could not hold it up, and each
/// rail goes on carrying half of it. Welded, it was cut loose and jolted again and again.
#[test]
fn a_box_across_two_rails_stands_on_both() {
    let mut w = World::default();
    ground(&mut w);
    let rail = |w: &mut World, z: f64| {
        let shape = Shape::cuboid(DVec3::new(1.0, 0.1, 0.1));
        w.add_body(&BodyDesc::dynamic(shape, Material::STEEL, Pose::at(DVec3::new(0.0, 0.05, z)))).unwrap()
    };
    let (a, b) = (rail(&mut w, -0.3), rail(&mut w, 0.3));
    let hinge = JointDesc::new(
        JointKind::Hinge { limits: None },
        DVec3::new(0.0, 0.0, 0.3),
        DVec3::new(0.0, 0.0, -0.3),
        DVec3::Z,
    );
    w.add_joint(a, b, &hinge).unwrap();
    let across = Shape::cuboid(DVec3::new(0.8, 0.4, 0.8));
    let id = w.add_body(&BodyDesc::dynamic(across, Material::WOOD, Pose::at(DVec3::new(0.0, 0.3, 0.0)))).unwrap();
    w.set_cargo(Some(Cargo::default()));
    let mut fastest = 0.0_f64;
    for n in 0..180 {
        sixtieth(&mut w);
        // Kept awake: it is the merging that is looked at, not its sleep.
        w.apply_force(id, DVec3::Y * -1e-3 * f64::from(n % 2), DVec3::new(0.0, 0.3, 0.0));
        if n > 60 {
            fastest = fastest.max(w.velocity(id).unwrap().0.length());
        }
    }
    println!("{} merges, {fastest:.1e} m/s at most", w.cargo_counts().merges);
    assert!(w.cargo_counts().merges == 0 && fastest < 1e-3);
}

/// A tall crate, 0.1 m along the bed and 0.6 m high, merged on a bed 34 times its weight that is pushed ever harder, tips
/// once the bed gains `g · 0.05 / 0.3` = 1.63 m/s² ([`first_slip`]'s bed): its weld lets go within 0.1 s of that. What a
/// weld may take past its patch's hold goes by what it carries; the whole machine's mass was taken for the crate's, and it
/// stood stuck to the bed for a third of a second.
#[test]
fn a_tall_crate_is_let_go_as_it_tips() {
    let mut w = World::default();
    let g_body = ground(&mut w);
    let plate = Shape::cuboid(DVec3::new(2.0, 0.1, 1.0));
    let p = w.add_body(&BodyDesc::dynamic(plate, Material::WOOD, Pose::at(DVec3::new(0.0, 1.0, 0.0)))).unwrap();
    let slide = joint_here(&w, JointKind::Slider { limits: None }, g_body, p, DVec3::new(0.0, 1.0, 0.0), DVec3::X);
    w.add_joint(g_body, p, &slide).unwrap();
    let bob = Shape::cuboid(DVec3::splat(0.1));
    let b = w.add_body(&BodyDesc::dynamic(bob, Material::WOOD, Pose::at(DVec3::new(0.0, 0.6, -0.55)))).unwrap();
    let pin = joint_here(&w, JointKind::Hinge { limits: None }, p, b, DVec3::new(0.0, 0.95, -0.55), DVec3::X);
    w.add_joint(p, b, &pin).unwrap();
    let crate_ = Shape::cuboid(DVec3::new(0.1, 0.6, 0.1));
    w.add_body(&BodyDesc::dynamic(crate_, Material::WOOD, Pose::at(DVec3::new(0.0, 1.351, 0.0)))).unwrap();
    w.set_cargo(Some(Cargo::default()));
    let (total, step) = (450.0 * (0.2 + 0.006 + 0.001), w.settings().step.value());
    let tips = w.settings().gravity.length() * 0.05 / 0.3;
    let mut let_go = None;
    for n in 0..720_u32 {
        let since = f64::from(n) * step - 1.0;
        let push = 400.0 * since.max(0.0);
        w.apply_force(p, DVec3::X * push, w.pose(p).unwrap().position);
        w.step();
        if since > 0.0 && w.cargo_counts().splits > 0 {
            let_go = Some((since, push / total));
            break;
        }
        assert!(since < 0.0 || w.cargo_counts().merged == 1, "it never merged");
    }
    let (at, gains) = let_go.expect("it was never let go");
    let begins = tips * total / 400.0;
    assert!((0.0..0.1).contains(&(at - begins)), "let go {at} s after the push began, at {gains} m/s², for {begins} s");
}
