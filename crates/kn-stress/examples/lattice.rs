//! A welded lattice jib of steel tubes cantilevered from a head on a hinge, its members real bodies welded at its
//! nodes (`kn_stress::lattice`): its size and its step's cost. `cargo run --release -p kn-stress --example lattice --
//! <bays> [steps]`.

use std::time::Instant;

use kn_math::{DQuat, DVec3};
use kn_physics::{BodyDesc, JointDesc, JointKind, Material, Pose, Settings, Shape, World};
use kn_stress::lattice::{BRACE, CHORD, Lattice};
use kn_stress::rig::Rig;
use kn_units::{Radians, Seconds};

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let bays: u32 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(4);
    let steps: u32 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(120);
    let mut w = World::new(Settings { step: Seconds::new(1.0 / 240.0), substeps: 1, ..Settings::default() });
    // A fixed post and a head hinged to it about z, its hinge's stop holding the jib level.
    let post = BodyDesc::fixed(
        Shape::cuboid(DVec3::new(0.4, 2.0, 2.0)),
        Material::STEEL,
        Pose::at(DVec3::new(-0.6, 5.0, 0.0)),
    );
    let head = BodyDesc::dynamic(
        Shape::cuboid(DVec3::new(0.4, 1.6, 1.6)),
        Material::STEEL,
        Pose::at(DVec3::new(-0.2, 5.0, 0.0)),
    );
    let (Ok(post), Ok(head)) = (w.add_body(&post), w.add_body(&head)) else { return };
    w.set_group(post, 1);
    w.set_group(head, 1);
    let mut d = JointDesc::new(
        JointKind::Hinge { limits: Some([Radians::new(0.0), Radians::new(0.5)]) },
        DVec3::ZERO,
        DVec3::ZERO,
        DVec3::X,
    );
    let turn = DQuat::from_rotation_arc(DVec3::X, DVec3::Z);
    (d.anchor_parent, d.frame_parent, d.anchor_child, d.frame_child) =
        (DVec3::new(0.4, 0.0, 0.0), turn, DVec3::ZERO, turn);
    if w.add_joint(post, head, &d).is_err() {
        return;
    }
    let jib = Lattice { bays, bay: 1.5, width: 1.0, chord: CHORD, brace: BRACE, crossed: false };
    let mut rig = Rig::new(&mut w, 1);
    let Some(built) = jib.build(&mut rig, head, DVec3::new(0.0, 5.0, 0.0), (DVec3::X, DVec3::Y)) else { return };
    let loops = rig.loops;
    println!("{bays} bays: {} members, {} welds, {loops} closing loops", built.members, built.welds);
    let (mut sum, mut worst) = (0.0_f64, 0.0_f64);
    for n in 0..steps {
        let t = Instant::now();
        w.step();
        let ms = t.elapsed().as_secs_f64() * 1e3;
        if n > 0 {
            sum += ms;
            worst = worst.max(ms);
        }
    }
    println!("average {:.3} ms a step, worst {worst:.3}; faults {}", sum / f64::from(steps.max(2) - 1), w.faults());
    #[cfg(feature = "profile")]
    for (name, ms, calls) in kn_physics::profile::take() {
        println!("  {name:<16} {:10.3} ms total, {calls} calls, {:.4} ms a call", ms, ms / f64::from(calls.max(1)));
    }
}
