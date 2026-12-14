//! Steps one scene for a long run and prints, every `every` steps, its faults, its widest open loop joint, its
//! kinetic energy and its fastest-turning body: for finding when and where a scene goes wrong past the bench's
//! window. `cargo run --release -p kn-stress --example watch -- <scene> [steps] [every] [from] [bodies] [joints]`,
//! printing every step from step `from` on, and the velocities of the bodies and the motion of the joints listed by
//! number (comma-separated).

use kn_stress::Kind;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(kind) = args.first().and_then(|s| Kind::by_name(s)) else { return };
    let steps: u64 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(2400);
    let every: u64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(40).max(1);
    let from: u64 = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(u64::MAX);
    let list = |i: usize| -> Vec<usize> {
        args.get(i).map(|s| s.split(',').filter_map(|x| x.parse().ok()).collect()).unwrap_or_default()
    };
    let (bodies, joints) = (list(4), list(5));
    let mut scene = kn_stress::build(kind, 1, 1);
    let (mut split, mut most) = (0_u64, 0_usize);
    for n in 1..=steps {
        scene.step();
        let sub = scene.stages().into_iter().map(|s| s.world.substeps_last()).max().unwrap_or(0);
        if sub > 1 {
            split += 1;
            most = most.max(sub);
            if from == u64::MAX - 1 {
                println!("{n} split {sub}");
            }
        }
        if n % every != 0 && n < from {
            continue;
        }
        let Some(stage) = scene.stages().into_iter().next() else { continue };
        let w = &stage.world;
        let fastest = w
            .bodies()
            .filter_map(|b| w.velocity(b).map(|(_, om)| (om.length(), b)))
            .fold((0.0, None), |a, (s, b)| if s > a.0 { (s, Some(b)) } else { a });
        let (joint, gap) = w.worst_loop_gap().map_or((None, 0.0), |(j, g)| (Some(j), g.value()));
        let ends = joint.and_then(|j| w.joint_bodies(j));
        println!(
            "{n} faults {} gap {gap:.3e} m at {joint:?} {ends:?} ke {:.1} J fastest {:.2} rad/s {:?} substeps {}",
            w.faults(),
            w.kinetic_energy().value(),
            fastest.0,
            fastest.1,
            w.substeps_last()
        );
        for b in w.bodies().filter(|b| bodies.iter().any(|&i| format!("{b:?}") == format!("BodyId({i})"))) {
            println!("    {b:?} {:?} {:?}", w.velocity(b), w.pose(b).map(|p| p.position));
        }
        for j in w.joints().filter(|j| joints.iter().any(|&i| format!("{j:?}") == format!("JointId({i})"))) {
            println!("    {j:?} {:?} {:?}", w.joint_motion(j), w.joint_load(j));
        }
    }
    println!("{} steps split of {steps}, at most {most} substeps", split);
}
