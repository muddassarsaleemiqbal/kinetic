//! Steps scenes and prints, at every step, the full-state hash (`Scene::hash`: the world's and the networks' whole
//! state) and a hash of every load the world reports (body loads, joint loads, rope tensions), for checking that a
//! change leaves every step bit for bit as it was, on one thread and on many.
//! `cargo run --release -p kn-stress --example audit -- <scene[,scene…]|all> [steps] [one]`: `one` runs on a
//! one-thread pool, else on the global pool. Each scene ends with the parts its networks skipped (exact latency),
//! summed over every step: a deterministic count.

use kn_stress::{Hasher, Kind};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let pick = args.first().map_or("all", String::as_str);
    let kinds: Vec<Kind> =
        if pick == "all" { Kind::ALL.to_vec() } else { pick.split(',').filter_map(Kind::by_name).collect() };
    let steps: u32 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(1200);
    let one = args.get(2).is_some_and(|s| s == "one");
    for kind in kinds {
        if one {
            match rayon::ThreadPoolBuilder::new().num_threads(1).build() {
                Ok(pool) => pool.install(|| audit(kind, steps)),
                Err(e) => eprintln!("no one-thread pool: {e}"),
            }
        } else {
            audit(kind, steps);
        }
    }
}

fn audit(kind: Kind, steps: u32) {
    let mut scene = kn_stress::build(kind, 1, 1);
    let mut loads = Vec::new();
    let mut skipped = 0_usize;
    for i in 1..=steps {
        scene.step();
        let mut forces = Hasher::default();
        for stage in scene.stages() {
            let w = &stage.world;
            let index = w.load_index();
            for b in w.bodies() {
                w.indexed_loads(&index, b, &mut loads);
                forces.u64(u64::try_from(loads.len()).unwrap_or(u64::MAX));
                for l in &loads {
                    forces.vec(l.at);
                    forces.vec(l.force);
                    forces.vec(l.moment);
                }
            }
            for j in w.joints() {
                if let Some(l) = w.joint_load(j) {
                    forces.vec(l.force);
                    forces.vec(l.moment);
                }
            }
            for r in w.ropes() {
                for s in 0..w.rope_spans(r) {
                    forces.f64(w.rope_tension(r, s).map_or(f64::NAN, |t| t.value()));
                }
            }
            skipped += stage.nets.iter().map(|n| n.net.skipped_parts()).sum::<usize>()
                + stage.ac.iter().map(|n| n.net.skipped_parts()).sum::<usize>();
        }
        println!("{} {i} {:016x} {:016x}", kind.name(), scene.hash(), forces.finish());
    }
    println!("{} skipped parts over {steps} steps: {skipped}", kind.name());
}
