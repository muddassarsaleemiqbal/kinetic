//! Steps scene I, its train laid `lift` metres higher (0 as built), and writes every body's pose and velocity after
//! each step to a file, as little-endian doubles (position 3, rotation 4, velocity 3, angular velocity 3, body by
//! body, step by step): for comparing two builds' trajectories against a rounding's lift (decisions §34).
//! `cargo run --release -p kn-stress --example trace -- <steps> <file> [lift]`.

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let steps: u32 = args.first().and_then(|s| s.parse().ok()).unwrap_or(240);
    let Some(file) = args.get(1) else { return };
    let lift: f64 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(0.0);
    let mut scene = kn_stress::vehicle_lifted(1, 1, lift);
    let mut out: Vec<u8> = Vec::new();
    for _ in 0..steps {
        kn_stress::Scene::step(&mut scene);
        let w = &kn_stress::Scene::stage(&scene).world;
        for b in w.bodies() {
            let (Some(p), Some((v, om))) = (w.pose(b), w.velocity(b)) else { continue };
            let q = p.rotation;
            for x in [p.position.x, p.position.y, p.position.z, q.x, q.y, q.z, q.w, v.x, v.y, v.z, om.x, om.y, om.z] {
                out.extend(x.to_le_bytes());
            }
        }
    }
    if let Err(e) = std::fs::write(file, out) {
        println!("could not write {file}: {e}");
    }
}
