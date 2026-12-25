//! Steps scenes and prints each one's state hash, on the pool and on one thread, for checking that a change leaves
//! the results bit for bit as they were. `cargo run --release -p kn-stress --example hash -- <scene|all> [scale]
//! [steps]`.

use kn_stress::Kind;
use kn_stress::bench::determinism;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let pick = args.first().map_or("all", String::as_str);
    let kinds: Vec<Kind> = if pick == "all" { Kind::ALL.to_vec() } else { Kind::by_name(pick).into_iter().collect() };
    let scale: u32 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(1);
    let steps: u32 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(10);
    for kind in kinds {
        let t = std::time::Instant::now();
        let [one, wide] = determinism(kind, scale, 1, steps);
        let same = if one.is_some() && one == wide { "same" } else { "DIFFERENT" };
        println!(
            "{:<12} x{scale} {steps} steps: pool {wide:x?} one {one:x?} {same} ({:.1} s)",
            kind.name(),
            t.elapsed().as_secs_f64()
        );
    }
}
