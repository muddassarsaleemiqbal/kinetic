//! Scene A on the shipping physics and on the implicit machine step's spike (P3), on this machine in one run
//! (`cargo run --release -p kn-stress --example implicit -- [steps] [passes]`): each one's physics a step on one
//! thread and on the pool, the hook and boom every second, and the joints' widest gaps.

use kn_stress::implicit::{Report, Settings, implicit, stock};

fn show(name: &str, r: &Report) {
    println!(
        "{name:<18} physics {:.3} ms a step (worst {:.3}), networks {:.3} ms; widest loop gap {:.2e} m, any joint {:.2e} m; \
         faults {:?}",
        r.physics_ms[0], r.physics_ms[1], r.networks_ms, r.loop_gap, r.any_gap, r.faults
    );
    if r.hash != 0 {
        println!("{:<18} final state hash {:016x}", "", r.hash);
    }
    if !r.note.is_empty() {
        println!("{:<18} {}", "", r.note);
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let steps: u64 = args.first().and_then(|s| s.parse().ok()).unwrap_or(2400);
    let passes: usize = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(4);
    let one = rayon::ThreadPoolBuilder::new().num_threads(1).build().ok();
    let stock1 = one.as_ref().and_then(|p| p.install(|| stock(steps, 1)));
    let threads = std::thread::available_parallelism().map_or(1, usize::from);
    let all = rayon::ThreadPoolBuilder::new().num_threads(threads).build().ok();
    let stock_n = all.as_ref().and_then(|p| p.install(|| stock(steps, 1)));
    let spike = implicit(steps, 1, Settings { passes, ..Settings::default() });
    println!("scene A x1, {steps} steps of 1/240 s; pool {threads} threads");
    for (name, r) in [("stock, 1 thread", &stock1), ("stock, pool", &stock_n), ("implicit, 1 thread", &spike)] {
        match r {
            Some(r) => show(name, r),
            None => println!("{name}: could not build"),
        }
    }
    if let (Some(a), Some(b)) = (&stock1, &spike) {
        println!("ratio, stock 1 thread / implicit: {:.2}", a.physics_ms[0] / b.physics_ms[0]);
        println!("   t (s)  hook stock  hook implicit  boom stock  boom implicit");
        for (x, y) in a.samples.iter().zip(&b.samples) {
            println!("{:>8.1} {:>11.4} {:>14.4} {:>11.3} {:>14.3}", x[0], x[1], y[1], x[2], y[2]);
        }
    }
}
