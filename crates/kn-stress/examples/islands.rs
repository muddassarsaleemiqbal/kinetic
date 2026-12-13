//! Physics plan P1's spike on scene B, the fleet (`cargo run --release -p kn-stress --example islands -- [frames]
//! [machines] [threads]`): the machines stepped as today, one world and one stage, and as whole-frame island tasks, each on
//! the pool and on one thread, in one run on one machine; and whether each machine ends bit for bit the same.

use kn_stress::islands::{Report, apart, together};

fn pool(threads: usize, f: impl FnOnce() -> Report + Send) -> Option<Report> {
    rayon::ThreadPoolBuilder::new().num_threads(threads).build().ok().map(|p| p.install(f))
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let frames: u32 = args.first().and_then(|s| s.parse().ok()).unwrap_or(120);
    let n: u32 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(20);
    let cores = std::thread::available_parallelism().map_or(1, usize::from);
    let threads: usize = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(cores);
    println!("scene B: {n} machines, {frames} frames of four 1/240 s steps; pool {threads} threads");
    let runs = [
        ("today, 1 thread", pool(1, || together(n, frames, 1))),
        ("today, pool", pool(threads, || together(n, frames, 1))),
        ("islands, 1 thread", pool(1, || apart(n, frames, 1))),
        ("islands, pool", pool(threads, || apart(n, frames, 1))),
    ];
    for (name, r) in &runs {
        if let Some(r) = r {
            println!("{name:<18} {:.2} ms a frame (worst {:.2}); faults {}", r.frame_ms[0], r.frame_ms[1], r.faults);
        }
    }
    let [(_, Some(t1)), (_, Some(tn)), (_, Some(i1)), (_, Some(i_n))] = &runs else { return };
    println!("today, pool / islands, pool: {:.2}", tn.frame_ms[0] / i_n.frame_ms[0]);
    println!("islands, 1 thread / islands, pool: {:.2}", i1.frame_ms[0] / i_n.frame_ms[0]);
    let same = |a: &Report, b: &Report| a.machines.iter().zip(&b.machines).filter(|(x, y)| x == y).count();
    println!("machines bit for bit, today 1 thread vs pool: {}/{}", same(t1, tn), t1.machines.len());
    println!("machines bit for bit, islands 1 thread vs pool: {}/{}", same(i1, i_n), i1.machines.len());
    println!("machines bit for bit, today vs islands: {}/{}", same(tn, i_n), tn.machines.len());
}
