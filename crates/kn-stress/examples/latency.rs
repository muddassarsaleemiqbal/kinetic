//! The exact-latency gates (decisions §36): scene D with latency against without, and the fuzzer's circuits.
//! `cargo run --release -p kn-stress --example latency -- [grid steps] [scale] [circuits from] [circuits] [steps]`.

//! The allocator the game itself uses (`apps/kinetic`), so that this bench measures what ships: on the system's
//! allocator the big collapse reads 125.58 ms a step where it reads 104.84 here (decision §1698).
#[global_allocator]
static ALLOCATOR: mimalloc::MiMalloc = mimalloc::MiMalloc;

fn main() {
    let args: Vec<u64> = std::env::args().skip(1).filter_map(|a| a.parse().ok()).collect();
    let arg = |i: usize, d: u64| args.get(i).copied().unwrap_or(d);
    let (steps, scale) = (arg(0, 1440), u32::try_from(arg(1, 1)).unwrap_or(1));
    let g = kn_stress::gate::grid(scale, steps);
    println!(
        "grid x{scale}, {} steps: trips {:?}, breakers differ at {:?}, worst element difference {:.3e} A (step {}), \
         the unchanged core's own correction: quiet steps {:.3e} A, a second solve {:.3e} A (step {}); part-steps \
         skipped {}, check misses {}",
        g.steps, g.trips, g.breakers_differ, g.worst.0, g.worst.1, g.correction, g.own.0, g.own.1, g.skipped, g.misses
    );
    let f = kn_stress::gate::circuits(arg(2, 200_000), arg(3, 300), u32::try_from(arg(4, 240)).unwrap_or(240));
    println!(
        "circuits: {} run, {} identical, worst element difference {:.3e} A (seed {}), check misses {}",
        f.circuits, f.identical, f.worst.0, f.worst.1, f.misses
    );
    for (seed, what) in &f.failed {
        println!("  both failed, seed {seed}: {what}");
    }
    for (seed, what) in &f.disagree {
        println!("  ONE failed, seed {seed}: {what}");
    }
}
