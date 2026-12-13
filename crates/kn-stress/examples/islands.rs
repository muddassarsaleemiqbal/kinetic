//! Physics plan P1 on scene B, the fleet or the pickups (`cargo run --release -p kn-stress --example islands --
//! [fleet|pickups] [frames] [machines, or the pickups' scale] [threads] [spacing m]`): the parts stepped as today,
//! one world and one stage, and as whole-frame island tasks joined when they may meet, each on the pool and on one
//! thread, in one run on one machine; and whether each part ends bit for bit the same. A small spacing makes
//! neighbours meet: then the joined islands are compared with today's whole stage.

use kn_stress::islands::{Report, SPACING, fleet, pickups};

/// A scene's run: its size, frames, seed and spacing.
type Run = fn(u32, u32, u64, f64) -> Report;

fn pool(threads: usize, f: impl FnOnce() -> Report + Send) -> Option<Report> {
    rayon::ThreadPoolBuilder::new().num_threads(threads).build().ok().map(|p| p.install(f))
}

fn main() {
    let mut args: Vec<String> = std::env::args().skip(1).collect();
    let rigs = args.first().is_some_and(|a| a == "pickups");
    if args.first().is_some_and(|a| a == "pickups" || a == "fleet") {
        args.remove(0);
    }
    let (apart, together): (Run, Run) =
        if rigs { (pickups::apart, pickups::together) } else { (fleet::apart, fleet::together) };
    let frames: u32 = args.first().and_then(|s| s.parse().ok()).unwrap_or(120);
    let n: u32 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(if rigs { 1 } else { 20 });
    let cores = std::thread::available_parallelism().map_or(1, usize::from);
    let threads: usize = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(cores);
    let spacing: f64 = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(if rigs { 14.0 } else { SPACING });
    let what = if rigs { "pickups at scale" } else { "machines" };
    println!("scene B: {n} {what}, {spacing} m apart, {frames} frames of four 1/240 s steps; pool {threads} threads");
    let runs = [
        ("today, 1 thread", pool(1, || together(n, frames, 1, spacing))),
        ("today, pool", pool(threads, || together(n, frames, 1, spacing))),
        ("islands, 1 thread", pool(1, || apart(n, frames, 1, spacing))),
        ("islands, pool", pool(threads, || apart(n, frames, 1, spacing))),
    ];
    for (name, r) in &runs {
        if let Some(r) = r {
            println!("{name:<18} {:.2} ms a frame (worst {:.2}); faults {}", r.frame_ms[0], r.frame_ms[1], r.faults);
        }
    }
    let [(_, Some(t1)), (_, Some(tn)), (_, Some(i1)), (_, Some(i_n))] = &runs else { return };
    let [count, joins, late, refused, last] = i_n.islands;
    println!(
        "islands at the end {count}; joined before a frame {joins} (the last before frame {last}), late {late}, refused {refused}"
    );
    println!("today, pool / islands, pool: {:.2}", tn.frame_ms[0] / i_n.frame_ms[0]);
    println!("islands, 1 thread / islands, pool: {:.2}", i1.frame_ms[0] / i_n.frame_ms[0]);
    let same = |a: &Report, b: &Report| a.machines.iter().zip(&b.machines).filter(|(x, y)| x == y).count();
    println!("machines bit for bit, today 1 thread vs pool: {}/{}", same(t1, tn), t1.machines.len());
    println!("islands bit for bit, 1 thread vs pool: {}/{}", same(i1, i_n), i1.machines.len());
    if usize::try_from(count).is_ok_and(|c| c == tn.machines.len()) {
        println!("machines bit for bit, today vs islands: {}/{}", same(tn, i_n), tn.machines.len());
    } else if count == 1 {
        println!("whole stage bit for bit, today vs the one joined island: {}", tn.whole == i_n.whole);
    }
}
