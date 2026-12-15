//! Steps the fleet's machines one at a time, each on this thread, and prints every frame in a window where one
//! machine's frame took longest: its time, its networks' share, and its solve's and commit's Newton work (for
//! finding which machine and which solve make a slow frame, decisions §44).
//! `cargo run --release -p kn-stress --example islandnet -- [frames] [from] [machines]`.

use std::time::Instant;

use kn_math::DVec3;
use kn_stress::implicit::scene::ImplicitIsland;

fn main() {
    let args: Vec<u32> = std::env::args().skip(1).filter_map(|a| a.parse().ok()).collect();
    let frames = args.first().copied().unwrap_or(600);
    let from = args.get(1).copied().unwrap_or(0);
    let machines = args.get(2).copied().unwrap_or(20);
    let mut islands: Vec<ImplicitIsland> = (0..machines)
        .filter_map(|m| {
            let origin = DVec3::new(f64::from(m % 5) * 30.0, 0.0, f64::from(m / 5) * 30.0);
            ImplicitIsland::build(origin, 1, 1 + m, 1_u64.wrapping_add(u64::from(m)), 1)
        })
        .collect();
    for f in 0..frames {
        let mut worst = (0.0, 0usize, 0.0, String::new());
        let mut total = 0.0;
        let mut most = (0u32, 0usize);
        let mut frame_iters = 0u32;
        for (i, isl) in islands.iter_mut().enumerate() {
            let start = Instant::now();
            let mut net = 0.0;
            let mut notes = String::new();
            let mut iters = 0u32;
            for s in 0..4 {
                let before = (isl.coupled().short_stepped, isl.coupled().net.report());
                let split = isl.step_once();
                net += split.networks;
                let c = isl.coupled();
                let r = c.last;
                let after = c.net.report();
                iters += after.iterations;
                if r.iterations > 8 || r.substeps > 0 || after.substeps > before.1.substeps || after.iterations > 8 {
                    notes.push_str(&format!(
                        " [s{s} solve it {} sub {} gave {} | commit it {} sub {} res {:.1e}]",
                        r.iterations, r.substeps, r.gave_up, after.iterations, after.substeps, after.residual
                    ));
                }
            }
            let ms = start.elapsed().as_secs_f64() * 1e3;
            frame_iters += iters;
            if iters > most.0 {
                most = (iters, i);
            }
            total += ms;
            if ms > worst.0 {
                worst = (ms, i, net, notes);
            }
        }
        if f >= from {
            println!(
                "frame {f}: all {total:.2} ms; slowest machine {} {:.2} ms (networks {:.2}); newton {frame_iters}, most {} on machine {}{}",
                worst.1, worst.0, worst.2, most.0, most.1, worst.3
            );
        }
    }
}
