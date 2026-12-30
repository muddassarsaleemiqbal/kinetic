//! The terrain stress bench (`just stress-terrain [scene] [scales] [frames] [warm-up frames]`): each terrain scene
//! (T1–T6, `terrain.md` §7), or one by name, at each scale, against its terrain-only budget; the ledger checked
//! every frame; the 8×/1× ratio; and the hashes on one thread and ten. By default 600 frames (10 s) after 60.

//! The allocator the game itself uses (`apps/kinetic`), so that this bench measures what ships: on the system's
//! allocator the big collapse reads 125.58 ms a step where it reads 104.84 here (decision §1698).
#[global_allocator]
static ALLOCATOR: mimalloc::MiMalloc = mimalloc::MiMalloc;

use kn_stress::terrain::TerrainKind;
use kn_stress::terrain::bench::{determinism, measure};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let pick = args.first().map_or("all", String::as_str);
    let kinds: Vec<TerrainKind> =
        if pick == "all" { TerrainKind::ALL.to_vec() } else { TerrainKind::by_name(pick).into_iter().collect() };
    let scales: Vec<u32> =
        args.get(1).map_or_else(|| vec![1, 2, 4, 8], |s| s.split(',').filter_map(|x| x.parse().ok()).collect());
    let frames: u32 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(600);
    let warm: u32 = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(60);
    println!("threads {} | {frames} frames after {warm}", rayon::current_num_threads());
    for kind in kinds {
        let b = kind.budget();
        let mut first = None;
        for &scale in &scales {
            let m = measure(kind, scale, warm, frames);
            let allowed = match scale {
                1 => b.average,
                2 => b.scaled[0],
                4 => b.scaled[1],
                8 => b.scaled[2],
                _ => f64::INFINITY,
            };
            let worst = if scale == 1 { format!(" (worst allowed {:.2})", b.worst) } else { String::new() };
            let pass = m.average <= allowed && (scale != 1 || m.worst <= b.worst) && m.unbalanced == 0;
            println!(
                "{} x{scale}: terrain avg {:.3} ms (allowed {allowed:.2}), worst {:.3} ms{worst}; physics avg {:.3} ms; \
                 dug {:.2} t; ledger {}; hash {:016x}; {}",
                kind.name(),
                m.average,
                m.worst,
                m.physics,
                f64::from(u32::try_from(m.dug / 1_600_000).unwrap_or(u32::MAX)) / 1000.0,
                if m.unbalanced == 0 { "exact".to_owned() } else { format!("off on {} frames", m.unbalanced) },
                m.hash,
                if pass { "PASS" } else { "FAIL" },
            );
            if scale == 1 {
                first = Some(m.average);
            }
            if scale == 8
                && let Some(one) = first
            {
                let r = m.average / one;
                println!(
                    "{} ratio x8/x1 {r:.2} (allowed {:.1}): {}",
                    kind.name(),
                    b.ratio,
                    if r <= b.ratio { "PASS" } else { "FAIL" }
                );
            }
        }
        let [one, ten] = determinism(kind, 1, frames.min(600));
        println!(
            "{} hashes 1 thread {one:016x?}, 10 threads {ten:016x?}: {}",
            kind.name(),
            if one == ten && one.is_some() { "same" } else { "DIFFER" }
        );
    }
}
