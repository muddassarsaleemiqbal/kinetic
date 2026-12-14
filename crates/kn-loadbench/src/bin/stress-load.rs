//! The stress bench under the background-load harness (`cargo run --release -p kn-loadbench --bin stress-load --
//! [scenes] [scales] [frames] [cap seconds] [warm-up frames]`, the stress bench's arguments, the scenes a comma list): each scene and scale run
//! idle, then with the rest of the frame stood in for ([`kn_loadbench::STANDINS`]), on the simulation's pool as the
//! thread plan makes it (three user-interactive threads and five utility ones, `docs/design/rendering.md` §3.5). The
//! budgets are judged under load (`docs/PLAN.md` §17.3); the idle time is shown beside it.

use kn_loadbench::{Harness, STANDINS, classes, plan_pool, planned};
use kn_stress::Kind;
use kn_stress::bench::{Run, measure, verdict};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let pick = args.first().map_or("all", String::as_str);
    let kinds: Vec<Kind> =
        if pick == "all" { Kind::ALL.to_vec() } else { pick.split(',').filter_map(Kind::by_name).collect() };
    let scales: Vec<u32> =
        args.get(1).map_or_else(|| vec![1], |s| s.split(',').filter_map(|x| x.parse().ok()).collect());
    let frames: u32 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(120);
    let cap: f64 = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(60.0);
    let warm: u32 = args.get(4).and_then(|s| s.parse().ok()).unwrap_or(0);
    match plan_pool(3, 5) {
        Some(classes) => println!("simulation pool: 3 hot + 5 cold threads, classes {classes:?}"),
        None => println!("simulation pool: the global pool was already made; its classes are unknown"),
    }
    let names: Vec<&str> = STANDINS.iter().map(|s| s.name).collect();
    println!("stand-ins under load: {names:?}");
    let run = Run { frames, cap_s: cap, warm };
    for kind in kinds {
        for &k in &scales {
            // The pool the scene's steps take, as the thread plan has it (the round 17 review, finding 3).
            let seen = kn_stress::build(kind, k, 1)
                .stages()
                .first()
                .map_or_else(|| kn_physics::World::default().on_step_pool(classes), |s| s.world.on_step_pool(classes));
            let plan: Vec<_> = (0..seen.len()).map(|i| cfg!(target_os = "macos").then(|| planned(i))).collect();
            let pool = if seen == plan { "as planned" } else { "NOT AS PLANNED" };
            println!("{:<13} x{k}: steps on {} threads {pool}, classes {seen:?}", kind.name(), seen.len());
            let idle = measure(kind, k, 1, run);
            let load = Harness::start(&STANDINS);
            let loaded = measure(kind, k, 1, run);
            for s in load.finish() {
                let worked = s.worked.map_or_else(|| "unknown".to_owned(), |w| format!("{w:.3}"));
                println!("    stand-in {:<12} worked {worked} of a core, set {:.3}", s.name, s.set);
            }
            println!(
                "{:<13} x{k}: frame {:.3} ms (worst {:.3}) under load, {:.3} (worst {:.3}) idle; step {:.3} / {:.3} ms; \
                 physics {:.3} / {:.3} ms a frame",
                kind.name(),
                loaded.frame_ms[0],
                loaded.frame_ms[1],
                idle.frame_ms[0],
                idle.frame_ms[1],
                loaded.world_step_ms[0],
                idle.world_step_ms[0],
                loaded.split_ms[0],
                idle.split_ms[0],
            );
            for line in verdict(kind, &loaded) {
                let mark = if line.pass { "ok  " } else { "MISS" };
                println!("    {mark} {:<28} {}, under load", line.what, line.describe());
            }
        }
    }
}
