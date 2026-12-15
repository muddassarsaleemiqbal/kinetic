//! The stress bench under the background-load harness (`cargo run --release -p kn-loadbench --bin stress-load --
//! [scenes] [scales] [frames] [cap seconds] [warm-up frames]`, the stress bench's arguments, the scenes a comma list): each scene and scale run
//! idle, then with the rest of the frame stood in for ([`kn_loadbench::STANDINS`]), on the simulation's pool as the
//! thread plan makes it (three user-interactive threads and five utility ones, `docs/design/rendering.md` §3.5). The
//! budgets are judged under load (`docs/PLAN.md` §17.3); the idle time is shown beside it.

use kn_loadbench::{Harness, STANDINS, classes, plan_pool, planned};
use kn_stress::Kind;
use kn_stress::bench::{Measure, Run, measure, verdict};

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
            let runs: Vec<Measure> = (0..RUNS).map(|_| measure(kind, k, 1, run)).collect();
            for s in load.finish() {
                let worked = s.worked.map_or_else(|| "unknown".to_owned(), |w| format!("{w:.3}"));
                println!("    stand-in {:<12} worked {worked} of a core, set {:.3}", s.name, s.set);
            }
            let Some(work) = work_of(&runs) else { continue };
            let jitter = runs.iter().map(|m| m.frame_ms[1]).fold(0.0, f64::max);
            println!(
                "{:<13} x{k}: frame {:.3} ms (work peak {:.3}, worst of any run {jitter:.3}) under load, {:.3} (worst \
                 {:.3}) idle; step {:.3} (work peak {:.3}) / {:.3} ms; physics {:.3} / {:.3} ms a frame",
                kind.name(),
                work.frame_ms[0],
                work.frame_ms[1],
                idle.frame_ms[0],
                idle.frame_ms[1],
                work.world_step_ms[0],
                work.world_step_ms[1],
                idle.world_step_ms[0],
                work.split_ms[0],
                idle.split_ms[0],
            );
            for m in &runs {
                let slowest: Vec<String> = m.slowest.iter().map(|(i, t)| format!("{i}: {t:.2}")).collect();
                println!("    slowest frames of a run under load (index: ms): {}", slowest.join(", "));
            }
            for line in verdict(kind, &work) {
                let mark = if line.pass { "ok  " } else { "MISS" };
                println!("    {mark} {:<28} {}, under load (work peak of {RUNS} runs)", line.what, line.describe());
            }
        }
    }
}

/// Runs a scene takes under load: the least of each frame over them is its work, the system's pauses left out
/// (decisions §58).
const RUNS: usize = 3;

/// The least of each item over `lists` (as far as the shortest goes).
fn least(lists: &[&[f64]]) -> Vec<f64> {
    let n = lists.iter().map(|l| l.len()).min().unwrap_or(0);
    (0..n).map(|i| lists.iter().filter_map(|l| l.get(i)).copied().fold(f64::INFINITY, f64::min)).collect()
}

/// The runs' work: the first run with its average frame and step the runs' mean, and its worst frame and step the
/// worst of each one's least over the runs (the first frame left out, as a run's worst leaves it), so that a pause the
/// system put on one run alone does not count; a fault in any run is kept, and a topology hitch is the least of the
/// runs' (the same switching in each). The scene is deterministic: frame `k` does the same work in every run.
fn work_of(runs: &[Measure]) -> Option<Measure> {
    let first = runs.first()?;
    let count = f64::from(u32::try_from(runs.len()).unwrap_or(1).max(1));
    let mean = |f: fn(&Measure) -> f64| runs.iter().map(f).sum::<f64>() / count;
    let frames: Vec<&[f64]> = runs.iter().map(|m| m.each_frame.as_slice()).collect();
    let steps: Vec<&[f64]> = runs.iter().map(|m| m.each_step.as_slice()).collect();
    let peak = |v: &[f64]| v.iter().copied().fold(0.0, f64::max);
    let lf = least(&frames);
    let mut w = first.clone();
    w.frame_ms = [mean(|m| m.frame_ms[0]), peak(lf.get(1..).unwrap_or(&[]))];
    w.world_step_ms = [mean(|m| m.world_step_ms[0]), peak(&least(&steps))];
    w.network_step_ms[0] = mean(|m| m.network_step_ms[0]);
    w.split_ms[0] = mean(|m| m.split_ms[0]);
    w.hitch_ms = runs.iter().filter_map(|m| m.hitch_ms).reduce(f64::min);
    for m in runs {
        for (a, b) in w.faults.iter_mut().zip(m.faults) {
            *a = (*a).max(b);
        }
    }
    Some(w)
}
