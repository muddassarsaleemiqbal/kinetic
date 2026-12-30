//! The stress bench (`just stress [scene] [scales] [frames] [cap seconds] [warm-up frames]`): every scene, or one by name, at each
//! scale, against its budget; the scaling ratios; the determinism hashes at the pool's width and at one thread; the
//! machine's load and each scene's memory; and the results as JSON in `target/stress.json`.
//!
//! `just stress` runs every scene at 1, 2, 4 and 8 times; `just stress c 1,2 240 60` runs scene C at 1 and 2 times
//! for 240 frames, at most 60 s each; `just stress b-fleet 1 10 0 10` runs ten frames of scene B's fleet after ten
//! to settle, with no cap. `just stress hundred` runs the ×100 tier (`Kind::HUNDREDFOLD`), each scene at the scale that is
//! 100 times the first game's biggest. By default a run is 600 frames (10 s), at most 180 s, and the determinism check up to 2,400
//! steps: scene A faulted at every step from 4.3 s while a 120-frame window read clean (round 22). A run with a fault
//! (a tree's motion not integrated, a failed or unconverged network solve) misses its budget; the widest loop joint
//! gap over the run is printed. Scenes G and I run at least the frames their events need (`Kind::event_frames`). A scale whose estimated memory passes 6 GB is not built; its estimate is
//! reported instead.

//! The allocator the game itself uses (`apps/kinetic`), so that this bench measures what ships: on the system's
//! allocator the big collapse reads 125.58 ms a step where it reads 104.84 here (decision §1698).
#[global_allocator]
static ALLOCATOR: mimalloc::MiMalloc = mimalloc::MiMalloc;

use kn_stress::Kind;
use kn_stress::bench::{Measure, Run, determinism, measure, resident_mb, verdict};

/// Memory a scale may be estimated to need before it is skipped, MB.
const MEMORY_LIMIT_MB: f64 = 6_000.0;

fn load() -> String {
    std::process::Command::new("sysctl")
        .args(["-n", "vm.loadavg"])
        .output()
        .ok()
        .and_then(|o| String::from_utf8(o.stdout).ok())
        .map_or_else(|| "unknown".to_owned(), |s| s.trim().trim_matches(['{', '}']).trim().to_owned())
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let pick = args.first().map_or("all", String::as_str);
    let given: Option<Vec<u32>> = args.get(1).map(|s| s.split(',').filter_map(|x| x.parse().ok()).collect());
    let runs: Vec<(Kind, Vec<u32>)> = if pick == "hundred" {
        Kind::HUNDREDFOLD.map(|(kind, scale)| (kind, vec![scale])).to_vec()
    } else {
        let kinds = if pick == "all" { Kind::ALL.to_vec() } else { Kind::by_name(pick).into_iter().collect() };
        kinds.into_iter().map(|k| (k, given.clone().unwrap_or_else(|| vec![1, 2, 4, 8]))).collect()
    };
    let frames: u32 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(600);
    let cap: f64 = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(180.0);
    let warm: u32 = args.get(4).and_then(|s| s.parse().ok()).unwrap_or(0);
    let threads = rayon::current_num_threads();
    println!("load before: {} | threads {threads} | {frames} frames a run after {warm}, at most {cap} s", load());
    let mut all: Vec<(Measure, Vec<kn_stress::bench::Line>)> = Vec::new();
    for (kind, scales) in runs {
        let mut first: Option<Measure> = None;
        let mut stuck = false;
        for &k in &scales {
            if stuck {
                println!("{:<13} x{k}: skipped, a smaller scale could not run two frames in {cap} s", kind.name());
                continue;
            }
            let base = resident_mb();
            let estimate = first.as_ref().map(|m| (m.memory_mb[1] - base).max(0.0) * f64::from(k));
            if let Some(e) = estimate.filter(|&e| e > MEMORY_LIMIT_MB) {
                println!("{:<13} x{k}: skipped, about {e:.0} MB estimated from x1", kind.name());
                continue;
            }
            let m = measure(kind, k, 1, Run { frames, cap_s: cap, warm });
            let lines = verdict(kind, &m);
            stuck = m.capped && m.frames < 2;
            print_measure(&m, &lines, first.as_ref());
            if first.is_none() {
                first = Some(m.clone());
            }
            all.push((m, lines));
        }
        // As many steps as one thread can run in about the cap (taken as ten times slower than the pool).
        let steps = first.as_ref().map_or(0, |m| {
            let per_step = m.frame_ms[0] / f64::from(m.steps_per_frame.max(1)) * 10.0;
            let fit = if cap > 0.0 { cap } else { 60.0 } * 1e3 / per_step.max(1e-6);
            let mut n = 2;
            while f64::from(n + 1) <= fit && n < 2400 {
                n += 1;
            }
            n
        });
        // At the first scale run: x1, unless only others were asked for.
        let k = scales.first().copied().unwrap_or(1);
        let [one, wide] = determinism(kind, k, 1, steps);
        let same = one.is_some() && one == wide;
        println!(
            "  determinism x{k}, {steps} steps: {threads} threads {wide:x?}, 1 thread {one:x?} {}",
            if same { "same" } else { "DIFFERENT" }
        );
    }
    println!("load after: {}", load());
    let json: Vec<serde_json::Value> =
        all.iter().map(|(m, l)| serde_json::json!({ "measure": m, "budget": l })).collect();
    let out = serde_json::json!({ "load": load(), "threads": threads, "frames": frames, "runs": json });
    if let Ok(text) = serde_json::to_string_pretty(&out) {
        let _ = std::fs::create_dir_all("target");
        if std::fs::write("target/stress.json", text).is_ok() {
            println!("written target/stress.json");
        }
    }
}

fn print_measure(m: &Measure, lines: &[kn_stress::bench::Line], first: Option<&Measure>) {
    let [b, j, l, n, e, nets] = m.size;
    let [parts, real] = m.moving;
    println!(
        "{:<13} x{}: {b} bodies ({parts} moving parts), {j} joints ({real} real, {l} loops), {n} nodes, {e} elements in {nets} networks; built {:.0} ms, first frame {:.1} ms; {} frames{}; {:.0}/{:.0} MB",
        m.scene,
        m.scale,
        m.build_ms,
        m.first_ms,
        m.frames,
        if m.capped { " (capped)" } else { "" },
        m.memory_mb[0],
        m.memory_mb[1]
    );
    for line in lines {
        let mark = if line.pass { "ok  " } else { "MISS" };
        println!("    {mark} {:<22} {}", line.what, line.describe());
    }
    let [p, nw, c, ctl] = m.split_ms;
    println!(
        "    frame by solver: physics {p:.3}, networks {nw:.3}, coupling {c:.3}, controls {ctl:.3} ms; worst frame {:.3} ms",
        m.frame_ms[1]
    );
    if let Some(f) = first.filter(|f| f.scale != m.scale) {
        let ratio = m.frame_ms[0] / f.frame_ms[0].max(1e-9);
        println!(
            "    scaling: x{} / x{} = {ratio:.2} (linear would be {})",
            m.scale,
            f.scale,
            m.scale / f.scale.max(1)
        );
    }
    let [faults, fails, unconv, unsettled] = m.faults;
    let [short, singular, refused] = m.folds;
    println!(
        "    faults {faults}, failed solves {fails}, unconverged {unconv}, unsettled contacts {unsettled}, short-stepped \
         {short}, singular {singular}, refused {refused}; widest loop gap {:.2e} m; hash {}; {}",
        m.loop_gap, m.hash, m.status
    );
    let slowest: Vec<String> = m.slowest.iter().map(|(i, t)| format!("{i}: {t:.2}")).collect();
    println!("    slowest frames (index: ms): {}", slowest.join(", "));
}
