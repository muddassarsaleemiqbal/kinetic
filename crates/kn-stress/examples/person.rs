//! The person stress bench (`cargo run --release -p kn-stress --example person [scene] [scales] [frames] [warm-up
//! frames]`): each person scene (P1–P5, `person.md` §5), or one by name, at each scale, against its person budget;
//! the parts (controllers, the bodies' step, the crowd); what happened (laps, falls, the crowd's level changes); the
//! process's memory; the 8×/1× ratio; and the hashes on one thread and ten. By default 600 frames (10 s) after 60.

use kn_stress::person::PersonKind;
use kn_stress::person::bench::{determinism, measure};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let pick = args.first().map_or("all", String::as_str);
    let kinds: Vec<PersonKind> =
        if pick == "all" { PersonKind::ALL.to_vec() } else { PersonKind::by_name(pick).into_iter().collect() };
    let scales: Vec<u32> =
        args.get(1).map_or_else(|| vec![1, 2, 4, 8], |s| s.split(',').filter_map(|x| x.parse().ok()).collect());
    let frames: u32 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(600);
    let warm: u32 = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(60);
    println!("threads {} | {frames} frames after {warm}", rayon::current_num_threads());
    for kind in kinds {
        let b = kind.budget();
        let mut first = None;
        for &scale in &scales {
            let Some(m) = measure(kind, scale, warm, frames) else {
                println!("{} x{scale}: could not be built", kind.name());
                continue;
            };
            let allowed = match scale {
                1 => b.average,
                2 => b.scaled[0],
                4 => b.scaled[1],
                8 => b.scaled[2],
                _ => f64::INFINITY,
            };
            let worst = if scale == 1 { format!(" (worst allowed {:.2})", b.worst) } else { String::new() };
            let pass = m.average <= allowed && (scale != 1 || m.worst <= b.worst);
            let t = m.tally;
            let mb = |x: Option<f64>| x.map_or_else(|| "?".to_owned(), |v| format!("{v:.0}"));
            println!(
                "{} x{scale}: person avg {:.3} ms (allowed {allowed:.2}), worst {:.3} ms{worst}; controllers {:.3}, \
                 bodies' step {:.3}, crowd {:.3} ms avg; {} full bodies, {} laps, {} falls, {} level changes; \
                 memory {} MB built, {} MB after; finite {}; hash {:016x}; {}",
                kind.name(),
                m.average,
                m.worst,
                m.split.control,
                m.split.physics,
                m.split.crowd,
                t.full,
                t.laps,
                t.falls,
                t.changes,
                mb(m.memory[0]),
                mb(m.memory[1]),
                m.finite,
                m.hash,
                if pass { "PASS" } else { "OVER" },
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
                    if r <= b.ratio { "PASS" } else { "OVER" }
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
