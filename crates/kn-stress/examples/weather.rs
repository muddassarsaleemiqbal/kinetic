//! The weather stress bench (`cargo run --release -p kn-stress --example weather [scene] [scales] [frames]
//! [warm-up frames]`): each weather scene (W1–W5, `weather.md` §5), or one by name, at each scale, against its
//! weather-only budget; what lightning did to the town; the boom tips' wind; the 8×/1× ratio; and the hashes on one
//! thread and ten. By default 600 frames (10 s) after 60; W4 skips a day a frame, so it runs one frame.

use kn_stress::weather::WeatherKind;
use kn_stress::weather::bench::{determinism, measure};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let pick = args.first().map_or("all", String::as_str);
    let kinds: Vec<WeatherKind> =
        if pick == "all" { WeatherKind::ALL.to_vec() } else { WeatherKind::by_name(pick).into_iter().collect() };
    let scales: Vec<u32> =
        args.get(1).map_or_else(|| vec![1, 2, 4, 8], |s| s.split(',').filter_map(|x| x.parse().ok()).collect());
    let frames: u32 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(600);
    let warm: u32 = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(60);
    println!("threads {} | {frames} frames after {warm}", rayon::current_num_threads());
    for kind in kinds {
        let b = kind.budget();
        let (frames, warm) = if kind == WeatherKind::Skip { (frames.min(1), 0) } else { (frames, warm) };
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
            let pass = m.average <= allowed && (scale != 1 || m.worst <= b.worst);
            let t = m.tally;
            println!(
                "{} x{scale}: weather avg {:.3} ms (allowed {allowed:.2}), worst {:.3} ms{worst}; physics {:.3}, \
                 terrain {:.3}, networks {:.3}, offshore {:.3} ms avg; worst frame {:.2} ms; strikes {} (lines {}, cranes {}): \
                 {} flashovers, {} clamped, {} arresters failed, {} trips; boom tip up to {:.1} m/s; hash {:016x}; {}",
                kind.name(),
                m.average,
                m.worst,
                m.physics,
                m.terrain,
                m.grid,
                m.offshore,
                m.total_worst,
                t.strikes,
                t.on_lines,
                t.on_cranes,
                t.flashovers,
                t.clamped,
                t.failed,
                m.trips,
                m.gust,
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
