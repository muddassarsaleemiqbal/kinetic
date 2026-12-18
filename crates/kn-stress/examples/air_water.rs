//! The air-and-water stress bench (`cargo run --release -p kn-stress --example air_water [scene] [scales] [frames]
//! [warm-up frames]`): each air-and-water scene built so far (AW1–AW6, `air-water.md` §5), or one by name, at each
//! scale, against its air-and-water budget; the sea, the boats' speed and their flooding; the 8×/1× ratio; and the
//! hashes on one thread and ten. By default 600 frames (10 s) after 60.

use kn_stress::air_water::AirWaterKind;
use kn_stress::air_water::bench::{determinism, measure};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let pick = args.first().map_or("all", String::as_str);
    let kinds: Vec<AirWaterKind> =
        if pick == "all" { AirWaterKind::ALL.to_vec() } else { AirWaterKind::by_name(pick).into_iter().collect() };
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
                println!("{}: not built yet", kind.name());
                break;
            };
            let allowed = match scale {
                1 => b.average,
                2 => b.scaled[0],
                4 => b.scaled[1],
                8 => b.scaled[2],
                _ => f64::INFINITY,
            };
            let pass = m.average <= allowed && (scale != 1 || m.worst <= b.worst);
            println!(
                "{} x{scale}: water avg {:.3} ms (allowed {allowed:.2}), worst {:.3} ms ({}); physics \
                 {:.3} ms avg; re-split {:.3} ms; worst frame {:.2} ms; Hs {:.2} m; mean speed {:.2} m/s; \
                 flooded {:.1} m3; awash {}; \
                 hash {:016x}; {}",
                kind.name(),
                m.average,
                m.worst,
                if scale == 1 { format!("allowed {:.2}", b.worst) } else { "no worst-frame budget".to_owned() },
                m.physics,
                m.edit,
                m.total_worst,
                m.height,
                m.speed,
                m.flooded,
                m.awash,
                m.hash,
                if pass { "PASS" } else { "FAIL" },
            );
            if scale == 1 {
                first = Some(m.average);
            }
            if scale == 8
                && let Some(one) = first
            {
                println!("{} 8x/1x ratio {:.2} (allowed {:.1})", kind.name(), m.average / one, b.ratio);
            }
        }
        if kind.build(1).is_some() {
            let [one, ten] = determinism(kind, 1, 60);
            println!(
                "{} hashes 1 thread {one:016x?} 10 threads {ten:016x?} {}",
                kind.name(),
                if one == ten { "MATCH" } else { "DIFFER" }
            );
        }
    }
}
