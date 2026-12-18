//! The machines' stress bench (`cargo run --release -p kn-stress --example machines -- [scene] [scales] [frames]
//! [warm-up frames]`): each machine scene built here (M1, M3, M4, M5; `machines.md` §5), or one by name, at each
//! scale, against its budget (§5.2): the machines' share and the whole, average and worst a 60 fps frame of four
//! steps, and the process's peak memory. By default 1× only, 300 frames (5 s) after 60.

use kn_stress::machines::scenes::{MachineKind, measure};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let pick = args.first().map_or("all", String::as_str);
    let kinds: Vec<MachineKind> =
        if pick == "all" { MachineKind::ALL.to_vec() } else { MachineKind::by_name(pick).into_iter().collect() };
    let scales: Vec<usize> =
        args.get(1).map_or_else(|| vec![1], |s| s.split(',').filter_map(|x| x.parse().ok()).collect());
    let frames: u32 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(300);
    let warm: u32 = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(60);
    println!("{frames} frames after {warm}");
    for kind in kinds {
        let b = kind.budget();
        for &scale in &scales {
            let Some(m) = measure(kind, scale, warm, frames) else {
                println!("{} x{scale}: could not be built", kind.name());
                continue;
            };
            let allowed = match scale {
                1 => b.machines.0,
                2 => b.scaled[0],
                4 => b.scaled[1],
                8 => b.scaled[2],
                _ => f64::INFINITY,
            };
            let pass = |x: f64, limit: f64| if x <= limit { "PASS" } else { "over" };
            let whole = if scale == 1 {
                format!(
                    "; total avg {:.3} ms (allowed {:.1}: {}), worst {:.3} ms (allowed {:.1}: {}); machines worst {:.3} ms \
                     (allowed {:.1}: {})",
                    m.total.0,
                    b.total.0,
                    pass(m.total.0, b.total.0),
                    m.total.1,
                    b.total.1,
                    pass(m.total.1, b.total.1),
                    m.machines.1,
                    b.machines.1,
                    pass(m.machines.1, b.machines.1),
                )
            } else {
                format!("; total avg {:.3} ms", m.total.0)
            };
            println!(
                "{} x{scale}: machines avg {:.3} ms (allowed {allowed:.1}: {}){whole}; peak {}",
                kind.name(),
                m.machines.0,
                pass(m.machines.0, allowed),
                m.peak_mb.map_or_else(|| "unknown".to_owned(), |mb| format!("{mb:.0} MB")),
            );
        }
    }
}
