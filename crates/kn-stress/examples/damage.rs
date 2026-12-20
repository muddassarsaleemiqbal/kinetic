//! The damage-and-wear scenes (`damage-wear.md` §5): `cargo run --release -p kn-stress --example damage -- dw5`
//! measures a scene at ×1, 2, 4 and 8 against its budget and checks its hash on one thread and ten; `-- dw5 watch 1
//! 300` (scale, seconds) prints what happens every ten seconds instead, and `-- dw3 year 1 120` runs it live for two
//! minutes, then skips a year.

use kn_stress::damage::{DamageKind, YEAR, bench};
use kn_units::Seconds;

/// Runs `kind` at `scale` live for `seconds`, then skips a year in closed form, and prints what each left.
fn year(kind: DamageKind, scale: u32, seconds: u32) {
    let Some(mut scene) = kind.scene(scale) else { return };
    let started = std::time::Instant::now();
    for _ in 0..seconds * 60 {
        let _ = scene.frame();
    }
    let live = started.elapsed().as_secs_f64();
    println!("live {seconds} s in {live:.2} s: {:?}", scene.count());
    let skip = scene.skip(Seconds::new(YEAR));
    println!("a year skipped in {skip:.3} ms ({:.2} s in all): {:?}", live + skip / 1e3, scene.count());
    for _ in 0..60 {
        let _ = scene.frame();
    }
    println!("a second after: {:?}", scene.count());
}

/// Prints what happens in `kind` at `scale` for `seconds`: every second for a short run, every ten for a long one.
fn watch(kind: DamageKind, scale: u32, seconds: u32) {
    let Some(mut scene) = kind.scene(scale) else { return };
    for second in 1..=seconds {
        for _ in 0..60 {
            let _ = scene.frame();
        }
        if seconds <= 20 || second % 10 == 0 {
            let c = scene.count();
            println!("{second:>4} s: {c:?}");
        }
    }
}

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let Some(kind) = args.get(1).and_then(|n| DamageKind::by_name(n)) else {
        eprintln!("usage: damage <dw1..dw6> [watch <scale> <seconds>]");
        return;
    };
    if args.get(2).map(String::as_str) == Some("year") {
        let scale = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(1);
        year(kind, scale, args.get(4).and_then(|s| s.parse().ok()).unwrap_or(120));
        return;
    }
    if args.get(2).map(String::as_str) == Some("watch") {
        let scale = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(1);
        watch(kind, scale, args.get(4).and_then(|s| s.parse().ok()).unwrap_or(60));
        return;
    }
    let budget = kind.budget();
    let mut first = None;
    for (i, scale) in [1_u32, 2, 4, 8].into_iter().enumerate() {
        let Some(m) = bench::measure(kind, scale, 60, 600) else {
            eprintln!("{} is not built yet", kind.name());
            return;
        };
        let allowed = if i == 0 { budget.average } else { budget.scaled.get(i - 1).copied().unwrap_or(f64::NAN) };
        first.get_or_insert(m.average);
        println!(
            "{} ×{scale}: damage {:.3} ms ({allowed}), worst {:.3} (×1: {}), physics {:.3}, nets {:.3}, all {:.3}",
            kind.name(),
            m.average,
            m.worst,
            budget.worst,
            m.physics,
            m.networks,
            m.total_worst
        );
        println!("  {:?}", m.count);
        if scale == 8 {
            let ratio = m.average / first.unwrap_or(m.average).max(1e-9);
            println!("ratio ×8/×1 {ratio:.2} (allowed {})", budget.ratio);
        }
    }
    let [one, ten] = bench::determinism(kind, 1, 600);
    println!("hash on 1 thread {one:016x?}, on 10 {ten:016x?}: {}", if one == ten { "same" } else { "DIFFERENT" });
}
