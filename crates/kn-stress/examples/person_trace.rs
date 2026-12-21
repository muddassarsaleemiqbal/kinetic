//! Steps one person scene and prints, each simulated second, the frame's parts and what has happened: for looking
//! into a scene. `cargo run --release -p kn-stress --example person_trace -- <scene> [scale] [seconds]`.

use kn_stress::person::PersonKind;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let Some(kind) = args.first().and_then(|s| PersonKind::by_name(s)) else {
        println!("which scene? p1 to p5");
        return;
    };
    let scale: u32 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(1);
    let seconds: u32 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(10);
    let t = std::time::Instant::now();
    let Ok(mut site) = kind.build(scale) else {
        println!("could not be built");
        return;
    };
    println!("built in {:.2} s", t.elapsed().as_secs_f64());
    for s in 1..=seconds {
        let mut sum = kn_stress::person::SiteSplit::default();
        for _ in 0..60 {
            let f = site.frame();
            sum.control += f.control / 60.0;
            sum.physics += f.physics / 60.0;
            sum.crowd += f.crowd / 60.0;
        }
        let t = site.tally();
        println!(
            "{s:>4} s: controllers {:.3}, bodies {:.3}, crowd {:.3} ms a frame; laps {}, falls {}, level changes {}; {}",
            sum.control,
            sum.physics,
            sum.crowd,
            t.laps,
            t.falls,
            t.changes,
            site.status()
        );
        let w = site.world();
        let (bodies, awake, contacts) = w.counts();
        println!("       bodies {bodies}, awake {awake}, contacts {contacts}, substeps last {}", w.substeps_last());
    }
    #[cfg(feature = "profile")]
    for (name, ms, calls) in kn_physics::profile::take() {
        println!("  {name:<16} {:10.3} ms total, {calls} calls, {:.4} ms a call", ms, ms / f64::from(calls.max(1)));
    }
}
