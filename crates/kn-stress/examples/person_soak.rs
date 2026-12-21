//! The person soak (`person.md` §6.7: "a 4-hour P5 soak test with flat RAM and zero NaNs"): P5, or another person
//! scene, stepped for a span of its own time, a line each sample: the time, the process's resident memory, the bodies
//! in the world, laps and falls, whether every body is finite, and the frame's average since the last line. At the end
//! the memory's growth from the first sample to the last, and the verdict: clean when no body went non-finite and the
//! memory grew less than 10 % after the first sample.
//!
//! `cargo run --release -p kn-stress --example person_soak -- [scene] [minutes] [sample every s] [scale]`; by default P5
//! for 240 minutes (the design's four hours of the scene's time), a sample a minute, ×1. On the agents' machine a P5
//! frame costs about 300 ms, so four hours of the scene's time take days there: run it on the gate machine, or a
//! short one here.

use kn_stress::person::PersonKind;
use kn_stress::person::bench::soak;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let kind = args.first().and_then(|s| PersonKind::by_name(s)).unwrap_or(PersonKind::Everything);
    let minutes: f64 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(240.0);
    let every: u32 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(60);
    let scale: u32 = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(1);
    let seconds = (1_u32..).find(|s| f64::from(*s) >= minutes * 60.0).unwrap_or(60);
    let started = std::time::Instant::now();
    println!("{} x{scale}: {seconds} s of its time, a sample every {every} s", kind.name());
    let Some((samples, hash)) = soak(kind, scale, seconds, every, |s| {
        let mb = s.resident.map_or_else(|| "?".to_owned(), |m| format!("{m:.1}"));
        println!(
            "{:>6} s: {mb} MB, {} bodies, {} laps, {} falls, finite {}, {:.3} ms a frame ({:.0} s of wall)",
            s.seconds,
            s.bodies,
            s.laps,
            s.falls,
            s.finite,
            s.frame,
            started.elapsed().as_secs_f64()
        );
    }) else {
        println!("could not be built");
        return;
    };
    let first = samples.first().and_then(|s| s.resident);
    let last = samples.last().and_then(|s| s.resident);
    let finite = samples.iter().all(|s| s.finite);
    let growth = match (first, last) {
        (Some(a), Some(b)) if a > 0.0 => Some(b / a - 1.0),
        _ => None,
    };
    let flat = growth.is_some_and(|g| g < 0.10);
    println!(
        "memory {first:.1?} MB to {last:.1?} MB ({}), every body finite {finite}; hash {hash:016x}: {}",
        growth.map_or_else(|| "?".to_owned(), |g| format!("{:+.1} %", 100.0 * g)),
        if finite && flat { "CLEAN" } else { "NOT CLEAN" }
    );
}
