//! The C1 stress bench (`tyres-tracks-rail.md` §6), timed against its budget, or a few pickups run round their lane.
//!
//! - `cargo run --release -p kn-stress --example c1 -- [k] [frames] [warm-up frames]`: `k` fields of a hundred pickups
//!   (1 by default) timed over `frames` frames (60) after the warm-up (240, by when they drive), the traction's share
//!   and the whole against §6.2, and the site's hash on one thread and on the pool's for one lane.
//! - `... --example c1 -- run [seconds] [pickups]`: `pickups` (1) round the first lane for `seconds` (90), the first
//!   read every second (or every `every` frames from frame `from`: `run [seconds] [pickups] [every] [from]`).

use kn_stress::traction::mixed::{BUDGET, Scene, determinism, measure};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.first().map(String::as_str) == Some("run") {
        let seconds = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(90);
        let every = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(60);
        let from = args.get(4).and_then(|s| s.parse().ok()).unwrap_or(0);
        run(seconds, args.get(2).and_then(|s| s.parse().ok()).unwrap_or(1), (every, from));
        return;
    }
    let k: u32 = args.first().and_then(|s| s.parse().ok()).unwrap_or(1);
    let frames: u32 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(60);
    let warm: u32 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(240);
    let Some(m) = measure(k, warm, frames) else {
        println!("C1 at {k}x could not be built");
        return;
    };
    let pass = |x: f64, limit: f64| if x <= limit { "PASS" } else { "over" };
    println!(
        "C1 at {k}x, {frames} frames after {warm}: traction avg {:.3} ms ({}), worst {:.3} ms ({}); total avg \
         {:.3} ms ({}), worst {:.3} ms ({})",
        m.traction.0,
        pass(m.traction.0, BUDGET.traction.0),
        m.traction.1,
        pass(m.traction.1, BUDGET.traction.1),
        m.total.0,
        pass(m.total.0, BUDGET.total.0),
        m.total.1,
        pass(m.total.1, BUDGET.total.1),
    );
    let (wide, one) = determinism(&[0], 10, 4);
    let same = if wide == one { "same" } else { "DIFFER" };
    println!("hash on the pool {wide:x?}, on one thread {one:x?}: {same}");
}

fn run(seconds: u32, pickups: u32, (every, from): (u32, u32)) {
    let Some(mut s) = Scene::with(1, &[0], pickups) else {
        println!("C1 could not be built");
        return;
    };
    for frame in 0..seconds * 60 {
        let (total, traction) = s.frame();
        if frame >= from && frame % every.max(1) == 0 {
            let r = s.readings().first().cloned().unwrap_or_default();
            println!(
                "{:5.1} s s {:6.1} at ({:6.2}, {:5.2}, {:6.2}) {:5.2} m/s {:?} loads {:.0?} thrust {:.0?} arms {:.3?} sunk {:.3?} \
                 soft {:?}; {total:.2} ms, tyres {traction:.3} ms; balanced {}",
                f64::from(frame) / 60.0,
                r.s,
                r.at.x,
                r.at.y,
                r.at.z,
                r.speed,
                r.phase,
                r.loads,
                r.thrust,
                r.arms,
                r.sinkage,
                r.soft,
                s.site.balanced(),
            );
        }
    }
}
