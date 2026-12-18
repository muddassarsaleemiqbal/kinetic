//! The C2 stress bench (`tyres-tracks-rail.md` §6), timed against its budget, or its dozer run through its cycle.
//!
//! - `cargo run --release -p kn-stress --example c2 -- [k] [frames] [warm-up frames]`: `k` dozers and `k`
//!   excavators (1 by default) timed over `frames` frames (60) after the warm-up (10), the traction's share and the
//!   whole against §6.2, and each site's hash on one thread and on the pool's.
//! - `... --example c2 -- run [seconds]`: one dozer through its cycle for `seconds` (120), read every 2 s.

use kn_stress::traction::c2::{BUDGET, determinism, measure};
use kn_stress::traction::dozer::scene;

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.first().map(String::as_str) == Some("run") {
        run(args.get(1).and_then(|s| s.parse().ok()).unwrap_or(120));
        return;
    }
    let k: u32 = args.first().and_then(|s| s.parse().ok()).unwrap_or(1);
    let frames: u32 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(60);
    let warm: u32 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(10);
    let Some(m) = measure(k, warm, frames) else {
        println!("C2 at {k}x could not be built");
        return;
    };
    let pass = |x: f64, limit: f64| if x <= limit { "PASS" } else { "over" };
    println!(
        "C2 at {k}x, {frames} frames after {warm}: traction avg {:.3} ms ({}), worst {:.3} ms ({}); total avg \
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
    for (site, (wide, one)) in ["dozers", "excavators"].into_iter().zip(determinism(k, 4)) {
        let same = if wide == one { "same" } else { "DIFFER" };
        println!("{site}: hash on the pool {wide:x?}, on one thread {one:x?}: {same}");
    }
}

fn run(seconds: u32) {
    let Some(mut s) = scene(1) else {
        println!("C2 could not be built");
        return;
    };
    for frame in 0..seconds * 60 {
        let (total, traction) = s.frame();
        if frame % 120 == 0 {
            let r = s.readings().first().copied().unwrap_or_default();
            println!(
                "{:5.1} s leg {} at ({:6.2}, {:5.2}, {:6.2}) push {:6.1} kN sunk {:5.1} mm; {total:.2} ms, tracks \
                 {traction:.3} ms; balanced {}",
                f64::from(frame) / 60.0,
                r.leg,
                r.at.x,
                r.at.y,
                r.at.z,
                r.push / 1e3,
                r.sinkage * 1e3,
                s.site.balanced(),
            );
        }
    }
}
