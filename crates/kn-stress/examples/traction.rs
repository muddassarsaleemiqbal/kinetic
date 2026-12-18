//! The traction stress bench: C3 (`tyres-tracks-rail.md` §6), timed against its budget, or run to its stop.
//!
//! - `cargo run --release -p kn-stress --example traction -- [wagons] [frames] [warm-up frames]`: two locomotives and
//!   `wagons` wagons (40 by default) timed over `frames` frames (60) after the warm-up (10), the traction's share and
//!   the whole against §6.2, the process's peak memory, and the state's hash on one thread and on the pool's.
//! - `... --example traction -- run [wagons]`: the whole scene, through the ladder and onto the grade until the train
//!   has stood 10 s after its emergency stop, read every 5 s.

use kn_stress::traction::train::Train;
use kn_stress::traction::train::measure::{BUDGET, determinism, measure};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.first().map(String::as_str) == Some("run") {
        run(args.get(1).and_then(|s| s.parse().ok()).unwrap_or(40));
        return;
    }
    let wagons: u32 = args.first().and_then(|s| s.parse().ok()).unwrap_or(40);
    let frames: u32 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(60);
    let warm: u32 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(10);
    let Some(m) = measure(wagons, warm, frames) else {
        println!("C3 with {wagons} wagons could not be built");
        return;
    };
    let pass = |x: f64, limit: f64| if x <= limit { "PASS" } else { "over" };
    println!(
        "C3, {wagons} wagons, {frames} frames after {warm}: traction avg {:.3} ms ({}), worst {:.3} ms ({}); total avg \
         {:.3} ms ({}), worst {:.3} ms ({}); peak {:?} MB",
        m.traction.0,
        pass(m.traction.0, BUDGET.traction.0),
        m.traction.1,
        pass(m.traction.1, BUDGET.traction.1),
        m.total.0,
        pass(m.total.0, BUDGET.total.0),
        m.total.1,
        pass(m.total.1, BUDGET.total.1),
        m.peak_mb,
    );
    let (wide, one) = determinism(wagons, 4);
    println!("hash on the pool {wide:x?}, on one thread {one:x?}: {}", if wide == one { "same" } else { "DIFFER" });
}

fn run(wagons: u32) {
    let Some(mut t) = Train::new(wagons) else {
        println!("C3 with {wagons} wagons could not be built");
        return;
    };
    println!("{:?}", t.size());
    let (start, mut next, mut stopped) = (t.front(), 0.0, None);
    while t.reading().time < 600.0 {
        t.frame();
        let r = t.reading();
        if r.time >= next {
            next += 5.0;
            println!("{:6.1} s {:6.2} m/s {:8.1} m; {r:?}", r.time, r.speed, (t.front() - start).length());
        }
        if stopped.is_none() && r.emergency.is_some() && r.speed.abs() < 0.01 {
            stopped = Some((r.time, t.front()));
        }
        if let Some((at, place)) = stopped
            && r.time > at + 10.0
        {
            let creep = (t.front() - place).length() * 1e3;
            let from = r.emergency.map_or(0.0, |e| at - e);
            println!("stopped {from:.1} s after the emergency; crept {creep:.3} mm in the next 10 s; {r:?}");
            return;
        }
    }
    println!("never stopped: {:?}", t.reading());
}
