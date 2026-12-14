//! Scene A on the shipping physics and on the implicit machine step's spike (P3), on this machine in one run
//! (`cargo run --release -p kn-stress --example implicit -- [steps] [passes] [reference substeps] [linear]`;
//! `linear` steps both runs' networks linearly implicit, the plan's P2; a further `full` re-factorises the spike's later
//! passes in full instead of only their changed columns, and `secant` gives both runs' ports the secant line): each one's physics a step on one
//! thread and on the pool, the hook and boom every second, and the joints' widest gaps.

use kn_stress::implicit::{NetSettings, Report, Settings, implicit, stock};

fn show(name: &str, r: &Report) {
    println!(
        "{name:<18} physics {:.3} ms a step (worst {:.3}), networks {:.3} ms; widest loop gap {:.2e} m, any joint {:.2e} m; \
         faults {:?}",
        r.physics_ms[0], r.physics_ms[1], r.networks_ms, r.loop_gap, r.any_gap, r.faults
    );
    if r.hash != 0 {
        println!("{:<18} final state hash {:016x}", "", r.hash);
    }
    if !r.note.is_empty() {
        println!("{:<18} {}", "", r.note);
    }
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    let steps: u64 = args.first().and_then(|s| s.parse().ok()).unwrap_or(2400);
    let passes: usize = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(4);
    let linear = args.get(3).is_some_and(|s| s == "linear");
    let partial = !args.iter().any(|s| s == "full");
    let secant = args.iter().any(|s| s == "secant");
    let net = NetSettings { linear, secant, ..NetSettings::default() };
    let one = rayon::ThreadPoolBuilder::new().num_threads(1).build().ok();
    let stock1 = one.as_ref().and_then(|p| p.install(|| stock(steps, 1, 1, net)));
    let threads = std::thread::available_parallelism().map_or(1, usize::from);
    let all = rayon::ThreadPoolBuilder::new().num_threads(threads).build().ok();
    let stock_n = all.as_ref().and_then(|p| p.install(|| stock(steps, 1, 1, net)));
    let fine: usize = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(0);
    let reference = (fine > 1)
        .then(|| all.as_ref().and_then(|p| p.install(|| stock(steps, 1, fine, NetSettings::default()))))
        .flatten();
    #[cfg(feature = "profile")]
    let _ = (kn_physics::profile::take(), kn_physics::profile::take_counts());
    let set = Settings { passes, partial, ..Settings::default() };
    let spike = one.as_ref().and_then(|p| p.install(|| implicit(steps, 1, set, net)));
    // With the `profile` feature: the spike's own phases and work counts.
    #[cfg(feature = "profile")]
    for (name, ms, calls) in kn_physics::profile::take() {
        println!("  {name:<28} {:8.3} ms a step, {calls} calls", ms / f64::from(u32::try_from(steps).unwrap_or(1)));
    }
    #[cfg(feature = "profile")]
    for (name, total, calls) in kn_physics::profile::take_counts() {
        println!("  {name:<44} {total:>12} in {calls} calls");
    }
    let spike_n = all.as_ref().and_then(|p| p.install(|| implicit(steps, 1, set, net)));
    let kind = if linear { "linearly implicit" } else { "Newton" };
    println!("scene A x1, {steps} steps of 1/240 s; pool {threads} threads; networks {kind}");
    let fine_name = format!("stock, {fine} substeps");
    for (name, r) in [
        ("stock, 1 thread", &stock1),
        ("stock, pool", &stock_n),
        (fine_name.as_str(), &reference),
        ("implicit, 1 thread", &spike),
        ("implicit, pool", &spike_n),
    ] {
        if r.is_none() && name == fine_name {
            continue;
        }
        match r {
            Some(r) => show(name, r),
            None => println!("{name}: could not build"),
        }
    }
    if let (Some(a), Some(b)) = (&stock1, &spike) {
        println!("ratio, stock 1 thread / implicit: {:.2}", a.physics_ms[0] / b.physics_ms[0]);
        println!("   t (s)  hook stock  hook implicit  hook fine  boom stock  boom implicit  boom fine");
        let none = [f64::NAN; 3];
        for (k, (x, y)) in a.samples.iter().zip(&b.samples).enumerate() {
            let z = reference.as_ref().and_then(|r| r.samples.get(k)).unwrap_or(&none);
            println!(
                "{:>8.1} {:>11.4} {:>14.4} {:>10.4} {:>11.3} {:>14.3} {:>10.3}",
                x[0], x[1], y[1], z[1], x[2], y[2], z[2]
            );
        }
    }
}
