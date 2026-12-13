//! Builds one scene and steps it, printing its size, its step times and whether its state stays finite.
//! `cargo run --release -p kn-stress --example probe -- <scene> [scale] [steps]`.

use std::time::Instant;

fn main() {
    let args: Vec<String> = std::env::args().collect();
    let name = args.get(1).map_or("a", String::as_str);
    let scale: u32 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(1);
    let steps: u32 = args.get(3).and_then(|s| s.parse().ok()).unwrap_or(240);
    let Some(kind) = kn_stress::Kind::by_name(name) else { return };
    let t = Instant::now();
    let mut scene = kn_stress::build(kind, scale, 1);
    // `CARGO=1`: cargo merging on (plan P5), at its default settings.
    if std::env::var_os("CARGO").is_some() {
        scene.stage_mut().world.set_cargo(Some(kn_physics::Cargo::default()));
    }
    println!("{} x{scale}: built in {:.1} ms, {:?}", kind.name(), t.elapsed().as_secs_f64() * 1e3, scene.info());
    let mut sum = kn_stress::Split::default();
    let mut worst: f64 = 0.0;
    for n in 0..steps {
        let s = scene.step();
        sum.add(&s);
        if let Some(b) = std::env::var("BODY").ok().and_then(|b| b.parse::<usize>().ok()) {
            let from: u32 = std::env::var("FROM").ok().and_then(|f| f.parse().ok()).unwrap_or(0);
            let w = &scene.stage().world;
            // `BODY=i FROM=n`: body `i`'s pose and velocity for twelve steps from step `n`.
            if n >= from
                && n < from + 12
                && let Some(id) = w.bodies().nth(b)
            {
                println!(
                    "  body {b} step {n}: at {:.5} v {:?} w {:?}",
                    w.pose(id).map(|p| p.position).unwrap_or_default(),
                    w.velocity(id).map(|v| v.0),
                    w.velocity(id).map(|v| v.1)
                );
            }
        }
        worst = worst.max(s.total());
        if std::env::var_os("SPIN").is_some() {
            print_split(n, &scene.stage().world);
        }
        if n % 60 == 0
            || n + 1 == steps
            || s.total() > 20.0
            || (n < 30 && std::env::var_os("TOP").is_some())
            || (std::env::var_os("TOP").is_some() && n % 10 == 0 && n < 61)
            || (std::env::var_os("TOPAT").is_some() && n % 240 == 0)
        {
            let w = &scene.stage().world;
            let (bodies, awake, contacts) = w.counts();
            let (fails, unconv) = scene.stage().solve_faults();
            if std::env::var_os("TOP").is_some() || std::env::var_os("TOPAT").is_some() {
                let mut ke: Vec<(f64, usize, kn_math::DVec3, kn_math::DVec3, kn_math::DVec3)> = w
                    .bodies()
                    .enumerate()
                    .filter_map(|(i, b)| {
                        let (v, om) = w.velocity(b)?;
                        let m = w.material(b)?.density.value() * w.shape(b)?.volume().value();
                        Some((0.5 * m * v.length_squared(), i, w.pose(b)?.position, om, v))
                    })
                    .collect();
                ke.sort_by(|a, b| b.0.total_cmp(&a.0));
                for (e, i, p, om, v) in ke.iter().take(5) {
                    println!("   body {i:4} KE {e:10.1} J at {p:.4} v {v:.3} w {om:.2}");
                }
            }
            println!(
                "step {n:5}: {:7.3} ms (phys {:7.3} net {:7.3} cpl {:7.3} ctl {:7.3}) KE {:.3e} J awake {awake}/{bodies} contacts {contacts} sub {} faults {} fails {fails} unconv {unconv} imb {:.2e} {}",
                s.total(),
                s.physics,
                s.networks,
                s.coupling,
                s.control,
                w.kinetic_energy().value(),
                w.substeps_last(),
                w.faults(),
                scene.stage().imbalance(),
                scene.status()
            );
        }
    }
    #[cfg(feature = "profile")]
    for (name, ms, calls) in kn_physics::profile::take() {
        println!("  {name:<16} {:10.3} ms total, {calls} calls, {:.4} ms a call", ms, ms / f64::from(calls.max(1)));
    }
    #[cfg(feature = "profile")]
    for (name, total, calls) in kn_physics::profile::take_counts() {
        println!(
            "  {name:<44} {total:>12} in {calls} calls, {:.2} a step",
            f64::from(u32::try_from(total).unwrap_or(u32::MAX)) / f64::from(steps)
        );
    }
    let n = f64::from(steps);
    println!("cargo {:?}", scene.stage().world.cargo_counts());
    println!(
        "average {:.3} ms a step (phys {:.3} net {:.3} cpl {:.3} ctl {:.3}), worst {worst:.3} ms; hash {:016x}",
        sum.total() / n,
        sum.physics / n,
        sum.networks / n,
        sum.coupling / n,
        sum.control / n,
        scene.hash()
    );
}

/// `SPIN=1`: on a split step, the fastest-turning body, its shape and its rate.
fn print_split(n: u32, w: &kn_physics::World) {
    if w.substeps_last() <= 1 {
        return;
    }
    if let Some((rate, i, b)) = w
        .bodies()
        .enumerate()
        .filter_map(|(i, b)| Some((w.velocity(b)?.1.length(), i, b)))
        .max_by(|a, c| a.0.total_cmp(&c.0))
    {
        println!(
            "  step {n}: {} substeps, body {i} at {:.3} turns {rate:.1} rad/s, w {:?}, shape {:?}",
            w.substeps_last(),
            w.pose(b).map(|p| p.position).unwrap_or_default(),
            w.velocity(b).map(|v| v.1),
            w.shape(b)
        );
    }
}
