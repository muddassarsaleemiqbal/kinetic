//! The radial path's gate's full runs (decisions §40): scene C at each scale given, and the circuit fuzz seeds, drawn
//! as the fuzzer draws them and as radial circuits, each by the general solver and the radial path side by side.
//! `cargo run --release -p kn-stress --example radial -- [steps] [scales…] [circuits from] [circuits] [circuit steps]`,
//! for example `-- 1440 1 6 200000 300 240` (the defaults).

fn report(what: &str, g: &kn_stress::gate::RadialGate) {
    println!(
        "{what}: {} steps compared; worst potential {:.5e} V (step {}), current {:.5e} A (step {}), heat node {:.3e} K; \
         events differ at {:?}; fuses blown {:?}; radial solves {} handed on {}; worst imbalance general {:.3e} radial {:.3e}; answers the general solver rejected, general run {} radial run {}",
        g.steps,
        g.volts.0,
        g.volts.1,
        g.amps.0,
        g.amps.1,
        g.kelvin,
        g.events,
        g.blown,
        g.radial.0,
        g.radial.1,
        g.imbalance[0],
        g.imbalance[1],
        g.rejected[0],
        g.rejected[1]
    );
    for (seed, general, radial) in &g.failed {
        println!("  seed {seed} failed: general [{general}] radial [{radial}]");
    }
}

fn main() {
    let args: Vec<u64> = std::env::args().skip(1).filter_map(|a| a.parse().ok()).collect();
    let steps = args.first().copied().unwrap_or(1440);
    let (scales, rest) = match args.len() {
        0 | 1 => (vec![1, 6], vec![200_000, 300, 240]),
        n if n >= 5 => (args.get(1..n - 3).unwrap_or(&[]).to_vec(), args.get(n - 3..).unwrap_or(&[]).to_vec()),
        _ => (args.get(1..).unwrap_or(&[]).to_vec(), vec![200_000, 300, 240]),
    };
    for k in scales {
        let g = kn_stress::gate::radial_harness(u32::try_from(k).unwrap_or(1), steps);
        report(&format!("scene C x{k}"), &g);
    }
    let arg = |i: usize, d: u64| rest.get(i).copied().unwrap_or(d);
    let (from, count, circuit_steps) = (arg(0, 200_000), arg(1, 300), u32::try_from(arg(2, 240)).unwrap_or(240));
    for radial_draw in [true, false] {
        let g = kn_stress::gate::radial_circuits(from, count, circuit_steps, radial_draw);
        report(if radial_draw { "radial circuits" } else { "fuzzer circuits" }, &g);
    }
}
