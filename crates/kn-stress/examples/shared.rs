//! The shared frame's rows and, with the `profile` feature, where the world's and the networks' step goes inside them:
//!
//! `cargo run --release -p kn-stress --example shared --features profile -- [frames] [frames first]`

#![allow(clippy::print_stdout, reason = "a benchmark reports to stdout")]

use kn_stress::shared::{Row, Rows, Shared};

fn main() {
    let args: Vec<u32> = std::env::args().skip(1).filter_map(|a| a.parse().ok()).collect();
    let (frames, warm) = (args.first().copied().unwrap_or(60).max(1), args.get(1).copied().unwrap_or(60));
    let Some(mut shared) = Shared::new() else { return };
    for _ in 0..warm {
        let _ = shared.frame();
    }
    #[cfg(feature = "profile")]
    let _ = (kn_physics::profile::take(), kn_physics::profile::take_counts());
    let mut sum = Rows::default();
    for _ in 0..frames {
        sum.merge(&shared.frame());
    }
    let n = f64::from(frames);
    for row in Row::ALL.into_iter().filter(|r| r.built()) {
        println!("{:<18} {:9.3} ms a frame", row.name(), sum.get(row) / n);
    }
    let world = &shared.stage().world;
    println!(
        "whole {:.3} ms a frame; bodies, awake, contacts {:?}; hash {:016x}",
        sum.total() / n,
        world.counts(),
        shared.hash()
    );
    #[cfg(feature = "profile")]
    for (name, ms, calls) in kn_physics::profile::take() {
        println!("  {name:<28} {:9.3} ms a frame, {:.1} calls", ms / n, f64::from(calls) / n);
    }
    #[cfg(feature = "profile")]
    for (name, total, calls) in kn_physics::profile::take_counts() {
        println!("  {name:<44} {total:>12} in {calls} calls");
    }
}
