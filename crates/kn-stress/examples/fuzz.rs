//! The fuzzer (`just fuzz <minutes> [first seed]`, `just fuzz-seed <seed>`): runs seeded cases one after another for
//! the given minutes, every invariant checked after every step (`kn_stress::fuzz`), and prints each failure with the
//! seed that reproduces it, then a summary by case. One seed in eight is also run on one thread.

use std::panic::{AssertUnwindSafe, catch_unwind};
use std::time::Instant;

use kn_stress::fuzz::{Case, run};

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.first().map(String::as_str) == Some("seed") {
        let seed: u64 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(0);
        match catch_unwind(AssertUnwindSafe(|| run(seed, true))) {
            Ok(Ok(())) => println!("seed {seed} ({}): every invariant held", Case::of(seed).name()),
            Ok(Err(f)) => println!("seed {seed} ({}): step {}: {}", f.case.name(), f.step, f.what),
            Err(_) => println!("seed {seed} ({}): PANIC", Case::of(seed).name()),
        }
        return;
    }
    let minutes: f64 = args.first().and_then(|s| s.parse().ok()).unwrap_or(1.0);
    let first: u64 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(1);
    let started = Instant::now();
    let mut counts = [[0_u64; 2]; Case::ALL.len()];
    let mut seed = first;
    while started.elapsed().as_secs_f64() < minutes * 60.0 {
        let case = Case::of(seed);
        let k = Case::ALL.iter().position(|&c| c == case).unwrap_or(0);
        let outcome = catch_unwind(AssertUnwindSafe(|| run(seed, seed.is_multiple_of(8))));
        let failed = match outcome {
            Ok(Ok(())) => false,
            Ok(Err(f)) => {
                println!("FAIL seed {seed} ({}): step {}: {}", f.case.name(), f.step, f.what);
                true
            }
            Err(_) => {
                println!("PANIC seed {seed} ({})", case.name());
                true
            }
        };
        if let Some(c) = counts.get_mut(k) {
            c[0] += 1;
            c[1] += u64::from(failed);
        }
        seed += 1;
    }
    println!("seeds {first}..{seed} in {:.1} min", started.elapsed().as_secs_f64() / 60.0);
    for (case, [runs, fails]) in Case::ALL.iter().zip(counts) {
        println!("  {:<8} {runs:6} runs, {fails:4} failed", case.name());
    }
}
