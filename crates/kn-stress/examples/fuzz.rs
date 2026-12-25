//! The fuzzer (`just fuzz <minutes> [first seed]`, `just fuzz-seed <seed> [ways]`): runs seeded cases one after another for
//! the given minutes, every invariant checked after every step (`kn_stress::fuzz`), and prints each failure with the
//! seed that reproduces it, then a summary by case. One seed in eight is also run on one thread.
//!
//! `long <seconds> <count> <first> [kinds]`: so many seeds of each kind, that long each, once (the gate's row S2).

use std::panic::{AssertUnwindSafe, catch_unwind};
use std::time::Instant;

use kn_stress::fuzz::{Case, hold_nudged, run, run_long, seeds};
use rayon::prelude::*;

/// Runs `count` seeds of each kind that `kinds` names (all for none) from its `first` on, `seconds` long each, side by side, and prints
/// each as it ends.
fn long(seconds: u32, count: usize, first: u64, kinds: &[String]) {
    let named = |c: &Case| kinds.is_empty() || kinds.iter().any(|k| k == c.name());
    let all: Vec<u64> = Case::ALL.into_iter().filter(named).flat_map(|c| seeds(c, first).take(count)).collect();
    let failed: usize = all
        .par_iter()
        .with_max_len(1)
        .map(|&seed| {
            let (name, started) = (Case::of(seed).name(), Instant::now());
            let outcome = catch_unwind(AssertUnwindSafe(|| run_long(seed, seconds)));
            let took = started.elapsed().as_secs_f64();
            match outcome {
                Ok(Ok(hash)) => println!("ok {seed} ({name}): {hash:016x}, {took:.1} s"),
                Ok(Err(ref f)) => println!("FAIL seed {seed} ({name}): step {}: {}, {took:.1} s", f.step, f.what),
                Err(_) => println!("PANIC seed {seed} ({name}), {took:.1} s"),
            }
            usize::from(!matches!(outcome, Ok(Ok(_))))
        })
        .sum();
    println!("{} runs of {seconds} s, {failed} failed", all.len());
}

fn main() {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.first().map(String::as_str) == Some("seed") {
        let seed: u64 = args.get(1).and_then(|s| s.parse().ok()).unwrap_or(0);
        match catch_unwind(AssertUnwindSafe(|| run(seed, true))) {
            Ok(Ok(())) => println!("seed {seed} ({}): every invariant held", Case::of(seed).name()),
            Ok(Err(f)) => println!("seed {seed} ({}): step {}: {}", f.case.name(), f.step, f.what),
            Err(_) => println!("seed {seed} ({}): PANIC", Case::of(seed).name()),
        }
        // A third number: again with its sizes that many last digits larger and smaller, each way to round them apart.
        let ways: i32 = args.get(2).and_then(|s| s.parse().ok()).unwrap_or(0);
        if ways > 0 {
            let bad: Vec<i32> = (-ways..=ways)
                .filter(|&last| !matches!(catch_unwind(AssertUnwindSafe(|| hold_nudged(seed, last))), Ok(Ok(()))))
                .collect();
            println!("  of {} ways to round its sizes {} fail: {bad:?}", 2 * ways + 1, bad.len());
        }
        return;
    }
    if args.first().map(String::as_str) == Some("long") {
        let number = |k: usize, or: u64| args.get(k).and_then(|s| s.parse().ok()).unwrap_or(or);
        let (seconds, count) =
            (u32::try_from(number(1, 600)).unwrap_or(600), usize::try_from(number(2, 100)).unwrap_or(100));
        return long(seconds, count, number(3, 0), args.get(4..).unwrap_or(&[]));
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
