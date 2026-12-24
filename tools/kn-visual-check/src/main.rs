//! `kn-visual-check [--game PATH] [--out FOLDER] [--port N] [--quick] [--keep] [--look] [--played] [--mashed SEED] [LAB [BENCH]]`: films every bench
//! of every lab, or of one, at the world's origin and 60 km from it, and finds what flickers. Prints a line a bench and
//! writes a page of what it found, the clips kept with `--keep` and looked through again with `--look`; fails when a
//! bench is not clean or a planted fault is missed. `just flicker` runs it. With `--played` it presses every key of each
//! bench instead and finds what stops the game, what it writes as an error and what flickers after it; with `--mashed` it
//! presses some hundreds in an order drawn from the seed, and draws nothing.

mod bench;
mod play;

use std::process::ExitCode;
use std::time::Instant;

use kn_visual_check::film::Lengths;
use kn_visual_check::report;

use bench::{Settings, check};

/// The clips of `--quick`: long enough to see the planted faults, for a look between two changes.
const QUICK: Lengths = Lengths { settle: 60, still: 8, glide: 24, running: 45 };

fn run() -> Result<bool, String> {
    let mut s = Settings {
        game: "target/debug/kinetic".into(),
        out: "target/flicker".into(),
        port: 47_100,
        lengths: Lengths::default(),
        keep: false,
        look: false,
    };
    let (mut played, mut mashed) = (false, None);
    let mut only = Vec::new();
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--game" => s.game = args.next().ok_or("--game needs a path")?,
            "--out" => s.out = args.next().ok_or("--out needs a folder")?.into(),
            "--port" => s.port = args.next().and_then(|p| p.parse().ok()).ok_or("--port needs a number")?,
            "--quick" => s.lengths = QUICK,
            "--keep" => s.keep = true,
            "--look" => s.look = true,
            "--played" => played = true,
            "--mashed" => {
                mashed = Some(args.next().and_then(|n| n.parse::<u64>().ok()).ok_or("--mashed needs a seed")?);
            }
            _ => only.push(arg),
        }
    }
    let all = kn_play::benches(&s.game)?;
    let inside = |b: &kn_agent::Bench| only.first().is_none_or(|lab| *lab == b.lab);
    // A bench's whole name is that bench alone, though another's starts with it; the start of one is every bench it starts.
    let whole = |name: &String| all.iter().any(|b| inside(b) && b.name == *name);
    let named = only.get(1).is_some_and(whole);
    let wanted = |b: &&kn_agent::Bench| {
        let fits = |name: &String| if named { b.name == *name } else { b.name.starts_with(name.as_str()) };
        inside(b) && only.get(1).is_none_or(fits)
    };
    let mut benches: Vec<_> = all.iter().filter(wanted).cloned().collect();
    if mashed.is_some() && !named {
        // Tab is among the keys, so a bench's first station leads to the others.
        let mut seen = std::collections::HashSet::new();
        benches.retain(|b| b.lab != "flicker" && seen.insert((b.lab.clone(), b.keys.first().cloned())));
    }
    if benches.is_empty() {
        return Err(format!("no bench is called {}", only.join(" ")));
    }
    let began = Instant::now();
    let mut outcomes = Vec::new();
    for b in &benches {
        let started = Instant::now();
        let outcome = match mashed {
            Some(seed) => play::mash(&s, b, (&all, seed)),
            None if played => play::play(&s, b),
            None => check(&s, b),
        };
        println!("{} ({:.0} s)", outcome.line(), started.elapsed().as_secs_f64());
        outcomes.push(outcome);
    }
    let wrong = outcomes.iter().filter(|o| !o.right()).count();
    let took = format!("{:.0} s for {} benches", began.elapsed().as_secs_f64(), benches.len());
    report::write(&s.out, &took, &outcomes)?;
    println!("{wrong} of {} benches with faults, {took}; see {}/index.html", benches.len(), s.out.display());
    Ok(wrong == 0)
}

fn main() -> ExitCode {
    match run() {
        Ok(true) => ExitCode::SUCCESS,
        Ok(false) => ExitCode::from(2),
        Err(e) => {
            eprintln!("kn-visual-check: {e}");
            ExitCode::FAILURE
        }
    }
}
