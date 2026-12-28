//! The forge's commands: list the scenes, run them against their budgets, check their hashes; each run contained,
//! each report printed as it finishes, and every report written as JSON when asked.

use kn_stress::soak::Soak;

use std::process::ExitCode;
use std::time::Instant;

use crate::args::{self, Ask, Command};
use crate::contain::contained;
use crate::family::{FAMILIES, Family, Opts, resolve};
use crate::report::{Line, Measure, Report};

/// Runs a command line (without the program's name): 0 if every run finished clean, 1 if one faulted (or, with
/// `--strict`, went over its budget), 2 if the command line could not be read.
#[must_use]
pub fn main(args: Vec<String>) -> ExitCode {
    match args::parse(&args) {
        Ok(Command::Help) => {
            println!("{}", args::USAGE);
            ExitCode::SUCCESS
        }
        Ok(Command::List) => {
            list();
            ExitCode::SUCCESS
        }
        Ok(Command::Run(ask)) => finish(&ask, run(&ask, Mode::Measure)),
        Ok(Command::Hash(ask)) => finish(&ask, run(&ask, Mode::Hash)),
        Ok(Command::Save(ask)) => finish(&ask, run(&ask, Mode::Save)),
        Ok(Command::Soak(ask)) => finish(&ask, run(&ask, Mode::Soak)),
        Err(why) => {
            eprintln!("kn-forge: {why}\n\n{}", args::USAGE);
            ExitCode::from(2)
        }
    }
}

fn list() {
    for f in &FAMILIES {
        println!("{:<10} {}", f.name, f.about);
        println!("           {}", (f.scenes)().join("  "));
    }
}

/// What a run does with a scene.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Mode {
    /// Measures it against its budget (and, with `--check`, checks its hash on one thread and several).
    Measure,
    /// Checks its hash on one thread and several.
    Hash,
    /// Saves it part way through and checks the copy read back goes on bit for bit.
    Save,
    /// Builds it once and steps it for hours, for the quality gate's long runs.
    Soak,
}

/// Every scene the ask names, each at each scale, as `mode` says, contained.
fn run(ask: &Ask, mode: Mode) -> Result<Vec<Report>, String> {
    let mut scenes: Vec<(&'static Family, &'static str)> = Vec::new();
    for pick in &ask.picks {
        for found in resolve(pick)? {
            if !scenes.iter().any(|(f, s)| f.name == found.0.name && *s == found.1) {
                scenes.push(found);
            }
        }
    }
    if ask.whole {
        kn_stress::lod::Tiers::ask_whole();
    }
    let threads = rayon::current_num_threads();
    println!("kn-forge {}: {} scene(s) at x{:?}, {threads} threads", crate::STAMP, scenes.len(), ask.scales);
    let mut out = Vec::new();
    for (family, scene) in scenes {
        let first = out.len();
        for &scale in &ask.scales {
            let report = one(family, scene, scale, ask, mode);
            println!("{}", report.text());
            out.push(report);
        }
        ratio(out.get_mut(first..).unwrap_or_default());
    }
    Ok(out)
}

/// One scene at one scale.
fn one(family: &Family, scene: &str, scale: u32, ask: &Ask, mode: Mode) -> Report {
    let (frames, warm) = (family.defaults)(scene);
    let o = Opts {
        scale,
        frames: ask.frames.unwrap_or(frames),
        warm: ask.warm.unwrap_or(warm),
        seed: ask.seed,
        cap_s: ask.cap_s,
    };
    let start = Instant::now();
    if mode == Mode::Soak {
        return soaked(family, scene, scale, ask, start);
    }
    let measured = if mode != Mode::Measure {
        let bare =
            Report { family: family.name, scene: scene.to_owned(), scale, frames: o.frames, ..Report::default() };
        Ok(Some(Report { warm: if mode == Mode::Save { o.warm } else { 0 }, ..bare }))
    } else {
        contained(|| {
            let r = (family.measure)(scene, &o);
            if ask.inject {
                inject(scene);
            }
            r
        })
    };
    let mut report = match measured {
        Ok(Some(r)) => r,
        Ok(None) => Report::failed(family.name, scene, scale, "could not be built".to_owned()),
        Err(why) => Report::failed(family.name, scene, scale, why),
    };
    if report.fault.is_none() && mode == Mode::Save {
        match contained(|| (family.save)(scene, scale, [o.warm, o.frames])) {
            Ok(Some(Ok(trip))) => report.trip = Some(trip),
            Ok(Some(Err(why))) => report.fault = Some(format!("save: {why}")),
            Ok(None) => report.notes.push(("save".to_owned(), "this design's scenes do not save yet".to_owned())),
            Err(why) => report.fault = Some(format!("save {why}")),
        }
    }
    if report.fault.is_none() && (mode == Mode::Hash || (mode == Mode::Measure && ask.check)) {
        // On a thread of its own too, so the pool's hash is taken on the whole pool.
        match contained(|| (family.hashes)(scene, scale, o.frames)) {
            Ok(checks) if checks.is_empty() => {
                report.notes.push(("thread check".to_owned(), "this design's scenes give no hash yet".to_owned()));
            }
            Ok(checks) => {
                report.checks = checks
                    .into_iter()
                    .map(|mut c| {
                        c.what = format!("{} after {} frames", c.what, o.frames);
                        c
                    })
                    .collect();
            }
            Err(why) => report.fault = Some(format!("thread check {why}")),
        }
    }
    report.wall_s = start.elapsed().as_secs_f64();
    report.memory_mb = kn_stress::bench::resident_mb();
    report
}

/// The injected fault: a panic in the middle of a run, which the forge must contain.
#[expect(clippy::panic, reason = "the fault the forge injects on purpose, to show it contained (plan 1.42)")]
fn inject(scene: &str) {
    panic!("a fault injected into {scene} (--inject-panic)");
}

/// Adds to a scene's ×8 run its average over its ×1 run's, against the design's limit on that ratio.
fn ratio(runs: &mut [Report]) {
    let base = runs.iter().find(|r| r.scale == 1).and_then(|r| r.average);
    let Some(base) = base.filter(|b| *b > 0.0) else { return };
    for r in runs.iter_mut().filter(|r| r.scale == 8) {
        if let Some(avg) = r.average {
            r.lines.push(Line {
                what: "x8 over x1".to_owned(),
                value: avg / base,
                limit: r.ratio,
                measure: Measure::Ratio,
            });
        }
    }
}

fn finish(ask: &Ask, runs: Result<Vec<Report>, String>) -> ExitCode {
    let runs = match runs {
        Ok(runs) => runs,
        Err(why) => {
            eprintln!("kn-forge: {why}");
            return ExitCode::from(2);
        }
    };
    if let Some(path) = &ask.json {
        let json = serde_json::json!({ "build": crate::STAMP, "threads": rayon::current_num_threads(), "runs": runs });
        match serde_json::to_string_pretty(&json)
            .map_err(|e| e.to_string())
            .and_then(|text| std::fs::write(path, text).map_err(|e| e.to_string()))
        {
            Ok(()) => println!("written {path}"),
            Err(why) => eprintln!("kn-forge: could not write {path}: {why}"),
        }
    }
    let faulted = runs.iter().filter(|r| r.faulted()).count();
    let over = runs.iter().filter(|r| !r.within()).count();
    println!("kn-forge: {} run(s), {faulted} faulted, {over} over budget", runs.len());
    if faulted > 0 || (ask.strict && over > 0) { ExitCode::FAILURE } else { ExitCode::SUCCESS }
}

/// One scene stepped for hours, judged by the quality gate's row S3: no fault, the memory at the end within 1 %
/// of the memory after the first stretch, and the last stretch's average frame within 10 % of the first's.
fn soaked(family: &Family, scene: &str, scale: u32, ask: &Ask, start: Instant) -> Report {
    let bare = Report { family: family.name, scene: scene.to_owned(), scale, ..Report::default() };
    let Some(run) = family.soak else {
        let note = ("soak".to_owned(), "this design's scenes are not wired for long runs yet".to_owned());
        return Report { notes: vec![note], wall_s: start.elapsed().as_secs_f64(), ..bare };
    };
    let want = Soak { seconds: ask.hours.0 * 3600.0, stretch: ask.hours.1 * 3600.0 };
    let mut report = match contained(|| run(scene, scale, &want)) {
        Ok(Some(out)) => {
            let mut notes = vec![("ran".to_owned(), format!("{:.2} hours", out.seconds / 3600.0))];
            for (k, s) in out.stretches.iter().enumerate() {
                let memory = match (s.resident_low, s.resident_high, s.resident_mb) {
                    (Some(low), Some(high), Some(end)) => {
                        format!("memory {low:.1} to {high:.1} MB, {end:.1} at its end")
                    }
                    (_, _, Some(end)) => format!("memory {end:.1} MB at its end"),
                    _ => "memory unknown".to_owned(),
                };
                notes.push((
                    format!("stretch {}", k + 1),
                    format!("{} frames, {:.3} ms a frame, worst {:.3} ms, {memory}", s.frames, s.average, s.worst),
                ));
            }
            let mut lines = vec![
                Line::ratio(
                    "memory from the first stretch, lowest to lowest",
                    out.floor_drift().unwrap_or(0.0).abs(),
                    Some(0.01),
                ),
                Line::ratio("frame from the first stretch", out.frame_drift().unwrap_or(0.0).abs(), Some(0.1)),
            ];
            if let Some(drift) = out.memory_drift() {
                notes.push(("memory at the ends".to_owned(), format!("{:+.2} %", drift * 100.0)));
            }
            let frames = out.stretches.iter().map(|s| s.frames).sum::<u64>();
            notes.push(("frames".to_owned(), format!("{frames}")));
            if out.checked() > 0 {
                lines.push(Line::faults("frames whose accounts did not balance", out.unbalanced()));
                notes.push(("accounts".to_owned(), format!("checked over {} frames", out.checked())));
            }
            if let Some(drift) = out.energy_drift() {
                lines.push(Line::ratio("energy no account explains", drift, Some(0.001)));
            }
            Report { lines, notes, frames: u32::try_from(frames).unwrap_or(u32::MAX), ..bare }
        }
        Ok(None) => Report::failed(family.name, scene, scale, "could not be built".to_owned()),
        Err(why) => Report::failed(family.name, scene, scale, format!("soak {why}")),
    };
    report.wall_s = start.elapsed().as_secs_f64();
    report.memory_mb = kn_stress::bench::resident_mb();
    report
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_x8_run_is_held_to_the_design_ratio_over_the_x1_run() {
        let at = |scale, average| Report { scale, average: Some(average), ratio: Some(9.0), ..Report::default() };
        let mut runs = vec![at(1, 1.0), at(2, 2.0), at(8, 9.5)];
        ratio(&mut runs);
        assert!(runs[0].lines.is_empty() && runs[1].lines.is_empty());
        let line = &runs[2].lines[0];
        assert!((line.value - 9.5).abs() < 1e-12);
        assert!(!line.pass());
    }

    #[test]
    fn a_scene_that_cannot_be_named_is_refused_and_one_that_panics_is_a_contained_fault() {
        assert!(run(&Ask { picks: vec!["nothing-here".to_owned()], ..Ask::default() }, Mode::Measure).is_err());
        let family = Family {
            name: "test",
            about: "",
            scenes: || vec!["X"],
            find: |_| Some("X"),
            defaults: |_| (1, 0),
            measure: |_, _| -> Option<Report> { panic!("the scene broke") },
            hashes: |_, _, _| Vec::new(),
            soak: None,
            save: |_, _, _| None,
        };
        let silent = std::panic::take_hook();
        std::panic::set_hook(Box::new(|_| {}));
        let r = one(&family, "X", 1, &Ask::default(), Mode::Measure);
        std::panic::set_hook(silent);
        assert!(r.faulted());
        assert_eq!(r.fault.as_deref(), Some("panicked: the scene broke"));
        // A design not wired for long runs says so rather than failing, and one that is gives its stretches.
        let bare = one(&family, "X", 1, &Ask::default(), Mode::Soak);
        assert!(!bare.faulted(), "{bare:?}");
        assert!(bare.notes.iter().any(|(k, v)| k == "soak" && v.contains("not wired")), "{bare:?}");
        let wired = Family {
            soak: Some(|_, _, want| Some(kn_stress::soak::soak(want, || kn_stress::soak::Frame::plain(1.0)))),
            ..family
        };
        let ask = Ask { hours: (0.002, 0.001), ..Ask::default() };
        let long = one(&wired, "X", 1, &ask, Mode::Soak);
        assert!(!long.faulted(), "{long:?}");
        assert_eq!(long.lines.len(), 2, "a scene with no account has the two drifts and nothing else: {long:?}");
        assert!(long.notes.iter().any(|(k, _)| k == "stretch 2"), "{long:?}");
        // A design whose scenes keep accounts reports what they said: row R5.
        let keeps = Family {
            soak: Some(|_, _, want| {
                Some(kn_stress::soak::soak(want, || {
                    std::thread::sleep(std::time::Duration::from_micros(200));
                    kn_stress::soak::Frame::accounted(1.0, false, 0.004)
                }))
            }),
            ..family
        };
        let kept = one(&keeps, "X", 1, &ask, Mode::Soak);
        assert!(kept.fault.is_none(), "nothing panicked: {kept:?}");
        let names: Vec<&str> = kept.lines.iter().map(|l| l.what.as_str()).collect();
        assert!(names.contains(&"frames whose accounts did not balance"), "{names:?}");
        assert!(names.contains(&"energy no account explains"), "{names:?}");
        assert!(kept.faulted(), "frames that did not balance are a fault of the run: {kept:?}");
        assert!(kept.notes.iter().any(|(k, _)| k == "accounts"), "{kept:?}");
    }
}
