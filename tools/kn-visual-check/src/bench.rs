//! One bench filmed near, far and with nothing culled, and its clips looked through.

use std::path::{Path, PathBuf};

use kn_agent::Bench;
use kn_visual_check::fault::{Fault, Kind};
use kn_visual_check::film::{CLIPS, Lengths, Shoot, film};
use kn_visual_check::frame::{Frame, clip};
use kn_visual_check::moving::{Motion, faults};
use kn_visual_check::report::{Outcome, Shown, cut};
use kn_visual_check::{empty, hole, inside, still, twin};

/// How far the far twin stands, m.
const FAR: f64 = 60_000.0;
/// Faults of a bench shown, the worst.
const SHOWN: usize = 6;

/// How the check runs.
pub(crate) struct Settings {
    pub(crate) game: String,
    pub(crate) out: PathBuf,
    pub(crate) port: u16,
    pub(crate) lengths: Lengths,
    /// The clips are kept, and with `look` those kept before are looked through again instead of filming.
    pub(crate) keep: bool,
    pub(crate) look: bool,
}

/// The three clips taken at one place, by `CLIPS`.
struct Clips([Vec<Frame>; 3]);

impl Clips {
    fn read(folder: &Path) -> Result<Self, String> {
        let [still, glide, running] = CLIPS.map(|c| clip(&folder.join(c)));
        Ok(Self([still?, glide?, running?]))
    }
}

/// Films `bench` at the origin, far from it, and at the origin with everything drawn and checked from inside, all at
/// once, and says what is wrong with it.
pub(crate) fn check(s: &Settings, bench: &Bench) -> Outcome {
    let name = format!("{}/{}", bench.lab, bench.name);
    let folder = s.out.join(&bench.lab).join(&bench.name);
    let mut outcome = Outcome { bench: name, plant: bench.plant.clone(), ..Outcome::default() };
    if !s.look {
        let _ = std::fs::remove_dir_all(&folder);
    }
    let book = folder.join("inside.jsonl");
    let shoot = |place: &str, port, arguments, again| {
        let folder = folder.join(place);
        let shoot = Shoot { folder: folder.clone(), port, arguments, lengths: s.lengths, again };
        if s.look { Ok(folder) } else { film(&s.game, bench, &shoot) }
    };
    let clips = std::thread::scope(|scope| -> Result<[Clips; 3], String> {
        let _ = std::fs::create_dir_all(&folder);
        let book = std::path::absolute(&book).map_err(|e| e.to_string())?.to_string_lossy().into_owned();
        let far = scope.spawn(|| shoot("far", s.port + 1, vec!["--far".into(), FAR.to_string()], false));
        let all = scope.spawn(|| shoot("all", s.port + 2, vec!["--uncull".into(), "--check".into(), book], true));
        let near = shoot("near", s.port, Vec::new(), false);
        let done = |filming: std::thread::ScopedJoinHandle<Result<PathBuf, String>>| {
            Clips::read(&filming.join().unwrap_or_else(|_| Err("a filming failed".into()))?)
        };
        let (far, all) = (done(far), done(all));
        Ok([Clips::read(&near?)?, far?, all?])
    });
    match clips.and_then(|clips| Ok((clips, inside::read(&book, bench)?))) {
        Ok((clips, inside)) => {
            outcome.inside = inside;
            look(s, bench, (&folder, &clips), &mut outcome);
        }
        Err(e) => outcome.error = Some(e),
    }
    if !s.keep && !s.look {
        for place in ["near", "far", "all"] {
            let _ = std::fs::remove_dir_all(folder.join(place));
        }
    }
    outcome
}

/// What is wrong with the `n`th of a place's clips by itself.
fn search(n: usize, frames: &[Frame]) -> Vec<Fault> {
    match n {
        0 => {
            let mut found = still::unsteady(frames);
            if let Some(first) = frames.first() {
                found.extend(hole::holes(first, 0));
                found.extend(empty::empty(first, 0));
            }
            found
        }
        1 => faults(frames, Motion::Glide),
        _ => faults(frames, Motion::Running),
    }
}

/// Looks through the clips and cuts out the worst of what is found. A bench something sweeps over is not searched for flashes as
/// it runs, for the film cannot tell the two apart; its clips are held against each other all the same.
fn look(s: &Settings, bench: &Bench, (folder, [near, far, all]): (&Path, &[Clips; 3]), outcome: &mut Outcome) {
    let mut found: Vec<(&str, usize, Fault, &[Frame])> = Vec::new();
    for (place, clips) in [("near", near), ("far", far)] {
        for (n, frames) in clips.0.iter().enumerate() {
            // A far clip that is the near one bit for bit has nothing new to look for.
            if bench.sweeps && CLIPS.get(n) == Some(&"running") {
                continue;
            }
            if place == "near" || near.0.get(n) != Some(frames) {
                found.extend(search(n, frames).into_iter().map(|f| (place, n, f, frames.as_slice())));
            }
        }
    }
    // The same from 60 km out, and the same with nothing left undrawn for being out of view.
    for (place, kind, twin) in [("far", Kind::Far, far), ("all", Kind::Culled, all)] {
        for (n, (a, b)) in near.0.iter().zip(&twin.0).enumerate() {
            found.extend(twin::differs(a, b, kind).into_iter().map(|f| (place, n, f, b.as_slice())));
        }
    }
    outcome.found = found.len();
    found.sort_by_key(|(.., f, _)| core::cmp::Reverse(f.weight()));
    for (i, (place, n, fault, frames)) in found.into_iter().take(SHOWN).enumerate() {
        let clip = format!("{place}/{}", CLIPS.get(n).copied().unwrap_or(""));
        let mut pictures = Vec::new();
        for (k, at) in (fault.frame.saturating_sub(1)..=fault.frame + 1).enumerate() {
            let Some(frame) = frames.get(at) else { continue };
            let path = folder.join(format!("fault-{i}-{k}.png"));
            if cut(frame, fault.area).write(&path).is_ok() {
                let shown = path.strip_prefix(&s.out).unwrap_or(&path);
                pictures.push(shown.to_string_lossy().into_owned());
            }
        }
        outcome.shown.push(Shown { clip, fault, pictures });
    }
}
