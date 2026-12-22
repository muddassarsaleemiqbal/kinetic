//! One bench filmed near and far, and its clips looked through.

use std::path::{Path, PathBuf};

use kn_agent::Bench;
use kn_visual_check::fault::Fault;
use kn_visual_check::film::{CLIPS, Lengths, film};
use kn_visual_check::frame::{Frame, clip};
use kn_visual_check::moving::{Motion, faults};
use kn_visual_check::report::{Outcome, Shown, cut};
use kn_visual_check::{hole, still, twin};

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

/// Films `bench` at the origin and far from it, both at once, and says what is wrong with it.
pub(crate) fn check(s: &Settings, bench: &Bench) -> Outcome {
    let name = format!("{}/{}", bench.lab, bench.name);
    let folder = s.out.join(&bench.lab).join(&bench.name);
    let mut outcome = Outcome { bench: name, plant: bench.plant.clone(), ..Outcome::default() };
    if !s.look {
        let _ = std::fs::remove_dir_all(&folder);
    }
    let shoot = |place: &str, port, far| {
        if s.look { Ok(folder.join(place)) } else { film(&s.game, bench, folder.join(place), port, far, s.lengths) }
    };
    let (near, far) = std::thread::scope(|scope| {
        let far = scope.spawn(|| shoot("far", s.port + 1, Some(FAR)));
        (shoot("near", s.port, None), far.join().unwrap_or_else(|_| Err("the far filming failed".into())))
    });
    match near.and_then(|n| Ok((n, far?))).and_then(|(n, f)| Ok((Clips::read(&n)?, Clips::read(&f)?))) {
        Ok((near, far)) => look(s, &folder, &near, &far, &mut outcome),
        Err(e) => outcome.error = Some(e),
    }
    if !s.keep && !s.look {
        for place in ["near", "far"] {
            let _ = std::fs::remove_dir_all(folder.join(place));
        }
    }
    outcome
}

/// Looks through both places' clips and cuts out the worst of what is found.
fn look(s: &Settings, folder: &Path, near: &Clips, far: &Clips, outcome: &mut Outcome) {
    let mut found: Vec<(&str, usize, Fault, &[Frame])> = Vec::new();
    for (place, clips) in [("near", near), ("far", far)] {
        let Clips([still, glide, running]) = clips;
        let holes = still.first().map(|f| hole::holes(f, 0)).unwrap_or_default();
        let each = [
            (0, [still::unsteady(still), holes].concat(), still),
            (1, faults(glide, Motion::Glide), glide),
            (2, faults(running, Motion::Running), running),
        ];
        for (n, list, frames) in each {
            found.extend(list.into_iter().map(|f| (place, n, f, frames.as_slice())));
        }
    }
    for (n, (a, b)) in near.0.iter().zip(&far.0).enumerate().take(2) {
        found.extend(twin::differs(a, b).into_iter().map(|f| ("far", n, f, b.as_slice())));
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
