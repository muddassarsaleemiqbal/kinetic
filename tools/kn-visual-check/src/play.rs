//! One bench played: every key pressed, and what came of each; or keys pressed at random.

use std::path::{Path, PathBuf};
use std::time::Instant;

use kn_agent::Bench;
use kn_play::{Game, Options};
use kn_visual_check::fault::Fault;
use kn_visual_check::frame::{Frame, clip};
use kn_visual_check::inside::Book;
use kn_visual_check::mashed::Mash;
use kn_visual_check::moving::{Motion, faults};
use kn_visual_check::played::{CLIPS, KEYS, Press, opening, pressing};
use kn_visual_check::report::{Outcome, Shown, cut};
use kn_visual_check::{empty, hole, still};

use crate::bench::Settings;

/// Faults of one press shown, the worst.
const SHOWN: usize = 2;
/// How many keys a bench takes at random, and the last of them told with a fault.
const MASHED: usize = 300;
const LAST: usize = 8;
/// The longest that may take, s: the largest scenes give a few pictures a second.
const LONGEST: f64 = 90.0;
/// What Bevy writes as an error when nothing is to be drawn, which is what was asked for.
const BLIND: &str = "Sub app did not exist";

/// One run of the game on a bench, and what it writes.
struct Run {
    game: Game,
    log: PathBuf,
    /// How many lines of the log are told.
    told: usize,
    book: Book,
}

impl Run {
    fn start(s: &Settings, bench: &Bench, folder: &Path, (n, blind): (usize, bool)) -> Result<Self, String> {
        let (log, book) = (folder.join(format!("log-{n}.txt")), folder.join(format!("inside-{n}.jsonl")));
        let options = Options {
            game: s.game.clone(),
            port: s.port,
            lab: Some(bench.lab.clone()),
            steady: true,
            arguments: ["--check".into(), book.to_string_lossy().into_owned()]
                .into_iter()
                .chain(blind.then(|| "--blind".into()))
                .collect(),
            log: Some(log.clone()),
            old: false,
        };
        let mut game = Game::start(&options)?;
        game.play(&opening(bench, s.lengths))?;
        Ok(Self { game, log, told: 0, book: Book::new(book) })
    }

    /// The errors it has written since the last time.
    fn errors(&mut self) -> Vec<String> {
        let text = std::fs::read(&self.log).unwrap_or_default();
        let text = String::from_utf8_lossy(&text);
        let new: Vec<&str> = text.lines().skip(self.told).collect();
        self.told += new.len();
        let bad = |l: &&&str| ["ERROR", "panicked at"].iter().any(|word| l.contains(word)) && !l.contains(BLIND);
        let mut out: Vec<String> = new.iter().filter(bad).map(|l| (*l).trim().to_owned()).collect();
        out.dedup();
        out
    }
}

/// What is wrong with the two clips in `folder`, worst first.
fn look(folder: &Path) -> Result<Vec<(usize, Fault, Vec<Frame>)>, String> {
    let [held, running] = CLIPS.map(|c| clip(&folder.join(c)));
    let (held, running) = (held?, running?);
    let mut found: Vec<(usize, Fault)> = still::unsteady(&held).into_iter().map(|f| (0, f)).collect();
    if let Some(first) = held.first() {
        found.extend(hole::holes(first, 0).into_iter().chain(empty::empty(first, 0)).map(|f| (0, f)));
    }
    found.extend(faults(&running, Motion::Running).into_iter().map(|f| (1, f)));
    found.sort_by_key(|(_, f)| core::cmp::Reverse(f.weight()));
    let frames = |n: usize| if n == 0 { &held } else { &running };
    let near =
        |n: usize, f: &Fault| frames(n).iter().skip(f.frame.saturating_sub(1)).take(3).cloned().collect::<Vec<_>>();
    Ok(found.into_iter().map(|(n, f)| (n, f, near(n, &f))).collect())
}

/// Plays `bench` and says what went wrong and on which key.
pub(crate) fn play(s: &Settings, bench: &Bench) -> Outcome {
    within(s, bench, |folder, outcome| presses(s, bench, folder, outcome))
}

/// Presses keys on `bench` in an order drawn from `seed`, and says what went wrong and after which.
pub(crate) fn mash(s: &Settings, bench: &Bench, (benches, seed): (&[Bench], u64)) -> Outcome {
    within(s, bench, |folder, outcome| {
        let mut run = Run::start(s, bench, folder, (0, true))?;
        let began = Instant::now();
        let mut last: Vec<&str> = Vec::new();
        for (n, (code, pressing)) in Mash::new(bench, benches, seed).take(MASHED).enumerate() {
            last.push(code);
            let ended = run.game.play(&pressing).err();
            let mut wrong = run.errors();
            wrong.extend(run.book.news().unwrap_or_default());
            wrong.extend(ended.clone());
            let after = last.iter().rev().take(LAST).rev().copied().collect::<Vec<_>>().join(" ");
            outcome.inside.faults.extend(wrong.into_iter().map(|e| format!("press {n}, after {after}: {e}")));
            if ended.is_some() || began.elapsed().as_secs_f64() > LONGEST {
                break;
            }
        }
        Ok(())
    })
}

/// The outcome of `plays` in a folder of the bench's own.
fn within(s: &Settings, bench: &Bench, plays: impl FnOnce(&Path, &mut Outcome) -> Result<(), String>) -> Outcome {
    let mut outcome = Outcome { bench: format!("{}/{}", bench.lab, bench.name), ..Outcome::default() };
    let folder = s.out.join(&bench.lab).join(&bench.name);
    let _ = std::fs::remove_dir_all(&folder);
    if let Err(e) = std::fs::create_dir_all(&folder).map_err(|e| e.to_string()).and_then(|()| {
        let folder = std::path::absolute(&folder).map_err(|e| e.to_string())?;
        plays(&folder, &mut outcome)
    }) {
        outcome.error = Some(e);
    }
    outcome
}

fn presses(s: &Settings, bench: &Bench, folder: &Path, outcome: &mut Outcome) -> Result<(), String> {
    let mut runs = 0;
    let mut run = Run::start(s, bench, folder, (runs, false))?;
    let mut opened = run.errors();
    opened.extend(run.book.news()?);
    outcome.inside.faults.extend(opened.into_iter().map(|e| format!("opened: {e}")));
    for code in KEYS {
        for time in ["first", "second"] {
            let at = folder.join(format!("{code}-{time}"));
            let ended = run.game.play(&pressing(code, &at, Press::default())).err();
            let mut wrong = run.errors();
            wrong.extend(run.book.news().unwrap_or_default());
            wrong.extend(ended.clone());
            outcome.inside.faults.extend(wrong.into_iter().map(|e| format!("{code}, {time} press: {e}")));
            if ended.is_some() {
                // The bench is opened afresh for the keys left.
                runs += 1;
                drop(run);
                run = Run::start(s, bench, folder, (runs, false))?;
                break;
            }
            let found = look(&at)?;
            outcome.found += found.len();
            for (i, (n, fault, frames)) in found.into_iter().take(SHOWN).enumerate() {
                let clip = format!("{code}-{time}/{}", CLIPS.get(n).copied().unwrap_or(""));
                let mut pictures = Vec::new();
                for (k, frame) in frames.iter().enumerate() {
                    let path = folder.join(format!("{code}-{time}-{i}-{k}.png"));
                    if cut(frame, fault.area).write(&path).is_ok() {
                        pictures.push(format!("{}/{}/{code}-{time}-{i}-{k}.png", bench.lab, bench.name));
                    }
                }
                outcome.shown.push(Shown { clip, fault, pictures });
            }
            if !s.keep {
                let _ = std::fs::remove_dir_all(&at);
            }
        }
    }
    Ok(())
}
