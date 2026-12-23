//! Filming a bench: what a person's hands do to see whether it flickers.
//!
//! The keys open the bench and let it run two seconds, `F4` clears the panels and `Space` holds it; then three clips are
//! taken: from a still camera, from one that slides past and turns with the fly keys, and, let go again, of the bench
//! running. Each step takes its own frame ([`Command::Together`]) on the steady clock, so the bench is held at the same
//! moment every time, wherever it stands.

use std::path::{Path, PathBuf};

use kn_agent::{Bench, Button, Command};
use kn_play::{Game, Options};

/// How long each part of a filming is, in frames.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Lengths {
    /// The bench runs before it is held.
    pub settle: u32,
    /// The clip from a still camera.
    pub still: u32,
    /// The clip from a sliding one.
    pub glide: u32,
    /// The clip of the bench running.
    pub running: u32,
}

impl Default for Lengths {
    /// Two seconds, then the clips of `look-stability.md` §4.1.
    fn default() -> Self {
        Self { settle: 120, still: 64, glide: 96, running: 96 }
    }
}

/// The glide's turn, in the mouse's counts a frame: ten degrees over 96 frames, back towards what the camera slides
/// past.
const TURN: f32 = -0.6;

/// How often the bench is built again (`R`) after it was once, the frames between, and those it is given to settle.
pub(crate) const AGAIN: (u32, u32, u32) = (4, 6, 12);

/// The clips' folders under a bench's own.
pub const CLIPS: [&str; 3] = ["still", "glide", "running"];

pub(crate) fn key(code: &str, down: bool) -> Command {
    Command::Key { code: code.to_owned(), down }
}

pub(crate) fn press(code: &str) -> [Command; 2] {
    [key(code, true), key(code, false)]
}

pub(crate) const fn wait(frames: u32) -> Command {
    Command::Wait { frames }
}

/// The steps that open `bench`, build it afresh, let it run for `settle` frames and clear its panels.
pub(crate) fn open(bench: &Bench, settle: u32) -> Vec<Command> {
    let mut steps = vec![wait(10)];
    for code in &bench.keys {
        steps.extend(press(code));
        // A key goes down once its last one is up, and the bench is drawn before the next.
        steps.push(wait(2));
    }
    // A bench the lab opens on has run since the game started, for as many frames as this machine took to say so: it
    // is built again, so that it starts from its first beat here like every other.
    steps.extend(press("KeyR"));
    steps.push(wait(settle));
    steps.extend(press("F4"));
    steps
}

/// Everything the hands do to film `bench` into `folder`.
#[must_use]
pub fn movement(bench: &Bench, folder: &Path, lengths: Lengths) -> Command {
    let [still, glide, running] = CLIPS.map(|c| folder.join(c).to_string_lossy().into_owned());
    let record = |frames, path, dx| Command::Record { frames, path, dx, dy: 0.0 };
    let look = |down| Command::MouseButton { button: Button::Right, down };
    let mut steps = open(bench, lengths.settle);
    steps.extend(press("Space"));
    steps.push(wait(3));
    steps.push(record(lengths.still, still, 0.0));
    steps.extend([key("AltLeft", true), key("KeyD", true), look(true)]);
    steps.push(record(lengths.glide, glide, TURN));
    steps.extend([look(false), key("KeyD", false), key("AltLeft", false)]);
    steps.extend(press("Space"));
    steps.push(wait(5));
    steps.push(record(lengths.running, running, 0.0));
    Command::Together { steps }
}

/// Building the bench again and again (`R`), for the count of what each leaves behind ([`crate::inside`]).
fn again() -> Command {
    let (times, between, settled) = AGAIN;
    let once = [key("KeyR", true), key("KeyR", false), wait(between)];
    let mut steps = once.to_vec();
    steps.push(wait(settled));
    steps.extend((0..times).flat_map(|_| once.clone()));
    steps.push(wait(settled));
    Command::Together { steps }
}

/// How one filming of a bench goes.
#[derive(Clone, Debug)]
pub struct Shoot {
    /// Where its clips go.
    pub folder: PathBuf,
    /// The port the game listens on.
    pub port: u16,
    /// What else the game is told on its command line.
    pub arguments: Vec<String>,
    /// How long its parts are.
    pub lengths: Lengths,
    /// The bench is built again and again after it.
    pub again: bool,
}

/// Films `bench` with the game at `game` and returns the folder of its clips.
///
/// # Errors
///
/// Why it could not be filmed.
pub fn film(game: &str, bench: &Bench, shoot: &Shoot) -> Result<PathBuf, String> {
    let (lab, arguments) = (Some(bench.lab.clone()), shoot.arguments.clone());
    let options =
        Options { game: game.to_owned(), port: shoot.port, lab, steady: true, arguments, log: None, old: false };
    let folder = std::path::absolute(&shoot.folder).map_err(|e| e.to_string())?;
    let mut game = Game::start(&options)?;
    game.play(&movement(bench, &folder, shoot.lengths))?;
    if shoot.again {
        game.play(&again())?;
    }
    Ok(folder)
}
