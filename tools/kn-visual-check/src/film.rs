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

/// The clips' folders under a bench's own.
pub const CLIPS: [&str; 3] = ["still", "glide", "running"];

fn key(code: &str, down: bool) -> Command {
    Command::Key { code: code.to_owned(), down }
}

/// Everything the hands do to film `bench` into `folder`.
#[must_use]
pub fn movement(bench: &Bench, folder: &Path, lengths: Lengths) -> Command {
    let press = |code: &str| [key(code, true), key(code, false)];
    let wait = |frames| Command::Wait { frames };
    let [still, glide, running] = CLIPS.map(|c| folder.join(c).to_string_lossy().into_owned());
    let record = |frames, path, dx| Command::Record { frames, path, dx, dy: 0.0 };
    let look = |down| Command::MouseButton { button: Button::Right, down };
    let mut steps = vec![wait(10)];
    for code in &bench.keys {
        steps.extend(press(code));
        // A key goes down once its last one is up, and the bench is drawn before the next.
        steps.push(wait(2));
    }
    steps.push(wait(lengths.settle));
    steps.extend(press("F4"));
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

/// Films `bench` with the game at `game`, the lab standing `far` metres from the origin if so asked, and returns the
/// folder of its clips.
///
/// # Errors
///
/// Why it could not be filmed.
pub fn film(
    game: &str,
    bench: &Bench,
    folder: PathBuf,
    port: u16,
    far: Option<f64>,
    lengths: Lengths,
) -> Result<PathBuf, String> {
    let options = Options { game: game.to_owned(), port, lab: Some(bench.lab.clone()), steady: true, far };
    let folder = std::path::absolute(folder).map_err(|e| e.to_string())?;
    Game::start(&options)?.play(&movement(bench, &folder, lengths))?;
    Ok(folder)
}
