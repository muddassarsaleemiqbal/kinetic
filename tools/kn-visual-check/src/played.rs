//! Playing a bench: every key a person could press on it, one after another, and what each leaves on the screen.
//!
//! The bench is opened as for filming and its panels cleared. Then each key of [`KEYS`] is pressed and the bench let run on;
//! it is held for a short clip that must not change, and let go for one that must not flicker. Each is pressed twice, so that
//! what it turned on is turned off again and the next key meets the bench as the last did. The lab's own bench keys are left out, for they are other benches,
//! and so are those that hold the bench or build it again. A key the lab gives no meaning to costs a second.

use std::path::Path;

use kn_agent::{Bench, Command};

use crate::film::{Lengths, key, open, press, wait};

/// The keys, in the order they are pressed: the letters the fly camera leaves free, then the ones a lab may share with
/// it, then the rest of the board.
pub const KEYS: [&str; 36] = [
    "KeyB",
    "KeyC",
    "KeyF",
    "KeyG",
    "KeyH",
    "KeyI",
    "KeyJ",
    "KeyK",
    "KeyL",
    "KeyM",
    "KeyN",
    "KeyO",
    "KeyP",
    "KeyT",
    "KeyU",
    "KeyV",
    "KeyX",
    "KeyY",
    "KeyZ",
    "BracketLeft",
    "BracketRight",
    "Minus",
    "Equal",
    "Comma",
    "Period",
    "ArrowUp",
    "ArrowDown",
    "ArrowLeft",
    "ArrowRight",
    "Enter",
    "KeyQ",
    "KeyE",
    "Backspace",
    "Backslash",
    "Semicolon",
    "Quote",
];

/// The clips' folders under a press's own.
pub const CLIPS: [&str; 2] = ["still", "running"];

/// How long the parts of a press are, in frames.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Press {
    /// The key is held down: a push on a lever as a person gives one.
    pub down: u32,
    /// The bench runs on after it.
    pub after: u32,
    /// The clip of it held.
    pub still: u32,
    /// The clip of it running.
    pub running: u32,
}

impl Default for Press {
    fn default() -> Self {
        Self { down: 6, after: 20, still: 3, running: 12 }
    }
}

/// Opening `bench` to be played.
#[must_use]
pub fn opening(bench: &Bench, lengths: Lengths) -> Command {
    let mut steps = open(bench, lengths.settle);
    steps.push(wait(3));
    Command::Together { steps }
}

/// One press of `code`, its clips written in `folder`.
#[must_use]
pub fn pressing(code: &str, folder: &Path, p: Press) -> Command {
    let record = |frames, clip: &str| {
        let path = folder.join(clip).to_string_lossy().into_owned();
        Command::Record { frames, path, dx: 0.0, dy: 0.0 }
    };
    let [still, running] = CLIPS;
    let mut steps = vec![key(code, true), wait(p.down), key(code, false), wait(p.after)];
    steps.extend(press("Space"));
    steps.extend([wait(3), record(p.still, still)]);
    steps.extend(press("Space"));
    steps.extend([wait(5), record(p.running, running)]);
    Command::Together { steps }
}
