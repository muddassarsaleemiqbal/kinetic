//! The commands and replies, one JSON object a line.

use serde::{Deserialize, Serialize};

/// A mouse button.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Button {
    /// The left button.
    Left,
    /// The right button.
    Right,
    /// The middle button (the wheel pressed).
    Middle,
}

/// What the agent player does, one input at a time, as a person's hands would.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "cmd", rename_all = "snake_case")]
pub enum Command {
    /// A key pressed (`down: true`) or released, by its physical key name as Bevy names it (`"KeyW"`, `"Space"`,
    /// `"F3"`, `"ArrowUp"`, `"ShiftLeft"`).
    Key {
        /// The physical key.
        code: String,
        /// Pressed or released.
        down: bool,
    },
    /// The pointer moved to a position in the window, in logical pixels from its top-left corner.
    MouseMove {
        /// Pixels from the left edge.
        x: f32,
        /// Pixels from the top edge.
        y: f32,
    },
    /// The mouse moved by a distance with the pointer captured (looking around), in the mouse's own counts.
    MouseMotion {
        /// Rightward motion.
        dx: f32,
        /// Downward motion.
        dy: f32,
    },
    /// A mouse button pressed or released.
    MouseButton {
        /// Which button.
        button: Button,
        /// Pressed or released.
        down: bool,
    },
    /// The wheel turned, in lines; positive is away from the person.
    Wheel {
        /// Lines turned.
        lines: f32,
    },
    /// Do nothing while the game runs this many frames.
    Wait {
        /// Frames to wait.
        frames: u32,
    },
    /// Save what the screen shows now as a PNG at `path`.
    Screenshot {
        /// Where to save it.
        path: String,
    },
    /// Save what the screen shows on each of the next `frames` frames in a row, as `0000.png`, `0001.png` and so on
    /// in the folder `path`: a film of the screen, as a person's own recorder would take. While it runs, the mouse
    /// goes on moving by (`dx`, `dy`) counts a frame, as a hand turning steadily would, and keys held stay held; the
    /// game's clock moves exactly one sixtieth of a second a frame, however long saving takes.
    Record {
        /// How many frames to save.
        frames: u32,
        /// The folder to save them in, made if it is not there.
        path: String,
        /// The mouse's rightward motion each frame, in its own counts.
        #[serde(default)]
        dx: f32,
        /// Its downward motion each frame.
        #[serde(default)]
        dy: f32,
    },
    /// Several commands as one practised movement: each is carried out on the frame after the one before it is done,
    /// so the same movement takes the same frames every time. Answered once, when all are done, or at the first that
    /// is refused.
    Together {
        /// The commands, in order.
        steps: Vec<Command>,
    },
    /// Close the game, as a person closing its window.
    Quit,
}

/// The game's answer to one [`Command`].
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "reply", rename_all = "snake_case")]
pub enum Reply {
    /// The command was carried out on this frame.
    Done {
        /// The frame it took effect on.
        frame: u64,
    },
    /// The screen was saved.
    Saved {
        /// Where it was saved.
        path: String,
        /// The frame it shows.
        frame: u64,
    },
    /// The command could not be carried out, and why.
    Refused {
        /// Why, in plain words.
        reason: String,
    },
}

/// Reads one command from one line of JSON.
///
/// # Errors
///
/// The line's text, if it is not a command.
pub fn parse_command(line: &str) -> Result<Command, String> {
    serde_json::from_str(line).map_err(|e| format!("not a command ({e}): {line}"))
}
