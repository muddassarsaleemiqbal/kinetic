//! The agent player's way in (plan, section 13.3): a local connection that carries only a person's inputs in, and
//! only the screen's picture out. The game draws into a picture of its own, which the window shows and the
//! screenshots are taken from, so a covered window still gives true screenshots (`screen`).
//!
//! Started with `--agent 127.0.0.1:PORT`, and with `--steady` on a clock that counts frames instead of seconds. Each command becomes the same input message the window system makes from
//! a real keyboard or mouse, written before Bevy's input systems run, so the game cannot tell the agent player from
//! a person.
//!
//! Part of the game layer (plan, section 19.2). It depends only on Bevy and `kn-agent` (the wire format).

mod film;
mod inject;
mod input;
mod link;
mod plugin;
mod pointer;
mod screen;
mod window;

pub use link::Link;
pub use plugin::AgentPlugin;
pub use window::window;
