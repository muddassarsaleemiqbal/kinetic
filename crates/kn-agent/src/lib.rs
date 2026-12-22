//! The agent player's protocol (plan, section 13.3).
//!
//! The agent player plays the game as a person does: it may send only what a person's keyboard and mouse send, and
//! it gets back only what a person gets: the picture on the screen, saved as an image. There is no command that reads
//! or changes the game's state directly, so anything the agent player can do, a player can do.
//!
//! A short clip of the screen ([`Command::Record`]) and a practised movement ([`Command::Together`]) are the same two
//! things, taken on frames that can be counted. [`Bench`] is the labs' list, which the game prints for
//! `kinetic --benches` as it would print its help.
//!
//! Every command is one JSON object on one line; the game answers each with one [`Reply`] line, in order.
//!
//! Part of the foundation (plan, section 19.2): the wire format shared by the game (`kn-agent-host`) and the agent
//! player's tool (`kn-play`), so the tool never builds Bevy. It depends only on `serde` and `serde_json`.

mod bench;
mod protocol;

pub use bench::{Bench, listed, round};
pub use protocol::{Button, Command, Reply, parse_command};

#[cfg(test)]
mod tests;
