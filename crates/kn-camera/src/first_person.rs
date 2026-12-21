//! The first-person camera (`person-physiology-camera.md` §2.1).
//!
//! - [`Frame`]: what the camera reads of the person each 60 Hz frame.
//! - [`Settings`]: the player's comfort settings: head-motion scale, Horizon Lock, field of view.
//! - [`FirstPerson`]: the filter's state, and the [`View`] it gives.

mod camera;
mod parts;

pub use camera::FirstPerson;
pub use parts::{Fall, Frame, Settings, View};

#[cfg(test)]
mod tests;
