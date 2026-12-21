//! The person (`docs/design/person.md`; plan 1.35): one headless entry point to the person's crates, the input both
//! the player and the agent player send, and the person world's fixed-rate schedule.
//!
//! - [`input`]: [`PersonInput`], latched once a 240 Hz step from keyboard-and-mouse events, whoever sends them
//!   (`docs/agent-player.md`, `PLAN.md` R20), and the [`Intent`] it asks of the body: where to walk, how fast, where
//!   to look.
//! - [`world`]: [`PersonWorld`], the people's physiology once a second and the crowd at 30 Hz, both from the integer
//!   step count; its read-only [`Snapshot`] and a state hash.
//!
//! The body's physics (balance, motion and the hands on the world) is `kn-couple-person`'s, which feeds this world
//! what each person does and where they stand. The domain crates are re-exported under short names.

pub mod input;
pub mod world;

pub use input::{Buttons, Intent, Look, Pace, PersonInput};
pub use world::{PersonId, PersonWorld, Snapshot};

pub use kn_person_balance as balance;
pub use kn_person_body as body;
pub use kn_person_crowd as crowd;
pub use kn_person_interact as interact;
pub use kn_person_motion as motion;
pub use kn_person_physio as physio;
