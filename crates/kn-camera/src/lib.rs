//! The person's camera (`docs/design/person-physiology-camera.md` §2.1; `PLAN.md` §25: first person on foot; plan
//! 1.35): a strictly read-only consumer of the person's state, so no setting here can change a trajectory.
//!
//! - [`vor`]: the vestibulo-ocular filter's parts: the smooth clamp, the head-tilt high pass, the angles.
//! - [`first_person`]: the first-person camera: the eye on the balance plan's path plus the head's own motion scaled
//!   and clamped as feel, the horizon held to 0.8° of roll and 1.0° of pitch (none with Horizon Lock), a fall that
//!   never spins the view and blends back over 0.35 s, the field of view and the inspect zoom, and the eye kept off
//!   the cab's trim.
//!
//! The crate is in the game group (rank 31, `person.md` §8.1) but its law is plain numbers with no Bevy yet, so it
//! builds and tests headless; the system that writes a `Camera3d`'s transform and projection from a [`View`] comes
//! with the person lab (plan 1.36; `docs/decisions.md` §466).
//!
//! [`View`]: first_person::View

pub mod first_person;
pub mod vor;

pub use first_person::{Fall, FirstPerson, Frame, Settings, View};
pub use vor::Tilt;
