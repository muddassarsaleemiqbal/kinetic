//! Structural members (plan, section 19.2: solvers, physics): a member's [`Section`] and material ([`Member`]),
//! the load a joint transmits ([`JointLoad`]) and the [`Stress`]es it causes, from which a member yields and
//! breaks at its material's real strengths, and a rigid group's welds as a [`Frame`] whose members' loads are
//! solved together, checked on a [`Schedule`], and by an [`Influence`] table where its loads act at fixed places. The world decides when a stressed joint breaks (`kn-physics`).
//!
//! It depends only on `kn-units`, `kn-math`, `kn-body` (for materials) and `kn-sparse` (the frame's solve). No Bevy.

mod check;
mod frame;
mod influence;
mod member;

pub use check::{SIXTY_HERTZ, Schedule, Watch};
pub use frame::{Beam, DAMPING, Frame, Impact, Load, Mode, Node, Relief, Response, Scratch};
pub use influence::{Check, Coefficients, Common, CutError, GUARD, Influence, InfluenceError, PointLoad, Verdict};
pub use member::{JointLoad, Member, Section, Stress};
