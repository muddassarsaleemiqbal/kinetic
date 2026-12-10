//! Structural members (plan, section 19.2: solvers, physics): a member's [`Section`] and material ([`Member`]),
//! the load a joint transmits ([`JointLoad`]) and the [`Stress`]es it causes, from which a member yields and
//! breaks at its material's real strengths. The world decides when a stressed joint breaks (`kn-physics`).
//!
//! It depends only on `kn-units`, `kn-math` and `kn-body` (for materials). No Bevy.

mod member;

pub use member::{JointLoad, Member, Section, Stress};
