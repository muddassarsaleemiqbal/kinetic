//! Contact detection (plan, section 19.2: solvers, physics): the broad phase's candidate pairs from enlarged bounds
//! kept from step to step ([`Broad`]), the narrow phase's contact points from parry's manifolds
//! ([`narrow_phase`]), each body as it was at the step's start ([`Now`]), and the step's points in one flat,
//! sorted set ([`ContactSet`]) whose impulses the solvers keep for warm starting. Everything is ordered by body
//! index, so the result never depends on the thread count or timing.
//!
//! It depends only on `kn-math` and `kn-body` (whose records carry the shapes and colliders), and on parry for the
//! manifolds. No Bevy.

mod broad;
mod narrow;
mod now;
mod path;
mod point;
pub mod probe;
mod set;

pub use broad::Broad;
pub use narrow::{narrow_active, narrow_phase, refresh_kept, sleepers_keep, stale};
pub use now::Now;
pub use point::{ContactPoint, Mean, shared_point, tangents};
pub use set::{ContactSet, Found, PairEntry};
