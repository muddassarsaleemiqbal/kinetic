//! The person's body (`docs/design/person-body-balance.md` §1 and §4.3; plan 1.33): fifteen rigid segments and their
//! fourteen joints, sized from stature and mass, and the severity of an impact.
//!
//! - [`anthro`]: de Leva's (1996) segment mass fractions, centres of mass and radii of gyration, scaled from a
//!   stature and a mass ([`Build`]), with workwear and boots added where they are worn.
//! - [`skeleton`]: the segments and joints, and the body laid out standing ([`Layout`]): each segment's mass, inertia,
//!   collider and place, each joint's anchor and axis, and the whole body's centre of mass.
//! - [`limits`]: each joint's range of motion and peak torque (Pheasant & Haslegrave 2006; Winter 2009; Chaffin,
//!   Andersson & Martin 2006), and the check of every segment against the real-world ranges (`kn-limits`).
//! - [`impact`]: the Head Injury Criterion over 15 ms (NHTSA FMVSS 208) and the impact-severity table that maps a
//!   surface pair and a normal impact speed to HIC and peak g, independent of the solver's step.
//!
//! The crate is data and laws on the foundation alone (`person` group, rank 10): no world and no solver. Joining the
//! body to the multibody world is `kn-couple-person`'s. Vectors are `kn-math`'s `DVec3` in SI units, y up; the body
//! stands facing +x with its right side towards +z.

pub mod anthro;
pub mod impact;
pub mod limits;
pub mod skeleton;

pub use anthro::Build;
pub use impact::{ImpactEvent, Severity, SurfacePair, hic15};
pub use skeleton::{Joint, JointKind, Layout, Segment, SegmentBody};
