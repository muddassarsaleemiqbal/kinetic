//! Alignments (`docs/design/world-roads.md` §2.2, `rail.md` §6.1; plan 1.13): the centrelines rail and road are built
//! on, parameterised by their exact arc length `s`.
//!
//! A [`Plan`] is a run of straights, circular arcs and Euler clothoids (curvature linear in `s`), each starting where
//! the last ends, with its heading and its curvature continuous through clothoids. A [`Profile`] gives the height
//! along it, tangent grades joined by parabolic vertical curves. A [`Ramp`] gives any quantity stationed along it and
//! linear between stations: a track's cant, a road's superelevation, a gauge's widening.
//!
//! This is foundation rank 3 (`docs/design/consistency.md` §1.2): `kn-rail-network` and `kn-world-road` both build on
//! it, so there is one copy of the geometry. Everything is deterministic (`libm`), with no world and no units of its
//! own beyond `kn-units`.

pub mod plan;
pub mod profile;

pub use plan::{Piece, Plan, Pose, Projection, Sample};
pub use profile::{Grade, Profile, Ramp};
