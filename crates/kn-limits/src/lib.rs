//! The real-world ranges the core simulates, in one place (owner, 2026-12-11; `docs/decisions.md` §19). A player
//! builds only what exists, so a body or joint outside them is refused with an error rather than simulated, and the
//! fuzzer draws only from inside them.
//!
//! - **Size:** a part's smallest dimension is at least 5 mm, the builder's smallest real part (owner).
//! - **Density:** from 1 kg/m³, the order of the lightest foams and aerogels (silica aerogels reach a few kg/m³:
//!   Hüsing and Schubert, "Aerogels: airy materials: chemistry, structure, and properties", *Angewandte Chemie
//!   International Edition* 37, 22-45, 1998), to 22,600 kg/m³, osmium's 22.59 g/cm³ at 20 °C
//!   (*CRC Handbook of Chemistry and Physics*, "Density of the elements"), the densest element. A body given its
//!   mass outright (a rigid group) is held to the same range over its shape's volume.
//! - **Mass ratio across a joint:** at most 10,000 between the two moving bodies it joins: a 5 kg sling link under a
//!   50 t lift, or a 10 g lever on a 100 kg part. Scene A's slings, 5 kg links under 4.6 t, are 1 to 920. A joint to a
//!   static body has no ratio.
//!
//! A foundation crate (`docs/design/consistency.md` §1.1), so the person's crates and the part families can check
//! the ranges without depending on physics; `kn_physics::limits` re-exports it and adds the check of a whole body.

mod error;
mod ranges;

pub use error::BodyError;
pub use ranges::{
    DENSEST_DENSITY, LARGEST_MASS_RATIO, LIGHTEST_DENSITY, SMALLEST_PART, check_density, check_size, ratio_allowed,
};
