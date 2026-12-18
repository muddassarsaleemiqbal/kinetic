//! The segments, the joints that join them into one tree rooted at the pelvis, and the body laid out standing.
//!
//! Fifteen segments and fourteen joints, ten balls and four hinges: 34 joint degrees of freedom and the pelvis's six
//! (`person-body-balance.md` §1.1). A ball wrist carries the forearm's pronation, so each arm has seven degrees of
//! freedom with only balls and hinges and no massless links.

mod joint;
mod layout;
mod segment;

pub use joint::{Joint, JointKind};
pub use layout::{JointPlace, Layout, SegmentBody, Side};
pub use segment::Segment;

#[cfg(test)]
mod tests;
