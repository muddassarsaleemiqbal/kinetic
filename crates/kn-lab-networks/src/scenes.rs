//! The four benches, side by side along x.

mod ac;
mod dc;
mod hydraulic;
mod parts;
mod thermal;

use super::bench::Bench;
use super::kit::Kit;

/// The distance between benches' centres, m.
pub(super) const SPACING: f64 = 9.0;

/// A bench's builder: `None` if its network would not assemble.
type Builder = fn(&mut Kit) -> Option<Box<dyn Bench>>;

/// Each bench's builder, in order along x.
pub(super) const ALL: [Builder; 4] = [dc::build, ac::build, hydraulic::build, thermal::build];

#[cfg(test)]
mod tests;
