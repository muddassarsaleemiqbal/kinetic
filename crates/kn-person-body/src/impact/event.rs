//! What the body reports of an impact.

use kn_units::{MetersPerSecond, Newtons};

use super::Severity;
use crate::skeleton::Segment;

/// The impulse above which a contact on a segment is reported, N·s (`person-body-balance.md` §4.3).
pub const REPORTED_IMPULSE: f64 = 150.0;

/// The `HIC₁₅` above which an impact is severe: the clinic (owner, `PLAN.md` §25, Q1 option B;
/// `person.md` §9.3).
pub const SEVERE_HIC: f64 = 1000.0;

/// One impact on one segment: plain data, for gameplay's policy to judge.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ImpactEvent {
    /// The segment struck.
    pub segment: Segment,
    /// The contact impulse, N·s.
    pub impulse_ns: f64,
    /// The normal impact speed at first contact.
    pub speed: MetersPerSecond,
    /// Its severity on the surface met.
    pub severity: Severity,
    /// A sustained crushing force on it, if any.
    pub crush: Newtons,
}

impl ImpactEvent {
    /// Whether it is severe enough for the clinic: `HIC₁₅` above [`SEVERE_HIC`].
    #[must_use]
    pub fn severe(&self) -> bool {
        self.severity.hic15 > SEVERE_HIC
    }
}
