//! The AAR knuckle coupler.

use kn_units::{Meters, MetersPerSecond, Newtons};

use super::draft::{Draft, Stroke};

/// The load that shears a Type E knuckle.
pub const TYPE_E: Newtons = Newtons::new(2.2e6);
/// The load that shears a Type F knuckle.
pub const TYPE_F: Newtons = Newtons::new(3.8e6);
/// The closing speed above which two open knuckles latch.
const LATCH_SPEED: f64 = 0.25;
/// The misalignment within which they latch.
const LATCH_OFFSET: f64 = 0.08;

/// A coupled pair of knuckles and their draft gear.
#[derive(Clone, Copy, Debug, PartialEq, serde::Serialize, serde::Deserialize)]
pub struct Knuckle {
    /// The pair's total free slack, 12 to 38 mm each way (4 mm for tightlock).
    pub slack: Meters,
    /// The draft gear, acting in pull and in buff alike.
    pub gear: Draft,
    /// The load that shears it.
    pub shear: Newtons,
}

impl Knuckle {
    /// The force along the pair at extension `extension` (positive pulling apart) moving at `rate`: none within the
    /// slack, then the draft gear's, pulling or pushing back.
    pub fn force(&self, stroke: &mut Stroke, extension: Meters, rate: MetersPerSecond) -> Newtons {
        let (x, free) = (extension.value(), self.slack.value().abs());
        let past = x.abs() - free;
        if past <= 0.0 {
            return Newtons::new(0.0);
        }
        // The gear closes as the pair moves further out of its slack, either way.
        let closing = MetersPerSecond::new(rate.value() * x.signum());
        let f = self.gear.force(stroke, Meters::new(past), closing).value();
        Newtons::new(-f * x.signum())
    }

    /// Whether `force` shears the knuckle.
    #[must_use]
    pub fn shears(&self, force: Newtons) -> bool {
        force.value().abs() > self.shear.value()
    }
}

/// Whether two open knuckles meeting at `closing` speed and `offset` across latch.
#[must_use]
pub fn latches(closing: MetersPerSecond, offset: Meters) -> bool {
    closing.value() > LATCH_SPEED && offset.value().abs() <= LATCH_OFFSET
}
